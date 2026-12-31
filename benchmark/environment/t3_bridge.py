#!/usr/bin/env python3
"""Run contestants from T3 Code, with nothing of T3 Code in their prompt or tools.

T3 Code starts this program as a "Local ACP command" provider and talks to it in
the Agent Client Protocol: one JSON message per line on standard input and output.
T3 Code never reaches the contestant. For each message that the operator types,
this program takes only the typed text, starts the run's agent program in the
container as "run.py start" and "run.py resume" do, and turns the program's log
into chat updates. T3 Code's instructions, tool servers and folders are dropped.
A message that holds anything else of T3 Code is refused, not cleaned up.

One thread is one run. The first message creates it, with the thread's model and
effort, which then stay fixed. It must be the prompt of a benchmark, which selects the track.
"""
import argparse
import hashlib
import json
import os
import re
import secrets
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

import models
import run as bench

RUNS = bench.PROJECT.parent / 'bench-runs'
NAMES = {'claude': 'Claude Code', 'codex': 'Codex', 'antigravity': 'Antigravity', 'opencode': 'OpenCode', 'pi': 'Pi'}
OFFERS = Path.home() / '.cache/bench/offers.json'
OFFERS_SECONDS = 600
SHOWN_CHARACTERS = 20000  # of one tool's output in the chat; the run's logs hold all of it
# How T3 Code wraps the first message, and the block it adds behind it.
ENVELOPE = re.compile(r'<t3_code_instructions>\n.*?\n</t3_code_instructions>\n\n<user_request>\n(.*)\n</user_request>', re.DOTALL)
RUNTIME = '<runtime_info>In case you\'re asked: you are running in T3 Code'
# What T3 Code puts between its notes, or the history of an earlier conversation, and the typed text.
SEPARATOR = '\n\nUser message:\n'
HISTORY = re.compile(r'handoff|histor|t3_thread_', re.IGNORECASE)
# Text that only T3 Code writes, such as the label of a message that another agent sent.
FOREIGN = re.compile(r't3[ _-]code|t3 thread|t3_thread_|t3-context:|<runtime_info>|context handoff|\[Attached \w+ "', re.IGNORECASE)


# The label of a message that an agent sent for the operator.
LABEL = re.compile(r'\[T3 Code: [^\n]* sent this message, not the user\.\]\n\n')


def typed_text(blocks, continuing=False):
    """The text that the operator typed, or a ValueError if that is not certain."""
    texts = []
    for block in blocks:
        if block.get('type') != 'text':
            raise ValueError('it has an attachment. Paste the text itself into the message')
        if not block['text'].startswith(RUNTIME):
            texts.append(block['text'])
    if len(texts) != 1:
        raise ValueError(f'it has {len(texts)} parts instead of one')
    wrapped = ENVELOPE.fullmatch(texts[0])
    notes, _, text = (wrapped[1] if wrapped else texts[0]).rpartition(SEPARATOR)
    # A run that continues has its own history. A new one must not start from another conversation.
    if not continuing and HISTORY.search(notes):
        raise ValueError('this thread already holds another conversation. Start a new thread for a new run')
    # An agent may start or continue a run for the operator, but only with exactly these messages.
    sent = LABEL.sub('', text, count=1) if LABEL.match(text) else text
    if sent.strip() in {'Continue', *(path.read_text().strip() for path, _, _ in bench.TRACKS.values())}:
        text = sent
    if found := FOREIGN.search(text):
        raise ValueError(f'it holds text that T3 Code writes ({found[0]!r}). Only a message that you type yourself, without attachments, is sent')
    if re.match(r'\s*/\w+(\s|$)', text):
        raise ValueError('it is a command, which the agent program would run instead of reading')
    if not text.strip():
        raise ValueError('it is empty')
    return text


def described(name, details):
    """A tool call's title and kind for the chat."""
    details = details if isinstance(details, dict) else {}
    command = details.get('command') or details.get('CommandLine') or details.get('cmd')
    if isinstance(command, list):
        command = ' '.join(map(str, command))
    if command:
        return next((line.strip() for line in command.splitlines() if line.strip()), name)[:160], 'execute'
    path_keys = ('file_path', 'filePath', 'path', 'Path', 'TargetFile', 'AbsolutePath', 'pattern', 'description')
    path = next((details[key] for key in path_keys if isinstance(details.get(key), str)), '')
    kind_words = (
        ('read', 'read'), ('view', 'read'), ('edit', 'edit'), ('write', 'edit'), ('patch', 'edit'),
        ('replace', 'edit'), ('grep', 'search'), ('glob', 'search'), ('find', 'search'), ('search', 'search'),
    )
    kind = next((kind for word, kind in kind_words if word in name.lower()), 'other')
    return f'{name} {path}'.strip()[:160], kind


def plain(content):
    """The text of a tool result, which is a string or a list of blocks."""
    if isinstance(content, list):
        return '\n'.join(item.get('text') or f'[{item.get("type")}]' for item in content if isinstance(item, dict))
    return '' if content is None else str(content)


def events(agent, line):
    """One line of an agent program's log as ('text'|'thought', part, text), ('call', id, name, input), ('done', id, output, good) or ('error', text)."""
    kind = line.get('type')
    if agent == 'claude':
        content = (line.get('message') or {}).get('content') if kind in ('assistant', 'user') else None
        for number, block in enumerate(content if isinstance(content, list) else []):
            part = f'{line.get("uuid")}-{number}'
            if block['type'] == 'text' and kind == 'assistant' and not line.get('parent_tool_use_id'):
                yield 'text', part, block['text']
            elif block['type'] == 'thinking' and block.get('thinking') and not line.get('parent_tool_use_id'):
                yield 'thought', part, block['thinking']
            elif block['type'] == 'tool_use':
                yield 'call', block['id'], block['name'], block['input']
            elif block['type'] == 'tool_result':
                yield 'done', block['tool_use_id'], plain(block.get('content')), not block.get('is_error')
        if kind == 'result' and line.get('is_error'):
            yield 'error', plain(line.get('result') or line.get('errors') or line.get('subtype'))
    elif agent == 'codex':
        item = line.get('item') or {}
        what, finished = item.get('type'), kind == 'item.completed'
        if what in ('agent_message', 'reasoning') and finished:
            yield 'text' if what == 'agent_message' else 'thought', item['id'], item.get('text') or ''
        elif what in ('command_execution', 'file_change', 'mcp_tool_call', 'collab_tool_call'):
            changes = item.get('changes') or [{}]
            yield 'call', item['id'], {'file_change': 'edit'}.get(what, item.get('tool') or what), \
                {'command': item['command']} if what == 'command_execution' else {'path': changes[0].get('path') or ''}
            if finished:
                yield 'done', item['id'], item.get('aggregated_output') or '', item.get('status') != 'failed'
        elif kind in ('error', 'turn.failed'):
            yield 'error', line.get('message') or (line.get('error') or {}).get('message') or 'the turn failed'
    elif agent == 'antigravity':
        step = line.get('step_update') or {}
        what, number, tool = step.get('step_type'), str(step.get('step_index')), step.get('tool_info') or {}
        if what == 'agent_response' and step.get('text_delta'):
            yield 'text', number, step['text_delta']
        elif what == 'tool':
            yield 'call', number, step.get('tool_name') or 'tool', tool.get('parameters') or {}
            if step.get('state') not in ('ACTIVE', 'PENDING'):
                yield 'done', number, plain(tool.get('output')), step.get('state') == 'DONE'
        result = line.get('result') or {}
        if line.get('event') == 'result' and result.get('status') != 'SUCCESS':
            yield 'error', plain(result.get('error') or result.get('response') or result.get('status'))
    elif agent == 'opencode':
        part = line.get('part') or {}
        if kind in ('text', 'reasoning'):
            yield 'text' if kind == 'text' else 'thought', part.get('id'), part.get('text') or ''
        elif kind == 'tool_use':
            state = part['state']
            yield 'call', part['callID'], part['tool'], state.get('input') or {}
            yield 'done', part['callID'], plain(state.get('output') or state.get('error')), state.get('status') == 'completed'
        elif kind == 'error':
            error = line.get('error') or {}
            yield 'error', plain((error.get('data') or {}).get('message') or error.get('name'))
    elif agent == 'pi':
        message = line.get('message') or {}
        if kind == 'message_end' and message.get('role') == 'assistant':
            for number, block in enumerate(message.get('content') or []):
                part = f'{message.get("timestamp")}-{number}'
                if block['type'] == 'text':
                    yield 'text', part, block['text']
                elif block['type'] == 'thinking' and block.get('thinking'):
                    yield 'thought', part, block['thinking']
            if message.get('stopReason') == 'error':
                yield 'error', plain(message.get('errorMessage'))
        elif kind == 'tool_execution_start':
            yield 'call', line['toolCallId'], line['toolName'], line.get('args') or {}
        elif kind == 'tool_execution_end':
            yield 'done', line['toolCallId'], plain((line.get('result') or {}).get('content')), not line.get('isError')


class Failure(Exception):
    """Goes back to T3 Code as the request's error."""


class Bridge:
    """ACP JSON-RPC server bridging T3 Code sessions to isolated benchmark runs."""

    def __init__(self, args, output):
        self.args, self.output, self.lock = args, output, threading.Lock()
        self.session = ''
        self.model, self.effort = '', None
        self.offers: list[dict[str, Any]] = []
        self.worker: threading.Thread | None = None
        self.cancel, self.turns = threading.Event(), 0

    # The protocol

    def send(self, message):
        with self.lock:
            self.output.write(json.dumps({'jsonrpc': '2.0', **message}) + '\n')
            self.output.flush()

    def update(self, what, **fields):
        self.send({'method': 'session/update', 'params': {'sessionId': self.session, 'update': {'sessionUpdate': what, **fields}}})

    def say(self, text, kind='agent_message_chunk'):
        self.update(kind, content={'type': 'text', 'text': text})

    def serve(self, lines):
        for line in lines:
            if not line.strip():
                continue
            message = json.loads(line)
            method, number = message.get('method'), message.get('id')
            if method == 'session/cancel':
                self.cancel.set()
            elif method == 'session/prompt':
                self.prompt(number, message['params'])
            elif method and number is not None:
                try:
                    self.send({'id': number, 'result': self.answer(method, message.get('params') or {})})
                except Failure as failure:
                    self.send({'id': number, 'error': {'code': -32602, 'message': str(failure)}})
        # T3 Code closed the session or quit.
        self.cancel.set()
        if worker := self.worker:
            worker.join()

    def answer(self, method, params):
        if method == 'initialize':
            return {'protocolVersion': 1, 'authMethods': [], 'agentInfo': {'name': 'cpu-benchmark', 'title': 'Benchmark', 'version': '1'},
                    'agentCapabilities': {'loadSession': False, 'promptCapabilities': {}, 'mcpCapabilities': {},
                                          'sessionCapabilities': {'resume': {}, 'close': {}}}}
        if method in ('session/new', 'session/resume'):
            self.session = params.get('sessionId') or secrets.token_hex(4)
            self.offers = self.find_offers()
            if folder := self.folder():
                state = bench.load(folder)
                self.model, self.effort = f'{state["agent"]}/{state["model"]}', state['effort']
            elif not self.model:
                self.choose(f'{self.offers[0]["agent"]}/{self.offers[0]["model"]}')
            return {**({'sessionId': self.session} if method == 'session/new' else {}), 'configOptions': self.options()}
        if method == 'session/set_config_option':
            return self.set(params['configId'], params['value'])
        if method in ('session/close', 'authenticate'):
            return {}
        raise Failure(f'{method} is not available in the benchmark')

    # The thread's model and effort

    def find_offers(self):
        if self.args.offers:
            return self.args.offers
        if OFFERS.exists() and time.time() - OFFERS.stat().st_mtime < OFFERS_SECONDS:
            return json.loads(OFFERS.read_text())
        found, problems = models.offers(list(bench.AGENTS))
        print(problems, file=sys.stderr)
        if not found:
            raise Failure(f'no model list: {problems}')
        if set(problems) <= {'opencode', 'pi'}:  # do not keep a list that lacks a subscription
            OFFERS.parent.mkdir(parents=True, exist_ok=True)
            partial = OFFERS.with_suffix(f'.{os.getpid()}')
            partial.write_text(json.dumps(found))
            partial.replace(OFFERS)
        return found

    def offer(self):
        return next((offer for offer in self.offers if f'{offer["agent"]}/{offer["model"]}' == self.model), None)

    def choose(self, model):
        self.model = model
        efforts = (self.offer() or {}).get('efforts') or []
        if self.effort not in efforts:
            self.effort = 'high' if 'high' in efforts else efforts[-1] if efforts else None

    def options(self):
        choices = [{'value': f'{offer["agent"]}/{offer["model"]}', 'name': f'{offer["model"]} · {NAMES[offer["agent"]]}'} for offer in self.offers]
        if self.model not in [choice['value'] for choice in choices]:  # a run whose model is no longer offered
            choices.append({'value': self.model, 'name': self.model})
        found = [{'id': 'model', 'name': 'Model', 'category': 'model', 'type': 'select', 'currentValue': self.model, 'options': choices}]
        if self.effort:
            efforts = (self.offer() or {}).get('efforts') or [self.effort]
            found.append({'id': 'effort', 'name': 'Reasoning', 'category': 'thought_level', 'type': 'select', 'currentValue': self.effort,
                          'options': [{'value': effort, 'name': effort} for effort in efforts]})
        return found

    def set(self, option, value):
        current = {'model': self.model, 'effort': self.effort}.get(option)
        if value != current:
            if self.folder():
                raise Failure(f'This run keeps its {option}, {current}. Start a new thread to use {value}.')
            known = [choice['value'] for item in self.options() if item['id'] == option for choice in item['options']]
            if value not in known:
                raise Failure(f'{option} {value} is not offered now')
            if option == 'model':
                self.choose(value)
            else:
                self.effort = value
        return {'configOptions': self.options()}

    # The run

    def folder(self):
        return next(iter(self.args.runs.glob(f'*-{self.session}')), None) if re.fullmatch(r'[0-9a-f]{8}', self.session) else None

    def prompt(self, number, params):
        if self.worker and self.worker.is_alive():
            self.send({'id': number, 'error': {'code': -32600, 'message': 'The agent is still working. Wait for it to finish.'}})
            return
        self.cancel.clear()
        self.worker = threading.Thread(target=self.turn, args=(number, params['prompt']))
        self.worker.start()

    def turn(self, number, blocks):
        try:
            self.work(typed_text(blocks, self.folder() is not None))
        except ValueError as error:
            self.say(f'Nothing was sent to the model. The message was refused: {error}.')
        except (SystemExit, OSError, bench.subprocess.SubprocessError) as error:
            self.say(f'\n\nNo run, or no further one: {error}')
        self.worker = None  # before the answer: T3 Code may send the next message at once
        self.send({'id': number, 'result': {'stopReason': 'cancelled' if self.cancel.is_set() else 'end_turn'}})

    def work(self, text):
        """Prepare a new run on the first turn (selecting track by prompt) and drive one turn."""
        folder = self.folder()
        if folder is None:
            track = next(
                (track for track, (path, _, _) in bench.TRACKS.items() if text.strip() == path.read_text().strip()),
                None,
            )
            if track is None:
                files = ' or '.join(str(path.relative_to(bench.PROJECT)) for path, _, _ in bench.TRACKS.values())
                raise ValueError(
                    f'the first message selects the benchmark, so it must be the whole text of {files}. '
                    'For a prompt of your own, use "environment/run.py open" in a terminal'
                )
            offer = self.offer()
            if offer is None:
                raise ValueError(f'{self.model} is not offered now')
            if 'route' not in offer:
                bench.signin.require(offer['agent'], self.args.logins)
            name = re.sub(r'[^a-z0-9.]+', '-', f'{track}-{offer["model"]}'.lower())
            folder = self.args.runs / f'{name}-{self.session}'
            prep_args = argparse.Namespace(
                name=folder.name, track=track, agent=offer['agent'],
                model=offer['model'], effort=self.effort, offer=offer,
            )
            bench.prepare(folder, prep_args)
        state = bench.load(folder)
        prompt = bench.TRACKS[state['track']][0].read_text().strip()
        matched = ', which are the benchmark prompt' if text.strip() == prompt else ''
        self.say(
            f'*Sent to {state["model"]} in {NAMES[state["agent"]]}: your {len(text)} characters'
            f'{matched}, and nothing from T3 Code. Run folder: `{folder}`*\n\n'
        )
        with (folder / 'logs/messages.jsonl').open('a') as stream:
            record = {'time': bench.now(), 'sha256': hashlib.sha256(text.encode()).hexdigest(), 'text': text}
            stream.write(json.dumps(record) + '\n')
        self.turns = len(state['segments'])
        log, finished = folder / 'logs/agent.jsonl', threading.Event()
        start = log.stat().st_size if log.exists() else 0
        reader = threading.Thread(target=self.follow, args=(state['agent'], log, start, finished))
        reader.start()
        try:
            drive_args = argparse.Namespace(
                limit=float('inf'), interval=self.args.interval, upstream=self.args.upstream,
                logins=self.args.logins, queue=self.args.queue,
            )
            bench.drive(folder, drive_args, text, resuming=bench.begun(folder, state), cancel=self.cancel)
        finally:
            finished.set()
            reader.join()
        summary = json.loads((folder / 'logs/summary.json').read_text())
        tokens = 'no public price' if summary['token_cost_usd'] is None else f'${summary["token_cost_usd"]:.2f}'
        self.say(
            f'\n\n*Run so far: {summary["status"]}. Tokens {tokens}, '
            f'{summary["cpu_hours"]:.2f} CPU-hours, {summary["elapsed_hours"]:.2f} hours.*'
        )

    def follow(self, agent, log, position, finished):
        """Turn the lines that the agent program adds to its log into chat updates."""
        rest, last, open_calls = b'', None, set()
        while True:
            done = finished.is_set()  # before reading, so that nothing written earlier is missed
            data = b''
            if log.exists():
                with log.open('rb') as stream:
                    stream.seek(position)
                    data = stream.read()
            position += len(data)
            *lines, rest = (rest + data).split(b'\n')
            for line in lines:
                try:
                    found = list(events(agent, json.loads(line)))
                except (ValueError, KeyError, TypeError, AttributeError) as error:
                    print(f'log line not shown: {type(error).__name__} {error}', file=sys.stderr)
                    continue
                for event in found:
                    last = self.show(event, last, open_calls)
            if done:
                return
            finished.wait(0.3)

    def show(self, event, last, open_calls):
        kind, key = event[0], event[1]
        if kind in ('text', 'thought'):
            separate = '\n\n' if last and last[0] == kind and last[1] != key else ''
            self.say(separate + event[2], 'agent_message_chunk' if kind == 'text' else 'agent_thought_chunk')
        elif kind == 'error':
            self.say(f'\n\nThe agent program reports: {key}')
        elif kind == 'call' and key not in open_calls:
            open_calls.add(key)
            title, sort = described(event[2], event[3])
            # T3 Code shows the command that it finds under this name.
            details = {**event[3], 'command': event[3]['CommandLine']} if isinstance(event[3], dict) and 'CommandLine' in event[3] else event[3]
            self.update('tool_call', toolCallId=self.call(key), title=title, kind=sort, status='in_progress', rawInput=details)
        elif kind == 'done':
            open_calls.discard(key)
            text = event[2] if len(event[2]) <= SHOWN_CHARACTERS else event[2][:SHOWN_CHARACTERS] + '\n[the rest is in the run\'s logs]'
            self.update('tool_call_update', toolCallId=self.call(key), status='completed' if event[3] else 'failed',
                        content=[{'type': 'content', 'content': {'type': 'text', 'text': text}}])
        return kind, key

    def call(self, key):
        """Some agent programs number their calls from zero again in each turn."""
        return f'{self.turns}-{key}'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--runs', type=Path, default=RUNS)
    parser.add_argument('--interval', type=float, default=2, help=argparse.SUPPRESS)
    parser.add_argument('--offers', type=json.loads, help=argparse.SUPPRESS)  # these three: the self-test's stand-ins
    parser.add_argument('--upstream', help=argparse.SUPPRESS)
    parser.add_argument('--logins', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--queue', type=Path, default=bench.QUEUE, help=argparse.SUPPRESS)
    args = parser.parse_args()
    # Standard output carries the protocol, so everything that run.py prints goes to standard error.
    output = os.fdopen(os.dup(1), 'w')
    os.dup2(2, 1)
    bridge = Bridge(args, output)

    def leave(*_):
        bridge.cancel.set()
        if bridge.worker:
            bridge.worker.join(20)
        os._exit(0)
    signal.signal(signal.SIGTERM, leave)
    signal.signal(signal.SIGHUP, leave)
    signal.signal(signal.SIGINT, leave)
    try:
        bridge.serve(sys.stdin)
    except BrokenPipeError:
        leave()


if __name__ == '__main__':
    main()
