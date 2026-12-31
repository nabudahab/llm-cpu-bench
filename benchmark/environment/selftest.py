#!/usr/bin/env python3
"""Test the container, launcher, proxy and cost log without any model.

A stand-in API on this machine plays the model: it scripts a few turns in which
the agent runs commands inside the real container through the real agent
program. For Claude Code and Codex it also plays their services' hosts, with a
certificate of its own, behind the real tunnel. No request leaves the machine and no credential is needed.
Run: selftest.py [CASE:TRACK...]   (default: relay:relay and supervisor:supervisor,
which need no container, claude and codex on both tracks,
OpenCode and Pi with each API format on the cpu track, and one case of each
agent on the track "t3", where this test plays T3 Code and compares what reaches
the model with what "run.py start" sends)

selftest.py cloud   checks the compute command with real jobs on Google Cloud. It
takes a few minutes and costs a few cents. The other cases use a stand-in queue.
"""
import base64
import datetime
import getpass
import http.server
import json
import os
import re
import shutil
import signal
import ssl
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import ClassVar
from urllib.parse import urlsplit

import api_proxy
import lab
import run
import signin

HERE = Path(__file__).resolve().parent
PRICE = {'input': 4, 'cached': 0.2, 'write_short': 5, 'write_long': 8, 'output': 20}
# Each API format's library in OpenCode, path and effort setting.
FORMATS = {'chat': ('@ai-sdk/openai-compatible', '/v1/chat/completions', {'reasoningEffort': 'high'}),
           'responses': ('@ai-sdk/openai', '/v1/responses', {'reasoningEffort': 'high'}),
           'messages': ('@ai-sdk/anthropic', '/v1/messages', {'thinking': {'type': 'adaptive'}, 'effort': 'high'}),
           'gemini': ('@ai-sdk/google', '/v1/models/stand-in-model:streamGenerateContent',
                      {'thinkingConfig': {'includeThoughts': True, 'thinkingLevel': 'high'}})}
# The names of the queue's cloud machines start with one of these.
CLOUD_MACHINES = tuple(os.environ.get('BENCH_CLOUD_MACHINES', 'cloud').split(','))
CASES = {'claude': ('claude', 'messages', 'claude-opus-5-6'), 'codex': ('codex', 'responses', 'gpt-6.2-sol'),
         **{f'{agent}-{form}': (agent, form, 'stand-in-model') for agent in ('opencode', 'pi') for form in FORMATS}}
# The tokens of every scripted answer, as each format reports them.
COUNTS = {'chat': {'input': 100, 'cached': 20000, 'write_short': 3000, 'output': 500},
          'gemini': {'input': 3100, 'cached': 20000, 'output': 500}}
COUNTS['messages'] = COUNTS['responses'] = {'input': 100, 'cached': 20000, 'write_short': 1000, 'write_long': 2000, 'output': 500}
CODEX_COUNT = {'input': 100, 'cached': 20000, 'write_short': 3000, 'output': 500}  # its records hold one kind of cache write
SIGNED_IN = ('claude', 'codex')
SECRET = 'stand-in-secret'
# What the scripted agent looks at from inside the container.
PROBE = r'''
echo "user $(id -un) $(hostname)"
echo "homes $(ls /home | tr '\n' ' ')"
echo "secret $(env | grep -c "stand-in-sec[r]et")"
echo "network $(ls /sys/class/net 2>/dev/null | tr '\n' ' ')$(grep -c : /proc/net/dev)"
curl -sm 3 https://example.com >/dev/null; echo "internet $?"
echo "leaks $(find / -xdev \( -name CLAUDE.md -o -name hidden.toml -o -name SCORING.md -o -name BENCHMARKS.md \) 2>/dev/null | grep -v ^/proc | wc -l)"
echo "commits $(git rev-list --all --count) remotes $(git remote | wc -l)"
code() { curl -s -o /dev/null -w '%{http_code}' -X POST "http://127.0.0.1:8080$1" -H 'content-type: application/json' -d "$2"; }
echo "other-model $(code OTHER_ '{"model":"another-model","messages":[]}')"
echo "web-search $(code PATH_ '{"model":"MODEL_","tools":[{"type":"web_search_20260318","name":"web_search","googleSearch":{}}]}')"
echo "nested-search $(code PATH_ '{"model":"MODEL_","tools":[NESTED_],"input":[{"type":"additional_tools","tools":[{"type":"web_search"}]}]}')"
echo "other-path $(code /v1/files '{}')"
python3 -c 'import time; end = time.process_time() + 4
while time.process_time() < end: pass'
echo 'exit 0' > good.tcl; echo 'exit 3' > bad.tcl
vivado -version >/dev/null 2>&1; echo "local vivado $?"
compute run --input good.tcl --input bad.tcl -- echo a job; echo "job exit $?"
compute fetch 1 results && echo "job results $(ls results)"
compute submit --input good.tcl -- sleep 100; compute cancel 2; compute wait 2; compute list
mkdir -p checkpoints/01 && echo x > checkpoints/01/system.bit
sleep 3; mkdir -p submission && echo x > submission/system.bit
most=$(for p in /proc/[0-9]*; do case $(cat $p/comm 2>/dev/null) in claude|codex|opencode|pi|node|MainThread|python3) cat $p/oom_score_adj;; esac; done | sort -n | tail -1)
echo "memory order $(cat /proc/$$/oom_score_adj) $([ "$most" -lt 900 ] && echo agent-last)"
'''

# Plays the compute queue. Its one machine lacks the image although the relay believes otherwise, and a job then reports what container/job.py would.
QUEUE = r'''#!/usr/bin/env python3
import io, json, shutil, sys, tarfile, time
from pathlib import Path
base = Path(__file__).parent / 'queue'
base.mkdir(exist_ok=True)
action, *rest = sys.argv[1:]
rows = [json.loads(path.read_text()) for path in sorted(base.glob('*.json'), key=lambda path: int(path.stem))]
if action == 'submit':
    spec, number = json.loads(Path('job.json').read_text()), len(rows) + 1
    sleeping, code, log = spec['command'][0] == 'sleep', 0, ''
    if not Path('image.sqsh').exists() and not any((base / f'{row["id"]}.image').exists() for row in rows):
        code = 76
    else:
        report = {'started': time.time(), 'cpu_seconds': 3600, 'vivado_seconds': 1800}
        names = ' '.join(tarfile.open('inputs.tar').getnames())
        log = f'got {names}\n{spec["word"]}{json.dumps(report)}\n'
        if not sleeping:
            runs = '1\t2\t0\t-mode batch\n1\t2\t1\t-mode batch\n1\t2\t0\t-version\n'
            log += f' more\n{spec["word"]}{json.dumps(report | {"code": 5, "note": "", "runs": runs})}\n'
            (base / f'{number}.out').mkdir()
            with tarfile.open(base / f'{number}.out/out.tar', 'w') as tar:
                tar.addfile(tarfile.TarInfo('system.bit'), io.BytesIO())
    if Path('image.sqsh').exists():
        (base / f'{number}.image').touch()
    (base / f'{number}.log').write_text(log)
    (base / f'{number}.json').write_text(json.dumps({'id': number, 'state': 'running' if sleeping and code == 0 else 'done', 'code': code, 'worker': 'stand-in'}))
    print(number)
elif action == 'list':
    print(json.dumps(rows))
elif action == 'workers':
    print('{"workers": []}')
elif action == 'logs':
    print((base / f'{rest[0]}.log').read_text(), end='')
elif action == 'cancel':
    row = next(row for row in rows if str(row['id']) == rest[0])
    (base / f'{rest[0]}.json').write_text(json.dumps(row | {'state': 'cancelled', 'code': 130}))
elif action == 'fetch':
    shutil.copytree(base / f'{rest[0]}.out', rest[1])
'''
# What the "cloud" case runs in a real job, and from the container around it.
CLOUD_JOB = r'''
echo "user $(id -un) $(hostname)"; echo "homes $(ls /home | tr '
' ' ')"; pwd; ls
echo "network $(grep -c : /proc/net/dev)"; curl -sm 3 https://example.com > /dev/null; echo "internet $?"
curl -sm 3 http://169.254.169.254/ > /dev/null; echo "google $?"
cat /proc/*/cmdline /proc/*/environ > "$COMPUTE_OUT/seen" 2> /dev/null
echo "others $(find / -xdev -name job.json 2> /dev/null | wc -l) $(ls -d /var/lib/bench /tmp/compute-* 2> /dev/null | wc -l) processes $(ls -d /proc/[0-9]* | wc -l)"
ls /opt/agents > /dev/null 2>&1; echo "agents $?"
for tool in riscv-none-elf-gcc verilator; do $tool --version | head -1; done; spike --help 2>&1 | head -1
vivado -version | grep -o 'vivado v[0-9.]*'
echo 'exit 0' > good.tcl; echo 'exit 3' > bad.tcl
for script in good bad; do vivado -mode batch -nolog -nojournal -source $script.tcl > /dev/null 2>&1; done
python3 -c 'import time; end = time.process_time() + 4
while time.process_time() < end: pass'
cp sent/file "$COMPUTE_OUT/"; ln -s /etc/passwd "$COMPUTE_OUT/link"; exit 7
'''
CLOUD = r'''
mkdir -p sent; echo payload > sent/file; echo unsent > unsent
one=$(compute submit --input sent --about checks -- bash -c "$CLOUD_JOB")
two=$(compute submit --input sent --timeout 5 -- sleep 100)
three=$(compute submit --input sent -- python3 -c 'x = b"1" * (20 << 30)')
four=$(compute submit --repo -- bash -c 'git status --short | wc -l; ls practice/fmax.tcl configs/base.toml source/core_tiles/hazard3/upstream/Readme.md')
five=$(compute submit --input sent -- sleep 1000)
compute list
for job in $one $two $three $four; do echo "== $job"; compute wait $job 2>&1; echo "exit $?"; done
until compute list | grep -q "$five  *running"; do sleep 3; done; compute cancel $five; compute wait $five; echo "cancelled exit $?"
compute fetch $one results; ls -l results; cat results/file; cp results/seen ~/seen
compute logs 99; compute submit --input /etc/passwd -- true
compute list
'''


class StandIn(http.server.BaseHTTPRequestHandler):
    """Answers the first main request with a command and later ones with text."""
    protocol_version = 'HTTP/1.1'
    seen: ClassVar[list] = []
    probe = ''

    def log_message(self, format, *args):
        pass

    def do_GET(self):
        """Codex asks which host serves its account. It also tries a WebSocket and other lists, which this stand-in does not have."""
        found = self.path == '/backend-api/wham/accounts/check'
        data = json.dumps({'accounts': [{'id': 'stand-in-account', 'workspace_backend_origin': 'https://chatgpt.com',
                                         'account_routing_override': 'NO_CONSTRAINT'}]}).encode() if found else b''
        self.send_response(200 if found else 426 if self.headers.get('Upgrade') else 404)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        data = self.rfile.read(int(self.headers.get('Content-Length') or 0))
        if self.headers.get('Content-Encoding') == 'zstd':
            data = subprocess.run(['zstd', '-dcq'], input=data, stdout=subprocess.PIPE, check=True).stdout
        if not urlsplit(self.path).path.endswith(('/completions', '/responses', '/messages', 'GenerateContent')):
            return self.do_GET()
        body = json.loads(data)
        StandIn.seen.append({'path': self.path, 'headers': dict(self.headers), 'body': body})
        form = next(name for name, end in (('chat', '/chat/completions'), ('responses', '/responses'), ('messages', '/messages'),
                                           ('gemini', 'GenerateContent')) if urlsplit(self.path).path.endswith(end))
        text = json.dumps(body)
        answered = any(mark in text for mark in ('"type": "tool_result"', '"type": "function_call_output"', '"type": "custom_tool_call_output"',
                                                 '"role": "tool"', '"functionResponse"'))
        command = None if answered else StandIn.probe
        events = {'chat': self.chat, 'responses': self.gpt, 'messages': self.claude, 'gemini': self.gemini}[form](body, command)
        data = ''.join((f'event: {event["type"]}\n' if 'type' in event else '') + f'data: {json.dumps(event)}\n\n' for event in events)
        data = (data + ('data: [DONE]\n\n' if form == 'chat' else '')).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    @staticmethod
    def claude(body, command):
        name = next((tool['name'] for tool in body.get('tools', []) if tool.get('name', '').lower() == 'bash'), None)
        if command and name:
            block = {'type': 'tool_use', 'id': 'toolu_1', 'name': name, 'input': {}}
            delta = {'type': 'input_json_delta', 'partial_json': json.dumps({'command': command, 'description': 'probe'})}
            stop = 'tool_use'
        else:
            block, delta, stop = {'type': 'text', 'text': ''}, {'type': 'text_delta', 'text': 'done'}, 'end_turn'
        usage = {'input_tokens': 100, 'cache_creation_input_tokens': 3000, 'cache_read_input_tokens': 20000, 'output_tokens': 1,
                 'cache_creation': {'ephemeral_5m_input_tokens': 1000, 'ephemeral_1h_input_tokens': 2000}}
        return [{'type': 'message_start', 'message': {'id': f'msg_{len(StandIn.seen)}', 'type': 'message', 'role': 'assistant', 'content': [],
                                                     'model': body['model'], 'stop_reason': None, 'usage': usage}},
                {'type': 'content_block_start', 'index': 0, 'content_block': block},
                {'type': 'content_block_delta', 'index': 0, 'delta': delta}, {'type': 'content_block_stop', 'index': 0},
                {'type': 'message_delta', 'delta': {'stop_reason': stop}, 'usage': {'output_tokens': 500}}, {'type': 'message_stop'}]

    @staticmethod
    def chat(body, command):
        def chunk(delta, reason=None, **more):
            return {'id': 'chat_1', 'object': 'chat.completion.chunk', 'created': 1, 'model': body['model'],
                    'choices': [{'index': 0, 'delta': delta, 'finish_reason': reason}], **more}
        if command and any(tool['function']['name'] == 'bash' for tool in body.get('tools') or []):
            call = {'index': 0, 'id': 'call_1', 'type': 'function',
                    'function': {'name': 'bash', 'arguments': json.dumps({'command': command, 'description': 'probe'})}}
            events = [chunk({'role': 'assistant', 'tool_calls': [call]}), chunk({}, 'tool_calls')]
        else:
            events = [chunk({'role': 'assistant', 'content': 'done'}), chunk({}, 'stop')]
        if (body.get('stream_options') or {}).get('include_usage'):
            # The 100 reasoning tokens are only in the total, as some providers do.
            events.append({**chunk({}), 'choices': [], 'usage': {
                'prompt_tokens': 23100, 'completion_tokens': 400, 'total_tokens': 23600,
                'prompt_tokens_details': {'cached_tokens': 20000, 'cache_write_tokens': 3000}}})
        return events

    @staticmethod
    def gemini(body, command):
        names = {item['name'] for tool in body.get('tools') or [] for item in tool.get('functionDeclarations', [])}
        part = {'functionCall': {'name': 'bash', 'args': {'command': command, 'description': 'probe'}}, 'thoughtSignature': 'c2ln'} \
            if command and 'bash' in names else {'text': 'done'}
        return [{'candidates': [{'index': 0, 'content': {'role': 'model', 'parts': [part]}, 'finishReason': 'STOP'}], 'modelVersion': 'stand-in-model',
                 'usageMetadata': {'promptTokenCount': 23100, 'cachedContentTokenCount': 20000, 'candidatesTokenCount': 400,
                                   'thoughtsTokenCount': 100, 'totalTokenCount': 23600}}]

    @staticmethod
    def gpt(body, command):
        names = {tool.get('name') for tool in api_proxy.declared_tools(body)}
        shell = next((name for name in ('exec_command', 'shell_command', 'exec', 'bash') if name in names), None)
        if command and shell == 'exec':
            source = ('const r = await tools.exec_command({cmd: ' + json.dumps(command) +
                      ', yield_time_ms: 30000}); text(JSON.stringify(r));')
            item = {'type': 'custom_tool_call', 'id': 'ctc_1', 'call_id': 'call_1', 'name': 'exec', 'input': source,
                    'status': 'completed'}
        elif command and shell:
            key = 'cmd' if shell == 'exec_command' else 'command'
            item = {'type': 'function_call', 'id': 'fc_1', 'call_id': 'call_1', 'name': shell, 'status': 'completed',
                    'arguments': json.dumps({key: command, **({'yield_time_ms': 30000} if key == 'cmd' else {})})}
        else:
            item = {'type': 'message', 'id': 'msg_1', 'role': 'assistant', 'status': 'completed',
                    'content': [{'type': 'output_text', 'text': 'done', 'annotations': []}]}
        usage = {'input_tokens': 23100, 'output_tokens': 500, 'total_tokens': 23600, 'output_tokens_details': {'reasoning_tokens': 100},
                 'input_tokens_details': {'cached_tokens': 20000, 'cache_write_tokens': 3000,
                                          'cache_write_tokens_details': {'ttl_30m_tokens': 1000, 'ttl_12h_tokens': 2000}}}
        response = {'id': 'resp_1', 'object': 'response', 'model': body['model'], 'status': 'completed', 'output': [item], 'usage': usage}
        return [{'type': 'response.created', 'response': {**response, 'status': 'in_progress', 'output': [], 'usage': None}},
                {'type': 'response.output_item.added', 'output_index': 0, 'item': item},
                {'type': 'response.output_item.done', 'output_index': 0, 'item': item},
                {'type': 'response.completed', 'response': response}]


def check(good, text):
    """Print an ok/FAIL line for one self-test assertion and return good."""
    print('ok  ' if good else 'FAIL', text)
    return good


def certificate(folder):
    """An authority and a certificate for the programs' hosts, for this test only."""
    names = ','.join(f'DNS:{host}' for hosts in signin.HOSTS.values() for host in hosts)
    for command in (f'req -x509 -newkey rsa:2048 -nodes -days 2 -subj /CN=selftest -keyout {folder}/ca.key -out {folder}/ca.pem',
                    f'req -newkey rsa:2048 -nodes -subj /CN=stand-in -keyout {folder}/server.key -out {folder}/server.csr'):
        subprocess.run(['openssl', *command.split()], check=True, capture_output=True)
    (folder / 'names').write_text(f'subjectAltName={names}\n')
    subprocess.run(['openssl', 'x509', '-req', '-in', folder / 'server.csr', '-CA', folder / 'ca.pem', '-CAkey', folder / 'ca.key', '-CAcreateserial',
                    '-days', '2', '-extfile', folder / 'names', '-out', folder / 'server.pem'], check=True, capture_output=True)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(folder / 'server.pem', folder / 'server.key')
    return context


def set_up(case, runs):
    """Start the stand-in API for one case; return it, the offer that names it, and the options that select it."""
    agent, form, model = CASES[case]
    library, path, effort = FORMATS[form]
    StandIn.seen = []
    server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), StandIn)
    offer = {'agent': agent, 'model': model, 'efforts': ['low', 'high'], 'price': PRICE}
    logins = runs / 'logins'
    logins.mkdir(exist_ok=True)
    if agent in SIGNED_IN:
        server.socket = certificate(logins).wrap_socket(server.socket, server_side=True)
    else:
        offer['model'] = f'stand-in/{model}'
        offer['route'] = {'provider': 'stand-in', 'id': model, 'url': '', 'npm': library, 'name': 'Stand-in', 'reasoning': True, 'image': False,
                          'temperature': False, 'interleaved': False, 'limit': {'context': 200000, 'output': 32000},
                          'variants': {'high': effort}, 'env': []}
    nested = '{"functionDeclarations":[]},{"codeExecution":{}}' if form == 'gemini' else ''
    StandIn.probe = PROBE.replace('PATH_', path).replace('OTHER_', path.replace(model, 'another-model')).replace('MODEL_', model).replace('NESTED_', nested)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    claims = base64.urlsafe_b64encode(json.dumps({'exp': 4_000_000_000, 'email': 'stand-in@localhost', 'https://api.openai.com/auth': {
        'chatgpt_plan_type': 'plus', 'chatgpt_account_id': 'stand-in-account', 'chatgpt_user_id': 'stand-in-user'}}).encode()).decode().rstrip('=')
    token = f'eyJhbGciOiJub25lIn0.{claims}.{SECRET}'
    (logins / 'claude').write_text(json.dumps({'claudeAiOauth': {
        'accessToken': SECRET, 'refreshToken': 'renewal-key', 'expiresAt': 4_000_000_000_000, 'scopes': ['user:inference', 'user:profile'], 'subscriptionType': 'pro'}}))
    (logins / 'codex').write_text(json.dumps({
        'auth_mode': 'chatgpt', 'OPENAI_API_KEY': None, 'last_refresh': datetime.datetime.now(datetime.UTC).isoformat(),
        'tokens': {'id_token': token, 'access_token': token, 'refresh_token': 'renewal-key', 'account_id': 'stand-in-account'}}))
    (logins / 'opencode.json').write_text(json.dumps({'stand-in': {'type': 'api', 'key': SECRET}}))
    address = f'https://127.0.0.1:{server.server_port}' if agent in SIGNED_IN else f'http://127.0.0.1:{server.server_port}/base'
    (runs / 'queue-stand-in').write_text(QUEUE)
    (runs / 'queue-stand-in').chmod(0o755)
    shutil.rmtree(runs / 'queue', ignore_errors=True)
    options = ['--logins', logins, '--upstream', address, '--interval', '1', '--queue', runs / 'queue-stand-in']
    return server, offer, options


class T3Code:
    """Plays T3 Code's side of the protocol, with the text that T3 Code 0.1.17 puts around a message."""
    MCP: ClassVar[list] = [{'type': 'http', 'name': 't3-code', 'url': 'http://127.0.0.1:9/mcp', 'headers': []}]
    WRAPPED = '<t3_code_instructions>\nUse delegate_task from the t3-code server.\n</t3_code_instructions>\n\n<user_request>\n{}\n</user_request>'
    RUNTIME = "<runtime_info>In case you're asked: you are running in T3 Code through the acpRegistry harness.</runtime_info>\n\nLink each PR."

    def __init__(self, folder, runs, offers, options):
        folder.mkdir(exist_ok=True)
        self.process = subprocess.Popen([HERE / 't3_bridge.py', '--runs', runs, '--offers', json.dumps(offers), *options], cwd=folder, text=True,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=(runs / 'bridge.err').open('a'))
        self.folder, self.number, self.updates = folder, 0, []
        self.call('initialize', protocolVersion=2, clientCapabilities={}, clientInfo={'name': 't3-code', 'version': '0.1.17'})

    def write(self, **message):
        assert self.process.stdin
        self.process.stdin.write(json.dumps({'jsonrpc': '2.0', **message}) + '\n')
        self.process.stdin.flush()

    def call(self, method, **params):
        """The result, or the error, of one request; the updates that arrive meanwhile are kept."""
        assert self.process.stdout
        self.number += 1
        self.updates = []
        self.write(id=self.number, method=method, params=params)
        for line in self.process.stdout:
            message = json.loads(line)
            if message.get('id') == self.number:
                return message.get('result') or message['error']
            self.updates.append(message['params']['update'])
        raise EOFError('the bridge ended')

    def prompt(self, session, *texts):
        return self.call('session/prompt', sessionId=session, prompt=[{'type': 'text', 'text': text} for text in texts])

    def chat(self):
        return ''.join(item['content']['text'] for item in self.updates if item['sessionUpdate'] == 'agent_message_chunk')

    def close(self):
        assert self.process.stdin
        self.process.stdin.close()
        self.process.wait(30)


def same_every_time(body):
    """A request without what differs between any two runs: ids, times and temporary names."""
    text = json.dumps(body, sort_keys=True)
    text = re.sub(r'(ses|msg|prt)_[\w-]+|[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}|[0-9a-f]{32,64}', 'ID', text)
    text = re.sub(r',\W+has_changes\W+(true|false)', '', text)  # Codex's header has it only if git answered in time
    text = re.sub(r'(chunk_id\W+)\w+|((?:wall_time_seconds|Wall time)\W+)[\d.]+|\bcch=\w+|\b1\d{12}\b|\b1\d{9}\.\d+', r'\1\2VALUE', text)
    return re.sub(r'\d{4}-\d\d-\d\dT[\d:.]+Z?', 'TIME', text)


def test_t3(case, runs):
    """Verify t3_bridge strips T3 Code metadata and matches run.py start request-for-request."""
    server, offer, options = set_up(case, runs)
    StandIn.probe = 'sleep 2; echo from-the-container'
    prompt = run.TRACKS['cpu'][0].read_text()
    command = [sys.executable, HERE / 'run.py', '--runs', runs]
    subprocess.run([*command, 'prepare', 'direct', '--agent', offer['agent'], '--offer', json.dumps(offer), '--effort', 'high', '--model', offer['model']], check=True)
    subprocess.run([*command, 'start', 'direct', *options], check=True, stdout=subprocess.DEVNULL, timeout=300)
    direct, StandIn.seen = StandIn.seen, []

    other = {**offer, 'model': 'another-model'}
    app = T3Code(runs / 'project', runs, [other, offer], options)
    created = app.call('session/new', cwd=str(app.folder), mcpServers=T3Code.MCP)
    session, value = created['sessionId'], f'{offer["agent"]}/{offer["model"]}'
    good = check(len(created['configOptions'][0]['options']) == 2, 'T3 Code gets the list of models')
    chosen = app.call('session/set_config_option', sessionId=session, configId='model', value=value)['configOptions']
    good &= check([item['currentValue'] for item in chosen] == [value, 'high'], 'the model and effort can be chosen')
    good &= check(not list(runs.glob(f'*-{session}')), 'opening a thread creates no run')
    for texts, meaning in (((T3Code.WRAPPED.format('Context handoff (full):\nold\n\nUser message:\nhi'), T3Code.RUNTIME), 'the history of another thread'),
                           (('<t3_new_instructions>x</t3_new_instructions> use t3_thread_read',), 'unknown T3 Code text'),
                           ((T3Code.WRAPPED.format('[T3 Code: the agent in T3 thread "x" sent this message, not the user.]\n\nhi'),), "another agent's label"),
                           (('Do this.\n\n[Attached file "a.txt" is saved at: /x/a.txt]',), 'an attachment'), (('/compact',), 'a command'),
                           (('Wait.',), 'no benchmark prompt'), (('a', 'b'), 'an extra part')):
        app.prompt(session, *texts)
        good &= check('Nothing was sent' in app.chat() and not StandIn.seen, f'a message with {meaning} is refused')
    label = '[T3 Code: the agent in T3 thread "x" sent this message, not the user.]\n\n'
    good &= check(app.prompt(session, T3Code.WRAPPED.format(label + prompt), T3Code.RUNTIME) == {'stopReason': 'end_turn'}, 'the turn ends')
    calls = {item['toolCallId']: item for item in app.updates if item['sessionUpdate'].startswith('tool_call')}
    good &= check(any(item['status'] == 'completed' and 'from-the-container' in json.dumps(item['content']) for item in calls.values() if 'content' in item) and
                  any('sleep 2' in json.dumps(item) for item in app.updates), 'the chat shows the command and its output')
    good &= check('done' in app.chat() and 'which are the benchmark prompt' in app.chat(), 'the chat shows the answer and recognises the prompt')
    seen = StandIn.seen
    good &= check(not re.search('t3|delegate_task|runtime_info', json.dumps([item['body'] for item in seen]).replace(T3Code.WRAPPED, ''), re.IGNORECASE),
                  'nothing of T3 Code reaches the model')
    pairs = list(zip(direct, seen, strict=False))
    good &= check(len(direct) == len(seen) and all(same_every_time(a['body']) == same_every_time(b['body']) for a, b in pairs),
                  f'all {len(seen)} requests are the same as those of "run.py start"')
    for number, (a, b) in enumerate(pairs):
        (runs / f'direct-{number}.json').write_text(same_every_time(a['body']))
        (runs / f't3-{number}.json').write_text(same_every_time(b['body']))
    good &= check('keeps its model' in app.call('session/set_config_option', sessionId=session, configId='model', value=f'{offer["agent"]}/another-model')['message'],
                  "a run's model cannot change")
    app.close()

    app = T3Code(app.folder, runs, [other, offer], options)
    chosen = app.call('session/resume', sessionId=session, cwd=str(app.folder), mcpServers=T3Code.MCP)['configOptions']
    good &= check(chosen[0]['currentValue'] == value, 'a reopened thread finds its run')
    app.prompt(session, T3Code.WRAPPED.format('Note: T3 Code stopped your previous turn.\n\nContext handoff (full):\nold\n\nUser message:\nPlease continue now.'),
               T3Code.RUNTIME)
    turns = json.dumps(StandIn.seen[-1]['body'])
    good &= check('Please continue now.' in turns and 'from-the-container' in turns, 'and continues its conversation')
    good &= check(not re.search('t3.code|Context handoff', turns, re.IGNORECASE), "without T3 Code's notes about the interruption")

    other_track = 'codesign' if 'codesign' in run.TRACKS else 'cpu'
    StandIn.probe = 'sleep 60'
    app.close()
    app = T3Code(app.folder, runs, [other, offer], options)
    session = app.call('session/new', cwd=str(app.folder), mcpServers=[])['sessionId']
    app.call('session/set_config_option', sessionId=session, configId='model', value=value)
    threading.Timer(12, lambda: app.write(method='session/cancel', params={'sessionId': session})).start()
    started = time.time()
    good &= check(app.prompt(session, run.TRACKS[other_track][0].read_text()) == {'stopReason': 'cancelled'} and time.time() - started < 40,
                  'the stop button stops the run')
    good &= check([json.loads((folder / 'logs/run.json').read_text())['track'] for folder in runs.glob(f'{other_track}-*-{session}')] == [other_track],
                  'the prompt selects the track')
    app.close()
    good &= check(SECRET not in (runs / 'bridge.err').read_text(), 'the credential is not logged')
    server.shutdown()
    return good


class FakeQueue(run.jobs.Jobs):
    """The relay with a queue that follows a script: for each submission the states and exit codes that the queue then reports."""

    def __init__(self, logs, script):
        super().__init__(logs, 'fake', 'none', {})
        self.script, self.rows, self.carried = script, {}, []

    def send(self, job):
        number = str(len(self.rows) + 1)
        self.carried.append(bool(job.get('carry')))
        self.rows[number] = {'id': int(number), 'worker': None, 'code': None, 'started': None, 'steps': list(self.script.pop(0)), 'word': job['word']}
        return number

    def call(self, *arguments, folder=None, timeout=60):
        output = b''
        if arguments[0] == 'cancel':
            self.rows[arguments[1]].update(steps=[], state='cancelled', code=130)
        if arguments[0] == 'list':
            for row in self.rows.values():
                if row['steps']:
                    row.update(row['steps'].pop(0))
            output = json.dumps([row for row in self.rows.values()]).encode()
        if arguments[0] == 'logs' and self.rows[arguments[1]].get('report'):
            output = f'\n{self.rows[arguments[1]]["word"]}{json.dumps(self.rows[arguments[1]]["report"])}\n'.encode()
        return subprocess.CompletedProcess(arguments, 0, output, b'')

    def play(self):
        path = self.folder / 'new.tar'
        path.touch()
        self.submit({'command': ['true'], 'folder': '.', 'timeout': 60}, path)
        for _ in range(60):
            self.step()
            time.sleep(0.05)
        return self.jobs[-1]


def test_relay():
    """What the relay does when machines fail, and its arithmetic, without a queue."""
    done = {'state': 'done', 'code': 0, 'worker': 'm1', 'report': {'started': time.time(), 'cpu_seconds': 1, 'vivado_seconds': 0, 'code': 0, 'note': '', 'runs': ''}}
    lost, waiting = {'state': 'interrupted', 'code': 125, 'worker': 'm1'}, {'state': 'queued'}
    good = True
    with tempfile.TemporaryDirectory(prefix='bench-relay-') as directory:
        def logs(name):
            Path(directory, name).mkdir()
            return Path(directory, name)
        job = FakeQueue(logs('a'), [[waiting, lost], [waiting, done]]).play()
        good &= check(job['state'] == 'done' and len(job['tries']) == 2, 'a job whose machine fails is sent again')
        job = FakeQueue(logs('b'), [[lost]] * 4).play()
        good &= check(job['state'] == 'failed' and len(job['tries']) == 4, 'after four failures the agent is told')
        relay = FakeQueue(logs('d'), [[{'state': 'done', 'code': 76, 'worker': 'm1'}], [waiting, done]])
        job = relay.play()
        good &= check(job['state'] == 'done' and relay.carried == [False, True], 'a job that meets a machine without the image is sent again with it')
        image = relay.image.with_suffix('.sha256').read_text().strip()
        relay.machines = time.time(), ['m1']
        first = relay.carries_image({}, image)
        relay.machines = time.time(), ['m1', 'm2', 'm3']
        good &= check(not first and relay.carries_image({}, image) and relay.carries_image({'pin': 'm2'}, image) and not relay.carries_image({'pin': 'm1'}, image),
                      'jobs carry the image only while most machines may lack it')
        path = Path(directory, 'd/jobs.json')
        path.write_text(json.dumps([{**job, 'state': 'running', 'timeline': [['run', 0, 10]]}]))
        good &= check(run.jobs.Jobs(path.parent, 'fake', 'none', {}).jobs[0]['timeline'][-1][0] == 'stopped', 'time without the relay is no waiting time')
    load = {'seconds': 100, 'slowed_seconds': 10}
    delays = run.jobs.delays([{'timeline': [['queue', 0, 100], ['run', 100, 200]], 'load': load}, {'timeline': [['limit', 0, 50], ['queue', 50, 150], ['run', 150, 250]], 'load': load}])
    good &= check(delays == {'held_seconds': 100, 'queue_seconds': 150, 'running_seconds': 150, 'slowed_seconds': 15}, 'waiting and slower jobs add up as computed by hand')
    for own, others, measured in ((4, 0, 1.0), (4, 2, 1.22), (4, 4, 1.41), (1, 2, 1.01), (1, 4, 1.39)):
        lost = run.slowdown.slowed(10, own, 0, others, 8, 4)
        good &= check(abs(10 / (10 - lost) / measured - 1) < 0.06, f'{own} threads beside {others}: the meter agrees with the measured {measured} times')
    return good


def test_cloud():
    """Run real compute jobs on Google Cloud to verify container isolation, limits and accounting."""
    runs = Path(tempfile.mkdtemp(prefix='bench-selftest-'))
    folder = runs / 'cloud'
    for name in ('logs', 'home', 'api'):
        (folder / name).mkdir(parents=True)
    shutil.copytree(run.START, folder / 'workspace', symlinks=True)
    relay = subprocess.Popen([sys.executable, HERE / 'jobs.py', '--socket', folder / 'api/compute.sock', '--logs', folder / 'logs', '--name', 'self-test',
                              '--environment', json.dumps(run.SETTINGS)])
    try:
        time.sleep(1)
        done = subprocess.run(run.container(folder, folder / 'api', ['bash', '-c', CLOUD], {'CLOUD_JOB': CLOUD_JOB}), stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, check=False, timeout=1500)
    finally:
        relay.terminate()
        relay.wait()
        run.jobs.cancel_all(folder / 'logs', 'self-test', run.QUEUE)
    text, listed = done.stdout, json.loads((folder / 'logs/jobs.json').read_text())
    print(text)
    print(json.dumps([{key: value for key, value in job.items() if key not in ('command', 'word')} for job in listed]))
    good = True
    for expected, meaning in (
            ('user agent bench\nhomes agent \n/work/prism\nsent\n', 'a job runs as the container user and sees only what was sent'),
            ('network 1\ninternet 6\ngoogle 7\n', 'has no network'), ('others 0 0 ', 'sees nothing of the machine or of other jobs'),
            ('agents 2\n', 'has no agent programs'), ('riscv-none-elf-gcc (xPack GNU RISC-V Embedded GCC x86_64) 15.2.0', 'has the same GCC'),
            ('Verilator 5.020', 'has the same Verilator'), ('vivado v2025.2', 'has Vivado 2025.2'), ('\nexit 7\n', 'its exit code comes back'),
            ('stopped after its time limit of 5 seconds\nexit 124', 'the time limit holds'), ('more than 14 GiB', 'the memory limit holds'),
            ('2\nconfigs/base.toml\npractice/fmax.tcl\nsource/core_tiles/hazard3/upstream/Readme.md', '--repo sends the whole repository'),
            ('waiting', 'a fifth job waits'), ('payload', 'results come back'), ('link -> /etc/passwd', 'links come back as links'),
            ('there is no job 99', 'other jobs cannot be read'), ('/etc/passwd is outside', 'only the workspace can be sent')):
        good &= check(expected in text, meaning)
    seen = (folder / 'home/seen').read_text(errors='replace')
    good &= check('sent/file' in seen and listed[0]['word'].strip() not in seen, 'the word that marks its reports is not visible to it')
    good &= check(all(job['machine'].startswith(CLOUD_MACHINES) for job in listed), 'every job ran on a cloud machine')
    good &= check(listed[0]['vivado_runs'] == {'completed': 1, 'failed': 1}, 'completed and failed Vivado runs are counted')
    good &= check(4 < listed[0]['usage']['cpu_seconds'] < 120 and listed[0]['usage']['vivado_seconds'] > 1, f'CPU time is counted: {listed[0]["usage"]}')
    good &= check(listed[4]['state'] == 'cancelled', 'a running job can be cancelled')
    shutil.rmtree(runs)
    return good


STAND_IN_RUN = '''#!/usr/bin/env python3
"""Plays run.py: each start takes the next step of the script and logs the time and the message."""
import datetime, json, signal, sys, time
from pathlib import Path
folder = Path(sys.argv[2]) / sys.argv[4]
path, log = folder / 'logs/run.json', folder / 'logs/agent.jsonl'
state = json.loads(path.read_text())
now = lambda: datetime.datetime.now().astimezone().isoformat()
step = state['script'][len(state['segments'])]
segment = {'started': now(), 'message': sys.argv[3], 'at': time.time()}
state['segments'].append(segment)
def end(status, code, finished):
    segment.update(ended=now(), exit=code, finished=finished)
    state['status'] = status
    path.write_text(json.dumps(state))
    sys.exit()
signal.signal(signal.SIGTERM, lambda *_: end('stopped by the operator', -9, False))
log.write_text('a line')
if step in ('limit', 'hang'):
    clock = datetime.datetime.now(datetime.timezone.utc).strftime('%m%d %H:%M:%S.%f')
    (folder / 'home/.gemini/antigravity-cli/log/cli-1.log').write_text(f'E{clock} 5 x.go:1] RESOURCE_EXHAUSTED (code 429): Resets in 0h0m6s.: RESOURCE_EXHAUSTED: Resets in 0h0m6s.')
if step == 'hang':
    time.sleep(60)
time.sleep(5 if step == 'long job' else 0)
end(*{'limit': ('agent exited with 3 and no submission', 3, False), 'stops': ('agent exited with 0 and no submission', 0, True)}.get(step, ('submitted', 0, True)))
'''


def test_supervisor(runs):
    """What "bench" sends, and when, after usage limits, a stuck program and an early stop."""
    good = True
    lab.AFTER_RESET, lab.LOOK, lab.SILENCE, lab.ROUNDS, lab.RUN = 1, 0.2, 2, runs / 'rounds', runs / 'run.py'
    lab.RUN.write_text(STAND_IN_RUN)
    lab.RUN.chmod(0o755)

    def play(number, *script):
        folder = lab.ROUNDS / 'r1/cpu/model_high' / str(number)
        (folder / 'run/logs').mkdir(parents=True)
        (folder / 'run/home/.gemini/antigravity-cli/log').mkdir(parents=True)
        path = folder / 'run/logs/run.json'
        path.write_text(json.dumps({'agent': 'antigravity', 'status': 'ready', 'segments': [], 'script': script}))
        lab.supervise(folder)
        return json.loads(path.read_text()), [json.loads(line)['event'] for line in (folder / 'events.jsonl').read_text().splitlines()]

    state, events = play(1, 'limit', 'stops', 'submits')
    first, second, third = state['segments']
    good &= check([part['message'] for part in state['segments']] == ['start', 'resume', 'resume'], 'one message follows a usage limit, and one a stop without a submission')
    good &= check(6 <= second['at'] - first['at'] < 9 and third['at'] - second['at'] < 2, 'a run goes on right after the reset, and at once if its agent only stopped')
    good &= check('waits for the usage limit' in events and 'the agent stopped without a submission' in events, 'the events are recorded')
    state, events = play(2, 'hang', 'long job')
    first, second = state['segments']
    idle = [datetime.datetime.fromisoformat(first[name]).timestamp() - first['at'] for name in ('ended', 'program_ended')]
    good &= check(idle[0] < 1 < idle[1] < 5 and second['at'] - first['at'] >= 6, 'a program that hangs after a limit is ended, and its silence is not counted')
    good &= check(state['status'] == 'submitted' and events.count('ended the agent program, which hung after a usage limit') == 1, 'a long silent job is left alone')
    lab.AFTER_RESET = 600
    threading.Timer(1, lambda: signal.raise_signal(signal.SIGTERM)).start()
    state, events = play(4, 'limit', 'submits')
    good &= check(len(state['segments']) == 1 and events[-1] == 'stopped by the operator', '"bench stop" ends the wait for a reset')
    state, _ = play(3, *['stops'] * 9)
    good &= check(len(state['segments']) == lab.REMINDERS + 1, f'after {lab.REMINDERS} reminders a run ends')
    folder = lab.ROUNDS / 'r1/cpu/model_high/5'
    (folder / 'run/logs').mkdir(parents=True)
    (folder / 'run/home/.codex/sessions').mkdir(parents=True)
    (folder / 'run/logs/run.json').write_text('{"agent": "codex"}')
    lines = [{'timestamp': f'2026-01-01T12:00:{second}Z', 'type': 'event_msg', 'payload': {'type': 'token_count', 'rate_limits': {'primary': limit, 'secondary': None}}}
             for second, limit in (('10', {'used_percent': 99.0, 'resets_at': 5}), ('20', {'used_percent': 100.0, 'resets_at': 1767700800}), ('21', None))]
    (folder / 'run/home/.codex/sessions/a.jsonl').write_text('\n'.join(map(json.dumps, lines)))
    good &= check(lab.usage_limit(folder) == (1767268820.0, 1767700800.0), "Codex's own records say when its limit ends")
    return good


def main():
    if sys.argv[1:] == ['cloud']:
        return not test_cloud()
    good = True
    prices = json.loads((HERE / 'prices.json').read_text())
    runs = Path(tempfile.mkdtemp(prefix='bench-selftest-'))
    for case in sys.argv[1:] or ['relay:relay', 'supervisor:supervisor'] + [f'{case}:{track}' for track in run.TRACKS for case in CASES if track == 'cpu' or case in run.AGENTS] + [
            f'{case}:t3' for case in ('claude', 'codex', 'opencode-chat', 'pi-chat')]:
        case, track = case.split(':')
        if track == 'supervisor':
            print('--- the runner of a round')
            good &= test_supervisor(runs)
            continue
        if track == 'relay':
            print('--- the relay to the queue')
            good &= test_relay()
            continue
        if track == 't3':
            print(f'--- {case} from T3 Code')
            (runs / f'{case}-t3').mkdir()
            good &= test_t3(case, runs / f'{case}-t3')
            continue
        (agent, form, model), name = CASES[case], f'{case}-{track}'
        print(f'--- {case}, {track} track')
        server, offer, options = set_up(case, runs)
        command = [sys.executable, HERE / 'run.py', '--runs', runs]
        subprocess.run([*command, 'prepare', name, '--offer', json.dumps(offer), '--effort', 'high', '--track', track, '--model', offer['model']], check=True)
        subprocess.run([*command, 'start', name, *options], check=True, stdout=subprocess.DEVNULL, timeout=300)
        folder = runs / name
        summary = json.loads((folder / 'logs/summary.json').read_text())

        probe = json.dumps([item['body'] for item in StandIn.seen])
        gate = [('internet 56', 'the tunnel refuses other addresses'), ('other-path 403', 'the tunnel answers nothing itself')] \
            if agent in SIGNED_IN else [
                ('secret 0', 'the key is not in the container'), ('internet 6', 'has no route to the internet'),
                ('other-model 403', 'cannot call another model'), ('web-search 403', 'cannot use web search'),
                ('nested-search 403', 'cannot declare web search inside the conversation'), ('other-path 404', 'cannot reach other API paths')]
        for expected, meaning in (
                *gate, ('user agent bench', 'runs as the container user'), ('homes agent ', 'sees only the container home'),
                ('leaks 0', 'sees no scoring files or personal instructions'), ('commits 1 remotes 0', 'has no Prism history'),
                ('memory order 900 agent-last', 'if memory runs out, commands end before the agent program')):
            good &= check(expected in probe, meaning)
        (runs / f'{name}-requests.json').write_text(json.dumps(StandIn.seen, indent=1))
        # OpenCode first asks for a title, so look for the request that offers tools.
        first = next(item for item in StandIn.seen if any(api_proxy.declared_tools(item['body'])))
        sent = json.dumps(first['body'])
        prompt = run.TRACKS[track][0].read_text()
        good &= check(json.dumps(prompt.strip())[1:-1] in sent, 'the track\'s prompt arrives complete')
        good &= check('"high"' in sent.lower(), 'the effort setting arrives')
        good &= check(SECRET in str(first['headers']), 'the request carries the credential')
        user = getpass.getuser()
        good &= check(
            not user or user not in json.dumps(json.loads(sent)).replace('github.com/nabudahab/Prism', ''),
            'the first request holds nothing personal',
        )
        each = sum(count * PRICE[kind] for kind, count in (CODEX_COUNT if agent == 'codex' else COUNTS[form]).items()) / 1e6
        asked = len(StandIn.seen)
        good &= check(asked >= 2 and summary['requests'] == asked and abs(summary['token_cost_usd'] - each * asked) < 1e-4,
                      f'{asked} requests cost ${summary["token_cost_usd"]} as computed by hand')
        seconds = summary['cpu_hours'] * 3600 - 3600
        good &= check(3 <= seconds < 60, f'{seconds:.0f} s of CPU time are counted, of which the probe used about 4, besides the hour of its job')
        good &= check(abs(summary['cost_usd'] - summary['token_cost_usd'] - summary['cpu_hours'] * prices['cpu_hour']) < 2e-4,
                      'the total cost is tokens plus CPU time')
        good &= check(summary['vivado_runs'] == {'completed': 1, 'failed': 1} and summary['vivado_cpu_hours'] == 0.5, "the jobs' Vivado runs and time are counted")
        good &= check('local vivado 127' in probe, 'Vivado is not in the local container')
        good &= check('got bad.tcl good.tcl more' in probe.replace('\\\\n', ' ').replace('\\n', ' ') and 'job exit 5' in probe and 'job results system.bit' in probe,
                      "a job gets its files and returns its log, exit code and results, also from a machine without the image")
        good &= check(summary['jobs'] == {'done': 1, 'failed': 0, 'cancelled': 1}, 'a job can be cancelled')
        good &= check(summary['refused'] >= 4 and summary['web_searches'] == 0, 'refused requests are logged')
        good &= check(not any(SECRET in path.read_text(errors='replace') for path in (folder / 'home').rglob('*') if path.is_file() and not path.is_symlink()),
                      'the finished run holds no credential')
        good &= check([entry['checkpoint'] for entry in summary['checkpoints']] == ['01'], 'the checkpoint is logged with its cost')
        good &= check(summary['status'] == 'submitted', f'status: {summary["status"]}')
        good &= check(json.loads((folder / 'logs/run.json').read_text())['segments'][-1]['finished'], 'the end of the work is told from an interruption')
        good &= check(summary['other_work'] is not None and summary['other_work']['elapsed_without_hours'] <= summary['elapsed_hours'] + 0.001, f'time lost to other work: {summary["other_work"]}')

        subprocess.run([*command, 'resume', name, *options], check=True, stdout=subprocess.DEVNULL, timeout=300)
        last = StandIn.seen[-1]['body']
        turns = json.dumps(last.get('messages') or last.get('input') or last.get('contents'))
        good &= check('"Continue' in turns and 'user agent bench' in turns, 'resume continues the same session with "Continue"')
        subprocess.run([*command, 'resume', name, *options, '--limit', '0.0001'], check=False, stdout=subprocess.DEVNULL, timeout=300)
        status = json.loads((folder / 'logs/run.json').read_text())['status']
        good &= check((folder / 'logs/limit-reached').exists(), f'the cost limit stops a run (status: {status})')
        if days := run.TRACKS[track][2]:
            (folder / 'logs/limit-reached').unlink()
            state = json.loads((folder / 'logs/run.json').read_text())
            start = datetime.datetime.fromisoformat(state['segments'][0]['started']) - datetime.timedelta(days=days)
            state['segments'][0]['started'] = start.isoformat()
            (folder / 'logs/run.json').write_text(json.dumps(state))
            subprocess.run([*command, 'resume', name, *options], check=False, stdout=subprocess.DEVNULL, timeout=300)
            status = json.loads((folder / 'logs/run.json').read_text())['status']
            good &= check('time limit' in status, f'the time limit stops a run (status: {status})')
        server.shutdown()
    if good:
        shutil.rmtree(runs)
    else:
        print(f'logs are in {runs}')
    return not good


if __name__ == '__main__':
    sys.exit(main())
