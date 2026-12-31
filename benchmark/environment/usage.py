"""What a run used, from the agent program's own records.

Claude Code and Codex write the tokens of every request to their session files,
and Antigravity to its conversation database, for helpers too. For OpenCode and
Pi, api_proxy.py has logged them. Every entry has the model, the tokens in the
five kinds that have a price, and whether the request searched the web.
"""
import json
import re
import sqlite3

import api_proxy

WEB_TOOLS = {'WebSearch', 'WebFetch'}


def lines(path):
    """Yield parsed JSON objects from a JSONL file, skipping incomplete lines."""
    for line in path.read_text(errors='replace').splitlines():
        try:
            yield json.loads(line)
        except ValueError:  # the last line, while it is being written
            pass


def claude(path):
    """One entry for each answer; Claude Code writes a line for each of its blocks, with the same id and counts."""
    found = {}
    for line in lines(path):
        message = line.get('message') or {}
        if line.get('type') != 'assistant' or message.get('model') in (None, '<synthetic>') or not message.get('usage'):
            continue
        used = message['usage']
        entry = found.setdefault(message['id'], {'web': False})
        entry |= {
            'key': message['id'],
            'model': message['model'],
            'tokens': api_proxy.tokens('claude', used),
            'fast': used.get('speed') == 'fast',
        }
        used_web_tool = any(
            block.get('type') == 'tool_use' and block.get('name') in WEB_TOOLS
            for block in message.get('content') or []
            if isinstance(block, dict)
        )
        entry['web'] |= any((used.get('server_tool_use') or {}).values()) or used_web_tool
    return list(found.values())


def codex(path):
    """Extract per-request token counts and web-search flags from a Codex session JSONL."""
    found, model, total, fast = [], None, None, False
    for line in lines(path):
        payload = line.get('payload') or {}
        if line.get('type') == 'turn_context':
            model = payload.get('model') or model
        elif line.get('type') == 'event_msg' and payload.get('type') == 'thread_settings_applied':
            fast = (payload.get('thread_settings') or {}).get('service_tier') in ('priority', 'fast')
        elif payload.get('type') == 'web_search_call':
            found.append({'key': f'{path.name}:{len(found)}', 'model': model, 'tokens': {}, 'web': True})
        elif payload.get('type') == 'token_count' and payload.get('info') and payload['info']['total_token_usage'] != total:
            total, last = payload['info']['total_token_usage'], payload['info']['last_token_usage']
            cached, writes = last.get('cached_input_tokens') or 0, last.get('cache_write_input_tokens') or 0
            found.append({
                'key': f'{path.name}:{len(found)}',
                'model': model,
                'web': False,
                'fast': fast,
                'tokens': {
                    'input': last['input_tokens'] - cached - writes,
                    'cached': cached,
                    'write_short': writes,
                    'write_long': 0,
                    'output': last['output_tokens'],
                },
            })
    return found


def fields(data):
    """The fields of one protocol-buffer message: number and value, which is an int or the bytes."""
    def number(place):
        value = shift = 0
        while True:
            byte = data[place]
            value, shift, place = value | (byte & 127) << shift, shift + 7, place + 1
            if byte < 128:
                return value, place
    place = 0
    while place < len(data):
        key, place = number(place)
        if key & 7 == 0:
            value, place = number(place)
        elif key & 7 == 2:
            size, place = number(place)
            value, place = data[place:place + size], place + size
        else:
            size = 8 if key & 7 == 1 else 4
            value, place = data[place:place + size], place + size
        yield key >> 3, value


def antigravity(path):
    """Each generation's record: field 1 holds the counts in field 4 (2 input, 3 output, 5 cached) and the model in 19."""
    found = []
    database = sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=2)
    try:
        for index, data in database.execute('select idx, data from gen_metadata order by idx'):
            record = dict(fields(dict(fields(data)).get(1, b'')))
            count = dict(fields(record.get(4, b'')))
            if count:
                found.append({
                    'key': f'{path.name}:{index}',
                    'model': record.get(19, b'').decode(),
                    'web': False,
                    'tokens': {
                        'input': count.get(2, 0),
                        'cached': count.get(5, 0),
                        'write_short': 0,
                        'write_long': 0,
                        'output': count.get(3, 0),
                    },
                })
    finally:
        database.close()
    return found


SOURCES = {
    'claude': (claude, '.claude/projects/**/*.jsonl'),
    'codex': (codex, '.codex/sessions/**/*.jsonl'),
    'antigravity': (antigravity, '.gemini/antigravity-cli/conversations/*.db'),
}


class Meter:
    """Reads a run's records again only when they have changed."""

    def __init__(self, run, state):
        self.run, self.state, self.seen = run, state, {}

    def entries(self):
        """Return all usage entries for the run, priced at the saved list price."""
        logs, agent, price = self.run / 'logs', self.state['agent'], self.state['price']
        if agent not in SOURCES:
            path = logs / 'requests.jsonl'
            return [entry for entry in lines(path) if 'tokens' in entry] if path.exists() else []
        read, pattern = SOURCES[agent]
        found = {}
        for path in sorted((self.run / 'home').glob(pattern)):
            try:
                mark = [(item.stat().st_size, item.stat().st_mtime_ns) for item in path.parent.glob(path.name + '*')]
                if self.seen.get(path, (None,))[0] != mark:
                    self.seen[path] = mark, read(path)
            except (OSError, sqlite3.Error):  # being written; the next look gets it
                pass
            for entry in self.seen.get(path, (None, []))[1]:
                found[entry['key']] = entry
        return [
            {**entry, 'cost': api_proxy.cost(entry['tokens'], price, fast=entry.get('fast', False))}
            if price and entry['tokens']
            else entry
            for entry in found.values()
        ]

    def refused(self):
        """Requests for other addresses, or refused by the proxy for OpenCode and Pi."""
        return sum(
            'refused' in entry
            for name in ('tunnel.jsonl', 'requests.jsonl')
            if (self.run / 'logs' / name).exists()
            for entry in lines(self.run / 'logs' / name)
        )

    def web_searches(self):
        """Count web-search or URL-fetch calls recorded across agent logs and sessions."""
        path = self.run / 'logs/agent.jsonl'
        pattern = r'"state":"DONE","step_type":"tool","tool_name":"(?:search_web|read_url\w*)"'
        done = (
            len(re.findall(pattern, path.read_text(errors='replace')))
            if self.state['agent'] == 'antigravity' and path.exists()
            else 0
        )
        return done + sum(entry.get('web', False) for entry in self.entries())
