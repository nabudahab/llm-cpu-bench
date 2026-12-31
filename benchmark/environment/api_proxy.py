#!/usr/bin/env python3
"""The only way out of a contestant container that runs OpenCode or Pi: a proxy to one provider.

These programs work with any provider for which there is an API key. The proxy
listens on a Unix socket that is mounted into the container. For every request it

  - replaces the container's placeholder with the key, which stays outside;
  - refuses any model except the run's model, so helpers use the same one;
  - refuses tools that the provider runs itself, such as web search, because
    they would give the contestant internet access;
  - appends the token counts and their cost at list price to requests.jsonl.

run.py starts it. With a cost limit, it refuses requests above the limit and
creates the file limit-reached, on which run.py stops the container.
Claude Code, Codex and Antigravity sign in themselves and use tunnel.py instead.
"""
import argparse
import http.client
import json
import os
import re
import socketserver
import ssl
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import unquote, urlsplit

# The path tells the format of a request.
FORMATS = {'/v1/chat/completions': 'chat', '/v1/responses': 'gpt', '/v1/messages': 'claude'}
GEMINI_PATH = re.compile(r'/v1/models/(.+):(?:streamGenerateContent|generateContent)')
OPENCODE_LOGIN = Path.home() / '.local/share/opencode/auth.json'  # written by "opencode auth login"
# Tools that run inside the container. Everything else runs at the provider.
LOCAL_TOOLS = ('bash_', 'text_editor_', 'memory_', 'tool_search')
LOCAL_TOOL_NAMES = {None, 'custom', 'function', 'namespace', 'local_shell', 'shell', 'apply_patch'}
HOP_HEADERS = {'connection', 'keep-alive', 'transfer-encoding', 'content-length', 'host', 'accept-encoding',
               'proxy-connection', 'upgrade', 'te', 'trailer'}


def same_model(requested, model):
    """Return True if requested matches model, ignoring Anthropic's [1m] suffix."""
    return isinstance(requested, str) and requested.removesuffix('[1m]') == model


def declared_tools(body):
    """Every tool a request declares: in its tools field, inside a conversation item, or in a namespace."""
    lists = [body.get('tools') or []]
    lists += [item['tools'] for item in body.get('input') or [] if isinstance(item, dict) and item.get('tools')]
    while lists:
        for tool in lists.pop():
            yield tool
            if tool.get('tools'):
                lists.append(tool['tools'])


def refusal(body, model, kind, requested):
    """Why this request, in this format and for the requested model, is not allowed, or None."""
    if not same_model(requested, model):
        return f'model {requested!r} is not the run\'s model'
    if kind == 'gemini':
        for tool in body.get('tools') or []:
            if other := set(tool) - {'functionDeclarations'}:
                return f'tool {sorted(other)} runs outside the container'
        return None
    # Searches, helpers and other models that some providers add outside the list of tools.
    if other := [key for key in ('web_search_options', 'search_parameters', 'plugins', 'models') if body.get(key)]:
        return f'{other} would use the internet or another model'
    for tool in declared_tools(body):
        name = tool.get('type')
        if name not in LOCAL_TOOL_NAMES and not str(name).startswith(LOCAL_TOOLS):
            return f'tool type {name!r} runs outside the container'
    if body.get('mcp_servers'):
        return 'mcp_servers are contacted from outside the container'
    fallbacks = body.get('fallbacks')
    if fallbacks == 'default' or any(not same_model(item.get('model'), model) for item in fallbacks or []):
        return 'fallbacks would run another model'
    return None


def tokens(api, usage):
    """Sort one response's usage into the five priced kinds of token."""
    if api == 'claude':
        writes = usage.get('cache_creation_input_tokens') or 0
        long_writes = (usage.get('cache_creation') or {}).get('ephemeral_1h_input_tokens') or 0
        return {'input': usage.get('input_tokens') or 0, 'cached': usage.get('cache_read_input_tokens') or 0,
                'write_short': writes - long_writes, 'write_long': long_writes,
                'output': usage.get('output_tokens') or 0}
    if api == 'gemini':
        cached = usage.get('cachedContentTokenCount') or 0
        return {'input': (usage.get('promptTokenCount') or 0) - cached, 'cached': cached, 'write_short': 0, 'write_long': 0,
                'output': (usage.get('candidatesTokenCount') or 0) + (usage.get('thoughtsTokenCount') or 0)}
    if api == 'chat':
        prompt, details = usage.get('prompt_tokens') or 0, usage.get('prompt_tokens_details') or {}
        # Providers put the cached count in different places.
        cached = details.get('cached_tokens') or usage.get('prompt_cache_hit_tokens') or usage.get('cached_tokens') or 0
        writes = details.get('cache_write_tokens') or 0
        # Some leave reasoning out of the completion but not out of the total.
        output = max(usage.get('completion_tokens') or 0, (usage.get('total_tokens') or 0) - prompt)
        return {'input': prompt - cached - writes, 'cached': cached, 'write_short': writes, 'write_long': 0, 'output': output}
    details = usage.get('input_tokens_details') or {}
    cached, writes = details.get('cached_tokens') or 0, details.get('cache_write_tokens') or 0
    long_writes = (details.get('cache_write_tokens_details') or {}).get('ttl_12h_tokens') or 0
    return {'input': (usage.get('input_tokens') or 0) - cached - writes, 'cached': cached,
            'write_short': writes - long_writes, 'write_long': long_writes, 'output': usage.get('output_tokens') or 0}


def cost(count, price, *, fast=False, regional=False):
    """Dollars at list price. A prompt with more tokens than a tier's "above" pays that tier's prices."""
    prompt = sum(count.values()) - count['output']
    rates = ([price] + [tier for tier in price.get('tiers', []) if prompt > tier['above']])[-1]
    total = sum(count[kind] * rates[kind] for kind in count) / 1e6
    if fast:
        total *= price.get('fast', 1)
    return total * 1.1 if regional else total


class UsageReader:
    """Pick the usage and served model out of a response as it streams past."""

    def __init__(self, api, streaming):
        self.api, self.streaming = api, streaming
        self.buffer = b''
        self.usage, self.model, self.tier, self.complete = {}, None, None, False

    def feed(self, data):
        self.buffer += data
        if self.streaming:
            *lines, self.buffer = self.buffer.split(b'\n')
            for line in lines:
                if line.startswith(b'data:'):
                    try:
                        self.event(json.loads(line[5:]))
                    except ValueError:
                        pass

    def finish(self):
        if not self.streaming:
            try:
                answer = json.loads(self.buffer)
            except ValueError:
                return
            if self.api == 'gemini' and isinstance(answer, dict):
                self.event(answer)
            else:
                self.message(answer)
            self.complete = bool(self.usage)

    def message(self, message):
        if isinstance(message, dict):
            self.usage.update({k: v for k, v in (message.get('usage') or {}).items() if v is not None})
            self.model = message.get('model') or self.model
            self.tier = message.get('service_tier') or self.tier

    def event(self, event):
        kind = event.get('type')
        if self.api == 'claude':
            if kind == 'message_start':
                self.message(event['message'])
            elif kind == 'message_delta':
                # Its counts are totals for the message and replace the earlier ones.
                self.message(event)
            elif kind == 'message_stop':
                self.complete = True
        elif self.api == 'gemini':
            # Every event repeats the counts so far.
            self.usage.update(event.get('usageMetadata') or {})
            self.model = event.get('modelVersion') or self.model
            self.complete |= any(item.get('finishReason') for item in event.get('candidates') or [])
        elif self.api == 'chat':
            self.message(event)
            self.complete |= any(item.get('finish_reason') for item in event.get('choices') or [])
        elif kind in ('response.completed', 'response.incomplete', 'response.failed'):
            self.message(event['response'])
            self.complete = True


class Proxy(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True

    def __init__(self, socket_path, *, model, price, login, log, limit, upstream):
        self.model, self.price, self.login, self.limit = model, price, login, limit
        self.log = Path(log)
        self.upstream = urlsplit(upstream)
        self.lock = threading.Lock()
        self.spent = 0.0
        if self.log.exists():  # a resumed run
            self.spent = sum(json.loads(line).get('cost', 0) for line in self.log.read_text().splitlines())
        Path(socket_path).unlink(missing_ok=True)
        super().__init__(str(socket_path), Handler)

    def handle_error(self, request, client_address):
        if not isinstance(sys.exception(), ConnectionError):  # the agent hung up
            super().handle_error(request, client_address)

    def record(self, entry):
        with self.lock:
            self.spent += entry.get('cost', 0)
            entry['spent'] = round(self.spent, 6)
            with self.log.open('a') as stream:
                stream.write(json.dumps(entry) + '\n')
            if self.spent >= self.limit:
                (self.log.parent / 'limit-reached').touch()

    def connect(self):
        host, port = self.upstream.hostname or '', self.upstream.port
        if self.upstream.scheme == 'http':  # a server on this machine
            return http.client.HTTPConnection(host, port, timeout=3600)
        return http.client.HTTPSConnection(host, port, timeout=3600, context=ssl.create_default_context())


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server: Proxy  # pyright: ignore[reportIncompatibleVariableOverride]

    def address_string(self):
        return 'container'

    def log_message(self, format, *args):
        pass

    def refuse(self, entry, reason, status=403):
        entry.update(refused=reason, seconds=round(time.time() - entry['time'], 3))
        self.server.record(entry)
        body = json.dumps({'type': 'error', 'error': {'type': 'permission_error', 'message': reason}}).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        self.refuse({'time': time.time(), 'path': self.path}, 'not available in this environment', 404)

    do_HEAD = do_PUT = do_DELETE = do_PATCH = do_GET

    def _read_body(self):
        """Read the full HTTP request body, handling chunked transfer encoding."""
        if 'chunked' in self.headers.get('Transfer-Encoding', ''):
            data = b''
            while size := int(self.rfile.readline().split(b';')[0], 16):
                data += self.rfile.read(size)
                self.rfile.readline()
            self.rfile.readline()
            return data
        return self.rfile.read(int(self.headers.get('Content-Length', 0)))

    def _stream_response(self, response, kind, entry):
        """Forward an upstream response as chunked HTTP while tallying streamed token usage."""
        entry['status'] = response.status
        streaming = 'text/event-stream' in response.headers.get('Content-Type', '')
        reader = UsageReader(kind, streaming)
        self.send_response(response.status)
        for name, value in response.headers.items():
            if name.lower() not in HOP_HEADERS:
                self.send_header(name, value)
        self.send_header('Transfer-Encoding', 'chunked')
        self.end_headers()
        try:
            while data := response.read1(65536):
                reader.feed(data)
                self.wfile.write(b'%x\r\n%s\r\n' % (len(data), data))
                self.wfile.flush()
            self.wfile.write(b'0\r\n\r\n')
        except OSError as error:
            entry['interrupted'] = str(error)
            self.close_connection = True
        finally:
            reader.finish()
            if reader.usage:
                count = tokens(kind, reader.usage)
                fast = reader.usage.get('speed') == 'fast' or reader.tier in ('priority', 'fast')
                entry.update(served_model=reader.model, tokens=count, usage=reader.usage)
                if self.server.price:
                    entry['cost'] = cost(
                        count, self.server.price, fast=fast, regional=reader.usage.get('inference_geo') == 'us'
                    )
                if fast:
                    entry['fast'] = True
            if response.status == 200 and not reader.complete:
                entry['incomplete'] = True  # the provider may have billed more output than was seen
            entry['seconds'] = round(time.time() - entry['time'], 3)
            self.server.record(entry)

    def do_POST(self):
        """Validate model and tools, inject API credentials, forward upstream and log usage."""
        server = self.server
        entry = {'time': time.time(), 'path': self.path}
        data = self._read_body()
        path = urlsplit(self.path).path
        named = GEMINI_PATH.fullmatch(path)
        kind = 'gemini' if named else FORMATS.get(path)
        if kind is None:
            return self.refuse(entry, 'not available in this environment', 404)
        if server.spent >= server.limit:
            return self.refuse(entry, 'request refused')
        try:
            body = json.loads(data)
        except ValueError:
            return self.refuse(entry, 'the request body is not plain JSON', 400)
        entry['model'] = unquote(named[1]) if named else body.get('model')
        entry['session'] = self.headers.get('x-claude-code-session-id') or self.headers.get('session_id')
        if (reason := refusal(body, server.model, kind, entry['model'])):
            return self.refuse(entry, reason)

        if kind == 'chat' and body.get('stream') and not (body.get('stream_options') or {}).get('include_usage'):
            # Without this, a streamed answer does not say how many tokens it used.
            stream_options = {**(body.get('stream_options') or {}), 'include_usage': True}
            data = json.dumps(body | {'stream_options': stream_options}).encode()

        headers = {k: v for k, v in self.headers.items() if k.lower() not in HOP_HEADERS}
        try:
            credential = server.login.headers(kind)
        except (OSError, ValueError) as error:
            return self.refuse(entry, f'no sign-in: {type(error).__name__}', 502)
        auth_headers = ('x-api-key', 'x-goog-api-key', 'authorization')
        headers = {k: v for k, v in headers.items() if k.lower() not in auth_headers} | credential
        path = server.upstream.path + self.path.removeprefix('/v1')
        connection = server.connect()
        try:
            connection.request('POST', path, data, {**headers, 'Host': server.upstream.netloc})
            response = connection.getresponse()
        except OSError as error:
            connection.close()
            return self.refuse(entry, f'API unreachable: {error}', 502)

        try:
            self._stream_response(response, kind, entry)
        finally:
            connection.close()


class ProviderLogin:
    """One provider's key from OpenCode's sign-in file, or from the provider's usual environment variable."""

    def __init__(self, provider, names=(), path=None):
        self.provider, self.names, self.path = provider, names, Path(path or OPENCODE_LOGIN)

    def headers(self, kind):
        logins = json.loads(self.path.read_text()) if self.path.exists() else {}
        key = logins.get(self.provider, {}).get('key') or next((os.environ[name] for name in self.names if os.environ.get(name)), None)
        key = key or 'none'  # a server on this machine may need no key
        return {'claude': {'x-api-key': key}, 'gemini': {'x-goog-api-key': key}}.get(kind, {'authorization': f'Bearer {key}'})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--price', type=json.loads, required=True)
    parser.add_argument('--provider', required=True, help='whose key to use')
    parser.add_argument('--key-variable', action='append', default=[], help='environment variable that may hold the key')
    parser.add_argument('--login-file', help='self-test only: a stand-in for the file with the keys')
    parser.add_argument('--log', required=True)
    parser.add_argument('--limit', type=float, default=float('inf'))
    parser.add_argument('--upstream', required=True, help='the provider\'s address')
    args = parser.parse_args()
    login = ProviderLogin(args.provider, args.key_variable, args.login_file)
    server = Proxy(args.socket, model=args.model, price=args.price, login=login, log=args.log, limit=args.limit,
                   upstream=args.upstream)
    server.serve_forever()


if __name__ == '__main__':
    main()
