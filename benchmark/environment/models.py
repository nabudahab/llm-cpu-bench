"""Which models this machine can run today, asked from each agent program's own sign-in.

Nothing here names a model. Codex, Antigravity and OpenCode say themselves what
their sign-in may use. models.dev, a public list, gives the Claude models and the
API list prices. A new model appears as soon as they list it.

An offer is one model in one agent program:

  agent, model   what run.py takes as --agent and --model
  efforts        the reasoning settings it accepts; empty if it has none
  price          dollars per million tokens, or None if the public list has none
  route          OpenCode and Pi only: the provider, its address and the API's
                 format, from OpenCode's own model list
  catalog        Codex only: Codex's own description of the model
"""
import concurrent.futures
import json
import os
import re
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

import api_proxy
import signin

AGENTS_DIR = signin.AGENTS_DIR
PUBLIC_LIST = 'https://models.dev/api.json'
CACHE = Path.home() / '.cache/bench/models.dev.json'
OPENCODE_LOGIN = api_proxy.OPENCODE_LOGIN
# Addresses that OpenCode's list leaves out because its libraries know them.
ADDRESSES = {
    '@ai-sdk/anthropic': 'https://api.anthropic.com/v1', '@ai-sdk/openai': 'https://api.openai.com/v1',
    '@ai-sdk/google': 'https://generativelanguage.googleapis.com/v1beta', '@ai-sdk/xai': 'https://api.x.ai/v1',
    '@ai-sdk/groq': 'https://api.groq.com/openai/v1', '@ai-sdk/mistral': 'https://api.mistral.ai/v1',
    '@ai-sdk/cerebras': 'https://api.cerebras.ai/v1', '@ai-sdk/togetherai': 'https://api.together.xyz/v1',
    '@ai-sdk/deepinfra': 'https://api.deepinfra.com/v1/openai'}


def public_list():
    """models.dev's list, at most an hour old, or the last copy if it cannot be reached."""
    if not CACHE.exists() or time.time() - CACHE.stat().st_mtime > 3600:
        try:
            request = urllib.request.Request(PUBLIC_LIST, headers={'User-Agent': 'model-list/1.0'})
            data = urllib.request.urlopen(request, timeout=30).read()
            json.loads(data)
            CACHE.parent.mkdir(parents=True, exist_ok=True)
            partial = CACHE.with_suffix(f'.{os.getpid()}')
            partial.write_bytes(data)
            partial.replace(CACHE)
        except (OSError, ValueError):
            if not CACHE.exists():
                return {}
    return json.loads(CACHE.read_text())


def rates(cost, provider):
    """The public list's prices in the five kinds of token that api_proxy.tokens counts."""
    if not cost or cost.get('input') is None or cost.get('output') is None:
        return None

    def kinds(part):
        write = part.get('cache_write') or part['input']
        # The list has only the short-lived cache write. Anthropic's one-hour write costs twice the input,
        # OpenAI's twelve-hour write twice the short one.
        if provider == 'anthropic':
            long_write = 2 * part['input']
        elif provider == 'openai' and part.get('cache_write'):
            long_write = 2 * write
        else:
            long_write = write
        cached = part.get('cache_read')
        return {
            'input': part['input'],
            'cached': part['input'] if cached is None else cached,
            'write_short': write,
            'write_long': long_write,
            'output': part['output'],
        }

    price = kinds(cost)
    tiers = sorted((tier for tier in cost.get('tiers') or [] if tier.get('tier', {}).get('type') == 'context'),
                   key=lambda tier: tier['tier']['size'])
    if tiers:
        price['tiers'] = [{'above': tier['tier']['size'], **kinds(tier)} for tier in tiers]
    return price


def listed(provider, model):
    """The public list's entry for a model."""
    return public_list().get(provider, {}).get('models', {}).get(model) or {}


def price(provider, model):
    """Return the five-bucket token price dictionary for (provider, model), or None."""
    entry = listed(provider, model)
    found = rates(entry.get('cost'), provider)
    fast = ((entry.get('experimental') or {}).get('modes') or {}).get('fast', {}).get('cost') or {}
    if found and found['input'] and fast.get('input'):
        found['fast'] = fast['input'] / found['input']
    return found


def output_of(command, env=None):
    """Run a model-listing CLI command and return stdout, raising OSError on failure."""
    done = subprocess.run(
        command, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=90, check=False,
        cwd=tempfile.gettempdir(), env=env,
    )
    if done.returncode:
        raise OSError((done.stderr or done.stdout).strip()[-300:] or f'exit code {done.returncode}')
    return done.stdout


def claude():
    """Yield Anthropic tool-calling models from models.dev."""
    # Claude Code has no command that lists models, so this asks the public list.
    entries = public_list().get('anthropic', {}).get('models', {}).values()
    for item in sorted(entries, key=lambda item: item.get('release_date') or '', reverse=True):
        if item.get('tool_call'):
            efforts = next(
                (option['values'] for option in item.get('reasoning_options') or [] if option['type'] == 'effort'), []
            )
            yield {'model': item['id'], 'price': price('anthropic', item['id']), 'efforts': efforts}


def codex():
    """Yield models reported by Codex's local sign-in."""
    for item in json.loads(output_of([AGENTS_DIR / 'codex/bin/codex', 'debug', 'models']))['models']:
        if item['slug'] != 'codex-auto-review':  # Codex's own helper
            yield {
                'model': item['slug'],
                'price': price('openai', item['slug']),
                'catalog': item,
                'efforts': [level['effort'] for level in item.get('supported_reasoning_levels') or []],
            }


def antigravity():
    """Yield models and effort levels reported by an Antigravity that is signed in under BENCH_ANTIGRAVITY_HOME."""
    home = os.environ.get('BENCH_ANTIGRAVITY_HOME')
    if not home:
        raise LookupError('BENCH_ANTIGRAVITY_HOME does not name a home folder in which Antigravity is signed in')
    found, order = {}, ['low', 'medium', 'high', 'xhigh', 'max']
    for line in output_of([AGENTS_DIR / 'antigravity', 'models'], env={**os.environ, 'HOME': home}).splitlines():
        # One line per model and effort: model-name-high<tab>Model Name (High). Orchestrators run several models.
        name, tab, _ = line.partition('\t')
        if tab and 'orchestrator' not in name:
            model, _, effort = name.rpartition('-')
            if effort not in order:
                model, effort = name, None
            found.setdefault(model, []).extend([effort] if effort else [])
    for model, efforts in found.items():
        yield {
            'model': model,
            'efforts': sorted(efforts, key=order.index),
            'price': price('google', model) or price('anthropic', model),
        }


def opencode():
    """Yield API-key-backed tool-calling models discovered via OpenCode."""
    text, decoder = output_of([AGENTS_DIR / 'opencode', 'models', '--verbose']), json.JSONDecoder()
    logins = json.loads(OPENCODE_LOGIN.read_text()) if OPENCODE_LOGIN.exists() else {}
    some = False
    for match in re.finditer(r'^\S+/\S+\n(?=\{)', text, re.MULTILINE):
        item = decoder.raw_decode(text, match.end())[0]
        provider, api, able = item['providerID'], item['api'], item['capabilities']
        address = api.get('url') or ADDRESSES.get(api.get('npm'))
        if not (able['toolcall'] and able['output']['text'] and address):
            continue
        login, variables = logins.get(provider), public_list().get(provider, {}).get('env') or []
        if login and login['type'] != 'api':  # an account sign-in, which only OpenCode itself can renew
            continue
        # OpenCode's free models answer only OpenCode's own connection, not one that passes through the proxy.
        if not login and provider == 'opencode' and not any(os.environ.get(name) for name in variables):
            continue
        some = True
        yield {
            'model': f'{provider}/{item["id"]}',
            'efforts': list(item.get('variants') or {}),
            'price': price(provider, item['id']),
            'route': {
                'provider': provider, 'id': api['id'], 'url': address, 'npm': api['npm'], 'name': item['name'],
                'limit': item['limit'], 'variants': item.get('variants') or {}, 'reasoning': able['reasoning'],
                'image': able['input']['image'], 'temperature': able['temperature'],
                'interleaved': able['interleaved'], 'env': variables,
            },
        }
    if not some:
        raise LookupError('no provider with a key; add one with "opencode auth login"')


SOURCES = {'claude': claude, 'codex': codex, 'antigravity': antigravity, 'opencode': opencode, 'pi': opencode}


def offers(agents):
    """Every offer of these agent programs, and for each program that did not answer, why."""
    found, problems = [], {}
    public_list()  # once, before the threads need it
    with concurrent.futures.ThreadPoolExecutor() as pool:
        waiting = {source: pool.submit(lambda source=source: list(source())) for source in {SOURCES[agent] for agent in agents}}
        for agent in agents:
            try:
                found += [{'agent': agent, **offer} for offer in waiting[SOURCES[agent]].result()]
            except (OSError, ValueError, LookupError, StopIteration, subprocess.SubprocessError) as error:
                problems[agent] = str(error) if type(error) is LookupError else f'{type(error).__name__}: {error}'
    return found, problems


def table(found):
    """The offers as numbered lines."""
    rows = []
    for number, offer in enumerate(found, 1):
        cost = offer['price']
        rows.append((str(number), offer['agent'], offer['model'],
                     'no public price' if cost is None else f'${cost["input"]:g} / ${cost["output"]:g}', ' '.join(offer['efforts']) or '-'))
    widths = [max(map(len, column)) for column in zip(*rows)]
    return '\n'.join('  '.join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip() for row in rows)
