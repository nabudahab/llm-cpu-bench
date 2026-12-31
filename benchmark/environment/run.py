#!/usr/bin/env python3
"""Prepare, start and resume contestant runs in the isolated container.

  run.py models [WORDS...] [--agent claude|codex|antigravity|opencode|pi]
        List the models that this machine's sign-ins offer now, with their list
        prices for input and output and their effort settings.
  run.py open NAME [--track cpu|codesign] [--agent AGENT] [--model MODEL] [--effort EFFORT]
        Open the agent's own screen inside the container, in this terminal, and
        type any prompt. Creates the run if it is new, and continues it if not.
        Without --model it shows the list and asks.
  run.py prepare NAME [the same options]
        Create the run's folder: workspace, agent home, settings and logs.
        Contacts no model.
  run.py start NAME --approved
        Send the track's PROMPT.md once and wait for the agent to finish. The
        agent's sign-in comes from the folder that BENCH_LOGINS names.
  run.py resume NAME --approved
        After a rate limit or crash: continue the same session with "Continue".
  run.py shell NAME [COMMAND...]
        Open a shell, or run a command, in the run's container without any API.
  run.py status NAME
        Show the cost, tokens, checkpoints and CPU time so far.

Each run lives in its own folder under --runs (default: bench-runs
beside this project):

  workspace/   the contestant's Prism checkout, with practice/
  home/        the agent's home directory, with its session transcripts
  logs/        tunnel.jsonl or requests.jsonl, checkpoints.jsonl, compute.json, vivado.json, agent.jsonl, run.json,
               jobs.json and jobs/ with the cloud jobs, and load.json,
               how much other programs on this machine slowed the run

The container sees only the image, workspace/ and home/. It has no network.
Vivado and other heavy work run on Google Cloud, through the command "compute"
in the container and jobs.py outside it, and in the same container there. Claude Code, Codex and Antigravity get the sign-in that signin.py gives them and reach only
their own service, through tunnel.py, which cannot read what they send. OpenCode
and Pi reach one provider through api_proxy.py, which adds the API key.
A run's cost is recorded as its tokens at the list price of the day it was
prepared, plus all the CPU time used inside the container and by its jobs at the fixed price in
prices.json. It never stops a run.
"""
import argparse
import contextlib
import datetime
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

import jobs
import models
import signin
import slowdown
import usage

HERE = Path(__file__).resolve().parent
QUEUE = Path.home() / '.local/bin/compute'
PROJECT = HERE.parent
IMAGE = HERE / 'image/rootfs'
# Each track's prompt, starting folder (built by build_start.sh) and limit on active days.
TRACKS = {'cpu': (PROJECT / 'PROMPT.md', HERE / 'start', None),
          'codesign': (PROJECT / 'codesign/PROMPT.md', HERE / 'start-codesign', 7)}
TRACKS = {name: track for name, track in TRACKS.items() if track[0].exists()}
START = TRACKS['cpu'][1]
# All the runs on one machine share this much memory, so that together they cannot take it down.
MEMORY_LIMIT = min(48 << 30, os.sysconf('SC_PAGE_SIZE') * os.sysconf('SC_PHYS_PAGES') * 3 // 4)
RUN_MEMORY = 8 << 30  # for one run on this machine; the prompt names it
# A run is paused while the disk has less than the first, until it has more than the second.
DISK_LOW, DISK_ENOUGH = 4 << 30, 8 << 30
AGENTS = tuple(models.SOURCES)
# Pi's name for the API format of each library that OpenCode uses. The rest speak OpenAI's chat format.
PI_FORMATS = {'@ai-sdk/anthropic': 'anthropic-messages', '@ai-sdk/openai': 'openai-responses', '@ai-sdk/google': 'google-generative-ai'}
# What each program asks on its first start, answered.
CLAUDE_STATE = {'hasCompletedOnboarding': True, 'theme': 'dark',
                'projects': {'/work/prism': {'hasTrustDialogAccepted': True, 'hasCompletedProjectOnboarding': True}}}
# Antigravity's tools that reach the internet from Google's side are turned off by a deny rule and by this hook.
ANTIGRAVITY_SETTINGS = {'trustedWorkspaces': ['/work/prism'], 'permissions': {'deny': ['read_url(*)', 'execute_url(*)', 'download_url(*)']}}
ANTIGRAVITY_HOOKS = (HERE / 'container/antigravity_hooks.json', '/home/agent/.gemini/config/hooks.json')


def now():
    """Return the current local timestamp in ISO-8601 format to the second."""
    return datetime.datetime.now().astimezone().isoformat(timespec='seconds')


def sha256(path):
    """Return the hex SHA-256 digest of a file."""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


SETTINGS = {
    'HOME': '/home/agent',
    'USER': 'agent',
    'PATH': '/usr/local/bin:/usr/bin:/bin',
    'LANG': 'C.UTF-8',
    'SHELL': '/bin/bash',
    'TERM': 'dumb',
    'CROSS_COMPILE': '/opt/riscv-gcc/bin/riscv-none-elf-',
    'CXX': 'g++-13',
    'SPIKE_ROOT': '/opt/spike/include',
    'SPIKE_LIB': '/opt/spike/lib',
    'JOBS': str(jobs.CPU),  # Prism's builds would otherwise use every CPU of the machine
    'PLATFORMIO_CORE_DIR': '/home/agent/.platformio',
    'PLATFORMIO_SETTING_ENABLE_TELEMETRY': 'no',
}


def container(run, api_directory, command, environment=(), *, workspace=None, mounts=(), terminal=False):
    """The bwrap command line for one process tree inside the container.

    The evaluator reuses it with its own workspace and read-only mounts.
    """
    line = [
        'bwrap', '--ro-bind', IMAGE, '/', '--dev', '/dev', '--proc', '/proc',
        '--tmpfs', '/tmp', '--tmpfs', '/run',
        '--bind', workspace or run / 'workspace', '/work/prism',
        '--bind', run / 'home', '/home/agent',
    ]
    for source, target in mounts:
        line += ['--ro-bind', source, target]
    if api_directory:
        line += ['--ro-bind', api_directory, '/run/api']
    line += [
        '--unshare-all', '--uid', '1000', '--gid', '1000', '--hostname', 'bench',
        '--die-with-parent', *([] if terminal else ['--new-session']),
        '--clearenv', '--chdir', '/work/prism',
    ]
    settings = {**SETTINGS, **dict(environment)}
    for name, value in settings.items():
        line += ['--setenv', name, value]
    return [str(item) for item in (*line, *command)]


def agent_environment(agent, model, effort):
    """Return container environment variables that pin agent to model, effort and proxy."""
    if agent == 'codex':
        return {'CODEX_HOME': '/home/agent/.codex', 'HTTPS_PROXY': 'http://127.0.0.1:8080'}
    if agent == 'antigravity':
        return {'HTTPS_PROXY': 'http://127.0.0.1:8080'}
    if agent == 'opencode':
        return {'OPENCODE_DISABLE_MODELS_FETCH': '1', 'OPENCODE_DISABLE_AUTOUPDATE': '1', 'OPENCODE_DISABLE_LSP_DOWNLOAD': '1'}
    if agent == 'pi':
        return {'PI_OFFLINE': '1', 'PI_TELEMETRY': '0'}
    return {
        'HTTPS_PROXY': 'http://127.0.0.1:8080',
        # Every model name that Claude Code can choose by itself means the run's model.
        'ANTHROPIC_MODEL': model, 'ANTHROPIC_DEFAULT_FABLE_MODEL': model, 'ANTHROPIC_DEFAULT_OPUS_MODEL': model,
        'ANTHROPIC_DEFAULT_SONNET_MODEL': model, 'ANTHROPIC_DEFAULT_HAIKU_MODEL': model,
        'CLAUDE_CODE_SUBAGENT_MODEL': model, **({'CLAUDE_CODE_EFFORT_LEVEL': effort} if effort else {}),
        'CLAUDE_CODE_DISABLE_REFUSAL_FALLBACK': '1', 'CLAUDE_CODE_DISABLE_MODEL_ACCESS_FALLBACK': '1',
        'CLAUDE_CODE_DISABLE_ADVISOR_TOOL': '1', 'CLAUDE_CODE_DISABLE_FAST_MODE': '1',
        'CLAUDE_CODE_DISABLE_NONESSENTIAL_TRAFFIC': '1', 'DISABLE_AUTOUPDATER': '1',
        'CLAUDE_CODE_DISABLE_OFFICIAL_MARKETPLACE_AUTOINSTALL': '1', 'ENABLE_CLAUDEAI_MCP_SERVERS': 'false',
        'CLAUDE_CODE_DISABLE_WEB_FETCH': '1', 'CLAUDE_CODE_DISABLE_AUTO_MEMORY': '1',
        # Vivado runs for longer than Claude Code's usual limits on background work.
        'CLAUDE_CODE_PRINT_BG_WAIT_CEILING_MS': '0', 'BASH_MAX_TIMEOUT_MS': '43200000',
    }


CODEX_CONFIG = '''\
model = "{model}"
{catalog}{effort}cli_auth_credentials_store = "file"
approval_policy = "never"
sandbox_mode = "danger-full-access"
web_search = "disabled"
check_for_update_on_startup = false

[agents]
default_subagent_model = "{model}"
{helper_effort}
[analytics]
enabled = false

[projects."/work/prism"]
trust_level = "trusted"

[features]
apps = false
memories = false
remote_plugin = false
'''


def _write_pi_settings(run, home, model, effort, offer, route):
    """Write Pi's settings.json and models.json, adding a model record if Pi does not know it."""
    kind = PI_FORMATS.get(route['npm'], 'openai-completions')
    base_url = 'http://127.0.0.1:8080' + ('' if kind == 'anthropic-messages' else '/v1')
    provider: dict[str, Any] = {'baseUrl': base_url, 'api': kind, 'apiKey': 'held-outside-the-container'}
    (home / '.pi/agent').mkdir(parents=True)
    (home / '.pi/agent/settings.json').write_text(json.dumps({
        'defaultProvider': route['provider'],
        'defaultModel': route['id'],
        'defaultProjectTrust': 'always',
        'httpIdleTimeoutMs': 'disabled',
        **({'defaultThinkingLevel': effort} if effort else {}),
    }))
    settings = home / '.pi/agent/models.json'
    settings.write_text(json.dumps({'providers': {route['provider']: provider}}))
    known = subprocess.run(
        container(run, None, ['pi', '--list-models', route['id']], agent_environment('pi', model, effort).items()),
        capture_output=True, text=True, check=False,
    ).stdout
    # Pi's own description of a model holds more than this one, which is for models newer than the program.
    if not any(line.split()[:2] == [route['provider'], route['id']] for line in known.splitlines()):
        provider['models'] = [{
            'id': route['id'],
            'name': route['name'],
            'reasoning': bool(offer['efforts']),
            'input': ['text', *(['image'] if route['image'] else [])],
            'thinkingLevelMap': {
                level: level if level in offer['efforts'] else None
                for level in ('minimal', 'low', 'medium', 'high', 'xhigh', 'max')
            },
            'contextWindow': route['limit']['context'],
            'maxTokens': route['limit']['output'],
        }]
        # Say how the model takes its effort; Pi would otherwise send some models a number of tokens instead.
        variant = route['variants'].get(effort) or {}
        if 'effort' in variant:
            provider['models'][0]['compat'] = {'forceAdaptiveThinking': True}
        if 'thinkingLevel' in variant.get('thinkingConfig', {}):
            provider['models'][0]['compat'] = {'thinkingConfig': 'level'}
        settings.write_text(json.dumps({'providers': {route['provider']: provider}}, indent=1))


def write_settings(run, args, offer):
    """The agent program's settings: the run's model, no internet tools and no questions on the first start."""
    home, model, effort, route = run / 'home', args.model, args.effort, offer.get('route')
    if args.agent == 'claude':
        (home / '.claude').mkdir()
        (home / '.claude/settings.json').write_text('{"skipDangerousModePermissionPrompt": true}\n')
        (home / '.claude.json').write_text(json.dumps(CLAUDE_STATE))
    if args.agent == 'codex':
        (home / '.codex').mkdir()
        catalog = offer.get('catalog')
        if catalog:  # Codex's description of the model today; the program's own copy is as old as the program
            (home / '.codex/model.json').write_text(json.dumps({'models': [catalog | {'upgrade': None}]}))
        (home / '.codex/config.toml').write_text(CODEX_CONFIG.format(
            model=model,
            catalog='model_catalog_json = "/home/agent/.codex/model.json"\n' if catalog else '',
            effort=f'model_reasoning_effort = "{effort}"\n' if effort else '',
            helper_effort=f'default_subagent_reasoning_effort = "{effort}"\n' if effort else '',
        ))
    if args.agent == 'antigravity':
        folder = home / '.gemini/antigravity-cli'
        (folder / 'cache').mkdir(parents=True)
        (home / '.gemini/config').mkdir()
        (folder / 'settings.json').write_text(json.dumps(ANTIGRAVITY_SETTINGS))
        # Skips the first-start page, which asks to share data with Google.
        (folder / 'cache/onboarding.json').write_text(json.dumps(dict.fromkeys(
            ('consumerOnboardingComplete', 'enterpriseOnboardingComplete', 'onboardingComplete'), True
        )))
    if args.agent == 'opencode':
        name = model.removeprefix(route['provider'] + '/')
        entry = {
            'id': route['id'], 'name': route['name'], 'reasoning': route['reasoning'], 'tool_call': True,
            'attachment': route['image'], 'temperature': route['temperature'], 'interleaved': route['interleaved'],
            'limit': route['limit'],
            'modalities': {'input': ['text', *(['image'] if route['image'] else [])], 'output': ['text']},
            'provider': {'npm': route['npm'], 'api': 'http://127.0.0.1:8080/v1'},
            'options': route['variants'].get(effort, {}),
        }
        (home / '.config/opencode').mkdir(parents=True)
        (home / '.config/opencode/opencode.json').write_text(json.dumps({
            'model': model, 'small_model': model, 'enabled_providers': [route['provider']],
            'share': 'disabled', 'autoupdate': False,
            'permission': {'*': 'allow', 'webfetch': 'deny', 'websearch': 'deny'},
            'provider': {route['provider']: {
                'npm': route['npm'], 'models': {name: entry},
                'options': {
                    'baseURL': 'http://127.0.0.1:8080/v1', 'apiKey': 'held-outside-the-container',
                    'timeout': False, 'headerTimeout': False, 'chunkTimeout': False,
                },
            }},
        }, indent=1))
    if args.agent == 'pi':
        _write_pi_settings(run, home, model, effort, offer, route)


def agent_command(state, message, resuming):
    """The agent's command line; the message arrives on standard input."""
    if state['agent'] == 'claude':
        line = ['claude', '-p', '--model', state['model'], *effort_option(state), '--output-format', 'stream-json', '--verbose',
                '--dangerously-skip-permissions', '--disallowedTools', 'WebSearch,WebFetch']
        return line + (['--resume', state['session']] if resuming else ['--session-id', state['session']])
    if state['agent'] == 'antigravity':
        return ['antigravity', '--no-server', '--model', state['model'], *effort_option(state), '--output-format', 'stream-json',
                '--dangerously-skip-permissions', *(['--continue'] if resuming else []), '-p',
                message]
    if state['agent'] == 'opencode':
        return ['opencode', 'run', '--format', 'json', '--model', state['model'], *(['--continue'] if resuming else [])]
    if state['agent'] == 'pi':
        return ['pi', '--print', '--mode', 'json', '--session-id', state['session']]
    line = ['codex', 'exec', *(['resume', state['session']] if resuming else []), '--json',
            '--dangerously-bypass-approvals-and-sandbox', '-']
    return line


def effort_option(state):
    return ['--effort', state['effort']] if state['effort'] else []


def begun(run, state):
    """Whether the agent program has a conversation to continue."""
    home = run / 'home'
    if state['agent'] == 'codex':
        return any(home.glob('.codex/sessions/**/*.jsonl'))
    if state['agent'] == 'opencode':
        return (home / '.local/share/opencode/opencode.db').exists()
    pattern = {'claude': f'.claude/projects/*/{state["session"]}.jsonl', 'antigravity': '.gemini/antigravity-cli/conversations/*',
               'pi': f'.pi/agent/sessions/**/*{state["session"]}*'}[state['agent']]
    return any(home.glob(pattern))


def screen_command(run, state):
    """The agent program with its own screen; continues the run's conversation if there is one."""
    model, continuing = state['model'], begun(run, state)
    if state['agent'] == 'opencode':
        return ['opencode', '--model', model, *(['--continue'] if continuing else [])]
    if state['agent'] == 'pi':
        return ['pi', '--session-id', state['session']]
    if state['agent'] == 'claude':
        return ['claude', '--model', model, *effort_option(state), '--dangerously-skip-permissions', '--disallowedTools',
                'WebSearch,WebFetch', '--resume' if continuing else '--session-id', state['session']]
    if state['agent'] == 'codex':
        return ['codex', *(['resume', '--last'] if continuing else []), '--dangerously-bypass-approvals-and-sandbox']
    return ['antigravity', '--no-server', '--model', model, *effort_option(state), '--dangerously-skip-permissions',
            *(['--continue'] if continuing else [])]


def save(run, state):
    (run / 'logs/run.json').write_text(json.dumps(state, indent=2) + '\n')


def load(run):
    path = run / 'logs/run.json'
    if not path.exists():
        sys.exit(f'{run}: no such run; use prepare first')
    return json.loads(path.read_text())


def find_offers(args):
    """What the sign-ins offer now, for --agent or for all agent programs."""
    print('Asking each sign-in for its models ...', file=sys.stderr)
    found, problems = models.offers([args.agent] if args.agent else list(AGENTS))
    for agent, problem in problems.items():
        print(f'{agent}: no list ({problem})', file=sys.stderr)
    return found


def matching(found, words):
    return [offer for offer in found if all(word.lower() in f'{offer["agent"]} {offer["model"]}'.lower() for word in words)]


def ask(found):
    """Let the operator pick one offer: words narrow the list, a number picks from it."""
    shown = found
    while True:
        print(models.table(shown))
        answer = input('Number, or part of a name (empty shows all): ').strip()
        if answer.isdecimal() and 1 <= int(answer) <= len(shown):
            return shown[int(answer) - 1]
        shown = matching(found, answer.split())
        if not shown:
            print(f'nothing matches {answer!r}')
            shown = found


def choose(args):
    """Settle the run's agent, model and effort, and return the offer."""
    asking = not args.model
    if asking and not sys.stdin.isatty():
        sys.exit('name a --model; "run.py models" lists them')
    if args.offer:
        found = [args.offer]
    else:
        found = find_offers(args)
        if args.model:
            found = [offer for offer in found if offer['model'] == args.model]
    if not found:
        sys.exit(f'{args.model or "no model"}: not offered by {args.agent or "any sign-in"} now; see "run.py models"')
    if not asking and len(found) > 1:
        sys.exit(f'{args.model} is offered by {", ".join(offer["agent"] for offer in found)}; add --agent')
    offer = ask(found) if asking else found[0]
    args.agent, args.model, efforts = offer['agent'], offer['model'], offer['efforts']
    if asking and not args.effort and efforts:
        args.effort = input(f'Effort: {", ".join(efforts)}{" (empty: high)" if "high" in efforts else ""}: ').strip() or None
    if not args.effort and 'high' in efforts:
        args.effort = 'high'
    if (args.effort or efforts) and args.effort not in efforts:
        sys.exit(f'{args.model}: choose an --effort from {", ".join(efforts)}' if efforts else f'{args.model} has no effort setting')
    return offer


def prepare(run, args):
    offer = choose(args)
    prompt, start, _ = TRACKS[args.track]
    for path, builder in ((IMAGE, 'build_image.sh'), (start, f'build_start.sh {args.track}')):
        if not path.is_dir():
            sys.exit(f'{path} is missing; run {builder}')
    run.mkdir(parents=True)
    for name in ('logs', 'home'):
        (run / name).mkdir()
    shutil.copytree(start, run / 'workspace', symlinks=True)
    # Tools on this machine may have added refs to the starting folder; keep the one commit.
    git = ['git', '-C', run / 'workspace']
    refs = subprocess.run([*git, 'for-each-ref', '--format=%(refname)'], capture_output=True, text=True, check=True).stdout.split()
    for ref in refs:
        if ref not in ('refs/heads/main', 'refs/tags/start'):
            subprocess.run([*git, 'update-ref', '-d', ref], check=True)
    if len(refs) > 2:
        subprocess.run([*git, 'gc', '--quiet', '--prune=now'], check=True)
    shutil.copytree(IMAGE / 'opt/platformio-home', run / 'home/.platformio', symlinks=True)
    write_settings(run, args, offer)
    state = {
        'name': args.name, 'track': args.track, 'agent': args.agent, 'model': args.model, 'effort': args.effort,
        # Codex names its session itself; Antigravity and OpenCode continue the latest one.
        'session': {'codex': None, 'antigravity': 'latest', 'opencode': 'latest'}.get(args.agent, str(uuid.uuid4())),
        'route': offer.get('route'), 'agent_version': agent_version(run, args.agent),
        'prompt_sha256': sha256(prompt),
        'start_commit': (start / '.git/refs/tags/start').read_text().strip(),
        'price': offer['price'], 'price_source': models.PUBLIC_LIST, 'price_read_on': now(),
        'cpu_hour_price': json.loads((HERE / 'prices.json').read_text())['cpu_hour'],
        'prepared': now(), 'segments': [], 'status': 'prepared'}
    save(run, state)
    print(f'{run}: ready for {args.agent} {state["agent_version"]} with {args.model}' + (f' at {args.effort} effort' if args.effort else ''))
    if offer['price'] is None:
        print('The public list has no price for this model, so its tokens are counted without a cost.')


def agent_version(run, agent):
    done = subprocess.run(container(run, None, [agent, '--version'], agent_environment(agent, '', None).items()), capture_output=True, text=True, check=True)
    return (done.stdout.strip() or done.stderr.strip()).splitlines()[-1]


def processes(root):
    """CPU seconds of every live Vivado process under one process tree. Also marks the agent's commands to end first if memory runs out."""
    children, names, seconds = {}, {}, {}
    tick = os.sysconf('SC_CLK_TCK')
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            try:
                text = (entry / 'stat').read_text()
            except OSError:
                continue
            name, fields = text[text.index('(') + 1:text.rindex(')')], text[text.rindex(')') + 2:].split()
            pid = int(entry.name)
            children.setdefault(int(fields[1]), []).append(pid)
            names[pid] = name
            seconds[pid] = (int(fields[19]), (int(fields[11]) + int(fields[12])) / tick)  # start time, CPU time
    found, queue = {}, [(root, True)]
    while queue:
        pid, kept = queue.pop()
        queue += [(child, kept and (names.get(pid) == 'bwrap' or part_of_agent(child, names[child]))) for child in children.get(pid, [])]
        if not kept:
            end_first(pid)
        if names.get(pid) == 'vivado':
            found[f'{pid}-{seconds[pid][0]}'] = seconds[pid][1]
    return found


def part_of_agent(pid, name):
    """Whether a child of the agent program belongs to it, and is not a command that it runs."""
    if name in {*AGENTS, 'node', 'MainThread'}:
        return True
    try:
        return b'/opt/agents/api_bridge.py' in Path(f'/proc/{pid}/cmdline').read_bytes()
    except OSError:
        return True


def end_first(pid):
    """If memory runs out, Linux ends this process before any agent program."""
    path = Path(f'/proc/{pid}/oom_score_adj')
    with contextlib.suppress(OSError):
        if int(path.read_text()) < 900:
            path.write_text('900')


def scope_folder(pid, unit):
    """The cgroup folder of the run's systemd scope, or None before or after it exists."""
    try:
        scope = re.search(r'^0::/(.+)$', Path(f'/proc/{pid}/cgroup').read_text(), re.M)
        if not scope or not scope[1].endswith(f'/{unit}'):
            return None
    except OSError:
        return None
    return Path('/sys/fs/cgroup') / scope[1]


def cpu_seconds(folder):
    """CPU time of everything that ever ran in a scope."""
    usage = dict(line.split() for line in (folder / 'cpu.stat').read_text().splitlines())
    return int(usage['usage_usec']) / 1e6


def compute(logs):
    """CPU seconds of each segment of a run, by the segment's number."""
    path = logs / 'compute.json'
    return json.loads(path.read_text()) if path.exists() else {}


def vivado_runs(run):
    """How many Vivado runs exited without and with an error, or None for a run whose container did not record them."""
    path, found = run / 'home/.vivado-runs', []
    if path.exists():
        found.append(jobs.vivado_runs(path.read_text(errors='replace')))
    if (run / 'logs/jobs.json').exists():
        found.append(jobs.totals(run / 'logs')['vivado_runs'])
    return {key: sum(counts[key] for counts in found) for key in ('completed', 'failed')} if found else None


def other_work(logs, elapsed, cloud):
    """Hours that other work on the machines cost the run, or None for a run that did not measure them."""
    path = logs / 'load.json'
    if not path.exists():
        return None
    here = sum(segment['slowed_seconds'] for segment in json.loads(path.read_text()).values())
    lost = cloud['held_seconds'] + cloud['slowed_seconds'] + here
    return {key: round(seconds / 3600, 3) for key, seconds in (
        ('waited_hours', cloud['held_seconds']), ('queued_hours', cloud['queue_seconds']), ('slowed_cloud_hours', cloud['slowed_seconds']),
        ('slowed_here_hours', here), ('elapsed_without_hours', max(0.0, elapsed - lost)))}


def active_seconds(state):
    return sum((datetime.datetime.fromisoformat(s.get('ended', now())) -
                datetime.datetime.fromisoformat(s['started'])).total_seconds() for s in state['segments'])


class Watch:
    """Log checkpoints and CPU time while the agent works."""

    def __init__(self, run, state, unit):
        self.run, self.logs, self.unit = run, run / 'logs', unit
        self.compute, self.segment = compute(self.logs), str(len(state['segments']))
        self.cpu_hour_price, self.meter, self.paused = state['cpu_hour_price'], usage.Meter(run, state), None
        path = self.logs / 'checkpoints.jsonl'
        self.seen = {}
        for line in path.read_text().splitlines() if path.exists() else ():
            entry = json.loads(line)
            self.seen[entry['checkpoint']] = entry['files']
        path = self.logs / 'vivado.json'
        self.vivado = json.loads(path.read_text()) if path.exists() else {}
        path = self.logs / 'load.json'
        self.load, self.meter_here = json.loads(path.read_text()) if path.exists() else {}, None

    def spent(self):
        """Dollars so far, for tokens and CPU time."""
        tokens = sum(entry.get('cost', 0) for entry in self.meter.entries())
        seconds = sum(self.compute.values()) + jobs.totals(self.logs)['cpu_seconds']
        return round(tokens + seconds / 3600 * self.cpu_hour_price, 6)

    def guard_disk(self):
        """Stop the run's programs while the disk is nearly full, so that they cannot fill it. They go on when there is room."""
        free = shutil.disk_usage(self.run).free
        if (free < DISK_LOW and not self.paused) or (free > DISK_ENOUGH and self.paused):
            self.paused = None if self.paused else now()
            subprocess.run(['systemctl', '--user', 'freeze' if self.paused else 'thaw', self.unit], check=False)
            with (self.logs / 'paused.jsonl').open('a') as stream:
                stream.write(json.dumps({'time': now(), 'free_bytes': free, 'paused': bool(self.paused)}) + '\n')

    def poll(self, pid):
        self.guard_disk()
        with contextlib.suppress(OSError):  # the scope can end at any moment
            if folder := scope_folder(pid, self.unit):
                self.compute[self.segment] = cpu_seconds(folder)
                (self.logs / 'compute.json').write_text(json.dumps(self.compute))
                self.meter_here = self.meter_here or slowdown.Meter(folder)
                self.meter_here.sample()
                self.load[self.segment] = self.meter_here.result()
                (self.logs / 'load.json').write_text(json.dumps(self.load))
        for key, seconds in processes(pid).items():
            self.vivado[key] = max(seconds, self.vivado.get(key, 0))
        (self.logs / 'vivado.json').write_text(json.dumps(self.vivado))
        for folder in sorted((self.run / 'workspace').glob('checkpoints/[0-9]*')):
            files = {}
            for path in sorted(folder.rglob('*')):
                if path.is_file() and not path.is_symlink():
                    status = path.stat()
                    files[str(path.relative_to(folder))] = [status.st_size, status.st_mtime]
            if files and files != self.seen.get(folder.name):
                self.seen[folder.name] = files
                with (self.logs / 'checkpoints.jsonl').open('a') as stream:
                    stream.write(json.dumps({'time': now(), 'checkpoint': folder.name, 'cost': self.spent(),
                                             'files': files}) + '\n')


def ended_well(agent, path, offset):
    """Whether the agent program says that its model finished, and not that a usage limit or an error stopped it."""
    with path.open('rb') as stream:
        stream.seek(offset)
        events = []
        for line in stream:
            with contextlib.suppress(ValueError):
                events.append(json.loads(line))
    if agent == 'antigravity':
        results = [event['result'].get('status') for event in events if event.get('event') == 'result']
        return bool(results) and results[-1] == 'SUCCESS'
    if agent == 'claude':
        results = [event.get('is_error') for event in events if event.get('type') == 'result']
        return bool(results) and results[-1] is False
    if agent == 'codex':
        results = [event['type'] for event in events if event.get('type') in ('turn.completed', 'turn.failed', 'error')]
        return bool(results) and results[-1] == 'turn.completed'
    return True


def stop(agent, terminal):
    """End the container. It dies with bwrap, its first process."""
    if terminal:
        agent.kill()
    else:
        os.killpg(agent.pid, signal.SIGKILL)


def network(state, args, socket, logs):
    """The command that carries the container's requests to the run's API."""
    route = state.get('route')
    if not route:
        return [sys.executable, HERE / 'tunnel.py', '--socket', socket, '--log', logs / 'tunnel.jsonl',
                *(f'--host={host}' for host in signin.HOSTS[state['agent']]),
                *([f'--stand-in={urlsplit(args.upstream).port}'] if args.upstream else [])]
    return [sys.executable, HERE / 'api_proxy.py', '--socket', socket, '--log', logs / 'requests.jsonl', '--limit', str(args.limit),
            '--model', route['id'], '--price', json.dumps(state['price']), '--provider', route['provider'],
            *(f'--key-variable={name}' for name in route['env']), '--upstream', args.upstream or route['url'],
            *(['--login-file', args.logins / 'opencode.json'] if args.logins else [])]


def _start_helpers(state, args, directory, logs):
    """Start the API tunnel/proxy and compute job relay, waiting until both sockets appear."""
    with (logs / 'proxy.err').open('ab') as errors:
        proxy = subprocess.Popen(network(state, args, f'{directory}/api.sock', logs), stderr=errors)
    with (logs / 'jobs.err').open('ab') as errors:
        relay = subprocess.Popen(
            [
                sys.executable, HERE / 'jobs.py', '--socket', f'{directory}/compute.sock',
                '--logs', logs, '--name', state['name'], '--environment', json.dumps(SETTINGS),
                '--queue', args.queue, '--interval', str(2 * args.interval),
            ],
            stdout=errors, stderr=errors,
        )
    while not all(Path(directory, name).exists() for name in ('api.sock', 'compute.sock')):
        if proxy.poll() is not None or relay.poll() is not None:
            proxy.terminate()
            relay.terminate()
            sys.exit('the connection to the API or to the compute queue did not start; see logs/proxy.err and logs/jobs.err')
        time.sleep(0.05)
    return proxy, relay


def drive(run, args, message, *, resuming=False, terminal=False, cancel=None):
    """Run the agent on one message until it exits. With terminal, the operator types. Setting the event cancel stops it."""
    state, logs = load(run), run / 'logs'
    if (logs / 'limit-reached').exists():
        sys.exit('this run reached its cost limit')
    if not state.get('route'):
        signin.require(state['agent'], args.logins)
    # The image's programs may have been replaced since the run was prepared.
    prompt_text = TRACKS[state['track']][0].read_text().strip()
    if terminal:
        label = 'typed by the operator'
    elif len(message) < 80:
        label = message
    elif message.strip() == prompt_text:
        label = 'PROMPT.md'
    else:
        label = 'typed by the operator'
    segment: dict[str, Any] = {'started': now(), 'agent_version': agent_version(run, state['agent']), 'message': label}
    for earlier in state['segments']:
        if 'ended' not in earlier:
            # This machine or run.py stopped without notice; compute.json was written every few seconds until then.
            seen = (logs / 'compute.json').stat().st_mtime if (logs / 'compute.json').exists() else 0
            started = datetime.datetime.fromisoformat(earlier['started'])
            ended = max(started, datetime.datetime.fromtimestamp(seen).astimezone()).isoformat(timespec='seconds')
            earlier.update(ended=ended, exit=None, finished=False)
    state['segments'].append(segment)
    state['status'], route = 'running', state.get('route')
    save(run, state)
    with (
        tempfile.TemporaryDirectory(prefix='bench-api-') as directory,
        contextlib.nullcontext() if route else signin.lent(state['agent'], run / 'home', args.logins),
    ):
        proxy, relay = _start_helpers(state, args, directory, logs)
        inner = [
            'bash', '-c', 'setsid python3 /opt/agents/api_bridge.py & sleep 1; exec "$@"', 'agent',
            *(screen_command(run, state) if terminal else agent_command(state, message, resuming)),
        ]
        settings = agent_environment(state['agent'], state['model'], state['effort'])
        if terminal:
            settings |= {'TERM': os.environ.get('TERM', 'xterm-256color'), 'COLORTERM': os.environ.get('COLORTERM', '')}
        if args.upstream and not route:  # the self-test's stand-in has its own certificate
            shutil.copy(args.logins / 'ca.pem', directory)
            settings |= dict.fromkeys(('SSL_CERT_FILE', 'NODE_EXTRA_CA_CERTS', 'CODEX_CA_CERTIFICATE'), '/run/api/ca.pem')
        line = container(
            run, directory, inner, settings.items(), terminal=terminal,
            mounts=[ANTIGRAVITY_HOOKS] if state['agent'] == 'antigravity' else (),
        )
        # The scope counts the run's CPU time. If memory runs out, only the largest program ends, and the agent sees that it failed.
        unit = f'bench-{uuid.uuid4().hex}.scope'
        line = [
            'systemd-run', '--user', '--scope', '--quiet', '--slice=bench.slice', '--property=OOMPolicy=continue',
            # Ubuntu's memory guard would otherwise end the whole run when any part of the session is short of memory.
            '--property=ManagedOOMPreference=omit', f'--property=MemoryMax={RUN_MEMORY}',
            '--property=MemorySwapMax=0', f'--unit={unit}', *line,
        ]
        subprocess.run(
            ['systemctl', '--user', 'set-property', '--runtime', 'bench.slice', f'MemoryMax={MEMORY_LIMIT}', 'MemorySwapMax=0'],
            check=True,
        )
        watch, days = Watch(run, state, unit), TRACKS[state.get('track', 'cpu')][2]
        reason, agent, offset = None, None, 0
        if threading.current_thread() is threading.main_thread():  # T3 Code's bridge uses another one, and its own way to stop
            signal.signal(signal.SIGTERM, signal.default_int_handler)  # "bench stop" ends a run as Ctrl-C does
        try:
            with (logs / 'agent.jsonl').open('ab') as output, (logs / 'agent.err').open('ab') as errors:
                offset = output.tell()
                if terminal:
                    signal.signal(signal.SIGINT, lambda *_: None)  # Ctrl-C belongs to the agent's screen
                    agent = subprocess.Popen(line)
                else:
                    agent = subprocess.Popen(line, stdin=subprocess.PIPE, stdout=output, stderr=errors, start_new_session=True)
                with agent.stdin or open(os.devnull, 'wb') as stream:
                    stream.write((message or '').encode())
                while agent.poll() is None:
                    if cancel:
                        cancel.wait(args.interval)
                    else:
                        time.sleep(args.interval)
                    watch.poll(agent.pid)
                    if state['session'] is None and not terminal:  # Codex names its session in its first event
                        with (logs / 'agent.jsonl').open('rb') as stream:
                            stream.seek(offset)
                            if found := re.search(rb'"thread_id":\s*"([0-9a-f-]{36})"', stream.read(65536)):
                                state['session'] = found[1].decode()
                                save(run, state)
                    if watch.spent() >= args.limit:
                        (logs / 'limit-reached').touch()
                    if days and active_seconds(state) >= days * 86400:
                        reason = 'did not finish: time limit'
                    if (logs / 'limit-reached').exists():
                        reason = 'did not finish: cost limit'
                    if cancel and cancel.is_set() and agent.poll() is None:
                        reason = 'stopped by the operator'
                    if reason:
                        stop(agent, terminal)
                        agent.wait()
        except KeyboardInterrupt:
            reason = 'stopped by the operator'
            if agent:
                stop(agent, terminal)
                agent.wait()
        finally:
            for helper in (proxy, relay):
                helper.terminate()
                helper.wait()
            jobs.cancel_all(logs, state['name'], args.queue)
        if agent:
            watch.poll(agent.pid)
    code = agent.returncode if agent else None
    completed = code == 0 and not reason and (terminal or ended_well(state['agent'], logs / 'agent.jsonl', offset))
    segment.update(ended=now(), exit=code, finished=completed)
    submitted = (run / 'workspace/submission/system.bit').exists()
    state['status'] = reason or ('submitted' if submitted else f'agent exited with {code} and no submission')
    save(run, state)
    status(run)


def status(run):
    state, logs = load(run), run / 'logs'
    meter = usage.Meter(run, state)
    requests = meter.entries()
    totals = {}
    for entry in requests:
        for kind, count in entry.get('tokens', {}).items():
            totals[kind] = totals.get(kind, 0) + count
    segments = state['segments']
    stopped = sum((datetime.datetime.fromisoformat(after['started']) -
                   datetime.datetime.fromisoformat(before['ended'])).total_seconds()
                  for before, after in zip(segments, segments[1:]) if 'ended' in before)
    cloud = jobs.totals(logs)
    cpu_hours = (sum(compute(logs).values()) + cloud['cpu_seconds']) / 3600
    # Without a public price the total holds only the CPU time, and token_cost_usd is null.
    token_cost = None if state['price'] is None else sum(entry.get('cost', 0) for entry in requests)
    compute_cost = cpu_hours * state.get('cpu_hour_price', 0)
    path = logs / 'vivado.json'
    vivado = (cloud['vivado_seconds'] + (sum(json.loads(path.read_text()).values()) if path.exists() else 0)) / 3600
    path = logs / 'checkpoints.jsonl'
    summary = {
        'run': state['name'], 'track': state.get('track', 'cpu'), 'status': state['status'], 'agent': f'{state["agent"]} {state["agent_version"]}',
        'model': state['model'], 'effort': state['effort'],
        'cost_usd': round((token_cost or 0) + compute_cost, 4), 'token_cost_usd': None if token_cost is None else round(token_cost, 4),
        'compute_cost_usd': round(compute_cost, 4), 'tokens': totals,
        'elapsed_hours': round(active_seconds(state) / 3600, 3), 'stopped_hours': round(stopped / 3600, 3),
        'cpu_hours': round(cpu_hours, 3), 'vivado_cpu_hours': round(vivado, 3), 'vivado_runs': vivado_runs(run),
        'jobs': cloud['count'], 'other_work': other_work(logs, active_seconds(state), cloud),
        'interruptions': max(0, len(segments) - 1),
        'requests': len(requests), 'refused': meter.refused(), 'web_searches': meter.web_searches(),
        'incomplete': sum(entry.get('incomplete', False) for entry in requests),
        'other_models': sorted({name for entry in requests if (name := entry.get('served_model') or entry['model']) and
                                not name.startswith((state.get('route') or {}).get('id', state['model']))}),
        # The log has a line for each change to a checkpoint. The last one is the finished checkpoint.
        'checkpoints': list({entry['checkpoint']: {key: entry[key] for key in ('checkpoint', 'time', 'cost')}
                             for entry in map(json.loads, path.read_text().splitlines())}.values()) if path.exists() else []}
    (logs / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--runs', type=Path, default=PROJECT.parent / 'bench-runs')
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('open', 'prepare'):
        sub = commands.add_parser(command)
        sub.add_argument('name')
        sub.add_argument('--track', choices=TRACKS, default='cpu')
        sub.add_argument('--agent', choices=AGENTS)
        sub.add_argument('--model', help='a name from "run.py models"; asked for if it is left out')
        sub.add_argument('--effort', help='default: high, if the model has it')
        sub.add_argument('--offer', type=json.loads, help=argparse.SUPPRESS)  # the self-test's stand-in for the live lists
    sub = commands.add_parser('models')
    sub.add_argument('words', nargs='*', help='show only names with these words')
    sub.add_argument('--agent', choices=AGENTS)
    for command in ('start', 'resume'):
        sub = commands.add_parser(command)
        sub.add_argument('name')
        sub.add_argument('--approved', action='store_true', help='confirm starting a quota/cost-consuming run')
        sub.add_argument('--limit', type=float, default=float('inf'), help=argparse.SUPPRESS)
        sub.add_argument('--interval', type=float, default=5, help=argparse.SUPPRESS)
        sub.add_argument('--upstream', help=argparse.SUPPRESS)
        sub.add_argument('--logins', type=Path, help='a folder with sign-ins, instead of BENCH_LOGINS')
        sub.add_argument('--queue', type=Path, default=QUEUE, help=argparse.SUPPRESS)
    sub = commands.add_parser('shell')
    sub.add_argument('name')
    sub.add_argument('shell_command', nargs=argparse.REMAINDER)
    commands.add_parser('status').add_argument('name')
    args = parser.parse_args()
    if args.command == 'models':
        if found := matching(find_offers(args), args.words):
            print(models.table(found))
        return not found
    if not re.fullmatch(r'[a-z0-9][a-z0-9._-]*(/[a-z0-9][a-z0-9._-]*)*', args.name):
        parser.error('use lowercase letters, digits, dots, hyphens and underscores in a run name, with slashes between folders')
    run = args.runs.resolve() / args.name
    if args.command == 'prepare':
        return prepare(run, args)
    if args.command == 'open':
        if not sys.stdin.isatty():
            parser.error('open needs a terminal')
        if not run.exists():
            prepare(run, args)
        state = load(run)
        for key in ('agent', 'model', 'effort'):
            if getattr(args, key) not in (None, state[key]):
                sys.exit(f'{args.name} already uses {state["agent"]} with {state["model"]} at {state["effort"]} effort; use a new name')
        args.limit, args.interval, args.upstream, args.logins, args.queue = float('inf'), 5, None, None, QUEUE
        return drive(run, args, None, terminal=True)
    if args.command == 'status':
        return status(run)
    if args.command == 'shell':
        load(run)
        return subprocess.call(container(run, None, args.shell_command or ['bash']))
    if not (args.approved or args.upstream):
        parser.error('a contestant run incurs API/usage costs; pass --approved to confirm')
    state = load(run)
    if args.command == 'start':
        if state['segments']:
            sys.exit('this run has already been started; use resume')
        return drive(run, args, TRACKS[state['track']][0].read_text())
    if not state['segments']:
        sys.exit('this run has not been started')
    if begun(run, state) and state['session']:
        return drive(run, args, 'Continue', resuming=True)
    return drive(run, args, TRACKS[state['track']][0].read_text())  # it stopped before the conversation began


if __name__ == '__main__':
    sys.exit(main())
