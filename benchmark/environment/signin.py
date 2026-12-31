"""Gives Claude Code, Codex or Antigravity its sign-in for one run.

BENCH_LOGINS, or --logins, names a folder that you fill: one file for each
program, named claude, codex or antigravity, in the program's own format. A run
gets a copy without the key that renews it, and loses the copy when it ends.
Nothing here finds, makes or renews a sign-in. Check that your provider's terms
allow unattended runs with the one you use.
"""
import contextlib
import datetime
import json
import os
import sys
from pathlib import Path

AGENTS_DIR = Path(__file__).resolve().parent / 'image/rootfs/opt/agents'
# The hosts that each program needs.
HOSTS = {'claude': ['api.anthropic.com'], 'codex': ['chatgpt.com', 'auth.openai.com'],
         'antigravity': ['daily-cloudcode-pa.googleapis.com', 'oauth2.googleapis.com', 'www.googleapis.com']}
# Where each program looks for its sign-in in the run's home.
PLACES = {'claude': '.claude/.credentials.json', 'codex': '.codex/auth.json',
          'antigravity': '.gemini/antigravity-cli/antigravity-oauth-token'}


def source(agent, folder=None):
    """The sign-in's file."""
    folder = folder or os.environ.get('BENCH_LOGINS')
    return Path(folder) / agent if folder else None


def require(agent, folder=None):
    """Exit with instructions if there is no sign-in for agent."""
    path = source(agent, folder)
    if not path or not path.exists():
        sys.exit(f'{agent} has no sign-in: put its file in a folder and name the folder in BENCH_LOGINS')


def without_renewal(agent, text) -> str:
    """The sign-in as a run gets it."""
    if agent == 'antigravity':
        return text
    data = json.loads(text)
    if agent == 'claude' and 'claudeAiOauth' in data:
        oauth = {key: value for key, value in data['claudeAiOauth'].items() if not key.startswith('refreshToken')}
        data = {'claudeAiOauth': oauth}
    if agent == 'codex' and data.get('tokens'):
        data['tokens']['refresh_token'] = 'none'
        data |= {'last_refresh': datetime.datetime.now(datetime.UTC).isoformat()}  # Codex would renew an old one
    return json.dumps(data)


@contextlib.contextmanager
def lent(agent, home, folder=None):
    """Give a run its sign-in, and take it back when it ends."""
    used = home / PLACES[agent]
    used.parent.mkdir(parents=True, exist_ok=True)
    used.touch(mode=0o600)
    used.write_text(without_renewal(agent, source(agent, folder).read_text()))
    try:
        yield
    finally:
        used.unlink(missing_ok=True)
