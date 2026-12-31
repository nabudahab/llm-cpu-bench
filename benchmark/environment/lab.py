#!/usr/bin/env python3
"""Run and score the benchmarks from one folder.

  bench models [WORDS...]                 the models that can run now
  bench new-round ROUND                   freeze the current rules and tools under a name, for example r1
  bench run ROUND TRACK MODEL [EFFORT] --approved
                                          start the model's next run and wait for it (TRACK: cpu or codesign)
                                          Add --background to let it work without this terminal, up to a host reboot
  bench resume RUN --approved             continue a run that was stopped, or after a restart (also --background)
  bench stop RUN                          stop a run that works in the background
  bench status [ROUND]                    every run with its state and cost
  bench score RUN                         check a finished run, up to what needs the board
  bench score RUN collect                 fetch the finished scoring jobs
  bench score RUN board --board-approved  measure it on the Nexys Video
  bench score RUN report                  decide every check and write score/report.md
  bench yardstick ROUND [--count N] [--machine NAME]
                                          build the reference system N times (default 1) as cloud jobs, all at once, to
                                          measure how long jobs wait and how fast the machines are now. A build takes
                                          15 minutes on a quiet machine and costs about 10 cents. Send some during a
                                          round; the results show them
  bench machines                          send the container image to every cloud machine. Optional: until most have
                                          it, jobs carry it with them, which takes a few minutes more for each
  bench results ROUND                     write the round's results.md from the reports

RUN is a folder such as rounds/r1/cpu/model_high/1. It holds run/, what the
agent did, score/, and events.jsonl, every interruption and message. A run that
a usage limit interrupts goes on by itself one minute after the limit's reset,
and after a crash within the hour. An agent that stops without a submission is
told to continue, up to five times. A reviewer's decisions go in review.json
beside them.
Every contestant run incurs API/usage and cloud compute costs, so it requires
--approved. Runs of a round only start while benchmark/ and the container image
are the ones that the round was made with.
"""
import argparse
import datetime
import json
import re
import shutil
import signal
import statistics
import subprocess
import sys
import tarfile
import tempfile
import time
from pathlib import Path

import jobs
import run as runs

PROJECT = Path(__file__).resolve().parent.parent
LAB = PROJECT.parent
ROUNDS = LAB / 'rounds'
RUN = PROJECT / 'environment/run.py'
SCORERS = {'cpu': PROJECT / 'evaluator/evaluate.py', 'codesign': PROJECT / 'codesign/score.py'}
IMAGE = PROJECT / 'environment/image'
PAUSES = (60, 300, 900, 1800, 3600)  # seconds before an interrupted run goes on, if no limit says when
AFTER_RESET = 60  # seconds
LOOK = 30  # seconds between looks at a working agent program
SILENCE = 900  # seconds without a log line under a usage limit, after which the agent program is stuck
REMINDERS = 5  # times that an agent that stopped without a submission is told to continue


def version():
    """What a round freezes. Scores are compared only between runs that share it."""
    git = ['git', '-C', PROJECT]
    if subprocess.run([*git, 'status', '--porcelain'], capture_output=True, text=True, check=True).stdout.strip():
        sys.exit(f'{PROJECT} has uncommitted changes')
    return {'commit': subprocess.run([*git, 'rev-parse', 'HEAD'], capture_output=True, text=True, check=True).stdout.strip(),
            'image': (IMAGE / 'job.sha256').read_text().strip(),
            'agents': json.loads((IMAGE / 'agents.json').read_text())}


def frozen(name):
    """Load the frozen version metadata for round name."""
    path = ROUNDS / name / 'round.json'
    if not path.exists():
        sys.exit(f'there is no round {name}; make it with "bench new-round {name}"')
    return json.loads(path.read_text())


def same_version(name):
    """Verify the current commit, container image and agent versions match round name."""
    then, now = frozen(name), version()
    if changed := [key for key in now if now[key] != then[key]]:
        sys.exit(
            f'{name} was made with another {" and ".join(changed)}; '
            f'make a new round, or go back to commit {then["commit"][:7]}'
        )


def new_round(args):
    """Create a new round directory freezing the current commit, image and reference evaluations."""
    folder = ROUNDS / args.round
    if not re.fullmatch(r'[a-z0-9][a-z0-9.-]*', args.round) or folder.exists():
        sys.exit(f'{args.round}: use a new name of lowercase letters, digits, dots and hyphens')
    facts = {**version(), 'made': datetime.datetime.now().astimezone().isoformat(timespec='seconds')}
    for track in SCORERS:
        if not (LAB / 'reference' / track / 'evaluation/report.json').exists():
            sys.exit(f'{LAB / "reference" / track} has no scored reference system')
    folder.mkdir(parents=True)
    for track in SCORERS:
        (folder / track).mkdir()
        source = LAB / 'reference' / track
        shutil.copytree(
            source,
            folder / 'reference' / track,
            symlinks=True,
            ignore=lambda path, _: {'tree', 'home'} if Path(path).name == 'evaluation' else set(),
        )
    (folder / 'round.json').write_text(json.dumps(facts, indent=1) + '\n')
    meta = (
        ('Made', facts['made']),
        ('Benchmark commit', facts['commit']),
        ('Container image', facts['image'][:16]),
        *facts['agents'].items(),
    )
    rows = [f'| {name} | {value} |' for name, value in meta]
    header = [f'# Round {args.round}', '', 'Scores are only compared within a round.', '', '| | |', '| --- | --- |']
    (folder / 'round.md').write_text('\n'.join([*header, *rows]) + '\n')
    print(f'{folder}: ready')


def run_folder(text):
    """Resolve and validate a run path under rounds/."""
    folder = Path(text).resolve()
    if (
        not folder.is_relative_to(ROUNDS)
        or len(folder.relative_to(ROUNDS).parts) != 4
        or not (folder / 'run/logs/run.json').exists()
    ):
        sys.exit(f'{text}: not a run; name a folder such as rounds/r1/cpu/model_high/1')
    return folder


def may_start_containers():
    """Exit with guidance if bwrap cannot create an unprivileged user namespace here."""
    works = subprocess.run(['bwrap', '--ro-bind', '/', '/', '--unshare-all', 'true'], capture_output=True, text=True, check=False)
    if works.returncode:
        sys.exit(
            f'not started, because this terminal may not start containers ({works.stderr.strip()}).\n'
            'Ubuntu restricts unprivileged user namespaces via AppArmor; run from a process whose AppArmor profile allows userns.'
        )


def start(args):
    """Prepare the next numbered run for a model in a round and start supervising it."""
    if not args.approved:
        sys.exit('a run incurs API/usage and cloud compute costs; add --approved to confirm')
    may_start_containers()
    same_version(args.round)
    model = re.sub(r'[^a-z0-9.-]+', '-', args.model.lower().split('/')[-1]).strip('-.')
    parent = ROUNDS / args.round / args.track / f'{model}_{args.effort}'
    number = max((int(path.name) for path in parent.glob('[0-9]*')), default=0) + 1
    name = f'{args.track}/{parent.name}/{number}/run'
    options = ['--agent', args.agent] if args.agent else []
    prepare_cmd = [
        RUN, '--runs', ROUNDS / args.round, 'prepare', name,
        '--track', args.track, '--model', args.model, '--effort', args.effort, *options,
    ]
    if subprocess.call(prepare_cmd):
        return 1
    return work_on(parent / str(number), args.background)


def unit(folder):
    """Derive a systemd user scope name for a run folder."""
    return 'bench-' + re.sub(r'[^a-z0-9]+', '-', str(folder.relative_to(ROUNDS)).lower())


def work_on(folder, background):
    """Supervise folder in the foreground or detach it in a systemd user scope."""
    if not background:
        return supervise(folder)
    # A scope and not a service: it keeps the permission to start containers that this process has.
    with (folder / 'bench.log').open('a') as log:
        begun = subprocess.Popen(
            [
                'systemd-run', '--user', '--scope', '--quiet', '--collect', f'--unit={unit(folder)}',
                'systemd-inhibit', '--what=sleep:idle:handle-lid-switch', '--who=bench',
                f'--why=Benchmark run {folder.relative_to(ROUNDS)}', '--mode=block',
                Path(__file__).resolve(), 'resume', folder, '--approved',
            ],
            stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
        )
    try:
        begun.wait(3)
    except subprocess.TimeoutExpired:
        print(f'{folder}: works in the background; see "bench status" and {folder}/bench.log')
        return 0
    print(f'{folder}: ended at once; see {folder}/bench.log')
    return 1


def usage_limit(folder):
    """When the agent program last met a usage limit and when that limit ends, in seconds since 1970; zeros for what is unknown."""
    run, found = folder / 'run', [(0.0, 0.0)]
    agent = json.loads((run / 'logs/run.json').read_text())['agent']
    if agent == 'antigravity':  # its own log has the time of each refusal, in UTC and without the year
        logs = sorted((run / 'home/.gemini/antigravity-cli/log').glob('cli-*.log'))
        pattern = r'^E(\d\d)(\d\d) (\d\d:\d\d:\d\d)\.\d+ .*?RESOURCE_EXHAUSTED.*?Resets in ((?:\d+[dhms])+)'
        unit_seconds = {'d': 86400, 'h': 3600, 'm': 60, 's': 1}
        for path in logs[-3:]:
            for month, day, clock, span in re.findall(pattern, path.read_text(errors='replace'), re.MULTILINE):
                year = datetime.datetime.fromtimestamp(path.stat().st_mtime, datetime.timezone.utc).year
                met = datetime.datetime.fromisoformat(f'{year}-{month}-{day}T{clock}+00:00').timestamp()
                delta = sum(int(count) * unit_seconds[unit_char] for count, unit_char in re.findall(r'(\d+)([dhms])', span))
                found.append((met, met + delta))
    elif agent == 'claude' and (path := run / 'logs/agent.jsonl').exists():
        for line in path.read_text(errors='replace').splitlines():
            if '"rate_limit_event"' in line and (limit := json.loads(line).get('rate_limit_info', {})).get('status') == 'rejected':
                found.append((0.0, float(limit.get('resetsAt') or 0)))
    elif agent == 'codex':  # its session files repeat the account's limits after every answer, also after a refusal
        for path in (run / 'home/.codex/sessions').rglob('*.jsonl'):
            for line in path.read_text(errors='replace').splitlines():
                if '"rate_limits"' in line and (event := json.loads(line)).get('type') == 'event_msg':
                    limits = event['payload'].get('rate_limits') or {}
                    ends = [
                        window['resets_at']
                        for window in (limits.get('primary'), limits.get('secondary'))
                        if window and window['used_percent'] >= 100
                    ]
                    if ends:
                        found.append((datetime.datetime.fromisoformat(event['timestamp']).timestamp(), float(max(ends))))
        found.sort()
    return found[-1]


def record(folder, event, **facts):
    """Add a line to the run's events, and print it."""
    facts = {'time': datetime.datetime.now().astimezone().isoformat(timespec='seconds'), 'event': event, **facts}
    with (folder / 'events.jsonl').open('a') as stream:
        stream.write(json.dumps(facts) + '\n')
    print(*facts.values(), flush=True)


def wait_until(moment, stopping):
    """True once the moment has come, also if the host slept meanwhile, or False if the run is stopped."""
    while (left := moment - time.time()) > 0 and not stopping:
        time.sleep(min(left, 1))
    return not stopping


def attempt(command, folder, stopping):
    """Run the agent once. Antigravity can stay open but silent after a usage limit; then end it. Returns whether that happened."""
    log, started = folder / 'run/logs/agent.jsonl', time.time()
    begun = subprocess.Popen(command, stdout=subprocess.DEVNULL)
    while True:
        try:
            begun.wait(LOOK)
            return False
        except subprocess.TimeoutExpired:
            heard = max(started, log.stat().st_mtime if log.exists() else 0)
            # The limit must be the last thing that happened. A long job is silent too.
            if not stopping and time.time() - heard > SILENCE and usage_limit(folder)[0] > max(started, heard - 60) - 1:
                begun.terminate()  # as "bench stop" does
                begun.wait()
                leave_out_silence(folder, heard)
                return True


def leave_out_silence(folder, heard):
    """The time in which a stuck agent program did nothing is not the agent's. Both times stay in run.json."""
    path = folder / 'run/logs/run.json'
    state = json.loads(path.read_text())
    last = state['segments'][-1]
    last.update(program_ended=last['ended'], ended=datetime.datetime.fromtimestamp(heard).astimezone().isoformat(timespec='seconds'))
    path.write_text(json.dumps(state, indent=2) + '\n')


def supervise(folder):
    """Start or continue a run until its agent has submitted. Sends nothing while a usage limit is known to last."""
    name = folder.relative_to(ROUNDS).parts[0]
    command = [RUN, '--runs', ROUNDS / name]
    run = str(folder.relative_to(ROUNDS / name) / 'run')
    pauses = iter(PAUSES)
    stopping = []  # not a threading.Event, which can lock up when a signal handler sets it
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))  # "bench stop" tells run.py too, which then ends the run
    while True:
        if (reset := usage_limit(folder)[1]) + AFTER_RESET > time.time():
            record(folder, 'waits for the usage limit', until=datetime.datetime.fromtimestamp(reset + AFTER_RESET).astimezone().isoformat(timespec='seconds'))
            if not wait_until(reset + AFTER_RESET, stopping):
                record(folder, 'stopped by the operator')
                return 0
        begun = bool(json.loads((folder / 'run/logs/run.json').read_text())['segments'])
        started = time.time()
        record(folder, 'sends "Continue"' if begun else 'sends the prompt')
        stuck = attempt([*command, 'resume' if begun else 'start', run, '--approved'], folder, stopping)
        state = json.loads((folder / 'run/logs/run.json').read_text())
        last = state['segments'][-1] if state['segments'] else {}
        record(folder, 'ended the agent program, which hung after a usage limit' if stuck else 'the agent program ended',
               status=state['status'], exit=last.get('exit'), finished=last.get('finished', False))
        if stopping or state['status'].startswith('did not finish') or (state['status'].startswith('stopped by') and not stuck):
            return 0
        if last.get('finished'):
            stops = sum(segment.get('finished', False) for segment in state['segments'])
            if state['status'] == 'submitted' or stops > REMINDERS:
                return 0
            record(folder, 'the agent stopped without a submission', times=stops)
            continue
        if usage_limit(folder)[1] > time.time():
            continue
        if time.time() - started > 1800:
            pauses = iter(PAUSES)
        pause = next(pauses, PAUSES[-1])
        record(folder, 'interrupted', pause_seconds=pause)
        if not wait_until(time.time() + pause, stopping):
            record(folder, 'stopped by the operator')
            return 0


def stop(args):
    """Send SIGTERM to a background run's systemd scope."""
    folder = run_folder(args.run)
    return subprocess.call(['systemctl', '--user', 'kill', '--kill-whom=all', '--signal=SIGTERM', f'{unit(folder)}.scope'])


def resume(args):
    """Resume a stopped run after verifying approval, container access and round version."""
    if not args.approved:
        sys.exit('add --approved to confirm')
    may_start_containers()
    folder = run_folder(args.run)
    name = folder.relative_to(ROUNDS).parts[0]
    same_version(name)
    return work_on(folder, args.background)


def found(name):
    """Return every run directory under round name, sorted by track, model and run number."""
    return sorted(
        (path.parent.parent.parent for path in (ROUNDS / name).glob('*/*/*/run/logs/run.json')),
        key=lambda folder: (*folder.parts[:-1], int(folder.name)),
    )


def cells(folder):
    """A run's state, token cost and hours now."""
    name = folder.relative_to(ROUNDS).parts[0]
    done = subprocess.run(
        [RUN, '--runs', ROUNDS / name, 'status', str(folder.relative_to(ROUNDS / name) / 'run')],
        capture_output=True, text=True, check=True,
    )
    facts = json.loads(done.stdout)
    vivado = facts['vivado_runs'] or {'completed': 0, 'failed': 0}
    lost = facts['other_work']
    cost = 'no public price' if facts['token_cost_usd'] is None else f'${facts["token_cost_usd"]:,.2f}'
    return [
        facts['status'],
        cost,
        f'{facts["elapsed_hours"]:.1f} h',
        f'{lost["elapsed_without_hours"]:.1f} h' if lost else 'not recorded',
        f'{vivado["completed"]}, {vivado["failed"]}',
    ]


def table(head, rows):
    """Format header and rows as markdown table lines."""
    return ['| ' + ' | '.join(row) + ' |' for row in (head, ['---'] * len(head), *rows)]


def status(args):
    """Print a markdown status table for one round or all rounds."""
    for name in [args.round] if args.round else sorted(path.parent.name for path in ROUNDS.glob('*/round.json')):
        frozen(name)
        headers = ['Run', 'State', 'Cost', 'Time', 'Without other work', 'Vivado runs completed, failed']
        rows = [[str(folder.relative_to(LAB)), *cells(folder)] for folder in found(name)]
        print('\n'.join(table(headers, rows)))


def score(args):
    """Run one evaluation step (check, collect, board or report) on a finished run."""
    folder = run_folder(args.run)
    name, track = folder.relative_to(ROUNDS).parts[:2]
    same_version(name)
    scorer, work = SCORERS[track], folder / 'score'
    cells(folder)  # brings run/logs/summary.json up to date
    if args.step == 'check':
        for step in (['prepare', folder / 'run/workspace/submission', work], ['rtl', work], ['submit', work]):
            if code := subprocess.call([scorer, *step]):
                return code
        return 0
    if args.step == 'collect':
        return subprocess.call([scorer, 'collect', work])
    if args.step == 'board':
        return subprocess.call([scorer, 'board', work, *(['--board-approved'] if args.board_approved else [])])
    review = folder / 'review.json'
    reference = ROUNDS / name / 'reference' / track / 'evaluation'
    return subprocess.call([
        scorer, 'report', work, '--reference', reference, '--run', folder / 'run',
        *(['--review', review] if review.exists() else []),
    ])


def results(args):
    """One table for each track: every run, and each model's mean, in which a run without a valid score counts as 0."""
    frozen(args.round)
    lines = [f'# Results of {args.round}', '']
    for track in SCORERS:
        rows, models = [], {}
        for folder in found(args.round):
            if folder.relative_to(ROUNDS).parts[1] != track:
                continue
            path = folder / 'score/report.json'
            report = json.loads(path.read_text()) if path.exists() else None
            value = headline(report) if report and report['valid'] else None
            if report:
                models.setdefault(folder.parent.name, []).append(value)
            rows.append([folder.parent.name, folder.name, f'{value:.3f}' if value is not None else 'no valid score' if report else 'not scored', *interrupts(report), *cells(folder)])
        lines += [f'## {track}', '']
        if not rows:
            lines += ['No runs yet.', '']
            continue
        summary = []
        for model, values in models.items():
            valid = [value for value in values if value is not None]
            counted = [value or 0 for value in values]
            summary.append([model, f'{statistics.mean(counted):.3f}', f'{min(counted):.3f} to {max(counted):.3f}', f'{len(valid)} of {len(values)}',
                            f'{statistics.mean(valid):.3f}' if valid else ''])
        lines += [*table(['Model', 'Mean score', 'Range', 'Valid runs', 'Mean of the valid runs'], summary), '',
                  *table(['Model', 'Run', 'Score', 'Interrupt precision', 'Interrupt response', 'State', 'Cost', 'Time', 'Without other work', 'Vivado runs completed, failed'], rows), '']
    if rows := yardsticks(args.round):
        lines += ['## The same build at different times', '', *rows, '']
    (ROUNDS / args.round / 'results.md').write_text('\n'.join(lines))
    print('\n'.join(lines))


def yardstick(args):
    """The same build every time, sent the way a contestant's job is."""
    same_version(args.round)
    folder = ROUNDS / args.round / 'yardstick' / time.strftime('%Y-%m-%d_%H-%M-%S')
    folder.mkdir(parents=True)
    source = ROUNDS / args.round / 'reference/cpu/submission'
    relay = jobs.Jobs(folder, f'yardstick {args.round}', runs.QUEUE, runs.SETTINGS)
    with tempfile.TemporaryDirectory(prefix='bench-yardstick-') as directory:
        tree = Path(directory, 'tree')
        shutil.copytree(runs.START, tree, symlinks=True)
        subprocess.run(['git', '-C', tree, 'apply', source / 'source.patch'], check=True)
        for _ in range(args.count):
            path = Path(directory, 'inputs.tar')
            with tarfile.open(path, 'w') as tar:
                tar.add(tree, arcname='.')
                tar.add(source / 'build.sh', arcname='submission/build.sh')
            job = relay.submit({'command': ['bash', 'submission/build.sh', '/work/out'], 'folder': '.', 'about': 'reference build', 'timeout': 14400}, path)
            if args.machine:
                relay.job(job['id'])['pin'] = args.machine
    print(f'{args.count} sent; results go to {folder}. Ctrl-C cancels them.', flush=True)
    try:
        while any(job['state'] not in jobs.ENDED for job in relay.jobs):
            try:
                relay.step()
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                print(f'the queue did not answer, trying again: {error}', file=sys.stderr)
            time.sleep(5)
    except KeyboardInterrupt:
        jobs.cancel_all(folder, 'yardstick', runs.QUEUE)
        sys.exit('cancelled')
    print('\n'.join(yardsticks(args.round)))


def machines(_):
    """Send every Google machine of the queue a job with the image."""
    with tempfile.TemporaryDirectory(prefix='bench-machines-') as directory:
        relay = jobs.Jobs(Path(directory), 'bench machines', runs.QUEUE, runs.SETTINGS, at_once=20)
        image = relay.image.with_suffix('.sha256').read_text().strip()
        relay.carries_image({}, image)
        for name in relay.machines[1]:
            if (relay.ready / image / name).exists():
                print(f'{name}: has it')
                continue
            path = Path(directory, 'inputs.tar')
            tarfile.open(path, 'w').close()
            relay.submit({'command': ['true'], 'folder': '.', 'about': name, 'timeout': 60}, path)
            relay.jobs[-1].update(pin=name, carry=True)
        waiting = list(relay.jobs)
        try:
            while waiting:
                relay.step()
                for job in [job for job in waiting if job['state'] in jobs.ENDED]:
                    waiting.remove(job)
                    print(f'{job["about"]}: {"ready" if job["state"] == "done" else job["note"]}', flush=True)
                time.sleep(5)
        except KeyboardInterrupt:
            jobs.cancel_all(Path(directory), 'bench machines', runs.QUEUE)
        relay.close()


def yardsticks(name):
    """One row for each finished test build of a round."""
    rows = []
    for path in sorted((ROUNDS / name / 'yardstick').glob('*/jobs.json')):
        for job in json.loads(path.read_text()):
            if job['state'] != 'done' or not job.get('load'):
                continue
            clock = re.search(r'^fmax: ([\d.]+) MHz', (path.parent / f'jobs/{job["id"]}.log').read_text(errors='replace'), re.MULTILINE)
            load, waits = job['load'], {}
            for phase, start, end in job['timeline']:
                waits[phase] = waits.get(phase, 0) + end - start
            rows.append([f'{path.parent.name.replace("_", " ")}', job['machine'], f'{waits.get("queue", 0) / 60:.1f} min', f'{load["seconds"] / 60:.1f} min',
                         f'{load["slowed_seconds"] / 60:.1f} min', f'{load["others_cpu_seconds"] / load["seconds"]:.1f} of {load["machine_cpus"]}',
                         f'{job["usage"]["cpu_seconds"] / 60:.1f} min', f'{clock[1]} MHz' if clock and job['code'] == 0 else f'failed ({job["code"]})'])
    return table(['Sent', 'Machine', 'Wait for a machine', 'Build time', 'of which lost to others', 'CPUs that others used', 'CPU time', 'Result'], rows) if rows else []


def interrupts(report):
    """The two interrupt verdicts, which stand beside the score. The codesign track has none."""
    found = (report or {}).get('interrupts', {})
    return [found.get('precise', ''), found.get('other', '')]


def headline(report):
    """The cpu track's geometric mean of speedups, or the codesign track's speedup."""
    return report['score_own']['all'] if 'score_own' in report else report['score']


def main():
    parser = argparse.ArgumentParser(prog='bench', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('models').add_argument('words', nargs='*')
    commands.add_parser('new-round').add_argument('round')
    sub = commands.add_parser('run')
    sub.add_argument('round')
    sub.add_argument('track', choices=SCORERS)
    sub.add_argument('model')
    sub.add_argument('effort', nargs='?', default='high')
    sub.add_argument('--agent', help='needed when more than one agent program offers the model')
    sub.add_argument('--approved', action='store_true')
    sub.add_argument('--background', action='store_true')
    sub = commands.add_parser('resume')
    sub.add_argument('run')
    sub.add_argument('--approved', action='store_true')
    sub.add_argument('--background', action='store_true')
    commands.add_parser('stop').add_argument('run')
    commands.add_parser('machines')
    commands.add_parser('status').add_argument('round', nargs='?')
    sub = commands.add_parser('score')
    sub.add_argument('run')
    sub.add_argument('step', nargs='?', choices=('check', 'collect', 'board', 'report'), default='check')
    sub.add_argument('--board-approved', action='store_true')
    sub = commands.add_parser('yardstick')
    sub.add_argument('round')
    sub.add_argument('--count', type=int, default=1, choices=range(1, 5))
    sub.add_argument('--machine', help='a machine from "compute workers"; without it the queue chooses')
    commands.add_parser('results').add_argument('round')
    args = parser.parse_args()
    if args.command == 'models':
        return subprocess.call([RUN, 'models', *args.words])
    return {'new-round': new_round, 'run': start, 'resume': resume, 'status': status, 'score': score, 'yardstick': yardstick, 'stop': stop, 'machines': machines, 'results': results}[args.command](args)


if __name__ == '__main__':
    sys.exit(main())
