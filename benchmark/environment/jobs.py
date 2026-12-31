#!/usr/bin/env python3
"""Give one run a "compute" command that starts jobs on Google Cloud.

It listens on a Unix socket that is mounted into the run's container, where
container/compute talks to it. It passes jobs to a private compute queue under
the run's name, and answers only about this run's own jobs. Every job names a
program that only the cloud machines have, so that all runs use the same kind of
machine, and stops at once anywhere else. There, container/job.py runs
the contestant's command in the same locked container.

At most four jobs are in the queue at a time; further ones wait here. The run's
logs/jobs.json has every job with its CPU time, and logs/jobs/ the finished logs.

Each job also has a timeline of what it was doing: "limit" (behind the run's own
jobs), "upload", "queue" (no machine had room, because of other work), "start"
(the machine was switching on), "setup" (an attempt that could not start) and
"run". From these, totals() works out how long other work held the run up.
"""
import argparse
import contextlib
import ctypes
import fcntl
import itertools
import json
import math
import os
import re
import secrets
import shlex
import shutil
import signal
import socketserver
import subprocess
import tarfile
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
IMAGE = HERE / 'image/job.sqsh'
AT_ONCE, CPU, RAM, LONGEST = 4, 4, 14, 43200
INPUT_LIMIT = 500 << 20
QUEUE = Path.home() / '.local/bin/compute'
HOST = Path.home() / '.config/compute/host'  # where the queue's scheduler runs
READY = Path.home() / '.cache/bench/ready'  # one file for each machine that has an image, in a folder for the image
ENDED = ('done', 'failed', 'cancelled')
WRONG_MACHINE, NEEDS_IMAGE = 75, 76  # exit codes of START and container/job.py
# The scheduler picks a machine that has every program named in the command.
START = f'''\
[ "$(cat /sys/class/dmi/id/product_name)" = "Google Compute Engine" ] || exit {WRONG_MACHINE}
if [ -z "$COMPUTE_OUT" ]; then gce_metadata_script_runner; fi
exec sudo -n systemd-run --scope --quiet -p OOMPolicy=continue -p MemoryMax={RAM}G -p MemorySwapMax=0 -p CPUQuota={CPU * 100}% --setenv=JOB_OUT="$COMPUTE_OUT" python3 -B -I job.py'''


def number(value):
    """Return True if value is a plain int (and not a bool)."""
    return isinstance(value, int) and not isinstance(value, bool)


def kill_group(pid):
    """Send SIGKILL to the process group led by pid, ignoring already-exited groups."""
    with contextlib.suppress(ProcessLookupError):
        os.killpg(pid, signal.SIGKILL)


class Refused(Exception):
    """A request that the contestant can correct."""


def link_or_copy(source, target):
    """Hard-link source to target, falling back to a copy across filesystems."""
    try:
        target.hardlink_to(source)  # no second copy of a large file
    except OSError:  # on another disk
        shutil.copy(source, target)


class Jobs:
    """Manages one run's queued cloud jobs, concurrency cap, retries and timeline accounting."""

    def __init__(self, logs, name, queue, environment, image=IMAGE, at_once=AT_ONCE):
        self.at_once = at_once
        self.path, self.folder, self.name, self.queue = logs / 'jobs.json', logs / 'jobs', name, queue
        self.environment, self.image, self.lock = environment, image, threading.RLock()
        self.looked: dict[int, float] = {}
        self.running: set[int] = set()
        self.machines: tuple[float, list[str]] = (0, [])
        # A stand-in for the queue has its own list, and gets everything directly.
        self.real = Path(queue) == QUEUE
        self.ready = (READY if self.real else logs / 'ready')
        self.folder.mkdir(exist_ok=True)
        self.jobs: list[dict[str, Any]] = json.loads(self.path.read_text()) if self.path.exists() else []
        for job in self.jobs:
            if job['state'] == 'sending':  # the relay stopped during an upload
                job['state'] = 'waiting'
            if job['state'] not in ENDED and job.get('timeline'):
                self.mark(job, 'stopped')

    def save(self):
        temporary = self.path.with_suffix('.new')
        temporary.write_text(json.dumps(self.jobs, indent=1) + '\n')
        temporary.rename(self.path)

    def call(self, *arguments, folder=None, timeout=60):
        return self.run([self.queue, *map(str, arguments)], folder=folder, timeout=timeout)

    def run(self, command, *, folder=None, timeout=60, source=None):
        """Run a program. If it takes too long or the relay ends, its own programs end too, so that no upload goes on by itself."""
        started = subprocess.Popen(command, cwd=folder, stdin=source or subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                   start_new_session=True)
        self.running.add(started.pid)
        try:
            output, errors = started.communicate(timeout=timeout)
        except BaseException:
            kill_group(started.pid)
            started.wait()
            raise
        finally:
            self.running.discard(started.pid)
        return subprocess.CompletedProcess(command, started.returncode, output, errors)

    def close(self):
        for pid in list(self.running):
            kill_group(pid)

    def job(self, wanted):
        for job in self.jobs:
            if job['id'] == wanted:
                return job
        raise Refused(f'there is no job {wanted}')

    # What the contestant asks for.

    def submit(self, request, archive):
        """Validate a container submit request, store its input tar, and enqueue it."""
        command, folder, about, timeout = (request.get(key) for key in ('command', 'folder', 'about', 'timeout'))
        if not (isinstance(command, list) and command and all(isinstance(part, str) and '\0' not in part for part in command)):
            raise Refused('the command must be a list of words')
        if not (isinstance(folder, str) and '\0' not in folder and not folder.startswith('/') and '..' not in Path(folder).parts):
            raise Refused('the folder must be inside /work/prism')
        if not (number(timeout) and 1 <= timeout <= LONGEST):
            raise Refused(f'the timeout must be 1 to {LONGEST} seconds')
        with self.lock:
            description = (
                re.sub(r'[^ -~]', ' ', str(about or ''))[:80]
                or re.sub(r'[^ -~]', ' ', ' '.join(command))[:80]
            )
            job = {
                'id': len(self.jobs) + 1,
                'state': 'waiting',
                'code': None,
                'note': '',
                'about': description,
                'command': command,
                'folder': folder,
                'timeout': timeout,
                'word': secrets.token_hex(16) + ' ',
                'asked': time.time(),
                'tries': [],
            }
            shutil.move(archive, self.folder / f'{job["id"]}.tar')
            self.jobs.append(job)
            self.save()
        return {'id': job['id']}

    def list(self, wanted=None):
        """Return status summaries for one job or all jobs of this run, newest first."""
        with self.lock:
            chosen = [self.job(wanted)] if wanted is not None else self.jobs[::-1]
            return {
                'jobs': [
                    {
                        'id': job['id'],
                        'state': 'queued' if job['state'] == 'sending' else job['state'],
                        'code': job['code'],
                        'note': job['note'],
                        'about': job['about'],
                        'minutes': (
                            round((job.get('ended', time.time()) - job['began']) / 60, 1)
                            if job.get('began')
                            else 0.0
                        ),
                    }
                    for job in chosen
                ]
            }

    def logs(self, wanted):
        job = self.job(wanted)
        path = self.folder / f'{wanted}.log'
        if path.exists():
            return path.read_bytes()
        return self.read(job)[0] if job['tries'] else b''

    def cancel(self, wanted):
        with self.lock:
            job = self.job(wanted)
            if job['state'] in ENDED:
                raise Refused(f'job {wanted} has already ended')
            job['cancel'] = True
            if job['state'] in ('waiting', 'sending'):
                self.end(job, 'cancelled', None, '')
            self.save()
        if job['tries']:
            self.call('cancel', job['tries'][-1])
        return {}

    def fetch(self, wanted, folder):
        job = self.job(wanted)
        if job['state'] not in ENDED:
            raise Refused(f'job {wanted} has not ended')
        if job['tries']:
            self.call('fetch', job['tries'][-1], folder / 'results', timeout=1200)
        path = folder / 'results/out.tar'
        if not path.is_file() or path.is_symlink():
            raise Refused(f'job {wanted} left no results')
        return path

    # The queue's side.

    def read(self, job):
        """A job's log without the reports of job.py, and the last report of its last attempt."""
        text = self.call('logs', job['tries'][-1], timeout=300).stdout
        pattern = re.compile(rb'\n' + job['word'].encode() + rb'(.*)\n')
        reports = [json.loads(found) for found in pattern.findall(text)]
        return pattern.sub(b'', text), reports[-1] if reports else {}

    def end(self, job, state, code, note):
        job.update(state=state, code=code, note=note, ended=time.time())
        (self.folder / f'{job["id"]}.tar').unlink(missing_ok=True)

    def carries_image(self, job, image):
        """Whether a job brings the image: if it was refused without it, or if most machines are not known to have it."""
        if job.get('carry'):
            return True
        if job.get('pin'):
            return not (self.ready / image / job['pin']).exists()
        if time.time() - self.machines[0] > 600:
            listed = self.call('workers', '--json')
            if listed.returncode:
                raise OSError(listed.stderr.decode(errors='replace')[-300:])
            self.machines = time.time(), [worker['name'] for worker in json.loads(listed.stdout)['workers']
                                          if worker['kind'] == 'gce' and worker['cpu'] >= CPU and worker['ram'] >= RAM]
        return 2 * sum((self.ready / image / name).exists() for name in self.machines[1]) < len(self.machines[1])

    def send(self, job):
        """Put a job in the queue, with the container image if it is likely to meet a machine without it."""
        image = self.image.with_suffix('.sha256').read_text().strip()
        carried = self.carries_image(job, image)
        names = [*(['image.sqsh'] if carried else []), 'inputs.tar', 'job.py', 'slowdown.py', 'bwrap', 'job.json']
        options = [
            'submit', '--project', 'CPU benchmark', '--about', f'{self.name}, job {job["id"]}',
            '--cpu', CPU, '--ram', RAM, '--queue', 'fast', '--timeout', job['timeout'] + 900,
            *(('--worker', job['pin']) if job.get('pin') else ()),
            *(part for name in names for part in ('--input', name)),
            '--', 'bash', '-c', START,
        ]
        host = HOST.read_text().strip() if self.real and HOST.exists() else 'local'
        with tempfile.TemporaryDirectory(prefix='bench-job-', dir=self.folder) as directory:
            stage = Path(directory)
            shutil.copy(HERE / 'container/job.py', stage)
            shutil.copy(HERE / 'slowdown.py', stage)
            shutil.copy(shutil.which('bwrap') or '/usr/bin/bwrap', stage / 'bwrap')
            spec = {key: job[key] for key in ('command', 'folder', 'timeout', 'word')} | {
                'cpu': CPU, 'ram': RAM, 'environment': self.environment, 'image': image,
            }
            (stage / 'job.json').write_text(json.dumps(spec))
            link_or_copy(self.folder / f'{job["id"]}.tar', stage / 'inputs.tar')
            if carried and host != 'local':
                done = self.send_from(host, image, stage, options)
            else:
                if carried:
                    link_or_copy(self.image, stage / 'image.sqsh')
                done = self.call(*options, folder=stage, timeout=3600)
        if done.returncode:
            raise OSError(done.stderr.decode(errors='replace')[-300:])
        return done.stdout.decode().split()[-1]

    def send_from(self, host, image, stage, options):
        """Submit from the queue's own machine, so that the image goes there only once."""
        store = f'.cache/bench/images/{image}'
        ssh = ['ssh', '-o', 'BatchMode=yes', '-o', 'ServerAliveInterval=20', host]
        present = f'cd {store} 2>/dev/null && [ "$(sha256sum < image.sqsh | cut -d" " -f1)" = {image} ]'
        self.ready.mkdir(parents=True, exist_ok=True)
        with (self.ready / 'lock').open('w') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if self.run([*ssh, present], timeout=120).returncode:
                self.run([*ssh, f'mkdir -p {store}'], timeout=60)
                sent = self.run(
                    ['rsync', '--partial', '--inplace', '-e', shlex.join(ssh[:-1]), self.image, f'{host}:{store}/image.sqsh'],
                    timeout=3600,
                )
                if sent.returncode:
                    raise OSError(sent.stderr.decode(errors='replace')[-300:])
        script = (
            f'set -e; cd {store}; folder=$(mktemp -d); trap \'rm -rf "$folder"\' EXIT; '
            f'ln image.sqsh "$folder/" 2>/dev/null || cp image.sqsh "$folder/"; '
            f'cd "$folder"; tar -xf -; "$HOME/.local/bin/compute" {shlex.join(map(str, options))}'
        )
        with tempfile.TemporaryFile(dir=self.folder) as archive:
            with tarfile.open(fileobj=archive, mode='w') as tar:
                for path in sorted(stage.iterdir()):
                    tar.add(path, arcname=path.name)
            archive.seek(0)
            return self.run([*ssh, script], timeout=3600, source=archive)

    def launch(self, job):
        sent = None
        try:
            sent = self.send(job)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(f'{time.strftime("%F %T")} job {job["id"]} was not sent: {type(error).__name__}: {str(error)[-300:]}', flush=True)
            time.sleep(10)
        with self.lock:
            if sent:
                job['tries'].append(sent)
            if job['state'] == 'sending':
                job['state'] = 'queued' if sent else 'waiting'
            self.save()
        if sent and job.get('cancel'):
            self.call('cancel', sent)

    def mark(self, job, phase, since=None):
        """Note what a job is doing now, and since when if the queue says so. Without that, it began at the last look."""
        line, now = job.setdefault('timeline', []), round(time.time(), 1)
        if not line or line[-1][0] != phase:
            begin = line[-1][2] if line else round(job['asked'], 1)
            if since and line:
                begin = line[-1][2] = min(now, max(line[-1][1], since))
            line.append([phase, begin, now])
        line[-1][2] = now

    def step(self):
        """Start waiting jobs and follow the ones in the queue."""
        with self.lock:
            active = [job for job in self.jobs if job['state'] in ('sending', 'queued', 'running')]
            ready = [job for job in self.jobs if job['state'] == 'waiting'][:max(0, self.at_once - len(active))]
            for job in ready:
                job['state'] = 'sending'
            for job in self.jobs:
                if job['state'] == 'waiting':
                    self.mark(job, 'setup' if job['tries'] else 'limit')
                elif job['state'] == 'sending':
                    self.mark(job, 'upload')
            self.save()
        for job in ready:
            threading.Thread(target=self.launch, args=(job,), daemon=True).start()
        active = [job for job in active if job['state'] != 'sending']
        if not active:
            return
        listed = self.call('list', '--json')
        if listed.returncode:
            raise OSError(listed.stderr.decode(errors='replace')[-300:])
        known = {str(job['id']): job for job in json.loads(listed.stdout)}
        for job in active:
            if row := known.get(job['tries'][-1]):
                self.follow(job, row)

    def follow(self, job, row):
        """Update one active job from the queue's status row, retrying lost attempts."""
        over = row['state'] in ('done', 'failed', 'cancelled', 'interrupted') and row.get('code') is not None
        with self.lock:
            if row['state'] in ('queued', 'starting'):
                self.mark(job, 'queue' if row['state'] == 'queued' else 'start')
            elif row.get('started'):
                self.mark(job, 'run', row['started'])
        recently_polled = not over and job['state'] == 'running' and time.time() - self.looked.get(job['id'], 0) < 30
        if row['state'] in ('queued', 'starting') or recently_polled:
            return
        self.looked[job['id']] = time.time()
        text, facts = self.read(job)
        with self.lock:
            job['machine'] = row['worker'] or job.get('machine')
            if 'cpu_seconds' in facts:
                job['began'] = facts['started']
                job['usage'] = {key: facts[key] for key in ('cpu_seconds', 'vivado_seconds')}
                job['load'] = facts.get('load')
                job['state'] = 'running'
                self.has_image(job['machine'], True)
            if over:
                unready = row['code'] in (NEEDS_IMAGE, WRONG_MACHINE) and not facts
                if unready and row['code'] == NEEDS_IMAGE:
                    job['carry'] = True
                    self.has_image(job['machine'], False)
                elif 'code' not in facts:  # the machine or the connection failed
                    job['lost'] = job.get('lost', 0) + 1
                can_retry = (
                    'code' not in facts
                    and not job.get('cancel')
                    and job.get('lost', 0) < 4
                    and len(job['tries']) < 12
                )
                if can_retry:
                    if job['timeline'][-1][0] == 'run' and not facts:
                        job['timeline'][-1][0] = 'setup'
                    job['state'] = 'waiting'
                else:
                    (self.folder / f'{job["id"]}.log').write_bytes(text)
                    if 'code' in facts:
                        job['vivado_runs'] = vivado_runs(facts['runs'])
                    fallback = '' if 'code' in facts else 'the cloud machine did not finish the job; submit it again'
                    note = '' if job.get('cancel') else facts.get('note') or fallback
                    final_state = 'cancelled' if job.get('cancel') else 'done' if 'code' in facts else 'failed'
                    self.end(job, final_state, facts.get('code'), note)
            self.save()

    def has_image(self, machine, yes):
        path = self.ready / self.image.with_suffix('.sha256').read_text().strip() / str(machine)
        if yes and not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch()
        elif not yes:
            path.unlink(missing_ok=True)

    def follow_forever(self, interval):
        while True:
            try:
                self.step()
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                print(f'{time.strftime("%F %T")} {type(error).__name__}: {error}', flush=True)  # the queue is out of reach; try again
            time.sleep(interval)


def vivado_runs(text):
    """How many Vivado runs exited without and with an error, from the lines that container/vivado writes."""
    ended = [line.split('\t', 3) for line in text.splitlines() if line.count('\t') >= 3]
    codes = [code for _, _, code, arguments in ended if arguments not in {'-version', '-help'}]
    return {'completed': codes.count('0'), 'failed': len(codes) - codes.count('0')}


def delays(jobs):
    """How long other work on the cloud machines held a run up, in clock time.

    held_seconds: a job had no machine and no other job of the run was running. The
    agent may have done something else meanwhile, so this is an upper limit.
    queue_seconds: a job had no machine, whether or not others were running.
    slowed_seconds: the part of the time with running jobs that they lost to other programs.
    """
    spans = [span for job in jobs for span in job.get('timeline', ())]
    edges = sorted({edge for _, start, end in spans for edge in (start, end)})
    held = queued = running = 0.0
    for start, end in itertools.pairwise(edges):
        now = {phase for phase, begins, ends in spans if begins <= start and end <= ends}
        queued += (end - start) * ('queue' in now)
        running += (end - start) * ('run' in now)
        held += (end - start) * ('queue' in now and 'run' not in now)
    loads = [job['load'] for job in jobs if job.get('load')]
    total = math.fsum(load['seconds'] for load in loads)
    lost = math.fsum(load['slowed_seconds'] for load in loads)
    return {'held_seconds': held, 'queue_seconds': queued, 'running_seconds': running, 'slowed_seconds': running * lost / total if total else 0.0}


def totals(logs):
    """What a run's jobs add up to."""
    path = logs / 'jobs.json'
    jobs = json.loads(path.read_text()) if path.exists() else []
    counted = [job['vivado_runs'] for job in jobs if 'vivado_runs' in job]
    return {'count': {state: sum(job['state'] == state for job in jobs) for state in ENDED},
            **{key: math.fsum(job.get('usage', {}).get(key, 0) for job in jobs) for key in ('cpu_seconds', 'vivado_seconds')},
            'vivado_runs': {key: sum(runs[key] for runs in counted) for key in ('completed', 'failed')},
            **delays(jobs)}


def cancel_all(logs, name, queue):
    """End a stopped run's jobs."""
    if (logs / 'jobs.json').exists():
        jobs = Jobs(logs, name, queue, {})
        for job in jobs.jobs:
            if job['state'] not in ENDED:
                jobs.cancel(job['id'])
                if job['tries']:
                    jobs.end(job, 'cancelled', None, 'the run ended')
        jobs.save()


class Handler(socketserver.StreamRequestHandler):
    jobs: Jobs

    def answer(self, answer, data=None, size=0):
        self.wfile.write(json.dumps({**answer, 'size': size}).encode() + b'\n')
        if data:
            shutil.copyfileobj(data, self.wfile)

    def handle(self):
        jobs = self.jobs
        with tempfile.TemporaryDirectory(prefix='request-', dir=jobs.folder) as directory:
            try:
                request = json.loads(self.rfile.readline(1 << 20))
                if not isinstance(request, dict):
                    raise Refused('not a request')
                action, wanted, left = request.get('op'), request.get('id'), request.get('size', 0)
                if action == 'submit':
                    if not number(left) or not 0 < left <= INPUT_LIMIT:
                        raise Refused(f'the files to send are larger than {INPUT_LIMIT >> 20} MiB')
                    path = Path(directory, 'inputs.tar')
                    with path.open('wb') as stream:
                        while left and (data := self.rfile.read(min(left, 1 << 20))):
                            stream.write(data)
                            left -= len(data)
                    if left:
                        return
                    self.answer(jobs.submit(request, path))
                elif action == 'list':
                    self.answer(jobs.list(wanted))
                elif action == 'cancel':
                    self.answer(jobs.cancel(wanted))
                elif action == 'logs':
                    text = jobs.logs(wanted)
                    self.answer({}, size=len(text))
                    self.wfile.write(text)
                elif action == 'fetch':
                    path = jobs.fetch(wanted, Path(directory))
                    with path.open('rb') as stream:
                        self.answer({}, stream, path.stat().st_size)
                else:
                    raise Refused('unknown request')
            except Refused as error:
                self.answer({'error': str(error)})
            except (ValueError, OSError, subprocess.SubprocessError) as error:
                print(f'{time.strftime("%F %T")} {type(error).__name__}: {error}', flush=True)
                self.answer({'error': 'the queue did not answer; try again'})


class Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--logs', type=Path, required=True)
    parser.add_argument('--name', required=True, help='shown in the queue')
    parser.add_argument('--environment', type=json.loads, required=True, help='the variables of the contestant\'s container')
    parser.add_argument('--queue', type=Path, default=QUEUE, help='the queue\'s program; the self-test uses its own')
    parser.add_argument('--interval', type=float, default=5)
    args = parser.parse_args()
    ctypes.CDLL(None).prctl(1, signal.SIGTERM)  # end with run.py, however that ends
    Handler.jobs = Jobs(args.logs, args.name, args.queue, args.environment)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    threading.Thread(target=Handler.jobs.follow_forever, args=(args.interval,), daemon=True).start()
    with Server(args.socket, Handler) as server:
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            Handler.jobs.close()


if __name__ == '__main__':
    main()
