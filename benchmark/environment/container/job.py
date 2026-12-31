#!/usr/bin/env python3
"""On a cloud machine, as root: run one contestant job in the locked container.

jobs.py sends this file, slowdown.py, job.json, the bwrap program, inputs.tar and,
as long as there are machines without it, the container image. If the image is
missing after all, the exit code is 76, and jobs.py sends the job with it. The
container is the contestant's own image without the agent programs, plus Vivado
and GCC from the machine.
It has no network and sees nothing else of the machine. It runs as a user that
owns nothing outside the job's folder.

Lines that start with the job's secret word report CPU time and the result to
jobs.py, which takes them out of the log. The contestant's command never sees
the word, so it cannot forge them.
"""
import ctypes
import fcntl
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent))  # "python3 -I" leaves it out
import slowdown

STORE = Path('/var/lib/bench')
USER = 20001
VIVADO, GCC = '/tools/Xilinx/2025.2', '/tools/xpack-riscv-none-elf-gcc-15.2.0-1'
OUTPUT_LIMIT = 2 << 30
PROFILE = 'abi <abi/4.0>,\nprofile bench-bwrap /var/lib/bench/bwrap flags=(unconfined) {\n  userns,\n}\n'


def image(spec):
    """Mount the image, and keep it on this machine for later jobs."""
    path, mount = STORE / f'{spec["image"]}.sqsh', Path('/run/bench-image') / spec['image']
    with (STORE / 'lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not path.exists():
            if not Path('image.sqsh').exists():
                sys.exit(76)
            with open('image.sqsh', 'rb') as stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != spec['image']:
                    sys.exit('the image arrived damaged')
            # Keep the two images used last, for runs of different rounds. One that is still mounted stays until the machine stops.
            for old in sorted(STORE.glob('*.sqsh'), key=lambda item: item.stat().st_mtime)[:-2]:
                old.unlink()
            shutil.copyfile('image.sqsh', path.with_suffix('.new'))
            path.with_suffix('.new').rename(path)
        os.utime(path)
        if not os.path.ismount(mount):
            mount.mkdir(parents=True, exist_ok=True)
            subprocess.run(['mount', '-t', 'squashfs', '-o', 'loop,ro,nosuid,nodev', path, mount], check=True)
        subprocess.run(['sha256sum', '--check', '--quiet', mount / 'opt/riscv-gcc.sha256'], cwd=GCC, check=True)
        if not (STORE / 'bwrap').exists() or (STORE / 'bwrap').read_bytes() != Path('bwrap').read_bytes():
            shutil.copyfile('bwrap', STORE / 'bwrap.new')
            os.chmod(STORE / 'bwrap.new', 0o755)
            (STORE / 'bwrap.new').rename(STORE / 'bwrap')
        # Ubuntu lets an ordinary user start a container only from a program with such a profile. It lasts until the machine stops.
        subprocess.run(['apparmor_parser', '-r'], input=PROFILE.encode(), check=True)
    return mount


def group():
    """Return the cgroup v2 directory path of the current process."""
    return Path('/sys/fs/cgroup') / Path('/proc/self/cgroup').read_text().strip().split('::/')[1]


def build_bwrap_command(root, base, spec):
    """Construct the setpriv + bwrap command that unpacks inputs.tar and executes spec['command']."""
    line = [
        'setpriv', f'--reuid={USER}', f'--regid={USER}', '--clear-groups',
        STORE / 'bwrap', '--ro-bind', root, '/', '--dev', '/dev', '--proc', '/proc',
        '--tmpfs', '/tmp', '--tmpfs', '/run', '--ro-bind', VIVADO, VIVADO,
        '--ro-bind', GCC, '/opt/riscv-gcc', '--bind', base / 'work', '/work',
        '--bind', base / 'home', '/home/agent', '--unshare-all',
        '--uid', '1000', '--gid', '1000', '--hostname', 'bench',
        '--die-with-parent', '--new-session', '--clearenv', '--chdir', '/work/prism',
    ]
    env = {**spec['environment'], 'COMPUTE_OUT': '/work/out', 'COMPUTE_CPU': str(spec['cpu'])}
    for name, value in env.items():
        line += ['--setenv', name, value]
    unpack = 'tar -xf ~/inputs.tar --no-same-owner && rm ~/inputs.tar && mkdir -p -- "$1" && cd -- "$1" && shift && exec "$@"'
    return line + ['bash', '-c', unpack, 'job', spec['folder'], *spec['command']]


def main():
    """Mount the job image, run the sandboxed command, meter CPU/Vivado usage, and archive outputs."""
    ctypes.CDLL(None).prctl(1, signal.SIGTERM)  # end when the queue ends the program that started this one
    spec = json.loads(Path('job.json').read_text())
    STORE.mkdir(mode=0o755, exist_ok=True)
    root = image(spec)
    base = STORE / 'jobs' / f'{os.getpid()}-{time.time_ns()}'
    for name in ('work/prism', 'work/out', 'home'):
        (base / name).mkdir(parents=True)
    shutil.copytree(root / 'opt/platformio-home', base / 'home/.platformio', symlinks=True)
    shutil.move('inputs.tar', base / 'home/inputs.tar')
    subprocess.run(['chown', '-R', f'{USER}:{USER}', base / 'work', base / 'home'], check=True)
    line = build_bwrap_command(root, base, spec)

    cgroup, vivado, started = group(), {}, time.time()
    meter, sampled = slowdown.Meter(cgroup), 0.0
    tick = os.sysconf('SC_CLK_TCK')

    def sample():
        nonlocal sampled
        if time.time() - sampled >= 2:
            meter.sample()
            sampled = time.time()
        for pid in (cgroup / 'cgroup.procs').read_text().split():
            try:
                text = Path(f'/proc/{pid}/stat').read_text()
            except OSError:
                continue
            fields = text[text.rindex(')') + 2:].split()
            if text[text.index('(') + 1:text.rindex(')')] == 'vivado':
                vivado[pid, fields[19]] = (int(fields[11]) + int(fields[12])) / tick

    def report(**result):
        sample()
        usage = dict(row.split() for row in (cgroup / 'cpu.stat').read_text().splitlines())
        facts = {
            'started': started,
            'cpu_seconds': round(int(usage['usage_usec']) / 1e6, 2),
            'vivado_seconds': round(sum(vivado.values()), 2),
            'load': meter.result(),
            **result,
        }
        print(f'\n{spec["word"]}{json.dumps(facts)}', flush=True)

    def stop(*_):
        raise TimeoutError('the job was stopped')

    signal.signal(signal.SIGTERM, stop)
    note, code, child = '', 1, None
    try:
        report()
        child = subprocess.Popen(line, stdin=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        reported = time.time()
        while (code := child.poll()) is None:
            time.sleep(1)
            sample()
            if time.time() - reported >= 30:
                report()
                reported = time.time()
            if time.time() - started > spec['timeout']:
                note, code = f'stopped after its time limit of {spec["timeout"]} seconds', 124
                break
        if code < 0:
            code = 128 - code
    except TimeoutError as error:
        note, code = str(error), 130
    finally:
        if child:
            child.kill()
            child.wait()
    events = dict(row.split() for row in (cgroup / 'memory.events').read_text().splitlines())
    if int(events.get('oom_kill', 0)):
        note = note or f'a program was ended because the job used more than {spec["ram"]} GiB of memory'
    path = base / 'home/.vivado-runs'
    runs = path.read_text(errors='replace')[-1_000_000:] if path.is_file() and not path.is_symlink() else ''
    size = sum(
        os.lstat(os.path.join(folder, name)).st_size
        for folder, _, names in os.walk(base / 'work/out')
        for name in names
    )
    if size > OUTPUT_LIMIT:
        note, code = f'the results are larger than {OUTPUT_LIMIT >> 30} GiB and were not kept', code or 1
    else:
        subprocess.run(['tar', '-C', base / 'work/out', '-cf', Path(os.environ['JOB_OUT']) / 'out.tar', '.'], check=True)
    report(code=code, note=note, runs=runs)
    shutil.rmtree(base, ignore_errors=True)


if __name__ == '__main__':
    main()
