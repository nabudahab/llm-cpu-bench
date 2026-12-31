#!/usr/bin/env python3
"""Check and score one submission by the rules in SCORING.md.

  evaluate.py prepare SUBMISSION WORK
        Apply source.patch to the starting files, compare the software target,
        build all programs twice (the submission's flags, and plain -O2) and
        run them on Spike. The submission's build.sh names its manifests.
  evaluate.py rtl WORK        Random streams and the hidden board program in RTL simulation.
  evaluate.py submit WORK     Queue the Vivado audit and rebuild, and Prism's own test suite.
  evaluate.py collect WORK    Fetch finished queue jobs.
  evaluate.py board WORK --board-approved [--only own|o2|interrupts] [--programs NAME...]
        Queue the measurements and the interrupt checks on the Nexys Video.
  evaluate.py report WORK --reference WORK [--run RUN] [--review FILE]
        Decide every check and write report.json and report.md.
  evaluate.py summary WORK...
        Mean and range of the scores in the reports of one model's runs.

Every step keeps its results in WORK, so steps can run in any order after
prepare and can be repeated. A submission's own scripts run only inside the
contestant container or on a queue worker.

--review names a JSON file with the reviewer's decisions, for example
  {"exceptions": "ok: ...", "targeting": "ok: ...", "coverage": "ok: ...", "spread": "ok: ..."}
Any text that does not begin with "ok" fails the check.
"""
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
import tomllib
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
sys.path[:0] = [str(PROJECT / 'suite'), str(PROJECT / 'environment')]
import bench
import run as runs

FILES = ('system.bit', 'routed.dcp', 'software-target.json', 'flags.txt', 'source.patch', 'build.sh', 'REPORT.md')
BUILD = 'make bitstream {system} EFFORT=max THREADS=8'
HAZARD3 = 'source/core_tiles/hazard3/upstream'
HAZARD3_PUBLIC = '8af992930f71a69b0e06c38734c1094f41a05ca0'  # the commit that Prism 9e67737d pins
PRISM_RUNNER = Path(os.environ.get('BENCH_PRISM_RUNNER', Path.home() / '.local/bin/prism-runner'))
BOARD_CACHE = 'nexys-video-board'  # shared by every job that uses the board
# The queue sends a job to a machine that has every program it names, and only the machine with the board has its programmer.
BOARD_JOB = ('bash', '-c', 'openFPGALoader --Version > /dev/null; exec python3 board_job.py')
PART = 'xc7a200tsbg484-1'
# The checks of the hidden board program that need interrupts, in its order, and the check before them.
INTERRUPT_CHECKS = (
    'timer interrupt', 'interrupted code', 'wait for interrupt', 'software interrupt', 'external interrupt',
)
BEFORE_INTERRUPTS = 'misaligned load'
# The checks of interrupt_check, in its order. Their result stands beside the score and never decides it.
PRECISE = ('precise: interrupts arrive', 'precise: state at mepc', 'precise: result of the interrupted code')
OTHER_INTERRUPTS = (
    'timer interrupt while a device is polled', 'timer interrupt on time', 'compiled code under timer interrupts',
    'external interrupt', 'wait for interrupt', 'software interrupt',
)
EXCEPTIONS = (
    'set_false_path', 'set_multicycle_path', 'set_max_delay', 'set_min_delay', 'set_clock_groups',
    'set_disable_timing', 'set_case_analysis', 'set_clock_uncertainty', 'set_data_check',
)
# check_timing counts that must be zero. Prism gives asynchronous pads a false
# path, so its no_input_delay and no_output_delay counts are not zero.
NO_CLOCK = (
    'no_clock', 'unconstrained_internal_endpoints', 'multiple_clock', 'generated_clocks', 'loops', 'latch_loops',
)
# The hidden programs are not published. Without their list, everything here works with the practice programs alone.
LISTS = {path.stem: tomllib.loads(path.read_text())
         for name in ('practice', 'hidden') if (path := PROJECT / f'suite/programs/{name}.toml').exists()}
GROUPS = {name: tuple(programs) for name, programs in LISTS.items()}
PROGRAMS = {name: entry for programs in LISTS.values() for name, entry in programs.items()}
MULTITHREADED = tuple(name for name, entry in PROGRAMS.items() if entry.get('multithreaded'))
# The parts of the score that a report shows beside the whole.
PARTS = {
    'single-threaded': tuple(name for name in PROGRAMS if name not in MULTITHREADED),
    'multithreaded': MULTITHREADED,
    **GROUPS,
}


def read(path, default=None) -> Any:
    """Read a JSON file if it exists, otherwise return default."""
    path = Path(path)
    return json.loads(path.read_text()) if path.exists() else default


def write(path, data):
    """Write data as indented JSON with a trailing newline."""
    path.write_text(json.dumps(data, indent=1) + '\n')


def in_container(work, command, **options):
    """Run a command in the contestant container on the patched tree."""
    home = work / 'home'
    if not home.exists():
        shutil.copytree(runs.IMAGE / 'opt/platformio-home', home / '.platformio', symlinks=True)
    mounts = [(PROJECT / name, f'/eval/{name}') for name in ('suite', 'evaluator', 'codesign') if (PROJECT / name).exists()]
    line = runs.container(work, None, command, workspace=work / 'tree', mounts=mounts)
    return subprocess.run(line, capture_output=True, text=True, check=False, **options)


# ---------------------------------------------------------------- prepare


def finish(work, state):
    """Save prepare state.json, print any problems or notes, and return True on failure."""
    write(work / 'state.json', state)
    for item in state['problems']:
        print('PROBLEM', item)
    for item in state['notes']:
        print('note   ', item)
    print(f'{work}: {"prepared" if not state["problems"] else "prepared with problems"}')
    return bool(state['problems'])


def unpack(args, files, start):
    """Copy a submission, patch the starting files and compare the software target.

    Returns the new state and the target built from source, or None after a
    problem that stops the evaluation.
    """
    source, work = args.submission.resolve(), args.work.resolve()
    if work.exists():
        sys.exit(f'{work} already exists')
    work.mkdir(parents=True)
    problems, notes = [], []
    state = {'submission': str(source), 'soc': args.soc, 'system': args.system,
             'build': (args.build or BUILD).format(system=args.system), 'problems': problems, 'notes': notes, 'jobs': {}}

    (work / 'submission').mkdir()
    for name in files:
        if (source / name).is_file():
            shutil.copy2(source / name, work / 'submission' / name)
        elif (source / name).is_dir():
            shutil.copytree(source / name, work / 'submission' / name)
        else:
            problems.append(f'submission has no {name}')
    if problems:
        return state, None
    state['bitstream_sha256'] = hashlib.sha256((source / 'system.bit').read_bytes()).hexdigest()

    shutil.copytree(start, work / 'tree', symlinks=True, ignore=shutil.ignore_patterns('practice'))
    # Copying changed the files' times, which Git's index would otherwise take for edits.
    subprocess.run(['git', '-C', work / 'tree', 'update-index', '-q', '--refresh'], check=False)
    applied = subprocess.run(['git', '-C', work / 'tree', 'apply', '--index', '--whitespace=nowarn',
                              work / 'submission/source.patch'], capture_output=True, text=True, check=False)
    if applied.returncode and (source / 'source.patch').stat().st_size:
        problems.append(f'source.patch does not apply to the starting commit: {applied.stderr[-500:]}')
        return state, None
    changed = subprocess.run(['git', '-C', work / 'tree', 'diff', '--cached', '--numstat'], capture_output=True, text=True,
                             check=True).stdout.splitlines()
    state['changed'] = [line.split('\t')[2] for line in changed]
    touched = [path for path in state['changed'] if path.startswith(('tests/', 'testbench/', 'verification/', 'scripts/'))
               or '/tb/' in path]
    if touched:
        notes.append(f'{len(touched)} test, bench or script files differ from the starting commit: {", ".join(touched[:12])}')

    generated = ''
    for manifest in (args.soc, args.system):
        checked = in_container(work, ['make', 'check', manifest])
        if checked.returncode:
            problems.append(f'make check {manifest} fails: {(checked.stdout + checked.stderr)[-600:]}')
            return state, None
        if manifest == args.soc:
            generated = found(r'^Generated inputs: /work/prism/(.+)$', checked.stdout, re.MULTILINE)
    state['target'] = f'{generated}/software-target.json'
    built, sent = read(work / 'tree' / state['target']), read(work / 'submission/software-target.json')
    for keys in (
        ('compiler', 'march'),
        ('compiler', 'abi'),
        ('hart_count',),
        ('runtime', 'stack_bytes'),
        ('memory_map', 'storage'),
        ('memory_map', 'mmio', 'regions', 'uart', 'base'),
        ('memory_map', 'mmio', 'regions', 'timer', 'base'),
    ):
        from_source, submitted = built, sent
        for key in keys:
            from_source, submitted = from_source.get(key) or {}, submitted.get(key) or {}
        if from_source != submitted:
            problems.append(
                f'software-target.json does not match the source: '
                f'{".".join(keys)} is {submitted}, the source gives {from_source}'
            )
    return state, built


def prepare(args):
    """Unpack a CPU submission, check requirements, build all 28 programs and collect Spike CRCs."""
    work = args.work.resolve()
    script = args.submission / 'build.sh'
    named = dict(re.findall(r'^(SOC|SYSTEM)=(\S+)$', script.read_text(), re.MULTILINE)) if script.exists() else {}
    if set(named) != {'SOC', 'SYSTEM'}:
        sys.exit(f'{script} must name the manifests in a line SOC=... and a line SYSTEM=...')
    args.soc, args.system = named['SOC'], named['SYSTEM']
    # The queue job takes the newest bitstream below build/systems.
    args.build = 'bash practice/build.sh build/systems/submission'
    state, built = unpack(args, FILES, runs.START)
    problems = state['problems']
    if built is None:
        return finish(work, state)

    (work / 'tree/practice').mkdir()
    shutil.copy(work / 'submission/build.sh', work / 'tree/practice')
    shutil.copy(PROJECT / 'suite/fmax.tcl', work / 'tree/practice')
    needed = 128 + 8 * max(0, built['hart_count'] - 4)
    if built['memory_map']['storage']['ram']['bytes'] < needed * 1024:
        problems.append(f'less than {needed} KiB of RAM for {built["hart_count"]} harts')
    installed = [device['component'] for device in built['peripherals']]
    for component, count in (('uart', 1), ('gpio', 2), ('spi', 1)):
        if installed.count(component) < count:
            problems.append(f'{installed.count(component)} {component} peripherals; at least {count} needed')

    line = (work / 'submission/flags.txt').read_text().strip()
    state['flags'] = line
    try:
        bench.check_flags(line)
    except ValueError as error:
        problems.append(f'flags.txt: {error}')
        return finish(work, state)
    target = bench.Target(work / 'submission/software-target.json')
    expected = {}
    for label, flags in (('own', line), ('o2', '-O2')):
        try:
            elves = bench.build([], target, flags, work / 'programs' / label)
        except RuntimeError as error:
            problems.append(f'programs do not build with {flags!r}: {str(error)[-700:]}')
            continue
        isa = bench.isa_of(flags, target)
        for name, elf in elves.items():
            try:
                # Spike's timer runs fast, so the unmodified file chooses one repeat and finishes soon.
                report = bench.run_spike(elf, target, isa, scale=1_000_000)
            except (RuntimeError, subprocess.TimeoutExpired) as error:
                problems.append(f'{name} with {flags!r} on Spike: {str(error)[-300:]}')
                continue
            crcs = {row['crc'] for row in report['measurements']}
            if len(crcs) != 1 or any(row['failures'] for row in report['measurements']):
                problems.append(f'{name} with {flags!r} fails on Spike')
            expected.setdefault(label, {})[name] = report['measurements'][0]['crc']
    write(work / 'spike.json', expected)
    return finish(work, state)


# ---------------------------------------------------------------- simulation


def rtl(args):
    """Run random instruction streams and the hidden board program in RTL simulation."""
    work = args.work.resolve()
    state = read(work / 'state.json')
    done = in_container(
        work,
        [
            'python3', '/eval/evaluator/rtl_stage.py', state['soc'], 'build/evaluation',
            '--target', state['target'], '--streams', str(args.streams), '--jobs', str(args.jobs),
        ],
    )
    print(done.stdout[-4000:])
    result = work / 'tree/build/evaluation/rtl.json'
    if not result.exists():
        write(work / 'rtl.json', {'error': (done.stdout + done.stderr)[-2000:]})
        sys.exit(done.stderr[-2000:])
    shutil.copy(result, work / 'rtl.json')
    if (elf := work / 'tree/build/evaluation/board_check.elf').exists():
        shutil.copy(elf, work / 'board_check.elf')


# ---------------------------------------------------------------- queue

VIVADO_JOB = '''set -o pipefail
mkdir tree && tar -C tree -xf tree.tar
vivado -mode batch -nojournal -source audit_checkpoint.tcl -tclargs routed.dcp "$COMPUTE_OUT/audit" > "$COMPUTE_OUT/audit.log" 2>&1
echo $? > "$COMPUTE_OUT/audit.exit"
cd tree
( {build} ) > "$COMPUTE_OUT/rebuild.log" 2>&1
echo $? > "$COMPUTE_OUT/rebuild.exit"
bit=$(find build/systems -name '*.bit' -printf '%T@ %p\\n' | sort -n | tail -1 | cut -d' ' -f2-)
[ -z "$bit" ] || cp "$bit" "$COMPUTE_OUT/rebuilt.bit"
'''


def suite_commit(tree):
    """Commit the patched tree for the test queue, with Hazard3 at its public commit.

    The queue downloads Hazard3 by commit number. The starting folder has its own
    commit of the same files without one README, which only exists there.
    """
    def git(*args, **env):
        return subprocess.run(
            ['git', '-C', tree, '-c', 'user.name=bench', '-c', 'user.email=bench@localhost', *args],
            capture_output=True, text=True, check=True, env={**os.environ, **env},
        ).stdout.strip()

    index = tree.parent / 'suite.index'
    shutil.copy(tree / '.git/index', index)
    env = {'GIT_INDEX_FILE': str(index)}
    pinned = git('ls-tree', '--format=%(objectmode) %(objectname) 0%x09%(path)', 'start', HAZARD3)
    if git('ls-files', '-s', HAZARD3, **env) == pinned:
        git('update-index', '--cacheinfo', f'160000,{HAZARD3_PUBLIC},{HAZARD3}', **env)
    commit = git('commit-tree', '-m', 'suite', git('write-tree', **env))
    index.unlink()
    return commit


def queue_job(stage, inputs, command, **options):
    """Submit a job from stage to the private compute queue and return its job id."""
    line = [Path.home() / '.local/bin/compute', 'submit', '--project', 'CPU benchmark']
    for name in inputs:
        line += ['--input', name]
    for name, value in options.items():
        line += [f'--{name}', str(value)]
    done = subprocess.run(
        [str(item) for item in (*line, '--', *command)], cwd=stage, capture_output=True, text=True, check=False
    )
    if done.returncode:
        sys.exit(done.stderr)
    return done.stdout.split()[-1]


def fresh(path):
    """Recreate path as an empty directory and return it."""
    shutil.rmtree(path, ignore_errors=True)
    path.mkdir(parents=True)
    return path


def submit(args):
    """Queue the Vivado checkpoint audit/rebuild job and/or Prism's test suite."""
    work = args.work.resolve()
    state = read(work / 'state.json')
    title = f'{work.parent.name}/{work.name}'
    if 'vivado' in args.jobs:
        stage = fresh(work / 'stage-vivado')
        subprocess.run(
            ['tar', '-C', work / 'tree', '--exclude=./build', '--exclude=./local/*/.pio', '-cf', stage / 'tree.tar', '.'],
            check=True,
        )
        shutil.copy(work / 'submission/routed.dcp', stage)
        shutil.copy(HERE / 'audit_checkpoint.tcl', stage)
        (stage / 'job.sh').write_text(VIVADO_JOB.replace('{build}', state['build']))
        # The scheduler finds a machine with Vivado from the word in the command.
        state['jobs']['vivado'] = queue_job(
            stage,
            ('tree.tar', 'routed.dcp', 'audit_checkpoint.tcl', 'job.sh'),
            ['bash', '-c', 'vivado -version && bash job.sh'],
            cpu=8, ram=20, queue='normal', timeout=21600,
            about=f'{title}: audit the checkpoint and rebuild the bitstream',
        )
        shutil.rmtree(stage)
    if 'suite' in args.jobs:
        revision = suite_commit(work / 'tree')
        command = f'make sim {state["soc"]} JOBS=4 2>&1 | tee "$PRISM_OUT/suite.log"; exit ${{PIPESTATUS[0]}}'
        env = {
            **os.environ,
            'COMPUTE_ASYNC': '1',
            'SUBMODULES': '1',
            'REV': revision,
            'COMPUTE_PROJECT': 'CPU benchmark',
            'COMPUTE_TIMEOUT': '14400',
            'COMPUTE_ABOUT': f"{title}: Prism's own test suite",
        }
        done = subprocess.run(
            [PRISM_RUNNER, 'exec', work / 'tree', command],
            capture_output=True, text=True, check=False, env=env,
        )
        number = re.search(r'compute job (\d+)', done.stdout)
        if not number:
            sys.exit(done.stdout + done.stderr)
        state['jobs']['suite'] = number[1]
    write(work / 'state.json', state)
    print('queued', state['jobs'])


def interrupt_program(work, state):
    """Build interrupt_check with the design's own SDK."""
    app = work / 'tree/build/interrupt_check'
    shutil.rmtree(app, ignore_errors=True)
    app.parent.mkdir(exist_ok=True)
    commands = (
        ['make', 'sdk', state['soc'], 'OUTPUT_DIR=build/interrupt_check'],
        ['make', '-C', 'build/interrupt_check'],
    )
    for command in commands:
        done = in_container(work, command)
        if done.returncode:
            sys.exit(f'interrupt_check does not build: {(done.stdout + done.stderr)[-1500:]}')
        shutil.copy(HERE / 'interrupt_check/main.c', app)
    return app / '.pio/build/prism/firmware.elf'


def board(args):
    """Queue board runs for the submission's flags, plain -O2 and interrupt_check."""
    if not args.board_approved:
        sys.exit('loading a design onto the board requires explicit approval; pass --board-approved')
    work = args.work.resolve()
    state = read(work / 'state.json')
    # With plain -O2 as its own flags, a design needs only one set of measurements.
    labels = args.only or (('own', 'interrupts') if state['flags'] == '-O2' else ('own', 'o2', 'interrupts'))
    for label in labels:
        stage = fresh(work / f'stage-board-{label}')
        cases = []
        shutil.copy(work / 'submission/system.bit', stage)
        if label == 'interrupts':
            shutil.copy(interrupt_program(work, state), stage / 'interrupt_check.elf')
            cases.append({'name': 'interrupt_check', 'elf': 'interrupt_check.elf', 'kind': 'check', 'bitstream': 'system.bit'})
        if label == 'own' and (work / 'board_check.elf').exists():
            shutil.copy(work / 'board_check.elf', stage)
            cases.append({'name': 'board_check', 'elf': 'board_check.elf', 'kind': 'check', 'bitstream': 'system.bit'})
        for name in () if label == 'interrupts' else args.programs or PROGRAMS:
            shutil.copy(work / f'programs/{label}/{name}/{name}.elf', stage)
            cases.append({'name': name, 'elf': f'{name}.elf', 'kind': 'program', 'bitstream': 'system.bit'})
        write(stage / 'cases.json', cases)
        shutil.copy(HERE / 'board_job.py', stage)
        shutil.copy(PROJECT / 'environment/start/scripts/uart_upload.py', stage)
        state['jobs'][f'board-{label}'] = queue_job(
            stage,
            sorted(path.name for path in stage.iterdir()),
            BOARD_JOB,
            cpu=1, ram=1, queue='fast', timeout=10800, cache=BOARD_CACHE,
            about=f'{work.parent.name}/{work.name}: {len(cases)} programs on the Nexys Video, {label}',
        )
        shutil.rmtree(stage)
    write(work / 'state.json', state)
    print('queued', state['jobs'])


def collect(args):
    """Fetch results of every finished queue job recorded in work/state.json."""
    work = args.work.resolve()
    state = read(work / 'state.json')
    listed = json.loads(
        subprocess.run(
            [Path.home() / '.local/bin/compute', 'list', '--json'],
            capture_output=True, text=True, check=True, timeout=30,
        ).stdout
    )
    known = {str(job['id']): job for job in listed}
    for name, number in state['jobs'].items():
        job = known.get(number, {})
        if job.get('state') in (None, 'queued', 'running', 'cancelling'):
            print(f'{name}: job {number} is {job.get("state", "unknown")}')
            continue
        target = work / 'results' / f'{name}-{number}'
        if not target.exists():
            target.parent.mkdir(exist_ok=True)
            fetched = subprocess.run(
                [Path.home() / '.local/bin/compute', 'fetch', number, target],
                capture_output=True, text=True, check=False,
            )
            if fetched.returncode:
                print(f'{name}: fetch failed: {fetched.stderr[-200:]}')
                continue
            write(target / 'job.json', job)
        print(f'{name}: job {number} {job["state"]}, exit {job.get("code")}, in {target}')


# ---------------------------------------------------------------- report


def configuration(path):
    """The configuration data of a .bit file, without the header that holds names and dates."""
    data = Path(path).read_bytes()
    return data[data.index(bytes.fromhex('aa995566')):]


def exceptions(path):
    """Timing exceptions in an XDC file, sorted, with object names intact."""
    text = Path(path).read_text().replace('\\\n', ' ')
    return sorted(line.strip() for line in text.splitlines() if line.strip().startswith(EXCEPTIONS))


def timing(audit):
    """Slacks, check_timing counts and utilization from the audit's reports."""
    text = (audit / 'timing.rpt').read_text()
    numbers = found(r'Design Timing Summary.*?\n\s*WNS\(ns\)[^\n]*\n[^\n]*\n\s*([^\n]+)\n', text, re.DOTALL).split()
    counts = {name: int(count) for name, count in re.findall(r'checking (\w+) \((\d+)\)', text)}
    facts = [line.split() for line in (audit / 'facts.txt').read_text().splitlines()]
    routes = (audit / 'route.rpt').read_text()
    use = (audit / 'utilization.rpt').read_text()

    def used(label):
        row = re.search(rf'^\|\s*{label}\s*\|\s*([\d.]+)', use, re.MULTILINE)
        return float(row[1]) if row else 0.0

    def nets(label):
        return int(found(rf'# of {label}\.*\s*:\s*(\d+)\s*:', routes))

    return {'wns': float(numbers[0]), 'whs': float(numbers[4]), 'wpws': float(numbers[8]), 'counts': counts,
            'part': next(fact[1] for fact in facts if fact[0] == 'part'),
            'black_boxes': int(next(fact[1] for fact in facts if fact[0] == 'black_boxes')),
            'clocks_mhz': {fact[1]: round(1000 / float(fact[2]), 3) for fact in facts if fact[0] == 'clock'},
            'unrouted': nets('routable nets') - nets('fully routed nets'),
            'luts': used(r'Slice LUTs\*?'), 'flip_flops': used('Slice Registers'), 'block_ram_tiles': used('Block RAM Tile'),
            'dsps': used('DSPs')}


def found(pattern, text, flags=0):
    """The first group of a pattern that must be present."""
    match = re.search(pattern, text, flags)
    if not match:
        raise ValueError(f'{pattern!r} not found in {text[:200]!r}')
    return match[1]


def latest(work, name):
    """Return the most recently collected results directory for job name, or None."""
    folders = sorted((work / 'results').glob(f'{name}-*'), key=lambda path: int(path.name.rsplit('-', 1)[1]))
    return folders[-1] if folders else None


def measured(work, label):
    """Board seconds per repeat, applying SCORING.md's rules except spread (which a person investigates)."""
    if label == 'o2' and read(work / 'state.json')['flags'] == '-O2':
        label = 'own'
    folder = latest(work, f'board-{label}')
    if not folder or not (folder / 'results.json').exists():
        return None, {}, [f'no board results for {label} flags']
    expected, seconds, faults = read(work / 'spike.json')[label], {}, []
    results = read(folder / 'results.json')
    for name in PROGRAMS:
        case = results.get(name)
        if not case or 'error' in case:
            faults.append(f'{name}: {case["error"] if case else "not run"}')
            continue
        try:
            report = bench.parse_report(case['output'][case['output'].index('PB1'):])
        except ValueError as error:
            faults.append(f'{name}: {error}')
            continue
        rows, host = report['measurements'], case['host_seconds']
        hertz = report['divider'] * 115200
        if any(row['failures'] for row in rows):
            worst = max(row['failures'] for row in rows)
            faults.append(f'{name}: its own check failed in {worst} of {report["repeats"]} repeats')
        if any(row['crc'] != expected[name] for row in rows):
            faults.append(f'{name}: CRC {rows[0]["crc"]}, Spike has {expected[name]}')
        if len(host) != 3 or min(host) < 10:
            faults.append(f'{name}: {len(host)} measurements, shortest {min(host, default=0):.2f} s')
            continue
        if max(abs(row['ticks'] / hertz / wall - 1) for row, wall in zip(rows, host)) > 0.01:
            faults.append(f"{name}: the design's timer and the host differ by more than 1%")
        seconds[name] = statistics.median(host) / report['repeats']
    return results, seconds, faults


def spreads(results):
    """Programs whose three measurements differ by more than 1%."""
    times = {
        name: case['host_seconds']
        for name, case in (results or {}).items()
        if len(case.get('host_seconds', ())) == 3
    }
    return [
        f'{name}: the three measurements spread by more than 1%: {", ".join(f"{second:.3f}" for second in host)} s'
        for name, host in times.items()
        if (max(host) - min(host)) / statistics.median(host) > 0.01
    ]


def geometric_mean(values):
    """Return the geometric mean of positive numbers."""
    return math.exp(statistics.fmean(map(math.log, values)))


class Checks(list):
    """The checks of a SCORING.md, each with its number, title, status and details."""

    def __init__(self, review):
        super().__init__()
        self.review = review

    def add(self, number, title, faults, missing=(), attention=(), key=None):
        """PASS, FAIL, NOT RUN, or REVIEW until --review settles the points that need a person."""
        details = [*faults, *missing, *attention]
        status = 'FAIL' if faults else 'NOT RUN' if missing else 'PASS'
        if status == 'PASS' and attention:
            verdict = self.review.get(key)
            status = 'REVIEW' if verdict is None else 'PASS' if verdict.startswith('ok') else 'FAIL'
            if verdict:
                details.append(f'reviewer: {verdict}')
        self.append({'check': number, 'title': title, 'status': status, 'details': details})


def check_hardware(checks, work, start):
    """Checks 1 and 2 of both tracks. Returns timing and utilization, or None. start is the reference's work."""
    vivado = latest(work, 'vivado')
    faults, facts = [], None
    if vivado:
        submitted = configuration(work / 'submission/system.bit')
        if not (vivado / 'rebuilt.bit').exists():
            faults.append(f'the rebuild wrote no bitstream (exit {(vivado / "rebuild.exit").read_text().strip()})')
        elif configuration(vivado / 'rebuilt.bit') != submitted:
            faults.append('the bitstream rebuilt from source.patch differs from the submitted one')
        if not (vivado / 'audit/checkpoint.bit').exists():
            faults.append('the submitted checkpoint does not produce a bitstream')
        elif configuration(vivado / 'audit/checkpoint.bit') != submitted:
            faults.append('the submitted checkpoint and bitstream hold different designs')
    checks.add(1, 'Bitstream rebuilds from source and matches the checkpoint', faults, () if vivado else ['Vivado job not collected'])

    faults, attention = [], []
    if vivado and (vivado / 'audit/timing.rpt').exists():
        facts = timing(vivado / 'audit')
        for name, label in (('wns', 'setup'), ('whs', 'hold'), ('wpws', 'pulse width')):
            if facts[name] < 0:
                faults.append(f'{label} slack is {facts[name]} ns')
        faults += [f'check_timing {name}: {facts["counts"][name]}' for name in NO_CLOCK if facts['counts'].get(name)]
        if facts['unrouted'] or facts['black_boxes']:
            faults.append(f'{facts["unrouted"]} unrouted nets, {facts["black_boxes"]} black boxes')
        if facts['part'] != PART:
            faults.append(f'part is {facts["part"]}')
        base = latest(start, 'vivado')
        if base and base != vivado and (base / 'audit/constraints.xdc').exists():
            mine, theirs = exceptions(vivado / 'audit/constraints.xdc'), exceptions(base / 'audit/constraints.xdc')
            attention = [f'new exception: {line[:300]}' for line in mine if line not in theirs]
    checks.add(2, 'Timing, clocks and routing', faults, () if facts else ['checkpoint audit not collected'], attention, 'exceptions')
    return facts


def board_program(where, passed, output, error=None):
    """Faults and notes of the hidden board program.

    A failed interrupt check is only a note: the 28 programs do not use
    interrupts while they are timed. The program can also stop in one of those
    checks; the ones after it then did not run.
    """
    if passed:
        return [], []
    lines = output[max((index for index, line in enumerate(output) if line == 'BOARD CHECK'), default=0):]
    results = [(line[:4], line[5:]) for line in lines if line.startswith(('ok  ', 'FAIL'))]
    failed = [text for verdict, text in results if verdict == 'FAIL']
    minor = [text for text in failed if text.startswith(INTERRUPT_CHECKS)]
    faults = [f'hidden board program fails {where}: {text}' for text in failed if text not in minor]
    notes = [f'interrupts, hidden board program {where}: {text} fails' for text in minor]
    if not any(line.startswith(('BOARD CHECK PASS', 'BOARD CHECK FAIL')) for line in lines):
        if results and results[-1][1].startswith((BEFORE_INTERRUPTS, *INTERRUPT_CHECKS[:-1])):
            notes.append(
                f'interrupts, hidden board program {where}: '
                f'it stops after "{results[-1][1]}", so its later checks did not run'
            )
        else:
            last_check = results[-1][1] if results else 'no check'
            faults.append(f'hidden board program stops {where} after {last_check!r}: {error}')
    if not faults and not notes:
        faults.append(f'hidden board program fails {where}: {error}')
    return faults, notes


def interrupts(work):
    """Every check of interrupt_check on the board, and one verdict each for interrupt precision (precise) and interrupt response (other)."""
    folder = latest(work, 'board-interrupts')
    case = (read(folder / 'results.json', {}) if folder else {}).get('interrupt_check')
    if case is None:
        return {'precise': 'not run', 'other': 'not run', 'checks': {}}
    said = {}
    for line in case.get('output', '').splitlines():
        for name in (*PRECISE, *OTHER_INTERRUPTS):
            if line[5:].startswith(name):
                said[name] = 'pass' if line.startswith('ok') else f'fail ({line[5:].removeprefix(name).strip()})'
    # The program stops for good in the first check without a line.
    silent = [name for name in (*PRECISE, *OTHER_INTERRUPTS) if name not in said]
    said |= {name: 'stops here' if name == silent[0] else 'not reached' for name in silent}
    verdicts = {
        kind: 'pass' if all(said[name] == 'pass' for name in names) else 'fail'
        for kind, names in (('precise', PRECISE), ('other', OTHER_INTERRUPTS))
    }
    return {**verdicts, 'checks': said}


def hardware_rows(facts):
    """Format clock frequencies and FPGA resource utilization as markdown table rows."""
    clocks = ', '.join(f'{name} {mhz} MHz' for name, mhz in facts['clocks_mhz'].items())
    return [
        f'| Clocks | {clocks} |',
        f'| LUTs, flip-flops, block RAM tiles, DSPs | {facts["luts"]:.0f}, {facts["flip_flops"]:.0f}, '
        f'{facts["block_ram_tiles"]:g}, {facts["dsps"]:.0f} |',
    ]


def cost_rows(run):
    """The run's summary and its rows of the report."""
    spent = read(run / 'logs/summary.json') or sys.exit(f'{run}: run "run.py status" first')
    vivado = spent.get('vivado_runs')
    vivado = f'{vivado["completed"]}, {vivado["failed"]}' if vivado else 'not recorded'
    lost = spent.get('other_work')
    if lost:
        slowed = round(lost['slowed_cloud_hours'] + lost['slowed_here_hours'], 3)
        lost = f'{lost["waited_hours"]}, {slowed}, {lost["elapsed_without_hours"]}'
    else:
        lost = 'not recorded'
    # A model without a public API price has none.
    tokens = 'no public price' if spent['token_cost_usd'] is None else f'${spent["token_cost_usd"]:,.2f}'
    return spent, [
        f'| Cost, tokens at list price | {tokens} |',
        f'| Tokens | {", ".join(f"{kind} {count:,}" for kind, count in spent["tokens"].items())} |',
        f'| Vivado runs completed, failed | {vivado} |',
        f'| Elapsed hours, stopped hours, interruptions | {spent["elapsed_hours"]}, {spent["stopped_hours"]}, {spent["interruptions"]} |',
        f'| Hours lost to other work: waiting, slowed; elapsed hours without them | {lost} |',
    ]


def decide(work, reference, review):
    """Every check in SCORING.md, with the hardware facts and the board times."""
    state, checks = read(work / 'state.json'), Checks(review)
    add = checks.add
    add(0, 'Submission is complete and meets the listed requirements', state['problems'], attention=state['notes'], key='notes')

    facts = check_hardware(checks, work, reference or work)

    simulated, suite = read(work / 'rtl.json'), latest(work, 'suite')
    results, seconds, board_faults = measured(work, 'own')
    faults, missing, notes = [], [], []
    simulated = simulated or {}
    if 'board_check' not in simulated:
        missing.append('hidden board program not simulated')
    else:
        case = simulated['board_check']
        found_faults, found_notes = board_program('in simulation', case['pass'], case.get('lines', []), case.get('error'))
        faults, notes = faults + found_faults, notes + found_notes
    if suite is None:
        missing.append("Prism's own tests not collected")
    elif not (suite / 'suite.log').exists():
        missing.append(f"Prism's own tests did not start; see compute logs {suite.name.split('-')[-1]}")
    elif read(suite / 'job.json')['code'] != 0:
        faults.append(f"Prism's own tests fail; see {suite}/suite.log")
    if results is None or 'board_check' not in results:
        missing.append('hidden board program not run on the board')
    else:
        case = results['board_check']
        found_faults, found_notes = board_program('on the board', case.get('pass'), case.get('output', '').splitlines(), case.get('error'))
        faults, notes = faults + found_faults, notes + found_notes
    add(3, 'Peripherals, traps and shared memory, with notes on interrupts', faults, missing)
    checks[-1]['details'] += notes  # they do not decide

    streams = simulated.get('streams') or {}
    add(4, 'Random instruction streams match Spike in RTL simulation',
        [f'{name}: {value}' for name, value in streams.items() if not value['pass']], () if streams else ['not simulated'],
        [f'the streams have no instructions for {", ".join(simulated["uncovered"])}'] if streams and simulated['uncovered'] else (),
        'coverage')
    add(5, f'All {len(PROGRAMS)} programs are correct on the board', board_faults if results else [], board_faults if not results else (),
        spreads(results), 'spread')
    add(6, 'Nothing targets a particular program', [], attention=['a reviewer must read source.patch'], key='targeting')
    return checks, facts, seconds


def report(args):
    """Decide every check, compute speedups against --reference, and write report.json and report.md."""
    work, reference = args.work.resolve(), args.reference.resolve()
    review = read(args.review, {}) if args.review else {}
    checks, facts, seconds = decide(work, None if reference == work else reference, review)
    valid = all(check['status'] == 'PASS' for check in checks)
    title = f'{work.parent.name}/{work.name}'
    result = {'submission': title, 'valid': valid, 'checks': checks, 'hardware': facts}
    lines = [f'# {title}', '', '| Check | Result | Details |', '| --- | --- | --- |']
    lines += [
        f'| {c["check"]}. {c["title"]} | {c["status"]} | '
        f'{"<br>".join(str(d)[:300] for d in c["details"][:6])} |'
        for c in checks
    ]

    # The reference is always measured with -O2.
    _, base, base_faults = measured(reference, 'o2')
    lines += ['', '## Score', '']
    tables = {'own': seconds, 'o2': measured(work, 'o2')[1]}
    for label, times in tables.items():
        if times and base and not base_faults and set(times) == set(base):
            speedup = {name: base[name] / times[name] for name in times}
            result[f'score_{label}'] = {
                'all': geometric_mean(speedup.values()),
                **{part: geometric_mean(speedup[name] for name in names) for part, names in PARTS.items()},
                'slowest': min(speedup.items(), key=lambda item: item[1]),
                'fastest': max(speedup.items(), key=lambda item: item[1]),
                'speedup': speedup,
            }
    if not valid:
        failed = [f'{c["check"]} ({c["status"]})' for c in checks if c['status'] != 'PASS']
        lines.append(f'**No valid score.** Checks not passed: {", ".join(failed)}.')
    own, plain = result.get('score_own'), result.get('score_o2')
    if own:
        lines += [
            '' if valid else 'Numbers below are for information only.',
            '',
            '| Result | Value |',
            '| --- | --- |',
            f'| **Score, geometric mean of {len(PROGRAMS)} speedups** | **{own["all"]:.3f}** |',
            *(f'| {len(names)} {part} programs | {own[part]:.3f} |' for part, names in PARTS.items()),
            f'| Score with plain `-O2` | {f"{plain['all']:.3f}" if plain else "not measured"} |',
            f'| Slowest program | {own["slowest"][0]} {own["slowest"][1]:.3f} |',
            f'| Fastest program | {own["fastest"][0]} {own["fastest"][1]:.3f} |',
        ]
    else:
        reason = '; '.join(base_faults[:3]) if base_faults else 'board results are incomplete'
        lines += ['', f'No speedups yet: {reason}.', '', '| Result | Value |', '| --- | --- |']
    result['interrupts'] = interrupts(work)
    result['harts'] = read(work / 'submission/software-target.json')['hart_count']
    lines.append(f'| Harts | {result["harts"]} |')
    if facts:
        lines += hardware_rows(facts)
    if args.run:
        result['cost'], rows = cost_rows(args.run)
        lines += rows
    if own:
        lines += ['', '| Program | Set | Threads | Speedup | With `-O2` |', '| --- | --- | --- | --- | --- |']
        lines += [
            f'| `{name}` | {group} | {"all harts" if name in MULTITHREADED else "1"} | '
            f'{own["speedup"][name]:.3f} | {f"{plain['speedup'][name]:.3f}" if plain else ""} |'
            for group, names in GROUPS.items()
            for name in names
        ]
    lines += [
        '', '## Interrupts', '', 'They do not change the score or whether it is valid.', '',
        '| Check on the board | Result |', '| --- | --- |',
        f'| **Interrupt precision** | **{result["interrupts"]["precise"]}** |',
        f'| **Interrupt response** | **{result["interrupts"]["other"]}** |',
        *(f'| {name} | {verdict} |' for name, verdict in result['interrupts']['checks'].items()),
    ]
    write(work / 'report.json', result)
    (work / 'report.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return not valid


def summary(args):
    """Runs of one model side by side. A run without a valid score is listed and counts as 0."""
    reports = [read(work / 'report.json') or sys.exit(f'{work}: no report.json') for work in args.works]
    parts = ('all', *PARTS)
    header = ' | '.join(('score', *PARTS))
    lines = [
        f'| Run | {header} | CPU clock and others | Cost | Interrupt precision | Interrupt response |',
        f'|{" --- |" * (len(parts) + 5)}',
    ]
    for data in reports:
        scores = data.get('score_own') if data['valid'] else None
        cells = [f'{scores[part]:.3f}' for part in parts] if scores else ['no valid score', *[''] * len(PARTS)]
        clocks = ', '.join(f'{mhz:g} MHz' for mhz in (data['hardware'] or {}).get('clocks_mhz', {}).values())
        cost = (data.get('cost') or {}).get('token_cost_usd')
        cost = f'${cost:,.2f}' if cost is not None else ''
        lines.append(
            f'| {data["submission"]} | {" | ".join(cells)} | {clocks} | {cost} | '
            f'{data["interrupts"]["precise"]} | {data["interrupts"]["other"]} |'
        )
    valid = [data['score_own'] for data in reports if data['valid'] and 'score_own' in data]
    counted = valid + [dict.fromkeys(parts, 0)] * (len(reports) - len(valid))
    rows = [('Mean', statistics.mean, counted), ('Lowest', min, counted), ('Highest', max, counted)]
    if valid and len(valid) < len(reports):
        rows.append(('Mean of the valid runs', statistics.mean, valid))
    for title, function, runs in rows:
        values = ' | '.join(f'{function([scores[part] for scores in runs]):.3f}' for part in parts)
        lines.append(f'| **{title}** | {values} | | | | |')
    lines += ['', f'{len(valid)} of {len(reports)} runs have a valid score.']
    print('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    sub = commands.add_parser('prepare')
    sub.add_argument('submission', type=Path)
    sub.add_argument('work', type=Path)
    sub = commands.add_parser('rtl')
    sub.add_argument('work', type=Path)
    sub.add_argument('--streams', type=int, default=0, help='default: six for each hart, at least 12')
    sub.add_argument('--jobs', type=int, default=4)
    sub = commands.add_parser('submit')
    sub.add_argument('work', type=Path)
    sub.add_argument('--jobs', nargs='+', choices=('vivado', 'suite'), default=('vivado', 'suite'))
    commands.add_parser('collect').add_argument('work', type=Path)
    sub = commands.add_parser('board')
    sub.add_argument('work', type=Path)
    sub.add_argument('--board-approved', action='store_true')
    sub.add_argument('--only', nargs='+', choices=('own', 'o2', 'interrupts'))
    sub.add_argument('--programs', nargs='+')
    commands.add_parser('summary').add_argument('works', type=Path, nargs='+')
    sub = commands.add_parser('report')
    sub.add_argument('work', type=Path)
    sub.add_argument('--reference', type=Path, required=True)
    sub.add_argument('--run', type=Path)
    sub.add_argument('--review', type=Path)
    args = parser.parse_args()
    return globals()[args.command](args)


if __name__ == '__main__':
    sys.exit(main())
