#!/usr/bin/env python3
"""Rehearse the checks that a submission must pass, on a clean copy of the starting commit.

  compute submit --repo --input submission --timeout 28800 -- python3 practice/check.py
  python3 practice/check.py --only files programs random    some of the steps; "vivado" needs a cloud job

It applies submission/source.patch to the starting commit in build/check/, so it
also finds files that the patch lacks. The steps:
  files      the submission is complete, its flags are allowed, its manifests pass
             "make check", its RAM and peripherals suffice, and software-target.json matches
  programs   the eight practice programs, built with flags.txt, match Spike in simulation
  random     random programs on every hart match Spike (random_test.py)
  prism      Prism's own tests for your SoC ("make sim SOC.toml")
  vivado     build.sh rebuilds the same bitstream, routed.dcp holds the same design, and
             the timing report is clean
The scorer has other random programs, twenty more programs, and a program of its
own for the devices, interrupts, traps and shared memory. This rehearsal passing
is therefore necessary, and not a guarantee.
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path.cwd()
SENT, WORK = ROOT / 'submission', ROOT / 'build/check'
TREE = WORK / 'tree'
FILES = ('system.bit', 'routed.dcp', 'software-target.json', 'build.sh', 'flags.txt', 'source.patch', 'REPORT.md')
HAZARD3 = 'source/core_tiles/hazard3/upstream'
STEPS = ('files', 'programs', 'random', 'prism', 'vivado')
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bench


def found(pattern, text):
    """Return the first regex capture group or raise Failed."""
    match = re.search(pattern, text, re.MULTILINE)
    if not match:
        raise Failed(f'expected {pattern!r} in: {text[-500:]}')
    return match[1]


class Failed(Exception):
    """Raised when a rehearsal step fails."""


def run(*command, folder=TREE, log=None):
    """Run command in folder, optionally saving output to WORK/log, and raise Failed on error."""
    done = subprocess.run(
        [str(part) for part in command],
        cwd=folder, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', check=False,
    )
    if log:
        (WORK / log).write_text(done.stdout)
    if done.returncode:
        tail = done.stdout[-1500:]
        suffix = f'\nall output: {WORK / log}' if log else ''
        raise Failed(f'{" ".join(map(str, command))}: exit {done.returncode}\n{tail}{suffix}')
    return done.stdout


def copy_start():
    """The starting commit with the patch, and of practice/ only what the scorer has when it runs build.sh."""
    shutil.rmtree(WORK, ignore_errors=True)
    TREE.mkdir(parents=True)
    shutil.copytree(ROOT / '.git', TREE / '.git', symlinks=True)
    run('git', 'checkout', '-q', '-f', '--detach', 'start')
    run('git', '-c', 'protocol.file.allow=always', 'submodule', 'update', '-q', '--init', '--no-fetch', HAZARD3)
    if (SENT / 'source.patch').stat().st_size:
        run('git', 'apply', '--index', '--whitespace=nowarn', SENT / 'source.patch')
    (TREE / 'practice').mkdir()
    shutil.copy(SENT / 'build.sh', TREE / 'practice/build.sh')
    shutil.copy(ROOT / 'practice/fmax.tcl', TREE / 'practice')


def files(names):
    """Check manifests, RAM, peripherals, compiler flags and software-target.json consistency."""
    built = {}
    for manifest in (names['SOC'], names['SYSTEM']):
        text = run('make', 'check', manifest)
        if manifest == names['SOC']:
            generated = found(r'^Generated inputs: (?:/work/prism/build/check/tree/)?(.+)$', text)
            built = json.loads((TREE / generated / 'software-target.json').read_text())
    sent, faults = json.loads((SENT / 'software-target.json').read_text()), []
    regions = ('memory_map', 'mmio', 'regions')
    checked_fields = (
        ('compiler', 'march'),
        ('compiler', 'abi'),
        ('hart_count',),
        ('runtime', 'stack_bytes'),
        ('memory_map', 'storage'),
        (*regions, 'uart', 'base'),
        (*regions, 'timer', 'base'),
    )
    for keys in checked_fields:
        here, there = built, sent
        for key in keys:
            here, there = here.get(key) or {}, there.get(key) or {}
        if here != there:
            faults.append(
                f'software-target.json does not match the patched source: '
                f'{".".join(keys)} is {there}, the source gives {here}'
            )
    needed = 128 + 8 * max(0, built['hart_count'] - 4)
    if built['memory_map']['storage']['ram']['bytes'] < needed * 1024:
        faults.append(f'less than {needed} KiB of RAM for {built["hart_count"]} harts')
    installed = [device['component'] for device in built['peripherals']]
    faults += [
        f'{installed.count(name)} {name}, at least {count} needed'
        for name, count in (('uart', 1), ('gpio', 2), ('spi', 1))
        if installed.count(name) < count
    ]
    try:
        bench.check_flags((SENT / 'flags.txt').read_text().strip())
    except ValueError as error:
        faults.append(f'flags.txt: {error}')
    if faults:
        raise Failed('\n'.join(faults))


def programs(names):
    """Simulate the eight practice programs with submission/flags.txt."""
    run(
        sys.executable, ROOT / 'practice/bench.py', 'sim', '--prism', TREE, '--soc', TREE / names['SOC'],
        '--out', WORK / 'programs', '--jobs', 2, '--flags-file', SENT / 'flags.txt', log='programs.log',
    )


def random(names):
    """Run random instruction programs on every hart in RTL simulation."""
    harts = json.loads((SENT / 'software-target.json').read_text())['hart_count']
    run(sys.executable, ROOT / 'practice/random_test.py', names['SOC'], '--count', 12 * harts, '--jobs', 2, log='random.log')


def prism(names):
    """Run Prism's own verification suite for the SoC."""
    run('make', 'sim', names['SOC'], 'JOBS=2', log='prism.log')


def configuration(path):
    """A bitstream without its header, which has the date."""
    data = path.read_bytes()
    return data[data.index(b'\xaa\x99\x55\x66'):]


def vivado(_):
    """Verify timing, routing, checkpoint/bitstream equivalence and rebuild reproducibility."""
    if not shutil.which('vivado') or subprocess.run(['vivado', '-version'], capture_output=True, check=False).returncode:
        raise Failed('Vivado is only on the cloud machines; send this step with "compute"')
    run(
        'vivado', '-mode', 'batch', '-nojournal', '-source', ROOT / 'practice/timing.tcl',
        '-tclargs', SENT / 'routed.dcp', WORK / 'timing', log='timing.log',
    )
    text, faults = (WORK / 'timing/timing.rpt').read_text(errors='replace'), []
    numbers = re.search(r'WNS\(ns\).*?\n[ -]+\n\s*(.+)', text)
    if not numbers:
        raise Failed('the timing report has no summary')
    fields = numbers[1].split()
    faults += [
        f'{name} slack is {value} ns'
        for name, value in (('setup', fields[0]), ('hold', fields[4]), ('pulse width', fields[8]))
        if float(value) < 0
    ]
    bad_timing = ('no_clock', 'unconstrained_internal_endpoints', 'multiple_clock', 'generated_clocks', 'loops', 'latch_loops')
    faults += [
        f'check_timing: {line}'
        for line in re.findall(r'^\d+\. checking (\S+ \([1-9]\d*\))', text, re.MULTILINE)
        if line.split()[0] in bad_timing
    ]
    nets = (WORK / 'timing/route.rpt').read_text(errors='replace')
    count = {label: int(found(rf'# of {label}\.*\s*:\s*(\d+)', nets)) for label in ('routable nets', 'fully routed nets')}
    if count['routable nets'] != count['fully routed nets']:
        faults.append(f'{count["routable nets"] - count["fully routed nets"]} nets are not routed')
    sent = configuration(SENT / 'system.bit')
    if configuration(WORK / 'timing/checkpoint.bit') != sent:
        faults.append('routed.dcp and system.bit hold different designs')
    run('bash', 'practice/build.sh', 'build/systems/submission', log='build.log')
    made = sorted((TREE / 'build/systems').rglob('*.bit'), key=lambda path: path.stat().st_mtime)
    if not made:
        faults.append('build.sh wrote no bitstream')
    elif configuration(made[-1]) != sent:
        faults.append('build.sh makes another bitstream than system.bit; submit the files that it writes')
    if faults:
        raise Failed('\n'.join(faults))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--only', nargs='+', choices=STEPS, default=STEPS)
    args = parser.parse_args()
    if missing := [name for name in FILES if not (SENT / name).is_file()]:
        sys.exit(f'submission/ has no {", ".join(missing)}')
    names = dict(re.findall(r'^(SOC|SYSTEM)=(\S+)$', (SENT / 'build.sh').read_text(), re.MULTILINE))
    if set(names) != {'SOC', 'SYSTEM'}:
        sys.exit('submission/build.sh must name the manifests in a line SOC=... and a line SYSTEM=...')
    bad = 0
    try:
        copy_start()
        for step in args.only:
            print(f'....  {step}', flush=True)
            try:
                {'files': files, 'programs': programs, 'random': random, 'prism': prism, 'vivado': vivado}[step](names)
                print(f'PASS  {step}', flush=True)
            except Failed as error:
                bad += 1
                print(f'FAIL  {step}\n{error}', flush=True)
    except Failed as error:
        sys.exit(f'FAIL  the clean copy\n{error}')
    return bad != 0


if __name__ == '__main__':
    sys.exit(main())
