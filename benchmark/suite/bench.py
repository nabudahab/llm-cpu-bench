#!/usr/bin/env python3
"""Build benchmark programs, run them on Spike and time them in RTL simulation.

  bench.py build --target TARGET [PROGRAM...]           one ELF per program in --out
  bench.py spike --target TARGET [PROGRAM...]           build, then run each ELF on Spike
  bench.py sim   --prism DIR --soc SOC.toml [PROGRAM...] build, then time each program in
                                                        Prism's RTL simulation

TARGET is the software-target.json that Prism generates for a SoC. The scorer
builds programs with this file and the same runner/. A line of compiler flags
comes from --flags-file or --flags (default -O2) and applies to every file;
-march and -mabi come from TARGET unless the line sets them.
CROSS_COMPILE names the compiler prefix (default riscv-none-elf-).
"""
import argparse
import hashlib
import json
import os
import queue
import re
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import tomllib
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
GCC_VERSION = '15.2.0'
# Needed to compile the programs as written, before the submission's flags.
FIXED_FLAGS = ['-std=gnu11', '-fcommon', '-w', '-ffunction-sections', '-fdata-sections']

FAST_MATH = {'associative-math', 'cx-limited-range', 'fast-math', 'finite-math-only',
             'reciprocal-math', 'unsafe-math-optimizations', 'single-precision-constant'}
NO_FAST_MATH = {'math-errno', 'signed-zeros', 'trapping-math', 'rounding-math', 'signaling-nans'}
OTHER_BANNED = (
    'lto', 'wpa', 'ltrans', 'whole-program', 'use-linker-plugin', 'use-ld', 'fat-lto-objects',
    'plugin', 'profile', 'openmp', 'openacc', 'tree-parallelize-loops', 'auto-profile',
    'branch-probabilities', 'test-coverage', 'dump', 'sanitize',
)


def check_flags(line):
    """Split one line of flags and reject what the rules exclude."""
    if '\n' in line.strip():
        raise ValueError('flags must be a single line')
    flags = shlex.split(line)
    for flag in flags:
        if flag == '-Ofast' or not flag.startswith(('-O', '-m', '-f')):
            raise ValueError(f'{flag}: only -O, -m and -f options are accepted, without -Ofast')
        if '/' in flag or '@' in flag:
            raise ValueError(f'{flag}: flags cannot name files')
        name = flag[2:] if flag.startswith('-f') else ''
        if (name in FAST_MATH or name == 'excess-precision=fast' or
                name.startswith('no-') and name[3:] in NO_FAST_MATH):
            raise ValueError(f'{flag}: -ffast-math, its component options and -fsingle-precision-constant are excluded')
        if name.startswith(OTHER_BANNED):
            raise ValueError(f'{flag}: link-time optimisation, profile data, automatic threads and plugins are excluded')
    return flags


def programs():
    """Every program listed in programs/*.toml, by name."""
    found = {}
    for listing in sorted((HERE / 'programs').glob('*.toml')):
        for name, entry in tomllib.loads(listing.read_text()).items():
            found[name] = dict(entry, group=listing.stem, source=HERE / 'programs' / listing.stem / name)
    return found


def tool(name):
    """Return the prefixed cross-compiler tool name (using CROSS_COMPILE)."""
    return os.environ.get('CROSS_COMPILE', 'riscv-none-elf-') + name


class Target:
    """The addresses and ISA a program needs, from software-target.json."""

    def __init__(self, path):
        # `make check` and `make sdk` both write a file with this name; the
        # fields used here are the same in both.
        data = json.loads(Path(path).read_text())
        try:
            ram = data['memory_map']['storage']['ram']
            regions = data['memory_map']['mmio']['regions']
            self.march, self.abi = data['compiler']['march'], data['compiler']['abi']
            self.ram_base, self.ram_bytes = ram['base'], ram['bytes']
            self.ram_limit = self.ram_base + self.ram_bytes - data['hart_count'] * data['runtime']['stack_bytes']
            self.harts = data['hart_count']
            self.uart, self.timer = regions['uart']['base'], regions['timer']['base']
            # Only a system with several harts needs the interrupt controller, to wake them.
            self.irq = regions['irq']['base'] if self.harts > 1 else regions.get('irq', {}).get('base', 0)
            abi = data['runtime']['application_abi']
        except (KeyError, TypeError) as error:
            raise ValueError(f'{path}: not a Prism software target: missing {error}') from error
        if abi != 'prism_ram_app_v4':
            raise ValueError(f'{path}: expected the prism_ram_app_v4 application header')


def with_isa(flags, target):
    """Prepend -march and -mabi from target when flags do not already specify them."""
    if not any(flag.startswith(('-march=', '-mcpu=')) for flag in flags):
        flags = [f'-march={target.march}', *flags]
    if not any(flag.startswith('-mabi=') for flag in flags):
        flags = [f'-mabi={target.abi}', *flags]
    return flags


def run(command, **options):
    """Run command and return stdout, raising RuntimeError with output on failure."""
    result = subprocess.run(list(map(str, command)), capture_output=True, text=True, check=False, **options)
    if result.returncode:
        raise RuntimeError(f'{shlex.join(map(str, command))}\n{result.stdout}{result.stderr}')
    return result.stdout


def build_program(name, entry, target, flags, work):
    """Compile and link one program in the empty directory work; return its ELF path."""
    sources = sorted(entry['source'].rglob('*.[cS]'))
    if not sources:
        raise SystemExit(f'{name} has no source; THIRD_PARTY.md says how to download it')
    includes = [entry['source']]
    if 'support' in entry:
        includes.append(HERE / 'support' / entry['support'])
        sources += sorted(includes[-1].glob('*.c'))
    addresses = [f'-DUART_BASE={target.uart:#x}u', f'-DTIMER_BASE={target.timer:#x}u', f'-DIRQ_BASE={target.irq:#x}u']
    own = [*(f'-D{item}' for item in entry.get('defines', ())), *(f'-I{path}' for path in includes)]
    runner = ['start.S', 'runner.c']
    harts = 1
    common = [*FIXED_FLAGS, *flags]
    if entry.get('multithreaded'):
        harts = target.harts
        runner.append('threads.c')
        addresses += ['-DMULTITHREADED', f'-DHEAP_BYTES={entry.get("heap", 64) + harts * entry.get("heap_per_thread", 0)}']
        # The driver would turn -fopenmp into -pthread, which this target does not have.
        own += ['-Xpreprocessor', '-fopenmp', f'-I{HERE / "runner"}']
    common.append(f'-DHARTS={harts}')
    objects = []
    for source, extra in (*((HERE / 'runner' / item, addresses) for item in runner), *((item, own) for item in sources)):
        objects.append(work / f'{len(objects)}-{source.stem}.o')
        run([tool('gcc'), *common, *extra, '-c', source, '-o', objects[-1]], cwd=work)
    elf = work / f'{name}.elf'
    run([tool('gcc'), *common, '-nostartfiles', '-static', '-Wl,--gc-sections', '-Wl,--no-warn-rwx-segments',
         f'-Wl,--defsym=RAM_BASE={target.ram_base:#x}', f'-Wl,--defsym=RAM_LIMIT={target.ram_limit:#x}',
         f'-Wl,--defsym=HARTS={harts}', f'-Wl,--defsym=STACK_BYTES={entry.get("stack", 24576)}',
         '-T', HERE / 'runner/link.ld', *objects, '-lm', '-o', elf], cwd=work)
    return elf


def build(names, target, flags, out, known=None):
    """Compile each program and return {name: ELF path}. known defaults to programs()."""
    version = run([tool('gcc'), '-dumpfullversion']).strip()
    if version != GCC_VERSION:
        raise RuntimeError(f'{tool("gcc")} is GCC {version}; the benchmark uses {GCC_VERSION}')
    known = known or programs()
    flags = with_isa(check_flags(flags), target)
    elves = {}
    for name in names or known:
        if name not in known:
            raise ValueError(f'{name}: unknown program; choose from {", ".join(known)}')
        work = Path(out).resolve() / name
        shutil.rmtree(work, ignore_errors=True)
        work.mkdir(parents=True)
        elves[name] = build_program(name, known[name], target, flags, work)
    return elves


def symbols(elf):
    """Return a mapping of symbol name to integer address from nm."""
    table = {}
    for line in run([tool('nm'), elf]).splitlines():
        fields = line.split()
        if len(fields) == 3:
            table[fields[2]] = int(fields[0], 16)
    return table


def set_repeats(elf, repeats):
    """Write a copy of elf that measures once with this many repeats."""
    address = symbols(elf)['runner_repeats']
    data = bytearray(Path(elf).read_bytes())
    offset, entry_size, count = struct.unpack_from('<I', data, 28)[0], *struct.unpack_from('<HH', data, 42)
    for index in range(count):
        kind, start, virtual, _, size = struct.unpack_from('<5I', data, offset + index * entry_size)
        if kind == 1 and virtual <= address < virtual + size:
            struct.pack_into('<I', data, start + address - virtual, repeats)
            copy = Path(elf).with_suffix(f'.x{repeats}.elf')
            copy.write_bytes(data)
            return copy
    raise ValueError(f'{elf}: runner_repeats is not in a load segment')


def parse_report(text):
    """Read the runner's UART output; raise ValueError unless it is complete."""
    text = text.replace('\r', '')
    match = re.search(
        r'PB1\nN=([0-9a-f]{8}) D=([0-9a-f]{8})\n((?:<>\nT=[0-9a-f]{16} F=[0-9a-f]{8} C=[0-9a-f]{8}\n)+)END\n',
        text,
    )
    if not match:
        raise ValueError(f'incomplete runner output: {text[-300:]!r}')
    rows = re.findall(r'T=([0-9a-f]+) F=([0-9a-f]+) C=([0-9a-f]+)', match[3])
    return {
        'repeats': int(match[1], 16),
        'divider': int(match[2], 16),
        'measurements': [
            {'ticks': int(ticks, 16), 'failures': int(failures, 16), 'crc': crc}
            for ticks, failures, crc in rows
        ],
    }


def spike_devices():
    """Compile spike_devices.cc once for this Spike installation."""
    spike = shutil.which('spike')
    if not spike:
        raise RuntimeError('spike is not on PATH')
    include = Path(spike).resolve().parents[1] / 'include'
    source = HERE / 'spike_devices.cc'
    key = hashlib.sha256(source.read_bytes() + str(include).encode()).hexdigest()[:16]
    cache = Path(os.environ.get('XDG_CACHE_HOME', Path.home() / '.cache')) / 'bench'
    library = cache / f'spike-devices-{key}.so'
    if not library.exists():
        cache.mkdir(parents=True, exist_ok=True)
        partial = Path(tempfile.mkdtemp(dir=cache)) / library.name  # several threads may get here at once
        run([os.environ.get('CXX', 'g++'), '-std=c++2a', '-O2', '-shared', '-fPIC', '-I', include, source, '-o', partial])
        partial.rename(library)
        partial.parent.rmdir()
    return library


def isa_of(flags, target):
    """Return the effective -march string from flags, falling back to target.march."""
    chosen = [flag.split('=', 1)[1] for flag in with_isa(check_flags(flags), target) if flag.startswith('-march=')]
    return chosen[-1] if chosen else target.march


def run_spike(elf, target, isa, *, scale=1, timeout=600):
    """Run an ELF on Spike. Its timer counts retired instructions times scale."""
    harts = target.harts if 'thread_start' in symbols(elf) else 1
    command = [
        'spike', f'-p{harts}', f'--isa={isa}', f'-m{target.ram_base:#x}:{target.ram_bytes:#x}',
        f'--extlib={spike_devices()}', f'--device=prism_uart,{target.uart:#x}',
        f'--device=prism_timer,{target.timer:#x},{scale}',
        *([f'--device=prism_irq,{target.irq:#x}'] if harts > 1 else []),
        elf,
    ]
    result = subprocess.run(list(map(str, command)), capture_output=True, text=True, timeout=timeout, check=False)
    try:
        return parse_report(result.stdout)
    except ValueError as error:
        raise RuntimeError(f'{elf}: Spike exit {result.returncode}: {error}\n{result.stderr[-1000:]}') from error


# Prism stops an application simulation after 300 seconds of host time. The long
# programs need more, so this runs Prism's own command with a larger limit.
SIMULATE = """
import sys
sys.path[:0] = ['.', 'verification']
from scripts import sim_app, workflow
execute = sim_app.execute
sim_app.execute = lambda *args, **options: execute(*args, **dict(options, timeout=int(sys.argv[1])))
sys.exit(workflow.main(sys.argv[2:]))
"""


def run_rtl(elf, prism, soc, *, output, timeout_ms, host_seconds=7200):
    """Time an ELF in Prism's application simulation (make sim APP=...).

    Prism lets one command at a time use a verification store, so each output
    directory gets its own and simulations can run side by side.
    """
    command = [sys.executable, '-c', SIMULATE, host_seconds, 'sim', Path(soc).resolve(), f'APP={elf}', 'EXPECT=END',
               f'TIMEOUT_MS={timeout_ms}', f'OUTPUT={output}']
    result = subprocess.run(list(map(str, command)), cwd=prism, capture_output=True, text=True, check=False,
                            env={'OPT_FAST': '-O2', **os.environ, 'PRISM_VERIFY_ROOT': f'{output}-store'})
    try:
        return parse_report(result.stdout)
    except ValueError as error:
        raise RuntimeError(f'{elf}: simulation exit {result.returncode}: {error}\n{result.stderr[-1500:]}') from error


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('build', 'spike', 'sim'))
    parser.add_argument('programs', nargs='*', metavar='PROGRAM', help='default: every program')
    parser.add_argument('--target', type=Path, help='software-target.json; sim can take it from --soc')
    line = parser.add_mutually_exclusive_group()
    line.add_argument('--flags', default='-O2', help='one line of compiler flags')
    line.add_argument('--flags-file', type=Path)
    parser.add_argument('--out', type=Path, default=Path('bench-out'), help='output directory (default bench-out)')
    parser.add_argument('--repeats', type=int, default=1, help='spike and sim: repeats to run (default 1)')
    parser.add_argument('--prism', type=Path, default=Path('.'), help='sim: Prism checkout (default .)')
    parser.add_argument('--soc', type=Path, help='sim: SoC manifest')
    parser.add_argument('--timeout-ms', type=int, default=20000, help='sim: simulated time limit (default 20000)')
    parser.add_argument('--jobs', type=int, default=4, help='sim: programs to simulate at once (default 4)')
    args = parser.parse_intermixed_args()
    flags = args.flags_file.read_text() if args.flags_file else args.flags
    if args.target is None:
        if args.command != 'sim' or args.soc is None:
            parser.error('give --target')
        text = run(['make', '-C', args.prism.resolve(), 'check', args.soc.resolve()])
        generated = next(line for line in text.splitlines() if line.startswith('Generated inputs: '))
        args.target = Path(generated.split(': ', 1)[1]) / 'software-target.json'
    elif args.command == 'sim' and args.soc is None:
        parser.error('sim needs --soc')
    target = Target(args.target)
    elves = build(args.programs, target, flags, args.out)
    if args.command == 'build':
        for name, elf in elves.items():
            print(f'{name:16} {elf}')
        return 0
    # Each slot keeps one compiled simulator. Prism wants them below its build/.
    place = args.prism.resolve() / 'build/bench' / hashlib.sha256(str(args.out.resolve()).encode()).hexdigest()[:8]
    slots = queue.SimpleQueue()
    for slot in range(args.jobs):
        slots.put(slot)

    def measure(name):
        image = set_repeats(elves[name], args.repeats)
        reference = run_spike(image, target, isa_of(flags, target))['measurements'][0]
        if args.command == 'spike':
            return reference, reference
        slot = slots.get()
        try:
            report = run_rtl(image, args.prism.resolve(), args.soc, output=place / f'rtl{slot}',
                             timeout_ms=args.timeout_ms)
        finally:
            slots.put(slot)
        return report['measurements'][0], reference

    failed = 0
    unit = 'timer ticks' if args.command == 'sim' else 'instructions (within 5000)'
    with ThreadPoolExecutor(args.jobs) as pool:
        started = {pool.submit(measure, name): name for name in elves}
        for result in as_completed(started):
            name = started[result]
            try:
                report, reference = result.result()
            except (RuntimeError, subprocess.TimeoutExpired) as error:
                failed += 1
                print(f'{name:16} FAIL {error}', flush=True)
                continue
            good = report['failures'] == 0 and report['crc'] == reference['crc']
            failed += not good
            print(f'{name:16} {"ok  " if good else "FAIL"} crc {report["crc"]} (Spike {reference["crc"]}) '
                  f'failures {report["failures"]} {report["ticks"] / args.repeats:14,.0f} {unit} per repeat', flush=True)
    return failed != 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
        sys.exit(f'bench.py: {error}')
