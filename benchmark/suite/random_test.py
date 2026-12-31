#!/usr/bin/env python3
"""Run random programs on your CPU in RTL simulation and compare the results with Spike.

  python3 practice/random_test.py SOC.toml                        20 programs, on all harts in turn
  python3 practice/random_test.py SOC.toml --count 200 --jobs 4   a longer test; send it with "compute"
  python3 practice/random_test.py SOC.toml --mix floating --hart 0 --seed 1 --count 30
  python3 practice/random_test.py SOC.toml --mix even --hart 0 --seed 17 --count 1 --instructions 300
                                                                  one program, made shorter to find a fault

llvm-snippy writes each program for the instruction set of your SoC, from a seed.
The program starts with random registers and memory. Afterwards the registers
that a function may change, fcsr and the memory are compared through a CRC. The
other harts wait. "HANG" means that the program did not end.

The mixes differ in how often each kind of instruction comes up, and find
different faults: long runs of one kind fill queues and register files that an
ordinary mix never fills. Without --mix they take turns:
MIXES

Not covered: traps, interrupts, CSRs other than fcsr, LR/SC, FENCE, jumps
through registers, vector instructions, and harts that share memory. "make sim
SOC.toml" tests most of those.
"""
import argparse
import queue
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench

# A name's first match decides. None: not generated.
KINDS = (
    (None, r'Pseudo|Read|Write|Swap|CSR|E(CALL|BREAK)|C_EBREAK|[MSD]RET|WFI|SFENCE|FENCE|(C_)?UNIMP|LR_|SC_|C?_?JALR?$|C_J|.*(HINT|NOP|SP|SPN)$|CM_|V'),
    ('atomic', r'AMO'),
    ('branch', r'(BEQ|BNE|BLTU?|BGEU?|C_BEQZ|C_BNEZ)$'),
    ('memory', r'(C_)?(LBU?|LHU?|LW|SB|SH|SW)$'),
    ('float memory', r'(C_)?F(LH|LW|LD|SH|SW|SD)$'),
    ('float', r'F'),
    ('integer', r''),
)
# The share of each kind. "even" gives every instruction the same chance.
MIXES = {'even': None,
         'ordinary': {'integer': 45, 'memory': 20, 'float memory': 8, 'float': 15, 'atomic': 4, 'branch': 8},
         'integer': {'integer': 90, 'branch': 10},
         'floating': {'float': 85, 'integer': 10, 'branch': 5},
         'memory': {'memory': 50, 'float memory': 15, 'atomic': 10, 'integer': 20, 'branch': 5},
         'branches': {'branch': 35, 'integer': 45, 'memory': 20}}
CODE, CONSTANTS, WINDOW = 0x6000, 0x1000, 0x1000  # bytes of RAM for a program, its constants and its data

WRAPPER = f'''\
    .option arch, +zicsr, +zifencei
    .text
    .globl random_main
    .balign 4
random_main:
    addi sp, sp, -16
    sw ra, 0(sp)
    call place_program
    fence.i
#ifdef __riscv_flen
    csrwi fcsr, 0
#endif
    la t0, region
    jalr t0
    la ra, results
    .irp r, 5,6,7,10,11,12,13,14,15,16,17,28,29,30,31
    sw x\\r, 4*\\r(ra)
    .endr
#ifdef __riscv_flen
    .irp r, 0,1,2,3,4,5,6,7,10,11,12,13,14,15,16,17,28,29,30,31
#if __riscv_flen >= 64
    fsd f\\r, 128+8*\\r(ra)
#else
    fsw f\\r, 128+8*\\r(ra)
#endif
    .endr
    csrr a0, fcsr
    sw a0, 0(ra)
    csrwi fcsr, 0
#endif
    call keep_window
    lw ra, 0(sp)
    addi sp, sp, 16
    li a0, 0
    ret
    .section .rodata
    .globl code, constants, region
    .balign 8
code: .incbin "code.bin"
constants: .incbin "constants.bin"
    .bss
    .balign 16
results: .zero 384
    .section .noinit, "aw", @nobits
    .balign 4096
region: .zero {CODE + CONSTANTS + WINDOW}
'''
PLACE = f'''\
#include <stdint.h>
#include <string.h>
#include "threads.h"
extern const char code[], constants[];
extern char region[];
static uint32_t window[{WINDOW // 4}];
int random_main(void);
void place_program(void)
{{
    volatile uint32_t *data = (volatile uint32_t *)(region + {CODE + CONSTANTS});
    uint32_t state = 1;
    memcpy(region, code, {CODE});
    memcpy(region + {CODE}, constants, {CONSTANTS});
    for (int i = 0; i < {WINDOW // 4}; i++) {{
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        data[i] = state;
    }}
}}
void keep_window(void)
{{
    volatile uint32_t *data = (volatile uint32_t *)(region + {CODE + CONSTANTS});
    for (int i = 0; i < {WINDOW // 4}; i++) {{
        window[i] = data[i];
    }}
}}
#if HARTS > 1
static int result;
static void on_one_hart(void *unused)
{{
    (void)unused;
    if (thread_id() == ONLY_HART) {{
        result = random_main();
    }}
}}
int bench_main(void)
{{
    thread_run(on_one_hart, 0, THREADS);
    return result;
}}
const void *bench_output(int block, uint32_t *bytes)
{{
    extern char __data_start[], __bss_end[];
    *bytes = (uint32_t)(__bss_end - __data_start);
    return block ? 0 : __data_start;
}}
#else
int bench_main(void)
{{
    return random_main();
}}
#endif
'''


def configuration(base, target, mix=None, names=()):
    """Build the YAML configuration passed to llvm-snippy for one instruction mix."""
    lines = ['sections:']
    sections = (('rx', 0, CODE, 'rx'), ('ro', CODE, CONSTANTS, 'r'), ('rw', CODE + CONSTANTS, WINDOW, 'rw'))
    for name, offset, size, access in sections:
        lines.append(
            f'  - {{name: {name}, VMA: {base + offset:#x}, SIZE: {size:#x}, LMA: {base + offset:#x}, ACCESS: {access}}}'
        )
    # One range for each size of access, so that every address is aligned and small and large accesses overlap.
    lines += [
        'access-ranges:',
        f'  - {{start: {base + CODE + CONSTANTS:#x}, size: {WINDOW // 2:#x}, stride: 8, first-offset: 0, last-offset: 0}}',
        'branches: {loop-ratio: 0.1, number-of-loop-iterations: {min: 2, max: 4}, max-depth: {if: 5, loop: 1}}',
        'options:',
        '  mtriple: "riscv32"',
        f'  march: "{target.march}"',
        f'  mabi: "{target.abi}"',
        '  honor-target-abi: true',
        '  external-stack: true',
        '  last-instr: "RET"',
        '  model-plugin: "None"',
        '  init-regs-in-elf: true',
    ]
    if re.match(r'rv32i[a-z]*f', target.march):
        lines.append('  riscv-init-fregs-from-memory: true')
    if mix:
        kinds = {}
        for name in names:
            kind = next(kind for kind, pattern in KINDS if re.match(pattern, name))
            if kind:
                kinds.setdefault(kind, []).append(name)
        shares = MIXES[mix] or {kind: len(members) for kind, members in kinds.items()}
        lines.append('histogram:')
        lines += [
            f'  - [{name}, {share / len(kinds[kind]):.4f}]'
            for kind, share in shares.items()
            for name in kinds.get(kind, ())
        ]
    return '\n'.join(lines) + '\n'


def instructions(target, work):
    """Query llvm-snippy for all opcode names supported by target.march."""
    path = work / 'names.yaml'
    path.write_text(configuration(target.ram_base, target))
    done = subprocess.run(['llvm-snippy', path, '--list-opcode-names'], capture_output=True, text=True, check=False)
    names = re.findall(r'^\s*\d+ (\w+)\s*$', done.stdout, re.MULTILINE)
    if not names:
        sys.exit(f'llvm-snippy does not know {target.march}:\n{done.stderr[-1500:]}')
    return names


class Test:
    """Generates, compiles, simulates and checks random programs for one SoC."""

    def __init__(self, args, target, work):
        self.args, self.target, self.work = args, target, work
        self.names = instructions(target, work)
        # The program's place in RAM does not depend on its contents, so find it once.
        self.region = bench.symbols(self.build('layout', 0, bytes(CODE), bytes(CONSTANTS)))['region']

    def build(self, name, hart, code, constants):
        """Wrap generated code and constants binaries into an ELF runnable on hart."""
        source = self.work / 'source' / name
        shutil.rmtree(source, ignore_errors=True)
        source.mkdir(parents=True)
        (source / 'code.bin').write_bytes(code)
        (source / 'constants.bin').write_bytes(constants)
        (source / 'run.S').write_text(WRAPPER.replace('.incbin "', f'.incbin "{source}/'))
        (source / 'place.c').write_text(PLACE)
        entry: dict = {'source': source, 'stack': 4096, 'defines': [f'ONLY_HART={hart}']}
        if self.target.harts > 1:
            entry['multithreaded'] = True
        else:
            entry['defines'].append('HARTS=1')
            shutil.copy(HERE / 'runner/threads.h', source)
        return bench.build([name], self.target, '-O2', self.work / 'elf', {name: entry})[name]

    def generate(self, name, mix, seed):
        """Run llvm-snippy and extract padded (code, constants) binary sections."""
        folder = self.work / 'generated' / name
        shutil.rmtree(folder, ignore_errors=True)
        folder.mkdir(parents=True)
        (folder / 'snippy.yaml').write_text(configuration(self.region, self.target, mix, self.names))
        count = self.args.instructions
        while True:  # some instructions need extra ones around them, and then the program can be too large
            done = subprocess.run(
                ['llvm-snippy', folder / 'snippy.yaml', f'--num-instrs={count}', f'--seed={seed}', '-o', folder / 'program.elf'],
                capture_output=True, text=True, check=False,
            )
            if not re.search(r'(failed to|won.t) fit', done.stderr) or count < 100:
                break
            count = count * 3 // 4
        if done.returncode:
            raise RuntimeError(f'llvm-snippy: {done.stderr[-600:]}')
        parts = []
        for section, size in (('.snippy.rx.rx', CODE), ('.snippy.ro.r', CONSTANTS)):
            path = folder / f'{section[8:]}.bin'
            bench.run([bench.tool('objcopy'), '-O', 'binary', '-j', section, folder / 'program.elf', path])
            data = path.read_bytes() if path.exists() else b''
            if len(data) > size:
                raise RuntimeError(f'{section} has {len(data)} bytes, more than {size}')
            parts.append(data.ljust(size, b'\0'))
        return parts

    def run(self, index, slots):
        """Returns the program's name, its verdict and what to look at."""
        seed, mix = self.args.seed + index, self.args.mix or list(MIXES)[index % len(MIXES)]
        # Count harts once per round of mixes, so that every hart gets every mix.
        hart = (
            self.args.hart
            if self.args.hart is not None
            else index // (1 if self.args.mix else len(MIXES)) % self.target.harts
        )
        name = f'{mix}-{seed}'
        title = f'--mix {mix} --seed {seed} --hart {hart}'
        elf = bench.set_repeats(self.build(name, hart, *self.generate(name, mix, seed)), 1)
        expected = bench.run_spike(elf, self.target, self.target.march)['measurements'][0]['crc']
        slot = slots.get()
        try:
            got = bench.run_rtl(
                elf, Path.cwd(), self.args.soc, output=self.work / f'rtl{slot}',
                timeout_ms=self.args.timeout_ms, host_seconds=1800,
            )['measurements'][0]['crc']
        except RuntimeError as error:
            text = str(error)
            verdict = 'HANG' if 'timeout' in text.lower() else 'FAIL'
            return title, verdict, f'{elf}' + ('' if verdict == 'HANG' else f'\n{text[-800:]}')
        finally:
            slots.put(slot)
        detail = '' if got == expected else f'crc {got}, Spike {expected}: {elf}'
        return title, 'ok' if got == expected else 'WRONG', detail


def main():
    mix_lines = '\n'.join(
        f'  {name:9} '
        + (', '.join(f'{kind} {share}%' for kind, share in shares.items()) if shares else 'every instruction equally often')
        for name, shares in MIXES.items()
    )
    text = (__doc__ or '').replace('MIXES', mix_lines)
    parser = argparse.ArgumentParser(description=text, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('soc', type=Path)
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--seed', type=int, default=1, help='the first seed; each program uses the next one')
    parser.add_argument('--mix', choices=MIXES)
    parser.add_argument('--hart', type=int)
    parser.add_argument('--instructions', type=int, default=3000, help='in each program (default 3000)')
    parser.add_argument('--jobs', type=int, default=2, help='simulations at once (default 2)')
    parser.add_argument('--timeout-ms', type=int, default=50, help='simulated time before a program counts as hung (default 50)')
    args = parser.parse_args()
    made = bench.run(['make', 'check', args.soc])
    generated = next(line for line in made.splitlines() if line.startswith('Generated inputs: ')).split(': ', 1)[1]
    target = bench.Target(Path(generated) / 'software-target.json')
    if args.hart is not None and not 0 <= args.hart < target.harts:
        parser.error(f'--hart must be 0 to {target.harts - 1}')
    # Prism wants the simulators below its build/.
    work = Path.cwd() / 'build/random_test' / args.soc.stem
    work.mkdir(parents=True, exist_ok=True)
    test, slots, bad = Test(args, target, work), queue.SimpleQueue(), 0
    for slot in range(args.jobs):
        slots.put(slot)
    print(f'{target.march}, {target.harts} harts, {len(test.names)} instruction names', flush=True)
    with ThreadPoolExecutor(args.jobs + 1) as pool:
        for future in as_completed([pool.submit(test.run, index, slots) for index in range(args.count)]):
            try:
                title, verdict, detail = future.result()
            except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
                title, verdict, detail = 'could not test a program:', 'ERROR', str(error)[-800:]
            bad += verdict != 'ok'
            print(f'{verdict:5} {title}' + (f'  {detail}' if detail else ''), flush=True)
    print(f'{args.count - bad} of {args.count} programs match Spike')
    return bad != 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
        sys.exit(f'random_test.py: {error}')
