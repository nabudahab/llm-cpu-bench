"""Random instruction streams for a design's instruction set.

generate(seed, march, directory) writes one program for bench.py: a bench_main
in assembly whose data starts random and whose registers are stored into .bss
after every block. The runner's CRC of .data and .bss therefore covers every
result, and Spike running the same file says what it must be.

The streams use forward branches, calls, counted loops, and loads and stores of
every size to a 2 KiB window. The assembler turns eligible instructions into
compressed ones when the instruction set has them.

Streams differ in character, because some faults need a long run of one kind of
instruction: "ordinary", "floating" with few integer instructions and loads, and
"memory". Without floating point, "floating" becomes long integer arithmetic.
"""
import itertools
import random
import subprocess
from pathlib import Path

# GCC's test macro for an extension -> its instructions by operand shape.
# d: destination, s: source, i: immediate shift amount.
INTEGER = {
    None: {'dss': 'add sub xor or and sll srl sra slt sltu', 'dsi': 'slli srli srai'},
    '__riscv_mul': {'dss': 'mul mulh mulhu mulhsu'},
    '__riscv_div': {'dss': 'div divu rem remu'},
    '__riscv_zba': {'dss': 'sh1add sh2add sh3add'},
    '__riscv_zbb': {'dss': 'andn orn xnor min minu max maxu rol ror', 'dsi': 'rori',
                    'ds': 'clz ctz cpop sext.b sext.h zext.h orc.b rev8'},
    '__riscv_zbs': {'dss': 'bclr bext binv bset', 'dsi': 'bclri bexti binvi bseti'},
    '__riscv_zbc': {'dss': 'clmul clmulh clmulr'},
    '__riscv_zbkb': {'dss': 'andn orn xnor rol ror pack packh', 'dsi': 'rori', 'ds': 'brev8 rev8 zip unzip'},
    '__riscv_zbkc': {'dss': 'clmul clmulh'},
    '__riscv_zbkx': {'dss': 'xperm4 xperm8'},
    '__riscv_zicond': {'dss': 'czero.eqz czero.nez'},
}
ATOMIC = ['amoadd', 'amoswap', 'amoxor', 'amoand', 'amoor', 'amomin', 'amomax', 'amominu', 'amomaxu']
FLOAT = {'fff': 'fadd fsub fmul fdiv', 'cff': 'fmin fmax fsgnj fsgnjn fsgnjx', 'f': 'fsqrt',
         'ffff': 'fmadd fmsub fnmadd fnmsub', 'dff': 'feq flt fle'}
COVERED = {'i', 'm', 'a', 'f', 'd', 'c', 'zmmul', 'zaamo', 'zalrsc', 'zba', 'zbb', 'zbs', 'zbc', 'b', 'zbkb', 'zbkc',
           'zbkx', 'zfa', 'zicond', 'zicsr', 'zifencei', 'zca', 'zcb', 'zcf', 'zcd', 'zcmp', 'zicntr', 'zihpm'}
# Shares of branches, loads and stores, atomics, jal, jalr and floating point; integer arithmetic is the rest.
CHARACTERS = {
    'ordinary': (0.12, 0.24, 0.04, 0.03, 0.02, 0.20),
    'floating': (0.03, 0.03, 0.01, 0.01, 0.01, 0.85),
    'memory': (0.06, 0.62, 0.12, 0.02, 0.02, 0.06),
}
EDGES = (
    0, 1, 2, 0xffffffff, 0x80000000, 0x7fffffff, 0x0000ffff, 0xffff0000,
    0x55555555, 0x3f800000, 0x7f800000, 0xff800000, 0x7fc00000, 0x00000001,
    0x80000001, 0x7f7fffff,
)
LOOP, BASE, SCRATCH, LINK = 's0', 's1', 's2', 's3'  # never written by random instructions
POOL = [
    'zero', 'ra', 't0', 't1', 't2',
    *(f'a{n}' for n in range(8)),
    *(f's{n}' for n in range(4, 12)),
    't3', 't4', 't5', 't6',
]
WINDOW = 2048


def macros(gcc, march, abi):
    """Return the set of predefined preprocessor macros that GCC emits for (march, abi)."""
    text = subprocess.run(
        [gcc, f'-march={march}', f'-mabi={abi}', '-dM', '-E', '-x', 'c', '/dev/null'],
        capture_output=True, text=True, check=True,
    ).stdout
    return {line.split()[1] for line in text.splitlines()}


def uncovered(gcc, march, abi):
    """Extensions in march that the streams have no instructions for."""
    skip = {
        'arch_test', 'atomic', 'cmodel_medlow', 'cmodel_medany', 'compressed',
        'div', 'muldiv', 'mul', 'flen', 'xlen', 'fdiv', 'fsqrt',
        'float_abi_soft', 'float_abi_single', 'float_abi_double',
        'misaligned_avoid', 'misaligned_slow', 'misaligned_fast', 'mabi', 'v_fixed_vlen',
    }
    names = {name.removeprefix('__riscv_') for name in macros(gcc, march, abi) if name.startswith('__riscv_')}
    return sorted(names - skip - COVERED)


def generate(seed, gcc, march, abi, directory, *, character='ordinary', blocks=160, length=48, passes=3):
    """Write stream.S with a seeded random instruction program for (march, abi) into directory."""
    has = macros(gcc, march, abi)
    rng = random.Random(seed)
    choices = {}
    for macro, shapes in INTEGER.items():
        if macro is None or macro in has:
            for shape, names in shapes.items():
                choices.setdefault(shape, []).extend(names.split())
    zfa = '__riscv_zfa' in has
    floats = [kind for kind, macro in (('s', '__riscv_f'), ('d', '__riscv_d')) if macro in has]
    lines = []

    def reg():
        return rng.choice(POOL)

    def freg():
        return f'f{rng.randrange(32)}'

    def integer():
        kind = rng.random()
        if kind < 0.12:
            op = rng.choice(['addi', 'xori', 'ori', 'andi', 'slti', 'sltiu'])
            return f'{op} {reg()}, {reg()}, {rng.randrange(-2048, 2048)}'
        if kind < 0.16:
            return f'{rng.choice(("lui", "auipc"))} {reg()}, {rng.randrange(1 << 20):#x}'
        shape = rng.choices(list(choices), [len(names) for names in choices.values()])[0]
        name = rng.choice(choices[shape])
        operands = {
            'dss': f'{reg()}, {reg()}, {reg()}',
            'ds': f'{reg()}, {reg()}',
            'dsi': f'{reg()}, {reg()}, {rng.randrange(32)}',
        }[shape]
        return f'{name} {operands}'

    def memory():
        if floats and rng.random() < 0.25:
            letter, size = rng.choice([('w', 4), ('d', 8)][:len(floats)])
            return f'f{rng.choice("ls")}{letter} {freg()}, {rng.randrange(0, WINDOW, size)}({BASE})'
        name, size = rng.choice(
            [('lb', 1), ('lbu', 1), ('lh', 2), ('lhu', 2), ('lw', 4), ('sb', 1), ('sh', 2), ('sw', 4)]
        )
        offset = rng.randrange(0, 64 if rng.random() < 0.3 else WINDOW, size)  # often near, for store-to-load forwarding
        return f'{name} {reg()}, {offset}({BASE})'

    def atomic():
        out = [f'addi {SCRATCH}, {BASE}, {rng.randrange(0, WINDOW, 4)}']
        if '__riscv_zalrsc' in has and rng.random() < 0.3 or '__riscv_zaamo' not in has:
            # A store-conditional may fail for no reason, so retry until it succeeds.
            return out + [
                f'1: lr.w {LINK}, ({SCRATCH})',
                f'addi {LINK}, {LINK}, {rng.randrange(1, 99)}',
                f'sc.w {LINK}, {LINK}, ({SCRATCH})',
                f'bnez {LINK}, 1b',
            ]
        order = rng.choice(('', '.aq', '.rl', '.aqrl'))
        return out + [f'{rng.choice(ATOMIC)}.w{order} {reg()}, {reg()}, ({SCRATCH})']

    def floating():
        kind = rng.choice(floats)
        rounding = rng.choice(('', ', rne', ', rtz', ', rdn', ', rup', ', rmm'))
        if zfa and rng.random() < 0.2:
            names = [
                f'fli.{kind} {freg()}, {rng.choice(("min", "inf", "nan", "-1.0", "0.5", "1.0", "65536.0"))}',
                f'{rng.choice(("fminm", "fmaxm"))}.{kind} {freg()}, {freg()}, {freg()}',
                f'{rng.choice(("fleq", "fltq"))}.{kind} {reg()}, {freg()}, {freg()}',
                f'{rng.choice(("fround", "froundnx"))}.{kind} {freg()}, {freg()}{rounding}',
            ]
            if 'd' in floats:
                names += [
                    f'fcvtmod.w.d {reg()}, {freg()}, rtz',
                    f'fmvh.x.d {reg()}, {freg()}',
                    f'fmvp.d.x {freg()}, {reg()}, {reg()}',
                ]
            return rng.choice(names)
        pick = rng.random()
        if pick < 0.25:
            return rng.choice((
                f'fcvt.w.{kind} {reg()}, {freg()}{rounding}',
                f'fcvt.wu.{kind} {reg()}, {freg()}{rounding}',
                f'fcvt.s.w {freg()}, {reg()}{rounding}',
                f'fcvt.s.wu {freg()}, {reg()}{rounding}',
                f'fmv.w.x {freg()}, {reg()}',
                f'fmv.x.w {reg()}, {freg()}',
                f'fclass.{kind} {reg()}, {freg()}',
                f'csrr {reg()}, fflags',
                f'csrwi frm, {rng.randrange(5)}',
            ))
        if kind == 'd' and pick < 0.35:
            return rng.choice((
                f'fcvt.d.s {freg()}, {freg()}',
                f'fcvt.s.d {freg()}, {freg()}{rounding}',
                f'fcvt.d.w {freg()}, {reg()}',
            ))
        shape = rng.choice(list(FLOAT))
        name = f'{rng.choice(FLOAT[shape].split())}.{kind}'
        return {
            'fff': f'{name} {freg()}, {freg()}, {freg()}{rounding}',
            'cff': f'{name} {freg()}, {freg()}, {freg()}',
            'f': f'{name} {freg()}, {freg()}{rounding}',
            'dff': f'{name} {reg()}, {freg()}, {freg()}',
            'ffff': f'{name} {freg()}, {freg()}, {freg()}, {freg()}{rounding}',
        }[shape]

    def branch(label):
        name = rng.choice(['beq', 'bne', 'blt', 'bge', 'bltu', 'bgeu'])
        return [f'{name} {reg()}, {reg()}, {label}', *(integer() for _ in range(rng.randrange(1, 4))), f'{label}:']

    saved = ['ra', *(f's{n}' for n in range(12))]
    lines += ['.text', '.globl bench_main', '.balign 4', 'bench_main:', 'addi sp, sp, -64']
    lines += [f'sw {name}, {4 * index}(sp)' for index, name in enumerate(saved)]
    width, letter = {'d': (8, 'd'), 'f': (4, 'w')}.get(abi[-1], (0, ''))  # saved floating-point registers, by ABI
    if width:
        lines += ['addi sp, sp, -96', *(f'fs{letter} fs{n}, {width * n}(sp)' for n in range(12))]
    lines += [f'la {BASE}, window', f'li {LOOP}, {passes}']
    lines += [f'li {name}, {rng.choice((*EDGES, rng.getrandbits(32))):#x}' for name in POOL[1:]]
    if floats:
        lines += ['csrwi fcsr, 0', *(f'fl{"d" if "d" in floats else "w"} f{n}, {8 * n}({BASE})' for n in range(32))]
    lines += ['again:']
    limits = list(itertools.accumulate(CHARACTERS[character]))
    for block in range(blocks):
        for index in range(length):
            label, pick = f'skip_{block}_{index}', rng.random()
            kind = next((place for place, limit in enumerate(limits) if pick < limit), None)
            if kind == 0:
                lines += branch(label)
            elif kind == 1:
                lines.append(memory())
            elif kind == 2 and ('__riscv_zaamo' in has or '__riscv_zalrsc' in has):
                lines += atomic()
            elif kind == 3:
                lines += [f'jal {rng.choice(("ra", "t0", "zero"))}, {label}', integer(), f'{label}:']
            elif kind == 4:
                lines += [
                    f'la {SCRATCH}, {label}',
                    f'jalr {rng.choice(("ra", "t0"))}, 0({SCRATCH})',
                    integer(),
                    f'{label}:',
                ]
            elif kind == 5 and floats:
                lines.append(floating())
            else:
                lines.append(integer())
        lines += [f'la {SCRATCH}, signature + {block % 64 * 256}']
        lines += [f'sw {name}, {4 * index}({SCRATCH})' for index, name in enumerate(POOL[1:])]
        if floats and block % 8 == 7:
            step, kind = (8, 'd') if 'd' in floats else (4, 'w')
            lines += [f'la {SCRATCH}, float_signature + {block // 8 % 8 * 256}']
            lines += [f'fs{kind} f{n}, {step * n}({SCRATCH})' for n in range(32)]
    lines += [f'addi {LOOP}, {LOOP}, -1', f'beqz {LOOP}, finished', 'j again', 'finished:']
    if width:
        lines += [*(f'fl{letter} fs{n}, {width * n}(sp)' for n in range(12)), 'addi sp, sp, 96']
    if floats:
        lines += ['csrwi fcsr, 0']
    lines += [f'lw {name}, {4 * index}(sp)' for index, name in enumerate(saved)]
    lines += ['addi sp, sp, 64', 'li a0, 0', 'ret', '.data', '.balign 16', 'window:']
    lines += [
        f'.word {rng.choice((*EDGES, *(rng.getrandbits(32) for _ in range(16)))):#x}'
        for _ in range(WINDOW // 4)
    ]
    lines += ['.bss', '.balign 16', 'signature: .zero 16384', 'float_signature: .zero 2048']
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'stream.S').write_text(f'# Random stream, seed {seed}, {march}.\n' + '\n'.join(lines) + '\n')
    return {'source': directory}
