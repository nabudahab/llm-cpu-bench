from kit import Diagram

d = Diagram('Gemini 4 Neon XHigh, run 2', 'Phoenix Spark-2W',
            ['4 harts', 'RV32IMAFDC, Zicond, Zfa, Zcb, Zba, Zbb, Zbs', '7 stages, up to 2 instructions per cycle, in order', '89.9 MHz'], height=1120)

d.group(30, 100, 1540, 560, 'One of four harts', 'Only hart 0 has its own FPU and divider. A branch can only be second in a pair; a load or store in first place pairs only with an ALU instruction.')
F1, F2, D1, D2, IS, E1, E2 = d.stages(
    45, 136, ['F1|address', 'F2|cache data', 'D1|take 1 or 2', 'D2|decode', 'IS|read, bypass, issue', 'E1|execute', 'E2|load data, write back'],
    width=[180, 180, 180, 180, 200, 210, 380], height=510)
spine = E1 + 8

predictor = d.box(F1 + 10, 214, 160, 104, 'Branch predictor', ['512 targets;', '2,048 counters, 2 ×', '1,024 by history;', '16-entry return stack'], 'fetch')
address = d.box(F1 + 10, 375, 160, 60, 'Fetch address', ['8 bytes a clock'], 'fetch')
icache = d.box(F2 + 10, 366, 160, 78, 'Instruction cache', ['64 KiB, 2-way,', '32-byte lines'], 'fetch')
expand = d.box(D1 + 10, 358, 160, 94, 'Queue and expand', ['16 half-words in,', '2 instructions out,', '16-bit ones expanded'], 'fetch')
decode = d.box(D2 + 10, 366, 160, 78, 'Decode', ['2 instructions, then', '4-entry issue buffer'], 'issue')
floats = d.box(IS + 10, 214, 180, 66, 'FP registers', ['32 × 64 bits,', '4 read, 2 write'], 'issue')
issue = d.box(IS + 10, 350, 180, 110, 'Bypass and issue', ['results from both ALUs;', 'waits for registers', 'still being computed;', '1 or 2, in order'], 'issue')
integers = d.box(IS + 10, 490, 180, 60, 'Integer registers', ['32 × 32 bits, 4 read, 3 write'], 'issue')
system = d.box(IS + 10, 572, 180, 62, 'System unit', ['runs alone: CSRs,', 'traps, fences'], 'system')

fpu = d.box(E1 + 25, 210, 535, 68, 'FPU and divider, hart 0 only', ['pipelined: add, multiply, fused multiply-add, convert, compare', 'one at a time: divide and square root, integer divide'], 'float')
multiply = d.box(E1 + 25, 294, 535, 48, 'Integer multiplier', ['pipelined, 3 clocks'], 'execute')
alu1 = d.box(E1 + 25, 358, 175, 40, 'ALU 1', kind='execute')
alu0 = d.box(E1 + 25, 412, 175, 40, 'ALU 0', kind='execute')
branch = d.box(E1 + 25, 466, 175, 50, 'Branch unit', ['one branch a clock'], 'execute')
agu = d.box(E1 + 25, 556, 175, 62, 'Address', ['one load or store'], 'memory')
dcache = d.box(E2 + 10, 548, 340, 78, 'Data cache', ['64 KiB, 2-way, 32-byte lines, MESI,', '1-entry store buffer;', 'at best one load every 2 clocks'], 'memory')

d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(address.right(), icache.left())
d.arrow(icache.right(), expand.left())
d.arrow(expand.right(), decode.left())
d.arrow(decode.right(), issue.left())
d.arrow(floats.bottom(), issue.top())
d.arrow(integers.top(), issue.bottom())
d.arrow(issue.right(), (spine, 405), (spine, 378), alu1.left())
for unit in (fpu, multiply, alu0, branch, agu):
    d.arrow((spine, 405), (spine, unit.left()[1]), unit.left())
d.arrow(agu.right(), dcache.left())
d.arrow(branch.right(), (1545, 491), (1545, 194), (predictor.top()[0], 194), predictor.top(), label='redirect after a wrong prediction', at=(495, 189))

d.group(30, 700, 1540, 370, 'Shared')
pool = d.box(860, 770, 350, 96, 'FPU and divider pool', ['takes one instruction a clock, in turn;', 'the same units as in hart 0:', 'pipelined, except the dividers and square root'], 'float')
directory = d.box(400, 770, 350, 96, 'Directory', ['knows which data caches hold each 32-byte', 'line and asks only those; one transaction at', 'a time, 64 bits to and from the harts'], 'memory')
ram = d.box(60, 770, 220, 96, 'RAM', ['256 KiB, reads or', 'writes a whole line', '(256 bits) in one clock'], 'memory')
router = d.box(485, 936, 180, 54, 'System bus', ['one access at a time'], 'system', new=False)
rom = d.box(60, 942, 220, 42, 'Boot ROM', ['8 KiB (Prism: 4 KiB)'], 'memory')
devices = d.box(860, 928, 240, 70, 'Devices at 100 MHz', ['UART, 2 GPIO,', 'timer, interrupts'], 'system', new=False)
spi = d.box(1180, 936, 220, 54, 'SPI at 100 MHz', ['clock output register added'], 'system')

d.arrow((spine, 587), (spine, 740), (pool.top(0.5)[0], 740), pool.top(), label='FP and integer divide, harts 1 to 3', at=(1100, 735))
d.arrow(icache.bottom(), (icache.bottom()[0], 740), (520, 740), (520, 770), label='misses', at=(420, 735))
d.arrow(dcache.bottom(), (dcache.bottom()[0], 680), (630, 680), (630, 770), label='misses and write-backs', at=(1180, 675))
d.arrow(directory.left(), ram.right(), label='256 bits')
d.arrow(directory.bottom(), router.top())
d.arrow(router.left(), rom.right())
d.arrow(router.right(), devices.left(), label='clock crossing')
d.arrow((820, 963), (820, 900), (1290, 900), spi.top())
d.note(60, 1026, ['Harts 1 to 3 send FP instructions and integer divides to one shared pool, so the four harts have two FPUs between them.',
                 'Whole lines move between the directory and RAM in one access, but cross to and from the harts in four 64-bit pieces.'])
d.save(__file__)
