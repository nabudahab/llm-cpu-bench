from kit import Diagram

d = Diagram('Gemini Helium High, run 3', 'Apex',
            ['2 harts', 'RV32IMAFD, Zba, Zbb, Zbs, Zicond', '7 stages, up to 2 instructions per cycle, in order', '91.4 MHz'], height=1040)

d.group(30, 100, 1540, 580, 'One of two harts',
        'A pair holds at most one load or store and one FP instruction. A multiply must be its first. Divides, atomics and CSR instructions issue alone.')
IF1, IF2, ID, EX, MEM1, MEM2, WB = d.stages(
    45, 136, ['IF1|address', 'IF2|cache data, predict', 'ID|decode, read registers', 'EX|bypass, execute', 'MEM1|cache lookup', 'MEM2|cache data, traps', 'WB|write back'],
    width=[160, 180, 325, 315, 190, 185, 155], height=530)

predictor = d.box(IF1 + 10, 214, 320, 104, 'Branch predictor', ['1,024 tagged targets, one per 8 bytes of code;', '2,048 counters by history;', '16-entry return stack;', 'read in IF1, steers fetch in IF2'], 'fetch')
address = d.box(IF1 + 10, 395, 140, 60, 'Fetch address', ['8 bytes a cycle'], 'fetch')
icache = d.box(IF2 + 10, 382, 160, 86, 'Instruction cache', ['64 KiB,', 'direct-mapped,', '32 B lines'], 'fetch')
queue = d.box(ID + 10, 395, 120, 60, 'Fetch queue', ['8 instructions'], 'issue')
floats = d.box(ID + 160, 236, 150, 66, 'FP registers', ['32 × 64 bits,', '3 read, 5 write'], 'issue')
decode = d.box(ID + 160, 373, 150, 104, 'Decode, pair', ['up to 2, in order;', 'both only if the', 'second does not', 'need the first'], 'issue')
integers = d.box(ID + 160, 548, 150, 66, 'Integer registers', ['32 × 32 bits,', '4 read, 5 write'], 'issue')

bypass = d.box(EX + 10, 365, 130, 120, 'Bypass, wait', ['ALU results from', 'MEM1 and WB,', 'loads from WB; both', 'wait here if one', 'must wait'], 'issue')
branch = d.box(EX + 170, 210, 325, 42, 'Branch unit', ['compares in EX, redirects from MEM1'], 'execute')
system = d.box(MEM2 + 10, 206, 165, 50, 'CSRs and traps', ['wait until units are idle'], 'system')
fpu = d.box(EX + 170, 268, 510, 88, 'FPU, beside the pipeline', ['add, multiply, fused multiply-add: 10 stages (single: 11), one a cycle', 'compare, convert, move: 4 stages, pipelined', 'divide, square root: one at a time, 1 bit a cycle'], 'float')
alu = d.box(EX + 170, 371, 125, 58, 'ALU', ['one in each lane;', 'bit counts: lane 0'], 'execute', copies=2)
multiply = d.box(EX + 170, 438, 325, 44, 'Multiplier', ['2 stages, starts at most every second cycle'], 'execute')
divide = d.box(EX + 170, 494, 510, 44, 'Integer divider, beside the pipeline', ['one at a time, 2 bits a cycle, skips leading zeros'], 'execute')
agu = d.box(EX + 170, 574, 125, 52, 'Address', ['1 load or store'], 'memory')
dcache = d.box(MEM1 + 10, 550, 355, 100, 'Data cache', ['32 KiB, direct-mapped, 16 B lines, write-back, MESI;', 'hit found in MEM1, data ready in MEM2;', 'a miss stops the pipeline;', 'atomic read-modify-writes lock their line'], 'memory')
write = d.box(WB + 10, 268, 135, 382, 'Write back', ['up to 2 in order;', 'multiplier, divider', 'and FPU results', 'when ready'], 'issue')

d.arrow(predictor.bottom(70 / 320), address.top(), label='next')
d.arrow(address.right(), icache.left())
d.arrow(icache.right(), queue.left())
d.arrow(queue.right(), decode.left())
d.arrow(floats.bottom(), decode.top())
d.arrow(integers.top(), decode.bottom())
d.arrow(decode.right(), bypass.left())
spine = EX + 155
d.arrow(bypass.right(), (spine, 425), (spine, alu.left()[1]), alu.left())
for unit in (branch, fpu, multiply, divide, agu):
    d.arrow((spine, 425), (spine, unit.left()[1]), unit.left())
for unit in (fpu, alu, multiply, divide, dcache):
    d.arrow(unit.right(), (WB + 10, unit.right()[1]))
d.arrow(agu.right(), dcache.left())
d.arrow(system.top(), (system.top()[0], 194), (predictor.top()[0], 194), predictor.top(), label='redirect after a wrong prediction or a trap', at=(ID + 235, 188))
d.arrow(branch.top(0.8), (branch.top(0.8)[0], 194))

d.group(30, 720, 1540, 270, 'Shared')
bus = d.box(240, 778, 500, 100, 'Snooping bus', ['one transaction at a time, round robin, 64 bits wide;', "a data miss is filled by the other hart's data cache if it", 'holds the line (Prism: only if it has modified it),', 'otherwise by RAM'], 'system')
router = d.box(880, 793, 200, 70, 'System bus', ['routes by address'], new=False)
ram = d.box(1240, 744, 300, 58, 'RAM', ['256 KiB of block RAM (Prism: 64 KiB);', 'a write takes 1 cycle (Prism: 3)'], 'memory')
rom = d.box(1240, 810, 300, 36, 'Boot ROM, 4 KiB', kind='memory', new=False)
devices = d.box(1240, 854, 300, 66, 'Devices at 60 MHz', ['UART, 2 GPIO, SPI, timer, interrupts;', 'behind a clock crossing'], new=False)
d.arrow(icache.bottom(), (icache.bottom()[0], 778), label='refills', at=(IF2 + 116, 600))
d.arrow(dcache.bottom(), (dcache.bottom()[0], 700), (600, 700), (600, 778), label='refills, write-backs and snoops of both harts', at=(860, 694), both=True)
d.arrow(bus.right(), router.left(), both=True)
d.arrow(router.right(), (1160, 828), (1160, 773), ram.left(), both=True)
d.arrow((1160, 828), rom.left())
d.arrow((1160, 828), (1160, 887), devices.left())
d.note(60, 942, ['A wrong prediction costs 4 cycles. After a branch correctly predicted as taken, fetch continues at the target in the very next cycle.',
                 'An instruction right behind the load it depends on waits 2 cycles in EX, behind a multiply 1 cycle. The double-precision units also do the single-precision arithmetic.'])
d.save(__file__)
