from kit import Diagram

d = Diagram('Claude Opus 5.6 High, run 3', 'Tandem',
            ['6 harts', 'RV32IMAFD, Zicond, Zba, Zbb, Zbs', '8 stages, up to 2 instructions per cycle, in order', '119.4 MHz'], height=1010)

d.group(30, 100, 1540, 560, 'One of six harts', 'Only ALU instructions can use either lane.')
PC, F, D, I, R, X, Y, W = d.stages(
    45, 136, ['Next PC|address', 'F|cache data, predict', 'D|decode', 'I|issue', 'R|read, bypass', 'X|execute', 'Y|RAM data, late execute', 'W|write, first FPU stage'],
    width=[165, 190, 155, 155, 165, 200, 200, 280], height=510)

address = d.box(PC + 10, 496, 145, 60, 'Next address', ['8 bytes a cycle'], 'fetch')
predictor = d.box(F + 8, 210, 175, 106, 'Branch predictor', ['2 × 128 targets,', '2 × 1,024 counters by', 'address and history,', '8-entry return stack'], 'fetch')
icache = d.box(F + 8, 470, 175, 112, 'Instruction cache', ['16 KiB, direct-mapped,', '8 bytes a cycle,', '32-byte refills,', 'predecoded'], 'fetch')
queue = d.box(F + 8, 394, 175, 56, 'Fetch queue', ['16 instructions, 2 in, 2 out'], 'fetch')
decode = d.box(D + 10, 378, 135, 88, 'Decode', ['2 instructions;', 'finds the results', 'they wait for'], 'issue')
issue = d.box(I + 10, 378, 135, 88, 'Issue', ['the oldest 1 or 2,', 'each to the lane', 'that it needs'], 'issue')
bypass = d.box(R + 10, 378, 145, 88, 'Bypass', ['results from', 'X, Y and W'], 'issue')
integers = d.box(R + 10, 524, 145, 66, 'Integer registers', ['32 × 32 bits,', '4 read, 2 write'], 'issue')

multiply = d.box(X + 25, 300, 355, 46, 'Integer multiplier, bit counts, lane 1', ['pipelined'], 'execute')
alu_1 = d.box(X + 25, 414, 150, 48, 'ALU, lane 1', ['early branches, jumps'], 'execute')
alu_0 = d.box(X + 25, 474, 150, 48, 'ALU, lane 0', kind='execute')
agu = d.box(X + 25, 540, 150, 56, 'Address, lane 0', ['loads and stores'], 'memory')
floats = d.box(Y + 20, 214, 160, 66, 'FP registers', ['32 × 64 bits,', '4 read, 2 write'], 'issue')
divide = d.box(Y + 20, 358, 405, 44, 'Integer divider, lane 1', ['one at a time, beside the pipeline'], 'execute')
late_1 = d.box(Y + 20, 414, 160, 48, 'Late ALU, lane 1', ['late branches'], 'execute')
late_0 = d.box(Y + 20, 474, 160, 48, 'Late ALU, lane 0', kind='execute')
load = d.box(Y + 20, 540, 160, 56, 'Load data', ['align, forward'], 'memory')
fpu = d.box(W + 15, 206, 238, 118, 'FPU, lane 1, up to 6 stages', ['pipelined single and double add,', 'multiply, fused multiply-add,', 'compare, convert; one at a time:', 'divide, square root'], 'float')
system = d.box(W + 15, 474, 238, 56, 'Slow unit', ['runs alone: CSRs, fences, traps,', 'atomics, device accesses'], 'system')
stores = d.box(W + 15, 540, 238, 56, 'Store buffer', ['8 entries, forwards to loads'], 'memory')

d.arrow(address.right(), icache.left())
d.arrow(predictor.left(), (PC + 112, 263), address.top(0.7), label='next', at=(PC + 92, 380))
d.arrow(icache.top(), queue.bottom())
d.arrow(queue.right(), decode.left())
d.arrow(decode.right(), issue.left())
d.arrow(issue.right(), bypass.left())
d.arrow(integers.top(), bypass.bottom())
spine = X + 8
d.arrow(bypass.right(), (spine, 422), (spine, alu_1.left()[1]), alu_1.left())
for unit in (floats, multiply, divide, alu_0, agu):
    d.arrow((spine, 422), (spine, unit.left()[1]), unit.left())
d.arrow(floats.right(), fpu.left(41 / 118))
d.arrow(alu_1.right(), late_1.left())
d.arrow(alu_0.right(), late_0.left())
d.arrow(agu.right(), load.left())
d.arrow(load.right(), stores.left())
d.arrow(late_1.right(), (W + 268, 438), (W + 268, 194), (address.top(0.3)[0], 194), address.top(0.3), label='redirect after a wrong prediction', at=(D - 25, 188))

d.group(30, 690, 1540, 270, 'Shared')
copies = d.box(60, 760, 330, 96, 'RAM copies', ['every hart reads its own 144 KiB copy:', 'fixed latency, no data cache, no misses'], 'memory', copies=4)
order = d.box(530, 760, 300, 96, 'Store order', ['round robin over the harts; one store of', 'up to 8 bytes a cycle, to all copies;', 'an atomic holds back other harts'], 'memory')
bus = d.box(910, 760, 200, 96, 'Device access', ['for slow units and boot', 'ROM fetches; round robin,', 'one at a time'], 'system')
system_bus = d.box(1160, 772, 110, 72, 'System bus', kind='system', new=False)
rom = d.box(1330, 740, 210, 44, 'Boot ROM', kind='memory', new=False)
devices = d.box(1330, 806, 210, 72, 'Devices at 100 MHz', ['UART, 2 GPIO, PWM,', 'SPI, timer, interrupts'], 'system', new=False)
d.arrow(order.left(), copies.right(), label='writes every copy')
d.arrow(stores.bottom(), (W + 134, 676), (680, 676), order.top(), label='stores of all harts', at=(1300, 671))
d.arrow(copies.top(0.5), (225, 628), (Y + 100, 628), load.bottom(), label='64-bit reads: loads on one port, instruction cache refills between stores on the other', at=(560, 622))
d.arrow((icache.bottom()[0], 628), icache.bottom())
d.arrow(bus.right(), system_bus.left())
d.arrow(system_bus.right(0.2), (1300, 786), (1300, 762), rom.left())
d.arrow(system_bus.right(0.8), (1300, 830), (1300, 842), devices.left())
d.note(60, 912, ['Each hart keeps a full copy of RAM, so a load always takes the same time. The six copies take 864 KiB of block RAM.',
                 'A second ALU beside the load data lets an instruction issue right behind the load, or together with the ALU instruction, that it depends on.'])
d.save(__file__)
