from kit import Diagram

d = Diagram('Claude Opus 5.6 High, run 1', 'Tandem',
            ['4 harts', 'RV32IMAFD, Zicond, Zba, Zbb, Zbs', '9 stages, up to 2 instructions per cycle, in order', '137.9 MHz'], height=1010)

d.group(30, 100, 1540, 560, 'One of four harts', 'Simple integer work and branches can use either lane.')
F1, F2, P, D, R, E1, E2, E3, W = d.stages(
    45, 136, ['F1|address', 'F2|cache data', 'P|take 1 or 2', 'D|decode, read', 'R|bypass, issue', 'E1|execute', 'E2|RAM data', 'E3|late execute', 'W|commit'],
    width=[165, 165, 165, 165, 165, 200, 165, 165, 155], height=510)

predictor = d.box(F1 + 10, 214, 145, 118, 'Branch predictor', ['2 × 1,024 targets', '4,096 counters by', 'history, chooser,', '8-entry return stack'], 'fetch')
address = d.box(F1 + 10, 392, 145, 60, 'Fetch address', ['16 bytes a cycle'], 'fetch')
icache = d.box(F2 + 10, 370, 145, 104, 'Instruction cache', ['16 KiB, direct-', 'mapped, 16 B lines,', 'predecoded pairs'], 'fetch')
buffer = d.box(P + 10, 383, 145, 78, 'Instruction buffer', ['16 entries,', 'up to 4 in, 2 out'], 'fetch')
floats = d.box(D + 10, 240, 145, 72, 'FP registers', ['32 × 64 bits,', '3 read, 2 write'], 'issue')
decode = d.box(D + 10, 392, 145, 60, 'Decode', ['2 instructions'], 'issue')
integers = d.box(D + 10, 530, 145, 60, 'Integer registers', ['32 × 32 bits'], 'issue')
issue = d.box(R + 10, 370, 145, 104, 'Bypass and issue', ['results from every', 'later stage; waits', 'for late ones'], 'issue')

fpu = d.box(E1 + 25, 214, 480, 72, 'FPU, lane B', ['pipelined single and double add, multiply, compare and convert', 'one at a time: fused multiply-add, divide, square root'], 'float')
multiply = d.box(E1 + 25, 304, 325, 52, 'Integer multiplier, bit counts', ['lane B'], 'execute')
alu_b = d.box(E1 + 25, 376, 150, 52, 'ALU, lane B', ['early branches'], 'execute')
alu_a = d.box(E1 + 25, 446, 150, 52, 'ALU, lane A', ['early branches'], 'execute')
agu = d.box(E1 + 25, 530, 150, 60, 'Address, lane A', ['loads and stores'], 'memory')
load = d.box(E2 + 10, 530, 145, 60, 'Load data', ['align, forward'], 'memory')
late_b = d.box(E3 + 10, 376, 145, 52, 'Late ALU, lane B', ['late branches'], 'execute')
late_a = d.box(E3 + 10, 446, 145, 52, 'Late ALU, lane A', ['late branches'], 'execute')
stores = d.box(W + 15, 530, 130, 60, 'Store buffer', ['8 entries'], 'memory')
system = d.box(W + 15, 376, 130, 122, 'System unit', ['runs alone:', 'CSRs, traps,', 'atomics, divide,', 'device accesses'], 'system')

d.arrow(address.right(), icache.left())
d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(icache.right(), buffer.left())
d.arrow(buffer.right(), decode.left())
d.arrow(decode.right(), issue.left())
d.arrow(floats.right(), (R + 82, 276), issue.top())
d.arrow(integers.right(), (R + 82, 560), issue.bottom())
spine = E1 + 8
d.arrow(issue.right(), (spine, 422), (spine, alu_b.left()[1]), alu_b.left())
for unit in (fpu, multiply, alu_a, agu):
    d.arrow((spine, 422), (spine, unit.left()[1]), unit.left())
d.arrow(alu_b.right(), late_b.left(), label='operands not ready yet')
d.arrow(alu_a.right(), late_a.left(), label='operands not ready yet')
d.arrow(agu.right(), load.left())
d.arrow(load.right(), stores.left(), label='stores')
d.arrow(late_b.right(), (W + 5, 402), (W + 5, 194), (F1 + 82, 194), predictor.top(), label='redirect after a wrong prediction')

d.group(30, 690, 1540, 270, 'Shared')
copies = d.box(60, 760, 330, 96, 'RAM copies', ['every hart reads its own 128 KiB copy:', 'fixed latency, no data cache, no misses'], 'memory', copies=4)
order = d.box(560, 760, 300, 96, 'Store broadcast', ['one global order; writes up to one even', 'and one odd word a cycle to all copies'], 'memory')
bus = d.box(910, 760, 200, 96, 'Device bus', ['round robin, one', 'access at a time'], 'system')
system_bus = d.box(1160, 772, 110, 72, 'System bus', kind='system', new=False)
rom = d.box(1330, 740, 210, 44, 'Boot ROM', kind='memory', new=False)
devices = d.box(1330, 806, 210, 72, 'Devices at 100 MHz', ['UART, 2 GPIO, SPI,', 'timer, interrupts'], 'system', new=False)
d.arrow(order.left(), copies.right(), label='writes every copy')
d.arrow(stores.bottom(), (W + 80, 676), (710, 676), order.top(), label='stores of all harts', at=(1360, 671))
d.arrow(copies.top(0.5), (225, 628), (E2 + 82, 628), load.bottom(), label='64-bit reads: loads and instruction cache refills', at=(520, 622))
d.arrow((F2 + 82, 628), icache.bottom())
d.arrow(bus.right(), system_bus.left())
d.arrow(system_bus.right(0.2), (1300, 786), (1300, 762), rom.left())
d.arrow(system_bus.right(0.8), (1300, 830), (1300, 842), devices.left())
d.note(60, 912, ['Each hart keeps a full copy of RAM, so a load always takes the same time. It costs block RAM (48% of the FPGA) but leaves the core free of cache misses.',
                 'A second ALU late in the pipeline lets an instruction issue beside, or right behind, the load it depends on.'])
d.save(__file__)
