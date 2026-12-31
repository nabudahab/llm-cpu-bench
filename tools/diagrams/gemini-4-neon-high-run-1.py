from kit import Diagram

d = Diagram('Gemini 4 Neon High, run 1', 'Vortex',
            ['4 harts', 'RV32IMAFD, Zicond, Zba, Zbb, Zbs, Zbc', '7 stages, up to 2 instructions per cycle, in order', '96.4 MHz'], height=1040)

d.group(30, 100, 1540, 580, 'One of four harts', 'Each lane has its own ALU. Every other unit starts at most one instruction a cycle, from either lane.')
F0, F1, F2, D, E1, E2, WB = d.stages(
    45, 136, ['F0|predict', 'F1|cache data', 'F2|decode', 'D|read registers, issue', 'E1|execute', 'E2|memory, resolve branches', 'WB|write back'],
    width=[175, 170, 145, 345, 260, 225, 190], height=530)

predictor = d.box(F0 + 10, 214, 155, 104, 'Branch predictor', ['256 targets,', '512 counters by history,', '8-entry return stack'], 'fetch')
address = d.box(F0 + 10, 392, 155, 60, 'Fetch address', ['8 bytes a cycle'], 'fetch')
icache = d.box(F1 + 10, 379, 150, 86, 'Instruction cache', ['32 KiB, 2-way,', '16 B lines'], 'fetch')
decode = d.box(F2 + 10, 392, 125, 60, 'Decode', ['2 instructions'], 'issue')
queue = d.box(D + 8, 383, 145, 78, 'Instruction queue', ['8 decoded', 'instructions'], 'issue')
system = d.box(D + 8, 528, 145, 104, 'System unit', ['runs alone, once the', 'pipeline is empty:', 'CSRs, traps, fences'], 'system')
floats = d.box(D + 180, 230, 150, 72, 'FP registers', ['32 × 64 bits,', '3 read, 2 write'], 'issue')
issue = d.box(D + 180, 370, 150, 104, 'Issue', ['up to 2, in order;', 'waits for loads,', 'multiplies, divides', 'and FP results'], 'issue')
integers = d.box(D + 180, 544, 150, 72, 'Integer registers', ['32 × 32 bits,', '4 read, 3 write'], 'issue')

fpu = d.box(E1 + 25, 210, 440, 90, 'FPU, beside the pipeline', ['add, multiply, fused multiply-add: 9 stages, one a cycle', 'compare, convert, move: 5 stages, pipelined', 'divide, square root: one at a time'], 'float')
branch = d.box(E1 + 25, 316, 440, 48, 'Branch unit', ['compares in E1, redirects fetch from E2'], 'execute')
alu = d.box(E1 + 25, 388, 220, 62, 'ALU', ['one in each lane; operands from', 'registers, E2 or WB'], 'execute', copies=2)
multiply = d.box(E1 + 25, 466, 440, 48, 'Multiplier, carry-less multiplier', ['2 stages, pipelined'], 'execute')
divide = d.box(E1 + 25, 528, 440, 48, 'Integer divider, beside the pipeline', ['one at a time, 2 bits a cycle'], 'execute')
agu = d.box(E1 + 25, 592, 220, 60, 'Address', ['loads, stores, atomics'], 'memory')
dcache = d.box(E2 + 10, 588, 195, 68, 'Data cache', ['64 KiB, 2-way, 16 B lines,', 'MESI; a miss blocks it'], 'memory')
write = d.box(WB + 15, 380, 160, 276, 'Write back', ['2 results in order;', 'FPU and divider', 'results when ready'], 'issue')

d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(address.right(), icache.left())
d.arrow(icache.right(), decode.left())
d.arrow(decode.right(), queue.left())
d.arrow(queue.right(), issue.left())
d.arrow(queue.bottom(), system.top())
d.arrow(floats.bottom(), issue.top())
d.arrow(integers.top(), issue.bottom())
spine = E1 + 8
d.arrow(issue.right(), (spine, 422), (spine, alu.left()[1]), alu.left())
for unit in (fpu, branch, multiply, divide, agu):
    d.arrow((spine, 422), (spine, unit.left()[1]), unit.left())
d.arrow(alu.right(), (WB + 15, 419))
d.arrow(multiply.right(), (WB + 15, 490))
d.arrow(agu.right(), dcache.left())
d.arrow(dcache.right(), (WB + 15, 622))
d.arrow(branch.right(), (WB + 5, 340), (WB + 5, 194), (F0 + 87, 194), predictor.top(), label='redirect after a wrong prediction')

d.group(30, 720, 1540, 270, 'Shared')
bus = d.box(300, 778, 440, 86, 'Coherent bus', ['one transaction at a time, round robin;', 'a data miss takes the line from another cache', 'that has it, otherwise from RAM'], 'system')
router = d.box(880, 786, 200, 70, 'System bus', ['routes by address'], new=False)
ram = d.box(1240, 744, 300, 46, 'RAM', ['128 KiB of block RAM (Prism: 64 KiB)'], 'memory')
rom = d.box(1240, 802, 300, 40, 'Boot ROM', ['8 KiB (Prism: 4 KiB)'], 'memory')
devices = d.box(1240, 854, 300, 66, 'Devices at 100 MHz', ['UART, 2 GPIO, SPI, timer, interrupts;', 'behind a clock crossing'], new=False)
d.arrow(icache.bottom(), (F1 + 85, 700), (420, 700), (420, 778), label='refills', at=(F1 + 110, 600))
d.arrow(dcache.bottom(), (E2 + 107, 700), (620, 700), (620, 778), label='refills, write-backs and snoops of all harts', both=True)
d.arrow(bus.right(), router.left(), both=True)
d.arrow(router.right(), (1160, 821), (1160, 767), ram.left(), both=True)
d.arrow((1160, 821), rom.left())
d.arrow((1160, 821), (1160, 887), devices.left())
d.note(60, 942, ['A branch is resolved in E2, so a wrong prediction costs 5 cycles. An instruction right behind the load or multiply it depends on waits one cycle.',
                 'Memory-only fences pass like an ordinary instruction; fences that cover devices and FENCE.I first write back every modified line.'])
d.save(__file__)
