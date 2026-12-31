from kit import Diagram

d = Diagram('Gemini 4 Neon High, run 2', 'Nova',
            ['4 harts', 'RV32IMAFDC, Zicond, Zba, Zbb, Zbs, Zbc, Zbkb, Zcb', 'hart 0: 9 stages, 2 per cycle, out of order', 'harts 1–3: 7 stages, 1 per cycle, in order', '80.8 MHz'], height=1480)

d.group(30, 100, 1540, 580, 'Hart 0', 'Out of order: instructions start when their operands are ready and commit in program order. New results go straight to EX.')
F0, F1, AL, ID, RN, IS, RF, EX, WB = d.stages(
    45, 136, ['F0|predict', 'F1|cache data', 'Align|cut out 2', 'ID|decode', 'Rename|dispatch 2', 'IS|select', 'RF|read registers', 'EX|execute', 'WB|write back; loads first take D0 and M1'],
    width=[170, 160, 135, 140, 165, 150, 150, 170, 270], height=530)

predictor = d.box(F0 + 10, 214, 150, 122, 'Branch predictor', ['256 targets; counters:', '2,048 by history,', '1,024 by address,', '1,024 to choose'], 'fetch')
address = d.box(F0 + 10, 380, 150, 60, 'Fetch address', ['8 bytes a cycle'], 'fetch')
returns = d.box(F0 + 10, 482, 150, 48, 'Return stack', ['8 entries'], 'fetch')
icache = d.box(F1 + 8, 367, 144, 86, 'Instruction cache', ['16 KiB, 2-way,', '64 B lines'], 'fetch')
align = d.box(AL + 8, 367, 119, 86, 'Align', ['2 × 8-byte buffer,', '16- and 32-bit', 'instructions'], 'fetch')
queue = d.box(ID + 8, 256, 124, 60, 'Fetch queue', ['4 instructions'], 'fetch')
decode = d.box(ID + 8, 380, 124, 60, 'Decode', ['2 instructions'], 'issue')
rename = d.box(RN + 8, 349, 149, 122, 'Rename', ['integer and FP map,', '4 saved copies for', 'undoing branches'], 'issue')
alu_queue = d.box(IS + 6, 224, 136, 78, 'ALU queue', ['8 entries,', 'starts 2 a cycle'], 'issue')
fp_queue = d.box(IS + 6, 371, 136, 78, 'FP queue', ['and multiply, divide:', '8 entries,', 'starts 1 a cycle'], 'issue')
load_queue = d.box(IS + 6, 505, 136, 78, 'Memory queue', ['loads and stores:', '8 entries,', 'starts 1 a cycle'], 'issue')
registers = d.box(RF + 8, 214, 134, 374, 'Registers', ['integer: 64 × 32 bits,', '8 read, 4 write;', 'FP: 64 × 64 bits,', '4 read, 2 write'], 'issue')
alu0 = d.box(EX + 15, 212, 145, 46, 'ALU 0', ['and branches'], 'execute')
alu1 = d.box(EX + 15, 268, 145, 46, 'ALU 1', ['no branches'], 'execute')
fpu = d.box(EX + 15, 328, 410, 90, 'FPU', ['add, multiply, fused multiply-add: 8 stages, one a cycle', 'convert in 4 stages, compare and move in 2: one of each at a time', 'divide, square root: one at a time, 1 bit a cycle'], 'float')
multiply = d.box(EX + 15, 430, 410, 64, 'Multipliers and divider', ['integer and carry-less multiply: pipelined', 'divide: one at a time, 2 bits a cycle'], 'execute')
agu = d.box(EX + 15, 508, 130, 72, 'Address', ['loads, stores'], 'memory')
stores = d.box(WB - 7, 508, 128, 72, 'Store queue', ['D0: 8 entries,', 'feeds later loads'], 'memory')
dcache = d.box(WB + 137, 508, 128, 72, 'Data cache', ['M1: 32 KiB, 2-way,', '64 B lines, MESI'], 'memory')
rob = d.box(RN + 8, 598, 762, 60, 'Reorder buffer', ['32 instructions; up to 2 commit in order each cycle', 'CSRs, fences and atomics run alone, once this buffer and the store queue are empty'], 'issue')

d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(returns.top(), address.bottom())
d.arrow(address.right(), icache.left())
d.arrow(icache.right(), align.left())
d.arrow(align.top(), (AL + 67, 286), queue.left())
d.arrow(queue.bottom(), decode.top())
d.arrow(decode.right(), rename.left())
d.arrow(rename.bottom(), rob.top(74.5 / 762))
d.arrow(rename.right(), fp_queue.left())
for unit in (alu_queue, load_queue):
    d.arrow((IS - 3, 410), (IS - 3, unit.left()[1]), unit.left())
for unit in (alu_queue, fp_queue, load_queue):
    d.arrow(unit.right(), (RF + 8, unit.right()[1]))
fan = EX + 5
for top, units in ((263, (alu0, alu1)), (410, (fpu, multiply)), (544, (agu,))):
    for unit in units:
        y = unit.left()[1]
        d.arrow((RF + 142, top), (fan, top), (fan, y), unit.left()) if y != top else d.arrow((RF + 142, top), unit.left())
d.arrow(agu.right(), stores.left())
d.arrow(stores.right(), dcache.left())
d.arrow(alu0.right(), (WB + 5, 235), (WB + 5, 194), (F0 + 85, 194), predictor.top(), label='redirect after a wrong prediction')

d.group(30, 730, 1470, 330, 'One of harts 1–3', 'In order: a multiply, divide or FP instruction holds EX until its result is ready.')
F0, F1, IF, ID, EX, MEM, WB = d.stages(
    45, 766, ['F0|address', 'F1|cache data', 'IF|align, decode', 'ID|read registers, predict', 'EX|execute', 'MEM|cache data', 'WB|write back'],
    width=[165, 165, 185, 235, 340, 190, 160], height=280)
address2 = d.box(F0 + 10, 880, 145, 60, 'Fetch address', ['8 bytes a cycle'], 'fetch')
icache2 = d.box(F1 + 10, 867, 145, 86, 'Instruction cache', ['8 KiB, direct-', 'mapped, 64 B lines'], 'fetch')
decode2 = d.box(IF + 10, 859, 160, 102, 'Align and decode', ['2 × 8-byte buffer,', '16- and 32-bit', 'instructions, 1 a cycle'], 'issue')
predictor2 = d.box(ID + 25, 828, 185, 68, 'Branch predictor', ['1,024 counters by history,', '16-entry return stack'], 'fetch')
registers2 = d.box(ID + 25, 916, 185, 100, 'Registers', ['integer: 32 × 32 bits,', 'FP: 32 × 64 bits;', 'a load is usable', 'after 2 more cycles'], 'issue')
alu2 = d.box(EX + 25, 816, 295, 46, 'ALU, branches', ['results from MEM and WB go straight back in'], 'execute')
multiply2 = d.box(EX + 25, 872, 295, 46, 'Multipliers and divider', ['one instruction at a time'], 'execute')
agu2 = d.box(EX + 25, 928, 295, 46, 'Address', ['loads, stores, atomics'], 'memory')
fp2 = d.box(EX + 25, 984, 295, 46, 'FP request', ['one at a time to the shared FPU'], 'float')
dcache2 = d.box(MEM + 10, 918, 165, 66, 'Data cache', ['32 KiB, 2-way,', '64 B lines, MESI'], 'memory')
write2 = d.box(WB + 10, 828, 140, 202, 'Write back', ['1 result, in order;', 'CSR and system', 'instructions run', 'alone'], 'issue')

d.arrow(address2.right(), icache2.left())
d.arrow(icache2.right(), decode2.left())
d.arrow(decode2.right(), (ID + 12, 910), (ID + 12, 862), predictor2.left())
d.arrow((ID + 12, 910), (ID + 12, 966), registers2.left())
fan = EX + 12
d.arrow(registers2.right(), (fan, 966), (fan, 839), alu2.left())
for unit in (multiply2, agu2, fp2):
    d.arrow((fan, 966), (fan, unit.left()[1]), unit.left())
d.arrow(alu2.right(0.8), (WB + 10, 852.8))
d.arrow(multiply2.right(), (WB + 10, 895))
d.arrow(agu2.right(), dcache2.left())
d.arrow(dcache2.right(), write2.left(123 / 202))
d.arrow(fp2.right(), write2.left(179 / 202))
d.arrow(alu2.right(0.2), (MEM + 5, 825.2), (MEM + 5, 808), (F0 + 82, 808), address2.top(), label='redirect after a wrong prediction', at=(IF + 60, 822))
d.arrow(predictor2.top(), (ID + 117, 808), label='predicted taken', at=(ID + 170, 822))

d.group(30, 1100, 1540, 330, 'Shared')
shared_fpu = d.box(EX + 5, 1120, 330, 66, 'FPU for harts 1–3', ['one operation at a time for all three, round robin;', 'the same unit as in hart 0'], 'float')
bus = d.box(150, 1226, 700, 86, 'Coherent bus', ['one transaction at a time, round robin; asks the other caches', 'while it already reads the first 8 bytes of the line from RAM;', 'a modified line comes from the cache that has it'], 'system')
router = d.box(960, 1236, 180, 66, 'System bus', ['routes by address'], new=False)
ram = d.box(1260, 1222, 290, 44, 'RAM', ['256 KiB of block RAM (Prism: 64 KiB)'], 'memory')
rom = d.box(1260, 1276, 290, 36, 'Boot ROM', kind='memory', new=False)
devices = d.box(1260, 1322, 290, 62, 'Devices at 50 MHz', ['UART, 2 GPIO, SPI, timer, interrupts;', 'behind a clock crossing'], new=False)
d.arrow(fp2.bottom(0.5), shared_fpu.top(167.5 / 330), both=True)
d.arrow(icache2.bottom(), (F1 + 82, 1226), label='refills', at=(F1 + 107, 1030))
column = MEM + 92
d.arrow(dcache2.bottom(), (column, 1206), (750, 1206), (750, 1226), both=True, label='refills, write-backs and snoops of all harts', at=(610, 1210))
d.arrow(dcache.bottom(), (dcache.bottom()[0], 705), (1535, 705), (1535, 1080), (column, 1080))
d.arrow((dcache.bottom()[0], 705), (icache.bottom()[0], 705), icache.bottom(), label='hart 0: refills, write-backs and snoops', at=(1100, 700))
d.arrow(bus.right(), router.left(), both=True)
d.arrow(router.right(), (1200, 1269), (1200, 1244), ram.left(), both=True)
d.arrow((1200, 1269), (1200, 1294), rom.left())
d.arrow((1200, 1269), (1200, 1353), devices.left())
d.note(60, 1364, ['A load in hart 0 reads memory only when the addresses of all older stores are known. Stores reach the data cache after they commit.',
                  'Harts 1–3 have no table of branch targets: ID predicts a branch and computes its target.'])
d.save(__file__)
