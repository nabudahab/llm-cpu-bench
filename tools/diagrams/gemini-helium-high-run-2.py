from kit import Diagram

d = Diagram('Gemini Helium High, run 2', 'Nova',
            ['4 harts', 'RV32IMAFDC, Zba, Zbb, Zbc, Zbs, Zcb, Zicond', '5 stages, 1 instruction per cycle, in order', '74.8 MHz'], height=1070)

d.group(30, 100, 1540, 620, 'One of four harts', "Prism's Base pipeline, extended. Hart 0 has larger caches and a larger branch predictor than the other three.")
IF, ID, EX, MEM, WB = d.stages(
    45, 136, ['IF|fetch', 'ID|decode, read', 'EX|execute', 'MEM|memory', 'WB|write back'],
    width=[490, 215, 430, 225, 150], height=570)

predictor = d.box(IF + 12, 214, 205, 118, 'Branch predictor', ['hart 0: 256 targets, 512', 'counters by history, 8 returns;', 'others: 16 targets, 32', 'counters, no return stack'], 'fetch')
address = d.box(IF + 12, 400, 125, 60, 'Fetch address', kind='fetch', new=False)
buffers = d.box(IF + 157, 375, 180, 110, 'Fetch buffers', ['this and the next 8 bytes,', 'recent 8-byte pieces:', 'hart 0: 256, others: 64;', 'no wait'], 'fetch')
align = d.box(IF + 357, 395, 120, 70, 'Align', ['one 16- or 32-bit', 'instruction'], 'fetch', new=False)
icache = d.box(IF + 157, 555, 180, 104, 'Instruction cache', ['hart 0: 64 KiB,', 'others: 32 KiB,', '2-way, 32 B lines,', '2 wait cycles'], 'fetch')
wait = d.box(ID + 10, 270, 195, 70, 'Wait check', ['one cycle between a load', 'or divide and its use'], 'issue')
decode = d.box(ID + 10, 390, 195, 80, 'Decode', ['integer, FP, bit operations;', 'expands 16-bit instructions'], 'issue')
integers = d.box(ID + 10, 530, 195, 60, 'Integer registers', ['32 × 32 bits, 2 read, 1 write'], 'issue', new=False)
floats = d.box(EX + 10, 214, 140, 76, 'FP registers', ['32 × 64 bits,', '3 read, 1 write'], 'issue')
bypass = d.box(EX + 10, 385, 140, 90, 'Bypass', ['from MEM and WB;', 'load and divide', 'from WB only'], 'issue')
fpu = d.box(EX + 182, 204, 234, 98, 'FPU', ['one operation at a time, in EX:', 'single: add 8 cycles, multiply 6;', 'double: multiply 7, add 8 or more;', 'divide and root 1 bit a cycle'], 'float')
bits = d.box(EX + 182, 312, 234, 48, 'Bit operations, Zicond', ['also carry-less multiply, 1 cycle'], 'execute')
alu = d.box(EX + 182, 374, 234, 36, 'ALU, branch compare', kind='execute', new=False)
multiply = d.box(EX + 182, 424, 234, 48, 'Multiply', ['product here, half chosen in MEM'], 'execute', new=False)
divide = d.box(EX + 182, 486, 234, 48, 'Divide', ['2 bits a cycle'], 'execute')
agu = d.box(EX + 182, 572, 234, 60, 'Address', ['loads and stores'], 'memory', new=False)
system = d.box(MEM + 10, 214, 200, 76, 'CSRs and traps', ['CSR instructions run alone;', 'FP flags and rounding added'], 'system')
atomics = d.box(MEM + 10, 400, 200, 76, 'Atomics', ['read-modify-write and SC', 'lock the line until written'], 'memory', new=False)
dcache = d.box(MEM + 10, 547, 200, 110, 'Data cache', ['hart 0: 32 KiB, 2-way;', 'others: 8 KiB, direct-mapped;', '64 B lines, write-back;', 'a double takes 2 accesses'], 'memory')
stores = d.box(WB + 15, 552, 128, 100, 'Store queue', ['hart 0: 4 entries,', 'others: 2; stores', 'that wait for', 'their line'], 'memory')

d.arrow(predictor.bottom(0.305), address.top(), label='next')
d.arrow(address.right(), buffers.left())
d.arrow(address.bottom(), (address.bottom()[0], 607), icache.left())
d.arrow(icache.top(), buffers.bottom())
d.arrow(buffers.right(), align.left())
d.arrow(align.right(), decode.left())
d.arrow(wait.bottom(), decode.top())
d.arrow(integers.top(), decode.bottom())
d.arrow(decode.right(), bypass.left())
d.arrow(floats.right(), fpu.left())
spine = EX + 166
d.arrow(bypass.right(), (spine, 430), (spine, alu.left()[1]), alu.left())
for unit in (bits, multiply, divide, agu):
    d.arrow((spine, 430), (spine, unit.left()[1]), unit.left())
d.arrow(agu.right(), dcache.left())
d.arrow(atomics.bottom(), dcache.top(), both=True)
d.arrow(dcache.right(), stores.left(), both=True)
d.arrow(alu.right(), (EX + 424, 392), (EX + 424, 194), (predictor.top()[0], 194), predictor.top(), label='redirect after a wrong prediction', at=(420, 188))

d.group(30, 750, 1540, 270, 'Shared')
snoop = d.box(60, 822, 370, 110, 'Snoop bus', ['one transaction at a time, round robin;', 'lines move as 64-bit beats, back to back;', 'a data miss is filled by another data cache', 'that holds the line, or else by RAM'], 'system')
bus = d.box(560, 842, 160, 70, 'System bus', ['one access at a time'], 'system', new=False)
ram = d.box(860, 784, 290, 76, 'RAM', ['256 KiB, one 64-bit read or write at a', 'time, reads the next 8 bytes ahead'], 'memory')
rom = d.box(860, 912, 290, 40, 'Boot ROM', kind='memory', new=False)
devices = d.box(1270, 841, 260, 72, 'Devices at 50 MHz', ['UART, 2 GPIO, SPI,', 'timer, interrupts'], 'system', new=False)
d.arrow(snoop.top(), (245, 684), (dcache.bottom()[0], 684), dcache.bottom(), both=True,
        label='refills, write-backs and snoops', at=(ID + 100, 678))
d.arrow((icache.bottom()[0], 684), icache.bottom())
d.arrow(snoop.right(), bus.left(), both=True)
d.arrow(bus.right(0.2), (790, 856), (790, 822), ram.left(), both=True)
d.arrow(bus.right(0.8), (790, 898), (790, 932), rom.left())
d.arrow(bus.right(0.5), devices.left())
d.note(60, 980, ['The harts share memory through MESI data caches: before a store writes a line, every other cache drops its copy.',
                 'A floating-point operation stays in EX until it finishes, so the instructions behind it wait.'])
d.save(__file__)
