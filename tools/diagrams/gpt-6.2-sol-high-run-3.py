from kit import Diagram

d = Diagram('GPT-6.2 Sol High, run 3', 'Prism Throughput',
            ['4 harts', 'RV32IMAC, Zba, Zbb', '5 stages, 1 instruction per cycle, in order', '89.9 MHz'], height=1010)

d.group(30, 100, 1540, 604, 'One of four harts', "Prism's Base pipeline. The coloured blocks are what this run changed.")
IF, ID, EX, MEM, WB = d.stages(45, 136, ['IF|fetch', 'ID|decode, read', 'EX|execute', 'MEM|data, traps', 'WB|commit'],
                               width=[340, 300, 360, 300, 210], height=554)

predictor = d.box(IF + 15, 210, 310, 100, 'Branch predictor', ['64 two-bit counters, 64 tagged targets;', 'also predicts jumps through a register', '(Prism: 16 counters, 16 untagged targets)'], 'fetch')
address = d.box(IF + 15, 336, 150, 36, 'Fetch address', kind='fetch', new=False)
icache = d.box(IF + 15, 396, 150, 104, 'Instruction cache', ['4 KiB,', 'direct-mapped,', '32 B lines', '(Prism: 128 B)'], 'fetch')
align = d.box(IF + 190, 416, 135, 64, 'Align', ['16- and 32-bit', 'instructions'], 'fetch', new=False)
registers = d.box(ID + 15, 300, 125, 64, 'Registers', ['32 × 32 bits,', '2 read, 1 write'], 'issue', new=False)
decode = d.box(ID + 15, 416, 125, 64, 'Decode', ['adds Zba, Zbb'], 'issue')
bypass = d.box(ID + 160, 386, 125, 124, 'Bypass', ['from MEM and WB;', 'loads, multiplies,', 'divides, atomics', 'only from WB'], 'issue', new=False)

branch = d.box(EX + 30, 210, 310, 48, 'Branch check', ['also checks the targets of register jumps'], 'execute')
alu = d.box(EX + 30, 270, 310, 26, 'ALU', kind='execute', new=False)
bits = d.box(EX + 30, 304, 310, 26, 'Bit manipulation unit: Zba, Zbb', kind='execute')
multiply = d.box(EX + 30, 342, 595, 48, 'Multiplier', ['pipelined: product in EX, half selected in MEM'], 'execute', new=False)
divide = d.box(EX + 30, 406, 595, 48, 'Divider', ['one at a time, 3 bits a cycle, 2 to 12 cycles'], 'execute', new=False)
agu = d.box(EX + 30, 500, 310, 60, 'Data address', ['starts the data cache read'], 'memory', new=False)
csrs = d.box(MEM + 15, 210, 480, 48, 'CSRs and traps', ['traps are taken in MEM, CSRs are written in WB'], 'system', new=False)
dcache = d.box(MEM + 15, 478, 250, 104, 'Data cache', ['4 KiB, 2-way, 32 B lines', '(Prism: 256 B, 16 B lines)', 'MESI; bus tags in LUT RAM;', 'a fence skips clean groups of 8 sets'], 'memory')
queue = d.box(MEM + 15, 610, 115, 66, 'Store queue', ['4 stores'], 'memory', new=False)
atomics = d.box(MEM + 150, 610, 115, 66, 'Atomics', ['AMO ALU,', 'line lock'], 'memory', new=False)
commit = d.box(WB + 15, 274, 180, 308, 'Write back', ['one register', 'a cycle'], 'issue', new=False)

d.arrow(predictor.bottom(75 / 310), address.top(), label='next', at=(IF + 112, 327))
d.arrow(address.bottom(), icache.top())
d.arrow(icache.right(), align.left())
d.arrow(align.right(), decode.left())
d.arrow(decode.right(), bypass.left())
d.arrow(registers.right(), (ID + 222.5, 332), bypass.top())
spine = EX + 12
d.arrow(bypass.right(), (spine, 448), (spine, 234), branch.left())
for unit in (alu, bits, multiply, divide, agu):
    d.arrow((spine, 448), (spine, unit.left()[1]), unit.left())
d.arrow(branch.top(), (EX + 185, 194), (IF + 170, 194), predictor.top(), label='redirect after a wrong prediction')
d.arrow(alu.right(), (WB + 15, 283))
d.arrow(bits.right(), (WB + 15, 317))
d.arrow(multiply.right(), (WB + 15, 366))
d.arrow(divide.right(), (WB + 15, 430))
d.arrow(agu.right(), dcache.left())
d.arrow(dcache.right(0.2), (WB + 15, dcache.right(0.2)[1]))
d.arrow(queue.top(), (MEM + 72.5, 582), both=True)
d.arrow(atomics.top(), (MEM + 207.5, 582), both=True)

d.group(30, 738, 1540, 228, 'Shared')
bus = d.box(60, 786, 420, 96, 'Snooping bus', ['one transfer at a time, round robin, 64 bits wide;', 'keeps the data caches coherent: a modified line', "comes straight from another hart's cache;", '32-byte lines (Prism: 16)'], 'system')
router = d.box(550, 796, 150, 76, 'System bus', ['RAM, ROM', 'or devices'], 'system', new=False)
ram = d.box(780, 764, 230, 52, 'RAM', ['128 KiB of block RAM (Prism: 64)'], 'memory')
rom = d.box(780, 852, 230, 36, 'Boot ROM, 4 KiB', kind='memory', new=False)
crossing = d.box(1065, 796, 130, 76, 'Clock crossing', ['CPU clock to', '76.9 MHz'], 'system', new=False)
device_bus = d.box(1225, 790, 130, 88, 'Device bus', ['one access', 'at a time'], 'system', new=False)
devices = d.box(1385, 786, 160, 96, 'Devices', ['UART, 2 GPIO, SPI,', 'PWM, timer,', 'interrupts'], 'system', new=False)
d.arrow(bus.right(), router.left(), both=True)
d.arrow(router.right(0.1), (740, router.right(0.1)[1]), (740, 790), ram.left())
d.arrow(router.right(0.9), (740, router.right(0.9)[1]), (740, 870), rom.left())
d.arrow(router.right(), crossing.left())
d.arrow(crossing.right(), device_bus.left())
d.arrow(device_bus.right(), devices.left())
d.arrow(icache.bottom(), (IF + 90, 786), both=True, label='refills', at=(IF + 118, 640))
d.arrow(dcache.right(0.8), (MEM + 284, dcache.right(0.8)[1]), (MEM + 284, 726), (430, 726), (430, 786), both=True,
        label='refills, write-backs and device accesses; lookups for the other harts', at=(860, 720))
d.note(60, 922, ['Bit manipulation is a separate unit beside the ALU. Its results use the same bypasses, so the next instruction can use them without waiting.',
                 'The tags that the bus looks up moved from registers to LUT RAM. A fence steps over eight sets at a time when none of them holds a modified line.'])
d.save(__file__)
