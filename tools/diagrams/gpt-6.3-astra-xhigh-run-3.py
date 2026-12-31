from kit import Diagram

d = Diagram('GPT-6.3 Astra XHigh, run 3', 'Quartet',
            ['4 harts', 'RV32IMACB, Zicond', '5 stages, 1 instruction per cycle, in order', '93.0 MHz'], height=1060)

d.group(30, 100, 1540, 525, 'One of four harts', "Coloured blocks differ from Prism in design, settings or size.")
IF, ID, EX, MEM, WB = d.stages(
    45, 136, ['IF|fetch and predict', 'ID|decode, read registers', 'EX|execute, resolve branches', 'MEM|data access, late results', 'WB|write back'],
    width=[350, 220, 420, 330, 190], height=479)

predictor = d.box(66, 214, 146, 118, 'Branch predictor', ['128 2-bit counters,', '128 untagged targets;', 'miss: next in order', '(Prism: 16 and 16)'], 'fetch')
align = d.box(232, 214, 150, 118, 'Alignment', ['16-bit and 32-bit', 'instructions, also', 'across two words'], 'fetch', new=False)
icache = d.box(232, 440, 150, 100, 'Instruction cache', ['4 KiB, direct-', 'mapped, 8 B lines', '(Prism: 128 bytes)'], 'fetch')
decode = d.box(409, 214, 192, 80, 'Decode', ['adds shift-add, bit and', 'conditional-zero operations'], 'issue')
hazard = d.box(409, 326, 192, 80, 'Hazard check', ['waits one cycle for a', 'load, multiply, divide,', 'or bit count'], 'issue')
address = d.box(66, 440, 146, 100, 'Fetch address', ['one instruction', 'a cycle'], 'fetch', new=False)
registers = d.box(409, 440, 192, 100, 'Integer registers', ['32 × 32 bits,', '2 read, 1 write'], 'issue', new=False)
bypass = d.box(627, 322, 112, 100, 'Bypass', ['results from', 'MEM and WB', 'reach EX'], 'issue', new=False)
alu = d.box(769, 214, 252, 64, 'ALU and branches', ['redirects after a wrong prediction', 'and on every indirect jump'], 'execute', new=False)
multiply = d.box(769, 374, 582, 44, 'Multiplier', ['product in EX, upper or lower half chosen in MEM'], 'execute', new=False)
adder = d.box(769, 524, 252, 80, 'Address adder', ['starts the data cache read', 'in EX'], 'memory', new=False)
atomics = d.box(1049, 484, 302, 30, 'Atomics: AMO ALU, LR/SC', kind='memory', new=False)
write = d.box(1382, 300, 160, 76, 'Register write', ['one result', 'a cycle'], 'issue', new=False)
bits = d.box(769, 289, 252, 74, 'Bit operations', ['shift-add, logic, rotate, min/max,', 'single bits, conditional zero;', 'counts bits within each byte'], 'execute')
late = d.box(1049, 316, 302, 42, 'Bit counts', ['combines the four byte counts'], 'execute')
divide = d.box(769, 430, 582, 44, 'Divider', ['3 bits a cycle, holds EX until done; sign corrected in MEM'], 'execute', new=False)
data = d.box(1049, 524, 302, 80, 'Data cache', ['2 KiB, 2-way, 16-byte lines (Prism: 256 bytes)', 'write-back, MESI; no store queue: a store', 'waits until this hart owns the line'], 'memory')
system = d.box(1382, 424, 160, 118, 'CSRs and traps', ['CSR instructions', 'issue alone; traps', 'are taken in MEM;', 'MISA reports B'], 'system')

d.arrow(address.right(), icache.left())
d.arrow(icache.top(), align.bottom())
d.arrow(align.left(0.5), predictor.right())
d.arrow(align.right(), (395, 273), (395, 254), decode.left())
d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(decode.right(), (683, decode.right()[1]), bypass.top())
d.arrow(registers.right(), (683, 490), bypass.bottom())
spine, collect = 753, 1367
for unit in (alu, bits, multiply, divide, adder):
    d.arrow(bypass.right(), (spine, 372), (spine, unit.left()[1]), unit.left())
for unit in (alu, late, multiply, divide, data):
    d.arrow(unit.right(), (collect, unit.right()[1]), (collect, 338), write.left())
d.arrow(bits.right(0.15), (collect, bits.right(0.15)[1]), (collect, 338), write.left())
d.arrow(bits.right(0.7), (1035, bits.right(0.7)[1]), (1035, 337), late.left())
d.arrow(adder.right(), data.left())
d.arrow(alu.top(), (895, 194), (54, 194), (54, 490), address.left(), label='redirect: the two younger instructions are dropped')

d.group(30, 650, 1540, 360, 'Shared')
bus = d.box(60, 694, 1482, 64, 'Coherent bus', ['64 bits, one transaction at a time, round robin; asks the other data caches first and takes a changed line from the cache that holds it'], 'system', new=False)
system_bus = d.box(60, 788, 1482, 48, 'System bus', ['one access at a time, to RAM, ROM or devices'], 'system', new=False)
ram = d.box(60, 866, 420, 64, 'RAM', ['128 KiB, one access at a time (Prism: 64 KiB)'], 'memory')
rom = d.box(620, 866, 260, 64, 'Boot ROM', ['4 KiB'], 'memory', new=False)
devices = d.box(1020, 866, 522, 64, 'Devices at 100 MHz, behind a clock crossing', ['UART, 2 GPIO, SPI, PWM, timer, interrupts'], 'system', new=False)
d.arrow((307, 694), icache.bottom(), label='refills', at=(332, 640))
d.arrow((1200, 694), data.bottom(), both=True, label='lines, ownership and snoops', at=(1286, 640))
d.arrow(bus.bottom(), system_bus.top(), both=True)
for target, x in ((ram, 270), (rom, 750), (devices, 1281)):
    d.arrow((x, 836), target.top(), both=True)
d.note(60, 971, ["Prism's core and bus with four harts instead of two, larger caches and predictor, and a separate unit for bit operations.",
                 'A branch without a stored target continues in sequence; EX corrects it. A cache clean jumps from one changed set to the next.'])
d.save(__file__)
