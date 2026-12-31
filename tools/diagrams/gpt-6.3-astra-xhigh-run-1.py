from kit import Diagram

d = Diagram('GPT-6.3 Astra XHigh, run 1', 'Prism Quad',
            ['4 harts', 'RV32IMAC, Zba, Zbb, Zicond', '5 stages, 1 instruction per cycle, in order', '93.0 MHz'], height=1070)

d.group(30, 100, 1540, 525, 'One of four harts', "Coloured blocks differ from Prism in design, settings or size.")
IF, ID, EX, MEM, WB = d.stages(
    45, 136, ['IF|fetch and predict', 'ID|decode, read registers', 'EX|execute, resolve branches', 'MEM|data access, late results', 'WB|write back'],
    width=[350, 220, 420, 330, 190], height=479)

predictor = d.box(66, 214, 146, 118, 'Branch predictor', ['256 2-bit counters,', '256 untagged targets;', 'miss: next in order', '(Prism: 16 and 16)'], 'fetch')
align = d.box(232, 214, 150, 118, 'Alignment', ['16-bit and 32-bit', 'instructions, also', 'across two words'], 'fetch', new=False)
icache = d.box(232, 440, 150, 100, 'Instruction cache', ['4 KiB, direct-', 'mapped, 8 B lines', '(Prism: 128 bytes)'], 'fetch')
decode = d.box(409, 214, 192, 80, 'Decode', ['adds shift-add, bit and', 'conditional-zero operations'], 'issue')
hazard = d.box(409, 326, 192, 80, 'Hazard check', ['waits one cycle for a', 'load, multiply, divide,', 'or bit count'], 'issue')
address = d.box(66, 440, 146, 100, 'Fetch address', ['one instruction', 'a cycle'], 'fetch', new=False)
registers = d.box(409, 440, 192, 100, 'Integer registers', ['32 × 32 bits,', '2 read, 1 write'], 'issue', new=False)
bypass = d.box(627, 322, 112, 100, 'Bypass', ['results from', 'MEM and WB', 'reach EX'], 'issue', new=False)
alu = d.box(769, 214, 252, 64, 'ALU and branches', ['redirects after a wrong prediction', 'and on every indirect jump'], 'execute', new=False)
multiply = d.box(769, 374, 582, 44, 'Multiplier', ['product in EX, upper or lower half chosen in MEM'], 'execute', new=False)
adder = d.box(769, 524, 252, 80, 'Address adder', ['starts the RAM read', 'in EX'], 'memory', new=False)
atomics = d.box(1049, 484, 302, 30, 'Atomics: AMO ALU, LR/SC', kind='memory', new=False)
write = d.box(1382, 300, 160, 76, 'Register write', ['one result', 'a cycle'], 'issue', new=False)
bits = d.box(769, 289, 252, 74, 'Bit operations', ['shift-add, logic, rotate, min/max,', 'conditional zero; counts bits', 'within each byte'], 'execute')
late = d.box(1049, 316, 302, 42, 'Bit counts', ['combines the four byte counts'], 'execute')
divide = d.box(769, 430, 582, 44, 'Divider', ['3 bits a cycle, holds EX until done; sign corrected in MEM'], 'execute', new=False)
data = d.box(1049, 524, 302, 80, 'Data port, no data cache', ['a load takes one MEM cycle, or two when the', 'early read had another address; the two', 'latest stores are forwarded byte by byte'], 'memory')
system = d.box(1382, 424, 160, 100, 'CSRs and traps', ['CSR instructions', 'issue alone; traps', 'are taken in MEM'], 'system', new=False)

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

d.group(30, 650, 1540, 370, 'Shared')
port = d.box(60, 700, 460, 80, 'Coherent bus', ['64 bits, one transaction at a time, round robin;', 'here only for refills and devices'], 'system', new=False)
order = d.box(640, 700, 300, 80, 'Store order', ['one store a cycle, round robin,', 'granted in the same cycle;', 'an atomic holds the grant'], 'memory')
ram = d.box(1060, 700, 462, 80, 'RAM copies', ['128 KiB with 5 read ports, built as 5 copies:', 'one for each hart, one for fetch (Prism: 64 KiB, 1 port)'], 'memory', copies=4)
system_bus = d.box(60, 812, 542, 48, 'System bus', ['one access at a time, to RAM, ROM or devices'], 'system', new=False)
rom = d.box(60, 892, 110, 50, 'Boot ROM', ['4 KiB'], 'memory', new=False)
devices = d.box(186, 892, 250, 50, 'Devices at 100 MHz', ['UART, 2 GPIO, SPI, timer, interrupts'], 'system', new=False)
pwm = d.box(452, 892, 150, 50, 'PWM', ['shorter write decode'], 'system')
d.arrow((307, 700), icache.bottom(), label='refills', at=(332, 640))
d.arrow(data.bottom(0.1), (data.bottom(0.1)[0], 670), (790, 670), order.top(), label='stores', at=(960, 664))
d.arrow((1250, 700), (1250, 604), label='each hart reads its own copy', at=(1345, 640))
d.arrow(order.right(), ram.left(), label='every copy')
d.arrow((290, 780), (290, 812), both=True)
d.arrow((115, 860), rom.top(), both=True)
d.arrow((311, 860), devices.top(), both=True)
d.arrow((527, 860), pwm.top(), both=True)
d.arrow(ram.bottom(), (1291, 836), system_bus.right(), label='reads for instruction refills', at=(925, 830))
d.note(60, 981, ['Four harts instead of two. The data caches are gone. Every hart reads its own port of the shared RAM, so four loads can finish in the same cycle.',
                 'It costs block RAM: five copies of the 128 KiB. A store goes to all copies and cancels matching LR reservations of the other harts.'])
d.save(__file__)
