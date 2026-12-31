from kit import Diagram

d = Diagram('GPT-6.3 Astra High, run 3', 'Prism Base core, extended',
            ['4 harts', 'RV32IMAB, Zicond', '5 stages, 1 instruction per cycle, in order', '92.0 MHz'], height=1070)

d.group(30, 100, 1540, 525, 'One of four harts', "Coloured blocks differ from Prism in design, settings or size.")
IF, ID, EX, MEM, WB = d.stages(
    45, 136, ['IF|fetch and predict', 'ID|decode, read registers', 'EX|execute, resolve branches', 'MEM|data access, late results', 'WB|write back'],
    width=[350, 220, 420, 330, 190], height=479)

predictor = d.box(66, 214, 146, 118, 'Branch predictor', ['128 2-bit counters,', '256 tagged targets;', 'miss: next in order', '(Prism: 16 and 16)'], 'fetch')
icache = d.box(232, 440, 150, 100, 'Instruction cache', ['8 KiB, direct-', 'mapped, 16 B lines', '(Prism: 128 bytes)'], 'fetch')
decode = d.box(409, 214, 192, 80, 'Decode', ['32-bit instructions only;', 'adds bit operations'], 'issue')
hazard = d.box(409, 326, 192, 80, 'Hazard check', ['waits one cycle for a', 'load, multiply or divide'], 'issue', new=False)
address = d.box(66, 440, 146, 100, 'Fetch address', ['one instruction', 'a cycle'], 'fetch', new=False)
registers = d.box(409, 440, 192, 100, 'Integer registers', ['32 × 32 bits,', '2 read, 1 write'], 'issue', new=False)
bypass = d.box(627, 322, 112, 100, 'Bypass', ['results from', 'MEM and WB', 'reach EX'], 'issue', new=False)
alu = d.box(769, 214, 252, 64, 'ALU and branches', ['redirects after a wrong prediction', 'and on every indirect jump'], 'execute', new=False)
multiply = d.box(769, 374, 582, 44, 'Multiplier', ['product in EX, upper or lower half chosen in MEM'], 'execute', new=False)
adder = d.box(769, 524, 252, 80, 'Address adder', ['starts the RAM read', 'in EX'], 'memory', new=False)
atomics = d.box(1049, 484, 302, 30, 'Atomics: AMO ALU, LR/SC', kind='memory', new=False)
write = d.box(1382, 300, 160, 76, 'Register write', ['one result', 'a cycle'], 'issue', new=False)
bits = d.box(769, 289, 252, 74, 'Bit operations', ['shift-add, logic, rotate, min/max,', 'single bits, bit counts, conditional', 'zero: all finish in EX'], 'execute')
divide = d.box(769, 430, 582, 44, 'Divider', ['3 bits a cycle, holds EX until done; sign corrected in MEM'], 'execute', new=False)
data = d.box(1049, 524, 302, 80, 'Data port, no data cache', ['a load takes one MEM cycle, or two when', 'it meets a store to the same 8 bytes', 'or its early read was not usable'], 'memory')
system = d.box(1382, 424, 160, 118, 'CSRs and traps', ['CSR instructions', 'issue alone; traps', 'are taken in MEM;', 'MISA reports B'], 'system')

d.arrow(address.right(), icache.left())
d.arrow(icache.top(), (307, 273), predictor.right())
d.arrow((307, 273), (307, 254), decode.left(), label='instruction')
d.arrow(predictor.bottom(), address.top(), label='next')
d.arrow(decode.right(), (683, decode.right()[1]), bypass.top())
d.arrow(registers.right(), (683, 490), bypass.bottom())
spine, collect = 753, 1367
for unit in (alu, bits, multiply, divide, adder):
    d.arrow(bypass.right(), (spine, 372), (spine, unit.left()[1]), unit.left())
for unit in (alu, bits, multiply, divide, data):
    d.arrow(unit.right(), (collect, unit.right()[1]), (collect, 338), write.left())
d.arrow(adder.right(), data.left())
d.arrow(alu.top(), (895, 194), (54, 194), (54, 490), address.left(), label='redirect: the two younger instructions are dropped')

d.group(30, 650, 1540, 370, 'Shared')
port = d.box(60, 700, 460, 80, 'Fetch and device port', ['64 bits, one access at a time, round robin'], 'system')
order = d.box(640, 700, 300, 80, 'Store order', ['one store a cycle; the last writer keeps', 'the turn, another waits a cycle or more;', 'an atomic holds it'], 'memory')
ram = d.box(1060, 700, 462, 80, 'RAM copies', ['128 KiB with 5 read ports, built as 5 copies:', 'one for each hart, one for fetch (Prism: 64 KiB, 1 port)'], 'memory', copies=4)
system_bus = d.box(60, 812, 466, 48, 'System bus', ['one access at a time, to RAM, ROM or devices'], 'system', new=False)
rom = d.box(60, 892, 110, 50, 'Boot ROM', ['4 KiB'], 'memory', new=False)
devices = d.box(186, 892, 340, 50, 'Devices at 100 MHz', ['UART, 2 GPIO, SPI, PWM, timer, interrupts'], 'system', new=False)
d.arrow((307, 700), icache.bottom(), label='refills', at=(332, 640))
d.arrow(data.bottom(0.1), (data.bottom(0.1)[0], 670), (790, 670), order.top(), label='stores', at=(960, 664))
d.arrow((1250, 700), (1250, 604), label='each hart reads its own copy', at=(1345, 640))
d.arrow(order.right(), ram.left(), label='every copy')
d.arrow((290, 780), (290, 812), both=True)
d.arrow((115, 860), rom.top(), both=True)
d.arrow((356, 860), devices.top(), both=True)
d.arrow(ram.bottom(), (1291, 836), system_bus.right(), label='reads for instruction refills', at=(925, 830))
d.note(60, 981, ['Four harts instead of two. The data caches and the coherent bus are gone. Every hart reads its own port of the shared RAM, so four loads can finish in the same cycle.',
                 'It costs block RAM: five copies of the 128 KiB. A store goes to all copies and cancels matching LR reservations of the other harts.'])
d.save(__file__)
