# Quartet on Nexys Video

Four five-stage Base harts share 128 KiB of RAM through Prism's atomic snoop
fabric. Each hart runs RV32IMACB with Zicond, Zicsr and Zifencei. Program
builds use ilp32 and `-O3 -funroll-loops` to reduce loop overhead. Four
harts let the power-of-two workload use every core and keep the number of
bus requesters at the reference level. The UART boot service, hart IDs,
wakeup and trap protocol follow Duo.

Each hart has a 4 KiB direct-mapped instruction cache and a two-way 2 KiB
write-back MESI data cache. Stores wait for ownership. Independent tag RAMs
serve snoops and write-backs. A grouped priority encoder skips clean sets
during a clean or halt, with a live check before each write-back. A 128-entry
bimodal predictor uses a trained 128-entry untagged target table to remove
the PC-relative adder from fetch. EX recovers aliases. B and conditional
zero results bypass from EX except for the three bit counts, which combine
byte counts in MEM and interlock consumers until WB.

Vivado 2025.2 Explore routed 68,135 of 68,135 nets on xc7a200tsbg484-1.
The frequency search takes the 111.111 MHz build target to 93.023 MHz
(10.750 ns). The peripheral clock stays at 100 MHz. Worst setup, hold and
pulse-width slacks are +0.058, +0.018 and +3.000 ns. There are no unclocked
or unconstrained internal endpoints. The build uses Prism's board constraints
and the supplied fmax script. I added no CPU or memory timing exceptions.
Usage is 53,494 LUTs, 25,407 registers, 49 block RAM tiles and 16 DSPs.

J13 carries the USB UART. GPIO A drives LEDs and reads switches. GPIO B
uses JC. SPI uses JA. **Set SPI DIVIDER to at least 3 before any external
transfer** for the 5 ns return budget. The register resets to 2. The two
initial routes at divider 2 missed the external return timing.

## Practice results

Each program ran one timed repeat in RTL after a UART boot. Both runs passed
all eight self-checks and matched Spike's CRCs. The two columns give measured
ticks of the 100 MHz machine timer at each simulated CPU rate. The first is
the clean-patch rehearsal. The second sets the SoC simulation clock to the
routed frequency. Speedup divides the reference board ticks published in
`practice/README.md` by the second measurement.

| Program | 100 MHz | 93.023 MHz | Speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,611,929 | 2,807,820 | 2.00× |
| crc32 | 3,767,943 | 4,050,534 | 3.01× |
| g723_enc | 250,030 | 268,778 | 3.15× |
| nettle-sha256 | 3,706,112 | 3,984,065 | 3.40× |
| pm | 117,912,025 | 126,755,423 | 2.82× |
| xgboost | 6,245,195 | 6,713,579 | 1.17× |
| cilksort | 745,340 | 801,236 | 1.22× |
| nw | 543,629 | 584,398 | 1.34× |

The geometric means are 2.446× on six single-threaded programs and
1.279× on two multithreaded programs, or 2.080× across all eight.
Doubling both cache capacities and the target table reduced cycles, but the
larger system routed at 86.022 MHz. Scaling its 100 MHz simulations to that
clock gives an estimated 2.068× across the same eight programs. A second
route of Quartet using ExtraTimingOpt reached 90.909 MHz.

## Verification and limits

All five steps of `practice/check.py` passed from the starting commit
with `source.patch`. The clean rebuild and the routed checkpoint both
reproduced the bitstream configuration. `make sim configs/quartet.toml`
reported zero skips and zero coverage warnings, including checks of code
visibility, atomics, memory ordering, interrupts and peripherals. An initial
large-cache test build exceeded the Verilator compiler's 1,800-second host
limit. Model compilation uses a two-hour allowance. Simulated cycle limits
and assertions are intact.

All 144 random programs matched Spike, 36 per hart. Seeds 1–48 ran in
the clean check and 421–516 at the routed CPU frequency in simulation.
Directed B and Zicond retirement tests passed at two memory latencies.
A generated SDK application built with PlatformIO. I had no access to
the board or the 20 hidden programs. All Quartet times are simulations.
