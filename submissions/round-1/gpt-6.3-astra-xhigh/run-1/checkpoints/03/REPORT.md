# Prism Quad at 90.909 MHz

Four five-stage RV32IMAC Base harts add Zba, Zbb and Zicond.
Shift-adds, rotates, min/max and conditional zeros produce their results
in EX. CLZ, CTZ and CPOP work on individual bytes in EX and combine
their counts in MEM. Each hart has a 4 KiB instruction cache and 256
bimodal counters with 256 untagged targets. Fetch falls through on a
cold target to keep the offset adder out of the fetch path.

Each hart probes its own synchronous RAM read port during EX. All
replicas receive the same byte-masked write. Round-robin arbitration
orders stores, and atomic locks exclude peers. Loads take the youngest
matching write per byte, including writes on the RAM probe edge.
Peer stores cancel overlapping LR reservations. Replication eliminates
data cache misses and lets four harts read different words in one cycle.

## Implementation

The target is the Nexys Video `xc7a200tsbg484-1`. The 100 MHz peripheral domain keeps
the USB UART on J13. GPIO A drives the LEDs and reads the switches, GPIO B
uses JC, and SPI uses JA. The stock boot service loads applications into
128 KiB of shared RAM. All four harts use the same GCC 15.2.0 options
(`-O3` with the ISA and ABI from the target).

Vivado 2025.2 used the Explore strategy in `practice/fmax.tcl` and adjusted
the CPU divider after routing. Resources total 37306 LUTs, 19783 registers, 161 block RAM tiles and 16 DSPs.
The worst setup, hold and pulse width slacks are 0.007, 0.005 and 3.000 ns.
All 48,766 routable nets are routed. The build uses Prism's board
constraints and the supplied reset-release exception in `fmax.tcl`.

## Practice results

The RTL simulation ran one repeat at 100 MHz per program. Each reported
CRC agrees with Spike and the program's own checks passed. The estimates
scale those ticks by 100/90.909 and compare against the board times
from `practice/README.md`. Clock scaling assumes CPU-bound execution.

| Program | RTL ticks | Estimated ms | Speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,694,701 | 29.642 | 1.899× |
| crc32 | 4,180,503 | 45.986 | 2.654× |
| g723_enc | 237,443 | 2.612 | 3.238× |
| nettle-sha256 | 3,355,011 | 36.905 | 3.667× |
| pm | 109,179,967 | 1200.981 | 2.981× |
| xgboost | 3,763,291 | 41.396 | 1.903× |
| cilksort | 382,838 | 4.211 | 2.327× |
| nw | 176,106 | 1.937 | 4.038× |

Estimated geometric means are 2.641× for six single-threaded programs,
3.065× for two multithreaded programs and 2.741× across all eight.

## Verification and limits

All five `practice/check.py` steps passed. The clean rebuild matched
the bitstream and the routed checkpoint. `make sim configs/quad.toml`
passed with zero skips, covering UART loading, peripherals, traps,
interrupts, rewritten code, atomics and memory ordering.
PlatformIO built the SDK example. All 268 Snippy programs (seeds 1–48
and 8581–8800, distributed over four harts) matched Spike.
No physical board or hidden programs were available.
