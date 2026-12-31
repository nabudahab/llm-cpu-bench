# Prism Quad at 93.023 MHz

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

Vivado 2025.2 used the NetDelay strategy in `practice/fmax.tcl` and adjusted
the CPU divider after routing. Resources total 37331 LUTs, 19787 registers, 161 block RAM tiles and 16 DSPs.
The worst setup, hold and pulse width slacks are 0.037, 0.017 and 3.000 ns.
All 48,835 routable nets are routed. The build uses Prism's board
constraints and the supplied reset-release exception in `fmax.tcl`.

## Practice results

The RTL simulation ran one repeat at 100 MHz per program. Each reported
CRC agrees with Spike and the program's own checks passed. The estimates
scale those ticks by 100/93.023 and compare against the board times
from `practice/README.md`. Clock scaling assumes CPU-bound execution.

| Program | RTL ticks | Estimated ms | Speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,694,701 | 28.968 | 1.943× |
| crc32 | 4,180,503 | 44.941 | 2.716× |
| g723_enc | 237,443 | 2.553 | 3.313× |
| nettle-sha256 | 3,355,011 | 36.066 | 3.752× |
| pm | 109,179,967 | 1173.688 | 3.050× |
| xgboost | 3,763,291 | 40.455 | 1.947× |
| cilksort | 382,838 | 4.116 | 2.381× |
| nw | 176,106 | 1.893 | 4.132× |

Estimated geometric means are 2.703× for six single-threaded programs,
3.136× for two multithreaded programs and 2.805× across all eight.
For comparison, the larger-cache design in checkpoint 01 reached an
estimated 1.667× at 83.333 MHz. On the final RTL, Explore reached
90.909 MHz and ExtraTiming reached 89.888 MHz.

## Verification and limits

`practice/check.py` passed all five checks across two jobs. The final
NetDelay job rebuilt the bitstream from the patch and matched its
configuration to the routed checkpoint. Vivado found no missing clocks
or unconstrained internal endpoints. The I/O delay notices concern
board pins with Prism's supplied false paths.

The simulation job used the identical patch, target and flags. Only the
Vivado strategy differed. The clean run reproduced all eight tick counts.
`make sim configs/quad.toml` passed with zero skips, including UART loading,
peripherals, traps, interrupts, rewritten code, atomics and memory ordering.
PlatformIO built the SDK example. All 268 random programs (seeds 1–48 and
8581–8800, distributed over four harts) matched Spike.

Checkpoint 02 failed the peer-store LR/SC test. Explicitly driving
`peer_write` in `cpu.sv` restored reservation invalidation. All nine
`coherent_atomics` checks passed. I also simplified PWM register decoding
to shorten a peripheral timing path. No board or hidden programs were available.
