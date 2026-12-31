# Prism Quad at 93.023 MHz
Four five-stage RV32IMAC Base harts add Zba, Zbb and Zicond.
Shift-adds, rotates, min/max and conditional zeros forward from EX.
CLZ, CTZ and CPOP count bytes in parallel and combine the counts
in MEM. A 4 KiB instruction cache and a 256-entry bimodal predictor
reduce front-end stalls. Fetch falls through on a cold target.

Each hart probes its own synchronous read port during EX. All replicas
receive the same byte-masked write. A round-robin grant orders stores,
and atomic locks exclude peers. Two overlapping writes can follow a RAM
probe before the read completes, so each byte takes the youngest match.
Peer stores cancel overlapping LR reservations. This avoids data cache
misses and coherence traffic at the cost of replicated RAM.

## Implementation

The target is the Nexys Video XC7A200T-1. The 100 MHz peripheral domain keeps
the USB UART on J13. GPIO A drives the LEDs and reads the switches, GPIO B
uses JC, and SPI uses JA. The stock boot service loads applications into
128 KiB of shared RAM. All four harts use the same GCC 15.2.0 options
(`-O3` with the ISA and ABI from the target).

Vivado 2025.2 used the Explore strategy in `practice/fmax.tcl` and adjusted
the CPU divider after routing. Resources total 37523 LUTs, 19757 registers, 161 block RAM tiles and 16 DSPs.
The worst setup, hold and pulse width slacks are 0.091, 0.010 and 3.000 ns.
All 48,490 routable nets are routed. The build uses Prism's board
constraints and the supplied reset-release exception in `fmax.tcl`.

## Practice results

One repeat in RTL at the manifest's 100 MHz simulation clock. Each reported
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

## Verification and limits

The configuration, lint, predictor bench and 160 random programs passed.
**Disqualified.** The full SoC suite failed coherent_atomics. In the Verilator
model the tri0 peer_write net in cache_fabric_if.vh lost its active drive, so
SC could succeed after a peer store. Hardware behavior is unverified.
The clean rebuild was cancelled. No physical board or hidden programs were available.
