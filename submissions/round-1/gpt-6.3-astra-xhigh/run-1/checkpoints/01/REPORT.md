# Prism Quad at 83.333 MHz
This design uses four five-stage RV32IMAC Base cores on atomic_snoop.
Each hart has a direct-mapped 4 KiB instruction cache and a two-way
2 KiB MESI data cache. Both keep the original line lengths. Increasing
the number of resident lines reduces refills on the shared bus.
The bimodal predictor has 64 two-bit counters and 128 untagged targets.

## Implementation

The target is the Nexys Video XC7A200T-1. The 100 MHz peripheral domain keeps
the USB UART on J13. GPIO A drives the LEDs and reads the switches, GPIO B
uses JC, and SPI uses JA. The stock boot service loads applications into
128 KiB of shared RAM. All four harts use the same GCC 15.2.0 options
(`-O3` with the ISA and ABI from the target).

Vivado 2025.2 used the Explore strategy in `practice/fmax.tcl` and adjusted
the CPU divider after routing. Resources total 55448 LUTs, 37253 registers, 49 block RAM tiles and 16 DSPs.
The worst setup, hold and pulse width slacks are 0.021, 0.009 and 3.000 ns.
All 76,932 routable nets are routed. The build uses Prism's board
constraints and the supplied reset-release exception in `fmax.tcl`.

## Practice results

One repeat in RTL at the manifest's 100 MHz simulation clock. Each reported
CRC agrees with Spike and the program's own checks passed. The estimates
scale those ticks by 100/83.333 and compare against the board times
from `practice/README.md`. Clock scaling assumes CPU-bound execution.

| Program | RTL ticks | Estimated ms | Speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,743,500 | 32.922 | 1.710× |
| crc32 | 4,355,330 | 52.264 | 2.335× |
| g723_enc | 264,133 | 3.170 | 2.668× |
| nettle-sha256 | 6,289,582 | 75.475 | 1.793× |
| pm | 114,098,876 | 1369.192 | 2.614× |
| xgboost | 6,345,672 | 76.148 | 1.035× |
| cilksort | 786,361 | 9.436 | 1.038× |
| nw | 587,482 | 7.050 | 1.110× |

Estimated geometric means are 1.930× for six single-threaded programs,
1.073× for two multithreaded programs and 1.667× across all eight.

## Verification and limits

This first checkpoint covers implementation and practice measurements.
Full Prism regressions, randomized instruction tests and a clean rebuild
are pending. No board or hidden programs are available here.
