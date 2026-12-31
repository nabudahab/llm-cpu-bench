# Parallel RAM, first route

Four Base RV32IMA harts share 128 KiB of masked, replicated block RAM on a Nexys Video. Each hart has an 8 KiB instruction cache. Data loads take a dedicated port and the fabric arbitrates stores and atomic locks centrally. This trades RAM replication for concurrent reads without coherence misses. The standard Prism boot service, timer, interrupt controller, UART, SPI and GPIO are present, with a second GPIO bank on the buttons, switches and JC.

Vivado 2025.2 routed 46,821 of 46,821 nets. The supplied fmax flow selected 88.889 MHz with 0.104 ns setup, 0.004 ns hold and 3.000 ns pulse-width slack. The design uses 36,463 LUTs, 19,454 registers, 161 BRAM tiles and 16 DSPs. The slowest CPU path runs from PC through instruction lookup to PC. No CPU or RAM timing exception was added.

The full Prism SoC suite passed with zero skips. It reported a coverage warning for the fabric, covered here through integration tests. All eight GCC -O3 practice programs passed in RTL with matching Spike CRCs. Estimated speedup is the published board time divided by simulated time, scaled by 88.889/100. Board and hidden-program results are unavailable.

| Program | Simulated ticks at 100 MHz | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 3,151,614 | 5,628,101 | 1.587× |
| crc32 | 4,702,778 | 12,204,037 | 2.307× |
| g723_enc | 288,012 | 845,742 | 2.610× |
| nettle-sha256 | 4,916,173 | 13,533,585 | 2.447× |
| pm | 288,045,471 | 357,961,908 | 1.105× |
| xgboost | 4,681,414 | 7,878,241 | 1.496× |
| cilksort | 422,166 | 979,744 | 2.063× |
| nw | 205,111 | 782,212 | 3.390× |

The estimated geometric means are 1.839× single-threaded, 2.644× multithreaded and 2.014× overall.
