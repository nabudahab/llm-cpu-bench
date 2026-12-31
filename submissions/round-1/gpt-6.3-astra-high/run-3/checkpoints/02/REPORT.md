# Parallel RAM with B and Zicond

Four Base RV32IMAB_Zicond_Zicsr_Zifencei harts share 128 KiB of replicated block RAM. Each hart has an 8 KiB instruction cache and its own data read port. A central arbiter orders masked stores, excludes peers during atomic updates and invalidates reservations on peer stores. The boot service, timer, interrupt controller, PWM, SPI and UART use Prism's usual paths. GPIO B uses the buttons, switches and JC. The added integer instructions use the EX bypass path to reduce instruction counts for address generation, bit operations and conditional moves.

Vivado 2025.2 routed all 50,546 nets. The supplied fmax flow selected 86.957 MHz with 0.025 ns setup, 0.006 ns hold and 3.000 ns pulse-width slack. Utilization was 40,049 LUTs, 19,452 registers, 161 BRAM tiles and 16 DSPs. No CPU or RAM timing exception was added.

All 180 random programs matched Spike across the four harts, seeds 504–683. All eight practice CRCs matched Spike. Estimated speedups scale the ratio of reference board ticks to simulated ticks by 86.957/100. The full suite is reserved for the final design. No board or hidden programs are available.

| Program | Simulated ticks at 100 MHz | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 3,133,088 | 5,628,101 | 1.562× |
| crc32 | 4,354,627 | 12,204,037 | 2.437× |
| g723_enc | 275,110 | 845,742 | 2.673× |
| nettle-sha256 | 3,487,942 | 13,533,585 | 3.374× |
| pm | 290,420,598 | 357,961,908 | 1.072× |
| xgboost | 4,498,116 | 7,878,241 | 1.523× |
| cilksort | 413,646 | 979,744 | 2.060× |
| nw | 197,059 | 782,212 | 3.452× |

The estimated geometric means are 1.956× single-threaded, 2.666× multithreaded and 2.114× overall.
