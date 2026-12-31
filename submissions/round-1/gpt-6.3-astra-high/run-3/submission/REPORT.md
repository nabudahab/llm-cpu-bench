# Four-hart Prism with parallel RAM

The Nexys Video system in `configs/bench_system.toml` runs four in-order Base harts with RV32IMAB_Zicond_Zicsr_Zifencei. The SoC is `configs/bench.toml`. GCC 15.2 uses `-O3` throughout. B and Zicond run in EX with ordinary integer forwarding. Word-aligned instructions simplify fetch. Each hart has an 8 KiB direct-mapped instruction cache with 16-byte lines, 128 two-bit direction counters and a 256-entry tagged target buffer. A target miss falls through, removing the immediate adder from fetch.

Every hart has a synchronous read port on the same 128 KiB RAM. Replication uses the board's spare BRAM to serve simultaneous loads without coherence misses. An EX address preview starts the lookup. MEM validates the beat and checks for intervening stores. A failed preview costs one cycle. One rotating grant orders stores, and a byte bypass covers read/write collisions until the replicated copies agree. Reads precede a simultaneous store. Atomic updates hold the grant and exclude peer data accesses. Peer stores invalidate LR reservations. The fabric requires nonallocating data ports, common clocks and on-chip RAM. The standard boot service starts the harts. UART stays on J13, GPIO A uses LEDs and switches, GPIO B uses buttons, switches and JC, and SPI uses JA.

## Implementation and tests

Vivado 2025.2 routed all 54,222 nets on xc7a200tsbg484-1. Prism's fmax flow used Explore at 125 MHz and selected 91.954 MHz for the CPU, with peripherals at 100 MHz. Setup, hold and pulse-width slacks are 0.071, 0.006 and 3.000 ns. There are no unclocked or unconstrained internal endpoints and no added CPU or RAM timing exceptions. Usage is 44,274 LUTs, 21,306 registers, 161 BRAM tiles and 16 DSPs.

All five stages of `practice/check.py` passed from the patched starting commit. Both the rebuild and the routed checkpoint reproduced the submitted configuration. Prism ran the SoC suite with zero skips and zero coverage warnings, including the fabric test for simultaneous reads, masked stores and lock handoff. The decoder test checks ANDN legality against B. The predictor test checks fall-through on a cold tagged miss. The PlatformIO SDK example built. All 168 random programs matched Spike across the four harts (seeds 1–48 and 4500–4619), as did the eight practice CRCs.

The board and 20 hidden programs are unavailable. Vivado lists 15 inputs and 32 outputs with board-level false paths in its I/O delay checks. These use Prism's platform constraints.

## Practice measurements

One RTL repeat at 100 MHz per program. Estimated speedup equals the published reference board ticks divided by simulated ticks, multiplied by 91.954/100. Timer and peripheral latencies may scale differently on the board.

| Program | Simulated ticks at 100 MHz | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,664,688 | 5,628,101 | 1.942× |
| crc32 | 4,006,439 | 12,204,037 | 2.801× |
| g723_enc | 224,854 | 845,742 | 3.459× |
| nettle-sha256 | 3,168,272 | 13,533,585 | 3.928× |
| pm | 280,148,500 | 357,961,908 | 1.175× |
| xgboost | 3,609,018 | 7,878,241 | 2.007× |
| cilksort | 403,354 | 979,744 | 2.234× |
| nw | 179,731 | 782,212 | 4.002× |

The estimated geometric means are 2.363× single-threaded, 2.990× multithreaded and 2.507× overall.

I chose the 8 KiB cache on elapsed time. Halving the cache raised the routed clock to 96.386 MHz but reduced the estimated overall mean to 2.468×. The earlier RV32IMA and RV32IMAB_Zicond versions with a load stall measured 2.014× and 2.114× respectively.
