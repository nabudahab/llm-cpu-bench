# Velocity • checkpoint 04

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM through a snooping MESI bus. Each hart can issue two independent instructions per cycle and retire them in order. The second instruction can take the memory port after a simple first instruction. A misprediction or exception suppresses younger writes. Integer instructions can run while pipelined floating-point results are outstanding.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache. An early load can follow an indexed address calculation before the base reaches the register file. A comparison with the rows of older stores protects that path. A dedicated single-precision path shortens the latency of fused operations.

A single-hart retirement comparison matched Spike over 384 generated programs, 5,756,497 commits and 752,715 floating-point writes. The preceding revision passed 92 randomized programs across four harts. An earlier revision passed the complete Prism suite.

Vivado 2025.2 closed timing at **93.023 MHz** with worst slacks of 0.020 ns for setup, 0.005 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 94,911 routable nets are routed. The design uses 65,742 LUTs, 37,941 registers, 233 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. Use SPI divider 3 or greater on JA. GPIO B is on JC. GPIO A and the USB UART use the supplied board routes. The boot service saves floating-point state across interrupts.

All eight programs passed with the Spike checksum. The table uses one repeat in full-system simulation at 100 MHz, scales elapsed time to the routed clock and compares with the board reference times in the practice guide. Estimated geometric means are **4.58× overall**, 6.28× single-threaded and 1.78× on four threads. Physical board measurements and independent rebuild checks are pending for this checkpoint.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,606,906 | 17.27 | 3.26× |
| crc32 | 2,290,041 | 24.62 | 4.96× |
| g723_enc | 166,545 | 1.79 | 4.72× |
| nettle-sha256 | 1,828,184 | 19.65 | 6.89× |
| pm | 8,090,962 | 86.98 | 41.16× |
| xgboost | 2,587,733 | 27.82 | 2.83× |
| cilksort | 487,402 | 5.24 | 1.87× |
| nw | 429,455 | 4.62 | 1.69× |
