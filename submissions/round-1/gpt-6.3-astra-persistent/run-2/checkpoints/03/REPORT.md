# Velocity • checkpoint 03

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM through a snooping MESI bus. Each hart can issue two independent instructions per cycle and retire them in order. The second instruction can take the memory port after a simple first instruction. A misprediction or exception suppresses younger writes. Integer instructions can run while pipelined floating-point results are outstanding.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache. A dedicated path shortens single-precision fused operations. The interlock releases destinations as operands become available for forwarding. This reduced pm from 12.24 million to 8.38 million ticks in the simulator.

All 92 randomized programs matched Spike across four harts. A separate single-hart trace comparison passed 148 programs, 3,847,840 commits and 648,893 floating-point writes. The core bench passed. The complete Prism suite passed on an earlier revision.

Vivado 2025.2 closed timing at **94.118 MHz** with worst slacks of 0.060 ns for setup, 0.049 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 94,072 routable nets are routed. The design uses 65,059 LUTs, 37,635 registers, 233 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. Use SPI divider 3 or greater on JA. GPIO B is on JC. GPIO A and the USB UART use the supplied board routes. The boot service saves floating-point state across interrupts.

All eight programs passed with the Spike checksum. The table uses one repeat in full-system simulation at 100 MHz, scales elapsed time to the routed clock and compares with the board reference times in the practice guide. Estimated geometric means are **4.49× overall**, 6.10× single-threaded and 1.79× on four threads. Physical board measurements and independent rebuild checks are pending for this checkpoint.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,714,079 | 18.21 | 3.09× |
| crc32 | 2,290,070 | 24.33 | 5.02× |
| g723_enc | 168,710 | 1.79 | 4.72× |
| nettle-sha256 | 1,863,008 | 19.79 | 6.84× |
| pm | 8,379,874 | 89.04 | 40.20× |
| xgboost | 2,904,480 | 30.86 | 2.55× |
| cilksort | 492,888 | 5.24 | 1.87× |
| nw | 431,521 | 4.58 | 1.71× |
