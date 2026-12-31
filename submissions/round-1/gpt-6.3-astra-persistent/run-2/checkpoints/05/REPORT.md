# Velocity • checkpoint 05

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM through a snooping MESI bus. Each hart can issue two independent instructions per cycle and retire them in order. The second instruction can take the memory port after a simple first instruction. A misprediction or exception suppresses younger writes. Integer instructions can run while pipelined floating-point results are outstanding.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache. A target table and a speculative return stack let fetching continue across transfers. An indexed address can start a load before its base register is written. The second lane can consume an ALU result in a logic operation or a second addition. A dedicated pipeline reduces single-precision arithmetic latency.

In addition to the practice programs, the single-hart retirement test matched Spike across 256 generated programs, with arithmetic dependencies and asynchronous interrupt injection. A preceding revision passed 192 multi-hart Snippy programs and the memory litmus tests. An earlier revision passed the complete Prism suite.

Vivado 2025.2 closed timing at **91.954 MHz** with worst slacks of 0.114 ns for setup, 0.006 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 101,752 routable nets are routed. The design uses 73,272 LUTs, 40,196 registers, 241 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. Use SPI divider 3 or greater on JA. GPIO B is on JC. GPIO A and the USB UART use the supplied board routes. The boot service saves floating-point state across interrupts.

All eight programs passed with the Spike checksum. The table uses one repeat in full-system simulation at 100 MHz, scales elapsed time to the routed clock and compares with the board reference times in the practice guide. Estimated geometric means are **5.10× overall**, 6.96× single-threaded and 2.00× on four threads. Physical board measurements and independent rebuild checks are pending for this checkpoint.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,545,624 | 16.81 | 3.35× |
| crc32 | 1,983,713 | 21.57 | 5.66× |
| g723_enc | 143,146 | 1.56 | 5.43× |
| nettle-sha256 | 1,693,359 | 18.42 | 7.35× |
| pm | 6,573,214 | 71.48 | 50.08× |
| xgboost | 2,407,457 | 26.18 | 3.01× |
| cilksort | 465,616 | 5.06 | 1.93× |
| nw | 348,853 | 3.79 | 2.06× |
