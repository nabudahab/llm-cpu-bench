# Velocity • checkpoint 06

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM through a snooping MESI bus. Each hart can issue two independent instructions per cycle and retire them in order. The second instruction can take the memory port after a simple first instruction. A misprediction or exception suppresses younger writes. Integer instructions can run while pipelined floating-point results are outstanding.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache. A target table and a speculative return stack reduce control stalls. A bus grant can overlap the preceding transfer's completion. A dirty owner can supply a new writer directly. A dedicated single-precision pipeline shortens dependent arithmetic chains.

The full Prism SoC suite passed with zero skips and zero coverage warnings. The design matched Spike on 256 Snippy programs distributed across all four harts. An additional 224 programs with injected interrupts matched over 5,215,274 commits and 784,688 floating-point writes. Tests passed for 61.44 million data accesses against an independent coherence model, 78 million floating-point operations against SoftFloat, and PlatformIO applications exercising peripherals, traps, interrupts, code replacement and shared memory.

Vivado 2025.2 closed timing at **90.909 MHz** with worst slacks of 0.067 ns for setup, 0.031 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 101,451 routable nets are routed. The design uses 74,013 LUTs, 39,580 registers, 245 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. Use SPI divider 3 or greater on JA. GPIO B is on JC. GPIO A and the USB UART use the supplied board routes. The boot service saves floating-point state across interrupts.

All eight programs passed with the Spike checksum. The table uses one repeat in full-system simulation at 100 MHz, scales elapsed time to the routed clock and compares with the board reference times in the practice guide. Estimated geometric means are **5.22× overall**, 7.02× single-threaded and 2.15× on four threads. Physical board measurements and independent rebuild checks are pending for this checkpoint.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,536,023 | 16.90 | 3.33× |
| crc32 | 1,983,510 | 21.82 | 5.59× |
| g723_enc | 144,571 | 1.59 | 5.32× |
| nettle-sha256 | 1,766,116 | 19.43 | 6.97× |
| pm | 5,603,128 | 61.63 | 58.08× |
| xgboost | 2,402,488 | 26.43 | 2.98× |
| cilksort | 430,936 | 4.74 | 2.07× |
| nw | 318,185 | 3.50 | 2.23× |
