# Velocity • second routed checkpoint

Velocity runs four two-wide RV32IMAFDB_Zicond_Zicsr_Zifencei harts at one clock. Each hart has a 32 KiB instruction cache, a 64 KiB write-back data cache and a second read bank for early load forwarding. A snooping MESI fabric connects them to 256 KiB of SRAM. Pairing allows independent memory and integer operations, including a second operation that can fault after a valid first one. The predictor uses a target table, global history and an eight-entry return stack. A pipelined FPU supports fused multiply-add with one rounding step. Integer instructions can execute while FP results are outstanding.

The timing work separated register reads from arithmetic and bypassed pending FP register writes. The boot service saves the FP context across interrupts. Use SPI divider 3 or greater on JA. The board exposes GPIO B on JC alongside GPIO A and the USB UART.

Vivado 2025.2 closed timing at **93.023 MHz** with worst slacks of 0.065 ns for setup, 0.003 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 86,399 routable nets are routed. The design uses 59,878 LUTs, 34,444 registers, 233 block RAM tiles and 52 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. The manifest sets the SPI divider for the JA wiring.

The core, divider, data-cache and interconnect benches passed. A PlatformIO test exercised both GPIOs, UART output, SPI interrupts, timers, traps, patched instructions, locks and floating-point state across interrupts. Its full-system simulation and the interrupt and WFI cases passed. A single-hart trace comparison with Spike passed 192 generated programs, totaling 4,995,815 commits and 840,774 FP writes. An earlier revision passed the complete Prism suite. All eight practice programs returned the Spike checksum with zero failures. The figures use one repeat in full-system simulation at 100 MHz and scale elapsed time to the routed clock. Estimated speedups use the board reference times from the practice guide. The geometric mean is 4.23× overall, 5.66× for one thread and 1.77× for four. This checkpoint has no independent rebuild or physical board result.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,714,079 | 18.43 | 3.05× |
| crc32 | 2,290,070 | 24.62 | 4.96× |
| g723_enc | 168,710 | 1.81 | 4.66× |
| nettle-sha256 | 1,863,008 | 20.03 | 6.76× |
| pm | 12,244,026 | 131.62 | 27.20× |
| xgboost | 2,904,480 | 31.22 | 2.52× |
| cilksort | 492,888 | 5.30 | 1.85× |
| nw | 431,521 | 4.64 | 1.69× |
