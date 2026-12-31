# Swift on Nexys Video

4 identical, in-order, three-issue RV32IMAFD harts run at 88.889 MHz. GCC uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, the ilp32d ABI and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout. Fixed-width instructions simplify parallel decode. Each fetch reads four aligned words, with one predictor per word. Storing the decoded controls during refill shortens the path from the instruction cache to issue. A two-bit chooser selects the per-branch or gshare prediction. The lanes forward results and retire in order. A branch can use a preceding load or the ALU result from its own issue group. Single and double arithmetic share a scheduled register write port. A dependent instruction waits for the pending result. Independent work can continue. Each arithmetic pipeline can reuse its just-rounded result on the same edge.

The harts share 160 KiB of on-chip RAM. Each hart has a synchronous read replica. Two adjacent loads or two adjacent stores can share a beat if both address opposite words of the same aligned pair. A one-entry buffer absorbs a contended store. Later reads and atomics wait for it to drain. All stores use one ordered, byte-enabled broadcast, with forwarding for writes still reaching the replicas. Loads precede a simultaneous store. Word reservations and exclusive read-modify-write sequences use that same store port. This keeps the load hit path local and provides stronger ordering than RVWMO requires. The blocking port handles instruction refills, ROM and devices. The boot service, trap entry and PlatformIO applications share the Prism memory map and UART protocol.

Vivado 2025.2 routed the complete system for `xc7a200tsbg484-1`. The design uses 103,465 LUTs, 38,869 flip-flops, 266 block RAM tiles and 64 DSPs. Soft placement regions keep each tile near one quadrant of the device. The supplied `practice/fmax.tcl` retunes the MMCM after routing. Setup, hold and pulse-width slack are 0.042, 0.006 and 3.000 ns. All 136,243 routable nets are routed. The timing checks found no missing clocks or unconstrained internal endpoints. No timing exceptions were added inside the CPU or RAM. Regenerating a bitstream from the checkpoint reproduced the configuration payload.

## One repeat in RTL

All eight program checks and final checksums matched Spike. Ticks are measured at a 125 MHz simulated CPU and a 100 MHz timer. Speedups against the supplied 103.9 MHz Base board results are estimates scaled by the ratio of the board and simulation frequencies.

| Program | Simulated ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 869,637 | 4.60× |
| crc32 | 2,108,791 | 4.12× |
| g723_enc | 75,136 | 8.00× |
| nettle-sha256 | 981,040 | 9.81× |
| pm | 2,839,784 | 89.64× |
| xgboost | 1,632,732 | 3.43× |
| cilksort | 184,848 | 3.77× |
| nw | 73,984 | 7.52× |

Geometric means are 8.78× for six single-threaded programs, 5.32× for two multithreaded programs and 7.75× overall. 76 generated programs matched Spike across the harts. The address test allows the registered request edge on the installed peripheral bus. Physical I/O, board times and hidden programs remain untested.
