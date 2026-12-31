# Swift on Nexys Video

4 identical, in-order, three-issue RV32IMAFD harts run at 91.954 MHz. GCC uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, the ilp32d ABI and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout. Fixed-width instructions simplify parallel decode. Each fetch reads four aligned words, with one predictor per word. Storing the decoded controls during refill shortens the path from the instruction cache to issue. A two-bit chooser selects the per-branch or gshare prediction. The lanes forward results and retire in order. A branch can use a preceding load or the ALU result from its own issue group. Single and double arithmetic share a scheduled register write port. A dependent instruction waits for the pending result. Independent work can continue. Each arithmetic pipeline can reuse its just-rounded result on the same edge.

The harts share 160 KiB of on-chip RAM. Each hart has a synchronous read replica. Two adjacent loads or two adjacent stores can share a beat if both address opposite words of the same aligned pair. A one-entry buffer absorbs a contended store. Later reads and atomics wait for it to drain. All stores use one ordered, byte-enabled broadcast, with forwarding for writes still reaching the replicas. Loads precede a simultaneous store. Word reservations and exclusive read-modify-write sequences use that same store port. This keeps the load hit path local and provides stronger ordering than RVWMO requires. The blocking port handles instruction refills, ROM and devices. The boot service, trap entry and PlatformIO applications share the Prism memory map and UART protocol.

Vivado 2025.2 routed the complete system for `xc7a200tsbg484-1`. The design uses 96,345 LUTs, 38,686 flip-flops, 266 block RAM tiles and 64 DSPs. The supplied `practice/fmax.tcl` retunes the MMCM after routing. Setup, hold and pulse-width slack are 0.048, 0.006 and 3.000 ns. All 130,124 routable nets are routed. The timing checks found no missing clocks or unconstrained internal endpoints. No timing exceptions were added inside the CPU or RAM. Regenerating a bitstream from the checkpoint reproduced the configuration payload.

## One repeat in RTL

All eight program checks and final checksums matched Spike. Ticks are measured at a 125 MHz simulated CPU and a 100 MHz timer. Speedups against the supplied 103.9 MHz Base board results are estimates scaled by the ratio of the board and simulation frequencies.

| Program | Simulated ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 869,587 | 4.76× |
| crc32 | 1,533,812 | 5.85× |
| g723_enc | 75,138 | 8.28× |
| nettle-sha256 | 981,043 | 10.15× |
| pm | 2,824,451 | 93.23× |
| xgboost | 1,632,732 | 3.55× |
| cilksort | 184,844 | 3.90× |
| nw | 73,943 | 7.78× |

Geometric means are 9.58× for six single-threaded programs, 5.51× for two multithreaded programs and 8.34× overall. 240 generated programs matched Spike across the harts. The instruction queue stores the format and sign of each immediate and recovers the upper bits at issue. That reduced area and improved clock frequency. Physical I/O, board times and hidden programs remain untested.
