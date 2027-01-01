# Swift on Nexys Video

4 identical, in-order, three-issue RV32IMAFD harts run at 90.141 MHz. GCC uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, the ilp32d ABI and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout. Fixed-width instructions simplify parallel decode. Each fetch reads four aligned words, with one predictor per word. Storing the decoded controls during refill shortens the path from the instruction cache to issue. A two-bit chooser selects the per-branch or gshare prediction. The lanes forward results and retire in order. A branch can use a preceding load or the ALU result from its own issue group. Single and double arithmetic share a scheduled register write port. A dependent instruction waits for the pending result. Independent work can continue. Each arithmetic pipeline can reuse its just-rounded result on the same edge. Common single-precision results can feed the next arithmetic operation one cycle early. A dependent mask or extension can use the late ALU output and write a separate result.

The harts share 160 KiB of on-chip RAM. Each hart has a synchronous read replica. Two adjacent loads or two adjacent stores can share a beat if both address opposite words of the same aligned pair. A one-entry buffer absorbs a contended store. A disjoint load can finish as the buffered store takes its grant. All stores use one ordered, byte-enabled broadcast, with forwarding for writes still reaching the replicas. A simultaneous read of the same location sees the old value. Word reservations and exclusive read-modify-write sequences use that same store port. This keeps the load path local while preserving RVWMO order. The blocking port handles instruction refills, ROM and devices. The boot service, trap entry and PlatformIO applications share the Prism memory map and UART protocol.

Vivado 2025.2 routed the complete system for `xc7a200tsbg484-1`. The design uses 103,362 LUTs, 39,317 flip-flops, 266 block RAM tiles and 64 DSPs. After `practice/fmax.tcl` retunes the output divider, the build also checks nearby feedback multipliers. Setup, hold and pulse-width slack are 0.001, 0.004 and 3.000 ns. All 137,132 routable nets are routed. The timing checks found no missing clocks or unconstrained internal endpoints. No timing exceptions were added inside the CPU or RAM. Regenerating a bitstream from the checkpoint reproduced the configuration payload.

## One repeat in RTL

All eight program checks and final checksums matched Spike. Ticks are measured at a 125 MHz simulated CPU and a 100 MHz timer. Speedups against the supplied 103.9 MHz Base board results are estimates scaled by the ratio of the board and simulation frequencies.

| Program | Simulated ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 865,570 | 4.69× |
| crc32 | 1,307,519 | 6.73× |
| g723_enc | 65,990 | 9.24× |
| nettle-sha256 | 981,043 | 9.95× |
| pm | 2,487,696 | 103.77× |
| xgboost | 1,632,732 | 3.48× |
| cilksort | 178,264 | 3.96× |
| nw | 68,235 | 8.27× |

Geometric means are 10.08× for six single-threaded programs, 5.72× for two multithreaded programs and 8.75× overall. 264 generated programs matched Spike across the harts. Prism ran with zero skips. Additional tests covered self-modifying code, trap entry, integer dependencies, shared RAM and PlatformIO peripheral access. The Python test suite reported 922 tests, with two Xsim-dependent skips. Physical I/O, board times and hidden programs remain untested.
