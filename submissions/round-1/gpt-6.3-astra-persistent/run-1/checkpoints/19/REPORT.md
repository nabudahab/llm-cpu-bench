# Swift on Nexys Video

4 identical, in-order, three-issue RV32IMAFD harts run at 91.954 MHz. GCC uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, the ilp32d ABI and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout. Fixed-width instructions simplify parallel decode. Each fetch reads four aligned words, with one predictor per word. Storing the decoded controls during refill shortens the path from the instruction cache to issue. A two-bit chooser selects the per-branch or gshare prediction. The lanes forward results and retire in order. A branch can use a preceding load or the ALU result from its own issue group. Single and double arithmetic share a scheduled register write port. A dependent instruction waits for the pending result. Independent work can continue. Each arithmetic pipeline can reuse its just-rounded result on the same edge. Common single-precision results can feed the next arithmetic operation one cycle early. A dependent mask or extension can use the late ALU output and write a separate result. Single-precision addition and subtraction can skip one stage when the shared port is available.

The harts share 160 KiB of on-chip RAM. Each hart has a synchronous read replica. Two adjacent loads or two adjacent stores can share a beat if both address opposite words of the same aligned pair. A one-entry buffer absorbs a contended store. A disjoint load can finish as the buffered store takes its grant. Issue selects the register and forwarding controls before the address adder. All stores use one ordered, byte-enabled broadcast, with forwarding for writes still reaching the replicas. A simultaneous read of the same location sees the old value. Word reservations and exclusive read-modify-write sequences use that same store port. This keeps the load path local while preserving RVWMO order. Each cache fills from its local read port when data accesses leave a slot free. ROM and devices use the blocking port. A second missing beat can start during installation of the first. The boot service, trap entry and PlatformIO applications share the Prism memory map and UART protocol.

Vivado 2025.2 routed the complete system for `xc7a200tsbg484-1`. The design uses 100,143 LUTs, 37,863 flip-flops, 266 block RAM tiles and 64 DSPs. After `practice/fmax.tcl` retunes the output divider, the build also checks nearby feedback multipliers. Setup, hold and pulse-width slack are 0.022, 0.005 and 3.000 ns. All 132,641 routable nets are routed. The timing checks found no missing clocks or unconstrained internal endpoints. No timing exceptions were added inside the CPU or RAM. Regenerating a bitstream from the checkpoint reproduced the configuration payload.

## One repeat in RTL

All eight program checks and final checksums matched Spike. Ticks are measured at a 125 MHz simulated CPU and a 100 MHz timer. Speedups against the supplied 103.9 MHz Base board results are estimates scaled by the ratio of the board and simulation frequencies.

| Program | Simulated ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 859,927 | 4.81× |
| crc32 | 1,272,473 | 7.06× |
| g723_enc | 64,215 | 9.69× |
| nettle-sha256 | 978,301 | 10.18× |
| pm | 2,278,135 | 115.59× |
| xgboost | 1,628,151 | 3.56× |
| cilksort | 170,820 | 4.22× |
| nw | 64,552 | 8.91× |

Geometric means are 10.55× for six single-threaded programs, 6.13× for two multithreaded programs and 9.21× overall. 188 generated programs matched Spike across the harts. This RTL also passed the Swift SoC suite with no skips, 80 million comparisons against SoftFloat, 16.55 million retirement and trap records against Spike, and 38 peer code replacement runs. A separate breakpoint test finds zero in mtval like Prism Base where Spike reports the PC. Prism allows either. The full rebuild check is pending. Physical I/O, board times and hidden programs remain untested.
