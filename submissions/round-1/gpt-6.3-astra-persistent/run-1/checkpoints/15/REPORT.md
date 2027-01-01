# Swift on Nexys Video

4 identical, in-order, three-issue RV32IMAFD harts run at 90.909 MHz. GCC uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, the ilp32d ABI and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout. Fixed-width instructions simplify parallel decode. Each fetch reads four aligned words, with one predictor per word. Storing the decoded controls during refill shortens the path from the instruction cache to issue. A two-bit chooser selects the per-branch or gshare prediction. The lanes forward results and retire in order. A branch can use a preceding load or the ALU result from its own issue group. Single and double arithmetic share a scheduled register write port. A dependent instruction waits for the pending result. Independent work can continue. Each arithmetic pipeline can reuse its just-rounded result on the same edge. Common single-precision results can feed the next arithmetic operation one cycle early. A dependent mask or extension can use the late ALU output and write a separate result. Single-precision addition and subtraction can skip one stage when the shared port is available.

The harts share 160 KiB of on-chip RAM. Each hart has a synchronous read replica. Two adjacent loads or two adjacent stores can share a beat if both address opposite words of the same aligned pair. A one-entry buffer absorbs a contended store. A disjoint load can finish as the buffered store takes its grant. All stores use one ordered, byte-enabled broadcast, with forwarding for writes still reaching the replicas. A simultaneous read of the same location sees the old value. Word reservations and exclusive read-modify-write sequences use that same store port. This keeps the load path local while preserving RVWMO order. Each cache fills from its local read port when data accesses leave a slot free. ROM and devices use the blocking port. A second missing beat can start during installation of the first. The boot service, trap entry and PlatformIO applications share the Prism memory map and UART protocol.

Vivado 2025.2 routed the complete system for `xc7a200tsbg484-1`. The design uses 99,887 LUTs, 37,620 flip-flops, 226 block RAM tiles and 64 DSPs. After `practice/fmax.tcl` retunes the output divider, the build also checks nearby feedback multipliers. Setup, hold and pulse-width slack are 0.015, 0.047 and 3.000 ns. All 131,638 routable nets are routed. The timing checks found no missing clocks or unconstrained internal endpoints. No timing exceptions were added inside the CPU or RAM. Regenerating a bitstream from the checkpoint reproduced the configuration payload.

## One repeat in RTL

All eight program checks and final checksums matched Spike. Ticks are measured at a 125 MHz simulated CPU and a 100 MHz timer. Speedups against the supplied 103.9 MHz Base board results are estimates scaled by the ratio of the board and simulation frequencies.

| Program | Simulated ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 859,927 | 4.76× |
| crc32 | 1,272,473 | 6.98× |
| g723_enc | 64,215 | 9.58× |
| nettle-sha256 | 978,301 | 10.06× |
| pm | 2,278,135 | 114.28× |
| xgboost | 1,628,151 | 3.52× |
| cilksort | 170,820 | 4.17× |
| nw | 64,552 | 8.81× |

Geometric means are 10.43× for six single-threaded programs, 6.06× for two multithreaded programs and 9.11× overall. 351 generated programs matched Spike across the harts. The CPU keeps an atomic retry address stable and chooses the retiring control transfer before the paired memory replay check. Prism ran with zero skips. Additional tests checked 40 paired access and branch programs against Spike and exercised UART upload, SPI, both GPIOs and interrupts. Physical I/O, board times and hidden programs remain untested.
