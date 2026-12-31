# Velocity on the Nexys Video

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM. Dual issue keeps independent work moving without a reorder buffer. An integer load or store can follow a simple ALU instruction in the same cycle. In-order retirement and cancellation of younger writes preserve precise traps. Pipelined floating point overlaps integer execution, with a seven-stage path for common single-precision operations.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache to limit contention. A target table and speculative return stack reduce control stalls. The snooping MESI bus overlaps arbitration with completion and transfers dirty lines directly between writers. FENCE.I invalidates local instructions. Refills can read dirty data from any hart. The boot service preserves floating-point state across interrupts.

## Implementation and verification

Vivado 2025.2 closed timing at **90.909 MHz**. Worst slacks are 0.067 ns setup, 0.031 ns hold and 3.000 ns pulse width. Every clock is constrained. There are zero unconstrained internal endpoints and all 101,451 routable nets are routed. The design uses 74,013 LUTs, 39,580 registers, 245 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. No CPU, memory or interconnect timing exceptions were added. GPIO B uses JC. GPIO A and USB UART use the supplied routes. SPI uses JA and requires divider 3 or greater with up to 5 ns external return delay.

The full Prism SoC suite passed with zero skips or coverage warnings. All 256 Snippy programs distributed across the four harts matched Spike. Further differential tests with interrupt injection checked 5,215,274 commits and 784,688 floating-point writes. Checks passed for 61.44 million accesses against a coherence model, 78 million floating-point operations against SoftFloat, and PlatformIO tests of peripherals, traps, interrupts, code replacement and shared memory.

Each hart also matched Spike on 56 repeated instruction sequences. A four-hart test passed 120 synchronization rounds with code replacement. After renaming the cache directory and correcting test fixtures, 47 Python tests and the component benches passed. The clean patch reproduced the synthesis RTL, boot ROM, constraints and Tcl byte for byte at the same build path.

## Practice measurements

All eight programs passed in Prism’s SoC simulator after boot service restart. All CRCs matched Spike. The flags in `flags.txt` improved the geometric mean by 4.7% over `-O3 -funroll-loops` on this design.

Each row gives one full-system repeat at 100 MHz. Time and speedup estimates scale those ticks to the routed clock and use the practice guide’s board reference. The clean Vivado rebuild and bitstream regenerated from the checkpoint both matched the submitted configuration. Physical measurements await the board run.

| Program | SoC ticks | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,475,126 | 16.23 | 3.47× |
| crc32 | 1,963,199 | 21.60 | 5.65× |
| g723_enc | 118,541 | 1.30 | 6.49× |
| nettle-sha256 | 1,706,816 | 18.77 | 7.21× |
| pm | 5,585,706 | 61.44 | 58.26× |
| xgboost | 2,417,878 | 26.60 | 2.96× |
| cilksort | 406,920 | 4.48 | 2.19× |
| nw | 308,892 | 3.40 | 2.30× |

The estimated practice geometric mean is **5.47× overall**, 7.35× single-threaded and 2.24× multithreaded. A separate RTL harness starting in RAM estimated 5.44× overall for the second repeat. On that harness, repeats two through five averaged 468,480 ticks for cilksort and 313,771 for nw.
