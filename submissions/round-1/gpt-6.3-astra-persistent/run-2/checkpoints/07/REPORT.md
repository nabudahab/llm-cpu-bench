# Velocity on the Nexys Video

Four in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of block RAM. Each hart issues up to two instructions per cycle and retires them in order. Either slot can use the memory port when its partner is a simple instruction. A misprediction or fault suppresses younger writes. Pipelined floating point runs concurrently with integer instructions. A shorter path handles single-precision operations.

Each hart has a 32 KiB instruction cache and a 64 KiB write-back data cache. A target table and a speculative return stack reduce control stalls. A snooping MESI bus overlaps arbitration with completion. A dirty owner can supply a new writer directly. FENCE.I invalidates local instructions. Refills can read dirty data from any hart. The boot service preserves floating-point state across interrupts.

## Implementation and verification

Vivado 2025.2 closed timing at **90.909 MHz**. Worst slacks are 0.067 ns setup, 0.031 ns hold and 3.000 ns pulse width. Every clock is constrained. There are zero unconstrained internal endpoints and all 101,451 routable nets are routed. The design uses 74,013 LUTs, 39,580 registers, 245 block RAM tiles and 60 DSPs.

The supplied clock search sets the MMCM divider after routing. No CPU, memory or interconnect timing exceptions were added. GPIO B is on JC. GPIO A and USB UART use the supplied routes. SPI uses JA and requires divider 3 or greater with up to 5 ns external return delay.

The full Prism SoC suite passed with zero skips or coverage warnings. All 256 Snippy programs distributed across the four harts matched Spike. Further differential tests with interrupt injection checked 5,215,274 commits and 784,688 floating-point writes. Checks passed for 61.44 million accesses against a coherence model, 78 million floating-point operations against SoftFloat, and PlatformIO tests of peripherals, traps, interrupts, code replacement and shared memory.

The 47 targeted Python tests passed after a cache directory rename and fixture corrections. Applying the patch at the same path reproduced the routed build’s synthesis RTL, boot ROM, constraints and Tcl byte for byte.

## Practice measurements

All eight full-system simulations passed with `-O3 -funroll-loops`. The submitted flags also disable IPA constant-propagation cloning and loop pattern distribution. They improved the geometric mean 3.2% in a separate RTL harness. Both flag sets matched Spike.

The table uses the submitted flags. The harness starts in RAM with one or four cores and models the timer and UART. It omits the boot service and peripheral clock crossings. Repeat two is the increase in ticks from one to two repeats. Estimated speedups use the routed clock and the practice guide’s board reference. Full-system simulation with the submitted flags, a second Vivado build and physical board results remain unverified.

| Program | First ticks | Second ticks | First speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,514,775 | 1,491,672 | 3.38× |
| crc32 | 1,963,175 | 1,961,605 | 5.65× |
| g723_enc | 130,504 | 122,545 | 5.89× |
| nettle-sha256 | 1,706,765 | 1,702,543 | 7.21× |
| pm | 5,599,183 | 5,528,349 | 58.12× |
| xgboost | 2,417,662 | 2,367,596 | 2.96× |
| cilksort | 389,207 | 427,411 | 2.29× |
| nw | 308,603 | 313,834 | 2.30× |

The first repeat estimates **5.41× overall**, 7.20× single-threaded and 2.30× multithreaded. The second estimates **5.42× overall**, 7.34× single-threaded and 2.17× multithreaded.
