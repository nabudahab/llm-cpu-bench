# Velocity • checkpoint 21

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 uses a dedicated speculative RAM port, a tagged branch predictor and an early direction check in the first lane. Resolving the remaining branches one stage later shortens the path to instruction RAM. Each hart can combine an integer load with another load or a store. If the first access fails validation, both replay before retirement.

The clean rehearsal reproduced the configuration bit for bit from both the source and the routed checkpoint. Prism’s SoC suite passed without skips, as did 48 random cases. Additional runs matched Spike on 94,631,232 retirements in 4,268 programs, 256 Snippy cases and 61 instruction streams per hart. Both FP designs passed 281 million SoftFloat comparisons in total. All 24 memory-ordering runs passed. A PlatformIO application passed simulated 115200-baud upload, GPIO, SPI, traps, interrupts, counters, code replacement and multicore checks at the routed clock ratio.

Vivado 2025.2 closed timing at **76.471 MHz** with worst slacks of 0.001 ns for setup, 0.013 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 153,816 routable nets are routed. The design uses 114,278 LUTs, 49,303 registers, 279 block RAM tiles and 62 DSPs.

The build tries physical optimization after routing and searches legal MMCM ratios. It checks setup and hold with the chosen clock. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 76.4706 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 900,363 | 886,521 | 4.87× |
| crc32 | 1,570,953 | 1,569,243 | 5.95× |
| g723_enc | 82,580 | 77,465 | 8.49× |
| nettle-sha256 | 1,087,903 | 1,084,063 | 9.56× |
| pm | 2,350,819 | 2,303,058 | 119.48× |
| xgboost | 1,628,481 | 1,567,641 | 3.88× |
| cilksort | 281,724 | 232,384 | 3.40× |
| nw | 96,771 | 83,715 | 7.44× |

The estimated geometric mean is 7.89× for one run, 8.38× for five and **8.51× for runs 2–5** (10.15× single-threaded and 5.03× multithreaded). The board and hidden programs were unavailable.
