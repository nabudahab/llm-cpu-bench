# Velocity • checkpoint 20

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 uses a dedicated speculative RAM port, a tagged branch predictor and an early direction check in the first lane. Resolving the remaining branches one stage later shortens the path to instruction RAM. Each hart can combine an integer load with another load or a store. If the first access fails validation, both replay before retirement.

A clean rebuild reproduced the bitstream. The checkpoint, Prism suite and 48 random programs passed the submission checks. Further tests matched Spike on 94,631,232 retirements in 4,268 programs, plus 256 Snippy cases and 61 instruction streams per hart. Both FP units passed 281 million SoftFloat comparisons in total. Pin simulation passed upload, GPIO, SPI and reset.

Vivado 2025.2 closed timing at **72.727 MHz** with worst slacks of 0.026 ns for setup, 0.013 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 153,789 routable nets are routed. The design uses 114,247 LUTs, 49,303 registers, 279 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 72.7273 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 900,363 | 886,521 | 4.64× |
| crc32 | 1,570,953 | 1,569,243 | 5.66× |
| g723_enc | 82,580 | 77,465 | 8.07× |
| nettle-sha256 | 1,087,903 | 1,084,063 | 9.09× |
| pm | 2,350,819 | 2,303,058 | 113.63× |
| xgboost | 1,628,481 | 1,567,641 | 3.69× |
| cilksort | 281,724 | 232,384 | 3.24× |
| nw | 96,771 | 83,715 | 7.07× |

The estimated geometric mean is 7.50× for one run, 7.97× for five and **8.10× for runs 2–5** (9.65× single-threaded and 4.79× multithreaded). The board and hidden programs were unavailable.
