# Velocity • checkpoint 19

Hart 0 can issue up to 3 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

The lead hart can overlap a load with independent floating-point arithmetic. Its ten-entry input queue can keep filling during operand stalls. The workers use smaller predictors and radix-four dividers. This configuration trades some issue width for higher frequency. It performs especially well when the program repeats with warm caches.

A clean rebuild reproduced the bitstream. Vivado, all eight practice programs and Prism’s SoC suite passed the submission checks. Separate simulation matched Spike on 30,930,150 retirements in 1,520 programs and passed 256 Snippy cases. Pin simulation at 115200 baud passed upload, both GPIOs, SPI and reset. Three optional system cases need different routes or clocks.

Vivado 2025.2 closed timing at **83.810 MHz** with worst slacks of 0.000 ns for setup, 0.010 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 143,958 routable nets are routed. The design uses 105,660 LUTs, 49,312 registers, 204 block RAM tiles and 62 DSPs.

The build tries physical optimization after routing and searches legal MMCM ratios. It checks setup and hold with the chosen clock. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 83.8095 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 1,175,650 | 1,155,785 | 4.10× |
| crc32 | 1,751,471 | 1,750,057 | 5.85× |
| g723_enc | 95,296 | 88,919 | 8.12× |
| nettle-sha256 | 1,292,475 | 1,288,676 | 8.81× |
| pm | 2,735,313 | 2,675,933 | 112.74× |
| xgboost | 2,127,424 | 2,062,754 | 3.23× |
| cilksort | 319,634 | 262,692 | 3.30× |
| nw | 220,923 | 115,127 | 7.39× |

The estimated geometric mean is 6.68× for one run, 7.56× for five and **7.90× for runs 2–5** (9.24× single-threaded and 4.94× multithreaded). The board and hidden programs were unavailable.
