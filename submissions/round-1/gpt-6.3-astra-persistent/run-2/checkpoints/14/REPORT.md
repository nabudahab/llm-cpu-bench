# Velocity • checkpoint 14

Hart 0 can issue up to 3 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Most workloads run on hart 0. It gets a tagged branch predictor and can start a floating-point operation with an independent load. Storing decoded controls with each instruction reduces work between fetch and issue.

Prism simulation passed without skips or coverage warnings. Spike matched 256 Snippy programs and 1,520 custom tests covering 30.9 million retirements. The model at the routed clock passed UART upload of a PlatformIO image, GPIO, SPI loopback, interrupts, traps and rewritten code. The clean rehearsal passed all five checks, including another 48 random programs and reproducing the FPGA configuration from source and from the routed checkpoint.

Vivado 2025.2 closed timing at **80.531 MHz** with worst slacks of 0.001 ns for setup, 0.050 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 139,543 routable nets are routed. The design uses 102,291 LUTs, 47,689 registers, 244 block RAM tiles and 62 DSPs.

The build tries physical optimization after routing and searches legal MMCM ratios. It checks setup and hold with the chosen clock. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 80.531 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 1,152,285 | 1,135,871 | 4.00× |
| crc32 | 1,751,288 | 1,749,882 | 5.62× |
| g723_enc | 93,424 | 87,047 | 7.97× |
| nettle-sha256 | 1,292,434 | 1,288,660 | 8.46× |
| pm | 2,722,528 | 2,662,467 | 108.89× |
| xgboost | 2,036,251 | 1,978,416 | 3.23× |
| cilksort | 304,828 | 247,705 | 3.38× |
| nw | 220,386 | 114,510 | 7.15× |

The estimated geometric mean is 6.53× for one run, 7.40× for five and **7.74× for runs 2–5** (9.01× single-threaded and 4.92× multithreaded). The board and hidden programs were unavailable.
