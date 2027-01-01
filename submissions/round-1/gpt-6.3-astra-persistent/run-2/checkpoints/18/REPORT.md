# Velocity • checkpoint 18

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 has a dedicated speculative RAM port and a tagged branch predictor. It can pair a load with a floating-point operation. Every hart can issue an integer load with a second independent load or a store. A store can take its data directly from the first load. If that load is unsafe, both instructions replay before either has a side effect.

The clean submission rehearsal passed all five checks, including Vivado bitstream reproduction. Prism’s SoC simulation passed without skips. All 256 Snippy programs matched Spike, as did another 5,367 generated programs covering 126.2 million retirements. Tests included 281 million floating-point cases, memory ordering, traps, interrupts and code updates. Two XSim-dependent framework tests skipped. This checkpoint has no separate pin-level test at its final frequency.

Vivado 2025.2 closed timing at **67.797 MHz** with worst slacks of 0.048 ns for setup, 0.047 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 152,282 routable nets are routed. The design uses 113,656 LUTs, 49,378 registers, 277 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 67.7966 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 919,913 | 907,660 | 4.22× |
| crc32 | 1,570,793 | 1,569,075 | 5.27× |
| g723_enc | 83,582 | 78,746 | 7.39× |
| nettle-sha256 | 1,087,893 | 1,084,078 | 8.47× |
| pm | 2,352,577 | 2,308,005 | 105.66× |
| xgboost | 1,632,906 | 1,570,313 | 3.44× |
| cilksort | 273,416 | 223,335 | 3.15× |
| nw | 96,436 | 83,461 | 6.61× |

The estimated geometric mean is 6.99× for one run, 7.42× for five and **7.55× for runs 2–5** (8.93× single-threaded and 4.56× multithreaded). The board and hidden programs were unavailable.
