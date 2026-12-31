# Velocity • checkpoint 20

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 uses a dedicated speculative RAM port, a tagged branch predictor and an early direction check in the first lane. Resolving the remaining branches one stage later shortens the path to instruction RAM. Each hart can combine an integer load with another load or a store. If the first access fails validation, both replay before retirement.

Both manifests passed configuration checks and lint. All 809 generated programs matched Spike on 17,368,987 retirements including 817,690 floating-point register writes. The independent rebuild, pin-level tests and full Prism simulation are pending.

Vivado 2025.2 closed timing at **72.727 MHz** with worst slacks of 0.026 ns for setup, 0.013 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 153,789 routable nets are routed. The design uses 114,247 LUTs, 49,303 registers, 279 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike. The table scales one repeat at 100 MHz to the routed clock and compares against the practice guide's measured reference times. Estimated geometric means are **7.50× overall**, 9.36× single-threaded and 3.86× multithreaded. Results on the physical board are unavailable.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 900,363 | 12.38 | 4.55× |
| crc32 | 1,570,953 | 21.60 | 5.65× |
| g723_enc | 82,580 | 1.14 | 7.45× |
| nettle-sha256 | 1,087,903 | 14.96 | 9.05× |
| pm | 2,350,819 | 32.32 | 110.74× |
| xgboost | 1,628,481 | 22.39 | 3.52× |
| cilksort | 281,724 | 3.87 | 2.53× |
| nw | 96,771 | 1.33 | 5.88× |
