# Velocity • checkpoint 15

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 has an additional speculative read port and can schedule two dependent integer pairs in the same group. Every hart can issue two independent integer loads. A failed early read replays the group with the first load alone. A cold store can enter the queue immediately. Avoiding a read before the store helps parallel initialization.

Both manifests passed checks and lint. The clean build and 1,250 generated instruction tests passed, matching Spike on 31.5 million retirements including 496,282 floating-point register writes. The complete Prism, pin-level and independent reproduction checks are pending for this variant.

Vivado 2025.2 closed timing at **66.116 MHz** with worst slacks of 0.011 ns for setup, 0.003 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 154,823 routable nets are routed. The design uses 115,505 LUTs, 49,032 registers, 277 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike. The table scales one repeat at 100 MHz to the routed clock and compares against the practice guide's measured reference times. Estimated geometric means are **6.73× overall**, 8.36× single-threaded and 3.50× multithreaded. Results on the physical board are unavailable.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 952,561 | 14.41 | 3.91× |
| crc32 | 1,570,793 | 23.76 | 5.14× |
| g723_enc | 83,946 | 1.27 | 6.66× |
| nettle-sha256 | 1,088,442 | 16.46 | 8.22× |
| pm | 2,422,697 | 36.64 | 97.69× |
| xgboost | 1,632,906 | 24.70 | 3.19× |
| cilksort | 271,431 | 4.11 | 2.39× |
| nw | 100,823 | 1.52 | 5.13× |
