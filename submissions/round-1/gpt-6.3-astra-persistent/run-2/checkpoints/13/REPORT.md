# Velocity • checkpoint 13

Hart 0 can issue up to 3 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

The lead hart can overlap an integer or floating-point load with independent floating-point arithmetic. Its input buffer holds ten instructions, so a stalled pair can draw from later fetches once the operands become ready. The workers use smaller predictors and radix-four dividers.

Both manifests passed configuration checks and lint. Differential simulation against Spike covered 997,997 retired instructions in 68 generated programs, including 20 on the worker design. This checkpoint's unrounded single-repeat mean is 6.3771×, close to 6.3761× at checkpoint 12. The independent submission rehearsal and board-level tests for this version remain outstanding.

Vivado 2025.2 closed timing at **80.000 MHz** with worst slacks of 0.088 ns for setup, 0.030 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 143,936 routable nets are routed. The design uses 105,633 LUTs, 49,312 registers, 204 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike. The table scales one repeat at 100 MHz to the routed clock and compares against the practice guide's measured reference times. Estimated geometric means are **6.38× overall**, 8.56× single-threaded and 2.64× multithreaded. Results on the physical board are unavailable.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,175,650 | 14.70 | 3.83× |
| crc32 | 1,751,471 | 21.89 | 5.57× |
| g723_enc | 95,296 | 1.19 | 7.10× |
| nettle-sha256 | 1,292,475 | 16.16 | 8.38× |
| pm | 2,735,313 | 34.19 | 104.69× |
| xgboost | 2,127,424 | 26.59 | 2.96× |
| cilksort | 319,634 | 4.00 | 2.45× |
| nw | 220,923 | 2.76 | 2.83× |
