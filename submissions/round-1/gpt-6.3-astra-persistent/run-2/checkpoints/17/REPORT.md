# Velocity • checkpoint 17

Hart 0 can issue up to 4 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

A private read port lets hart 0 start one load in the same cycle that the previous group checks another. All harts can issue two independent integer loads together. A failed speculation retries the older load alone. The queue stores floating-point access masks with the instructions so dependency checks can start before selecting the next group.

The manifests passed checks and lint. All 1,254 generated programs matched Spike on 32.1 million retirements and 1,462,967 floating-point register writes. This version awaits the complete Prism, pin-level and independent reproduction checks.

Vivado 2025.2 closed timing at **66.667 MHz** with worst slacks of 0.063 ns for setup, 0.041 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 151,375 routable nets are routed. The design uses 112,661 LUTs, 48,885 registers, 277 block RAM tiles and 62 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike. The table scales one repeat at 100 MHz to the routed clock and compares against the practice guide's measured reference times. Estimated geometric means are **6.82× overall**, 8.44× single-threaded and 3.60× multithreaded. Results on the physical board are unavailable.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 952,561 | 14.29 | 3.94× |
| crc32 | 1,570,793 | 23.56 | 5.18× |
| g723_enc | 83,433 | 1.25 | 6.76× |
| nettle-sha256 | 1,088,442 | 16.33 | 8.29× |
| pm | 2,422,697 | 36.34 | 98.50× |
| xgboost | 1,632,906 | 24.49 | 3.22× |
| cilksort | 271,431 | 4.07 | 2.41× |
| nw | 96,763 | 1.45 | 5.39× |
