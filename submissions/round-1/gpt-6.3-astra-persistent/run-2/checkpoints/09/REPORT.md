# Velocity • checkpoint 09

Hart 0 can issue up to 3 instructions per cycle. The other 3 harts can issue up to 2 each. The in-order pipeline can combine dependent integer operations and run independent instructions during floating-point arithmetic. Each group retires in program order, preserving the effects of older instructions on a fault.

Each hart has a 32 KiB instruction cache and a private data port to a replica of the 128 KiB shared RAM. The fabric orders writes and updates all replicas on the same edge. The local store queue forwards pending bytes to loads. AMOs and conditional stores lock the fabric. Store-to-load fences wait for older writes.

Hart 0 uses speculative loads, a tagged branch predictor and a return stack. The workers use simpler predictors to save area. A four-cycle path for common single-precision fused operations reduces dependency stalls. Ordinary aligned word stores to opposite halves of a beat can issue together. Loads check pending writes before using a speculative result.

Both manifests passed configuration checks and lint. Directed differential tests exercised indexed addressing, store merging and traps with asynchronous interrupt injection. The full SoC suite and independent bitstream rebuild have not been repeated on this intermediate checkpoint.

The shared address bench now checks the configured write latency, one edge for posted RAM and three for blocking RAM. This bench and its guide changed after routing. Two isolated cache tests found boundary cases that this CPU and fabric avoid. The cache expects a gap after a held request and a cycle of lock arbitration. Later versions test consecutive probes and immediate lock grants.

Vivado 2025.2 closed timing at **76.190 MHz** with worst slacks of 0.099 ns for setup, 0.004 ns for hold and 3.000 ns for pulse width. Every clock is constrained and no internal endpoints are unconstrained. All 150,077 routable nets are routed. The design uses 109,099 LUTs, 54,979 registers, 204 block RAM tiles and 61 DSPs.

The supplied clock search sets the MMCM divider after routing. The CPU, memory and interconnect have no added timing exceptions. GPIO B uses JC, SPI uses JA at divider 2 or more, and GPIO A and USB-UART use the supplied routes. The boot service saves floating-point state across interrupts.

The clean build used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns`. All eight full-system simulations matched Spike. The table scales one repeat at 100 MHz to the routed clock and compares against the practice guide's measured reference times. Estimated geometric means are **5.93× overall**, 7.79× single-threaded and 2.62× multithreaded. Results on the physical board are unavailable.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,242,901 | 16.31 | 3.45× |
| crc32 | 1,751,293 | 22.99 | 5.31× |
| g723_enc | 112,335 | 1.47 | 5.74× |
| nettle-sha256 | 1,307,083 | 17.16 | 7.89× |
| pm | 2,953,680 | 38.77 | 92.34× |
| xgboost | 2,051,111 | 26.92 | 2.93× |
| cilksort | 294,613 | 3.87 | 2.53× |
| nw | 220,736 | 2.90 | 2.70× |
