# Velocity · Nexys Video · checkpoint 24

Hart 0 issues up to four instructions per cycle. Two lanes on each of the other three harts leave room for its additional RAM read port. A tagged predictor steers fetch across cache banks. An ALU result can feed a branch in the same group, and pipelined floating-point arithmetic can start alongside a load. A failed memory speculation triggers a replay. In-order retirement preserves precise traps.

Each hart has a 32 KiB instruction cache and a replica of 128 KiB of shared RAM. Local ports let harts load in parallel. The fabric orders writes and broadcasts each update to all replicas on the same edge. Store queues forward pending bytes. Fences order memory accesses, and AMOs and conditional stores lock the fabric.

Vivado 2025.2 closed timing at **77.982 MHz** with worst slacks of 0.004 ns for setup, 0.005 ns for hold and 3.000 ns for pulse width. Every clock is constrained. Vivado reports zero unconstrained internal endpoints. All 144,946 routable nets are routed. The design uses 106,111 LUTs, 49,159 registers, 284.5 block RAM tiles and 62 DSPs. The build runs physical optimization after routing and searches legal MMCM ratios. It adds no CPU or memory timing exceptions.

## Practice performance

The eight programs matched Spike in full-system RTL simulation. GCC 15.2 used `rv32imafdb_zbkb_zicond_zicsr_zifencei`, `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`.

The table shows measured 100 MHz timer ticks per repeat. I subtracted the first run from the total implied by the rounded 5-run mean, then scaled the mean of runs 2–5 to 77.982 MHz. Speedups use the practice guide’s four-hart Base board times.

| Program | First run | Mean of 5 | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 861,121 | 847,122 | 5.20× |
| crc32 | 1,570,782 | 1,569,079 | 6.07× |
| g723_enc | 82,471 | 77,340 | 8.67× |
| nettle-sha256 | 1,090,680 | 1,086,866 | 9.72× |
| pm | 2,096,935 | 2,048,549 | 137.07× |
| xgboost | 1,503,070 | 1,444,139 | 4.30× |
| cilksort | 281,903 | 233,349 | 3.45× |
| nw | 94,449 | 81,375 | 7.81× |

The estimated geometric mean is **8.98×** for runs 2–5 (10.78× single-threaded, 5.19× multithreaded), 8.31× for the first run and 8.83× across all 5 runs. Board measurements and hidden programs were unavailable.

## Verification

Spike matched 61,782,735 retirements in 3,149 generated programs. The individual core, cache and fabric benches, 28 ordering tests and all eight practice programs passed. The full clean rebuild and broader regression are pending.
