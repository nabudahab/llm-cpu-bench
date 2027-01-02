# Velocity · Nexys Video · checkpoint 22

I gave hart 0 four issue lanes for the 20 single-threaded programs. Two lanes on each of the three workers leave room for a dedicated speculative RAM port on hart 0. Tagged branch prediction, integer forwarding within a group and pipelined floating point reduce stalls. A load can issue with a load or store. Conflicting accesses replay before retirement. Instructions retire in order to preserve precise traps.

Each hart has a 32 KiB instruction cache and a replica of 128 KiB of shared RAM. Local ports let harts load in parallel. The fabric orders writes and broadcasts each update to all replicas on the same edge. Store queues forward pending bytes. Fences order memory accesses, and AMOs and conditional stores lock the fabric.

Vivado 2025.2 closed timing at **79.545 MHz** with worst slacks of 0.001 ns for setup, 0.005 ns for hold and 3.000 ns for pulse width. Every clock is constrained. Vivado reports zero unconstrained internal endpoints. All 150,129 routable nets are routed. The design uses 111,475 LUTs, 48,957 registers, 281.5 block RAM tiles and 62 DSPs. The build runs physical optimization after routing and searches legal MMCM ratios. It adds no CPU or memory timing exceptions.

## Practice performance

The eight programs matched Spike in full-system RTL simulation. GCC 15.2 used `rv32imafdb_zbkb_zicond_zicsr_zifencei`, `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`.

The table shows measured 100 MHz timer ticks per repeat. I subtracted the first run from the total implied by the rounded 5-run mean, then scaled the mean of runs 2–5 to 79.545 MHz. Speedups use the practice guide’s four-hart Base board times.

| Program | First run | Mean of 5 | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 899,804 | 886,168 | 5.07× |
| crc32 | 1,570,953 | 1,569,243 | 6.19× |
| g723_enc | 82,580 | 77,465 | 8.83× |
| nettle-sha256 | 1,087,903 | 1,084,063 | 9.94× |
| pm | 2,350,819 | 2,303,058 | 124.28× |
| xgboost | 1,628,481 | 1,567,641 | 4.04× |
| cilksort | 281,724 | 232,384 | 3.54× |
| nw | 96,771 | 83,715 | 7.73× |

The estimated geometric mean is **8.86×** for runs 2–5 (10.55× single-threaded, 5.23× multithreaded), 8.21× for the first run and 8.71× across all 5 runs. Board measurements and hidden programs were unavailable.

## Verification

The clean rehearsal passed all five checks. Both the source rebuild and the routed checkpoint reproduced the submitted FPGA configuration bit for bit. All 48 random cases passed, and the SoC suite had no skips. A PlatformIO app passed simulated 115200-baud USB-UART upload, GPIO A and B, SPI, traps, interrupts, counters, code replacement and multicore tests at the routed clock ratio.

Spike matched 94,682,553 retirements in 4,268 generated programs with interrupts, 256 Snippy cases and 61 streams per hart. The FP units passed 281 million SoftFloat comparisons. Memory tests passed 61.44 million operations and 28 ordering runs. Two optional XSim checks and three system cases with incompatible fixtures were skipped.
