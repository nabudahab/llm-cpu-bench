# Velocity · Nexys Video · checkpoint 23

I gave hart 0 four issue lanes for the 20 single-threaded programs. Two lanes on each of the three workers leave room for a dedicated speculative RAM port on hart 0. Tagged branch prediction, integer forwarding within a group and pipelined floating point reduce stalls. A load can issue with a load or store. Conflicting accesses replay before retirement. Instructions retire in order to preserve precise traps.

Each hart has a 32 KiB instruction cache and a replica of 128 KiB of shared RAM. Local ports let harts load in parallel. The fabric orders writes and broadcasts each update to all replicas on the same edge. Store queues forward pending bytes. Fences order memory accesses, and AMOs and conditional stores lock the fabric.

Vivado 2025.2 closed timing at **80.000 MHz** with worst slacks of 0.008 ns for setup, 0.005 ns for hold and 3.000 ns for pulse width. Every clock is constrained. Vivado reports zero unconstrained internal endpoints. All 150,144 routable nets are routed. The design uses 111,491 LUTs, 48,957 registers, 281.5 block RAM tiles and 62 DSPs. The build runs physical optimization after routing and searches legal MMCM ratios. It adds no CPU or memory timing exceptions.

## Practice performance

The eight programs matched Spike in full-system RTL simulation. GCC 15.2 used `rv32imafdb_zbkb_zicond_zicsr_zifencei`, `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`.

The table shows measured 100 MHz timer ticks per repeat. I subtracted the first run from the total implied by the rounded 17-run mean, then scaled the mean of runs 2–17 to 80.000 MHz. Speedups use the practice guide’s four-hart Base board times.

| Program | First run | Mean of 17 | Est. speedup, runs 2–17 |
| --- | ---: | ---: | ---: |
| coremark | 899,804 | 882,505 | 5.11× |
| crc32 | 1,570,953 | 1,568,939 | 6.22× |
| g723_enc | 82,580 | 76,352 | 8.91× |
| nettle-sha256 | 1,087,903 | 1,083,378 | 10.00× |
| pm | 2,350,819 | 2,294,508 | 125.00× |
| xgboost | 1,628,481 | 1,553,240 | 4.07× |
| cilksort | 281,724 | 223,147 | 3.57× |
| nw | 96,771 | 81,422 | 7.78× |

The estimated geometric mean is **8.92×** for runs 2–17 (10.63× single-threaded, 5.27× multithreaded), 8.25× for the first run and 8.87× across all 17 runs. Board measurements and hidden programs were unavailable.

## Verification

A clean checkout with the patch passed all five rehearsal steps, including the Vivado rebuild and bitstream comparison. The SoC suite reported no skips. A PlatformIO test passed at the routed clock ratio using simulated USB-UART upload, both GPIOs, SPI at divider 2, counters, WFI, interrupts, traps, rewritten code, locks and messages. GPIO B uses JC. Three separate system tests require other board configurations.

Spike matched 94,682,553 retirements in 4,268 generated programs with interrupts, 256 Snippy cases, 61 streams per hart and 48 rehearsal cases. The FP units passed 281 million SoftFloat comparisons. Shared-memory tests passed 61.44 million operations and 28 ordering runs.

An optional XSim check for the Base cache found a type-name collision in the shared coherence package. Vivado flags reset and interrupt crossings, cache RAM reset controls and external pin delays. The caches invalidate on reset. SPI return data uses the generated SCK constraint with a 5 ns external allowance.
