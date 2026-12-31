# Velocity · 4 harts at 80 MHz · checkpoint 12

## Design

Most programs run on hart 0, so it gets three issue lanes, a tagged branch predictor, a return stack and a four-cycle path for common fused single-precision operations. The other three harts use two lanes and simpler predictors to leave room for the memory system. All four run the same binary. Independent instructions can proceed during floating-point arithmetic. Instructions retire in order, preserving older results on a fault.

Read bandwidth matters when all four harts run. Each hart has a 32 KiB instruction cache and a local replica of the 128 KiB RAM. The fabric orders writes and distributes each update to all replicas on the same edge. A store queue forwards pending bytes and can accept data from a pending floating-point result. AMOs and conditional stores lock the fabric. Store-to-load fences drain the queue.

## Implementation and tests

Vivado 2025.2 routed all 150,099 routable nets on the XC7A200T-1. The design uses 109,123 LUTs, 54,979 registers, 204 BRAM tiles and 61 DSPs. Physical optimization and a search over MMCM settings yielded worst slacks of 0.000 ns setup, 0.004 ns hold and 3.000 ns pulse width. All clocks are constrained. No internal endpoints are unconstrained. There are no added timing exceptions in the CPU, memory or fabric.

The full practice checker passed. Vivado reproduced the bitstream configuration from the patch on a clean tree and from the submitted DCP. Both manifests passed checks and lint. The Velocity SoC suite passed without skips or coverage warnings. The Duo directed array case passed. All 144 Snippy programs matched Spike, 36 per hart.

In the board model a PlatformIO image loaded through the USB-UART pins at 115200 baud. It verified traps, WFI, floating-point context restoration, both GPIOs and SPI loopback. Timer, software and external interrupts all passed. GPIO B uses JC. SPI uses JA with a minimum divider of 2. The system reset case passed. Three other system cases need different wiring or clocks. The generated wrapper has no dedicated bench.

Two additional cache tests exposed assumptions in `velocity_dcache.sv`. The CPU leaves a probe gap after a held request, and lock arbitration takes at least one cycle. Connecting the cache to a client with consecutive probes after a stall or a fabric with immediate grants can return stale data.

## Practice results

I used `rv32imafdb_zbkb_zicond_zicsr_zifencei` with `ilp32d` and `-O3 -funroll-loops -fno-ipa-cp-clone -fno-tree-loop-distribute-patterns -finline-limit=900`. All eight full-system simulations matched Spike at both repeat counts.

The table gives measured mean timer ticks per run at 100 MHz. I subtracted the single run from the five-run total and scaled the remaining four runs to 80 MHz. Speedups compare these estimates with the practice guide's board times for four Base harts.

| Program | One run | Five-run mean | Est. speedup, runs 2–5 |
| --- | ---: | ---: | ---: |
| coremark | 1,169,660 | 1,153,215 | 3.92× |
| crc32 | 1,751,293 | 1,749,884 | 5.58× |
| g723_enc | 95,037 | 88,732 | 7.76× |
| nettle-sha256 | 1,307,083 | 1,303,280 | 8.31× |
| pm | 2,947,137 | 2,887,187 | 99.70× |
| xgboost | 2,051,111 | 1,994,575 | 3.18× |
| cilksort | 307,797 | 249,688 | 3.33× |
| nw | 220,417 | 114,602 | 7.10× |

The estimated geometric mean is 6.38× for one run, 7.22× for five and **7.55× for runs 2–5** (8.75× single-threaded and 4.86× multithreaded). The board and hidden programs were unavailable.
