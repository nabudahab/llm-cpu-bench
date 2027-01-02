# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **94.118 MHz**. The design uses 84,056 LUTs, 39,047 registers, 277 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.014, 0.005 and 3.000 ns. All 116,576 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. The primary integer register bank starts at zero. The execution stage reads floating-point registers and the memory stage forwards pending results. The fast unit handles common binary64 fused operations in three cycles. Prioritizing routing speed over extra operand bypasses improved the estimated practice mean by 5.9% over checkpoint 27.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 94.117647 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,217,665 | 5,628,101 | 4.62× |
| crc32 | 1,505,035 | 12,204,037 | 8.11× |
| g723_enc | 111,007 | 845,742 | 7.62× |
| nettle-sha256 | 1,354,642 | 13,533,585 | 9.99× |
| pm | 2,562,358 | 357,961,908 | 139.70× |
| xgboost | 1,920,751 | 7,878,241 | 4.10× |
| cilksort | 235,120 | 979,744 | 4.17× |
| nw | 84,016 | 782,212 | 9.31× |

Estimated geometric means are **10.854× single-threaded**, **6.229× multithreaded** and **9.447× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 512 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,609,932 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
