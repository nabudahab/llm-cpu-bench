# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **88.889 MHz**. The design uses 86,559 LUTs, 39,977 registers, 277 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.008, 0.005 and 3.000 ns. All 119,423 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. Hart 0 can pair a floating-point load with independent arithmetic in either order. The primary register bank starts at zero. The JALR test that triggered speculative operand assertions in checkpoint 26 passes in Xsim, as does the multihart memory test. This route trades 3.0% of estimated practice speed for a design that passes both simulators.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 88.888889 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,289,171 | 5,628,101 | 4.37× |
| crc32 | 1,593,417 | 12,204,037 | 7.66× |
| g723_enc | 117,526 | 845,742 | 7.20× |
| nettle-sha256 | 1,434,192 | 13,533,585 | 9.44× |
| pm | 2,712,829 | 357,961,908 | 131.95× |
| xgboost | 2,033,545 | 7,878,241 | 3.87× |
| cilksort | 250,255 | 979,744 | 3.91× |
| nw | 88,949 | 782,212 | 8.79× |

Estimated geometric means are **10.252× single-threaded**, **5.868× multithreaded** and **8.917× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 448 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,603,561 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
