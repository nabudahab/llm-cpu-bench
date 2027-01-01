# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **89.720 MHz**. The design uses 82,035 LUTs, 38,189 registers, 277 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.011, 0.008 and 3.000 ns. All 114,227 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. A three-cycle path for common double-precision fused operations and a radix-16 divider speed up floating-point work. Separating instruction and data RAM banks shortened the load path.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,146,436 | 5,628,101 | 4.40× |
| crc32 | 1,416,533 | 12,204,037 | 7.73× |
| g723_enc | 105,075 | 845,742 | 7.22× |
| nettle-sha256 | 1,275,048 | 13,533,585 | 9.52× |
| pm | 2,409,308 | 357,961,908 | 133.30× |
| xgboost | 1,808,893 | 7,878,241 | 3.91× |
| cilksort | 224,520 | 979,744 | 3.92× |
| nw | 79,559 | 782,212 | 8.82× |

Estimated geometric means are **10.336× single-threaded**, **5.877× multithreaded** and **8.975× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 420 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,547,614 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

In a separate Xsim RTL diagnostic, related versions missed changes to operands used inside functions in `forge.sv` while the explicit arguments stayed constant. This checkpoint uses the same function calls. The first instruction stayed unknown in the affected runs.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
