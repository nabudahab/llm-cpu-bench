# Forge on Nexys Video

Four identical two-issue in-order harts run `rv32imafdb_zicond_zicsr_zifencei` with the `ilp32d` ABI. The primary lane handles memory, control transfers, CSRs and long operations. The second lane handles integer ALU work. A rolling buffer pairs instructions across adjacent 64-bit fetches. Older operations can retire alongside a fault in the second slot. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide every hart a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 62,419 LUTs, 34,219 registers, 289 block RAM tiles and 60 DSPs. The tuned CPU clock is **89.888 MHz**. Worst setup, hold and pulse-width slacks are 0.120, 0.020 and 3.000 ns. All 90,260 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,641,745 | 5,628,101 | 3.08× |
| crc32 | 1,938,599 | 12,204,037 | 5.66× |
| g723_enc | 120,021 | 845,742 | 6.33× |
| nettle-sha256 | 1,753,839 | 13,533,585 | 6.94× |
| pm | 5,266,917 | 357,961,908 | 61.09× |
| xgboost | 2,465,009 | 7,878,241 | 2.87× |
| cilksort | 275,595 | 979,744 | 3.20× |
| nw | 95,771 | 782,212 | 7.34× |

Estimated geometric means are **7.157× single-threaded**, **4.844× multithreaded** and **6.492× over eight programs**.

## Verification and limits

The full Prism SoC suite passed with no skips or coverage warnings. All 192 random cases (seeds 21500–21691) and 80 directed pressure tests matched Spike. A PlatformIO application exercised the peripherals and traps through the boot service. Instruction fetch can start at either half of a RAM beat and read two consecutive instructions. A clean bitstream rebuild is pending for this checkpoint.

Xsim missed changes to signals read inside `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
