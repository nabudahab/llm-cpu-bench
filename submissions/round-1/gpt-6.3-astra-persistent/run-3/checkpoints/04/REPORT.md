# Forge on Nexys Video

Four identical two-issue in-order harts run `rv32imafdb_zicond_zicsr_zifencei` with the `ilp32d` ABI. The primary lane handles memory, control transfers, CSRs and long operations. The second lane handles integer ALU work. A rolling buffer pairs instructions across adjacent 64-bit fetches. Older operations can retire alongside a fault in the second slot. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align`.

The 128 KiB RAM fits on chip. Synchronous replicas provide every hart a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 62,207 LUTs, 35,949 registers, 289 block RAM tiles and 60 DSPs. The tuned CPU clock is **90.909 MHz**. Worst setup, hold and pulse-width slacks are 0.047, 0.047 and 3.000 ns. All 89,808 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,810,732 | 5,628,101 | 2.83× |
| crc32 | 2,113,516 | 12,204,037 | 5.25× |
| g723_enc | 152,548 | 845,742 | 5.04× |
| nettle-sha256 | 1,888,204 | 13,533,585 | 6.52× |
| pm | 6,688,761 | 357,961,908 | 48.65× |
| xgboost | 3,001,368 | 7,878,241 | 2.39× |
| cilksort | 279,916 | 979,744 | 3.18× |
| nw | 115,191 | 782,212 | 6.17× |

Estimated geometric means are **6.195× single-threaded**, **4.432× multithreaded** and **5.698× over eight programs**.

## Verification and limits

The four-hart Prism suite passed with no skips or coverage warnings. A PlatformIO application checked UART, both GPIOs, SPI, interrupts, traps, shared data and instruction replacement. A separate single-hart replay on the same initial floating-point register design exposed a mismatch when the trap routine saved untouched registers. Forge supplied zero and Spike supplied all ones. No single-hart replay, fresh random campaign or clean rebuild is claimed for this snapshot.

Xsim missed changes to signals read inside `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
