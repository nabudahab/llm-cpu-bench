# Forge on Nexys Video

Four identical two-issue in-order harts run `rv32imafdb_zicond_zicsr_zifencei` with the `ilp32d` ABI. The primary lane handles memory, control transfers, CSRs and long operations. The second lane handles integer ALU work. A rolling buffer pairs instructions across adjacent 64-bit fetches. Older operations can retire alongside a fault in the second slot. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align`.

The 128 KiB RAM fits on chip. Synchronous replicas provide every hart a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 57,605 LUTs, 32,191 registers, 289 block RAM tiles and 52 DSPs. The tuned CPU clock is **80.808 MHz**. Worst setup, hold and pulse-width slacks are 0.077, 0.003 and 3.000 ns. All 80,491 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,810,761 | 5,628,101 | 2.51× |
| crc32 | 2,983,876 | 12,204,037 | 3.31× |
| g723_enc | 152,548 | 845,742 | 4.48× |
| nettle-sha256 | 1,888,204 | 13,533,585 | 5.79× |
| pm | 10,192,863 | 357,961,908 | 28.38× |
| xgboost | 3,001,368 | 7,878,241 | 2.12× |
| cilksort | 287,225 | 979,744 | 2.76× |
| nw | 115,362 | 782,212 | 5.48× |

Estimated geometric means are **4.847× single-threaded**, **3.886× multithreaded** and **4.587× over eight programs**.

## Verification and limits

All 128 random programs (seeds 2500–2627) matched Spike. The preceding version passed the four-hart Prism suite and an SDK firmware check covering UART, GPIO, SPI, interrupts, traps, code replacement and shared memory. This route changes counter and prediction timing and reservation tracking. It still has a four-byte retirement memory observer, which limits single-hart replay of double-precision saves. Its delayed return-stack updates cost cycles on short calls. Full clean reproduction and the complete suite on this revision remain untested.

Xsim missed changes to signals read inside `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
