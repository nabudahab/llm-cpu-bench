# Forge on Nexys Video

Four identical two-issue in-order harts run `rv32imafdb_zicond_zicsr_zifencei` with the `ilp32d` ABI. The primary lane handles memory, control transfers, CSRs and long operations. The second lane handles integer ALU work. A rolling buffer pairs instructions across adjacent 64-bit fetches. Older operations can retire alongside a fault in the second slot. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3`.

The 128 KiB RAM fits on chip. Synchronous replicas provide every hart a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 52,903 LUTs, 30,038 registers, 289 block RAM tiles and 52 DSPs. The tuned CPU clock is **66.667 MHz**. Worst setup, hold and pulse-width slacks are 0.005, 0.006 and 3.000 ns. All 75,530 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 2,262,664 | 5,628,101 | 1.66× |
| crc32 | 3,136,546 | 12,204,037 | 2.59× |
| g723_enc | 175,307 | 845,742 | 3.22× |
| nettle-sha256 | 2,051,200 | 13,533,585 | 4.40× |
| pm | 12,942,705 | 357,961,908 | 18.44× |
| xgboost | 3,338,193 | 7,878,241 | 1.57× |
| cilksort | 326,177 | 979,744 | 2.00× |
| nw | 132,681 | 782,212 | 3.93× |

Estimated geometric means are **3.476× single-threaded**, **2.805× multithreaded** and **3.295× over eight programs**.

## Verification and limits

Prism's four-hart suite passed with zero skips and 12 warnings for modules without dedicated benches in this checkpoint. All 80 random programs (seeds 1100–1179) matched Spike. The floating-point unit matched SoftFloat on five million inputs, including flags. This early checkpoint uses a four-byte retirement memory record. Separate single-hart Spike replay with 64-bit floating-point saves needs a wider observer. The random program comparison checks final registers and data through a CRC.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
