# Prism Nexys Video submission

Four Base harts implement RV32IMAC with Zicsr and Zifencei and share
128 KiB of on-chip RAM. Each hart has an 8 KiB two-way instruction cache
with 32-byte lines and a 2 KiB two-way MESI data cache with 16-byte lines.
The larger caches reduce demand refills through the shared fabric.
Four harts give the parallel programs a power-of-two worker count.
Every application uses GCC 15.2.0 with `-O3`.

The machine-mode runtime, memory map and UART boot service come from
Prism. The UART uses the Nexys Video J13 USB-UART connector. GPIO A uses
the switches and LEDs, GPIO B uses Pmod JC, and SPI uses Pmod JA. The
SPI pin timing budget assumes a firmware divider of four or more.

## Routing

Vivado 2025.2 closes timing on the XC7A200T-SBG484-1 at **77.670 MHz**
with a 100 MHz peripheral clock. Setup, hold and pulse-width slack are
0.038 ns, 0.049 ns and 3.000 ns. All 76,846 routable nets are fully routed.
The timing report lists zero clockless and zero unconstrained internal
endpoints. Utilization is 55,875 LUTs, 49 block RAM tiles and 16 DSPs.
The build uses Prism's board constraints and the supplied `fmax.tcl`
reset-release handling.

## Practice results

All eight programs pass their own checks and match Spike. The RTL
simulator uses a 103.896 MHz CPU clock and a 100 MHz timer. Estimated
speedup compares the published board reference with simulation time
scaled by the ratio of the simulated CPU clock to the routed CPU clock.

| Program | RTL timer ticks | Estimated speedup |
| --- | ---: | ---: |
| coremark | 2,716,854 | 1.55× |
| crc32 | 4,191,597 | 2.18× |
| g723_enc | 280,219 | 2.26× |
| nettle-sha256 | 4,387,926 | 2.31× |
| pm | 120,482,363 | 2.22× |
| xgboost | 6,112,022 | 0.96× |
| cilksort | 739,661 | 0.99× |
| nw | 574,046 | 1.02× |

The estimated geometric means are **1.575×** overall, **1.830×** for
single-threaded programs and **1.004×** for multithreaded programs. The
small-cache fallback at 102.564 MHz estimates 0.987× overall. The
trained-target compact-cache experiment passed its RTL suite and all
eight practice programs. Its best routing retry missed a 100 MHz
SPI input path by 0.042 ns.

## Verification

- Clean-source manifest checks and lint pass. The generated SDK builds
  standalone firmware with PlatformIO.
- All 96 `llvm-snippy` programs with seeds 42000 through 42095 match
  Spike across the four harts.
- The clean build reproduces the submitted FPGA configuration data.
  Regenerating the bitstream from the routed checkpoint gives the same
  configuration data.
- `make sim configs/performance.toml` passes on a clean patched copy,
  with zero skips and zero coverage warnings. It exercises UART boot,
  rewritten code, peripheral interrupts, four-hart atomics and memory
  ordering, and all 24 data-cache coherence environments.

Physical board tests and the 20 hidden workloads remain unmeasured.
