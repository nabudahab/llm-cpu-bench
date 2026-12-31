# Four-hart Nexys Video CPU

Four Base harts run RV32IMAC with Zba and Zbb, using GCC 15.2.0 and `-O3`.
Each hart has an 8 KiB instruction cache, a 512-byte two-way MESI data
cache and a tagged 128-entry branch target buffer. The predictor learns
JALR targets and uses 64 two-bit direction counters to reduce redirect
stalls. Cache maintenance
skips clean sets. Stores complete on the coherent line before a younger
release LR. The harts share 128 KiB of block RAM through `atomic_snoop`.
Prism's boot service uses USB-UART at 115200 baud. The system includes two
GPIO banks, SPI, PWM, the timer and the interrupt controller.

## Routed implementation

Vivado 2025.2 routed `xc7a200tsbg484-1` at 82.474 MHz for the CPU and
62.5 MHz for peripherals. The checkpoint has 0.091 ns setup, 0.006 ns
hold and 3.000 ns pulse-width slack. All 62,776 routable nets are routed,
and the timing report shows zero unconstrained internal endpoints. The
implementation uses 44,952 LUTs, 25,774 registers, 49 block RAM tiles and
16 DSPs. The limiting CPU path runs from operand forwarding to the
EX/MEM ALU result register. The Explore route improves CPU frequency by
7.2% over checkpoint 02. Compute job 23 ran `build.sh` on the starting
commit with `source.patch`.
The official Vivado rehearsal reproduced the bitstream payload in a
second clean build and verified that it matches `routed.dcp`.

The first 100 MHz peripheral trial missed timing on the SPI return. At
62.5 MHz the fully timed SPI return has 6.425 ns setup slack with the
original minimum divider of two. The build uses Prism's board and CDC
constraints and the supplied `fmax.tcl` reset-release exception.
Applications that program peripheral divisors use the 62.5 MHz rate.

## Practice results

All eight RTL simulations matched Spike. The RTL runs use a 111.111 MHz
CPU and a 100 MHz timer. Estimated speedups compare the reference board
times with the simulated times scaled to the routed CPU frequency. Board
peripheral timing and repeated runs can change elapsed time.

| Program | Reference ticks | RTL ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 5,628,101 | 2,573,138 | 1.62× |
| crc32 | 12,204,037 | 4,315,845 | 2.10× |
| g723_enc | 845,742 | 231,248 | 2.71× |
| nettle-sha256 | 13,533,585 | 3,198,335 | 3.14× |
| pm | 357,961,908 | 94,526,686 | 2.81× |
| xgboost | 7,878,241 | 5,765,789 | 1.01× |
| cilksort | 979,744 | 701,014 | 1.04× |
| nw | 782,212 | 524,040 | 1.11× |

The estimated geometric means are 2.09× for the six single-threaded
workloads, 1.07× for the two multithreaded workloads and 1.77× overall.
Both multithreaded workloads also passed with three repeats.

## Verification

The complete `make sim configs/performance.toml` suite passed with zero
skipped cases and zero coverage warnings. It exercises cache coherence,
shared-memory ordering, atomics, UART boot uploads, both GPIO banks, SPI
and peripheral interrupts. SoC and system checks, lint, PlatformIO
compilation passed. All 168 random programs matched Spike, with 42 per
hart across the local, cloud and official rehearsals. A warm release-LR
litmus matched 122,918 Spike records. The four-hart interrupt application
passed at the routed CPU rate with the fixture's 100 MHz peripheral clock.
UART upload, replacement and hart wakeup also passed at the routed CPU
and peripheral rates with the loader fixture's short receive timeout.

The board-system reset check passed. Three unrelated board fixtures
skipped, and inventory reported the generated SoC wrapper has no
dedicated bench. Board I/O tests and hidden workloads await the scoring
board.
