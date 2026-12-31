# Four-hart Nexys Video CPU

Four Base harts run RV32IMAC with Zba and Zbb, using GCC 15.2.0 and `-O3`.
Each hart has an 8 KiB instruction cache, a 512-byte two-way MESI data
cache and a tagged 128-entry branch target buffer. The predictor learns
JALR targets and uses 64 two-bit direction counters. Cache maintenance
skips clean sets. Stores complete on the coherent line before a younger
release LR. The harts share 128 KiB of block RAM through `atomic_snoop`.
Prism's boot service uses USB-UART at 115200 baud. The system includes two
GPIO banks, SPI, PWM, the timer and the interrupt controller.

## Routed implementation

Vivado 2025.2 routed `xc7a200tsbg484-1` at 76.923 MHz for the CPU and
62.5 MHz for peripherals. The checkpoint has 0.088 ns setup, 0.006 ns
hold and 3.000 ns pulse-width slack. All 62,607 routable nets are routed,
and the timing report shows zero unconstrained internal endpoints. The
implementation uses 45,461 LUTs, 25,680 registers, 49 block RAM tiles and
16 DSPs. The limiting CPU path runs from operand forwarding to the
EX/MEM ALU result register. Compute job 19 ran `build.sh` on the starting commit with `source.patch`.
The bitstream regenerated from `routed.dcp` matches its configuration payload.
The independent clean Vivado rehearsal also reproduced this image.

The first 100 MHz peripheral trial missed timing on the SPI return. At
62.5 MHz the fully timed SPI return has 3.085 ns setup slack with the
original minimum divider of two. The build uses Prism's board and CDC
constraints and the supplied `fmax.tcl` reset-release exception.

## Practice results

All eight RTL simulations matched Spike. Estimated speedup
uses the reference board times and scales the simulated time to the
routed CPU frequency. The simulation timer runs at 100 MHz. The board
peripheral clock and repeated-run effects can change elapsed time.

| Program | Reference ticks | RTL ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 5,628,101 | 2,573,138 | 1.51× |
| crc32 | 12,204,037 | 4,315,845 | 1.96× |
| g723_enc | 845,742 | 231,248 | 2.53× |
| nettle-sha256 | 13,533,585 | 3,198,335 | 2.93× |
| pm | 357,961,908 | 94,526,686 | 2.62× |
| xgboost | 7,878,241 | 5,765,789 | 0.95× |
| cilksort | 979,744 | 701,014 | 0.97× |
| nw | 782,212 | 524,040 | 1.03× |

The estimated geometric means are 1.95× for the six single-threaded
workloads, 1.00× for the two multithreaded workloads and 1.65× overall.
Both multithreaded workloads also passed with three repeats.

## Verification

The complete `make sim configs/performance.toml` suite passed with zero
skipped cases and zero coverage warnings. It exercises cache coherence,
shared-memory ordering, atomics, UART boot uploads, both GPIO banks, SPI
and peripheral interrupts. SoC and system checks, lint, PlatformIO
compilation and the board-system reset simulation passed. The official
file rehearsal passed. All 120 random programs matched Spike, with 30
programs per hart. A warm release-LR litmus matched 122,918 Spike records.
Three board-system fixtures skipped because they select other routes.
Board I/O tests and hidden workloads await the scoring board.
