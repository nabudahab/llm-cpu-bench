# Swift on the Nexys Video

**Four in-order harts at 89.720 MHz** fit three issue lanes each and keep every hart available for power-of-two workloads. GCC 15.2.0 uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, ABI `ilp32d` and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout.

## Where the speed comes from

Each hart fetches four aligned words from a 32 KiB instruction cache. Fixed-width instructions and predecode on refill simplify three-wide issue. A two-bit chooser selects a per-branch or gshare predictor for each word. A speculative return stack handles short calls.

A branch can use an ALU result from its group. A late ALU can use a preceding load and also feed a mask or extension. Pipelined single and double arithmetic reserve future write slots so independent instructions can continue. Trap entry preserves floating-point state.

Each hart reads a local replica of the shared 160 KiB RAM and refills instructions in spare read cycles. Adjacent words can share a 64-bit beat. Each hart buffers one store. An ordered broadcast handles stores, reservations and atomic updates, with forwarding while writes reach the replicas. ROM and devices use a blocking bus.

## Timing and board connections

Vivado 2025.2 routed all 132,755 routable nets on `xc7a200tsbg484-1` using 100,159 LUTs, 37,925 flip-flops, 266 block RAM tiles and 64 DSPs. The build tunes the MMCM after routing. Worst setup, hold and pulse-width slack are +0.005, +0.004 and +3.000 ns. The timing checks report zero missing clocks and zero unconstrained internal endpoints. No timing exceptions were added inside the CPU or memory system. The bitstream regenerated from the checkpoint has the same configuration payload.

Peripherals run at 100 MHz. J13 carries USB-UART boot traffic. GPIO uses switches, LEDs and Pmod JC. SPI uses Pmod JA with a minimum divider of two.

## Practice results

At the routed frequency all RTL checksums matched Spike. Times are 100 MHz timer ticks per repeat. Speedups compare the five-repeat average to the supplied 103.9 MHz Base board results.

| Program | One repeat | Five, average | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,198,089 | 1,194,554 | 4.71× |
| crc32 | 1,772,868 | 1,772,544 | 6.89× |
| g723_enc | 89,463 | 87,475 | 9.67× |
| nettle-sha256 | 1,363,014 | 1,361,154 | 9.94× |
| pm | 3,174,004 | 3,170,904 | 112.89× |
| xgboost | 2,268,416 | 2,266,515 | 3.48× |
| cilksort | 237,987 | 233,781 | 4.19× |
| nw | 89,930 | 87,538 | 8.94× |

The geometric mean is **9.07×** across all eight, **10.34×** on six single-threaded programs and **6.12×** on two multithreaded programs. Hardware floating point gives the largest gain on `pm`.

## Verification and limits

All five clean-tree rehearsal checks passed, including an identical Vivado configuration payload. The Swift SoC suite ran with zero skips and all 922 Python tests passed. Further runs checked 523 generated programs, 304 code sequences installed by peers, 80 million operations against SoftFloat and 16,555,123 retirement and trap records against Spike. A PlatformIO image loaded through simulated USB-UART and exercised both GPIOs, SPI, interrupts, code changes and locks.

A separate trace differed on `mtval` after `EBREAK`. Swift reports zero like Prism Base. Spike reports the PC. Prism permits either. Independent checks passed on 171 breakpoints and 264 misaligned targets.

Board measurements, physical I/O and the hidden programs are unavailable here.
