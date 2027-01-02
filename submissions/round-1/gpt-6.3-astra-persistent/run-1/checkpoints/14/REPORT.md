# Swift on the Nexys Video

**Four in-order harts at 90.000 MHz** fit three issue lanes each and keep every hart available for power-of-two workloads. GCC 15.2.0 uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, ABI `ilp32d` and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout.

## Where the speed comes from

Each hart fetches four aligned words from a 32 KiB instruction cache. Fixed-width instructions and predecode on refill simplify three-wide issue. A two-bit chooser selects a per-branch or gshare predictor for each word. A speculative return stack handles short calls.

A branch can use an ALU result from its group. A late ALU can use a preceding load and also feed a mask or extension. Pipelined single and double arithmetic reserve future write slots so independent instructions can continue. Trap entry preserves floating-point state.

Each hart reads a local replica of the shared 160 KiB RAM and refills instructions in spare read cycles. Adjacent words can share a 64-bit beat. Each hart buffers one store. An ordered broadcast handles stores, reservations and atomic updates, with forwarding while writes reach the replicas. ROM and devices use a blocking bus.

## Timing and board connections

Vivado 2025.2 routed all 131,094 routable nets on `xc7a200tsbg484-1` using 100,183 LUTs, 36,251 flip-flops, 266 block RAM tiles and 64 DSPs. The build tunes the MMCM after routing. Worst setup, hold and pulse-width slack are +0.011, +0.007 and +3.000 ns. The timing checks report zero missing clocks and zero unconstrained internal endpoints. No timing exceptions were added inside the CPU or memory system. The bitstream regenerated from the checkpoint has the same configuration payload.

Peripherals run at 100 MHz. J13 carries USB-UART boot traffic. GPIO uses switches, LEDs and Pmod JC. SPI uses Pmod JA with a minimum divider of two.

## Practice results

At the routed frequency all RTL checksums matched Spike. Times are 100 MHz timer ticks per repeat. Speedups compare the five-repeat average to the supplied 103.9 MHz Base board results.

| Program | One repeat | Five, average | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,194,434 | 1,190,910 | 4.73× |
| crc32 | 1,767,460 | 1,767,137 | 6.91× |
| g723_enc | 89,190 | 87,208 | 9.70× |
| nettle-sha256 | 1,358,855 | 1,357,002 | 9.97× |
| pm | 3,164,322 | 3,161,231 | 113.23× |
| xgboost | 2,261,496 | 2,259,601 | 3.49× |
| cilksort | 237,262 | 233,067 | 4.20× |
| nw | 89,656 | 87,271 | 8.96× |

The geometric mean is **9.10×** across all eight, **10.37×** on six single-threaded programs and **6.14×** on two multithreaded programs. Hardware floating point gives the largest gain on `pm`.

## Verification and limits

The clean rehearsal passed all five checks and rebuilt the identical configuration payload. The Swift SoC suite had zero skips. All 922 Python tests passed. Further tests covered 323 generated programs, 384 code sequences installed by peers, 80 million floating-point comparisons against SoftFloat and 20,045,904 records compared with Spike. A PlatformIO image loaded via simulated USB-UART and exercised both GPIOs, SPI, interrupts and four-hart synchronization.

A separate trace differed on `mtval` after `EBREAK`. Swift reports zero like Prism Base. Spike reports the PC. Prism permits either. Independent checks passed on 171 breakpoints and 264 misaligned targets. Optional Xsim testing stopped on an unknown value in the RTL reference before netlist comparison.

Board measurements, physical I/O and the hidden programs are unavailable here.
