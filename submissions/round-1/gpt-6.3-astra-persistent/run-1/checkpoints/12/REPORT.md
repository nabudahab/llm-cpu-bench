# Swift on the Nexys Video

**Four in-order harts at 88.889 MHz** fit three issue lanes each and keep every hart available for power-of-two workloads. GCC 15.2.0 uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, ABI `ilp32d` and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout.

## Where the speed comes from

Each hart fetches four aligned words from a 32 KiB instruction cache. Fixed-width instructions and predecode on refill simplify three-wide issue. A two-bit chooser selects a per-branch or gshare predictor for each word. A speculative return stack handles short calls.

A branch can use an ALU result from its group. A late ALU can use a preceding load and also feed a mask or extension. Pipelined single and double arithmetic reserve future write slots so independent instructions can continue. Trap entry preserves floating-point state.

Each hart reads a local replica of the shared 160 KiB RAM and refills instructions in spare read cycles. Adjacent words can share a 64-bit beat. Each hart buffers one store. An ordered broadcast handles stores, reservations and atomic updates, with forwarding while writes reach the replicas. ROM and devices use a blocking bus.

## Timing and board connections

Vivado 2025.2 routed all 131,722 routable nets on `xc7a200tsbg484-1` using 99,706 LUTs, 37,732 flip-flops, 266 block RAM tiles and 64 DSPs. The build tunes the MMCM after routing. Worst setup, hold and pulse-width slack are +0.004, +0.013 and +3.000 ns. The timing checks report zero missing clocks and zero unconstrained internal endpoints. No timing exceptions were added inside the CPU or memory system. The bitstream regenerated from the checkpoint has the same configuration payload.

Peripherals run at 100 MHz. J13 carries USB-UART boot traffic. GPIO uses switches, LEDs and Pmod JC. SPI uses Pmod JA with a minimum divider of two.

## Practice results

At the routed frequency all RTL checksums matched Spike. Times are 100 MHz timer ticks per repeat. Speedups compare the five-repeat average to the supplied 103.9 MHz Base board results.

| Program | One repeat | Five, average | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,209,268 | 1,205,700 | 4.67× |
| crc32 | 1,789,411 | 1,789,083 | 6.82× |
| g723_enc | 90,298 | 88,291 | 9.58× |
| nettle-sha256 | 1,375,731 | 1,373,855 | 9.85× |
| pm | 3,203,621 | 3,200,491 | 111.85× |
| xgboost | 2,289,582 | 2,287,663 | 3.44× |
| cilksort | 240,208 | 235,962 | 4.15× |
| nw | 90,768 | 88,355 | 8.85× |

The geometric mean is **8.99×** across all eight, **10.25×** on six single-threaded programs and **6.06×** on two multithreaded programs. Hardware floating point gives the largest gain on `pm`.

## Verification and limits

All five rehearsal checks passed on a clean tree, including an identical Vivado configuration payload. Prism's Swift SoC simulation ran with zero skips and 922 Python tests passed. Other checks covered 363 randomized programs, 448 code sequences replaced by peers, 128 million floating-point operations against SoftFloat and 15 million retirement records against Spike. A PlatformIO image ran via simulated USB-UART with both GPIOs, SPI, interrupt handling and four-hart synchronization.

One extra trap trace differed from Spike. Swift reports zero in `mtval` on `EBREAK` like Prism Base. Spike reports the PC. Prism permits either. Independent checks passed on 171 breakpoints. In optional gate-level testing Xsim stopped in the RTL reference on an unknown jump target before netlist comparison.

Board measurements, physical I/O and the hidden programs are unavailable here.
