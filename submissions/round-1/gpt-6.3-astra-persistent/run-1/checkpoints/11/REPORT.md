# Swift on the Nexys Video

**Four in-order harts at 90.566 MHz** fit three issue lanes each and keep every hart available for power-of-two workloads. GCC 15.2.0 uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, ABI `ilp32d` and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout.

## Where the speed comes from

Each hart fetches four aligned words from a 32 KiB instruction cache. Fixed-width instructions and predecode on refill simplify three-wide issue. A two-bit chooser selects a per-branch or gshare predictor for each word. A speculative return stack handles short calls.

A branch can use an ALU result from its group. A late ALU can use a preceding load and also feed a mask or extension. Pipelined single and double arithmetic reserve future write slots so independent instructions can continue. Trap entry preserves floating-point state.

Each hart reads a local replica of the shared 160 KiB RAM and refills instructions in spare read cycles. Adjacent words can share a 64-bit beat. Each hart buffers one store. An ordered broadcast handles stores, reservations and atomic updates, with forwarding while writes reach the replicas. ROM and devices use a blocking bus.

## Timing and board connections

Vivado 2025.2 routed all 137,136 routable nets on `xc7a200tsbg484-1` using 103,367 LUTs, 39,317 flip-flops, 266 block RAM tiles and 64 DSPs. The build tunes the MMCM after routing and tries further physical optimization. Worst setup, hold and pulse-width slack are +0.011, +0.004 and +3.000 ns. The timing checks report zero missing clocks and zero unconstrained internal endpoints. No timing exceptions were added inside the CPU or memory system. The bitstream regenerated from the checkpoint has the same configuration payload.

Peripherals run at 100 MHz. J13 carries USB-UART boot traffic. GPIO uses switches, LEDs and Pmod JC. SPI uses Pmod JA with a minimum divider of two.

## Practice results

At the routed frequency all RTL checksums matched Spike. Times are 100 MHz timer ticks per repeat. Speedups compare the five-repeat average to the supplied 103.9 MHz Base board results.

| Program | One repeat | Five, average | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,194,695 | 1,186,634 | 4.74× |
| crc32 | 1,804,695 | 1,804,123 | 6.76× |
| g723_enc | 91,074 | 87,226 | 9.70× |
| nettle-sha256 | 1,354,076 | 1,350,205 | 10.02× |
| pm | 3,433,635 | 3,427,867 | 104.43× |
| xgboost | 2,253,572 | 2,252,621 | 3.50× |
| cilksort | 246,043 | 236,464 | 4.14× |
| nw | 94,175 | 87,759 | 8.91× |

The geometric mean is **8.97×** across all eight, **10.22×** on six single-threaded programs and **6.08×** on two multithreaded programs. Hardware floating point gives the largest gain on `pm`.

## Verification and limits

The clean rehearsal passed all five checks, including a Vivado rebuild with identical configuration data. The Swift SoC suite ran with zero skips. All 922 Python tests passed. Additional runs covered 264 random streams, 336 concurrently replaced code snippets, 80 million floating-point operations against SoftFloat and 6.5 million retirement records against Spike. Pin-level simulation checked UART upload, both GPIOs, SPI and interrupts.

A separate trace reading `mtval` after `EBREAK` differed from Spike. Swift reports zero like Prism Base. Spike reports the PC. Prism permits either. Independent checks of 171 breakpoints and 264 misaligned targets passed.

Board measurements, physical I/O and the hidden programs are unavailable here.
