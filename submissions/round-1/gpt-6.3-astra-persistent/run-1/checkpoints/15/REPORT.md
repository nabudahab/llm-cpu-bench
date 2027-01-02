# Swift on the Nexys Video

**Four in-order harts at 90.909 MHz** fit three issue lanes each and keep every hart available for power-of-two workloads. GCC 15.2.0 uses `rv32imafd_zba_zbb_zbc_zbs_zicond_zicsr_zifencei`, ABI `ilp32d` and `-O3 -funroll-loops -fno-tree-loop-distribute-patterns -finline-limit=800` throughout.

## Where the speed comes from

Each hart fetches four aligned words from a 32 KiB instruction cache. Fixed-width instructions and predecode on refill simplify three-wide issue. A two-bit chooser selects a per-branch or gshare predictor for each word. A speculative return stack handles short calls.

A branch can use an ALU result from its group. A late ALU can use a preceding load and also feed a mask or extension. Pipelined single and double arithmetic reserve future write slots so independent instructions can continue. Trap entry preserves floating-point state.

Each hart reads a local replica of the shared 160 KiB RAM and refills instructions in spare read cycles. Adjacent words can share a 64-bit beat. Each hart buffers one store. An ordered broadcast handles stores, reservations and atomic updates, with forwarding while writes reach the replicas. ROM and devices use a blocking bus.

## Timing and board connections

Vivado 2025.2 routed all 131,638 routable nets on `xc7a200tsbg484-1` using 99,887 LUTs, 37,620 flip-flops, 226 block RAM tiles and 64 DSPs. The build tunes the MMCM after routing. Worst setup, hold and pulse-width slack are +0.015, +0.047 and +3.000 ns. The timing checks report zero missing clocks and zero unconstrained internal endpoints. No timing exceptions were added inside the CPU or memory system. The bitstream regenerated from the checkpoint has the same configuration payload.

Peripherals run at 100 MHz. J13 carries USB-UART boot traffic. GPIO uses switches, LEDs and Pmod JC. SPI uses Pmod JA with a minimum divider of two.

## Practice results

At the routed frequency all RTL checksums matched Spike. Times are 100 MHz timer ticks per repeat. Speedups compare the five-repeat average to the supplied 103.9 MHz Base board results.

| Program | One repeat | Five, average | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,182,395 | 1,178,907 | 4.77× |
| crc32 | 1,749,645 | 1,749,325 | 6.98× |
| g723_enc | 88,291 | 86,329 | 9.80× |
| nettle-sha256 | 1,345,158 | 1,343,324 | 10.07× |
| pm | 3,132,429 | 3,129,369 | 114.39× |
| xgboost | 2,238,702 | 2,236,826 | 3.52× |
| cilksort | 234,871 | 230,718 | 4.25× |
| nw | 88,752 | 86,392 | 9.05× |

The geometric mean is **9.19×** across all eight, **10.48×** on six single-threaded programs and **6.20×** on two multithreaded programs. Hardware floating point gives the largest gain on `pm`.

## Verification and limits

The clean file, program, random and Prism checks passed. The Swift SoC suite had zero skips and all 922 Python tests passed. Further tests covered 351 generated programs, 512 code sequences installed by peers, 80 million floating-point operations against SoftFloat and 16,832,188 records compared with Spike. A PlatformIO application passed simulated UART boot, both GPIOs, SPI, code replacement, interrupts and locks.

The clean Vivado build produced a different configuration at 92.754 MHz. Synthesis checksums agreed. The first different checksum was in post-placement timing optimization. Checkpoint 21 preserves that result.

A separate trace differed on `mtval` after `EBREAK`. Swift reports zero like Prism Base. Spike reports the PC. Prism permits either. Independent checks passed on 171 breakpoints and 264 misaligned targets. Xsim stopped in the optional RTL reference on a jump with an unknown operand.

Board measurements, physical I/O and the hidden programs are unavailable here.
