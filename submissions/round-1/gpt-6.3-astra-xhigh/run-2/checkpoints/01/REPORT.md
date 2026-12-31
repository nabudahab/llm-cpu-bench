# Rapid — four-hart cache trial

This Nexys Video build has four Base RV32IMAC harts, 128 KiB of on-chip RAM and
the atomic snoop bus. It keeps duo's boot service and peripherals, including
the USB UART, and brings a second GPIO bank to JC. SPI is on JA. Use a
divider of at least 4. The peripheral domain stays at 100 MHz.

The main change is to spend FPGA storage on locality. Each hart has 4 KiB of
direct-mapped instruction cache and 2 KiB of two-way MESI data cache, with
a four-entry store queue. The direction and target tables each have 64
entries. GCC uses -O3 throughout. Vivado 2025.2 Explore followed by the
supplied clock search produced 86.022 MHz with 0.016 ns setup and 0.005 ns
hold slack. The build uses the supplied reset-release exception.

## One repeat per program

These are RTL measurements, with elapsed time estimated by scaling the
CPU cycles to the routed clock. Speedups use the provided board times.
Peripheral accesses and cache warmup can differ on hardware.

| Program | RTL ticks at 100 MHz | Estimated ms | Speedup |
|:--|--:|--:|--:|
| coremark | 2,746,850 | 31.932 | 1.763× |
| crc32 | 4,355,330 | 50.630 | 2.410× |
| g723_enc | 271,799 | 3.160 | 2.677× |
| nettle-sha256 | 6,296,896 | 73.201 | 1.849× |
| xgboost | 6,345,774 | 73.769 | 1.068× |
| cilksort | 771,786 | 8.972 | 1.092× |
| nw | 587,596 | 6.831 | 1.145× |

Single-threaded (5) 1.863×
Multithreaded (2) 1.118×
All (7) 1.610×

All seven results agree with Spike. This trial omits pm. All 40 random
programs (seeds 1000–1039, all four harts represented) matched Spike.
The manifest checks, SoC lint and full Prism simulation suite passed.
This intermediate build did not undergo a second Vivado run.
No physical board was available.
