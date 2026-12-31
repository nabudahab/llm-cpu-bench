# Nexys Video CPU

Four coherent RV32IMAC_Zicsr_Zifencei Base harts share 128 KiB of block RAM.
Each has an 8 KiB direct-mapped instruction cache, a 2 KiB two-way MESI data
cache, and a four-entry store queue. The branch target buffer learns direct
and indirect targets and indexes compressed instructions by halfword PC.
Cache cleaning selects dirty sets from a priority tree, reducing fence
latency when few sets need writeback.

The peripheral bus registers its device selection. SPI captures inputs before
lane selection and shifting. The Prism boot service uses the J13 USB-UART.
GPIO A connects to the switches and LEDs, GPIO B to Pmod JC, and SPI and QSPI
to Pmod JA. The compiler flags are `-O3` with the generated ISA and ILP32 ABI.

## Implementation and verification

Vivado 2025.2 routed the XC7A200T at 79.208 MHz for the CPU and 83.333
MHz for the peripherals. Setup, hold, and pulse-width slack are 0.033,
0.003, and 3.000 ns. All 83,392 routable nets are routed.
The timing summary reports zero unconstrained internal endpoints and zero
missing clocks. The checkpoint regenerated the submitted configuration
payload. The design uses 62,803 slice LUTs and 49 block RAM tiles.
The timing exceptions cover board I/O, clock crossings, and reset
synchronizers. The lower peripheral clock gives the PWM reset path recovery
margin.

Configuration and lint passed for the throughput SoC and Duo. The directed
branch predictor, registered MMIO, and SPI benches passed. A PlatformIO
application built with GCC 15.2.0 and passed in RTL, exercising both GPIOs, SPI
register access, counters, and rewritten code with `fence.i`. All 120
randomized instruction streams matched Spike across the four harts.
The SoC address fixture checks errors and RAM isolation through the registered
MMIO reply. The directed SoC cases and the four-hart shared-memory workloads
passed. Prism reports a queued store refill failure through MWBERR and
interrupt 16.
A cold UART upload and application output passed in RTL at the routed clock rates.
The four-hart interrupt test passed for GPIO, SPI, UART, timer, and ECALL.
The four-hart timer wake test passed with global interrupt entry enabled and masked.
`make sim configs/throughput/soc.toml` passed with zero skipped cases and zero coverage warnings.
An independent clean rebuild reproduced the configuration payload.

## Practice results

All eight practice CRCs matched Spike. RTL timer ticks are measured with a 100 MHz simulated timer and a 103.896 MHz
simulated CPU. The estimated speedup converts the RTL ticks to elapsed time
at the routed CPU clock and compares that time with the published board
reference. Both multithreaded programs use all four harts. Live-board
measurements and the hidden programs remain unverified.

| Program | RTL ticks | CRC | Estimated speedup |
| --- | ---: | --- | ---: |
| coremark | 2,569,933 | `3bc36bf0` | 1.67× |
| crc32 | 3,856,181 | `4fc6a62d` | 2.41× |
| g723_enc | 236,754 | `0b45eff3` | 2.72× |
| nettle-sha256 | 4,365,325 | `f2f33c80` | 2.36× |
| pm | 94,568,313 | `ae8fba59` | 2.89× |
| xgboost | 6,106,029 | `135f0ee7` | 0.98× |
| cilksort | 717,261 | `96a48994` | 1.04× |
| nw | 542,869 | `e1f0e9cd` | 1.10× |

Estimated geometric means are 1.74× overall, 2.05× single-threaded, and 1.07× multithreaded.
