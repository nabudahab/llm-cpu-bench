# Four-hart Prism for Nexys Video

## Design

Four in-order Base pipelines run RV32IMA with Zicsr and Zifencei at 89.888 MHz on xc7a200tsbg484-1. They share 128 KiB of block RAM through the round-robin atomic snoop fabric. The 100 MHz peripheral domain keeps the boot service on J13, GPIO A on switches and LEDs, GPIO B on JC, PWM on JB and SPI on JA. Firmware must set SPI DIVIDER to at least 3 before starting transfers (16.67 MHz maximum SCK, 5 ns external return delay).

I kept four equal harts so parallel loops can split evenly. For the single-thread majority I targeted stalls from instruction refills, branch aliases and data misses. Each hart has a 4 KiB direct-mapped instruction cache with 8-byte lines and a 4 KiB two-way MESI data cache with 32-byte lines. There is no store queue. Stores wait for ownership, and the cache skips clean groups of eight sets during fence maintenance. Separate distributed RAM tag reads serve snoops and write-backs. The registered fabric response shortens the path from shared memory.

Word-aligned instructions simplify fetch. Parallel adders form jump and branch targets, avoiding stale targets from an untagged BTB. The bimodal predictor has 256 two-bit counters in distributed RAM. Division advances two bits per iteration. GCC 15.2.0 uses `-O3 -mtune=rocket` for all workloads, with ISA and ABI from the SoC.

## Implementation

`configs/bench.toml` selects the SoC. `configs/bench_system.toml` requests 111.111 MHz for implementation. The supplied fmax flow with the explore strategy selects an 11.125 ns period after routing. Vivado 2025.2 reports setup +0.075 ns, hold +0.027 ns and pulse width +3.000 ns. There are 61,979 fully routed nets and zero unconstrained internal endpoints. Utilization is 46,871 LUTs, 25,479 slice registers, 49 block RAM tiles and 16 DSPs. No CPU or memory timing exceptions were added.

## Practice measurements

All eight passed their own checks and matched Spike's CRC in `practice/bench.py sim`. These are one-repeat RTL measurements at the SoC simulation clock. Estimates multiply the reference board ticks in `practice/README.md` by the routed MHz divided by 100 and divide by the measured ticks. This approximates peripheral time as scaling with the CPU and omits board repeat effects.

| Program | RTL ticks at 100 MHz | Estimated speedup |
|---|---:|---:|
| coremark | 2,706,057 | 1.87× |
| crc32 | 4,355,270 | 2.52× |
| g723_enc | 247,774 | 3.07× |
| nettle-sha256 | 8,247,228 | 1.48× |
| pm | 291,441,995 | 1.10× |
| xgboost | 5,944,381 | 1.19× |
| cilksort | 704,097 | 1.25× |
| nw | 461,449 | 1.52× |

Estimated geometric means are 1.74× single-threaded, 1.38× multithreaded and 1.64× overall.

## Verification and limits

The manifests pass check and lint. The SDK starter builds in PlatformIO. `make sim configs/bench.toml` passes including UART loading, GPIO, SPI, interrupt, trap, instruction visibility, atomic and memory ordering tests. The line-loss fixture requires 16-byte lines and skips on this 32-byte design. The selected geometry passes its cache tests.

The clean patch rebuild reproduces the bitstream configuration. 180 random instruction tests compare against Spike on all four harts. Physical board tests and hidden programs remain for external evaluation.
