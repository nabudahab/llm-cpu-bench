# Four-hart Prism for Nexys Video

The system runs four in-order Base cores at 87.912 MHz on the XC7A200T (xc7a200tsbg484-1). Harts 0–3 share 128 KiB of block RAM through Prism’s atomic snoop fabric. All run RV32IMA with Zicsr and Zifencei. GCC 15.2.0 uses `-O3 -mtune=rocket` throughout, with the ISA and ABI from `software-target.json`.

## Design choices

I kept four equal harts for parallel work and prioritized instruction fetch for the single-threaded majority. Word-aligned instructions simplify fetch. Parallel adders compute direct branch and jump targets. A 256-entry bimodal predictor stores two-bit counters in distributed RAM. Division advances two quotient bits per iteration.

Each hart has an 8 KiB direct-mapped instruction cache with 8-byte lines and a 4 KiB two-way MESI data cache with 32-byte lines. Stores wait for ownership and write the cache before completing. Independent tag reads serve snoops and write-backs. Fence maintenance skips clean groups of eight sets. The fabric registers responses to shorten the path from shared memory.

Doubling the instruction cache from checkpoint 01 reduced the clock from 89.888 to 87.912 MHz but cut SHA-256 ticks by 45%. Estimated practice speedup rose from 1.64× to 1.77×.

## Implementation and board use

`configs/bench.toml` selects the SoC. `configs/bench_system.toml` requests 111.111 MHz for placement. The supplied fmax flow with the explore strategy selects an 11.375 ns CPU period after routing. Vivado 2025.2 reports setup +0.012 ns, hold +0.005 ns and pulse width +3.000 ns. All 69,614 routable nets are routed. There are zero unconstrained internal endpoints and no added CPU or memory exceptions. The design uses 55,857 LUTs, 27,721 slice registers, 49 block RAM tiles and 16 DSPs.

Peripherals run at 100 MHz. The boot service uses USB-UART J13. GPIO A connects to switches and LEDs, GPIO B to JC, PWM to JB and SPI to JA. **Set SPI DIVIDER to at least 3 before transferring** (16.67 MHz maximum SCK, 5 ns external return budget). Divider 2 missed return timing on earlier routes.

## Practice measurements

All eight passed their checks and matched Spike’s CRC. Each row uses one RTL repeat at 100 MHz. Estimated speedup equals the reference board ticks in `practice/README.md` divided by RTL ticks, multiplied by 87.912/100. This approximation scales peripheral time with CPU time and omits board repeat effects.

| Program | RTL ticks at 100 MHz | Estimated speedup |
|---|---:|---:|
| coremark | 2,678,515 | 1.85× |
| crc32 | 4,355,270 | 2.46× |
| g723_enc | 235,178 | 3.16× |
| nettle-sha256 | 4,523,089 | 2.63× |
| pm | 273,002,908 | 1.15× |
| xgboost | 5,944,381 | 1.17× |
| cilksort | 688,153 | 1.25× |
| nw | 453,424 | 1.52× |

Estimated geometric means are 1.92× single-threaded, 1.38× multithreaded and 1.77× overall.

## Verification and limits

The manifests pass check and lint. The PlatformIO SDK starter builds. The clean rebuild and the routed checkpoint both reproduce the submitted bitstream configuration. All 144 random programs matched Spike across the four harts (seeds 1–48 and 3000–3095).

`make sim configs/bench.toml` passed with zero coverage warnings. The 32-byte cache passed both geometry trials. One line-loss fixture requires 16-byte lines and skipped. It passed separately with that geometry, alongside the cache regression. Physical board tests and hidden workloads remain for external evaluation.
