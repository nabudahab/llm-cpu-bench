# Swift on the Nexys Video

I saved this layout because a clean rebuild of checkpoint 15 reached 92.754 MHz. Its configuration differs from checkpoint 15 despite a matching synthesis checksum. Vivado first reported different checksums in post-placement timing optimization. Repeating the build and checking the routed checkpoint are pending. This archive uses the scheduling options from checkpoint 20.

The design uses four in-order three-issue RV32IMAFD harts. Each has a 32 KiB instruction cache, dynamic branch prediction, a divider and pipelined floating-point arithmetic. The shared 160 KiB RAM uses individual read ports, one masked store broadcast and a common arbiter for atomic operations. Speculative loads avoid device side effects. Peripherals run at 100 MHz.

Vivado 2025.2 reports +0.021 ns setup and +0.050 ns hold after routing for xc7a200tsbg484-1. The MMCM uses a feedback multiplier of 8 and an output divider of 8.625. The build adds no CPU or RAM path exceptions.

At 90.909 MHz the same RTL with checkpoint 15 compiler options passed all eight practice programs against Spike. Five repeats per program gave a geometric mean of 9.19× against the reference board results in RTL simulation. Exact measurements with this clock and these flags are pending. The SoC passed Prism's own suite, 351 generated instruction programs and 80 million floating-point comparisons. A separate EBREAK trace reported zero in mtval where Spike reported the PC. Prism permits either. No board or hidden programs were available.
