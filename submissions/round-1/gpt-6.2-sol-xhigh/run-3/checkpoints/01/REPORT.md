# Nexys Video CPU

The candidate uses four RV32IMAC Base harts with an 8 KiB instruction cache, a
4 KiB MESI data cache and 128-entry direction and target tables per hart. The
harts share 128 KiB of on-chip RAM through Prism's coherent fabric. The UART
uses J13, GPIO A uses the switches and LEDs, GPIO B uses Pmod JC, and SPI uses
Pmod JA. The system includes the Prism boot service and machine interrupts.

The larger caches reduce refills over the shared fabric. Four harts keep the
power-of-two thread count and ABI of the reference. GCC uses one `-O3` flag
line for all programs. The MMIO decoder selects device responses in parallel
because the peripheral address-to-response path limited the first two routes.
The 100 MHz peripheral route also missed QSPI return timing. The separate
83.333 MHz peripheral clock gives those inputs more time. The boot service
sets the UART divider for that clock.

## Routed design

Vivado 2025.2 routes the design for `xc7a200tsbg484-1` at 72.727 MHz. The
routed checkpoint reports +0.107 ns setup slack, +0.024 ns hold slack and
+3.000 ns pulse-width slack. It reports zero unclocked or unconstrained
internal endpoints and all 83,680 routable nets are routed. The design uses
60,049 LUTs, 38,142 registers, 49 block RAM tiles and 16 DSPs.

## Practice results

These are timer ticks per repeat from RTL simulation at a 100 MHz CPU clock.
All eight programs match Spike and report zero program failures.

| Program | RTL ticks |
| --- | ---: |
| coremark | 2,670,587 |
| crc32 | 4,355,176 |
| g723_enc | 245,831 |
| nettle-sha256 | 4,533,326 |
| pm | 99,491,250 |
| xgboost | 6,121,037 |
| cilksort | 730,523 |
| nw | 475,132 |

Scaling the RTL times by the CPU clock ratio gives an estimated geometric
mean speedup of 1.63× over the supplied reference times. The estimates are
1.86× for the six single-threaded programs and 1.08× for the two
multithreaded programs. This calculation treats workload time as scaling
with the CPU clock. Board measurements are pending.

## Verification

`practice/check.py --only files` passes on a clean copy of the starting
commit. Prism's duo
configuration check and lint, the revised MMIO decoder bench and 14 Python
cache-geometry tests pass. PlatformIO builds the RV32IMAC target application.
The optional Zba/Zbb ALU passes 13,620 vectors. All eight practice ELFs
link within the RV32IMAC target's RAM and stack budget. Memory-heavy
random programs match Spike on all four harts using the revised RTL. The four-hart
suite has passed its directed array case and component benches encountered so far.

Two initial local application simulation builds were killed by signal 9 with
12 compiler jobs. The cloud run uses two compiler jobs per model. The
routed result comes from cloud job 20. Full SoC regression, the remaining
random Spike comparisons, the clean bitstream rebuild (job 26) and an
independent byte comparison of the bitstream and checkpoint (job 27) are
pending. Board execution is unmeasured.
