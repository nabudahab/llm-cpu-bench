# Velocity • first routed checkpoint

Four two-wide, in-order RV32IMAFDB_Zicond_Zicsr_Zifencei harts share 256 KiB of RAM. Each has a 32 KiB instruction cache, a 64 KiB write-back data cache and a speculative read copy to reduce load stalls. The coherent interconnect handles one 64-bit line per transaction. The CPU predicts branches and returns and overlaps independent FP arithmetic. The boot service saves floating-point state across traps. The USB UART, SPI on JA and two GPIO devices use Prism's board bindings, including JC for the second GPIO. Use an SPI divider of at least 3.

Vivado 2025.2 routes at 62.992 MHz with 0.099 ns setup slack, 0.049 ns hold slack and 3.000 ns pulse width slack. Resources are 57,414 LUTs, 31,174 registers, 229 RAM tiles and 52 DSPs. All 83,311 routable nets are routed. The critical path runs through the floating-point register selection and write logic. The build uses the supplied clock search.

The files and programs steps of `practice/check.py` passed on a clean checkout. All eight programs matched Spike with zero failures. One repeat in full-system simulation at 100 MHz yielded the timer ticks below. Scaling to the routed clock and comparing with the supplied board times gives an estimated geometric mean of 2.64× overall, 3.55× single-threaded and 1.09× multithreaded.

| Program | Ticks at 100 MHz | Est. ms | Est. speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,875,314 | 29.77 | 1.89× |
| crc32 | 2,638,240 | 41.88 | 2.91× |
| g723_enc | 174,425 | 2.77 | 3.05× |
| nettle-sha256 | 1,912,475 | 30.36 | 4.46× |
| pm | 13,379,355 | 212.40 | 16.85× |
| xgboost | 3,124,758 | 49.61 | 1.59× |
| cilksort | 554,435 | 8.80 | 1.11× |
| nw | 461,952 | 7.33 | 1.07× |

This is an intermediate design. Configuration checks and lint passed. Known limitations include a missing floating-point package include in the isolated array fixture and incorrect exception priority for a misaligned FP load with FS disabled. I have no physical board. The complete Prism, random and rebuild checks are pending for this revision.
