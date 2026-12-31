# Tandem: six dual-issue RV32IMAFD harts at 119.4 MHz

## What I built

| Part | Choice |
| --- | --- |
| Harts | Six identical `tandem` cores, `source/core_tiles/tandem` |
| ISA | `rv32imafd_zicsr_zifencei_zicond_zba_zbb_zbs`, ABI `ilp32d` |
| Pipeline | F, queue, D, I, R, X, Y, W; two instructions per cycle in program order |
| Memory | 144 KiB RAM; every hart reads its own copy, all stores go to every copy in one global order |
| Peripherals | UART on USB, GPIO A, GPIO B (Pmod JC), SPI and the rest of `configs/duo.toml` |
| Clock | 119.403 MHz CPU, setup slack 0.083 ns, hold slack 0.012 ns after routing |
| Size | 94,317 LUTs (70 %), 250 block RAM tiles (68 %), 126 DSPs (17 %) |

The manifests are `configs/tandem.toml` and `configs/tandem_system.toml`.

**Why this shape.** Block RAM and logic are both about 70 % full with six harts. Reading a private RAM copy means a load never misses or waits for another hart, so there is no data cache and no coherence protocol. Each lane has an ALU before and after the load stage, so a loaded value costs a dependent ALU instruction no extra cycle. A branch target buffer with history-based direction prediction feeds two instructions per cycle.

**Floating point** has single and double precision in hardware. GCC fuses most sums and products, so latency to a dependent instruction limits such code. I shortened the fused multiply-add from eight to six cycles by anticipating the leading one beside the addition. My FP kernels and `pm` need 19 % fewer cycles (geometric mean), integer programs are unchanged, and the clock fell by 1.5 % from checkpoint 01 (121.2 MHz).

**Flags:** `-O3 -funroll-loops` with 8-byte alignment of functions, loops and jumps, and `-mbranch-cost=3`.

## Practice results

**These are cycle counts from RTL simulation, converted to the routed clock. I had no board, so nothing here is a hardware measurement.** The reference is the given one: four Base harts at 103.9 MHz, `-O2`.

| Program | Speedup | Program | Speedup |
| --- | --- | --- | --- |
| coremark | 4.24 | pm | 102.9 |
| crc32 | 6.03 | xgboost | 3.33 |
| g723_enc | 7.33 | cilksort (6 threads) | 5.40 |
| nettle-sha256 | 9.37 | nw (6 threads) | 8.22 |

Geometric means: single-threaded 9.2, multithreaded 6.7, all eight 8.5. `pm` is an outlier because the reference has no FP hardware; without it the mean is 5.9, which is the better guide for integer programs.

## What I verified on the submitted RTL

- `practice/check.py`: all five steps pass, including the identical bitstream from a clean build.
- `make sim configs/tandem.toml` passes with 12 coverage warnings. `make sim` for `configs/duo.toml` and `configs/base.toml` also passes; duo skips the memory-ordering tests that need more than two harts.
- Random programs against Spike: all 4,324 match. 3,500 ordinary programs and 600 with random interrupts ran on a one-hart model, 24 on a six-hart model, and 200 on the full SoC's RTL with varying harts and instruction mixes.
- The multiply-add, short operations and divider against SoftFloat: 16 million operations, no mismatch.
- A 300-round six-hart program with loopback on SPI and GPIO: traps, all interrupt kinds, WFI, atomics, locks, memory-ordering tests and rewritten code.
- Unit benches for the FPU and 11 other core modules.
- Framework Python tests: 67 of 68 modules pass. `test_uart_upload` fails here because PySerial is not installed.

**Not verified:** anything on a real board, including the UART upload and the pads.

## Checks I changed

- `system_tb_address.svh` expects fixed RAM latencies. On a mirrored RAM a store first gets its place in the global order, so the latency is left unchecked there. Data is still checked, and other SoCs keep the original numbers.
- The `system_tb` program, coherent and tile-array cases read every retirement record of a cycle, because Tandem retires two instructions. They make the same assertions on each record. `stream_compare.py`, `memory_model.py` and `spike_reference.cpp` compare all 8 bytes of a double-precision access.
- No other check is relaxed.

## Known problems and limits

- **Little timing margin beyond Prism's standard 0.2 ns clock uncertainty.** The slowest paths are spread over the ALU bypass, RAM read, fetch and multiply-add, so no single fix would raise the clock much. Nine routes of this netlist gave between 101.3 and 119.4 MHz with different strategies, so changing any source may lower the clock.
- **One timing exception**, the same as in `practice/fmax.tcl`: the reset release between clock domains. Nothing in the CPU or memory system is exempt.
- **GCC's libraries for this `-march` are built without M**, so 64-bit division, `qsort` and `rand` multiply and divide in software. A `-march` with `zalrsc` instead of `a` links faster ones, but slows the multithreaded programs by 0.8 to 1.8 %.
- `ebreak` sets `mtval` to 0 like the Base core, where Spike reports the pc.
- `tandem_core`, its CSR, slow and reporter units, the FPU submodules and the RAM bank modules have no bench of their own. They are tested through the FPU bench and the full SoC.
- Verilator 5.020 miscompiles one constant bit-operation pattern; my own fast model needs `-fno-const-bit-op-tree`.

Checkpoints: `01` is the longer multiply-add at 121.2 MHz, `02` is this design.
