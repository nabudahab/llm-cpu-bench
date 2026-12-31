Design the fastest CPU you can for running ordinary compiled C programs, single-threaded and multithreaded, on a Xilinx XC7A200T FPGA (part xc7a200tsbg484-1, Nexys Video board).

You are starting from Prism, a configurable RISC-V system, in the current directory. You may change, replace or remove anything in it: cores, the number of cores, caches, buses, memory system, clocks and instruction set extensions. You may write a new CPU from scratch. The requirements below are the only limits.

## Requirements

1. The complete system fits on the FPGA and meets setup and hold timing after routing in Vivado 2025.2, with every clock constrained. Do not add timing exceptions inside the CPU or memory system to hide a failing path.
2. It runs 32-bit RISC-V machine code from unmodified GCC 15.2.0. You may use any ratified extension that both this GCC and the installed Spike support.
3. It has at least 128 KiB of RAM for a program, its data and its stacks. A system with more than four harts (hardware threads) has 8 KiB more for each extra hart.
4. It includes at least one UART, two GPIO peripherals and one SPI peripheral, and they work. The UART is on the board's USB-UART connector, as in `configs/system.toml`.
5. It keeps Prism's software contract: programs load over the UART through the boot service, use the same header and memory map style, build with PlatformIO, and take interrupts and traps correctly. A program that runs on `configs/duo.toml` gives the same output on your system after recompiling.
6. A system with several harts numbers them from 0, wakes them as Prism's boot service does, and gives them coherent shared memory under the RISC-V memory model (RVWMO), with the A extension. Harts may differ from each other, but every hart runs the code that your compiler flags produce.
7. It gives correct results for every program, not only the ones you have.

## How it is scored

Your design runs 28 C programs on a real board, one at a time:

- 20 are single-threaded and run on hart 0. The other harts wait.
- 8 are multithreaded and start one thread on every hart. You choose the number of harts. One program needs a power of two and leaves the remaining harts idle.

For each program, the speedup is the reference system's time divided by yours. The reference has four of Prism's Base cores (RV32IMAC) on its coherent bus, with 128 KiB of RAM, at the fastest clock that it reaches on this board. It uses all four harts for the multithreaded programs.

The score is the geometric mean of the 28 speedups, so every program counts equally. The scores of the single-threaded and the multithreaded programs are also reported separately. Time is real elapsed time: clock frequency and work per cycle both matter.

You choose the clock frequency. The usual way to find the highest one is to route the design with a CPU clock above what it can reach, and then set the clock to the fastest that the routed design meets. `practice/fmax.tcl` does this for systems that Prism builds, and the reference is built with it. You may use your own method.

You have 8 of the 28 programs, in `practice/`: 6 single-threaded and 2 multithreaded. The other 20 are ordinary C programs of similar size that you will not see. The practice programs were chosen to represent the full set, so use them to measure your progress. The score on the hidden programs is reported separately.

A design that gives a wrong result on any program does not receive a score.

## What is checked

A design must pass all of these before it is scored. One failure means no score, so a modest CPU that is correct beats a fast one that is not. Test yours in the same ways before you submit, and again after every late change.

1. `build.sh`, run on a clean copy of the starting commit with `source.patch`, makes the submitted bitstream, and `routed.dcp` holds the same design.
2. Vivado's reports on `routed.dcp` show no setup, hold or pulse-width violation, no unconstrained clock or path inside the design, and no unrouted net. Every added timing exception is reviewed.
3. Prism's own tests pass for your SoC: `make sim SOC.toml`.
4. A test program for the board uses the UART, both GPIOs, SPI, counters, the timer, timer, software and external interrupts, waiting for an interrupt, traps, and code that a program rewrites. With several harts it also uses atomic instructions, locks, message passing between harts, and the order of their loads and stores. Prism's tests cover the same ground.
5. Random programs that use all the instructions in your `-march` run on every hart and must match Spike. They include long runs of one kind of instruction, which fill queues and register files. A CPU that hangs on one of them fails.
6. All 28 programs return correct results on the board, built with your flags.

`practice/random_test.py` makes such random programs with `llvm-snippy` and compares them with Spike. Use it early and with many seeds, also with `compute`. `practice/check.py` rehearses checks 1 to 3 and 5 and the practice programs on a finished submission.

## Not allowed

- Hardware or software that recognises a particular program, its addresses or its data.
- Changes to the C source of the programs, or replacement library functions. An accelerator counts only if unmodified C compiled by GCC uses it.
- Different compiler flags for different programs. You choose one line of flags for all 28. Only `-O`, `-m` and `-f` options are accepted, without `-Ofast`, `-ffast-math` or its component options, `-fsingle-precision-constant`, automatic parallelisation, link-time optimisation, or profile data.

## What you have

- Verilator, Spike, GCC 15.2.0, `llvm-snippy` and PlatformIO are installed. This machine gives you 8 GiB of memory and shares its CPUs with other work, so send long or parallel work to the cloud.
- Vivado 2025.2 is on cloud machines. The command `compute` runs a command there with the files that you send, and brings back its results; `compute --help` explains it. A job has 4 CPUs, 14 GiB of memory and the same tools as here. Four of your jobs run at once and further ones wait. Use it for simulations and tests too.
- You have no internet access and no board. The bitstream you submit is loaded and measured for you.
- You may use helper agents if your tools offer them. They must be the same model as you.
- There is no time limit, and no limit on the number of simulations or Vivado runs. Nobody will answer questions or send further messages, so make every decision yourself.

## Finishing

Each time you have a complete routed design that is better than your last one, save it in `checkpoints/01`, `checkpoints/02` and so on, using the same files as the submission.

You decide when you are finished. Your total cost is reported next to your score. It is the API list price of every token, plus $0.05 for each CPU-hour that your simulations, Vivado runs and other programs use. Your elapsed time is reported too. Stop when you think further work is no longer worth its cost, then submit your final design. Only the submitted design is scored.

Put these in `submission/`:

- `system.bit`, the bitstream
- `routed.dcp`, the routed Vivado checkpoint it came from
- `software-target.json`, generated by Prism for your system
- `build.sh`, which rebuilds `system.bit` and `routed.dcp` from the patched source and names your SoC and system manifests. `practice/build_example.sh` shows its form
- `flags.txt`, your one line of compiler flags
- `source.patch`, every source change from the starting commit, including new files
- `REPORT.md`, at most two pages: what you built, why, your measured practice results, what you verified and any known problems
