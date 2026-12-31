# Practice programs

Eight of the scored programs, with the runner and build script that the scorer uses.

| Program | What it does |
| --- | --- |
| `coremark` | Lists, matrices, state machine, CRC |
| `crc32` | Checksum |
| `g723_enc` | Speech encoder |
| `nettle-sha256` | Hashing |
| `pm` | Pattern matching for radar signals |
| `xgboost` | Decision trees |
| `cilksort` | Multithreaded: parallel sort with tasks |
| `nw` | Multithreaded: sequence alignment with parallel loops |

Run these commands from the Prism directory. `SOC.toml` is your SoC manifest. It needs 128 KiB of RAM, and 8 KiB more for each hart beyond four. The linker checks that every program leaves room for its stacks: 24 KiB for a single-threaded program, 4 KiB for each thread of a multithreaded one.

```sh
python3 practice/bench.py sim --prism . --soc SOC.toml --flags="-O2"          # all eight
python3 practice/bench.py sim --prism . --soc SOC.toml --jobs 2 crc32 g723_enc # some of them
```

`sim` builds each program, runs it on Spike and then in RTL simulation through your boot service, as `make sim SOC.toml APP=...` does. A line reads `ok` when the program's own check passed and the CRC of its final data matches Spike. The time is in ticks of the machine timer. Prism's simulation runs the timer at 100 MHz whatever the CPU clock is, so one tick is 10 ns and the ticks already include the effect of `target_clock_mhz`.

`build` writes ELF files that load over the UART, and `spike` checks them without RTL. Both need `--target`, the `software-target.json` that `make check SOC.toml` or `make sdk SOC.toml` generates.

## Threads

A single-threaded program runs on hart 0 and the other harts stay in the boot service. A multithreaded program is compiled for the number of harts in your target file and starts one thread on each, once per run: it raises their software interrupts, and they then wait in RAM for work. `runner/threads.h` has the locks, barriers and semaphores, and `support/openmp/` has the part of OpenMP that GCC calls.

For a multithreaded program the CRC covers its results instead of all of its data, because locks and queues can end up different each time.

## Random programs and the rehearsal

`random_test.py` writes random programs for your instruction set, runs them on each hart in RTL simulation and compares the results with Spike. `check.py` rehearses the checks on a finished `submission/`, on a clean copy of the starting commit. Both explain themselves with `--help`.

```sh
python3 practice/random_test.py SOC.toml                                  # 20 programs
compute submit --repo -- python3 practice/random_test.py SOC.toml --count 200 --jobs 4 --seed 1000
compute submit --repo --input submission --timeout 28800 -- python3 practice/check.py
```

## The clock

`fmax.tcl` places and routes a system that `make synth SYSTEM.toml` has synthesized, sets the fastest CPU clock that the result meets, and writes `system.bit` and `routed.dcp`. Give the system a CPU clock 5 to 20 percent above what you expect to reach, so that the tools keep improving the slowest path. `build_example.sh` does both steps and is the pattern for `submission/build.sh`. The script exempts one thing from timing, Prism's reset release between clock domains, and explains why.

Vivado is on the cloud machines, so both steps run as a job:

```sh
compute submit --repo -- bash -c 'bash practice/build_example.sh "$COMPUTE_OUT"'   # prints the job's number, for example 1
compute wait 1
compute fetch 1 checkpoints/new
```

If it stops at a path that no CPU clock can fix, look there first: the SPI return path, for example, gets more time from a larger `min_divider` in the system manifest.

You do not have to use it. Any clock that meets timing is accepted.

## What is measured

The runner restores the program's starting data, calls the program and checks its result. That is one repeat. On the board it chooses a repeat count that lasts at least 10 seconds, sends a start byte, runs the repeats and sends a stop byte. The host times the interval between the two bytes. In simulation the default is one repeat; `--repeats` changes it.

The compiler flags are one line of `-O`, `-m` and `-f` options, applied to every file, including the runner. `-march` and `-mabi` come from the target file unless the line sets them. `bench.py` rejects the flags that the rules exclude. The runner turns on the floating-point and vector units when the flags use them.

## Reference times

One repeat on the reference system, built with `-O2`, measured on the board. The reference is four Base harts on the `atomic_snoop` fabric with 128 KiB of RAM at REFERENCE_CLOCK:

REFERENCE_TABLE

`pm` takes several minutes to simulate.

## Starting commit

The starting files are the commit tagged `start`. `practice/`, `checkpoints/` and `submission/` are ignored by Git, and so are the paths that Prism's `.gitignore` lists, such as `local/`.
