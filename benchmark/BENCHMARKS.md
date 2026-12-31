# Benchmark programs

28 C programs: 20 single-threaded and 8 multithreaded. All are existing public benchmarks. The agents get eight of them, the practice programs. The other 20 stay hidden.

## Practice programs

| Program | Source | What it does | Mainly stresses |
|---|---|---|---|
| `coremark` | [CoreMark](https://github.com/eembc/coremark) `96a71e47` | Lists, matrices, state machine, CRC | Mixed, many branches |
| `crc32` | [Embench-IoT](https://github.com/embench/embench-iot) `09c2ed8c` | Checksum | Short dependent loop, table loads |
| `g723_enc` | [TACLe-bench](https://github.com/tacle/tacle-bench) `c6a0d73e` | Speech encoder | Branches, short integer arithmetic |
| `nettle-sha256` | Embench-IoT | Hashing | Instruction fetch, long straight code |
| `pm` | TACLe-bench | Pattern matching for radar signals | Floating point |
| `xgboost` | Embench-IoT | Decision trees | Data cache misses, unpredictable branches |
| `cilksort` | [BOTS](https://github.com/bsc-pm/bots) `2607a69` | Sorts 8,192 integers, merging in parallel | Recursive tasks over shared arrays |
| `nw` | [Rodinia](https://github.com/yuhc/gpu-rodinia) `9c10d3e`, a mirror of version 3.1 | Aligns two sequences of 96 letters | Parallel loops along the diagonals of a table |

The last two are multithreaded: they start one thread on every hart. The source is in `suite/programs/practice/`, and [THIRD_PARTY.md](../THIRD_PARTY.md) has the licences.

## Hidden programs

The results call them `hidden-01` to `hidden-20`, in random order. The first 14 are single-threaded. Their names are not published, because a later model could learn them in training and then be tested on them. Every model's speedup on each one is in [`runs.json`](../results/round-1/runs.json), so all scores can be worked out again.

**To get the list,** for example to check the results, ask the author through this repository's issues. Please do not post it.

**The list cannot change afterwards.** It is in a file with the programs' names, a hash of each one's source and a random salt. This is the SHA-256 of that file:

```
f8dd8b6cb06a0b5df751cc2e9bd7459fc3d47af91157fdec0266371dbb8ab24a
```

Whoever gets the file can check it with `sha256sum`. When a later round replaces these programs, the file will be published.

The models can still know the programs themselves, because their source is public. The prompt says only that they are ordinary C programs of similar size.

## How the single-threaded programs were chosen

1. 79 programs were considered, plus CoreMark. They were compiled with GCC 15.2.0 (`-O2`, RV32IM) and run on Spike.
2. Programs that were very short, near-duplicates or too large were removed, leaving 42.
3. For each one, the instruction mix, branch behaviour, cache misses, memory footprint and estimated speed on eight CPU sketches were measured. Clustering grouped them into 20 kinds of behaviour, and one program was taken from each.
4. Every six-program set containing CoreMark and one floating-point program was compared with the other 14 programs. The practice set is the closest match.

The CPU sketches are simple timing models: short and deep pipelines, one to four instructions per cycle, in-order and out-of-order, with different caches. They are not real CPUs.

| Largest gap in average speedup, the 6 practice programs against the 14 hidden ones | |
|---|---|
| Eight sketches used to choose the set | 3.2% |
| Six other sketches, not used to choose it | 7.7% |
| Median of all sets containing CoreMark, on those six | 30.7% |
| CoreMark alone, on those six | 43.1% |

## How the multithreaded programs were chosen

Nine programs were made to run on Prism, with integer or repeatable results so that a CRC can check them. Eight were kept so that each has a different way of sharing work, such as tasks, loops, barriers, locks and irregular access.

This choice rests on reading the programs, not on the kind of clustering used for the other 20. How well the two practice programs predict the six hidden ones has not been measured.

## Running them

- The programs were made to fit in 128 KiB and to run without files or a command line. The header of each changed file lists its changes.
- Two small layers in `suite/` replace an operating system. `runner/threads.c` starts one thread per hart and provides locks, barriers and semaphores. `support/openmp/` provides the part of OpenMP that GCC calls for parallel loops, tasks and critical sections. Contestants get both and cannot change them.
- Some programs change their own data and would fail on a second run. The runner restores each program's starting data before every repeat.
- All 28 programs pass at `-O2` on the four-hart reference on the Nexys Video, and on one Hazard3 core, with the same results as Spike.
- The multithreaded programs give the same results on Spike with 1, 2, 3, 4, 8 and 16 harts, at `-O1`, `-O2` and `-O3`. Systems with more than four harts need 8 KiB more RAM for each extra hart.
- `xgboost` accepts any answer in its own check at this problem size, so the runner puts each Embench program's result into the data that the CRC covers.

## Limits

- The set covers small embedded programs. It does not cover operating systems or large memory.
- Few of the programs use floating point. The sketches do not model a floating-point unit, so the 7.7% figure does not cover designs that add one.
