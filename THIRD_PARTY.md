# Third-party programs

This repository's own code and the submitted CPU designs are under the [Apache License 2.0](LICENSE). The practice programs come from other projects and keep their own licences. The licence texts are beside the programs, or in [`benchmark/suite/licenses/`](benchmark/suite/licenses/).

Paths are in `benchmark/suite/programs/`. "Changed" means that our copy differs from the original; the file says so at the top.

| Program | Origin | Copyright | Licence |
| --- | --- | --- | --- |
| `practice/cilksort`, changed | BOTS, from MIT Cilk | Barcelona Supercomputing Center, UPC, MIT, Matteo Frigo | GPL 2 or later |
| `practice/coremark` | CoreMark | EEMBC | Apache 2.0, with EEMBC's trademark terms |
| `practice/crc32` | Embench-IoT | Gary S. Brown, Embecosm, University of Bristol | GPL 3 or later |
| `practice/g723_enc` | TACLe-bench | Sun Microsystems | Unrestricted use, see `license.txt` |
| `practice/nettle-sha256` | Embench-IoT, from GNU Nettle | Niels Möller, Embecosm | GPL 3 or later |
| `practice/nw`, changed | Rodinia 3.1 | University of Virginia | BSD 3-clause |
| `practice/pm` | TACLe-bench | Massachusetts Institute of Technology | BSD 3-clause |
| `practice/xgboost` | Embench-IoT | Zachary Susskind, Konrad Moron | GPL 3 or later |
| `../support/embench` | Embench-IoT | Embecosm, University of Bristol | GPL 3 or later |

The commits are in [`benchmark/BENCHMARKS.md`](benchmark/BENCHMARKS.md).

## Hidden programs

The 20 hidden programs of round 1 are not in this repository, and neither are their names. They come from public collections of C programs. [BENCHMARKS.md](benchmark/BENCHMARKS.md#hidden-programs) says why, and how to ask for them.

## Compiled programs

The runner and the small OpenMP library that we link into each program are under Apache 2.0. A compiled program that contains GPL code is under the GPL as a whole; version 3 is the one that fits Apache 2.0.

CoreMark is a trademark of EEMBC. The speedups here are not CoreMark scores.
