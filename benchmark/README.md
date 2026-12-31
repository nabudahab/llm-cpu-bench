# The benchmark

The code that runs a model, checks its CPU and times it on an FPGA. The code also has a second track, `codesign`, for hardware and software designed together. It is not published yet. The rules are in `PROMPT.md` (what contestants see) and `SCORING.md`; the C programs are described in `BENCHMARKS.md`. The 20 hidden programs are not published; without them, the evaluator works with the eight practice programs. The starting hardware repository is [Prism](https://github.com/nabudahab/Prism) at commit `9e67737d`.

## Layout

| Folder | What it holds |
| --- | --- |
| `suite/` | The eight practice programs, the runner that repeats and times them, `bench.py`, `random_test.py`, `check.py`, `make_practice.py` and `fmax.tcl` |
| `reference/` | Reference system manifests (`configs/`) and `build.sh` to build their bitstreams |
| `environment/` | Container image builder (`build_image.sh`), starting-tree builder (`build_start.sh`), API tunnel/proxy (`tunnel.py`, `api_proxy.py`), compute relay (`jobs.py`), `run.py`, `lab.py`, `t3_bridge.py` and `selftest.py` |
| `evaluator/` | Scoring pipeline (`evaluate.py`), RTL and board runners (`rtl_stage.py`, `board_job.py`), random stream generator (`random_streams.py`), hidden hardware checks (`board_check/`, `interrupt_check/`) and four test fixtures (`fixtures/`) |

## How a run works

A contestant works inside an isolated `bwrap` container holding only the container root filesystem, a clean copy of Prism without git history (`environment/start/`, built by `build_start.sh`), and the eight practice programs. The container has no network interface except loopback.

- **Model access:** Claude Code, Codex and Antigravity connect only to their own API hosts through `environment/tunnel.py` (which logs refused hosts without decrypting traffic). OpenCode and Pi talk through `environment/api_proxy.py`, which injects API keys outside the container and blocks other models and web search.
- **Heavy compute:** Inside the container, `compute` (`environment/container/compute`) talks over a Unix socket to `environment/jobs.py`, which forwards up to four concurrent jobs (4 CPUs, 14 GiB RAM each) to a private job queue where Vivado 2025.2 runs inside the same locked container (`environment/container/job.py`).
- **Accounting:** `environment/run.py` records token counts from agent logs or proxy logs (priced at public list prices from `models.dev` on the day the run was prepared), container and job CPU time from Linux cgroups, Vivado run counts, checkpoints, and slowdown from co-scheduled work (`environment/slowdown.py`).
- **Supervision:** `environment/run.py` prepares, starts, resumes and inspects individual runs (`run.py --help`). `environment/lab.py` freezes a round's commit and container image and supervises multi-run rounds, automatically resuming after usage limits or interruptions (`lab.py --help`). `environment/t3_bridge.py` optionally exposes the same isolated runner to T3 Code over ACP.

## How a submission is scored

Each step stores its outputs in `WORK` and can be repeated independently (`evaluator/evaluate.py --help`):

```sh
E=evaluator/evaluate.py
$E prepare RUN/workspace/submission WORK    # apply source.patch, verify target & flags, build 28 ELFs, run Spike
$E rtl WORK                                 # random instruction streams + hidden board_check in RTL simulation
$E submit WORK                              # queue Vivado checkpoint audit/rebuild and Prism's test suite
$E board WORK --board-approved              # queue all 28 programs (-O2 and own flags) + interrupt_check on the board
$E collect WORK                             # fetch completed queue jobs
$E report WORK --reference REFERENCE_WORK --run RUN --review REVIEW.json
$E summary WORK1 WORK2 WORK3                # mean and range across runs of one model
```

`report` awards a valid score only when every check in `SCORING.md` passes (clean timing and routing, reproducible bitstream matching `routed.dcp`, peripherals and shared-memory checks, random instruction streams matching Spike, all 28 programs matching Spike on the board, and reviewer sign-off in `REVIEW.json`).

`evaluator/fixtures/` contains four test patches using `fixtures/build.sh`: `reference.patch` (valid), `hazard3.patch` (single Hazard3 core), `broken.patch` (arithmetic shift bug, must fail) and `incoherent.patch` (cache coherence bug, must fail).

## Reference systems

Build the reference bitstreams with `reference/build.sh system_quad` or `reference/build.sh system_hazard3`. Both are synthesized above their achievable clock, then `suite/fmax.tcl` places, routes and selects the highest clock that meets timing.

- **`system_quad` (reference):** four Prism Base harts (RV32IMAC) on the coherent `atomic_snoop` bus, 128 KiB RAM, UART, SPI and two GPIO banks.
- **`system_hazard3`:** one Hazard3 core with the same memory and peripherals.

Measured on a Digilent Nexys Video with all 28 programs compiled at `-O2` (both pass every program):

| | Reference, 4 harts | Hazard3, 1 hart |
| --- | --- | --- |
| CPU clock | 103.90 MHz | 51.28 MHz |
| Score, 28 programs | 1.000 | 0.555 |
| 20 single-threaded programs | 1.000 | 0.660 |
| 8 multithreaded programs | 1.000 | 0.360 |
| 8 practice programs | 1.000 | 0.564 |
| 20 hidden programs | 1.000 | 0.552 |

## What you need to reproduce runs

Base requirements: a Linux host with `bwrap` (bubblewrap), `systemd-run`, `squashfs-tools`, Xilinx Vivado 2025.2, a Digilent Nexys Video (XC7A200T) board for board scoring, a checkout of [Prism](https://github.com/nabudahab/Prism) at commit `9e67737d`, and the pinned toolchains listed in `environment/versions.sh` (xPack RISC-V GCC 15.2.0, Spike, Verilator 5.020, `llvm-snippy`, PlatformIO 6.1.18).

Four parts depend on local infrastructure and must be adapted or replaced to run end to end:

1. **The queue command (`compute`).** `environment/jobs.py`, `evaluator/evaluate.py` and `reference/build.sh` submit heavy jobs (Vivado, simulations, board runs) to a private job queue CLI expected at `~/.local/bin/compute` (supporting `submit`, `list --json`, `logs`, `fetch`, `cancel`, `workers --json`). `evaluator/evaluate.py` also invokes a helper script (`BENCH_PRISM_RUNNER`, default `~/.local/bin/prism-runner`) to run Prism's test suite on a worker. Replace these with your own batch queue or run Vivado and simulations directly on your build host.
2. **The board programmer.** `evaluator/board_job.py` loads bitstreams with `openFPGALoader -c digilent_b` and uploads ELFs over the Nexys Video USB-UART. Set `BOARD_SERIAL_PORT` (default: first `/dev/serial/by-id/usb-FTDI_*` device, else `/dev/ttyUSB0`) and adjust the programmer command if using a different cable or tool.
3. **The containers.** Run `environment/build_image.sh` (paths in `environment/versions.sh` can be overridden via environment variables) to build the Ubuntu 24.04 root filesystem and `job.sqsh`, and `environment/build_start.sh [cpu|codesign]` (with `PRISM=/path/to/prism`) to create the starting workspaces. `bwrap` requires unprivileged user namespaces; on Ubuntu 24.04+, ensure your shell or wrapper has an AppArmor profile permitting `userns`. Run `environment/selftest.py` to verify container isolation, proxies, relay logic and cost accounting without calling a live model.
4. **The agent sign-ins.** You provide them. Put the sign-in file of Claude Code, Codex or Antigravity in a folder and name the folder in `BENCH_LOGINS` (`environment/signin.py`); check that your provider's terms allow unattended runs with it. OpenCode and Pi use API keys from `opencode auth login` (`~/.local/share/opencode/auth.json`) or the provider's standard environment variable.
