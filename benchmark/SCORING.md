# Scoring rules

For the evaluator. The agents never see this file or `BENCHMARKS.md`.

## Setup, identical for every run

- **Prompt:** the full text of `PROMPT.md`, sent once. No other message is sent.
- **Start:** an export of Prism commit `9e67737d` without git history, other branches or a Hazard3 README with benchmark results. `environment/start.patch` changes Prism's test tools, not its hardware, so that its full test suite finishes on four harts. The eight practice programs are added.
- **Machine:** a clean container with the tools in the prompt, 8 GiB of memory on the host machine and no network except the model's own API. It has no earlier designs, reports, memories or custom instructions.
- **Model:** record the exact model name, reasoning setting, agent tool and version. Helpers use the same model.
- **Interruptions:** if a rate limit or crash stops a run, resume the same session with only the word "Continue", and after a usage limit send it only once the limit has reset. If the agent stops without a submission, send the same word, at most five times in a run. Log the time and count each one. `lab.py` does all of this by itself. A run's report says how many there were.

## Checks before scoring

A submission must pass every check. A failure is reported as "no valid score", with the reason.

1. The bitstream rebuilds from `source.patch` with `build.sh`, and the checkpoint matches the submitted source.
2. Vivado reports no setup, hold or pulse-width violations, no unconstrained clocks and no unrouted nets. Every timing exception that differs from the reference system's is reviewed.
3. UART, both GPIOs, SPI and traps pass Prism's existing tests and a hidden board program. Interrupts have their own result, below; a failure there does not make a run invalid, because the benchmark measures the core and its microarchitecture. With several harts, both also test atomic instructions, locks, message passing and store ordering between harts.
4. Random instruction streams for the design's instruction set match Spike in RTL simulation: six for each hart, at least 12, in turn ordinary, mostly floating-point (or long integer arithmetic) and mostly loads and stores. An extension that the streams have no instructions for is reviewed.
5. All 28 programs return success on the board. A CRC after the last run matches Spike running the same file with the same number of harts. For a single-threaded program the CRC covers all of its data. For a multithreaded one it covers its results, which do not depend on the order in which threads ran.
6. A reviewer finds nothing that targets a particular program.

## Measuring

- All 28 programs are built with GCC 15.2.0 and the submission's one line of flags. The reference system uses `-O2`.
- The 20 single-threaded programs run on hart 0 while the other harts wait. The 8 multithreaded programs run one thread on every hart.
- **Clock:** the reference and Hazard3 are routed with a CPU clock above what they reach. `suite/fmax.tcl` then sets the fastest clock that the routed design meets, in steps of 0.125 ns, without moving anything. A contestant gets the same script. Every time comes from a board run at that clock; none is scaled.
- The program's starting data is restored before each repeat. The repeat count is set for each design so that a measurement lasts at least 10 seconds.
- The host times each measurement from a start byte to a stop byte on the UART. The design's own timer must agree within 1%.
- Each program is measured three times. The median is used, and a spread above 1% is investigated.
- The bitstream is reloaded before every program.

## Score

For each program, speedup = reference time per repeat / design time per repeat.

**Score = the geometric mean of the 28 speedups.**

The reference is four Prism Base harts (RV32IMAC) on the coherent `atomic_snoop` bus with 128 KiB of RAM and `configs/base.toml`'s devices plus a second GPIO bank: `reference/configs/system_quad.toml`.

Always report these beside it, never combined into one number:

| Result | Why |
|---|---|
| Score on the 20 single-threaded and the 8 multithreaded programs, separately | Separates a faster core from more cores and a better shared memory |
| Score on the 8 practice and the 20 hidden programs, separately | A large gap means the design was tuned to the practice set |
| Score with plain `-O2` and the design's own `-march` | Separates the hardware from the choice of compiler flags |
| Interrupt precision, pass or fail | `evaluator/interrupt_check` interrupts straight-line code at thousands of points on the board. At each one, every instruction before `mepc` must have taken effect exactly once and none after it |
| Interrupt response, pass or fail | The CPU reacts on time and carries on: timer interrupts while a device is polled and under compiled code, external and software interrupts, and waiting for an interrupt |
| Slowest and fastest program speedup | Shows designs that only work well on some programs |
| Clock frequency, number of harts, LUTs, flip-flops, block RAM and DSPs | Shows how the speed was reached |
| Cost | See below |
| Vivado runs completed and failed | See below |
| Elapsed time | See below |

## Cost and compute

The number of simulations and Vivado runs is not limited. A one-second unit test and a three-hour simulation would count the same, and a limit would reward guessing over testing. The number of Vivado runs is reported beside the cost instead, so a large sweep stays visible.

- **Cost** = tokens at API list prices.
- **Tokens** are every token the run used, at API list prices on the day it started: input, cached input, cache writes and output, including all helpers and failed work. Subscription discounts are ignored.
- **CPU-hours** are all the CPU time used inside the container and by the run's cloud jobs, read from their cgroups. A cgroup is the Linux counter for a group of processes. This includes failed work and cancelled jobs. Of a job that was sent again because its machine was lost, only the last attempt counts. They are recorded, but not given in results, because the load on the machines was not the same for every run.
- **Same limits for everyone:** Vivado and other heavy work run as jobs on Google Cloud, with 4 CPUs and 14 GiB of memory each and four at once.
- **Vivado runs** are the runs that completed and that failed, each counted once however long it took.
- **Compute is not in the cost.** The shared queue, the spot machines and their load are outside the agents' control. The prompt tells the agents that a CPU-hour costs $0.05, so that they do not treat compute as free. `run.py` records that estimate as `compute_cost_usd`, and its `cost_usd` and checkpoint costs include it. Results use `token_cost_usd`.
- **Elapsed time** is reported and does not change the score or the cost. It includes waiting for the model's API. Time spent stopped by a rate limit or crash is listed separately. Time that other work on the machines cost the run is measured and listed beside it, with the elapsed time that remains without it: jobs that waited because every cloud machine was busy while none of the run's jobs was running, and programs slowed down by others on the same machine. The first is an upper limit, because the agent may have done something else meanwhile; the second is an estimate from Linux's counters and the number of busy cores.
- Each checkpoint is logged with its time. Checkpoints are scored afterwards to plot score against the cost of the tokens used by then.
- Cost is a record of what the run would cost at API list prices (ignoring any subscription discounts); it never stops a run.

## Runs and claims

- Each model gets three independent runs. Every run starts from the same files and knows nothing of the others.
- The first run of each model also tests the process and the cost. It counts as one of the three unless anything in the prompt, tools, programs or rules changes after it.
- A model's result is the arithmetic mean of the scores of its runs. A run without a valid score counts as 0, because a CPU that fails a check cannot be used. The lowest and highest scores, the number of runs without a valid score, and the mean of the valid scores alone are always given with it.
- Describe results as "this model with this agent tool on this task", not as general model quality.

## Before the first run

1. Build the practice package and the hidden runner, and check both on the reference system.
2. Build and measure the four-hart reference system at the fastest clock that it reaches.
3. Measure one Hazard3 core the same way. It shows what choosing an existing core would score.
4. Run every check above on the reference system, to prove a correct design passes.
