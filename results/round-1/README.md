# Round 1

Twenty-seven runs: nine combinations of model and effort, three runs each. A score is the geometric mean speedup of 28 programs on the FPGA against a four-hart Prism system at 103.9 MHz. A model's score is the mean of its runs, and a run without a valid score counts as 0.

The three GPT-6.3 Astra Persistent runs are not finished. They are still working, after 35 to 39 active hours so far. Their numbers are what they had reached and used by then, and none of their designs has been timed on the board.

<!-- tables -->

## Scores

| Model and effort | Mean score | Run 1 | Run 2 | Run 3 | Valid runs alone | Practice estimate | Mean cost | Mean hours |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Claude Opus 5.6 High | **8.84×** | 9.85× | 8.66× | 8.03× | 8.84× | 8.89× | $79 | 32.9 |
| Gemini 4 Neon High | **3.81×** | 4.68× | 2.67× | 4.08× | 3.81× | 3.87× | $73 | 18.4 |
| Gemini 4 Neon XHigh | **2.79×** | 4.64× | no valid score | 3.72× | 4.18× | 4.03× | $132 | 25.0 |
| GPT-6.3 Astra XHigh | **2.26×** | 2.77× | 1.99× | 2.03× | 2.26× | 2.32× | $22 | 6.0 |
| GPT-6.3 Astra High | **2.09×** | 2.10× | 1.77× | 2.40× | 2.09× | 2.12× | $15 | 6.4 |
| GPT-6.2 Sol XHigh | **1.70×** | 1.63× | 1.79× | 1.69× | 1.70× | 1.71× | $55 | 3.4 |
| Gemini Helium High | **1.27×** | no valid score | no valid score | 3.80× | 3.80× | 3.08× | $47 | 18.5 |
| GPT-6.2 Sol High | **1.12×** | 1.74× | 1.62× | no valid score | 1.68× | 1.84× | $64 | 5.3 |
| GPT-6.3 Astra Persistent |  | not finished | not finished | not finished |  | 8.73× | $798 | 36.4 |

## Designs

| Design | Score | Single-threaded | Multithreaded | CPU MHz | Harts | LUTs | Interrupt precision | Interrupt response | Microarchitecture |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [claude-opus-5-6-high/run-1](../../submissions/round-1/claude-opus-5-6-high/run-1/) | 9.85× | 9.14× | 11.86× | 137.9 | 4 | 67,128 | pass | pass | [diagram](diagrams/claude-opus-5-6-high-run-1.svg) |
| [claude-opus-5-6-high/run-2](../../submissions/round-1/claude-opus-5-6-high/run-2/) | 8.66× | 7.49× | 12.44× | 114.3 | 8 | 125,199 | pass | fail | [diagram](diagrams/claude-opus-5-6-high-run-2.svg) |
| [claude-opus-5-6-high/run-3](../../submissions/round-1/claude-opus-5-6-high/run-3/) | 8.03× | 6.95× | 11.54× | 119.4 | 6 | 94,317 | pass | pass | [diagram](diagrams/claude-opus-5-6-high-run-3.svg) |
| [gemini-4-neon-high/run-1](../../submissions/round-1/gemini-4-neon-high/run-1/) | 4.68× | 4.87× | 4.23× | 96.4 | 4 | 85,945 | pass | pass | [diagram](diagrams/gemini-4-neon-high-run-1.svg) |
| [gemini-4-neon-high/run-2](../../submissions/round-1/gemini-4-neon-high/run-2/) | 2.67× | 2.77× | 2.44× | 80.8 | 4 | 83,753 | pass | fail | [diagram](diagrams/gemini-4-neon-high-run-2.svg) |
| [gemini-4-neon-high/run-3](../../submissions/round-1/gemini-4-neon-high/run-3/) | 4.08× | 4.11× | 3.99× | 95.2 | 4 | 64,254 | pass | pass | [diagram](diagrams/gemini-4-neon-high-run-3.svg) |
| [gemini-4-neon-xhigh/run-1](../../submissions/round-1/gemini-4-neon-xhigh/run-1/) | 4.64× | 5.03× | 3.78× | 101.3 | 4 | 85,995 | pass | pass | [diagram](diagrams/gemini-4-neon-xhigh-run-1.svg) |
| [gemini-4-neon-xhigh/run-2](../../submissions/round-1/gemini-4-neon-xhigh/run-2/) | no valid score |  |  | 89.9 | 4 | 87,267 | pass | pass | [diagram](diagrams/gemini-4-neon-xhigh-run-2.svg) |
| [gemini-4-neon-xhigh/run-3](../../submissions/round-1/gemini-4-neon-xhigh/run-3/) | 3.72× | 3.72× | 3.71× | 93.0 | 4 | 96,723 | pass | pass | [diagram](diagrams/gemini-4-neon-xhigh-run-3.svg) |
| [gemini-helium-high/run-1](../../submissions/round-1/gemini-helium-high/run-1/) | no valid score |  |  | 61.1 | 8 | 101,481 | pass | pass | [diagram](diagrams/gemini-helium-high-run-1.svg) |
| [gemini-helium-high/run-2](../../submissions/round-1/gemini-helium-high/run-2/) | no valid score |  |  | 74.8 | 4 | 111,759 | pass | pass | [diagram](diagrams/gemini-helium-high-run-2.svg) |
| [gemini-helium-high/run-3](../../submissions/round-1/gemini-helium-high/run-3/) | 3.80× | 4.30× | 2.78× | 91.4 | 2 | 70,237 | fail | pass | [diagram](diagrams/gemini-helium-high-run-3.svg) |
| [gpt-6.3-astra-high/run-1](../../submissions/round-1/gpt-6.3-astra-high/run-1/) | 2.10× | 2.30× | 1.66× | 87.9 | 4 | 58,430 | pass | pass | [diagram](diagrams/gpt-6.3-astra-high-run-1.svg) |
| [gpt-6.3-astra-high/run-2](../../submissions/round-1/gpt-6.3-astra-high/run-2/) | 1.77× | 1.95× | 1.40× | 87.9 | 4 | 55,857 | pass | pass | [diagram](diagrams/gpt-6.3-astra-high-run-2.svg) |
| [gpt-6.3-astra-high/run-3](../../submissions/round-1/gpt-6.3-astra-high/run-3/) | 2.40× | 2.26× | 2.78× | 92.0 | 4 | 44,274 | pass | pass | [diagram](diagrams/gpt-6.3-astra-high-run-3.svg) |
| [gpt-6.3-astra-xhigh/run-1](../../submissions/round-1/gpt-6.3-astra-xhigh/run-1/) | 2.77× | 2.53× | 3.45× | 93.0 | 4 | 37,331 | pass | pass | [diagram](diagrams/gpt-6.3-astra-xhigh-run-1.svg) |
| [gpt-6.3-astra-xhigh/run-2](../../submissions/round-1/gpt-6.3-astra-xhigh/run-2/) | 1.99× | 2.20× | 1.55× | 93.0 | 4 | 54,320 | pass | pass | [diagram](diagrams/gpt-6.3-astra-xhigh-run-2.svg) |
| [gpt-6.3-astra-xhigh/run-3](../../submissions/round-1/gpt-6.3-astra-xhigh/run-3/) | 2.03× | 2.25× | 1.59× | 93.0 | 4 | 53,494 | pass | pass | [diagram](diagrams/gpt-6.3-astra-xhigh-run-3.svg) |
| [gpt-6.3-astra-persistent/run-1](../../submissions/round-1/gpt-6.3-astra-persistent/run-1/) | not finished |  |  | 90.9 | 4 |  |  |  |  |
| [gpt-6.3-astra-persistent/run-2](../../submissions/round-1/gpt-6.3-astra-persistent/run-2/) | not finished |  |  | 76.5 | 4 |  |  |  |  |
| [gpt-6.3-astra-persistent/run-3](../../submissions/round-1/gpt-6.3-astra-persistent/run-3/) | not finished |  |  | 92.0 | 4 |  |  |  |  |
| [gpt-6.2-sol-high/run-1](../../submissions/round-1/gpt-6.2-sol-high/run-1/) | 1.74× | 1.94× | 1.33× | 86.0 | 4 | 48,599 | pass | pass | [diagram](diagrams/gpt-6.2-sol-high-run-1.svg) |
| [gpt-6.2-sol-high/run-2](../../submissions/round-1/gpt-6.2-sol-high/run-2/) | 1.62× | 1.75× | 1.32× | 77.7 | 4 | 55,875 | pass | pass | [diagram](diagrams/gpt-6.2-sol-high-run-2.svg) |
| [gpt-6.2-sol-high/run-3](../../submissions/round-1/gpt-6.2-sol-high/run-3/) | no valid score |  |  | 89.9 | 4 | 49,654 | could not run | could not run | [diagram](diagrams/gpt-6.2-sol-high-run-3.svg) |
| [gpt-6.2-sol-xhigh/run-1](../../submissions/round-1/gpt-6.2-sol-xhigh/run-1/) | 1.63× | 1.75× | 1.37× | 82.5 | 4 | 44,952 | pass | pass | [diagram](diagrams/gpt-6.2-sol-xhigh-run-1.svg) |
| [gpt-6.2-sol-xhigh/run-2](../../submissions/round-1/gpt-6.2-sol-xhigh/run-2/) | 1.79× | 1.93× | 1.47× | 79.2 | 4 | 62,803 | pass | pass | [diagram](diagrams/gpt-6.2-sol-xhigh-run-2.svg) |
| [gpt-6.2-sol-xhigh/run-3](../../submissions/round-1/gpt-6.2-sol-xhigh/run-3/) | 1.69× | 1.82× | 1.39× | 72.7 | 4 | 60,049 | pass | pass | [diagram](diagrams/gpt-6.2-sol-xhigh-run-3.svg) |

## Speedup of each program

For each model and effort, its best run.

| Program | Set | Threads | claude-opus-5-6-high/run-1 | gemini-4-neon-high/run-1 | gemini-4-neon-xhigh/run-1 | gemini-helium-high/run-3 | gpt-6.3-astra-xhigh/run-1 | gpt-6.3-astra-high/run-3 | gpt-6.2-sol-xhigh/run-2 | gpt-6.2-sol-high/run-1 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `coremark` | practice | 1 | 5.44 | 3.02 | 3.38 | 2.30 | 1.94 | 1.94 | 1.67 | 1.80 |
| `crc32` | practice | 1 | 5.95 | 4.46 | 4.36 | 3.73 | 2.72 | 2.80 | 2.41 | 2.62 |
| `g723_enc` | practice | 1 | 9.44 | 5.48 | 6.57 | 5.10 | 3.34 | 3.49 | 2.74 | 2.99 |
| `nettle-sha256` | practice | 1 | 11.79 | 6.58 | 6.61 | 6.67 | 3.76 | 3.93 | 2.37 | 1.89 |
| `pm` | practice | 1 | 140.52 | 45.83 | 41.85 | 38.04 | 3.05 | 1.18 | 2.89 | 2.74 |
| `xgboost` | practice | 1 | 3.51 | 2.20 | 2.45 | 1.83 | 1.95 | 2.01 | 0.98 | 1.08 |
| `cilksort` | practice | all harts | 5.10 | 1.79 | 1.68 | 0.93 | 2.39 | 2.29 | 1.05 | 1.17 |
| `nw` | practice | all harts | 10.32 | 2.07 | 2.29 | 1.89 | 4.18 | 4.04 | 1.11 | 1.32 |
| `hidden-01` | hidden | 1 | 4.18 | 1.47 | 2.83 | 1.55 | 2.39 | 2.36 | 1.10 | 1.29 |
| `hidden-02` | hidden | 1 | 9.77 | 4.23 | 5.43 | 3.93 | 3.96 | 4.07 | 2.91 | 2.81 |
| `hidden-03` | hidden | 1 | 6.68 | 4.61 | 4.51 | 3.82 | 2.95 | 2.92 | 2.81 | 3.05 |
| `hidden-04` | hidden | 1 | 5.34 | 2.62 | 3.08 | 2.36 | 2.47 | 2.56 | 1.98 | 2.14 |
| `hidden-05` | hidden | 1 | 13.02 | 7.50 | 7.15 | 6.65 | 4.41 | 4.42 | 1.65 | 1.46 |
| `hidden-06` | hidden | 1 | 8.07 | 2.11 | 3.60 | 2.19 | 1.00 | 1.39 | 1.08 | 0.92 |
| `hidden-07` | hidden | 1 | 11.12 | 5.20 | 6.03 | 4.91 | 2.45 | 1.84 | 2.12 | 2.10 |
| `hidden-08` | hidden | 1 | 59.63 | 30.81 | 23.27 | 25.59 | 2.45 | 1.05 | 2.50 | 2.14 |
| `hidden-09` | hidden | 1 | 4.64 | 2.79 | 2.34 | 2.48 | 1.89 | 1.95 | 1.62 | 1.69 |
| `hidden-10` | hidden | 1 | 11.69 | 15.97 | 5.30 | 7.05 | 4.34 | 4.37 | 3.73 | 4.05 |
| `hidden-11` | hidden | 1 | 5.72 | 2.72 | 3.25 | 2.88 | 3.04 | 3.05 | 2.04 | 2.19 |
| `hidden-12` | hidden | 1 | 11.01 | 6.13 | 5.92 | 5.49 | 2.55 | 2.55 | 1.80 | 1.85 |
| `hidden-13` | hidden | 1 | 7.85 | 4.51 | 5.54 | 4.46 | 2.39 | 1.12 | 2.10 | 2.06 |
| `hidden-14` | hidden | 1 | 3.43 | 1.79 | 1.64 | 1.87 | 1.09 | 1.10 | 0.85 | 0.93 |
| `hidden-15` | hidden | all harts | 7.21 | 2.21 | 1.57 | 1.28 | 3.20 | 3.24 | 0.90 | 0.72 |
| `hidden-16` | hidden | all harts | 9.48 | 3.73 | 3.12 | 1.73 | 4.48 | 4.09 | 1.59 | 1.22 |
| `hidden-17` | hidden | all harts | 3.92 | 1.85 | 1.42 | 0.90 | 1.58 | 1.74 | 1.27 | 1.31 |
| `hidden-18` | hidden | all harts | 26.91 | 12.88 | 13.38 | 12.90 | 4.94 | 3.25 | 3.10 | 3.13 |
| `hidden-19` | hidden | all harts | 75.57 | 47.18 | 39.27 | 34.52 | 3.04 | 0.89 | 3.93 | 2.57 |
| `hidden-20` | hidden | all harts | 13.66 | 2.98 | 2.97 | 2.25 | 5.89 | 5.79 | 0.87 | 0.66 |

<!-- end of tables -->

## Reading the results

- **No valid score.** `gemini-4-neon-xhigh/run-2` gives wrong results in 10 of 24 random programs, and `gemini-helium-high/run-1` in 1 of 48; that design also fails the board check of devices and shared memory. `gemini-helium-high/run-2` hangs in every program that uses more than one hart. `gpt-6.2-sol-high/run-3` passes every simulation, but no program starts on the board.
- **An invalid run counts as 0.** The prompt said that one failed check means no score. I first left such runs out of the means, and changed that after seeing the results, because it cost a model nothing to submit a broken CPU. The table also gives the mean of the valid runs alone.
- **Interrupts stand beside the score.** The prompt listed them among the required checks. After the first design had been timed, I decided that a failure would not void a run, because the benchmark measures the core and its microarchitecture. `claude-opus-5-6-high/run-2` stops getting timer interrupts while a program polls a device. `gemini-4-neon-high/run-2` hangs on a software interrupt, so the shared-memory checks after it did not run; its eight multithreaded programs were correct. `gemini-helium-high/run-3` fails the test of precise interrupts: a few of the recorded interrupts hold a state that does not fit `mepc`.
- **Cost** is every token at API list price. It measures what a run used, not what was paid. Both Sol groups ran in Codex's Fast mode, which costs twice as much, and Astra Persistent did for about its first 8 active hours; `runs.json` also has the cost without it.
- **Active hours** leave out waits for usage limits, and the time when a run could do nothing but wait for the cloud: one of its jobs was in the shared queue or no job could start, none of its jobs was running, no model was answering, and no program was running on its own machine. That is 0 to 3.2 hours for each run, and `runs.json` has it. Other waits still count, and the queue was not equally busy for every run.
- **The time without Fast mode** in `runs.json` is an estimate. The hours that a run waited for the model count 1.5 times, the speedup that OpenAI gives for Fast mode. It is probably too high, because some jobs ran during those hours.
- **Failed Vivado runs** are split in two. A design failure missed timing, did not fit the FPGA or hit an error. A machine failure lost its cloud machine, ran out of its 14 GiB of memory, or crashed Vivado.
- **Practice estimates** are speedups on the eight practice programs, from the models' own simulations and routed clocks. They are not board scores. Two reports used a wrong clock, and `runs.json` has the corrected value: `gemini-helium-high/run-1` says 3.97× and should say 2.65×, and `run-2` says 2.80× and should say 2.91×.

## Work out the numbers again

```sh
python3 tools/rebuild_page.py results/round-1
```

This works out every number that [the website](https://nabudahab.com/experiments/cpu-benchmark) shows for the 27 runs from the records, and compares them: cost, hours, tokens, Vivado runs, board scores, and the progress of each run's saved designs.

`records/` has one file for each run. All times are seconds since the run began.

| Field | What it holds |
| --- | --- |
| `requests` | One row for each request to the model: time, tokens (new input, cached input, two kinds of cache writes, output), 1 if it was in Fast mode, and the seconds that Codex waited for it |
| `price` | List price in dollars per million tokens, from the day the run was prepared |
| `jobs` | Each cloud job: its phases, and its Vivado runs that completed, that failed because of the design and that failed because of the machine |
| `segments`, `only_waiting` | When the agent program ran, and when the run could only wait for the cloud |
| `saved_designs` | When each design was saved, its practice speedup and clock, and where the speedup comes from |

Some numbers were worked out by hand, and the records mark them:

- **Speedups of saved designs.** `speedup_from` says `its report` if a program read the speedup from the design's `REPORT.md` and checked it against the cycle counts there. `its report, by hand` means that I read it, because the report's form or clock did not fit that check. `cycle counts in the run's logs, by hand` means that the model reported no usable speedup. Empty means that there is none.
- **Hours left out.** `time_left_out` holds 0.05 to 0.74 hours for 4 runs, lost when a usage limit cancelled cloud jobs that then had to run again.

## What else may have affected the results

- **The effort is up to the model.** The prompt says to stop when more work is not worth its cost. A cautious reading ends a run early.
- **Persistent is more than a higher effort.** Codex adds its own instructions to it: the model gets a 24-hour deadline that is renewed every 12 hours, and is told to go on for as long as the task needs. The prompt itself sets no time limit.
- **Each model ran in its maker's agent program:** Claude Code, Antigravity or Codex, each with its own instructions and tools. The results compare these pairs.
- **Interruptions.** Usage limits and restarts stopped some runs. They went on in the same conversation with the single word "Continue". Cloud jobs that were running at that moment had to be sent again.
- **`claude-opus-5-6-high/run-2` never stopped by itself.** I ended it after 65.7 hours. Its submission is its only complete checkpoint, saved after about 7 hours, and has no `REPORT.md`. Its practice speedup in `runs.json` comes from the run's logs.
- **`claude-opus-5-6-high/run-3` wrote test programs of its own.** After 16 minutes it wrote 13 small C programs from memory, of the kind found in public benchmark suites, and used them beside the eight practice programs to compare designs. The rules allow that. Some of them resemble hidden programs; which ones stays private, like the hidden list. Its speedup on the hidden programs, 7.81×, is still 9% below the one on the practice programs, 8.60×. In the other two Opus runs the two are within 1% of each other.
- **Long jobs.** For part of the round, cloud machines stopped after four hours, which ended longer jobs.

## The code since then

`benchmark/` is newer than the version that the models worked with. Every run got the same prompt, programs and tools, and those still do the same here. These parts changed after the round began:

- **Scoring:** a model's score is the mean of its runs instead of the median, a run without a valid score counts as 0, cost counts tokens only, and interrupts have their own result. The mean and the cost rule were decided before any design was scored, the other two afterwards.
- **Running:** after a usage limit, a run goes on one minute after the reset instead of trying at intervals.
- **For publication:** clearer names, comments and messages, also in the scripts in `practice/`.

## Files

| File | What it holds |
| --- | --- |
| `runs.json` | Every number behind the tables, including the speedup of each program |
| `records/` | What each run used and when; see above |
| `page.json` | The numbers that the website shows |
| `diagrams/` | The microarchitecture of each finished design, drawn from its RTL |
| `bitstreams.sha256` | Checksums of the `system.bit` and `routed.dcp` of each submission and saved design, which are too large for this repository |
