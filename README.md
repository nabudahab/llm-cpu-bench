# llm-cpu-bench

How well can an AI model design a CPU? Each model gets the same prompt, an open RISC-V framework, a simulator and Vivado, and works alone until it submits a design. I then rebuild the design, check it, and time 28 programs on a real FPGA.

![The microarchitecture of one submission: a four-hart, dual-issue CPU](results/round-1/diagrams/claude-opus-5-6-high-run-1.svg)

## Round 1

| Model and effort | Mean score | Runs with a valid score | Valid runs alone |
| --- | --- | --- | --- |
| Claude Opus 5.6 High | **8.84×** | 3 of 3 | 8.84× |
| Gemini 4 Neon High | **3.81×** | 3 of 3 | 3.81× |
| Gemini 4 Neon XHigh | **2.79×** | 2 of 3 | 4.18× |
| GPT-6.3 Astra XHigh | **2.26×** | 3 of 3 | 2.26× |
| GPT-6.3 Astra High | **2.09×** | 3 of 3 | 2.09× |
| GPT-6.2 Sol XHigh | **1.70×** | 3 of 3 | 1.70× |
| Gemini Helium High | **1.27×** | 1 of 3 | 3.80× |
| GPT-6.2 Sol High | **1.12×** | 2 of 3 | 1.68× |

A score of 2× means that the programs run twice as fast as on the reference, four small Prism cores at 103.9 MHz. A run without a valid score counts as 0.

**GPT-6.3 Astra Persistent is not finished.** So far its three runs reach 9.32×, 8.31× and 9.64× on the eight practice programs. These are the model's own estimates from simulation, not scores: none of its designs has been timed on the board yet. On the same kind of estimate, Opus reaches 9.72×, 8.47× and 8.48×.

[All results](results/round-1/README.md) has every design, program, cost and diagram. [The website](https://nabudahab.com/experiments/cpu-benchmark) shows them as charts.

## What is here

| Folder | What it holds |
| --- | --- |
| [`submissions/`](submissions/) | What the models made, exactly as they left it, and the designs they saved on the way |
| [`results/`](results/round-1/README.md) | Scores, costs, notes on the round, a diagram of each finished design, and the records behind every number on the website |
| [`transcripts/`](transcripts/README.md) | What each agent wrote and ran |
| [`benchmark/`](benchmark/README.md) | The prompt, the rules, the eight practice programs, and the code that runs and scores a model |
| [`tools/`](tools/) | Small scripts that unpack a design, work out the numbers again, make the tables and transcripts, and draw the diagrams |

## Look at a design

Each run has three folders. `submission/` is the model's final design: a patch against Prism, its compiler flags, its instruction set, its build script and its report. `files/` holds every file that the patch adds or changes, so that you can read it here.

`checkpoints/` holds the designs that the model saved on the way.

Four runs did not hand in a final design, because I ended one and three are still working: `claude-opus-5-6-high/run-2` and the three `gpt-6.3-astra-persistent` runs. Their `submission/` is a copy of a saved design: the only complete one for Opus, and the best one measured so far for each Persistent run.

To get the complete source tree of a design, or of a saved one:

```sh
tools/unpack.sh submissions/round-1/claude-opus-5-6-high/run-1 /tmp/tandem
```

## How a design is scored

1. Its bitstream is rebuilt from source and must match the submitted one.
2. It must meet timing, pass Prism's own tests, and agree with the Spike simulator on random programs.
3. All 28 programs must give correct results on a Digilent Nexys Video board. The models saw eight of them. The other 20 [stay hidden](benchmark/BENCHMARKS.md#hidden-programs), here too.
4. The score is the geometric mean of the 28 speedups.

[SCORING.md](benchmark/SCORING.md) has all the rules, and [PROMPT.md](benchmark/PROMPT.md) is the whole prompt.

## Licence

The benchmark's own code and the submitted designs, which build on [Prism](https://github.com/nabudahab/Prism), are under the [Apache License 2.0](LICENSE). The practice programs come from other projects and keep their own licences; see [THIRD_PARTY.md](THIRD_PARTY.md).
