# Submissions

What each model made, one folder for each run. Nothing here was edited.

| In each run | What it is |
| --- | --- |
| `submission/source.patch` | The design, as a patch against the round's version of Prism |
| `submission/build.sh` | Rebuilds the bitstream |
| `submission/flags.txt` | The compiler flags for the design |
| `submission/software-target.json` | Its harts and instruction set |
| `submission/REPORT.md` | The model's own report. Its claims were not corrected |
| `files/` | Every file that the patch adds or changes, unpacked from it |
| `checkpoints/01`, `02`, … | The complete designs that the model saved on the way, with the same files as `submission/` |

Each submission and saved design also has a bitstream and a Vivado checkpoint. They are too large for this repository; their checksums are in [`bitstreams.sha256`](../results/round-1/bitstreams.sha256).

**The three `gpt-6.3-astra-persistent` runs are not finished.** Their `submission/` is a copy of the best design that each had saved when these files were last updated, not a final design.

Four of the 144 saved designs have no source, because the model did not save it: all three of `gemini-helium-high/run-1` and the first of `run-2`. Their bitstreams still have checksums.

`claude-opus-5-6-high/run-2` has no report, because I stopped that run and used its only complete checkpoint.
