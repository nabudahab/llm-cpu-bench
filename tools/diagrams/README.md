# Microarchitecture diagrams

One diagram for each scored design, drawn from its RTL. [`kit.py`](kit.py) holds the shared look and refuses a drawing with overlapping or cut-off parts. Each design has one short script here, named after its run, which writes `results/round-1/diagrams/<run>.svg`:

```sh
cd tools/diagrams
python3 claude-opus-5-6-high-run-1.py
node render.cjs /tmp ../../results/round-1/diagrams/claude-opus-5-6-high-run-1.svg   # a PNG to look at
```

## What a diagram shows

- **The RTL decides.** Every size, stage and connection comes from the submitted RTL and manifests in `submissions/`, not from the run's `REPORT.md`, which can be wrong.
- **One hart above, the shared system below.** The pipeline's stages are columns, in order, with the names that the RTL uses. Designs with different kinds of harts show each kind.
- **The number of stages** in the header is the number of clock cycles that a simple ALU instruction spends from the cycle in which its fetch address is held or computed to the cycle that writes its register, counting the pipeline registers in the RTL but no queue that can be passed without a cycle; each of these cycles has its own column, and a column in brackets is used only by slower instructions.
- **What decides performance:** issue width and pairing, pipeline depth, branch prediction, caches, bypassing, execution units and which of them are pipelined, load and store path, how harts share memory, clocks and clock crossings.
- **What the run changed.** A block is coloured by what it does when its RTL, a setting or its size differs from the Prism configuration that the run started from (`configs/base.toml` and the files it uses, or Prism's own defaults for a Prism part that `base.toml` does not install), and is white, with `new=False`, otherwise; the number of harts, a second copy of Prism's GPIO and clock frequencies do not colour a block.
- **Facts, not judgement.** A block has a short name and at most four short lines. One or two notes at the bottom say what is unusual about the design.
- **Same size of text and same colours everywhere.** Colours come from `kind`; do not add others.
