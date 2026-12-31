#!/usr/bin/env bash
set -euo pipefail

SOC=configs/bench.toml
SYSTEM=configs/bench_system.toml

out=$(realpath -m "${1:?Supply the output directory}")
make check "$SOC"
synthesis_log=$(mktemp build/synthesis.XXXXXXXX)
trap 'rm -f "$synthesis_log"' EXIT
make synth "$SYSTEM" THREADS=4 | tee "$synthesis_log"
checkpoint=$(sed -n 's/^synth: //p' "$synthesis_log")
test -f "$checkpoint"
COMPUTE_CPU=4 vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" extratiming
test -s "$out/system.bit"
test -s "$out/routed.dcp"
