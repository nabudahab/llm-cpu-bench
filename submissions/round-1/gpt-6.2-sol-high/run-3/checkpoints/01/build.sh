#!/bin/bash
set -euo pipefail

SOC=configs/throughput.toml
SYSTEM=configs/throughput_system.toml

out=$(realpath -m "${1:?output directory required}")
export LC_ALL=C
export COMPUTE_CPU=4
mkdir -p "$out"
checked=$(make check "$SOC")
printf '%s\n' "$checked"
generated=$(sed -n 's/^Generated inputs: //p' <<< "$checked")
cp "$generated/software-target.json" "$out/software-target.json"

make synth "$SYSTEM" THREADS=4 OUTPUT=build/submission-synth
checkpoint=$(find build/submission-synth -name post_synth.dcp -print)
test -f "$checkpoint"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" default
test -s "$out/system.bit"
test -s "$out/routed.dcp"
