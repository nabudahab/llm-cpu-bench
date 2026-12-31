#!/usr/bin/env bash
set -euo pipefail

SOC=configs/performance.toml
SYSTEM=configs/performance_system.toml

out=$(realpath -m "$1")
build=build/systems/performance_submission
mkdir -p "$out"
make check "$SOC" OUTPUT="$build/soc"
make synth "$SYSTEM" OUTPUT="$build/synthesis" THREADS=4
checkpoint=$(find "$build/synthesis" -name post_synth.dcp -print -quit)
target="$build/soc/tile-array/generated/software-target.json"
COMPUTE_CPU=4 vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" default
cp "$target" "$out/software-target.json"
