#!/usr/bin/env bash
set -euo pipefail

SOC=configs/nexys_performance.toml
SYSTEM=configs/nexys_performance_system.toml

out=$(realpath -m "$1")
work=build/nexys-route
mkdir -p "$out" "$work"

make check "$SOC" | tee "$work/check.log"
generated=$(sed -n 's/^Generated inputs: //p' "$work/check.log")
cp "$generated/software-target.json" "$out/"

make synth "$SYSTEM" OUTPUT="$work" THREADS=4 | tee "$work/synth.log"
checkpoint=$(sed -n 's/^synth: //p' "$work/synth.log")
test -f "$checkpoint"

COMPUTE_CPU=4 vivado -mode batch -nojournal -source practice/fmax.tcl \
    -tclargs "$checkpoint" "$out" default
