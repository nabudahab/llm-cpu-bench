#!/bin/bash
set -euo pipefail

SOC=configs/throughput/soc.toml
SYSTEM=configs/throughput/system.toml

out=$(realpath -m "$1")
mkdir -p "$out"

make check "$SOC"
build_dir=build/submission-synth
make synth "$SYSTEM" THREADS=4 OUTPUT="$build_dir"
checkpoint=$build_dir/generated/synth/board/post_synth.dcp
test -s "$checkpoint"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" default
test -s "$out/routed.dcp"
test -s "$out/system.bit"
