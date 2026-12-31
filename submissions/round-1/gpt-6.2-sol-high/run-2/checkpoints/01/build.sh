#!/bin/bash
# Rebuild system.bit and routed.dcp in folder $1. Run it from the Prism directory.
# Copy this file to submission/build.sh and name your manifests here.
SOC=configs/performance.toml
SYSTEM=configs/performance_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM" THREADS=4
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" explore
