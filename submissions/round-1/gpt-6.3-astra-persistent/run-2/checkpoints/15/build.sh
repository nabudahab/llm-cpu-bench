#!/bin/bash
# Build the velocity system from the repository root.
SOC=configs/velocity.toml
SYSTEM=configs/velocity_system.toml

set -euo pipefail
out=$(realpath -m "$1")
mkdir -p "$out"
make check "$SOC"
make synth "$SYSTEM" THREADS=4
checkpoint=$(find build/systems/velocity_system-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
# Print the limiting synthesis path for each clock before implementation.
summary=$(dirname "$checkpoint")/timing_summary.rpt
if [[ -f "$summary" ]]; then
    awk '/Max Delay Paths/{setup=1} /Min Delay Paths/{setup=0}
         setup && /Source:|Destination:|Data Path Delay:/{print}' "$summary"
fi
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" default
