#!/bin/bash
SOC=configs/apex_dual2.toml
SYSTEM=configs/apex_dual2_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM"
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" extratiming
