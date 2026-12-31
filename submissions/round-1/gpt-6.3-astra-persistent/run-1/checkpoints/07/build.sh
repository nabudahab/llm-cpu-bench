#!/bin/bash
# Rebuild system.bit and routed.dcp in folder $1. Run it from the Prism directory.
SOC=configs/swift.toml
SYSTEM=configs/swift_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM"
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
if [[ -f "$(dirname "$checkpoint")/timing_summary.rpt" ]]; then
    grep -E "Slack \(|Source:|Destination:|Data Path Delay:|Logic Levels:" "$(dirname "$checkpoint")/timing_summary.rpt" | head -40
fi
mkdir -p "$out"
cat > "$out/initial_clock.tcl" <<'TCL'
# Place and route with an initial fractional CPU divider. The
# generated CPU clock tracks CLKOUT0 through the output buffer.
open_checkpoint [lindex $argv 0]
set_property CLKOUT0_DIVIDE_F 10.250 [get_cells clock_manager]
write_checkpoint -force [lindex $argv 1]
TCL
vivado -mode batch -nojournal -source "$out/initial_clock.tcl" -tclargs "$checkpoint" "$out/initial_clock.dcp"
checkpoint="$out/initial_clock.dcp"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" explore
