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
cat > "$out/areas.tcl" <<'TCL'
# Limit the span of each tile while leaving the memory replicas and
# shared fabric free to follow their users. Adjacent rows overlap in
# the middle clock region. The placer can release a boundary for timing.
open_checkpoint [lindex $argv 0]
for {set i 0} {$i < 4} {incr i} {
    set x [expr {$i % 2}]
    set y [expr {2 * ($i / 2)}]
    set area "CLOCKREGION_X${x}Y${y}:CLOCKREGION_X${x}Y[expr {$y+2}]"
    set core [get_cells -hierarchical -filter "NAME =~ */CPU/cluster/tile_$i/implementation/core"]
    if {[llength $core] != 1} {error "Cannot identify tile $i"}
    set pb [create_pblock quad_$i]
    set_property IS_SOFT TRUE $pb
    resize_pblock $pb -add $area
    add_cells_to_pblock $pb $core
}
write_checkpoint -force [lindex $argv 1]
TCL
vivado -mode batch -nojournal -source "$out/areas.tcl" -tclargs "$checkpoint" "$out/areas.dcp"
checkpoint="$out/areas.dcp"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" explore
