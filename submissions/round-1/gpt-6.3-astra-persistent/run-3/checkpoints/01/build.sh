#!/bin/bash
# Rebuild system.bit and routed.dcp in folder $1. Run it from the Prism directory.
SOC=configs/forge.toml
SYSTEM=configs/forge_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM"
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
# Preserve the default routing solution before any divider changes.
mkdir -p "$out"
cat > "$out/placement.tcl" <<'TCL'
# Place and route a synthesized system, give it the fastest CPU clock that the
# routed design meets, and write its bitstream.
# Run: vivado -mode batch -source fmax.tcl -tclargs CHECKPOINT DIRECTORY [STRATEGIES]
#
# CHECKPOINT is the post_synth.dcp that "make synth SYSTEM.toml" writes. Synthesize
# with a CPU clock above what the design can reach, 5 to 20 percent, so that the
# tools keep improving the slowest path. STRATEGIES are names from the table below,
# tried one after another (default: all). The one with the most slack is kept. Its
# CPU clock is then set to the shortest period that every path meets, without
# moving anything. The period changes in steps of an eighth of the clock
# generator's internal period, 0.125 ns in Prism's systems.
#
# The clock generator is the cell clock_manager, and the CPU clock is its output 0,
# as in the systems that Prism builds.
#
# When the CPU clock and the other clocks have no common short period, a path
# between them cannot be timed as if they were related. Prism's data crossings
# already have their own limits. The script exempts the one remaining kind:
# domain_<name>_release, the end of each clock's reset, on its way to other clocks.
# It changes once, while Prism's reset controller holds its state.
#
# Writes DIRECTORY/system.bit and DIRECTORY/routed.dcp. Stops with an error when no
# CPU clock helps, for example because another clock misses timing.

# The place and route commands of scripts/vivado/strategies.toml.
set strategies {
    default {opt_design place_design phys_opt_design route_design}
    explore {
        {opt_design -directive Explore} {place_design -directive Explore}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
        {phys_opt_design -directive AggressiveExplore}
    }
    extratiming {
        {opt_design -directive ExploreWithRemap} {place_design -directive ExtraTimingOpt}
        {phys_opt_design -directive AggressiveExplore} {phys_opt_design -directive AlternateFlowWithRetiming}
        {route_design -directive Explore} {phys_opt_design -directive AggressiveExplore}
    }
    netdelay {
        {opt_design -directive Explore} {place_design -directive ExtraNetDelay_high}
        {phys_opt_design -directive AggressiveFanoutOpt} {phys_opt_design -directive AggressiveExplore}
        {route_design -directive Explore} {phys_opt_design -directive AggressiveExplore}
    }
}

proc slack {kind} {
    set path [get_timing_paths -$kind]
    return [expr {[llength $path] ? [get_property SLACK $path] : 0.0}]
}
proc try_divider {generator divider} {
    set_property CLKOUT0_DIVIDE_F [format %.3f $divider] $generator
    update_timing -full
    set setup [slack setup]
    puts "divider [format %.3f $divider]: setup slack $setup ns, hold slack [slack hold] ns"
    return $setup
}

set names [lassign $argv checkpoint directory]
if {![llength $names]} { set names [dict keys $strategies] }
set_param general.maxThreads [expr {[info exists env(COMPUTE_CPU)] ? min($env(COMPUTE_CPU), 8) : 8}]
file mkdir $directory

set best ""
foreach name $names {
    open_checkpoint $checkpoint
    if {![llength [get_cells -quiet clock_manager]]} {
        error "no clock_manager: Prism runs a CPU at 100 MHz straight from the board's clock; choose another target, such as 111.1111111111111"
    }
    foreach release [get_cells -quiet {domain_*_release_reg[2]}] {
        set own [get_clocks -of_objects [get_pins $release/C]]
        set others [get_clocks -quiet -filter "NAME != \"$own\""]
        if {[llength $others]} { set_false_path -from $release -to $others }
    }
    foreach command [dict get $strategies $name] { {*}$command }
    set found [slack setup]
    puts "strategy $name: setup slack $found ns, hold slack [slack hold] ns"
    if {[slack hold] >= 0 && ($best eq "" || $found > $best)} {
        set best $found
        write_checkpoint -force [file join $directory routed.dcp]
    }
    close_design
}
if {$best eq ""} { error "every strategy misses hold timing" }

TCL
vivado -mode batch -nojournal -source "$out/placement.tcl" -tclargs "$checkpoint" "$out" default
cat > "$out/tune.tcl" <<'TCL'
lassign $argv input directory
set_param general.maxThreads 4
file mkdir $directory
open_checkpoint $input
set generator [get_cells clock_manager]
set clk [get_clocks -of_objects [get_pins $generator/CLKOUT0]]
set period [expr {[get_property PERIOD $clk] / [get_property CLKOUT0_DIVIDE_F $generator]}]
proc slack {type} {
    set path [get_timing_paths -$type -max_paths 1]
    return [get_property SLACK $path]
}
proc adjust {div} {
    set_property CLKOUT0_DIVIDE_F [format %.3f $div] $::generator
    update_timing -full
    set worst [slack setup]
    puts "check divider=$div setup=$worst hold=[slack hold]"
    return $worst
}
# Leave margin in the CPU domain while closing I/O and peripherals.
adjust 18.0
phys_opt_design -directive AggressiveExplore
if {[slack setup] < 0} {
    set path [get_timing_paths -setup]
    error "Unmet timing [get_property STARTPOINT_PIN $path] to [get_property ENDPOINT_PIN $path]"
}
# Target a small improvement over the measured datapath delay.
set first [adjust 10.0]
set target [expr {ceil((10.0-$first/$period)*8-0.001)/8.0-0.5}]
adjust $target
phys_opt_design -directive Explore
set div [expr {ceil(($target - [slack setup]/$period)*8-0.001)/8.0}]
while {[adjust $div] < 0} {
    set div [expr {$div+0.125}]
    if {$div > 18} { error "no timing closure" }
}
while {[adjust [expr {$div-0.125}]] >= 0} {
    set div [expr {$div-0.125}]
}
set setup [adjust $div]
if {$setup < 0 || [slack hold] < 0} { error "timing failure" }
puts "fmax: [format %.3f [expr {1000.0/($div*$period)}]] MHz setup $setup hold [slack hold]"
write_checkpoint -force $directory/routed.dcp
write_bitstream -force $directory/system.bit
TCL
vivado -mode batch -nojournal -source "$out/tune.tcl" -tclargs "$out/routed.dcp" "$out"
