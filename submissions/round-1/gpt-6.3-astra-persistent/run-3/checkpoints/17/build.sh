#!/usr/bin/env bash
# Run from the patched Prism root with the output directory as argument.
SOC=configs/forge.toml
SYSTEM=configs/forge_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM"
synth=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)
mkdir -p "$out"
cat > "$out/implement.tcl" <<'TCL'
# Launch SPI SCK with a faster pad transition. The external delay budget
# and minimum SPI divider remain those of the Nexys Video system manifest.
lassign $argv synth out
set_param general.maxThreads 4
open_checkpoint $synth
set_property SLEW FAST [get_ports {ja[0]}]
# Launch SCK directly from the output block. Use nearby fabric inputs
# so the 7-series zero-hold compensation stays out of the return path.
set driver [get_cells -hierarchical -filter {NAME =~ */serial_clock_reg || NAME =~ */sck_reg}]
if {[llength $driver] != 1} { error "Expected one SPI clock driver, got $driver" }
set_property IOB TRUE $driver
set samples [get_cells -hierarchical -filter {NAME =~ */miso_sample_reg* || NAME =~ */dq_sample_reg*}]
if {[llength $samples] != 5} { error "Expected five SPI capture registers, got $samples" }
set_property IOB FALSE $samples
# Same reset-only exception as practice/fmax.tcl. These release indications
# cross into the other domains only while the reset sequencer holds state.
foreach release [get_cells -quiet {domain_*_release_reg[2]}] {
    set own [get_clocks -of_objects [get_pins $release/C]]
    set others [get_clocks -quiet -filter "NAME != \"$own\""]
    if {[llength $others]} { set_false_path -from $release -to $others }
}

# Start above the expected operating frequency to keep routing pressure
# on near-critical paths. This MMCM runs its VCO at 1 GHz.
set_property CLKOUT0_DIVIDE_F 11.250 [get_cells clock_manager]
opt_design -directive Explore
# Each hart consumes both instruction banks and its data replica.
# The shared arithmetic unit and fabric can span the middle of the die.
set boxes {
    {CLOCKREGION_X0Y0:CLOCKREGION_X0Y1 SLICE_X0Y100:SLICE_X83Y124 DSP48_X0Y40:DSP48_X4Y49 RAMB36_X0Y20:RAMB36_X4Y24}
    {CLOCKREGION_X0Y3:CLOCKREGION_X0Y4 SLICE_X0Y125:SLICE_X83Y149 DSP48_X0Y50:DSP48_X4Y59 RAMB36_X0Y25:RAMB36_X4Y29}
    {CLOCKREGION_X1Y3:CLOCKREGION_X1Y4 SLICE_X84Y125:SLICE_X163Y149 DSP48_X5Y50:DSP48_X8Y59 RAMB36_X5Y25:RAMB36_X8Y29}
    {CLOCKREGION_X1Y0:CLOCKREGION_X1Y1 SLICE_X84Y100:SLICE_X163Y124 DSP48_X5Y40:DSP48_X8Y49 RAMB36_X5Y20:RAMB36_X8Y24}
}
# Vivado numbers the 12 inferred read ports in descending order.
# In hart h, the even bank is 4-h, the odd bank 12-2h and the
# data replica 11-2h. Each bank needs 16 blocks of 8192 x 4.
set rams [get_cells -hierarchical -filter {REF_NAME == RAMB36E1 && NAME =~ */RAM/memory/storage_reg_*}]
for {set h 0} {$h < 4} {incr h} {
    set core [get_cells -hierarchical -filter "NAME =~ */cluster/tile_${h}/implementation"]
    if {[llength $core] != 1} { error "Missing hart $h" }
    set block [create_pblock hart_$h]
    resize_pblock $block -add [lindex $boxes $h]
    add_cells_to_pblock $block $core
    foreach replica [list [expr {4 - $h}] [expr {12 - 2*$h}] [expr {11 - 2*$h}]] size {16 16 32} {
        set bank [filter $rams "NAME =~ */storage_reg_${replica}_*"]
        if {[llength $bank] != $size} { error "Unexpected RAM shape for port $replica" }
        add_cells_to_pblock $block $bank
    }
    set_property IS_SOFT FALSE $block
}
place_design -directive ExtraNetDelay_high
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
write_checkpoint -force $out/routed.dcp

# Adjust the MMCM in steps of one eighth of its internal period. Check
# each adjustment against all clocks, including the board clock and SPI.
proc slack {kind} {
    set path [get_timing_paths -$kind -max_paths 1]
    return [get_property SLACK $path]
}
proc adjust {div} {
    set_property CLKOUT0_DIVIDE_F [format %.3f $div] [get_cells clock_manager]
    update_timing -full
    set s [slack setup]
    puts "divider $div setup $s hold [slack hold]"
    return $s
}
update_timing -full
set clock [get_clocks -of_objects [get_pins clock_manager/CLKOUT0]]
set divider [get_property CLKOUT0_DIVIDE_F [get_cells clock_manager]]
set period [expr {[get_property PERIOD $clock] / $divider}]
proc estimate {div} {
    return [expr {ceil(($div - [slack setup]/$::period)*8 - 0.001)/8.0}]
}

# If a fixed-clock path misses setup, let the physical optimizer focus
# on it before attacking the limiting CPU path.
if {[adjust 20] < 0 || [slack hold] < 0} {
    phys_opt_design -directive AggressiveExplore
    if {[slack setup] < 0} {
        set path [get_timing_paths -setup -max_paths 1]
        error "Unmet timing [get_property STARTPOINT_PIN $path] to [get_property ENDPOINT_PIN $path]"
    }
}

adjust $divider
# Revisit the next band of endpoints after each successful refinement.
# Preserve the best fully routed design in case a change costs more
# on another path or disturbs hold.
set target $divider
foreach margin {0.500 0.250} {
    set target [expr {max(8.0,[estimate $target]-$margin)}]
    set before [adjust $target]
    write_checkpoint -force $out/routed.dcp
    phys_opt_design -directive AggressiveExplore
    set after [slack setup]
    if {$after <= $before || [slack hold] < 0} {
        close_design
        open_checkpoint $out/routed.dcp
        adjust $target
        break
    }
    if {$after - $before < 0.025} {break}
}
set divider [estimate $target]
while {[adjust $divider] < 0} {
    set divider [expr {$divider + 0.125}]
    if {$divider > 20} { error "No achievable period" }
}
while {[adjust [expr {$divider - 0.125}]] >= 0} {
    set divider [expr {$divider - 0.125}]
}
set setup [adjust $divider]
if {$setup < 0 || [slack hold] < 0} { error "Timing failure" }
# CLKOUT0 alone uses the MMCM. Try the nearby 100 MHz input ratios
# with one fractional counter and a VCO in 800..1200 MHz. Changing the
# feedback multiplier also changes jitter, so time each complete design.
set manager [get_cells clock_manager]
set best_mult 10.000
set best_div $divider
set best_period [expr {$divider * $period}]
set clk [get_clocks -of_objects [get_pins $manager/CLKOUT0]]
set cpath [get_timing_paths -setup -from $clk -to $clk -max_paths 1]
set limit [expr {$best_period - [get_property SLACK $cpath]}]
set options {}
# Both counters take steps of one eighth. The board clock period is 10 ns.
for {set m 64} {$m <= 96} {incr m} {
    set d [expr {max(64, int(ceil($limit * $m / 10.0)))}]
    if {$m % 8 != 0} {set d [expr {(($d + 7) / 8) * 8}]}
    set ns [expr {10.0 * $d / $m}]
    if {$ns < $best_period - 0.001} {
        lappend options [list $ns [expr {$m / 8.0}] [expr {$d / 8.0}]]
    }
}
foreach option [lsort -real -index 0 $options] {
    lassign $option ns m d
    set_property -dict [list CLKFBOUT_MULT_F $m CLKOUT0_DIVIDE_F $d] $manager
    update_timing -full
    set s [slack setup]
    set h [slack hold]
    puts "ratio $m / $d period $ns setup $s hold $h"
    if {$s >= 0 && $h >= 0} {
        set best_mult $m
        set best_div $d
        set best_period $ns
        break
    }
}
set_property -dict [list CLKFBOUT_MULT_F $best_mult CLKOUT0_DIVIDE_F $best_div] $manager
update_timing -full
set setup [slack setup]
if {$setup < 0 || [slack hold] < 0} { error "Timing failure" }
puts "fmax: [format %.4f [expr {1000.0/$best_period}]] MHz, setup slack $setup ns"
write_checkpoint -force $out/routed.dcp
write_bitstream -force $out/system.bit
TCL
vivado -mode batch -nojournal -source "$out/implement.tcl" -tclargs "$synth" "$out"
