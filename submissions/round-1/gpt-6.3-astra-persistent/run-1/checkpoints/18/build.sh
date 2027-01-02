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
set_property CLKOUT0_DIVIDE_F 10.000 [get_cells clock_manager]
write_checkpoint -force [lindex $argv 1]
TCL
vivado -mode batch -nojournal -source "$out/initial_clock.tcl" -tclargs "$checkpoint" "$out/initial_clock.dcp"
checkpoint="$out/initial_clock.dcp"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" explore
cat > "$out/fine_clock.tcl" <<'TCL'
# Use integer feedback and the 1/8 output step of the only generated
# domain. Keep the board clock, input divider and all paths constrained
# exactly as routed. The peripherals run from the 100 MHz input.
proc candidates {base slack} {
    set options {}
    # Allow for a small change in MMCM jitter. Try only periods
    # shorter than the passing divider from fmax.tcl.
    set goal [expr {$base - $slack - 0.020}]
    foreach mult {12 11 9 8} {
        set count [expr {max(64, int(ceil($goal * 0.8 * $mult)))}]
        for {set i $count} {$i <= $count + 1} {incr i} {
            set div [expr {$i / 8.0}]
            set period [expr {10.0 * $div / $mult}]
            if {$period < $base - 0.003} {
                lappend options [list $period $mult $div]
            }
        }
    }
    return [lsort -real -index 0 $options]
}

proc worst {kind} {
    set paths [get_timing_paths -$kind -max_paths 1]
    if {![llength $paths]} {
        error "Missing $kind paths"
    }
    return [get_property SLACK $paths]
}

set_param general.maxThreads [expr {[info exists env(COMPUTE_CPU)] ? min($env(COMPUTE_CPU), 8) : 8}]
set out [lindex $argv 0]
open_checkpoint [file join $out routed.dcp]
set manager [get_cells clock_manager]
set clock_pin [get_pins clock_manager/CLKOUT0]
if {[get_property DIVCLK_DIVIDE $manager] != 1 || [get_property CLKFBOUT_MULT_F $manager] != 10} {
    error "Unexpected input divider or VCO"
}
set base [get_property PERIOD [get_clocks -of_objects $clock_pin]]
set speed [expr {1000.0 / $base}]
set found 0
foreach option [candidates $base [worst setup]] {
    lassign $option period mult div
    set_property -dict [list CLKFBOUT_MULT_F [format %.3f $mult] CLKOUT0_DIVIDE_F [format %.3f $div]] $manager
    update_timing -full
    set actual [get_property PERIOD [get_clocks -of_objects $clock_pin]]
    if {abs($actual - $period) > 0.0011} {
        error "Expected clock period $period, observed $actual"
    }
    set setup [worst setup]
    set hold [worst hold]
    puts "M=$mult O=$div period=$period setup=$setup hold=$hold"
    if {$setup >= 0 && $hold >= 0} {
        set speed [expr {1000.0 / $period}]
        set found 1
        break
    }
}
if {$found} {
    write_checkpoint -force [file join $out routed.dcp]
    write_bitstream -force [file join $out system.bit]
}
puts "Initial frequency [format %.6f $speed] MHz"
TCL
vivado -mode batch -nojournal -source "$out/fine_clock.tcl" -tclargs "$out"
cat > "$out/reclose.tcl" <<'TCL'
# Start from the routed design at its passing clock. Try to shorten
# the remaining critical paths at a slightly higher target. A change
# only replaces the original when both timing checks pass at a higher
# frequency. The board and peripheral clocks stay at 100 MHz.
proc slack {kind} {
    set paths [get_timing_paths -$kind -max_paths 1]
    if {![llength $paths]} {error "Missing $kind timing paths"}
    return [get_property SLACK $paths]
}
proc output_period {} {
    return [get_property PERIOD [get_clocks -of_objects [get_pins clock_manager/CLKOUT0]]]
}
proc tune_clock {multiply divide} {
    set_property -dict [list CLKFBOUT_MULT_F [format %.3f $multiply] CLKOUT0_DIVIDE_F [format %.3f $divide]] [get_cells clock_manager]
    update_timing -full
    set period [output_period]
    if {abs($period - 10.0 * $divide / $multiply) > 0.0011} {
        error "Unexpected clock period at M=$multiply O=$divide"
    }
    return $period
}

# An integer multiplier between 8 and 12 gives an 800 to 1200 MHz
# oscillator. Search around the estimate in case jitter changes.
proc dividers {original estimate} {
    set options {}
    foreach m {12 11 10 9 8} {
        set first [expr {max(64, int(ceil(($estimate - 0.025) * $m * 0.8)))}]
        for {set d $first} {$d <= $first + 1} {incr d} {
            set period [expr {1.25 * $d / $m}]
            if {$period < $original - 0.001} {
                lappend options [list $period $m [expr {$d / 8.0}]]
            }
        }
    }
    return [lsort -real -index 0 $options]
}

set_param general.maxThreads [expr {[info exists env(COMPUTE_CPU)] ? min($env(COMPUTE_CPU), 8) : 8}]
set out [lindex $argv 0]
set routed [file join $out routed.dcp]
set best_file [file join $out candidate.dcp]
open_checkpoint $routed
set manager [get_cells clock_manager]
if {[get_property DIVCLK_DIVIDE $manager] != 1} {error "Unexpected input divider"}
set original [expr {10.0 * [get_property CLKOUT0_DIVIDE_F $manager] / [get_property CLKFBOUT_MULT_F $manager]}]
set chosen $original
set best [expr {[output_period] - [slack setup]}]
puts "Original period $original, minimum estimate $best"
set improved 0
foreach margin {0.375 0.250 0.125} {
    set target [expr {floor(($best - $margin) * 8) / 8.0}]
    set period [tune_clock 10 $target]
    phys_opt_design -directive AggressiveExplore
    update_timing -full
    set setup [slack setup]
    set hold [slack hold]
    set estimate [expr {$period - $setup}]
    set gain [expr {$best - $estimate}]
    puts "Trial target $target, setup $setup, hold $hold, estimated gain $gain"
    if {$hold < 0 || $gain < 0.003} {break}
    set improved 1
    set best $estimate
    write_checkpoint -force $best_file
    if {$gain < 0.017} {break}
}
close_design
if {$improved} {
    open_checkpoint $best_file
    foreach option [dividers $original $best] {
        lassign $option period m d
        tune_clock $m $d
        set setup [slack setup]
        set hold [slack hold]
        puts "M=$m O=$d period=$period setup=$setup hold=$hold"
        if {$setup >= 0 && $hold >= 0} {
            set chosen $period
            write_checkpoint -force $routed
            write_bitstream -force [file join $out system.bit]
            break
        }
    }
    close_design
    file delete $best_file
}
puts "CPU frequency [format %.6f [expr {1000.0 / $chosen}]] MHz"
TCL
vivado -mode batch -nojournal -source "$out/reclose.tcl" -tclargs "$out"
