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
# Try tighter placement near the measured period, then search the
# MMCM grid with the fully routed design in memory.
cat > "$out/refine.tcl" <<'TCL'
# Use the CPU clock for a placement target. All domains participate
# in the final setup and hold checks, including the board's 100 MHz IO.
set steps [lassign $argv directory]
set_param general.maxThreads 4
set routed [file join $directory routed.dcp]
open_checkpoint $routed

proc cpu_clock {} {
    return [get_clocks -of_objects [get_pins clock_manager/CLKOUT0]]
}

proc period {} {
    return [get_property PERIOD [cpu_clock]]
}

proc slack {check args} {
    set path [get_timing_paths -$check {*}$args]
    if {![llength $path]} {
        error "no $check path"
    }
    return [get_property SLACK $path]
}

proc estimate {} {
    set cpu [cpu_clock]
    return [expr {[period] - [slack setup -from $cpu -to $cpu]}]
}

# Only CLKOUT0 is connected. The peripheral BUFG bypasses this MMCM.
# The board input is 100 MHz with DIVCLK_DIVIDE = 1.
proc clock_pair {m d} {
    set gen [get_cells clock_manager]
    set_property -dict [list CLKFBOUT_MULT_F [format %.3f $m] CLKOUT0_DIVIDE_F [format %.3f $d]] $gen
    update_timing -full
    set expected [expr {10.0*$d/$m}]
    if {abs([period] - $expected) > 0.002} {
        error "unexpected generated period [period] for multiplier $m and divider $d"
    }
}

set fastest [period]
set best_required [estimate]
set changed 0
set best_m [get_property CLKFBOUT_MULT_F [get_cells clock_manager]]
set best_d [get_property CLKOUT0_DIVIDE_F [get_cells clock_manager]]
foreach margin $steps {
    # Focus optimization on paths near the routed CPU period.
    set divider [expr {max(8.0, round(([estimate]-$margin)*8)*0.125)}]
    clock_pair 10.0 $divider
    phys_opt_design -directive AggressiveExplore
    puts "Post-route target [period] ns, estimated [estimate] ns"
    if {[slack hold] < 0} {
        break
    }
    set request [expr {max(8.0, ceil(([estimate]-0.0001)*8)*0.125)}]
    # Keep an improvement within the same divider interval for the
    # fine search. The design must still close in the other domains.
    if {$request <= $fastest + 0.001 || [estimate] < $best_required} {
        if {$request <= $fastest + 0.001} {
            clock_pair 10.0 $request
        } else {
            # A fractional starting period may already be faster
            # than the next 0.125 ns step at a 1000 MHz VCO.
            clock_pair $best_m $best_d
        }
        if {[slack setup] >= 0 && [slack hold] >= 0 &&
                ([period] < $fastest || [estimate] < $best_required)} {
            set fastest [period]
            set best_required [estimate]
            set best_m [get_property CLKFBOUT_MULT_F [get_cells clock_manager]]
            set best_d [get_property CLKOUT0_DIVIDE_F [get_cells clock_manager]]
            write_checkpoint -force $routed
            set changed 1
        }
    }
}

close_design
open_checkpoint $routed
# CLKFBOUT and CLKOUT0 both support eighths. Stay within 800 to
# 1200 MHz on the VCO. Start just below the estimated period to
# account for changes to clock uncertainty with different ratios.
set lower [expr {[estimate] - 0.045}]
set pairs {}
for {set k 64} {$k <= 96} {incr k} {
    set m [expr {0.125 * $k}]
    for {set n 64} {$n <= 1024} {incr n} {
        set d [expr {0.125*$n}]
        set p [expr {10.0*$d/$m}]
        if {$p >= $fastest - 0.001} {
            break
        }
        if {$p >= $lower} {
            lappend pairs [list $p $m $d]
        }
    }
}
foreach pair [lsort -real -index 0 $pairs] {
    lassign $pair p m d
    clock_pair $m $d
    set setup [slack setup]
    set hold [slack hold]
    puts "Post-route M=$m D=$d period=[period] setup=$setup hold=$hold"
    if {$setup >= 0 && $hold >= 0 && [period] < $fastest} {
        set fastest [period]
        write_checkpoint -force $routed
        set changed 1
        break
    }
}
close_design
open_checkpoint $routed
if {[slack setup] < 0 || [slack hold] < 0} {
    error "routed checkpoint fails final timing"
}
puts "fmax: [format %.3f [expr {1000.0 / [period]}]] MHz, setup slack [slack setup] ns"
if {$changed} {
    write_bitstream -force [file join $directory system.bit]
}
TCL
vivado -mode batch -nojournal -source "$out/refine.tcl" -tclargs "$out" 1.0 0.625 0.34 0.21 0.115
# Repeat the search starting from the best fractional clock.
vivado -mode batch -nojournal -source "$out/refine.tcl" -tclargs "$out" 0.66 0.41 0.27 0.151
