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
set_property CLKOUT0_DIVIDE_F 10.125 [get_cells clock_manager]
write_checkpoint -force [lindex $argv 1]
TCL
vivado -mode batch -nojournal -source "$out/initial_clock.tcl" -tclargs "$checkpoint" "$out/initial_clock.dcp"
checkpoint="$out/initial_clock.dcp"
vivado -mode batch -nojournal -source practice/fmax.tcl -tclargs "$checkpoint" "$out" netdelay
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
puts "CPU frequency [format %.6f $speed] MHz"
TCL
vivado -mode batch -nojournal -source "$out/fine_clock.tcl" -tclargs "$out"
