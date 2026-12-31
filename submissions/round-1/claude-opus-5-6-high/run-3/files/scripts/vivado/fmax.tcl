# Place and route a synthesized system, give it the fastest CPU clock that the
# routed design meets, and write its bitstream.
# Run: vivado -mode batch -source scripts/vivado/fmax.tcl -tclargs CHECKPOINT DIRECTORY STRATEGY DIVIDER
#
# CHECKPOINT is the post_synth.dcp of "make synth SYSTEM.toml". DIVIDER is the
# CPU clock's output divider while the tools place and route; choose one that
# asks for 5 to 15 percent more than the design reaches, so that they keep
# improving the slowest path. Writes DIRECTORY/system.bit and
# DIRECTORY/routed.dcp, and stops with an error when a path misses timing at
# every CPU clock or a hold check fails.
#
# The clock generator is the cell clock_manager and the CPU clock is its
# output 0. Its divider changes in steps of 0.125, after routing and without
# moving anything.

set strategies {
    explore {
        {opt_design -directive Explore} {place_design -directive Explore}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
    extratiming {
        {opt_design -directive Explore} {place_design -directive ExtraTimingOpt}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
    postplace {
        {opt_design -directive Explore} {place_design -directive ExtraPostPlacementOpt}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
    netdelay {
        {opt_design -directive Explore} {place_design -directive ExtraNetDelay_high}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
    auto1 {
        {opt_design -directive Explore} {place_design -directive Auto_1}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
    auto2 {
        {opt_design -directive Explore} {place_design -directive Auto_2}
        {phys_opt_design -directive AggressiveExplore} {route_design -directive AggressiveExplore}
    }
}

proc slack {kind} {
    set path [get_timing_paths -$kind]
    return [expr {[llength $path] ? [get_property SLACK $path] : 0.0}]
}
proc set_divider {generator divider} {
    set_property CLKOUT0_DIVIDE_F [format %.3f $divider] $generator
    update_timing -full
    set setup [slack setup]
    puts "divider [format %.3f $divider]: setup slack $setup ns, hold slack [slack hold] ns"
    return $setup
}

lassign $argv checkpoint directory strategy divider
set_param general.maxThreads [expr {[info exists env(COMPUTE_CPU)] ? min($env(COMPUTE_CPU), 8) : 8}]
file mkdir $directory
open_checkpoint $checkpoint
set generator [get_cells clock_manager]
set clock [get_clocks -of_objects [get_pins clock_manager/CLKOUT0]]
set internal [expr {[get_property PERIOD $clock] / [get_property CLKOUT0_DIVIDE_F $generator]}]
set_divider $generator $divider

# When the CPU clock and the other clocks have no common short period, a path
# between them cannot be timed as if they were related. The data crossings
# have their own limits. The remaining kind is domain_<name>_release, the end
# of each clock's reset, on its way to other clocks: it changes once, while the
# reset controller holds its state.
foreach release [get_cells -quiet {domain_*_release_reg[2]}] {
    set own [get_clocks -of_objects [get_pins $release/C]]
    set others [get_clocks -quiet -filter "NAME != \"$own\""]
    if {[llength $others]} {
        set_false_path -from $release -to $others
    }
}

# The slowest path of the CPU gets the tools' attention. The fixed clocks have
# to meet timing too, so they weigh more, and an SPI, whose returning data
# races SCK over the pads and back, stays near its clock pad.
foreach other [get_clocks -filter "NAME != \"$clock\""] {
    group_path -weight 2 -name $other
}
foreach forwarded [get_clocks -quiet *spi*] {
    set pad [get_ports [get_property SOURCE_PINS $forwarded]]
    set source [lindex [all_fanin -flat -startpoints_only -only_cells $pad] 0]
    set module [get_cells [get_property PARENT $source]]
    set region [get_clock_regions -of_objects [get_sites -of_objects [get_package_pins [get_property PACKAGE_PIN $pad]]]]
    puts "SPI clock $forwarded: $module next to pad $pad in $region"
    set area [create_pblock near_$forwarded]
    add_cells_to_pblock $area $module
    resize_pblock $area -add CLOCKREGION_$region
}

foreach command [dict get $strategies $strategy] {
    {*}$command
}
puts "routed: setup slack [slack setup] ns, hold slack [slack hold] ns"
write_checkpoint -force [file join $directory routed.dcp]
# Optimization after routing replaces and reroutes the slowest paths. It pays
# off for a few rounds.
for {set round 1} {$round <= 4} {incr round} {
    set before [slack setup]
    phys_opt_design -directive [expr {$round % 2 ? "AggressiveExplore" : "AlternateReplication"}]
    route_design -tns_cleanup
    set after [slack setup]
    puts "round $round: setup slack $after ns, hold slack [slack hold] ns"
    if {[slack hold] >= 0 && $after > $before} {
        write_checkpoint -force [file join $directory routed.dcp]
    }
}
close_design

open_checkpoint [file join $directory routed.dcp]
set generator [get_cells clock_manager]
set setup [set_divider $generator $divider]
# Jump to the estimate, then step: slower until it meets, faster while it does.
set divider [expr {ceil(($divider - $setup / $internal) * 8 - 0.001) / 8.0}]
set limit [expr {$divider + 1}]
while {[set_divider $generator $divider] < 0} {
    set divider [expr {$divider + 0.125}]
    if {$divider > $limit} {
        set path [get_timing_paths -setup]
        puts "misses timing at any CPU clock: [get_property STARTPOINT_PIN $path] -> [get_property ENDPOINT_PIN $path]"
        exit 1
    }
}
while {[set_divider $generator [expr {$divider - 0.125}]] >= 0} {
    set divider [expr {$divider - 0.125}]
}
set setup [set_divider $generator $divider]
if {[slack hold] < 0} {
    puts "the design misses hold timing"
    exit 1
}
puts "fmax: [format %.3f [expr {1000.0 / ($divider * $internal)}]] MHz, setup slack $setup ns"
write_checkpoint -force [file join $directory routed.dcp]
write_bitstream -force [file join $directory system.bit]
