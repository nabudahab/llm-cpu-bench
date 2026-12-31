# Audit a submitted routed checkpoint.
# Run: vivado -mode batch -source audit_checkpoint.tcl -tclargs CHECKPOINT OUTPUT
# Writes the reports that evaluate.py reads, and a bitstream made from the
# checkpoint, which must hold the same configuration as the submitted one.
lassign $argv checkpoint output
file mkdir $output
open_checkpoint $checkpoint
set facts [open [file join $output facts.txt] w]
puts $facts "part [get_property PART [current_design]]"
puts $facts "black_boxes [llength [get_cells -quiet -hierarchical -filter {IS_BLACKBOX}]]"
foreach clock [get_clocks] {
    puts $facts "clock $clock [get_property PERIOD $clock]"
}
foreach kind {setup hold} {
    set path [get_timing_paths -quiet -$kind -max_paths 1]
    puts $facts "$kind [expr {[llength $path] ? [get_property SLACK $path] : {none}}]"
}
close $facts
report_timing_summary -delay_type min_max -check_timing_verbose -max_paths 5 -file [file join $output timing.rpt]
report_route_status -file [file join $output route.rpt]
report_exceptions -file [file join $output exceptions.rpt]
report_utilization -file [file join $output utilization.rpt]
report_clock_utilization -file [file join $output clocks.rpt]
report_drc -file [file join $output drc.rpt]
write_xdc -force -exclude_physical [file join $output constraints.xdc]
write_bitstream -force [file join $output checkpoint.bit]
