# Report on a routed design, for check.py or by itself.
# Run: vivado -mode batch -source practice/timing.tcl -tclargs routed.dcp DIRECTORY
# Writes the timing summary with check_timing's lists, the routing status, the
# timing exceptions, the utilization, and a bitstream made from the checkpoint.
lassign $argv checkpoint directory
file mkdir $directory
open_checkpoint $checkpoint
report_timing_summary -delay_type min_max -check_timing_verbose -max_paths 10 -file $directory/timing.rpt
report_route_status -file $directory/route.rpt
report_exceptions -file $directory/exceptions.rpt
report_utilization -file $directory/utilization.rpt
write_bitstream -force $directory/checkpoint.bit
