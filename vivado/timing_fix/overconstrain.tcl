# usage: vivado -mode batch -source overconstrain.tcl -tclargs <impl_1 run folder holding design_1_wrapper_opt.dcp>
set R [file normalize [lindex $argv 0]]
open_checkpoint $R/design_1_wrapper_opt.dcp
proc wns {} { return [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] }
proc whs {} { return [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]] }
set clk [get_clocks clk_fpga_0]
set_clock_uncertainty -setup 0.5 $clk
place_design -directive ExtraTimingOpt
phys_opt_design -directive AggressiveExplore
puts "PLACED (overconstrained) WNS=[wns]"
route_design -directive AggressiveExplore
puts "ROUTED (overconstrained) WNS=[wns] WHS=[whs]"
phys_opt_design -directive AggressiveExplore
set_clock_uncertainty -setup 0.0 $clk
puts "FINAL (real constraints) WNS=[wns] WHS=[whs]"
report_timing_summary -max_paths 5 -file timing_overconstrained.rpt
report_utilization -file util_overconstrained.rpt
report_route_status -file route_status_oc.rpt
write_checkpoint -force design_1_wrapper_routed_oc.dcp
if {[wns] > 0.042 && [whs] >= 0} { write_bitstream -force design_1_wrapper_oc.bit; puts "BITSTREAM WRITTEN" }
