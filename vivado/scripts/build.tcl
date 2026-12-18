# Full PYNQ-Z2 build: block design -> synthesis -> implementation -> bitstream.
#   cd vivado && vivado -mode batch -source scripts/build.tcl [-tclargs bd_only]
# Uses the packaged HLS IP in ../hls/ip and writes volte.bit/.hwh + reports to vivado/output.
# One job at a time keeps peak memory near 3 GB (two parallel IP synth runs ran out of 16 GB).
set here  [file dirname [file normalize [info script]]]
set root  [file normalize $here/..]
set build $root/build
set out   $root/output
set bd_only [expr {[lindex $argv 0] eq "bd_only"}]
set_param general.maxThreads 2

create_project volte $build -part xc7z020clg400-1 -force
file mkdir $build/ip_repo
set_property ip_repo_paths $build/ip_repo [current_project]
update_ip_catalog
foreach z [glob $root/../hls/ip/*.zip] { update_ip_catalog -add_ip $z -repo_path $build/ip_repo }
update_ip_catalog
add_files -norecurse $root/rtl/volte_latmon.v
update_compile_order -fileset sources_1

source $here/volte_bd.tcl
add_files -norecurse [make_wrapper -files [get_files volte.bd] -top]
set_property top volte_wrapper [current_fileset]
if {$bd_only} { puts "BD_ONLY_DONE"; return }

launch_runs impl_1 -to_step write_bitstream -jobs 1
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { error "implementation failed, see $build" }

file mkdir $out
file copy -force $build/volte.runs/impl_1/volte_wrapper.bit $out/volte.bit
file copy -force $build/volte.gen/sources_1/bd/volte/hw_handoff/volte.hwh $out/volte.hwh
open_run impl_1
report_utilization    -file $out/utilization.rpt
report_utilization -hierarchical -file $out/utilization_hier.rpt
report_timing_summary -file $out/timing_summary.rpt
report_power          -file $out/power.rpt
puts "BITSTREAM_DONE: $out/volte.bit"
