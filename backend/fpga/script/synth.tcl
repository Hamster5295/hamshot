open_project hamshot.xpr

set top_name [expr {[info exists ::env(TOP)] ? $::env(TOP) : "Hamshot"}]
synth_design -top $top_name -directive PerformanceOptimized -retiming -flatten_hierarchy full
opt_design -retarget -propconst -sweep -resynth_remap

report_timing -sort_by group -max_paths 256 -path_type summary -file ../report/timing.synth.summary.rpt
report_utilization -file ../report/util.synth.rpt

place_design -directive ExtraTimingOpt
phys_opt_design -directive AggressiveExplore
report_timing -sort_by group -max_paths 64 -path_type summary -file ../report/timing.place.summary.rpt
route_design -directive Explore
phys_opt_design -directive AggressiveFanoutOpt
phys_opt_design -directive AggressiveExplore

report_timing -sort_by group -max_paths 256 -path_type summary -file ../report/timing.summary.rpt
report_timing -sort_by group -nworst 20 -file ../report/timing.rpt
report_timing -delay_type min -sort_by group -nworst 20 -file ../report/timing.hold.rpt
report_timing_summary -file ../report/timing_summary.rpt
report_utilization -file ../report/util.rpt
report_utilization -hierarchical -file ../report/util.hier.rpt
report_power -file ../report/power.rpt
report_route_status -file ../report/route.rpt
