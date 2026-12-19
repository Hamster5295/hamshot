open_project hamshot.xpr

set top_name [expr {[info exists ::env(TOP)] ? $::env(TOP) : "Hamshot"}]
synth_design -top $top_name -directive PerformanceOptimized -retiming -flatten_hierarchy full
opt_design -retarget -propconst -sweep -resynth_remap

report_timing -sort_by group -max_paths 2000 -nworst 1 -path_type summary -file ../report/timing.synth.summary.rpt
report_timing -sort_by group -nworst 20 -file ../report/timing.synth.rpt
report_utilization -file ../report/util.synth.rpt
report_utilization -hierarchical -file ../report/util.synth.hier.rpt
