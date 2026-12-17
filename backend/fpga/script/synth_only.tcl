open_project hamshot.xpr

synth_design -top Hamshot -directive PerformanceOptimized -retiming -flatten_hierarchy full
opt_design -retarget -propconst -sweep -resynth_remap

report_timing -sort_by group -max_paths 256 -path_type summary -file ../report/timing.synth.summary.rpt
report_timing -sort_by group -nworst 20 -file ../report/timing.synth.rpt
report_utilization -file ../report/util.synth.rpt
report_utilization -hierarchical -file ../report/util.synth.hier.rpt
