# FPGA target: 90 MHz core clock with L1 caches enabled. Port timing constraints
# are intentionally omitted: the target metric is the internal core clock period.
set clk_period 11.111

set clk_port [get_ports clock]
create_clock -name clock -period $clk_period $clk_port
