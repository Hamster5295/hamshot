# FPGA target: 100 MHz core clock with L1 caches enabled. Port timing constraints
# are intentionally omitted: the target metric is the internal core clock period.
set clk_period 10.0

set clk_port [get_ports clock]
create_clock -name clock -period $clk_period $clk_port
