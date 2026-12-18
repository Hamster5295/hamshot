# FPGA target: 150 MHz core clock. Port timing constraints are intentionally
# omitted: the target metric is the internal 150 MHz clock period.
set clk_period 6.667

set clk_port [get_ports clock]
create_clock -name clock -period $clk_period $clk_port
