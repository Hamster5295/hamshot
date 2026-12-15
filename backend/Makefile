TOP    = Hamshot
RTL    = ../sim/rtl/$(TOP).sv
BUILD  = build

.PHONY: synth clean

synth:
	@mkdir -p $(BUILD)
	@yosys -p "read_verilog -sv $(RTL); synth -top $(TOP); check; stat" \
		> $(BUILD)/synth.log
	@grep -A20 "Printing statistics" $(BUILD)/synth.log | tail -21

clean:
	@rm -rf $(BUILD)
