TOP ?= Hamshot
RTL_DIR ?= ../build/rtl
RTL_FILES = $(shell find $(RTL_DIR) -maxdepth 1 -name "*.sv" | sort)
BUILD  = build

.PHONY: synth clean

synth:
	@mkdir -p $(BUILD)
	@yosys -p "read_verilog -sv $(RTL_FILES); synth -top $(TOP); check; stat" \
		> $(BUILD)/synth.log
	@grep -A20 "Printing statistics" $(BUILD)/synth.log | tail -21

clean:
	@rm -rf $(BUILD)
	@$(MAKE) -C asic clean
	@$(MAKE) -C fpga clean
	@$(MAKE) -C depth clean
