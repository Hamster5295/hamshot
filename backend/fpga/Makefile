VIVADO ?= vivado
TOP ?= Hamshot
RTL_DIR ?= ../rtl

init:
	@mkdir -p vivado
	@mkdir -p report
	@cd vivado && TOP=$(TOP) RTL_FILE=$(abspath $(RTL_DIR))/$(TOP).sv $(VIVADO) -mode batch -source ../script/init.tcl

run: init
	@cd vivado && TOP=$(TOP) $(VIVADO) -mode batch -source ../script/synth.tcl

synth: init
	@cd vivado && TOP=$(TOP) $(VIVADO) -mode batch -source ../script/synth_only.tcl

clean:
	@rm -rf vivado report

.PHONY: init run clean
