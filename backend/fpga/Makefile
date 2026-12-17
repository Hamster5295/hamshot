VIVADO ?= vivado

init:
	@mkdir -p vivado
	@mkdir -p report
	@cd vivado && $(VIVADO) -mode batch -source ../script/init.tcl

run: init
	@cd vivado && $(VIVADO) -mode batch -source ../script/synth.tcl

synth: init
	@cd vivado && $(VIVADO) -mode batch -source ../script/synth_only.tcl

clean:
	@rm -rf vivado report

.PHONY: init run clean
