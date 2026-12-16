VIVADO ?= vivado

init:
	@mkdir -p vivado
	@mkdir -p report
	@cd vivado && $(VIVADO) -mode batch -source ../script/init.tcl

run: init
	@cd vivado && $(VIVADO) -mode batch -source ../script/synth.tcl

clean:
	@rm -rf vivado report

.PHONY: init run clean
