TOP ?= Hamshot

PDK = icsprout55
PDK_DIR = /opt/pdk/icsprout55

BUILD_DIR = build
SYN_DIR = $(BUILD_DIR)/syn
REPORT_DIR = $(BUILD_DIR)/report

STA ?= sta
CLK_FREQ_MHZ ?= 300
CLK_PORT_NAME ?= clock
CLK_IO_PCT ?= 0.2

RTL_DIR ?= $(BUILD_DIR)/rtl
VSRCS = $(shell find $(RTL_DIR) -name "*.sv")
NETLIST = $(SYN_DIR)/$(TOP).netlist.v

DEFAULT_GOAL := all

syn: $(NETLIST)
$(NETLIST): $(VSRCS)
	@rm -rf $(SYN_DIR)
	@mkdir -p $(SYN_DIR)
	@echo tcl script/syn.tcl $(TOP) $(PDK) $(PDK_DIR) \"$(VSRCS)\" $(NETLIST) | \
		CLK_FREQ_MHZ=$(CLK_FREQ_MHZ) \
		yosys -g -l $(SYN_DIR)/yosys.log -s -
	-@rm -rf abc.history

sta: $(NETLIST)
	@echo Running OpenSTA...
	@rm -rf $(REPORT_DIR)
	@mkdir -p $(REPORT_DIR)
	@TOP=$(TOP) PDK=$(PDK) PDK_DIR=$(PDK_DIR) \
		NETLIST=$(abspath $(NETLIST)) REPORT_DIR=$(abspath $(REPORT_DIR)) \
		CLK_FREQ_MHZ=$(CLK_FREQ_MHZ) CLK_PORT_NAME=$(CLK_PORT_NAME) \
		CLK_IO_PCT=$(CLK_IO_PCT) \
		$(STA) -no_init -no_splash -exit script/sta.tcl

all: syn sta

clean:
	@rm -rf build $(REPORT_DIR)

.PHONY: syn sta all clean
