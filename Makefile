PRJ    = hamshot
TARGET ?= hamshot.Cli
TOP = $(if $(filter dual,$(CORE)),HamshotDual,Hamshot)
SIM_RTL_DIR = sim/rtl/$(CORE)
BUILD_RTL_DIR = build/rtl/$(CORE)

# The core selection (single / dual)
CORE   ?= single
ifeq ($(filter $(CORE),single dual),)
$(error CORE must be single or dual, got '$(CORE)')
endif

MILL = ./mill
JAVA = java

BUILD_DIR = build
TEST_DIR  = $(BUILD_DIR)/test

TEST_TARGET ?= $(TARGET)
TEST_NAME   = $(lastword $(subst ., ,$(TEST_TARGET)))
TEST_TARGET_DIR = $(TEST_DIR)/$(TEST_NAME)

BACKEND_DIR = backend
ASIC_DIR = $(BACKEND_DIR)/asic
FPGA_DIR = $(BACKEND_DIR)/fpga

.PHONY: verilog verilog-sim verilog-synth verilog-asic verilog-fpga init-fpga \
        sim wave header gdb-server gdb synth fpga-synth asic fpga backend arch-test arch-test-f \
        depth-fpga depth-asic depth \
        test-all test test-wave format lib sonatype clean

# Generate / Tests

SIM_CONFIG ?= config/sim.toml

verilog-sim:
	@echo "Exporting SystemVerilog for Simulation ($(CORE))..."
	@rm -rf $(SIM_RTL_DIR)
	@$(MILL) $(PRJ).runMain $(TARGET) --target-dir $(SIM_RTL_DIR) --config $(SIM_CONFIG) --core $(CORE)

verilog-synth:
	@echo "Exporting SystemVerilog for Synthesis ($(CORE))..."
	@rm -rf $(BUILD_RTL_DIR)
	@$(MILL) $(PRJ).runMain $(TARGET) --target-dir $(BUILD_RTL_DIR) --config config/synth.toml --core $(CORE)

verilog-asic:
	@echo "Exporting SystemVerilog for ASIC Analysis ($(CORE))..."
	@rm -f $(ASIC_DIR)/rtl/Hamshot.sv
	@rm -rf $(ASIC_DIR)/rtl/$(CORE)
	@$(MILL) $(PRJ).runMain $(TARGET) --target-dir $(ASIC_DIR)/rtl/$(CORE) --config config/asic.toml --core $(CORE)

verilog-fpga:
	@echo "Exporting SystemVerilog for FPGA Analysis ($(CORE))..."
	@rm -f $(FPGA_DIR)/rtl/Hamshot.sv
	@rm -rf $(FPGA_DIR)/rtl/$(CORE)
	@$(MILL) $(PRJ).runMain $(TARGET) --target-dir $(FPGA_DIR)/rtl/$(CORE) --config config/fpga.toml --core $(CORE)

verilog: verilog-sim

test-all:
	@echo Conducting all Tests..
	@$(MILL) $(PRJ).test

test:
	@echo Conducting Test for $(TEST_TARGET)
	@$(MILL) $(PRJ).test.testOnly $(TEST_TARGET) -v

test-wave:
	@mkdir -p $(TEST_DIR)
	@rm -rf $(TEST_TARGET_DIR)
	@echo Conducting Test for $(TEST_TARGET) with Waveform
	@$(MILL) $(PRJ).test.testOnly $(TEST_TARGET) --verbose -- -DemitVcd=1

format:
	@$(MILL) _.reformat

# Simulation with Verilator

SIM_DIR = sim

APP ?= dummy
APP_DIR = $(SIM_DIR)/app/$(APP)
APP_ELF = $(SIM_DIR)/app/build/$(APP)/$(APP).elf

# Simulator flags forwarded through the app Makefiles to sim/Makefile.
# CoreMark reads the free-running cycle CSR, which is not cycle-identical to Spike.
ifeq ($(CORE),dual)
DIFF ?= 0
else ifneq ($(filter coremark virt-smoke,$(APP)),)
DIFF ?= 0
else
DIFF ?= 1
endif
CYCLES ?=
VERBOSE ?=
STATS ?=
SIM_MAKE_FLAGS = CORE=$(CORE) DIFF=$(DIFF) CYCLES=$(CYCLES) VERBOSE=$(VERBOSE) STATS=$(STATS)

sim: verilog-sim
	@$(MAKE) -C $(APP_DIR) sim $(SIM_MAKE_FLAGS)

wave: verilog-sim
	@$(MAKE) -C $(APP_DIR) wave $(SIM_MAKE_FLAGS)

header: verilog-sim
	@$(MAKE) -C $(SIM_DIR) header $(SIM_MAKE_FLAGS)

gdb-server: verilog-sim
	@$(MAKE) -C $(SIM_DIR) gdb-server $(SIM_MAKE_FLAGS)

GDB ?= riscv64-unknown-elf-gdb

gdb:
	@$(MAKE) -C $(APP_DIR) image
	@$(GDB) --command=script/sim.gdb $(APP_ELF)

synth: verilog-synth
	@$(MAKE) -C $(BACKEND_DIR) synth TOP=$(TOP) RTL_DIR=$(abspath $(BUILD_RTL_DIR))

# ASIC synthesis and STA

asic: verilog-asic
	@$(MAKE) -C $(ASIC_DIR) all TOP=$(TOP) RTL_DIR=$(abspath $(ASIC_DIR)/rtl/$(CORE))

# FPGA synthesis, place and route

init-fpga: verilog-fpga
	@$(MAKE) -C $(FPGA_DIR) init TOP=$(TOP) RTL_DIR=$(abspath $(FPGA_DIR)/rtl/$(CORE))

fpga: verilog-fpga
	@$(MAKE) -C $(FPGA_DIR) run TOP=$(TOP) RTL_DIR=$(abspath $(FPGA_DIR)/rtl/$(CORE))

fpga-synth: verilog-fpga
	@$(MAKE) -C $(FPGA_DIR) synth TOP=$(TOP) RTL_DIR=$(abspath $(FPGA_DIR)/rtl/$(CORE))

backend: fpga asic

# Logic Depth Lint

depth-fpga: verilog-fpga
	@$(MAKE) -C $(BACKEND_DIR)/depth fpga

depth-asic: verilog-asic
	@$(MAKE) -C $(BACKEND_DIR)/depth asic

depth: depth-fpga depth-asic

arch-test: CORE := single
arch-test: verilog-sim
	@$(MAKE) -C sim/app/arch-test run-all

arch-test-f: CORE := single
arch-test-f: SIM_CONFIG := config/sim-f.toml
arch-test-f: verilog-sim
	@$(MAKE) -C sim/app/arch-test run-all-f

# Publish

MVN_DIR ?= .deps

lib:
	@echo Publishing M2 library to $(MVN_DIR)...
	@$(MILL) $(PRJ).publishM2Local --m2RepoPath $(abspath $(MVN_DIR))

sonatype:
	@echo Publishing to Sonatype...
	@$(MILL) $(PRJ).publishSonatypeCentral

# Clean up

clean:
	@$(MAKE) -C $(SIM_DIR) clean
	@$(MAKE) -C $(BACKEND_DIR) clean
	@rm -rf $(BUILD_DIR)
