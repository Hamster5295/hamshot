PRJ    = hamshot
TARGET ?= hamshot.Cli

MILL = ./mill
JAVA = java

BUILD_DIR = build
TEST_DIR  = $(BUILD_DIR)/test

TEST_TARGET ?= $(TARGET)
TEST_NAME   = $(lastword $(subst ., ,$(TEST_TARGET)))
TEST_TARGET_DIR = $(TEST_DIR)/$(TEST_NAME)

APP ?= dummy

.PHONY: verilog sim wave synth arch-test image test-all test test-wave format \
        lib sonatype clean

# Generate / Tests

verilog:
	@echo Exporting SystemVerilog...
	@rm -rf sim/rtl
	@$(MILL) $(PRJ).runMain $(TARGET) --target-dir sim/rtl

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

# Simulation

image:
	@$(MAKE) -C sim/app/$(APP) image

sim: verilog image
	@$(MAKE) -C sim run IMAGE=app/build/$(APP)/$(APP).bin

wave: verilog image
	@$(MAKE) -C sim wave IMAGE=app/build/$(APP)/$(APP).bin

synth: verilog
	@$(MAKE) -C backend synth

arch-test: verilog
	@$(MAKE) -C sim build
	@$(MAKE) -C sim/app/arch-test run-all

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
	@$(MAKE) -C sim clean
	@$(MAKE) -C sim/app/$(APP) clean
	@$(MAKE) -C backend clean
