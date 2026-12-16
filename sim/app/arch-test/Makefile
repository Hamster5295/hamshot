CROSS_COMPILE ?= riscv64-unknown-elf-
OBJCOPY       := $(CROSS_COMPILE)objcopy

ACT_DIR    ?= ../riscv-arch-test
ACT_CONFIG := $(abspath act/test_config.yaml)
BUILD_DIR  ?= ../build/arch-test
ACT_WORK   ?= $(abspath $(BUILD_DIR)/act)
VENV       ?= $(abspath $(BUILD_DIR)/venv)
EXTENSIONS ?= I,M,Zca,Zicsr,Zifencei
ACT_TEST   ?= rv32i/M/M-div-00

UV             ?= uv
SAIL_RISCV_SIM ?= sail_riscv_sim
SAIL_DIR       := $(abspath $(dir $(SAIL_RISCV_SIM)))
EMU            ?= ../../build/emu

ACT_RESULTS = $(ACT_WORK)/hamshot-rv32imc/elfs
ACT_ELF     = $(ACT_RESULTS)/$(ACT_TEST).elf
SIM_APP     = $(abspath $(BUILD_DIR)/arch-test.bin)

.DEFAULT_GOAL := image
.PHONY: act-elfs image sim wave run-all clean

act-elfs:
	@mkdir -p $(BUILD_DIR) $(ACT_WORK)
	cd $(ACT_DIR) && \
		UV_PROJECT_ENVIRONMENT=$(VENV) \
		PATH=$(SAIL_DIR):$$PATH \
		$(UV) run --frozen act $(ACT_CONFIG) --extensions $(EXTENSIONS) \
			--workdir $(ACT_WORK)

image: act-elfs
	@mkdir -p $(BUILD_DIR)
	$(OBJCOPY) -O binary $(ACT_ELF) $(BUILD_DIR)/arch-test.bin

SIM_FLAGS = $(if $(DIFF),DIFF=$(DIFF)) $(if $(CYCLES),CYCLES=$(CYCLES)) \
            $(if $(VERBOSE),VERBOSE=$(VERBOSE)) $(if $(STATS),STATS=$(STATS))

sim: image
	@$(MAKE) -C ../.. sim APP_DIR=$(SIM_APP) $(SIM_FLAGS)

wave: image
	@$(MAKE) -C ../.. wave APP_DIR=$(SIM_APP) $(SIM_FLAGS)

run-all: act-elfs
	@$(MAKE) -C ../.. build
	@test -x $(EMU) || { echo "emulator $(EMU) not built"; exit 1; }
	./run-tests.sh "$(abspath $(EMU))" "$(ACT_RESULTS)" \
		"$(BUILD_DIR)/bins"

clean:
	@rm -rf $(BUILD_DIR)
