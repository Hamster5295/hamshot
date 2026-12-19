CROSS_COMPILE ?= riscv64-unknown-elf-
OBJCOPY       := $(CROSS_COMPILE)objcopy

ACT_DIR    ?= repo
ACT_CONFIG   := $(abspath act/test_config.yaml)
ACT_CONFIG_F := $(abspath act/f/test_config.yaml)
BUILD_DIR    ?= ../build/arch-test
ACT_WORK     ?= $(abspath $(BUILD_DIR)/act)
ACT_WORK_F   ?= $(abspath $(BUILD_DIR)/act-f)
VENV         ?= $(abspath $(BUILD_DIR)/venv)
EXTENSIONS   ?= I,M,Zca,Zicsr,Zifencei
EXTENSIONS_F ?= I,M,F,Zca,Zcf,Zicsr,Zifencei
ACT_TEST   ?= rv32i/M/M-div-00

UV             ?= uv

SAIL_SRC       := $(abspath sail)
SAIL_BUILD     := $(abspath $(BUILD_DIR)/sail)
SAIL_DEFAULT   := $(SAIL_BUILD)/c_emulator/sail_riscv_sim
SAIL_RISCV_SIM ?= $(SAIL_DEFAULT)
SAIL_DIR       := $(abspath $(dir $(SAIL_RISCV_SIM)))
SAIL_JOBS      ?= $(shell nproc 2>/dev/null || echo 2)
SAIL_CMAKE_FLAGS ?= -DCMAKE_BUILD_TYPE=RelWithDebInfo \
                    -DDOWNLOAD_GMP=FALSE -DENABLE_RISCV_TESTS=FALSE
EMU            ?= ../../build/single/emu

ACT_RESULTS   = $(ACT_WORK)/hamshot-rv32imc/elfs
ACT_RESULTS_F = $(ACT_WORK_F)/hamshot-rv32imfc/elfs
ACT_ELF       = $(ACT_RESULTS)/$(ACT_TEST).elf
SIM_APP     = $(abspath $(BUILD_DIR)/arch-test.bin)

.DEFAULT_GOAL := image
.PHONY: act-elfs act-elfs-f sail sail-build image sim wave run-all run-all-f clean

# Build Sail from the sail-riscv submodule unless an external simulator is
# supplied via SAIL_RISCV_SIM.
ifeq ($(SAIL_RISCV_SIM),$(SAIL_DEFAULT))
sail: sail-build
else
sail:
	@test -x "$(SAIL_RISCV_SIM)" || { \
		echo "external Sail simulator $(SAIL_RISCV_SIM) is not executable"; exit 1; }
endif

sail-build:
	@test -f "$(SAIL_SRC)/CMakeLists.txt" || { \
		echo "Sail submodule is missing; run:"; \
		echo "  git submodule update --init sim/app/arch-test/sail"; exit 1; }
	@command -v cmake >/dev/null 2>&1 || { echo "cmake is required to build Sail"; exit 1; }
	@command -v c++ >/dev/null 2>&1 || { echo "a C++ compiler is required to build Sail"; exit 1; }
	@command -v sail >/dev/null 2>&1 || { \
		echo "Sail compiler not found; install it (requires >= 0.20.3), e.g. 'opam install sail'"; exit 1; }
	@rev=$$(git -C "$(SAIL_SRC)" rev-parse HEAD); \
	stamp="$(SAIL_BUILD)/.stamp"; \
	if [ "$$(cat "$$stamp" 2>/dev/null)" = "$$rev" ] && [ -x "$(SAIL_DEFAULT)" ]; then \
		exit 0; \
	fi; \
	mkdir -p "$(SAIL_BUILD)" && \
	cmake -S "$(SAIL_SRC)" -B "$(SAIL_BUILD)" $(SAIL_CMAKE_FLAGS) && \
	cmake --build "$(SAIL_BUILD)" --target sail_riscv_sim -j$(SAIL_JOBS) && \
	echo "$$rev" > "$$stamp"

act-elfs: sail
	@mkdir -p $(BUILD_DIR) $(ACT_WORK)
	cd $(ACT_DIR) && \
		UV_PROJECT_ENVIRONMENT=$(VENV) \
		PATH=$(SAIL_DIR):$$PATH \
		$(UV) run --frozen act $(ACT_CONFIG) --extensions $(EXTENSIONS) \
			--workdir $(ACT_WORK)

act-elfs-f: sail
	@mkdir -p $(BUILD_DIR) $(ACT_WORK_F)
	cd $(ACT_DIR) && \
		UV_PROJECT_ENVIRONMENT=$(VENV) \
		PATH=$(SAIL_DIR):$$PATH \
		$(UV) run --frozen act $(ACT_CONFIG_F) --extensions $(EXTENSIONS_F) \
			--workdir $(ACT_WORK_F)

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

run-all-f: act-elfs-f
	@$(MAKE) -C ../.. build
	@test -x $(EMU) || { echo "emulator $(EMU) not built"; exit 1; }
	./run-tests.sh "$(abspath $(EMU))" "$(ACT_RESULTS_F)" \
		"$(BUILD_DIR)/bins-f"

clean:
	@rm -rf $(BUILD_DIR)
