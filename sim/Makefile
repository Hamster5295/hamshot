CORE ?= single
ifeq ($(filter $(CORE),single dual),)
$(error CORE must be single or dual, got '$(CORE)')
endif
TOP = $(if $(filter dual,$(CORE)),HamshotDual,Hamshot)

VERILATOR := verilator

BUILD_DIR = build/$(CORE)
OBJ_DIR = $(BUILD_DIR)/obj/sim
LIB_DIR = build/obj
RTL_DIR ?= rtl/$(CORE)
BIN_NAME = emu
BIN = $(BUILD_DIR)/$(BIN_NAME)

DIFF ?= 1
ifdef APP_DIR
SIMFLAGS += -b$(APP_DIR)
endif
ifdef CYCLES
SIMFLAGS += -n$(CYCLES)
endif
ifeq ($(DIFF),0)
SIMFLAGS += --no-diff
endif
ifdef VERBOSE
SIMFLAGS += --verbose
endif
ifdef STATS
SIMFLAGS += --stats
endif

LIB = lib
LIB_LIST += libgdbstub.a libriscv.so
LIBS = $(addprefix $(LIB_DIR)/, $(LIB_LIST))

CFLAGS += $(addprefix -I, $(abspath $(OBJ_DIR)) $(abspath src) $(abspath include) $(abspath lib/spike/build/include) $(abspath lib/mini-gdbstub/include))
CFLAGS += -std=c++17 -O2 -Wno-write-strings
LDFLAGS += $(addprefix -L, $(abspath $(LIB_DIR)))
LDFLAGS += -Wl,-rpath,$(abspath $(LIB_DIR)) -lgdbstub -lriscv

VFLAGS += --no-timing
VFLAGS += -I$(RTL_DIR)/verification

COMMON_CSRCS = $(shell find -L src -name "*.c" ! -path "src/port/*") $(shell find -L src -name "*.cpp" ! -path "src/port/*")
CSRCS = $(COMMON_CSRCS) src/port/$(CORE).cpp
VSRCS = $(shell find -L $(RTL_DIR) -name "*.sv")
SRCS = $(VSRCS) $(CSRCS)

$(LIBS):
	@$(MAKE) -C $(LIB) all LIB_DIR=$(abspath $(LIB_DIR))

build: $(LIBS)
	-@rm -f $(BIN)
	@mkdir -p $(OBJ_DIR) $(BUILD_DIR)
	@$(VERILATOR) --cc --build -j 0 \
		$(SRCS) \
		$(VFLAGS) \
		-LDFLAGS "$(LDFLAGS)" \
		-CFLAGS "$(CFLAGS)" \
		--top $(TOP) \
		--Mdir $(OBJ_DIR) \
		--exe -o $(abspath $(BIN))

sim: build
	@cd $(BUILD_DIR) && ./$(BIN_NAME) $(SIMFLAGS)

wave: OBJ_DIR = $(BUILD_DIR)/obj/wave
wave: VFLAGS += --trace-fst
wave: CFLAGS += -DENABLE_TRACE
wave: SIMFLAGS += -t$(basename $(APP_DIR)).fst
wave: build
	@cd $(BUILD_DIR) && ./$(BIN_NAME) $(SIMFLAGS)

header: OBJ_DIR = $(BUILD_DIR)/obj/wave
header: VFLAGS += --trace-fst
header: CFLAGS += -DENABLE_TRACE
header: build

gdb-server: header
	@cd $(BUILD_DIR) && ./$(BIN_NAME) $(SIMFLAGS)

clean:
	@rm -rf $(BUILD_DIR)
	@rm -rf app/build
	@rm -rf rtl/*

.PHONY: build gdb-server header clean sim wave
