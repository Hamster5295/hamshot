VERILATOR ?= verilator
TOP        = Hamshot

BUILD_DIR = build
OBJ_DIR   = $(BUILD_DIR)/obj
BIN       = $(BUILD_DIR)/emu
WOBJ_DIR  = $(BUILD_DIR)/obj-wave
WBIN      = $(BUILD_DIR)/emu-wave

VSRCS = $(wildcard rtl/*.sv) $(wildcard rtl/verification/*.sv)
CSRCS = $(wildcard src/*.cpp)

SPIKE_BUILD = lib/spike/build
SPIKE_LIB   = $(SPIKE_BUILD)/lib/libriscv.so
SPIKE_INC   = $(abspath $(SPIKE_BUILD)/include)
SPIKE_LDIR  = $(abspath $(SPIKE_BUILD)/lib)

CFLAGS = -O2 -std=c++17 -I$(abspath src) -I$(abspath include) \
         -I$(SPIKE_INC)
LDFLAGS = -L$(SPIKE_LDIR) -Wl,-rpath,$(SPIKE_LDIR) -lriscv

IMAGE ?= app/build/dummy/dummy.bin
SIM_ARGS ?=
TRACE_FILE ?= $(abspath $(BUILD_DIR))/wave.fst

.PHONY: build wave run clean spike

build: $(BIN)
spike: $(SPIKE_LIB)

$(SPIKE_LIB):
	@$(MAKE) -C lib spike JOBS=$(JOBS)

$(BIN): $(VSRCS) $(CSRCS) $(SPIKE_LIB)
	@mkdir -p $(BUILD_DIR) $(OBJ_DIR)
	$(VERILATOR) --cc --build --exe -j 0 \
		--top $(TOP) \
		-Irtl/verification \
		--Mdir $(OBJ_DIR) \
		-o $(abspath $(BIN)) \
		-Wno-fatal \
		$(VSRCS) $(CSRCS) \
		-LDFLAGS "$(LDFLAGS)" \
		-CFLAGS "$(CFLAGS) -I$(abspath $(OBJ_DIR))"

$(WBIN): $(VSRCS) $(CSRCS) $(SPIKE_LIB)
	@mkdir -p $(BUILD_DIR) $(WOBJ_DIR)
	$(VERILATOR) --cc --build --exe -j 0 \
		--trace-fst \
		--top $(TOP) \
		-Irtl/verification \
		--Mdir $(WOBJ_DIR) \
		-o $(abspath $(WBIN)) \
		-Wno-fatal \
		$(VSRCS) $(CSRCS) \
		-LDFLAGS "$(LDFLAGS)" \
		-CFLAGS "$(CFLAGS) -DENABLE_TRACE -I$(abspath $(WOBJ_DIR))"

run: build
	@cd $(BUILD_DIR) && ./emu -b$(abspath $(IMAGE)) $(SIM_ARGS)

wave: $(WBIN)
	@cd $(BUILD_DIR) && ./emu-wave -b$(abspath $(IMAGE)) \
		-t$(TRACE_FILE) $(SIM_ARGS)

clean:
	@rm -rf $(BUILD_DIR)
