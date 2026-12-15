VERILATOR ?= verilator
TOP        = Hamshot

BUILD_DIR = build
OBJ_DIR   = $(BUILD_DIR)/obj
BIN       = $(BUILD_DIR)/emu
WOBJ_DIR  = $(BUILD_DIR)/obj-wave
WBIN      = $(BUILD_DIR)/emu-wave

VSRCS = $(wildcard rtl/*.sv)
CSRCS = $(wildcard src/*.cpp)

CFLAGS = -O2 -std=c++17 -I$(abspath src) -I$(abspath include)

IMAGE ?= app/build/dummy/dummy.bin
SIM_ARGS ?=
TRACE_FILE ?= $(abspath $(BUILD_DIR))/wave.fst

.PHONY: build wave run clean

build: $(BIN)

$(BIN): $(VSRCS) $(CSRCS)
	@mkdir -p $(BUILD_DIR) $(OBJ_DIR)
	$(VERILATOR) --cc --build --exe -j 0 \
		--top $(TOP) \
		--Mdir $(OBJ_DIR) \
		-o $(abspath $(BIN)) \
		-Wno-fatal \
		$(VSRCS) $(CSRCS) \
		-CFLAGS "$(CFLAGS) -I$(abspath $(OBJ_DIR))"

$(WBIN): $(VSRCS) $(CSRCS)
	@mkdir -p $(BUILD_DIR) $(WOBJ_DIR)
	$(VERILATOR) --cc --build --exe -j 0 \
		--trace-fst \
		--top $(TOP) \
		--Mdir $(WOBJ_DIR) \
		-o $(abspath $(WBIN)) \
		-Wno-fatal \
		$(VSRCS) $(CSRCS) \
		-CFLAGS "$(CFLAGS) -DENABLE_TRACE -I$(abspath $(WOBJ_DIR))"

run: build
	@cd $(BUILD_DIR) && ./emu -b$(abspath $(IMAGE)) $(SIM_ARGS)

wave: $(WBIN)
	@cd $(BUILD_DIR) && ./emu-wave -b$(abspath $(IMAGE)) \
		-t$(TRACE_FILE) $(SIM_ARGS)

clean:
	@rm -rf $(BUILD_DIR)
