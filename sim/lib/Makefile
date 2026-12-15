LIB_DIR ?= build

SPIKE_DIR   = spike
SPIKE_BUILD = $(abspath $(SPIKE_DIR)/build)
JOBS       ?= 4

.PHONY: all clean

all: $(LIB_DIR)/libriscv.so

$(LIB_DIR)/libriscv.so:
	@mkdir -p $(LIB_DIR)
	@if [ ! -f $(SPIKE_BUILD)/lib/libriscv.so ]; then \
		cd $(SPIKE_DIR) && ./configure --prefix=$(SPIKE_BUILD) && \
		$(MAKE) -j$(JOBS) && $(MAKE) install; \
	fi
	@cp $(SPIKE_BUILD)/lib/libriscv.so $(LIB_DIR)

clean:
	@rm -rf $(SPIKE_DIR)/build
