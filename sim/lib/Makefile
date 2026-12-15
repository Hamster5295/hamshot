SPIKE_DIR   = spike
SPIKE_BUILD = $(abspath $(SPIKE_DIR)/build)
SPIKE_LIB   = $(SPIKE_BUILD)/lib/libriscv.so
JOBS       ?= 4

.PHONY: spike clean

spike: $(SPIKE_LIB)

$(SPIKE_LIB):
	cd $(SPIKE_DIR) && ./configure --prefix=$(SPIKE_BUILD)
	$(MAKE) -C $(SPIKE_DIR) -j$(JOBS)
	$(MAKE) -C $(SPIKE_DIR) install

clean:
	@rm -rf $(SPIKE_DIR)/build
