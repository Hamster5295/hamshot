TARGET ?= $(notdir $(shell pwd))
CORE ?= single
BUILD_DIR = ../build
OBJ_DIR = $(BUILD_DIR)/$(TARGET)
IMAGE = $(OBJ_DIR)/$(TARGET)
$(shell mkdir -p $(OBJ_DIR))

SIM_FLAGS = CORE=$(CORE) $(if $(DIFF),DIFF=$(DIFF)) $(if $(CYCLES),CYCLES=$(CYCLES)) \
            $(if $(VERBOSE),VERBOSE=$(VERBOSE)) $(if $(STATS),STATS=$(STATS))

sim: image
	@$(MAKE) -C ../.. sim APP_DIR=$(abspath $(IMAGE)).bin $(SIM_FLAGS)

wave: image
	@$(MAKE) -C ../.. wave APP_DIR=$(abspath $(IMAGE)).bin $(SIM_FLAGS)

ifndef APP_CUSTOM_CLEAN
clean:
	@echo Removing build directory
	@rm -rf $(BUILD_DIR)
endif

.DEFAULT_GOAL := image
.PHONY: image clean
