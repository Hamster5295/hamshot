CROSS_COMPILE ?= riscv64-unknown-elf-
CC      := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
OBJDUMP := $(CROSS_COMPILE)objdump

BUILD_DIR = ../build/$(TARGET)
IMAGE     = $(BUILD_DIR)/$(TARGET)

SRCS := $(wildcard *.c) $(wildcard *.S) \
        $(wildcard ../common/*.c) $(wildcard ../common/*.S)

MARCH ?= rv32imc_zicsr
MABI  ?= ilp32

CFLAGS := -march=$(MARCH) -mabi=$(MABI) -mcmodel=medany -mstrict-align \
          -fno-pic -ffreestanding -fno-builtin -fno-stack-protector \
          -fno-asynchronous-unwind-tables -ffunction-sections -fdata-sections \
          -O2 -g -Wall -Werror -I../common/include

LDFLAGS := -march=$(MARCH) -mabi=$(MABI) -T../linker.ld -nostdlib -static \
           -Wl,--gc-sections -Wl,--start-group -lgcc -Wl,--end-group \
           -Wl,-Map=$(IMAGE).map

.PHONY: image clean

image: $(IMAGE).bin

$(IMAGE).elf: $(SRCS) ../linker.ld ../common.mk
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) $(LDFLAGS) -o $@
	$(OBJDUMP) -d $@ > $(IMAGE).dump

$(IMAGE).bin: $(IMAGE).elf
	$(OBJCOPY) -S -O binary $< $@

clean:
	@rm -rf $(BUILD_DIR)
