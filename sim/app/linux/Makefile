# Linux + OpenSBI firmware build for the Hamshot virt-style platform.
#
# This app has its own build pipeline rather than sim/app/build.c.mk, but it
# reuses sim/app/sim.mk so that `make sim APP=linux CORE=dual` works through the
# normal emulator entry point.

LINUX_DIR   ?= kernel
OPENSBI_DIR ?= opensbi
BUSYBOX_DIR ?= busybox

CROSS_COMPILE ?= riscv32-linux-musl-
KERNEL_CROSS_COMPILE  ?= $(CROSS_COMPILE)
OPENSBI_CROSS_COMPILE ?= $(CROSS_COMPILE)
BUSYBOX_CROSS_COMPILE ?= $(CROSS_COMPILE)
JOBS          ?= $(shell nproc 2>/dev/null || echo 4)
APP_CUSTOM_CLEAN := 1

include ../sim.mk

# sim.mk defines BUILD_DIR=../build, OBJ_DIR=../build/linux and
# IMAGE=../build/linux/linux.
OUT_DIR      := $(OBJ_DIR)
DTB          := $(OUT_DIR)/hamshot-virt.dtb
LINUX_BUILD  := $(OUT_DIR)/kernel
OPENSBI_BUILD:= $(OUT_DIR)/opensbi
BUSYBOX_BUILD:= $(OUT_DIR)/busybox
ROOTFS_DIR   := $(OUT_DIR)/rootfs
ROOTFS_READY := $(ROOTFS_DIR)/.ready
ROOTFS_CPIO  := $(OUT_DIR)/rootfs.cpio.gz
LINUX_CONFIG := $(LINUX_BUILD)/.config
KERNEL_IMAGE := $(LINUX_BUILD)/arch/riscv/boot/Image
OPENSBI_FW   := $(OPENSBI_BUILD)/platform/generic/firmware/fw_payload.bin
FINAL_BIN    := $(IMAGE).bin
FW_MEM_START := 0x80000000
FW_PAYLOAD_OFFSET ?= 0x00400000

ROOTFS_FILES := $(shell find rootfs -type f 2>/dev/null | sort)

.PHONY: all image firmware dtb rootfs kernel opensbi busybox clean

all: image
firmware: image
image: $(FINAL_BIN)

$(OUT_DIR):
	@mkdir -p $(OUT_DIR)

# ---------------------------------------------------------------------------
# Device tree
# ---------------------------------------------------------------------------
$(DTB): dts/hamshot-virt.dts | $(OUT_DIR)
	@echo "+ DTC $@"
	@dtc -I dts -O dtb -q -o $@ $<

dtb: $(DTB)

# ---------------------------------------------------------------------------
# BusyBox and minimal rootfs
# ---------------------------------------------------------------------------
$(BUSYBOX_BUILD)/.config: configs/busybox.config | $(OUT_DIR)
	@mkdir -p $(BUSYBOX_BUILD)
	@cp $< $@
	@yes '' | $(MAKE) -C $(BUSYBOX_DIR) O=$(abspath $(BUSYBOX_BUILD)) \
		ARCH=riscv CROSS_COMPILE=$(BUSYBOX_CROSS_COMPILE) oldconfig >/dev/null

$(BUSYBOX_BUILD)/busybox: $(BUSYBOX_BUILD)/.config
	@echo "+ BUSYBOX"
	@$(MAKE) -C $(BUSYBOX_DIR) O=$(abspath $(BUSYBOX_BUILD)) \
		ARCH=riscv CROSS_COMPILE=$(BUSYBOX_CROSS_COMPILE) -j$(JOBS)

busybox: $(BUSYBOX_BUILD)/busybox

$(ROOTFS_READY): $(ROOTFS_FILES) $(BUSYBOX_BUILD)/busybox
	@echo "+ ROOTFS"
	@rm -rf $(ROOTFS_DIR)
	@mkdir -p $(ROOTFS_DIR)
	@cp -a rootfs/. $(ROOTFS_DIR)/
	@mkdir -p $(ROOTFS_DIR)/dev $(ROOTFS_DIR)/proc $(ROOTFS_DIR)/sys $(ROOTFS_DIR)/tmp
	@chmod 1777 $(ROOTFS_DIR)/tmp
	@$(MAKE) -C $(BUSYBOX_DIR) O=$(abspath $(BUSYBOX_BUILD)) \
		ARCH=riscv CROSS_COMPILE=$(BUSYBOX_CROSS_COMPILE) \
		CONFIG_PREFIX=$(abspath $(ROOTFS_DIR)) install >/dev/null
	@touch $@

$(ROOTFS_CPIO): $(ROOTFS_READY)
	@echo "+ INITRAMFS $@"
	@(cd $(ROOTFS_DIR) && find . -print0 | \
		cpio --null -o --format=newc --owner=0:0 2>/dev/null | \
		gzip -9) > $@.tmp
	@mv $@.tmp $@

rootfs: $(ROOTFS_CPIO)

# ---------------------------------------------------------------------------
# Linux kernel (RV32)
# ---------------------------------------------------------------------------
$(LINUX_CONFIG): configs/linux.config | $(OUT_DIR)
	@mkdir -p $(LINUX_BUILD)
	@cp $< $@
	@$(LINUX_DIR)/scripts/config --file $@ \
		--set-str INITRAMFS_SOURCE "$(abspath $(ROOTFS_CPIO))"
	@$(MAKE) -C $(LINUX_DIR) O=$(abspath $(LINUX_BUILD)) \
		ARCH=riscv CROSS_COMPILE=$(KERNEL_CROSS_COMPILE) olddefconfig >/dev/null

$(KERNEL_IMAGE): $(LINUX_CONFIG) $(ROOTFS_CPIO)
	@echo "+ LINUX Image"
	@$(MAKE) -C $(LINUX_DIR) O=$(abspath $(LINUX_BUILD)) \
		ARCH=riscv CROSS_COMPILE=$(KERNEL_CROSS_COMPILE) -j$(JOBS) Image

kernel: $(KERNEL_IMAGE)

# ---------------------------------------------------------------------------
# OpenSBI fw_payload (embeds FDT and Linux Image)
# ---------------------------------------------------------------------------
$(OPENSBI_FW): $(DTB) $(KERNEL_IMAGE)
	@echo "+ OPENSBI fw_payload"
	@mkdir -p $(OPENSBI_BUILD)
	@$(MAKE) -C $(OPENSBI_DIR) O=$(abspath $(OPENSBI_BUILD)) \
		PLATFORM=generic PLATFORM_RISCV_XLEN=32 \
		CROSS_COMPILE=$(OPENSBI_CROSS_COMPILE) \
		FW_TEXT_START=$(FW_MEM_START) \
		FW_FDT_PATH=$(abspath $(DTB)) \
		FW_PAYLOAD_PATH=$(abspath $(KERNEL_IMAGE)) \
		FW_PAYLOAD_OFFSET=$(FW_PAYLOAD_OFFSET) \
		-j$(JOBS)

opensbi: $(OPENSBI_FW)

$(FINAL_BIN): $(OPENSBI_FW)
	@echo "+ FIRMWARE $@"
	@cp $< $@

clean:
	@echo "Removing Linux build directory"
	@rm -rf $(OUT_DIR)
