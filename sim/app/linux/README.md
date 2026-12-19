# Hamshot Linux Firmware

This directory builds an OpenSBI + Linux firmware image for the Hamshot
virt-style platform. The kernel, OpenSBI and BusyBox sources are included as
git submodules:

- `kernel/`  — Linux kernel v6.6.99 (RV32)
- `opensbi/` — OpenSBI v1.5.1 generic platform firmware
- `busybox/` — BusyBox 1.36.1, minimal static root filesystem

## Prerequisites

A RISC-V 32-bit Linux userland toolchain is required for BusyBox. The default
is `riscv32-linux-musl-`; override `CROSS_COMPILE` if your toolchain has a
different prefix:

```sh
make CROSS_COMPILE=/path/to/riscv32-linux-musl- -C sim/app/linux firmware
```

BusyBox must be built for the RV32IMAC soft-float ABI (`-march=rv32imac
-mabi=ilp32`). Toolchains that default to `rv32imafdc`/`ilp32d` (hard-float)
cannot link soft-float BusyBox against their libc.

The kernel and OpenSBI build can optionally use a different compiler prefix
(for example `riscv64-linux-gnu-`, whose GCC still supports RV32 code
generation, when BusyBox uses a separate RV32 userland toolchain):

```sh
make -C sim/app/linux firmware \
  KERNEL_CROSS_COMPILE=riscv64-linux-gnu- \
  OPENSBI_CROSS_COMPILE=riscv64-linux-gnu- \
  BUSYBOX_CROSS_COMPILE=/path/to/riscv32-linux-musl-
```

The kernel and OpenSBI can use the same toolchain. Host tools required:
`make`, `dtc`, `cpio`, `gzip`, `flex`, `bison`, `bc`, `openssl` headers.

## Build

```sh
git submodule update --init sim/app/linux/kernel \
    sim/app/linux/opensbi sim/app/linux/busybox

make -C sim/app/linux firmware
```

The final firmware is written to:

```text
sim/app/build/linux/linux.bin
```

Intermediate artifacts (kernel `Image`, OpenSBI firmware, DTB, rootfs cpio)
are kept under `sim/app/build/linux/`.

The firmware uses the following memory layout:

- RAM: `0x80000000`, 128 MiB (must match emulator/PMA configuration)
- OpenSBI: `0x80000000`
- Linux `Image` payload: `0x80400000`
- CLINT: `0x02000000` (64 KiB)
- PLIC: `0x0c000000` (4 MiB)
- UART0 (16550): `0x10000000`, IRQ 10
- SiFive test finisher: `0x00100000`

## Integration with the emulator build system

The directory integrates with `sim/app/sim.mk` using the standard
`APP=linux` image flow. Once the emulator RAM/PMA mapping is expanded to
cover the 128 MiB DTS memory layout, the firmware can be loaded through the
normal simulation entry point:

```sh
make sim APP=linux CORE=dual
```

The firmware is a single OpenSBI `fw_payload` binary with the Linux kernel and
device tree embedded. The minimal BusyBox initramfs is embedded in the kernel.
