#include "gdb.h"

#include "emu.h"

#include <cerrno>
#include <cstring>
#include <vector>

namespace {
std::vector<size_t> breakpoints;
}

static gdb_action_t gdb_cont(void *) {
  emu_set_halted(false);
  while (true) {
    if (!emu_step_instruction())
      break;
    if (emu_should_stop())
      return ACT_SHUTDOWN;

    const uint32_t pc = emu_pc();
    for (const auto bp : breakpoints) {
      if (bp == pc)
        return ACT_RESUME;
    }
  }
  return emu_failed() ? ACT_SHUTDOWN : ACT_RESUME;
}

static gdb_action_t gdb_stepi(void *) {
  if (!emu_step_instruction())
    return ACT_SHUTDOWN;
  return ACT_RESUME;
}

static bool gdb_set_bp(void *, size_t addr, bp_type_t type) {
  if (type != BP_SOFTWARE)
    return false;
  for (const auto bp : breakpoints) {
    if (bp == addr)
      return false;
  }
  breakpoints.push_back(addr);
  return true;
}

static bool gdb_del_bp(void *, size_t addr, bp_type_t type) {
  if (type != BP_SOFTWARE)
    return true;
  for (auto it = breakpoints.begin(); it != breakpoints.end(); ++it) {
    if (*it == addr) {
      breakpoints.erase(it);
      break;
    }
  }
  return true;
}

static void gdb_on_interrupt(void *) { emu_set_halted(true); }

static int gdb_read_mem(void *, size_t addr, size_t len, void *val) {
  auto *bytes = static_cast<uint8_t *>(val);
  for (size_t i = 0; i < len; i++) {
    if (!emu_mem_mapped(static_cast<uint32_t>(addr + i)))
      return EFAULT;
    bytes[i] = emu_read_mem(static_cast<uint32_t>(addr + i));
  }
  return 0;
}

static int gdb_write_mem(void *, size_t addr, size_t len, void *val) {
  const auto *bytes = static_cast<const uint8_t *>(val);
  for (size_t i = 0; i < len; i++) {
    if (!emu_write_mem(static_cast<uint32_t>(addr + i), bytes[i]))
      return EFAULT;
  }
  return 0;
}

static int gdb_read_reg(void *, int regno, void *reg_value) {
  if (regno < 0 || regno > 32)
    return EFAULT;
  uint32_t value = regno == 32 ? emu_pc() : emu_reg(regno);
  std::memcpy(reg_value, &value, 4);
  return 0;
}

static int gdb_write_reg(void *, int regno, void *data) {
  if (regno < 0 || regno > 32)
    return EFAULT;
  (void)data;
  return 0;
}

static size_t gdb_get_reg_bytes(int) { return 4; }

target_ops gdb_get_ops() {
  return {
      .cont = gdb_cont,
      .stepi = gdb_stepi,
      .get_reg_bytes = gdb_get_reg_bytes,
      .read_reg = gdb_read_reg,
      .write_reg = gdb_write_reg,
      .read_mem = gdb_read_mem,
      .write_mem = gdb_write_mem,
      .set_bp = gdb_set_bp,
      .del_bp = gdb_del_bp,
      .on_interrupt = gdb_on_interrupt,
  };
}
