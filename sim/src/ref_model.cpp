#include "ref_model.h"

#include <cstdio>

namespace {

uint32_t sext(uint32_t value, int bits) {
  const uint32_t sign = 1u << (bits - 1);
  return (value ^ sign) - sign;
}

uint32_t immI(uint32_t inst) { return sext(inst >> 20, 12); }

uint32_t immS(uint32_t inst) {
  return sext(((inst >> 25) << 5) | ((inst >> 7) & 0x1fu), 12);
}

uint32_t immB(uint32_t inst) {
  const uint32_t value = (((inst >> 31) & 1u) << 12) |
                         (((inst >> 7) & 1u) << 11) |
                         (((inst >> 25) & 0x3fu) << 5) |
                         (((inst >> 8) & 0xfu) << 1);
  return sext(value, 13);
}

uint32_t immU(uint32_t inst) { return inst & 0xfffff000u; }

uint32_t immJ(uint32_t inst) {
  const uint32_t value = (((inst >> 31) & 1u) << 20) |
                         (((inst >> 12) & 0xffu) << 12) |
                         (((inst >> 20) & 1u) << 11) |
                         (((inst >> 21) & 0x3ffu) << 1);
  return sext(value, 21);
}

} // namespace

RefModel::RefModel(const std::vector<uint8_t> &image) : mem_(image) {}

bool RefModel::isRam(uint32_t addr) const {
  return addr >= kResetVector && (addr - kResetVector) < mem_.size();
}

uint32_t RefModel::readWord(uint32_t addr) const {
  const auto offset = addr - kResetVector;
  return static_cast<uint32_t>(mem_[offset]) |
         (static_cast<uint32_t>(mem_[offset + 1]) << 8) |
         (static_cast<uint32_t>(mem_[offset + 2]) << 16) |
         (static_cast<uint32_t>(mem_[offset + 3]) << 24);
}

uint32_t RefModel::load(uint32_t addr, int size, bool sign_extend,
                        bool &fault) const {
  if (addr == kUartBase || addr == kSimResultBase) {
    fault = false;
    return 0;
  }

  fault = !isRam(addr) || !isRam(addr + size - 1);
  if (fault)
    return 0;

  const auto offset = addr - kResetVector;
  uint32_t value = 0;
  for (int i = 0; i < size; i++)
    value |= static_cast<uint32_t>(mem_[offset + i]) << (8 * i);

  if (sign_extend && size == 1)
    return sext(value, 8);
  if (sign_extend && size == 2)
    return sext(value, 16);
  return value;
}

void RefModel::store(uint32_t addr, uint32_t value, int size) {
  if (!isRam(addr) || !isRam(addr + size - 1))
    return;
  if (addr == kUartBase || addr == kSimResultBase)
    return;

  const auto offset = addr - kResetVector;
  for (int i = 0; i < size; i++)
    mem_[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

bool RefModel::compareStore(uint32_t addr, int size, const Memory &memory,
                            std::string &error) const {
  if (addr == kUartBase || addr == kSimResultBase)
    return true;

  for (int i = 0; i < size; i++) {
    const uint32_t byte_addr = addr + i;
    if (!isRam(byte_addr))
      continue;
    if (!memory.isRam(byte_addr)) {
      error = "reference store targets memory missing from DUT";
      return false;
    }
    const uint8_t expected = mem_[byte_addr - kResetVector];
    const uint8_t actual   = memory.peek8(byte_addr);
    if (expected != actual) {
      char buffer[128];
      std::snprintf(buffer, sizeof(buffer),
                    "memory mismatch at 0x%08x: DUT 0x%02x, REF 0x%02x",
                    byte_addr, actual, expected);
      error = buffer;
      return false;
    }
  }
  return true;
}

bool RefModel::step(const CommitRecord &dut, const Memory &memory,
                    std::string &error) {
  if (trapped_) {
    error = "instruction retired after reference trapped";
    return false;
  }

  if (dut.pc != pc_) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer),
                  "PC mismatch: DUT 0x%08x, REF 0x%08x", dut.pc, pc_);
    error = buffer;
    return false;
  }

  const bool fetch_fault = !isRam(pc_) || (pc_ & 3u) != 0 || !isRam(pc_ + 3);
  if (fetch_fault) {
    if (!dut.trap) {
      error = "DUT did not trap on instruction fetch fault";
      return false;
    }
    trapped_ = true;
    return true;
  }

  const uint32_t inst = readWord(pc_);
  if (dut.inst != inst) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer),
                  "instruction mismatch at 0x%08x: DUT 0x%08x, REF 0x%08x",
                  pc_, dut.inst, inst);
    error = buffer;
    return false;
  }

  const uint32_t opcode = inst & 0x7fu;
  const uint32_t rd     = (inst >> 7) & 0x1fu;
  const uint32_t funct3 = (inst >> 12) & 0x7u;
  const uint32_t rs1    = (inst >> 15) & 0x1fu;
  const uint32_t rs2    = (inst >> 20) & 0x1fu;
  const uint32_t funct7 = inst >> 25;

  const uint32_t a = regs_[rs1];
  const uint32_t b = regs_[rs2];

  uint32_t next_pc     = pc_ + 4;
  bool write_rd        = false;
  uint32_t result      = 0;
  bool expect_trap     = false;
  bool is_store        = false;
  uint32_t store_addr  = 0;
  uint32_t store_value = 0;
  int store_size       = 0;

  switch (opcode) {
  case 0x37: // LUI
    write_rd = true;
    result   = immU(inst);
    break;
  case 0x17: // AUIPC
    write_rd = true;
    result   = pc_ + immU(inst);
    break;
  case 0x6f: // JAL
    write_rd = true;
    result   = pc_ + 4;
    next_pc  = pc_ + immJ(inst);
    break;
  case 0x67: // JALR
    if (funct3 != 0) {
      expect_trap = true;
    } else {
      write_rd = true;
      result   = pc_ + 4;
      next_pc  = (a + immI(inst)) & ~1u;
    }
    break;
  case 0x63: { // BRANCH
    bool take = false;
    switch (funct3) {
    case 0: take = a == b; break;
    case 1: take = a != b; break;
    case 4: take = static_cast<int32_t>(a) < static_cast<int32_t>(b); break;
    case 5: take = static_cast<int32_t>(a) >= static_cast<int32_t>(b); break;
    case 6: take = a < b; break;
    case 7: take = a >= b; break;
    default: expect_trap = true; break;
    }
    if (!expect_trap)
      next_pc = take ? pc_ + immB(inst) : pc_ + 4;
    break;
  }
  case 0x03: { // LOAD
    const uint32_t addr = a + immI(inst);
    int size = 4;
    bool sign = true;
    switch (funct3) {
    case 0: size = 1; sign = true; break;
    case 1: size = 2; sign = true; break;
    case 2: size = 4; sign = true; break;
    case 4: size = 1; sign = false; break;
    case 5: size = 2; sign = false; break;
    default: expect_trap = true; break;
    }
    if (!expect_trap && (addr & (size - 1)) != 0)
      expect_trap = true;
    if (!expect_trap) {
      bool fault = false;
      result     = load(addr, size, sign, fault);
      if (fault)
        expect_trap = true;
      else
        write_rd = true;
    }
    break;
  }
  case 0x23: { // STORE
    int size = 4;
    switch (funct3) {
    case 0: size = 1; break;
    case 1: size = 2; break;
    case 2: size = 4; break;
    default: expect_trap = true; break;
    }
    const uint32_t addr = a + immS(inst);
    if (!expect_trap && (addr & (size - 1)) != 0)
      expect_trap = true;
    if (!expect_trap) {
      const bool is_mmio = addr == kUartBase || addr == kSimResultBase;
      if (!is_mmio && (!isRam(addr) || !isRam(addr + size - 1))) {
        expect_trap = true;
      } else {
        is_store    = true;
        store_addr  = addr;
        store_value = b;
        store_size  = size;
      }
    }
    break;
  }
  case 0x13: { // OP-IMM
    const uint32_t imm   = immI(inst);
    const uint32_t shamt = (inst >> 20) & 0x1fu;
    switch (funct3) {
    case 0: write_rd = true; result = a + imm; break;
    case 2: write_rd = true;
      result = static_cast<int32_t>(a) < static_cast<int32_t>(imm); break;
    case 3: write_rd = true; result = a < imm; break;
    case 4: write_rd = true; result = a ^ imm; break;
    case 6: write_rd = true; result = a | imm; break;
    case 7: write_rd = true; result = a & imm; break;
    case 1:
      if (funct7 != 0) {
        expect_trap = true;
      } else {
        write_rd = true;
        result   = a << shamt;
      }
      break;
    case 5:
      if (funct7 == 0) {
        write_rd = true;
        result   = a >> shamt;
      } else if (funct7 == 0x20) {
        write_rd = true;
        result   = static_cast<uint32_t>(static_cast<int32_t>(a) >> shamt);
      } else {
        expect_trap = true;
      }
      break;
    }
    break;
  }
  case 0x33: { // OP
    const uint32_t shamt = b & 0x1fu;
    switch (funct3) {
    case 0:
      if (funct7 == 0) {
        write_rd = true;
        result   = a + b;
      } else if (funct7 == 0x20) {
        write_rd = true;
        result   = a - b;
      } else {
        expect_trap = true;
      }
      break;
    case 1:
      if (funct7 == 0) {
        write_rd = true;
        result   = a << shamt;
      } else {
        expect_trap = true;
      }
      break;
    case 2:
      if (funct7 == 0) {
        write_rd = true;
        result   = static_cast<int32_t>(a) < static_cast<int32_t>(b);
      } else {
        expect_trap = true;
      }
      break;
    case 3:
      if (funct7 == 0) {
        write_rd = true;
        result   = a < b;
      } else {
        expect_trap = true;
      }
      break;
    case 4:
      if (funct7 == 0) {
        write_rd = true;
        result   = a ^ b;
      } else {
        expect_trap = true;
      }
      break;
    case 5:
      if (funct7 == 0) {
        write_rd = true;
        result   = a >> shamt;
      } else if (funct7 == 0x20) {
        write_rd = true;
        result   = static_cast<uint32_t>(static_cast<int32_t>(a) >> shamt);
      } else {
        expect_trap = true;
      }
      break;
    case 6:
      if (funct7 == 0) {
        write_rd = true;
        result   = a | b;
      } else {
        expect_trap = true;
      }
      break;
    case 7:
      if (funct7 == 0) {
        write_rd = true;
        result   = a & b;
      } else {
        expect_trap = true;
      }
      break;
    }
    break;
  }
  case 0x0f: // FENCE / FENCE.I
    if (funct3 != 0 && funct3 != 1)
      expect_trap = true;
    break;
  case 0x73: // ECALL / EBREAK
    if (funct3 == 0 && (inst == 0x00000073u || inst == 0x00100073u))
      expect_trap = true;
    else
      expect_trap = true;
    break;
  default:
    expect_trap = true;
    break;
  }

  if (dut.trap != expect_trap) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer),
                  "trap mismatch at 0x%08x: DUT %d, REF %d", pc_, dut.trap,
                  expect_trap);
    error = buffer;
    return false;
  }

  if (expect_trap) {
    trapped_ = true;
    return true;
  }

  const bool expect_write = write_rd && rd != 0;
  if (dut.reg_write != expect_write) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer),
                  "register write mismatch at 0x%08x: DUT %d, REF %d", pc_,
                  dut.reg_write, expect_write);
    error = buffer;
    return false;
  }

  if (expect_write && (dut.rd != rd || dut.wdata != result)) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer),
                  "write mismatch at 0x%08x: DUT x%u=0x%08x, REF x%u=0x%08x",
                  pc_, dut.rd, dut.wdata, rd, result);
    error = buffer;
    return false;
  }

  if (write_rd && rd != 0)
    regs_[rd] = result;

  if (is_store) {
    store(store_addr, store_value, store_size);
    if (!compareStore(store_addr, store_size, memory, error))
      return false;
  }

  regs_[0] = 0;
  pc_      = next_pc;
  return true;
}
