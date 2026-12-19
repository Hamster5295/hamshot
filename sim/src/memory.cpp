#include "memory.h"

#include <cstdio>
#include <fstream>

Memory::Memory() : ram_(kMemSize, 0), clint_(kClintSize, 0) {}

bool Memory::isRam(uint32_t addr) const {
  return addr >= kResetVector && (addr - kResetVector) < kMemSize;
}

bool Memory::isClint(uint32_t addr) const {
  return addr >= kClintBase && (addr - kClintBase) < kClintSize;
}

uint8_t Memory::peek8(uint32_t addr) const {
  return ram_[addr - kResetVector];
}

bool Memory::debugMapped(uint32_t addr) const {
  return isRam(addr) || isClint(addr);
}

uint8_t Memory::debugRead8(uint32_t addr) const {
  if (isRam(addr))
    return ram_[addr - kResetVector];
  if (isClint(addr))
    return clint_[addr - kClintBase];
  return 0;
}

void Memory::debugWrite8(uint32_t addr, uint8_t value) {
  if (isRam(addr))
    ram_[addr - kResetVector] = value;
  else if (isClint(addr))
    clint_[addr - kClintBase] = value;
}

bool Memory::loadImage(const std::string &path, std::string &error) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) {
    error = "image '" + path + "' not found";
    return false;
  }

  const auto size = file.tellg();
  if (size < 0 || static_cast<uint32_t>(size) > kMemSize) {
    error = "image '" + path + "' does not fit in memory";
    return false;
  }

  file.seekg(0);
  file.read(reinterpret_cast<char *>(ram_.data()), size);
  return true;
}

uint64_t Memory::fetch(uint32_t addr, bool &fault) {
  fault = !isRam(addr) || !isRam(addr + 7) || ((addr & 3u) != 0);
  if (fault)
    return 0;

  const auto offset = addr - kResetVector;
  uint64_t value = 0;
  for (int i = 0; i < 8; i++)
    value |= static_cast<uint64_t>(ram_[offset + i]) << (8 * i);
  return value;
}

uint32_t Memory::read(uint32_t addr, bool &fault) {
  if (addr == kUartBase || addr == kSimResultBase) {
    fault = false;
    return 0;
  }
  if (addr == kIrqBase) {
    fault = false;
    return irqPending_;
  }
  if (isClint(addr) && isClint(addr + 3)) {
    fault = false;
    const auto offset = addr - kClintBase;
    return static_cast<uint32_t>(clint_[offset]) |
           (static_cast<uint32_t>(clint_[offset + 1]) << 8) |
           (static_cast<uint32_t>(clint_[offset + 2]) << 16) |
           (static_cast<uint32_t>(clint_[offset + 3]) << 24);
  }

  fault = !isRam(addr) || !isRam(addr + 3);
  if (fault)
    return 0;

  const auto offset = addr - kResetVector;
  return static_cast<uint32_t>(ram_[offset]) |
         (static_cast<uint32_t>(ram_[offset + 1]) << 8) |
         (static_cast<uint32_t>(ram_[offset + 2]) << 16) |
         (static_cast<uint32_t>(ram_[offset + 3]) << 24);
}

bool Memory::write(uint32_t addr, uint32_t data, uint8_t strb, bool &stop,
                   int &result) {
  for (int i = 0; i < 4; i++) {
    if (((strb >> i) & 1u) == 0)
      continue;
    const uint32_t byte_addr = addr + i;
    const bool is_mmio =
        (byte_addr >= kUartBase && byte_addr < kUartBase + 4) ||
        (byte_addr >= kSimResultBase && byte_addr < kSimResultBase + 4) ||
        (byte_addr >= kIrqBase && byte_addr < kIrqBase + 4);
    if (!is_mmio && !isRam(byte_addr) && !isClint(byte_addr))
      return true;
  }

  if (resvValid_ && (addr & ~3u) == resvAddr_)
    resvValid_ = false;

  for (int i = 0; i < 4; i++) {
    if (((strb >> i) & 1u) == 0)
      continue;

    const uint32_t byte_addr = addr + i;
    const uint8_t value = static_cast<uint8_t>(data >> (8 * i));

    if (byte_addr >= kUartBase && byte_addr < kUartBase + 4) {
      std::putchar(value);
      std::fflush(stdout);
    } else if (byte_addr >= kSimResultBase &&
               byte_addr < kSimResultBase + 4) {
      if (byte_addr == kSimResultBase) {
        result = value;
        stop   = true;
      }
    } else if (byte_addr >= kIrqBase && byte_addr < kIrqBase + 4) {
      if (byte_addr == kIrqBase)
        irqPending_ = value;
    } else if (isClint(byte_addr)) {
      clint_[byte_addr - kClintBase] = value;
    } else {
      ram_[byte_addr - kResetVector] = value;
    }
  }
  return false;
}

uint32_t Memory::atomic(uint32_t addr, uint32_t op, uint32_t src,
                        bool &fault, bool &stop, int &result) {
  fault = false;
  stop = false;
  result = 0;
  const uint32_t wordAddr = addr & ~3u;
  if (!isRam(wordAddr) || !isRam(wordAddr + 3)) {
    fault = true;
    return 0;
  }
  auto readWord = [&]() -> uint32_t {
    const auto off = wordAddr - kResetVector;
    return static_cast<uint32_t>(ram_[off]) |
           (static_cast<uint32_t>(ram_[off + 1]) << 8) |
           (static_cast<uint32_t>(ram_[off + 2]) << 16) |
           (static_cast<uint32_t>(ram_[off + 3]) << 24);
  };
  auto writeWord = [&](uint32_t value) {
    const auto off = wordAddr - kResetVector;
    ram_[off] = static_cast<uint8_t>(value);
    ram_[off + 1] = static_cast<uint8_t>(value >> 8);
    ram_[off + 2] = static_cast<uint8_t>(value >> 16);
    ram_[off + 3] = static_cast<uint8_t>(value >> 24);
  };
  const uint32_t old = readWord();
  switch (op) {
  case 0: // lr
    resvValid_ = true;
    resvAddr_ = wordAddr;
    return old;
  case 1: { // sc
    const bool ok = resvValid_ && resvAddr_ == wordAddr;
    resvValid_ = false;
    if (!ok)
      return 1;
    writeWord(src);
    return 0;
  }
  case 2: // swap
    writeWord(src);
    break;
  case 3: // add
    writeWord(old + src);
    break;
  case 4: // xor
    writeWord(old ^ src);
    break;
  case 5: // and
    writeWord(old & src);
    break;
  case 6: // or
    writeWord(old | src);
    break;
  case 7: // min
    writeWord(static_cast<int32_t>(old) < static_cast<int32_t>(src) ? old : src);
    break;
  case 8: // max
    writeWord(static_cast<int32_t>(old) > static_cast<int32_t>(src) ? old : src);
    break;
  case 9: // minu
    writeWord(old < src ? old : src);
    break;
  case 10: // maxu
    writeWord(old > src ? old : src);
    break;
  default:
    fault = true;
    return 0;
  }
  if (resvValid_ && resvAddr_ == wordAddr)
    resvValid_ = false;
  return old;
}
