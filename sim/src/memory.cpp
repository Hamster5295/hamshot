#include "memory.h"

#include <cstdio>
#include <fstream>

namespace {
bool inRange(uint32_t addr, uint32_t base, uint32_t size) {
  return addr >= base && (addr - base) < size;
}
bool legacyIrqBit(const std::array<uint8_t, 2> &pending, int hart,
                  uint8_t mask) {
  return hart >= 0 && hart < 2 && (pending[hart] & mask) != 0;
}
} // namespace

Memory::Memory() : ram_(kMemSize, 0) {}

bool Memory::isRam(uint32_t addr) const {
  return addr >= kResetVector && (addr - kResetVector) < kMemSize;
}

bool Memory::isClint(uint32_t addr) const {
  return inRange(addr, kClintBase, kClintSize);
}

bool Memory::isPlic(uint32_t addr) const {
  return inRange(addr, kPlicBase, kPlicSize);
}

bool Memory::isUart(uint32_t addr) const {
  return inRange(addr, kUartBase, kUartSize);
}

bool Memory::isTestFinisher(uint32_t addr) const {
  return inRange(addr, kTestFinisherBase, kTestFinisherSize);
}

uint8_t Memory::peek8(uint32_t addr) const {
  return ram_[addr - kResetVector];
}

bool Memory::debugMapped(uint32_t addr) const {
  return isRam(addr) || isClint(addr) || isPlic(addr) || isUart(addr) ||
         isTestFinisher(addr) ||
         inRange(addr, kIrqBase, kIrqSize) ||
         inRange(addr, kSimResultBase, kSimResultSize);
}

uint8_t Memory::debugRead8(uint32_t addr) {
  if (isRam(addr))
    return ram_[addr - kResetVector];
  bool fault = false;
  const uint32_t word = read(addr & ~3u, fault);
  if (fault)
    return 0;
  return static_cast<uint8_t>(word >> (8u * (addr & 3u)));
}

void Memory::debugWrite8(uint32_t addr, uint8_t value) {
  if (isRam(addr)) {
    ram_[addr - kResetVector] = value;
    return;
  }
  bool stop = false;
  int result = 0;
  const uint32_t shift = 8u * (addr & 3u);
  write(addr & ~3u, static_cast<uint32_t>(value) << shift,
        static_cast<uint8_t>(1u << (addr & 3u)), stop, result);
}

bool Memory::loadImage(const std::string &path, std::string &error) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) {
    error = "image '" + path + "' not found";
    return false;
  }

  const auto size = file.tellg();
  if (size < 0) {
    error = "image '" + path + "' has invalid size";
    return false;
  }
  if (static_cast<uint32_t>(size) > kMemSize) {
    error = "image '" + path + "' does not fit in memory";
    return false;
  }
  if (size > 0) {
    file.seekg(0);
    file.read(reinterpret_cast<char *>(ram_.data()), size);
  }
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
  fault = false;
  if (isUart(addr)) {
    const uint32_t value = uart_.readWord(addr - kUartBase);
    syncPeripherals();
    return value;
  }
  if (isClint(addr))
    return clint_.readWord(addr - kClintBase);
  if (isPlic(addr))
    return plic_.readWord(addr - kPlicBase);
  if (isTestFinisher(addr) || inRange(addr, kSimResultBase, kSimResultSize))
    return 0;
  if (inRange(addr, kIrqBase, kIrqSize)) {
    const uint32_t offset = addr - kIrqBase;
    if ((offset & 3u) == 0 && offset / 4u < 2u)
      return irqPending_[offset / 4u];
    return 0;
  }
  if (!isRam(addr) || !isRam(addr + 3)) {
    fault = true;
    return 0;
  }
  const auto offset = addr - kResetVector;
  return static_cast<uint32_t>(ram_[offset]) |
         (static_cast<uint32_t>(ram_[offset + 1]) << 8) |
         (static_cast<uint32_t>(ram_[offset + 2]) << 16) |
         (static_cast<uint32_t>(ram_[offset + 3]) << 24);
}

bool Memory::write(uint32_t addr, uint32_t data, uint8_t strb, bool &stop,
                   int &result, bool writeback) {
  auto mapped = [&](uint32_t byteAddr) {
    return isRam(byteAddr) || isClint(byteAddr) || isPlic(byteAddr) ||
           isUart(byteAddr) || isTestFinisher(byteAddr) ||
           inRange(byteAddr, kIrqBase, kIrqSize) ||
           inRange(byteAddr, kSimResultBase, kSimResultSize);
  };
  for (int i = 0; i < 4; i++) {
    if (((strb >> i) & 1u) == 0)
      continue;
    if (!mapped(addr + i))
      return true;
  }

  if (resvValid_ && (addr & ~3u) == resvAddr_) {
    if (!writeback) {
      resvValid_ = false;
    } else {
      const auto off = (addr & ~3u) - kResetVector;
      uint32_t oldWord = 0;
      if (isRam((addr & ~3u))) {
        oldWord = static_cast<uint32_t>(ram_[off]) |
                  (static_cast<uint32_t>(ram_[off + 1]) << 8) |
                  (static_cast<uint32_t>(ram_[off + 2]) << 16) |
                  (static_cast<uint32_t>(ram_[off + 3]) << 24);
      }
      uint32_t newWord = oldWord;
      for (int i = 0; i < 4; i++) {
        if (((strb >> i) & 1u) == 0)
          continue;
        const uint32_t mask = ~(0xffu << (8 * i));
        newWord = (newWord & mask) | (((data >> (8 * i)) & 0xffu) << (8 * i));
      }
      if (newWord != oldWord)
        resvValid_ = false;
    }
  }
  if (isUart(addr)) {
    uart_.writeWord(addr - kUartBase, data, strb);
    syncPeripherals();
    return false;
  }
  if (isClint(addr)) {
    clint_.writeWord(addr - kClintBase, data, strb);
    return false;
  }
  if (isPlic(addr)) {
    plic_.writeWord(addr - kPlicBase, data, strb);
    return false;
  }
  if (isTestFinisher(addr)) {
    if (addr == kTestFinisherBase && (strb & 1u)) {
      const uint32_t command = data & 0xffffu;
      if (command == 0x5555u) {
        result = 0;
        stop = true;
      } else if (command == 0x3333u) {
        result = static_cast<int>((data >> 16) & 0xffffu);
        stop = true;
      } else if (command == 0x7777u) {
        result = 0;
        stop = true;
      }
    }
    return false;
  }
  if (inRange(addr, kSimResultBase, kSimResultSize)) {
    if (addr == kSimResultBase && (strb & 1u)) {
      result = static_cast<int>(data & 0xffu);
      stop = true;
    }
    return false;
  }
  if (inRange(addr, kIrqBase, kIrqSize)) {
    const uint32_t offset = addr - kIrqBase;
    if ((offset & 3u) == 0 && offset / 4u < 2u && (strb & 1u))
      irqPending_[offset / 4u] = static_cast<uint8_t>(data & 0xffu);
    return false;
  }

  for (int i = 0; i < 4; i++) {
    if (((strb >> i) & 1u) == 0)
      continue;
    const uint32_t byteAddr = addr + i;
    ram_[byteAddr - kResetVector] =
        static_cast<uint8_t>(data >> (8u * i));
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

void Memory::tick() {
  clint_.tick();
  uart_.tick();
  syncPeripherals();
}

void Memory::syncPeripherals() {
  plic_.setSourceLevel(Plic::kUart0Irq, uart_.irqLevel());
}

bool Memory::irqSoftware(int hart) const {
  return (hart >= 0 && hart < Clint::kHarts && clint_.softwareIrq(hart)) ||
         legacyIrqBit(irqPending_, hart, 1u);
}

bool Memory::irqTimer(int hart) const {
  return (hart >= 0 && hart < Clint::kHarts && clint_.timerIrq(hart)) ||
         legacyIrqBit(irqPending_, hart, 2u);
}

bool Memory::irqExternal(int hart) const {
  return (hart >= 0 && hart < 2 && plic_.irq(hart, false)) ||
         legacyIrqBit(irqPending_, hart, 4u);
}

bool Memory::irqSupervisorExternal(int hart) const {
  return (hart >= 0 && hart < 2 && plic_.irq(hart, true)) ||
         legacyIrqBit(irqPending_, hart, 8u);
}
