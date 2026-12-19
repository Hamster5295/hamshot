#include "devices/clint.h"

namespace {
constexpr uint32_t kMsipBase = 0x0000;
constexpr uint32_t kMtimecmpBase = 0x4000;
constexpr uint32_t kMtimeBase = 0xBFF8;

uint64_t mergeByte(uint64_t old, uint32_t byteOffset, uint8_t value) {
  const uint32_t shift = (byteOffset & 7u) * 8u;
  const uint64_t mask = uint64_t(0xff) << shift;
  return (old & ~mask) | (uint64_t(value) << shift);
}
} // namespace

void Clint::tick() { mtime_++; }

uint32_t Clint::readWord(uint32_t offset) const {
  offset &= ~3u;
  if (offset >= kMsipBase && offset < kMsipBase + 4u * kHarts) {
    const uint32_t hart = (offset - kMsipBase) / 4u;
    return msip_[hart] & 1u;
  }
  if (offset >= kMtimecmpBase &&
      offset < kMtimecmpBase + 8u * kHarts) {
    const uint32_t hart = (offset - kMtimecmpBase) / 8u;
    const bool high = ((offset - kMtimecmpBase) & 7u) != 0;
    const uint64_t v = mtimecmp_[hart];
    return high ? static_cast<uint32_t>(v >> 32)
                : static_cast<uint32_t>(v);
  }
  if (offset == kMtimeBase)
    return static_cast<uint32_t>(mtime_);
  if (offset == kMtimeBase + 4u)
    return static_cast<uint32_t>(mtime_ >> 32);
  return 0;
}

void Clint::writeWord(uint32_t offset, uint32_t data, uint8_t strb) {
  for (uint32_t lane = 0; lane < 4; ++lane) {
    if (((strb >> lane) & 1u) == 0)
      continue;
    const uint32_t addr = offset + lane;
    const uint8_t value = static_cast<uint8_t>(data >> (8u * lane));
    if (addr >= kMsipBase && addr < kMsipBase + 4u * kHarts) {
      const uint32_t hart = (addr - kMsipBase) / 4u;
      if ((addr - kMsipBase) % 4u == 0)
        msip_[hart] = value & 1u;
    } else if (addr >= kMtimecmpBase &&
               addr < kMtimecmpBase + 8u * kHarts) {
      const uint32_t hart = (addr - kMtimecmpBase) / 8u;
      const uint32_t byte = (addr - kMtimecmpBase) % 8u;
      mtimecmp_[hart] = mergeByte(mtimecmp_[hart], byte, value);
    } else if (addr >= kMtimeBase && addr < kMtimeBase + 8u) {
      const uint32_t byte = (addr - kMtimeBase) % 8u;
      mtime_ = mergeByte(mtime_, byte, value);
    }
  }
}

bool Clint::softwareIrq(int hart) const {
  if (hart < 0 || hart >= kHarts)
    return false;
  return (msip_[hart] & 1u) != 0;
}

bool Clint::timerIrq(int hart) const {
  if (hart < 0 || hart >= kHarts)
    return false;
  return mtime_ >= mtimecmp_[hart];
}
