#pragma once

#include <array>
#include <cstdint>

/** QEMU-virt-style multi-hart CLINT (MSIP, MTIMECMP, MTIME). */
class Clint {
public:
  static constexpr int kHarts = 2;

  void tick();
  uint32_t readWord(uint32_t offset) const;
  void writeWord(uint32_t offset, uint32_t data, uint8_t strb);

  bool softwareIrq(int hart) const;
  bool timerIrq(int hart) const;
  uint64_t mtime() const { return mtime_; }

private:
  uint64_t mtime_ = 0;
  std::array<uint64_t, kHarts> mtimecmp_ = {~uint64_t(0), ~uint64_t(0)};
  std::array<uint8_t, kHarts> msip_ = {0, 0};
};
