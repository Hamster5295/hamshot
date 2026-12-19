#pragma once

#include <array>
#include <cstdint>

/** QEMU-virt-style PLIC with four contexts: hart0 M/S, hart1 M/S. */
class Plic {
public:
  static constexpr int kNumSources = 96;
  static constexpr int kNumContexts = 4;
  static constexpr int kWords = (kNumSources + 31) / 32;
  static constexpr int kUart0Irq = 10;

  void setSourceLevel(int source, bool level);
  uint32_t readWord(uint32_t offset);
  void writeWord(uint32_t offset, uint32_t data, uint8_t strb);
  bool irq(int hart, bool supervisor) const;

private:
  static constexpr int contextOf(int hart, bool supervisor) {
    return hart * 2 + (supervisor ? 1 : 0);
  }
  static bool bitGet(const std::array<uint32_t, kWords> &bits, int source);
  static void bitSet(std::array<uint32_t, kWords> &bits, int source);
  static void bitClear(std::array<uint32_t, kWords> &bits, int source);
  bool eligible(int context) const;
  int bestPending(int context) const;
  uint32_t claim(int context);
  void complete(int context, int source);

  std::array<uint32_t, kNumSources> priority_{};
  std::array<bool, kNumSources> level_{};
  std::array<uint32_t, kWords> pending_{};
  std::array<std::array<uint32_t, kWords>, kNumContexts> enable_{};
  std::array<std::array<uint32_t, kWords>, kNumContexts> active_{};
  std::array<uint32_t, kNumContexts> threshold_{};
};
