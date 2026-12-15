#pragma once

#include <cstdint>
#include <string>
#include <vector>

constexpr uint32_t kResetVector = 0x80000000u;
constexpr uint32_t kMemSize     = 128 * 1024;
constexpr uint32_t kUartBase    = 0x10000000u;
constexpr uint32_t kSimResultBase = 0xf0000000u;

class Memory {
public:
  Memory() : ram_(kMemSize, 0) {}

  bool loadImage(const std::string &path, std::string &error);
  const std::vector<uint8_t> &ram() const { return ram_; }

  uint32_t fetch(uint32_t addr, bool &fault);
  uint32_t read(uint32_t addr, bool &fault);
  bool write(uint32_t addr, uint32_t data, uint8_t strb, bool &stop,
             int &result);

  bool isRam(uint32_t addr) const;
  uint8_t peek8(uint32_t addr) const;

private:
  std::vector<uint8_t> ram_;
};
