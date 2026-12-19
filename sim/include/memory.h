#pragma once

#include <cstdint>
#include <string>
#include <vector>

constexpr uint32_t kResetVector = 0x80000000u;
constexpr uint32_t kMemSize     = 1024 * 1024;
constexpr uint32_t kUartBase      = 0x10000000u;
constexpr uint32_t kIrqBase       = 0x10001000u;
constexpr uint32_t kClintBase     = 0x02000000u;
constexpr uint32_t kClintSize     = 0x10000u;
constexpr uint32_t kSimResultBase = 0xf0000000u;

class Memory {
public:
  Memory();

  bool loadImage(const std::string &path, std::string &error);
  const std::vector<uint8_t> &ram() const { return ram_; }

  uint64_t fetch(uint32_t addr, bool &fault);
  uint32_t read(uint32_t addr, bool &fault);
  bool write(uint32_t addr, uint32_t data, uint8_t strb, bool &stop,
             int &result);
  uint32_t atomic(uint32_t addr, uint32_t op, uint32_t src, bool &fault,
                  bool &stop, int &result);

  bool isRam(uint32_t addr) const;
  bool isClint(uint32_t addr) const;
  uint8_t peek8(uint32_t addr) const;

  bool debugMapped(uint32_t addr) const;
  uint8_t debugRead8(uint32_t addr) const;
  void debugWrite8(uint32_t addr, uint8_t value);

  bool irqSoftware() const { return (irqPending_ & 1u) != 0; }
  bool irqTimer() const { return (irqPending_ & 2u) != 0; }
  bool irqExternal() const { return (irqPending_ & 4u) != 0; }
  bool irqSupervisorExternal() const { return (irqPending_ & 8u) != 0; }

private:
  std::vector<uint8_t> ram_;
  std::vector<uint8_t> clint_;
  uint8_t irqPending_ = 0;
  bool resvValid_ = false;
  uint32_t resvAddr_ = 0;
};
