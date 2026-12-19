#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "devices/clint.h"
#include "devices/plic.h"
#include "devices/uart16550.h"

constexpr uint32_t kResetVector = 0x80000000u;
constexpr uint32_t kMemSize     = 128 * 1024 * 1024;

// QEMU virt-style platform address map.
constexpr uint32_t kTestFinisherBase = 0x00100000u;
constexpr uint32_t kTestFinisherSize = 0x00001000u;
constexpr uint32_t kClintBase        = 0x02000000u;
constexpr uint32_t kClintSize        = 0x00010000u;
constexpr uint32_t kPlicBase         = 0x0c000000u;
constexpr uint32_t kPlicSize         = 0x00400000u;
constexpr uint32_t kUartBase         = 0x10000000u;
constexpr uint32_t kUartSize         = 0x00001000u;

// Legacy simulator devices kept for existing bare-metal tests.
constexpr uint32_t kIrqBase       = 0x10001000u;
constexpr uint32_t kIrqSize       = 0x00001000u;
constexpr uint32_t kSimResultBase = 0xf0000000u;
constexpr uint32_t kSimResultSize = 0x00001000u;

class Memory {
public:
  Memory();

  bool loadImage(const std::string &path, std::string &error);
  const std::vector<uint8_t> &ram() const { return ram_; }

  uint64_t fetch(uint32_t addr, bool &fault);
  uint32_t read(uint32_t addr, bool &fault);
  bool write(uint32_t addr, uint32_t data, uint8_t strb, bool &stop,
             int &result, bool writeback = false);
  uint32_t atomic(uint32_t addr, uint32_t op, uint32_t src, bool &fault,
                  bool &stop, int &result);
  void tick();

  bool isRam(uint32_t addr) const;
  bool isClint(uint32_t addr) const;
  bool isPlic(uint32_t addr) const;
  bool isUart(uint32_t addr) const;
  bool isTestFinisher(uint32_t addr) const;
  uint8_t peek8(uint32_t addr) const;

  bool debugMapped(uint32_t addr) const;
  uint8_t debugRead8(uint32_t addr);
  void debugWrite8(uint32_t addr, uint8_t value);

  bool irqSoftware(int hart = 0) const;
  bool irqTimer(int hart = 0) const;
  bool irqExternal(int hart = 0) const;
  bool irqSupervisorExternal(int hart = 0) const;

private:
  void syncPeripherals();

  std::vector<uint8_t> ram_;
  Clint clint_;
  Plic plic_;
  Uart16550 uart_;
  std::array<uint8_t, 2> irqPending_ = {0, 0};
  bool resvValid_ = false;
  uint32_t resvAddr_ = 0;
};
