#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "memory.h"

struct CommitRecord {
  uint32_t pc;
  uint32_t inst;
  bool reg_write;
  uint32_t rd;
  uint32_t wdata;
  bool trap;
};

class RefModel {
public:
  explicit RefModel(const std::vector<uint8_t> &image);

  bool step(const CommitRecord &dut, const Memory &memory, std::string &error);
  uint32_t pc() const { return pc_; }
  bool trapped() const { return trapped_; }

private:
  bool isRam(uint32_t addr) const;
  uint32_t readWord(uint32_t addr) const;
  uint32_t load(uint32_t addr, int size, bool sign_extend, bool &fault) const;
  void store(uint32_t addr, uint32_t value, int size);
  bool compareStore(uint32_t addr, int size, const Memory &memory,
                    std::string &error) const;

  std::vector<uint8_t> mem_;
  uint32_t regs_[32]{};
  uint32_t pc_     = kResetVector;
  bool trapped_     = false;
};
