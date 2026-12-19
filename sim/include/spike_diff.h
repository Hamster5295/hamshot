#pragma once

#include <cstdint>
#include <memory>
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
  bool interrupt;
  bool store;
  uint32_t store_addr;
  uint32_t store_data;
  uint8_t store_strb;
};

struct DutState {
  uint32_t pc;
  uint32_t regs[32];
  uint32_t fregs[32];
  uint32_t fflags;
  uint32_t frm;
  uint32_t fcsr;
  uint32_t mstatus;
  uint32_t misa;
  uint32_t mie;
  uint32_t mtvec;
  uint32_t mscratch;
  uint32_t mepc;
  uint32_t mcause;
  uint32_t mtval;
  uint32_t mip;
  uint32_t priv;
  uint32_t sstatus;
  uint32_t medeleg;
  uint32_t mideleg;
  uint32_t stvec;
  uint32_t sscratch;
  uint32_t sepc;
  uint32_t scause;
  uint32_t stval;
  uint32_t satp;
};

class SpikeDiff {
public:
  SpikeDiff();
  ~SpikeDiff();

  bool init(const std::vector<uint8_t> &image, bool extF, std::string &error);
  bool step(const CommitRecord &record, const Memory &memory,
            std::string &error);
  bool compare(const DutState &dut, std::string &error);
  bool compareMemory(const Memory &memory, std::string &error) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
