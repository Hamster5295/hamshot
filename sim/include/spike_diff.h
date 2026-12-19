#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "memory.h"
#include "port.h"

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
