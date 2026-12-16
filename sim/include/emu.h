#pragma once

#include <cstdint>
#include <string>

struct EmuRunOptions {
  uint64_t max_cycles = 10000000;
  bool difftest       = true;
  bool verbose        = false;
};

bool emu_init(const std::string &trace_path, std::string &error);
bool emu_load_image(const std::string &path, std::string &error);
bool emu_enable_difftest(std::string &error);
void emu_reset();

bool emu_step_cycle();
bool emu_step_instruction();

bool emu_run(const std::string &image, const EmuRunOptions &options,
             std::string &error);
int emu_finish();

void emu_set_halted(bool halt);
bool emu_is_halted();
bool emu_should_stop();
bool emu_failed();
const std::string &emu_error();

uint32_t emu_pc();
uint32_t emu_reg(int regno);
uint64_t emu_cycles();
uint64_t emu_retired();
uint64_t emu_branches();
uint64_t emu_branch_misses();

bool emu_mem_mapped(uint32_t addr);
uint8_t emu_read_mem(uint32_t addr);
bool emu_write_mem(uint32_t addr, uint8_t value);
