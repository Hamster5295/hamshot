#pragma once

#include <cstdint>
#include <string>

struct EmuRunOptions {
  uint64_t max_cycles = 0; // 0 means unlimited
  bool difftest       = true;
  bool verbose        = false;
};

struct EmuStats {
  uint64_t cycles         = 0;
  uint64_t retired        = 0;
  uint64_t branches       = 0;
  uint64_t branch_misses  = 0;
  uint64_t redirects      = 0;
  uint64_t issues         = 0;
  uint64_t dispatches     = 0;
  uint64_t stall_fetch_empty = 0;
  uint64_t stall_rob_full    = 0;
  uint64_t stall_dependency  = 0;
  uint64_t stall_serial      = 0;
  uint64_t stall_mem         = 0;
  uint64_t stall_mdu         = 0;
  uint64_t issue0            = 0;
  uint64_t issue1            = 0;
  uint64_t stall_stage_load  = 0;
  uint64_t stall_stage_async = 0;
  uint64_t stall_stage_store = 0;
  uint64_t branch_miss_branch = 0;
  uint64_t branch_miss_jal    = 0;
  uint64_t branch_miss_jalr   = 0;
  uint64_t stall_struct       = 0;
  uint64_t stall_src_empty    = 0;
  uint64_t icache_hits       = 0;
  uint64_t icache_misses     = 0;
  uint64_t dcache_hits       = 0;
  uint64_t dcache_misses     = 0;
  uint64_t biu_reqs          = 0;
  uint64_t biu_wdata_beats   = 0;
  uint64_t biu_resp_beats    = 0;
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
EmuStats emu_stats();

bool emu_mem_mapped(uint32_t addr);
uint8_t emu_read_mem(uint32_t addr);
bool emu_write_mem(uint32_t addr, uint8_t value);
