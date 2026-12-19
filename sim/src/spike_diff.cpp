#include "spike_diff.h"

#include <riscv/devices.h>
#include <riscv/processor.h>
#include <riscv/sim.h>

#include <cstdarg>
#include <cstdio>
#include <memory>
#include <utility>
#include <vector>

namespace {

std::string format(const char *fmt, ...) {
  char buffer[256];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  return buffer;
}

} // namespace

struct SpikeDiff::Impl {
  std::unique_ptr<mem_t> main_mem;
  std::unique_ptr<mem_t> clint_mem;
  std::unique_ptr<mem_t> uart_mem;
  std::unique_ptr<mem_t> result_mem;
  std::vector<std::pair<reg_t, abstract_mem_t *>> mems;
  sim_t *model = nullptr;
  cfg_t cfg;
  // Architectural RAM image updated from retired stores. With a write-back
  // L1 cache the external bus memory may lag behind retirement until a fence
  // or eviction, so difftest checks architectural store values and this image.
  std::vector<uint8_t> shadow_ram;

  ~Impl() {
    delete model;
  }

  bool readCsr(state_t *state, uint32_t addr, uint32_t &value) const {
    const auto it = state->csrmap.find(addr);
    if (it == state->csrmap.end())
      return false;
    value = static_cast<uint32_t>(it->second->read());
    return true;
  }
};

SpikeDiff::SpikeDiff() : impl_(std::make_unique<Impl>()) {}

SpikeDiff::~SpikeDiff() = default;

bool SpikeDiff::init(const std::vector<uint8_t> &image, bool extF,
                     std::string &error) {
  impl_->main_mem = std::make_unique<mem_t>(kMemSize);
  impl_->clint_mem = std::make_unique<mem_t>(kClintSize);
  impl_->uart_mem = std::make_unique<mem_t>(0x2000);
  impl_->result_mem = std::make_unique<mem_t>(0x1000);

  if (!image.empty()) {
    impl_->main_mem->store(0, image.size(), image.data());
    impl_->shadow_ram = image;
    impl_->shadow_ram.resize(kMemSize, 0);
  } else {
    impl_->shadow_ram.assign(kMemSize, 0);
  }

  impl_->mems = {
      {kClintBase, impl_->clint_mem.get()},
      {kResetVector, impl_->main_mem.get()},
      {kUartBase, impl_->uart_mem.get()},
      {kSimResultBase, impl_->result_mem.get()},
  };

  impl_->cfg.isa =
      extF ? "RV32IMAFC_zicsr_zifencei_zicntr"
           : "RV32IMAC_zicsr_zifencei_zicntr";
  impl_->cfg.priv = "MSU";
  impl_->cfg.mem_layout = {
      mem_cfg_t(kClintBase, kClintSize),
      mem_cfg_t(kResetVector, kMemSize),
      mem_cfg_t(kUartBase, 0x2000),
      mem_cfg_t(kSimResultBase, 0x1000),
  };
  impl_->cfg.hartids = {0};
  impl_->cfg.start_pc.set_global(kResetVector);
  impl_->cfg.pmpregions = 0;

  impl_->model = new sim_t(&impl_->cfg, false, impl_->mems, {}, false, {"none"},
                           {}, nullptr, false, nullptr, false, nullptr,
                           std::nullopt);
  impl_->model->get_core(0)->reset();
  impl_->model->get_core(0)->get_state()->pc = kResetVector;
  return true;
}

bool SpikeDiff::step(const CommitRecord &record, const Memory &memory,
                     std::string &error) {
  if (record.interrupt) {
    error = "interrupt trap cannot be compared with Spike in this testbench";
    return false;
  }

  processor_t *core = impl_->model->get_core(0);
  core->step(1);

  if (record.store) {
    for (int i = 0; i < 4; i++) {
      if (((record.store_strb >> i) & 1u) == 0)
        continue;
      const uint32_t addr = record.store_addr + i;
      if (!memory.isRam(addr))
        continue;
      uint8_t ref = 0;
      impl_->main_mem->load(addr - kResetVector, 1, &ref);
      const uint8_t actual =
          static_cast<uint8_t>((record.store_data >> (8 * i)) & 0xffu);
      if (actual != ref) {
        error = format("store mismatch at 0x%08x: DUT 0x%02x, REF 0x%02x",
                       addr, actual, ref);
        return false;
      }
      impl_->shadow_ram[addr - kResetVector] = actual;
    }
  }
  return true;
}

bool SpikeDiff::compare(const DutState &dut, std::string &error) {
  state_t *state = impl_->model->get_core(0)->get_state();

  if (dut.priv != static_cast<uint32_t>(state->prv)) {
    error = format("priv mismatch: DUT %u, REF %u", dut.priv,
                   static_cast<uint32_t>(state->prv));
    return false;
  }

  if (dut.pc != static_cast<uint32_t>(state->pc)) {
    error = format("PC mismatch: DUT 0x%08x, REF 0x%08x", dut.pc,
                   static_cast<uint32_t>(state->pc));
    return false;
  }

  for (int i = 0; i < 32; i++) {
    const uint32_t ref = static_cast<uint32_t>(state->XPR[i]);
    if (dut.regs[i] != ref) {
      error = format("x%d mismatch: DUT 0x%08x, REF 0x%08x", i, dut.regs[i],
                     ref);
      return false;
    }
  }

  for (int i = 0; i < 32; i++) {
    const uint32_t ref = static_cast<uint32_t>(state->FPR[i].v[0]);
    if (dut.fregs[i] != ref) {
      error = format("f%d mismatch: DUT 0x%08x, REF 0x%08x", i, dut.fregs[i],
                     ref);
      return false;
    }
  }

  struct CsrCheck {
    uint32_t addr;
    uint32_t dut;
    const char *name;
  };
  const CsrCheck checks[] = {
      {0x001, dut.fflags, "fflags"},
      {0x002, dut.frm, "frm"},
      {0x003, dut.fcsr, "fcsr"},
      {0x300, dut.mstatus, "mstatus"},
      {0x301, dut.misa, "misa"},
      {0x302, dut.medeleg, "medeleg"},
      {0x303, dut.mideleg, "mideleg"},
      {0x304, dut.mie, "mie"},
      {0x305, dut.mtvec, "mtvec"},
      {0x340, dut.mscratch, "mscratch"},
      {0x341, dut.mepc, "mepc"},
      {0x342, dut.mcause, "mcause"},
      {0x343, dut.mtval, "mtval"},
      {0x344, dut.mip, "mip"},
      {0x100, dut.sstatus, "sstatus"},
      {0x105, dut.stvec, "stvec"},
      {0x140, dut.sscratch, "sscratch"},
      {0x141, dut.sepc, "sepc"},
      {0x142, dut.scause, "scause"},
      {0x143, dut.stval, "stval"},
      {0x180, dut.satp, "satp"},
  };

  for (const auto &check : checks) {
    uint32_t ref = 0;
    if (!impl_->readCsr(state, check.addr, ref)) {
      error = format("Spike does not expose CSR %s", check.name);
      return false;
    }
    if (check.dut != ref) {
      error = format("CSR %s mismatch: DUT 0x%08x, REF 0x%08x", check.name,
                     check.dut, ref);
      return false;
    }
  }

  return true;
}

bool SpikeDiff::compareMemory(const Memory &memory, std::string &error) const {
  std::vector<uint8_t> ref(kMemSize, 0);
  impl_->main_mem->load(0, kMemSize, ref.data());

  for (uint32_t offset = 0; offset < kMemSize; offset++) {
    const uint32_t addr = kResetVector + offset;
    const uint8_t actual = impl_->shadow_ram[offset];
    if (actual != ref[offset]) {
      error = format("final memory mismatch at 0x%08x: DUT 0x%02x, REF 0x%02x",
                     addr, actual, ref[offset]);
      return false;
    }
  }
  return true;
}
