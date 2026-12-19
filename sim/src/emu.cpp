#include "emu.h"

#include "VHamshot.h"
#include "debug.h"
#include "memory.h"
#include "spike_diff.h"
#include "verilated.h"

#ifdef ENABLE_TRACE
#include "verilated_fst_c.h"
#endif

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

namespace {

struct Emulator {
  Memory memory;
  std::unique_ptr<SpikeDiff> difftest;
  std::unique_ptr<VerilatedContext> context;
  std::unique_ptr<VHamshot> top;
#ifdef ENABLE_TRACE
  std::unique_ptr<VerilatedFstC> tracer;
#endif

  bool initialized = false;
  bool stop        = false;
  bool failed      = false;
  bool halted      = false;
  int result       = 0;
  uint64_t retired = 0;
  uint64_t cycles  = 0;
  uint64_t branches = 0;
  uint64_t branch_misses = 0;
  uint64_t redirects = 0;
  uint64_t issues = 0;
  uint64_t dispatches = 0;
  uint64_t stall_fetch_empty = 0;
  uint64_t stall_rob_full = 0;
  uint64_t stall_dependency = 0;
  uint64_t stall_serial = 0;
  uint64_t stall_mem = 0;
  uint64_t stall_mdu = 0;
  uint64_t issue0 = 0;
  uint64_t issue1 = 0;
  uint64_t stall_stage_load = 0;
  uint64_t stall_stage_async = 0;
  uint64_t stall_stage_store = 0;
  uint64_t branch_miss_branch = 0;
  uint64_t branch_miss_jal = 0;
  uint64_t branch_miss_jalr = 0;
  uint64_t stall_struct = 0;
  uint64_t stall_src_empty = 0;
  uint64_t icache_hits = 0;
  uint64_t icache_misses = 0;
  uint64_t dcache_hits = 0;
  uint64_t dcache_misses = 0;
  uint64_t biu_reqs = 0;
  uint64_t biu_wdata_beats = 0;
  uint64_t biu_resp_beats = 0;
  std::string error;

  // The BIU runs one transaction at a time. This models the external
  // normalized Decoupled memory interface exposed by SimpleBiu.
  bool bus_busy          = false;
  bool bus_write         = false;
  bool bus_phase_wdata   = false;
  bool bus_resp_pending  = false;
  uint32_t bus_addr      = 0;
  uint32_t bus_len       = 0;
  uint32_t bus_beat      = 0;
  uint32_t bus_resp_data = 0;
  bool bus_resp_fault    = false;
  bool bus_resp_last     = false;
  bool bus_tx_fault      = false;

  void clearInputs() {
    top->io_interrupts_software           = 0;
    top->io_interrupts_timer              = 0;
    top->io_interrupts_external           = 0;
    top->io_interrupts_supervisorExternal = memory.irqSupervisorExternal();
    top->io_biu_req_ready       = 0;
    top->io_biu_wdata_ready     = 0;
    top->io_biu_resp_valid      = 0;
    top->io_biu_resp_bits_data  = 0;
    top->io_biu_resp_bits_fault = 0;
    top->io_biu_resp_bits_last  = 0;
  }

  void dumpTrace() {
#ifdef ENABLE_TRACE
    if (tracer)
      tracer->dump(context->time());
#endif
  }

  DutState readState() {
    DutState state{};
    state.pc = top->io_sim_state_pc;
#define READ_REG(n) state.regs[n] = top->io_sim_state_regs_##n
    READ_REG(0);
    READ_REG(1);
    READ_REG(2);
    READ_REG(3);
    READ_REG(4);
    READ_REG(5);
    READ_REG(6);
    READ_REG(7);
    READ_REG(8);
    READ_REG(9);
    READ_REG(10);
    READ_REG(11);
    READ_REG(12);
    READ_REG(13);
    READ_REG(14);
    READ_REG(15);
    READ_REG(16);
    READ_REG(17);
    READ_REG(18);
    READ_REG(19);
    READ_REG(20);
    READ_REG(21);
    READ_REG(22);
    READ_REG(23);
    READ_REG(24);
    READ_REG(25);
    READ_REG(26);
    READ_REG(27);
    READ_REG(28);
    READ_REG(29);
    READ_REG(30);
    READ_REG(31);
#undef READ_REG
#define READ_FP_REG(n) state.fregs[n] = top->io_sim_state_fregs_##n
    READ_FP_REG(0);
    READ_FP_REG(1);
    READ_FP_REG(2);
    READ_FP_REG(3);
    READ_FP_REG(4);
    READ_FP_REG(5);
    READ_FP_REG(6);
    READ_FP_REG(7);
    READ_FP_REG(8);
    READ_FP_REG(9);
    READ_FP_REG(10);
    READ_FP_REG(11);
    READ_FP_REG(12);
    READ_FP_REG(13);
    READ_FP_REG(14);
    READ_FP_REG(15);
    READ_FP_REG(16);
    READ_FP_REG(17);
    READ_FP_REG(18);
    READ_FP_REG(19);
    READ_FP_REG(20);
    READ_FP_REG(21);
    READ_FP_REG(22);
    READ_FP_REG(23);
    READ_FP_REG(24);
    READ_FP_REG(25);
    READ_FP_REG(26);
    READ_FP_REG(27);
    READ_FP_REG(28);
    READ_FP_REG(29);
    READ_FP_REG(30);
    READ_FP_REG(31);
#undef READ_FP_REG
    state.fflags   = top->io_sim_state_csrs_fflags;
    state.frm      = top->io_sim_state_csrs_frm;
    state.fcsr     = top->io_sim_state_csrs_fcsr;
    state.mstatus  = top->io_sim_state_csrs_mstatus;
    state.misa     = top->io_sim_state_csrs_misa;
    state.mie      = top->io_sim_state_csrs_mie;
    state.mtvec    = top->io_sim_state_csrs_mtvec;
    state.mscratch = top->io_sim_state_csrs_mscratch;
    state.mepc     = top->io_sim_state_csrs_mepc;
    state.mcause   = top->io_sim_state_csrs_mcause;
    state.mtval    = top->io_sim_state_csrs_mtval;
    state.mip      = top->io_sim_state_csrs_mip;
    state.priv     = top->io_sim_state_csrs_priv;
    state.sstatus  = state.mstatus & 0x800c6162u;
    state.medeleg  = top->io_sim_state_csrs_medeleg;
    state.mideleg  = top->io_sim_state_csrs_mideleg;
    state.stvec    = top->io_sim_state_csrs_stvec;
    state.sscratch = top->io_sim_state_csrs_sscratch;
    state.sepc     = top->io_sim_state_csrs_sepc;
    state.scause   = top->io_sim_state_csrs_scause;
    state.stval    = top->io_sim_state_csrs_stval;
    state.satp     = top->io_sim_state_csrs_satp;
    return state;
  }

  void stepCycle(bool verbose) {
    top->clock = 0;

    top->io_biu_req_ready       = !bus_busy;
    top->io_biu_wdata_ready     = bus_busy && bus_write && bus_phase_wdata;
    top->io_biu_resp_valid      = bus_busy && bus_resp_pending;
    top->io_biu_resp_bits_data  = bus_resp_data;
    top->io_biu_resp_bits_fault = bus_resp_fault;
    top->io_biu_resp_bits_last  = bus_resp_last;

    top->io_interrupts_software           = memory.irqSoftware();
    top->io_interrupts_timer              = memory.irqTimer();
    top->io_interrupts_external           = memory.irqExternal();
    top->io_interrupts_supervisorExternal = memory.irqSupervisorExternal();

    top->eval();

    if (top->io_sim_stats_branch)
      branches++;
    if (top->io_sim_stats_branchMiss)
      branch_misses++;
    if (top->io_sim_stats_redirect)
      redirects++;
    issues += top->io_sim_stats_issue;
    dispatches += top->io_sim_stats_dispatch;
    if (top->io_sim_stats_stallFetchEmpty)
      stall_fetch_empty++;
    if (top->io_sim_stats_stallRobFull)
      stall_rob_full++;
    if (top->io_sim_stats_stallDependency)
      stall_dependency++;
    if (top->io_sim_stats_stallSerial)
      stall_serial++;
    if (top->io_sim_stats_stallMem)
      stall_mem++;
    if (top->io_sim_stats_stallMdu)
      stall_mdu++;
    if (top->io_sim_stats_issue0)
      issue0++;
    if (top->io_sim_stats_issue1)
      issue1++;
    if (top->io_sim_stats_stallStageLoad)
      stall_stage_load++;
    if (top->io_sim_stats_stallStageAsync)
      stall_stage_async++;
    if (top->io_sim_stats_stallStageStore)
      stall_stage_store++;
    if (top->io_sim_stats_branchMissBranch)
      branch_miss_branch++;
    if (top->io_sim_stats_branchMissJal)
      branch_miss_jal++;
    if (top->io_sim_stats_branchMissJalr)
      branch_miss_jalr++;
    if (top->io_sim_stats_stallStruct)
      stall_struct++;
    if (top->io_sim_stats_stallSrcEmpty)
      stall_src_empty++;
    if (top->io_sim_stats_icacheHit)
      icache_hits++;
    if (top->io_sim_stats_icacheMiss)
      icache_misses++;
    if (top->io_sim_stats_dcacheHit)
      dcache_hits++;
    if (top->io_sim_stats_dcacheMiss)
      dcache_misses++;

    const bool biu_req_fire =
        top->io_biu_req_valid && top->io_biu_req_ready;
    const bool biu_wdata_fire =
        top->io_biu_wdata_valid && top->io_biu_wdata_ready;
    const bool biu_resp_fire =
        top->io_biu_resp_valid && top->io_biu_resp_ready;
    if (biu_req_fire)
      biu_reqs++;
    if (biu_wdata_fire)
      biu_wdata_beats++;
    if (biu_resp_fire)
      biu_resp_beats++;

    // Capture bus payload before the rising edge changes DUT registers.
    const bool sampled_req_write = top->io_biu_req_bits_write;
    const uint32_t sampled_req_addr = top->io_biu_req_bits_addr;
    const uint32_t sampled_req_len = top->io_biu_req_bits_len;
    const bool sampled_req_atomic = top->io_biu_req_bits_atomic;
    const uint32_t sampled_req_atomic_op = top->io_biu_req_bits_atomicOp;
    const uint32_t sampled_req_atomic_src = top->io_biu_req_bits_atomicSrc;
    const uint32_t sampled_wdata_data = top->io_biu_wdata_bits_data;
    const uint8_t sampled_wdata_strb =
        static_cast<uint8_t>(top->io_biu_wdata_bits_strb);
    const bool sampled_wdata_last = top->io_biu_wdata_bits_last;

    CommitRecord records[2];
    int num_records = 0;
    if (top->io_sim_trace_valid) {
      CommitRecord &record = records[num_records++];
      record.pc          = top->io_sim_trace_pc;
      record.inst        = top->io_sim_trace_inst;
      record.reg_write   = top->io_sim_trace_regWrite;
      record.rd          = top->io_sim_trace_rd;
      record.wdata       = top->io_sim_trace_wdata;
      record.trap        = top->io_sim_trace_trap;
      record.interrupt   = top->io_sim_trace_interrupt;
      record.store       = top->io_sim_trace_store;
      record.store_addr  = top->io_sim_trace_storeAddr;
      record.store_data  = top->io_sim_trace_storeData;
      record.store_strb  = static_cast<uint8_t>(top->io_sim_trace_storeStrb);
    }
    if (top->io_sim_trace_valid1) {
      CommitRecord &record = records[num_records++];
      record.pc          = top->io_sim_trace_pc1;
      record.inst        = top->io_sim_trace_inst1;
      record.reg_write   = top->io_sim_trace_regWrite1;
      record.rd          = top->io_sim_trace_rd1;
      record.wdata       = top->io_sim_trace_wdata1;
      record.trap        = false;
      record.interrupt   = false;
      record.store       = top->io_sim_trace_store1;
      record.store_addr  = top->io_sim_trace_storeAddr1;
      record.store_data  = top->io_sim_trace_storeData1;
      record.store_strb  = static_cast<uint8_t>(top->io_sim_trace_storeStrb1);
    }

    for (int r = 0; r < num_records; r++) {
      const CommitRecord &record = records[r];
      if (verbose) {
        std::fprintf(stdout,
                     "cyc %llu pc=0x%08x inst=0x%08x trap=%d irq=%d "
                     "reg=%d x%u=0x%08x\n",
                     static_cast<unsigned long long>(cycles), record.pc,
                     record.inst, record.trap, record.interrupt,
                     record.reg_write, record.rd, record.wdata);
      }
      retired++;
    }

    top->clock = 1;
    top->eval();
    dumpTrace();

    if (num_records > 0 && difftest) {
      for (int r = 0; r < num_records && !failed; r++) {
        if (records[r].interrupt) {
          failed = true;
          error  = "interrupt trap cannot be compared with Spike in this "
                   "testbench";
        } else if (!difftest->step(records[r], memory, error)) {
          failed = true;
        }
      }
      if (!failed) {
        const DutState state = readState();
        if (!difftest->compare(state, error))
          failed = true;
      }
    }

    top->clock = 0;

    // Advance the simple memory bus model based on the handshakes observed
    // before the rising edge.
    if (biu_req_fire) {
      bus_busy        = true;
      bus_write       = sampled_req_write && !sampled_req_atomic;
      bus_addr        = sampled_req_addr;
      bus_len         = sampled_req_len;
      bus_beat        = 0;
      bus_tx_fault    = false;
      bus_phase_wdata = bus_write;
      bus_resp_pending = true;
      if (sampled_req_atomic) {
        bool fault = false;
        bus_resp_data = memory.atomic(
            sampled_req_addr, sampled_req_atomic_op, sampled_req_atomic_src,
            fault, stop, result);
        bus_resp_fault = fault;
        bus_resp_last  = true;
        bus_phase_wdata = false;
      } else if (!bus_write) {
        bool fault = false;
        bus_resp_data  = memory.read(bus_addr, fault);
        bus_resp_fault = fault;
        bus_resp_last  = (bus_len == 0);
      } else {
        bus_resp_data  = 0;
        bus_resp_fault = false;
        bus_resp_last  = false;
        bus_resp_pending = false;
      }
    } else if (biu_wdata_fire) {
      const uint32_t beat_addr = bus_addr + 4u * bus_beat;
      bool fault = memory.write(
          beat_addr, sampled_wdata_data, sampled_wdata_strb,
          stop, result);
      bus_tx_fault = bus_tx_fault || fault;
      if (sampled_wdata_last || bus_beat == bus_len) {
        bus_phase_wdata  = false;
        bus_resp_pending = true;
        bus_resp_data    = 0;
        bus_resp_fault   = bus_tx_fault;
        bus_resp_last    = true;
      } else {
        bus_beat++;
      }
    } else if (biu_resp_fire) {
      if (bus_resp_last) {
        bus_busy         = false;
        bus_resp_pending = false;
      } else {
        bus_beat++;
        bool fault = false;
        bus_resp_data  = memory.read(bus_addr + 4u * bus_beat, fault);
        bus_resp_fault = fault;
        bus_resp_last  = (bus_beat == bus_len);
      }
    }

    context->timeInc(1);
    cycles++;
  }
};

std::unique_ptr<Emulator> emu;

} // namespace

bool emu_init(const std::string &trace_path, std::string &error_out) {
  emu = std::make_unique<Emulator>();
  emu->context = std::make_unique<VerilatedContext>();
  emu->top     = std::make_unique<VHamshot>(emu->context.get());
  emu->top->clock = 0;
  emu->top->reset = 1;
  emu->clearInputs();

#ifdef ENABLE_TRACE
  if (!trace_path.empty()) {
    emu->context->traceEverOn(true);
    emu->tracer = std::make_unique<VerilatedFstC>();
    emu->top->trace(emu->tracer.get(), 99);
    emu->tracer->open(trace_path.c_str());
  }
#else
  if (!trace_path.empty()) {
    error_out = "waveform requested, but emulator was built without tracing";
    return false;
  }
#endif

  for (int i = 0; i < 4; i++) {
    emu->top->clock = 1;
    emu->top->eval();
    emu->dumpTrace();
    emu->top->clock = 0;
    emu->top->eval();
    emu->context->timeInc(1);
  }
  emu->top->reset = 0;
  emu->initialized = true;
  return true;
}

bool emu_load_image(const std::string &path, std::string &error_out) {
  return emu->memory.loadImage(path, error_out);
}

bool emu_enable_difftest(std::string &error_out) {
  emu->top->eval();
  const bool extF = (emu->top->io_sim_state_csrs_misa >> 5) & 1u;
  emu->difftest = std::make_unique<SpikeDiff>();
  return emu->difftest->init(emu->memory.ram(), extF, error_out);
}

void emu_reset() {}

bool emu_step_cycle() {
  if (!emu || !emu->initialized || emu->failed)
    return false;
  if (emu->stop || emu->halted)
    return false;
  emu->stepCycle(false);
  return true;
}

bool emu_step_instruction() {
  if (!emu || !emu->initialized || emu->failed || emu->stop || emu->halted)
    return false;
  const uint64_t before = emu->retired;
  while (emu->retired == before && !emu->failed && !emu->stop && !emu->halted) {
    emu->stepCycle(false);
  }
  return emu->retired != before;
}

bool emu_run(const std::string &image, const EmuRunOptions &options,
             std::string &error_out) {
  if (!emu_load_image(image, error_out))
    return false;
  if (options.difftest && !emu_enable_difftest(error_out))
    return false;
  while (!emu->stop && !emu->failed && emu->cycles < options.max_cycles)
    emu->stepCycle(options.verbose);

  if (!emu->failed && !emu->stop) {
    emu->failed = true;
    emu->error  = "cycle limit or halt reached without result write";
  }
  if (!emu->failed && emu->result != 0) {
    emu->failed = true;
    emu->error  = "program returned non-zero";
  }
  if (!emu->failed && options.difftest) {
    if (!emu->difftest->compareMemory(emu->memory, emu->error))
      emu->failed = true;
  }
  error_out = emu->error;
  return !emu->failed;
}

int emu_finish() {
  if (!emu)
    return 0;
#ifdef ENABLE_TRACE
  if (emu->tracer) {
    emu->tracer->close();
  }
#endif
  if (emu->top)
    emu->top->final();
  return emu->failed ? 1 : 0;
}

void emu_set_halted(bool halt) { emu->halted = halt; }
bool emu_is_halted() { return emu && (emu->halted || emu->stop || emu->failed); }
bool emu_should_stop() { return emu_is_halted(); }
bool emu_failed() { return emu && emu->failed; }
const std::string &emu_error() { return emu->error; }
uint32_t emu_pc() { return emu->top->io_sim_state_pc; }
uint32_t emu_reg(int regno) {
  if (regno <= 0)
    return 0;
  switch (regno) {
#define REG(n)                                                                 \
  case n:                                                                      \
    return emu->top->io_sim_state_regs_##n
    REG(1);
    REG(2);
    REG(3);
    REG(4);
    REG(5);
    REG(6);
    REG(7);
    REG(8);
    REG(9);
    REG(10);
    REG(11);
    REG(12);
    REG(13);
    REG(14);
    REG(15);
    REG(16);
    REG(17);
    REG(18);
    REG(19);
    REG(20);
    REG(21);
    REG(22);
    REG(23);
    REG(24);
    REG(25);
    REG(26);
    REG(27);
    REG(28);
    REG(29);
    REG(30);
    REG(31);
#undef REG
  }
  return 0;
}
uint64_t emu_cycles() { return emu->cycles; }
uint64_t emu_retired() { return emu->retired; }
uint64_t emu_branches() { return emu->branches; }
uint64_t emu_branch_misses() { return emu->branch_misses; }
EmuStats emu_stats() {
  EmuStats stats{};
  if (!emu)
    return stats;
  stats.cycles             = emu->cycles;
  stats.retired            = emu->retired;
  stats.branches           = emu->branches;
  stats.branch_misses      = emu->branch_misses;
  stats.redirects          = emu->redirects;
  stats.issues             = emu->issues;
  stats.dispatches         = emu->dispatches;
  stats.stall_fetch_empty  = emu->stall_fetch_empty;
  stats.stall_rob_full     = emu->stall_rob_full;
  stats.stall_dependency   = emu->stall_dependency;
  stats.stall_serial       = emu->stall_serial;
  stats.stall_mem          = emu->stall_mem;
  stats.stall_mdu          = emu->stall_mdu;
  stats.issue0             = emu->issue0;
  stats.issue1             = emu->issue1;
  stats.stall_stage_load   = emu->stall_stage_load;
  stats.stall_stage_async  = emu->stall_stage_async;
  stats.stall_stage_store  = emu->stall_stage_store;
  stats.branch_miss_branch = emu->branch_miss_branch;
  stats.branch_miss_jal    = emu->branch_miss_jal;
  stats.branch_miss_jalr   = emu->branch_miss_jalr;
  stats.stall_struct       = emu->stall_struct;
  stats.stall_src_empty    = emu->stall_src_empty;
  stats.icache_hits        = emu->icache_hits;
  stats.icache_misses      = emu->icache_misses;
  stats.dcache_hits        = emu->dcache_hits;
  stats.dcache_misses      = emu->dcache_misses;
  stats.biu_reqs           = emu->biu_reqs;
  stats.biu_wdata_beats    = emu->biu_wdata_beats;
  stats.biu_resp_beats     = emu->biu_resp_beats;
  return stats;
}
bool emu_mem_mapped(uint32_t addr) { return emu->memory.debugMapped(addr); }
uint8_t emu_read_mem(uint32_t addr) { return emu->memory.debugRead8(addr); }
bool emu_write_mem(uint32_t addr, uint8_t value) {
  if (!emu->memory.debugMapped(addr))
    return false;
  emu->memory.debugWrite8(addr, value);
  return true;
}
