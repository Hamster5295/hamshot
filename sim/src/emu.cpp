#include "emu.h"

#include "debug.h"
#include "memory.h"
#include "port.h"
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
#include <vector>

namespace {

struct Emulator {
  Memory memory;
  std::unique_ptr<VerilatedContext> context;
  std::unique_ptr<DutPort> port;
  std::unique_ptr<SpikeDiff> difftest;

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
  // normalized Decoupled memory interface exposed by the selected top.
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

  void accumulateStats(const DutStatsPulse &s) {
    if (s.branch)
      branches++;
    if (s.branchMiss)
      branch_misses++;
    if (s.redirect)
      redirects++;
    issues += s.issue;
    dispatches += s.dispatch;
    if (s.stallFetchEmpty)
      stall_fetch_empty++;
    if (s.stallRobFull)
      stall_rob_full++;
    if (s.stallDependency)
      stall_dependency++;
    if (s.stallSerial)
      stall_serial++;
    if (s.stallMem)
      stall_mem++;
    if (s.stallMdu)
      stall_mdu++;
    if (s.issue0)
      issue0++;
    if (s.issue1)
      issue1++;
    if (s.stallStageLoad)
      stall_stage_load++;
    if (s.stallStageAsync)
      stall_stage_async++;
    if (s.stallStageStore)
      stall_stage_store++;
    if (s.branchMissBranch)
      branch_miss_branch++;
    if (s.branchMissJal)
      branch_miss_jal++;
    if (s.branchMissJalr)
      branch_miss_jalr++;
    if (s.stallStruct)
      stall_struct++;
    if (s.stallSrcEmpty)
      stall_src_empty++;
    if (s.icacheHit)
      icache_hits++;
    if (s.icacheMiss)
      icache_misses++;
    if (s.dcacheHit)
      dcache_hits++;
    if (s.dcacheMiss)
      dcache_misses++;
  }

  void stepCycle(bool verbose) {
    port->setClock(false);

    DutBusIn bus_in;
    bus_in.req_ready = !bus_busy;
    bus_in.wdata_ready = bus_busy && bus_write && bus_phase_wdata;
    bus_in.resp_valid = bus_busy && bus_resp_pending;
    bus_in.resp_data = bus_resp_data;
    bus_in.resp_fault = bus_resp_fault;
    bus_in.resp_last = bus_resp_last;
    port->setBusIn(bus_in);

    memory.tick();
    const int harts = port->numHarts();
    for (int h = 0; h < harts; ++h) {
      DutInterrupts irq;
      irq.software = memory.irqSoftware(h);
      irq.timer = memory.irqTimer(h);
      irq.external = memory.irqExternal(h);
      irq.supervisorExternal = memory.irqSupervisorExternal(h);
      port->setInterrupts(h, irq);
    }

    port->eval();

    for (int h = 0; h < harts; ++h)
      accumulateStats(port->sampleStats(h));

    const DutBusOut bus = port->busOut();
    const bool biu_req_fire = bus.req_valid && bus_in.req_ready;
    const bool biu_wdata_fire = bus.wdata_valid && bus_in.wdata_ready;
    const bool biu_resp_fire = bus_in.resp_valid && bus.resp_ready;
    if (biu_req_fire)
      biu_reqs++;
    if (biu_wdata_fire)
      biu_wdata_beats++;
    if (biu_resp_fire)
      biu_resp_beats++;

    // Capture bus payload before the rising edge changes DUT registers.
    const bool sampled_req_write = bus.req_write;
    const uint32_t sampled_req_addr = bus.req_addr;
    const uint32_t sampled_req_len = bus.req_len;
    const bool sampled_req_atomic = bus.req_atomic;
    const uint32_t sampled_req_atomic_op = bus.req_atomic_op;
    const uint32_t sampled_req_atomic_src = bus.req_atomic_src;
    const uint32_t sampled_wdata_data = bus.wdata_data;
    const uint8_t sampled_wdata_strb = bus.wdata_strb;
    const bool sampled_wdata_last = bus.wdata_last;

    std::vector<CommitRecord> records;
    for (int h = 0; h < harts; ++h) {
      const DutTraceSample sample = port->sampleTrace(h);
      for (int r = 0; r < sample.count; ++r) {
        records.push_back(sample.records[r]);
        if (verbose) {
          const CommitRecord &record = sample.records[r];
          std::fprintf(stdout,
                       "cyc %llu hart %d pc=0x%08x inst=0x%08x trap=%d irq=%d "
                       "reg=%d x%u=0x%08x\n",
                       static_cast<unsigned long long>(cycles), h,
                       record.pc, record.inst, record.trap, record.interrupt,
                       record.reg_write, record.rd, record.wdata);
        }
        retired++;
      }
    }

    port->setClock(true);
    port->eval();
    port->dumpTrace();

    if (!records.empty() && difftest) {
      for (const CommitRecord &record : records) {
        if (record.interrupt) {
          failed = true;
          error = "interrupt trap cannot be compared with Spike in this "
                  "testbench";
          break;
        }
        if (!difftest->step(record, memory, error)) {
          failed = true;
          break;
        }
      }
      if (!failed) {
        const DutState state = port->readState(0);
        if (!difftest->compare(state, error))
          failed = true;
      }
    }

    port->setClock(false);

    // Advance the simple memory bus model based on the handshakes observed
    // before the rising edge.
    if (biu_req_fire) {
      bus_busy = true;
      bus_write = sampled_req_write && !sampled_req_atomic;
      bus_addr = sampled_req_addr;
      bus_len = sampled_req_len;
      bus_beat = 0;
      bus_tx_fault = false;
      bus_phase_wdata = bus_write;
      bus_resp_pending = !bus_write;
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
        bus_resp_data = memory.read(bus_addr, fault);
        bus_resp_fault = fault;
        bus_resp_last = (bus_len == 0);
      } else {
        bus_resp_data = 0;
        bus_resp_fault = false;
        bus_resp_last = false;
      }
    } else if (biu_wdata_fire) {
      const uint32_t beat_addr = bus_addr + 4u * bus_beat;
      bool fault = false;
      memory.write(beat_addr, sampled_wdata_data, sampled_wdata_strb, stop,
                   result, bus_len != 0);
      bus_tx_fault = bus_tx_fault || fault;
      if (sampled_wdata_last || bus_beat == bus_len) {
        bus_phase_wdata = false;
        bus_resp_pending = true;
        bus_resp_data = 0;
        bus_resp_fault = bus_tx_fault;
        bus_resp_last = true;
      } else {
        bus_beat++;
      }
    } else if (biu_resp_fire) {
      if (bus_resp_last) {
        bus_busy = false;
        bus_resp_pending = false;
      } else {
        bus_beat++;
        bool fault = false;
        bus_resp_data = memory.read(bus_addr + 4u * bus_beat, fault);
        bus_resp_fault = fault;
        bus_resp_last = (bus_beat == bus_len);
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
  emu->port = makeDutPort();
  if (!emu->port->init(emu->context.get(), error_out))
    return false;
  emu->port->clearInputs();
  if (!emu->port->enableTrace(emu->context.get(), trace_path, error_out))
    return false;
  emu->port->reset();
  emu->initialized = true;
  return true;
}

bool emu_load_image(const std::string &path, std::string &error_out) {
  return emu->memory.loadImage(path, error_out);
}

bool emu_enable_difftest(std::string &error_out) {
  if (!emu->port->supportsDifftest()) {
    error_out = "Spike difftest is not supported by the dual-core port";
    return false;
  }
  emu->port->eval();
  const bool extF = (emu->port->readState(0).misa >> 5) & 1u;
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
  while (!emu->stop && !emu->failed &&
         (options.max_cycles == 0 || emu->cycles < options.max_cycles))
    emu->stepCycle(options.verbose);

  if (!emu->failed && !emu->stop) {
    emu->failed = true;
    emu->error = "cycle limit or halt reached without result write";
  }
  if (!emu->failed && emu->result != 0) {
    emu->failed = true;
    emu->error = "program returned non-zero";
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
  if (emu->port) {
    emu->port->closeTrace();
    emu->port->finish();
  }
  return emu->failed ? 1 : 0;
}

void emu_set_halted(bool halt) { emu->halted = halt; }
bool emu_is_halted() { return emu && (emu->halted || emu->stop || emu->failed); }
bool emu_should_stop() { return emu_is_halted(); }
bool emu_failed() { return emu && emu->failed; }
const std::string &emu_error() { return emu->error; }
uint32_t emu_pc() {
  if (!emu || !emu->port)
    return 0;
  return emu->port->readState(0).pc;
}
uint32_t emu_reg(int regno) {
  if (!emu || !emu->port || regno <= 0 || regno > 31)
    return 0;
  return emu->port->readState(0).regs[regno];
}
uint64_t emu_cycles() { return emu->cycles; }
uint64_t emu_retired() { return emu->retired; }
uint64_t emu_branches() { return emu->branches; }
uint64_t emu_branch_misses() { return emu->branch_misses; }
EmuStats emu_stats() {
  EmuStats stats{};
  if (!emu)
    return stats;
  stats.cycles = emu->cycles;
  stats.retired = emu->retired;
  stats.branches = emu->branches;
  stats.branch_misses = emu->branch_misses;
  stats.redirects = emu->redirects;
  stats.issues = emu->issues;
  stats.dispatches = emu->dispatches;
  stats.stall_fetch_empty = emu->stall_fetch_empty;
  stats.stall_rob_full = emu->stall_rob_full;
  stats.stall_dependency = emu->stall_dependency;
  stats.stall_serial = emu->stall_serial;
  stats.stall_mem = emu->stall_mem;
  stats.stall_mdu = emu->stall_mdu;
  stats.issue0 = emu->issue0;
  stats.issue1 = emu->issue1;
  stats.stall_stage_load = emu->stall_stage_load;
  stats.stall_stage_async = emu->stall_stage_async;
  stats.stall_stage_store = emu->stall_stage_store;
  stats.branch_miss_branch = emu->branch_miss_branch;
  stats.branch_miss_jal = emu->branch_miss_jal;
  stats.branch_miss_jalr = emu->branch_miss_jalr;
  stats.stall_struct = emu->stall_struct;
  stats.stall_src_empty = emu->stall_src_empty;
  stats.icache_hits = emu->icache_hits;
  stats.icache_misses = emu->icache_misses;
  stats.dcache_hits = emu->dcache_hits;
  stats.dcache_misses = emu->dcache_misses;
  stats.biu_reqs = emu->biu_reqs;
  stats.biu_wdata_beats = emu->biu_wdata_beats;
  stats.biu_resp_beats = emu->biu_resp_beats;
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
