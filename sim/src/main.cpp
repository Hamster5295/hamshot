#include "VHamshot.h"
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

struct Options {
  std::string image;
  std::string trace;
  uint64_t max_cycles = 10000000;
  bool difftest       = true;
  bool verbose        = false;
};

bool parseOptions(int argc, char **argv, Options &options) {
  for (int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    if (arg.rfind("-b", 0) == 0 && arg.size() > 2) {
      options.image = arg.substr(2);
    } else if (arg == "--image" && i + 1 < argc) {
      options.image = argv[++i];
    } else if (arg.rfind("-n", 0) == 0 && arg.size() > 2) {
      options.max_cycles = std::strtoull(arg.substr(2).c_str(), nullptr, 0);
    } else if (arg == "--cycles" && i + 1 < argc) {
      options.max_cycles = std::strtoull(argv[++i], nullptr, 0);
    } else if (arg.rfind("-t", 0) == 0 && arg.size() > 2) {
      options.trace = arg.substr(2);
    } else if (arg == "--trace" && i + 1 < argc) {
      options.trace = argv[++i];
    } else if (arg == "--no-diff") {
      options.difftest = false;
    } else if (arg == "--verbose") {
      options.verbose = true;
    } else if (arg == "--help") {
      std::printf("Usage: emu -b<image> [-n<cycles>] [-t<wave.fst>] "
                  "[--no-diff] [--verbose]\n");
      return false;
    } else {
      std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
      return false;
    }
  }

  if (options.image.empty()) {
    std::fprintf(stderr, "No image provided, use -b<image>\n");
    return false;
  }
  return true;
}

void clearInputs(VHamshot *top) {
  top->io_imem_req_ready       = 0;
  top->io_imem_resp_valid      = 0;
  top->io_imem_resp_bits_inst  = 0;
  top->io_imem_resp_bits_fault = 0;
  top->io_dmem_req_ready       = 0;
  top->io_dmem_resp_valid      = 0;
  top->io_dmem_resp_bits_rdata = 0;
  top->io_dmem_resp_bits_fault = 0;
  top->io_interrupts_software  = 0;
  top->io_interrupts_timer     = 0;
  top->io_interrupts_external  = 0;
}

DutState readState(VHamshot &top) {
  DutState state{};
  state.pc = top.io_state_pc;
#define READ_REG(n) state.regs[n] = top.io_state_regs_##n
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

  state.mstatus  = top.io_state_csrs_mstatus;
  state.misa     = top.io_state_csrs_misa;
  state.mie      = top.io_state_csrs_mie;
  state.mtvec    = top.io_state_csrs_mtvec;
  state.mscratch = top.io_state_csrs_mscratch;
  state.mepc     = top.io_state_csrs_mepc;
  state.mcause   = top.io_state_csrs_mcause;
  state.mtval    = top.io_state_csrs_mtval;
  state.mip      = top.io_state_csrs_mip;
  return state;
}

} // namespace

int main(int argc, char **argv) {
  Options options;
  if (!parseOptions(argc, argv, options))
    return 2;

  Memory memory;
  std::string error;
  if (!memory.loadImage(options.image, error)) {
    std::fprintf(stderr, "Failed to load image: %s\n", error.c_str());
    return 2;
  }

  std::unique_ptr<SpikeDiff> difftest;
  if (options.difftest) {
    difftest = std::make_unique<SpikeDiff>();
    if (!difftest->init(memory.ram(), error)) {
      std::fprintf(stderr, "Failed to initialize Spike: %s\n", error.c_str());
      return 2;
    }
  }

  VerilatedContext context;
  VHamshot top(&context);

#ifdef ENABLE_TRACE
  std::unique_ptr<VerilatedFstC> tracer;
  if (!options.trace.empty()) {
    context.traceEverOn(true);
    tracer = std::make_unique<VerilatedFstC>();
    top.trace(tracer.get(), 99);
    tracer->open(options.trace.c_str());
  }
#else
  if (!options.trace.empty()) {
    std::fprintf(stderr,
                 "Waveform output requested, but emulator was built without "
                 "tracing\n");
    return 2;
  }
#endif

  auto dumpTrace = [&]() {
#ifdef ENABLE_TRACE
    if (tracer)
      tracer->dump(context.time());
#endif
  };

  top.clock = 0;
  top.reset = 1;
  clearInputs(&top);

  for (int i = 0; i < 4; i++) {
    top.clock = 1;
    top.eval();
    dumpTrace();
    top.clock = 0;
    top.eval();
    context.timeInc(1);
  }
  top.reset = 0;

  bool imem_pending = false;
  uint32_t imem_data = 0;
  bool imem_fault    = false;
  bool dmem_pending  = false;
  uint32_t dmem_data = 0;
  bool dmem_fault    = false;

  bool stop        = false;
  int result       = 0;
  bool failed      = false;
  uint64_t retired = 0;
  uint64_t cycles  = 0;
  uint64_t branches = 0;
  uint64_t branch_misses = 0;

  while (!stop && !failed && cycles < options.max_cycles) {
    top.clock = 0;

    top.io_imem_req_ready       = !imem_pending;
    top.io_imem_resp_valid      = imem_pending;
    top.io_imem_resp_bits_inst  = imem_data;
    top.io_imem_resp_bits_fault = imem_fault;

    top.io_dmem_req_ready       = !dmem_pending;
    top.io_dmem_resp_valid      = dmem_pending;
    top.io_dmem_resp_bits_rdata = dmem_data;
    top.io_dmem_resp_bits_fault = dmem_fault;

    top.io_interrupts_software = memory.irqSoftware();
    top.io_interrupts_timer    = memory.irqTimer();
    top.io_interrupts_external = memory.irqExternal();

    top.eval();

    if (top.io_stats_branch)
      branches++;
    if (top.io_stats_branchMiss)
      branch_misses++;

    const bool imem_req_fire =
        top.io_imem_req_valid && top.io_imem_req_ready;
    const bool imem_resp_fire =
        top.io_imem_resp_valid && top.io_imem_resp_ready;
    const bool dmem_req_fire = top.io_dmem_req_valid && top.io_dmem_req_ready;
    const bool dmem_resp_fire =
        top.io_dmem_resp_valid && top.io_dmem_resp_ready;

    CommitRecord records[2];
    int num_records = 0;
    if (top.io_sim_valid) {
      CommitRecord &record = records[num_records++];
      record.pc          = top.io_sim_pc;
      record.inst        = top.io_sim_inst;
      record.reg_write   = top.io_sim_regWrite;
      record.rd          = top.io_sim_rd;
      record.wdata       = top.io_sim_wdata;
      record.trap        = top.io_sim_trap;
      record.interrupt   = top.io_sim_interrupt;
      record.store       = top.io_sim_store;
      record.store_addr  = top.io_sim_storeAddr;
      record.store_data  = top.io_sim_storeData;
      record.store_strb  = static_cast<uint8_t>(top.io_sim_storeStrb);
    }
    if (top.io_sim_valid1) {
      CommitRecord &record = records[num_records++];
      record.pc          = top.io_sim_pc1;
      record.inst        = top.io_sim_inst1;
      record.reg_write   = top.io_sim_regWrite1;
      record.rd          = top.io_sim_rd1;
      record.wdata       = top.io_sim_wdata1;
      record.trap        = false;
      record.interrupt   = false;
      record.store       = top.io_sim_store1;
      record.store_addr  = top.io_sim_storeAddr1;
      record.store_data  = top.io_sim_storeData1;
      record.store_strb  = static_cast<uint8_t>(top.io_sim_storeStrb1);
    }

    for (int r = 0; r < num_records; r++) {
      const CommitRecord &record = records[r];
      if (options.verbose) {
        std::fprintf(stdout,
                     "cyc %llu pc=0x%08x inst=0x%08x trap=%d irq=%d "
                     "reg=%d x%u=0x%08x\n",
                     static_cast<unsigned long long>(cycles), record.pc,
                     record.inst, record.trap, record.interrupt,
                     record.reg_write, record.rd, record.wdata);
      }
      retired++;
    }

    bool next_imem_pending  = imem_pending;
    uint32_t next_imem_data = imem_data;
    bool next_imem_fault    = imem_fault;

    if (imem_resp_fire)
      next_imem_pending = false;

    if (imem_req_fire) {
      bool fault = false;
      next_imem_data    = memory.fetch(top.io_imem_req_bits_addr, fault);
      next_imem_fault   = fault;
      next_imem_pending = true;
    }

    bool next_dmem_pending  = dmem_pending;
    uint32_t next_dmem_data = dmem_data;
    bool next_dmem_fault    = dmem_fault;

    if (dmem_resp_fire)
      next_dmem_pending = false;

    if (dmem_req_fire) {
      const uint32_t addr = top.io_dmem_req_bits_addr;
      if (top.io_dmem_req_bits_write) {
        next_dmem_fault =
            memory.write(addr, top.io_dmem_req_bits_wdata,
                         static_cast<uint8_t>(top.io_dmem_req_bits_wstrb),
                         stop, result);
        next_dmem_data = 0;
      } else {
        bool fault = false;
        next_dmem_data  = memory.read(addr, fault);
        next_dmem_fault = fault;
      }
      next_dmem_pending = true;
    }

    top.clock = 1;
    top.eval();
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
        const DutState state = readState(top);
        if (!difftest->compare(state, error))
          failed = true;
      }
    }

    top.clock = 0;

    imem_pending = next_imem_pending;
    imem_data    = next_imem_data;
    imem_fault   = next_imem_fault;
    dmem_pending = next_dmem_pending;
    dmem_data    = next_dmem_data;
    dmem_fault   = next_dmem_fault;
    context.timeInc(1);
    cycles++;
  }

#ifdef ENABLE_TRACE
  if (tracer) {
    tracer->close();
  }
#endif

  top.final();

  if (!failed && !stop) {
    failed = true;
    error  = "cycle limit or halt reached without result write";
  }

  if (!failed && result != 0) {
    failed = true;
    error  = "program returned non-zero";
  }

  if (!failed && difftest) {
    if (!difftest->compareMemory(memory, error))
      failed = true;
  }

  if (failed) {
    std::fprintf(stderr, "Simulation FAILED at cycle %llu: %s\n",
                 static_cast<unsigned long long>(cycles), error.c_str());
    return 1;
  }

  std::printf("Simulation PASSED: %llu instructions in %llu cycles\n",
              static_cast<unsigned long long>(retired),
              static_cast<unsigned long long>(cycles));
  const double ipc = cycles ? static_cast<double>(retired) / cycles : 0.0;
  const double miss_rate =
      branches ? static_cast<double>(branch_misses) / branches : 0.0;
  std::printf("IPC: %llu / %llu = %.4f\n",
              static_cast<unsigned long long>(retired),
              static_cast<unsigned long long>(cycles), ipc);
  std::printf("Branch miss: %llu / %llu = %.4f\n",
              static_cast<unsigned long long>(branch_misses),
              static_cast<unsigned long long>(branches), miss_rate);
  return 0;
}
