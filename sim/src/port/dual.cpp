#include "port.h"

#include "verilated.h"
#ifdef ENABLE_TRACE
#include "verilated_fst_c.h"
#endif

#include <memory>
#include <string>
#include "VHamshotDual.h"

namespace {

class DualPort : public DutPort {
  std::unique_ptr<VHamshotDual> top;
  VerilatedContext *ctx = nullptr;
#ifdef ENABLE_TRACE
  std::unique_ptr<VerilatedFstC> tracer;
#endif

public:
  int numHarts() const override { return 2; }
  bool supportsDifftest() const override { return false; }

  bool init(VerilatedContext *c, std::string &) override {
    ctx = c;
    top = std::make_unique<VHamshotDual>(ctx);
    top->clock = 0;
    top->reset = 1;
    clearInputs();
    return true;
  }

  void clearInputs() override {
    setBusIn(DutBusIn{});
    for (int h = 0; h < 2; ++h)
      setInterrupts(h, DutInterrupts{});
  }

  void reset() override {
    for (int i = 0; i < 4; i++) {
      top->clock = 1;
      top->eval();
      dumpTrace();
      top->clock = 0;
      top->eval();
      ctx->timeInc(1);
    }
    top->reset = 0;
  }

  void finish() override {
    if (top)
      top->final();
  }

  void setClock(bool high) override { top->clock = high; }
  void eval() override { top->eval(); }

  void setBusIn(const DutBusIn &in) override {
    top->io_biu_req_ready = in.req_ready;
    top->io_biu_wdata_ready = in.wdata_ready;
    top->io_biu_resp_valid = in.resp_valid;
    top->io_biu_resp_bits_data = in.resp_data;
    top->io_biu_resp_bits_fault = in.resp_fault;
    top->io_biu_resp_bits_last = in.resp_last;
  }

  DutBusOut busOut() const override {
    DutBusOut o;
    o.req_valid = top->io_biu_req_valid;
    o.req_write = top->io_biu_req_bits_write;
    o.req_addr = top->io_biu_req_bits_addr;
    o.req_len = top->io_biu_req_bits_len;
    o.req_atomic = top->io_biu_req_bits_atomic;
    o.req_atomic_op = top->io_biu_req_bits_atomicOp;
    o.req_atomic_src = top->io_biu_req_bits_atomicSrc;
    o.wdata_valid = top->io_biu_wdata_valid;
    o.wdata_data = top->io_biu_wdata_bits_data;
    o.wdata_strb = top->io_biu_wdata_bits_strb;
    o.wdata_last = top->io_biu_wdata_bits_last;
    o.resp_ready = top->io_biu_resp_ready;
    return o;
  }

  bool enableTrace(VerilatedContext *c, const std::string &path,
                   std::string &error) override {
#ifdef ENABLE_TRACE
    if (path.empty())
      return true;
    c->traceEverOn(true);
    tracer = std::make_unique<VerilatedFstC>();
    top->trace(tracer.get(), 99);
    tracer->open(path.c_str());
    return true;
#else
    if (!path.empty()) {
      error = "waveform requested, but emulator was built without tracing";
      return false;
    }
    return true;
#endif
  }

  void dumpTrace() override {
#ifdef ENABLE_TRACE
    if (tracer)
      tracer->dump(ctx->time());
#endif
  }

  void closeTrace() override {
#ifdef ENABLE_TRACE
    if (tracer) {
      tracer->close();
      tracer.reset();
    }
#endif
  }

  DutTraceSample sampleTrace0() const {
    DutTraceSample r;
    const bool v0 = top->io_sim_0_trace_valid;
    const bool v1 = top->io_sim_0_trace_valid1;
    int n = 0;
    if (v0) {
      r.records[0].pc = top->io_sim_0_trace_pc;
r.records[0].inst = top->io_sim_0_trace_inst;
r.records[0].reg_write = top->io_sim_0_trace_regWrite;
r.records[0].rd = top->io_sim_0_trace_rd;
r.records[0].wdata = top->io_sim_0_trace_wdata;
r.records[0].trap = top->io_sim_0_trace_trap;
r.records[0].interrupt = top->io_sim_0_trace_interrupt;
r.records[0].store = top->io_sim_0_trace_store;
r.records[0].store_addr = top->io_sim_0_trace_storeAddr;
r.records[0].store_data = top->io_sim_0_trace_storeData;
r.records[0].store_strb = top->io_sim_0_trace_storeStrb;
      n = 1;
    }
    if (v1) {
      CommitRecord rec{};
      rec.pc = top->io_sim_0_trace_pc1;
      rec.inst = top->io_sim_0_trace_inst1;
      rec.reg_write = top->io_sim_0_trace_regWrite1;
      rec.rd = top->io_sim_0_trace_rd1;
      rec.wdata = top->io_sim_0_trace_wdata1;
      rec.trap = false;
      rec.interrupt = false;
      rec.store = top->io_sim_0_trace_store1;
      rec.store_addr = top->io_sim_0_trace_storeAddr1;
      rec.store_data = top->io_sim_0_trace_storeData1;
      rec.store_strb = top->io_sim_0_trace_storeStrb1;
      if (n == 0) r.records[0] = rec;
      else r.records[1] = rec;
      n++;
    }
    r.count = n;
    return r;
  }

  DutTraceSample sampleTrace1() const {
    DutTraceSample r;
    const bool v0 = top->io_sim_1_trace_valid;
    const bool v1 = top->io_sim_1_trace_valid1;
    int n = 0;
    if (v0) {
      r.records[0].pc = top->io_sim_1_trace_pc;
r.records[0].inst = top->io_sim_1_trace_inst;
r.records[0].reg_write = top->io_sim_1_trace_regWrite;
r.records[0].rd = top->io_sim_1_trace_rd;
r.records[0].wdata = top->io_sim_1_trace_wdata;
r.records[0].trap = top->io_sim_1_trace_trap;
r.records[0].interrupt = top->io_sim_1_trace_interrupt;
r.records[0].store = top->io_sim_1_trace_store;
r.records[0].store_addr = top->io_sim_1_trace_storeAddr;
r.records[0].store_data = top->io_sim_1_trace_storeData;
r.records[0].store_strb = top->io_sim_1_trace_storeStrb;
      n = 1;
    }
    if (v1) {
      CommitRecord rec{};
      rec.pc = top->io_sim_1_trace_pc1;
      rec.inst = top->io_sim_1_trace_inst1;
      rec.reg_write = top->io_sim_1_trace_regWrite1;
      rec.rd = top->io_sim_1_trace_rd1;
      rec.wdata = top->io_sim_1_trace_wdata1;
      rec.trap = false;
      rec.interrupt = false;
      rec.store = top->io_sim_1_trace_store1;
      rec.store_addr = top->io_sim_1_trace_storeAddr1;
      rec.store_data = top->io_sim_1_trace_storeData1;
      rec.store_strb = top->io_sim_1_trace_storeStrb1;
      if (n == 0) r.records[0] = rec;
      else r.records[1] = rec;
      n++;
    }
    r.count = n;
    return r;
  }

  DutTraceSample sampleTrace(int hart) const override {
    return hart == 0 ? sampleTrace0() : sampleTrace1();
  }

  void setInterrupts(int hart, const DutInterrupts &irq) override {
    if (hart == 0) {
      top->io_interrupts_0_software = irq.software;
      top->io_interrupts_0_timer = irq.timer;
      top->io_interrupts_0_external = irq.external;
      top->io_interrupts_0_supervisorExternal = irq.supervisorExternal;
    } else if (hart == 1) {
      top->io_interrupts_1_software = irq.software;
      top->io_interrupts_1_timer = irq.timer;
      top->io_interrupts_1_external = irq.external;
      top->io_interrupts_1_supervisorExternal = irq.supervisorExternal;
    }
  }

  DutStatsPulse sampleStats(int hart) const override {
    DutStatsPulse s;
    if (hart == 0) {
      s.branch = top->io_sim_0_stats_branch;
      s.branchMiss = top->io_sim_0_stats_branchMiss;
      s.redirect = top->io_sim_0_stats_redirect;
      s.issue = top->io_sim_0_stats_issue;
      s.dispatch = top->io_sim_0_stats_dispatch;
      s.stallFetchEmpty = top->io_sim_0_stats_stallFetchEmpty;
      s.stallRobFull = top->io_sim_0_stats_stallRobFull;
      s.stallDependency = top->io_sim_0_stats_stallDependency;
      s.stallSerial = top->io_sim_0_stats_stallSerial;
      s.stallMem = top->io_sim_0_stats_stallMem;
      s.stallMdu = top->io_sim_0_stats_stallMdu;
      s.issue0 = top->io_sim_0_stats_issue0;
      s.issue1 = top->io_sim_0_stats_issue1;
      s.stallStageLoad = top->io_sim_0_stats_stallStageLoad;
      s.stallStageAsync = top->io_sim_0_stats_stallStageAsync;
      s.stallStageStore = top->io_sim_0_stats_stallStageStore;
      s.branchMissBranch = top->io_sim_0_stats_branchMissBranch;
      s.branchMissJal = top->io_sim_0_stats_branchMissJal;
      s.branchMissJalr = top->io_sim_0_stats_branchMissJalr;
      s.stallStruct = top->io_sim_0_stats_stallStruct;
      s.stallSrcEmpty = top->io_sim_0_stats_stallSrcEmpty;
      s.icacheHit = top->io_sim_0_stats_icacheHit;
      s.icacheMiss = top->io_sim_0_stats_icacheMiss;
      s.dcacheHit = top->io_sim_0_stats_dcacheHit;
      s.dcacheMiss = top->io_sim_0_stats_dcacheMiss;
    } else if (hart == 1) {
      s.branch = top->io_sim_1_stats_branch;
      s.branchMiss = top->io_sim_1_stats_branchMiss;
      s.redirect = top->io_sim_1_stats_redirect;
      s.issue = top->io_sim_1_stats_issue;
      s.dispatch = top->io_sim_1_stats_dispatch;
      s.stallFetchEmpty = top->io_sim_1_stats_stallFetchEmpty;
      s.stallRobFull = top->io_sim_1_stats_stallRobFull;
      s.stallDependency = top->io_sim_1_stats_stallDependency;
      s.stallSerial = top->io_sim_1_stats_stallSerial;
      s.stallMem = top->io_sim_1_stats_stallMem;
      s.stallMdu = top->io_sim_1_stats_stallMdu;
      s.issue0 = top->io_sim_1_stats_issue0;
      s.issue1 = top->io_sim_1_stats_issue1;
      s.stallStageLoad = top->io_sim_1_stats_stallStageLoad;
      s.stallStageAsync = top->io_sim_1_stats_stallStageAsync;
      s.stallStageStore = top->io_sim_1_stats_stallStageStore;
      s.branchMissBranch = top->io_sim_1_stats_branchMissBranch;
      s.branchMissJal = top->io_sim_1_stats_branchMissJal;
      s.branchMissJalr = top->io_sim_1_stats_branchMissJalr;
      s.stallStruct = top->io_sim_1_stats_stallStruct;
      s.stallSrcEmpty = top->io_sim_1_stats_stallSrcEmpty;
      s.icacheHit = top->io_sim_1_stats_icacheHit;
      s.icacheMiss = top->io_sim_1_stats_icacheMiss;
      s.dcacheHit = top->io_sim_1_stats_dcacheHit;
      s.dcacheMiss = top->io_sim_1_stats_dcacheMiss;
    }
    return s;
  }

  DutState readState(int hart) const override {
    DutState st{};
    if (hart == 0) {
      st.pc = top->io_sim_0_state_pc;
      st.regs[0] = top->io_sim_0_state_regs_0;
      st.regs[1] = top->io_sim_0_state_regs_1;
      st.regs[2] = top->io_sim_0_state_regs_2;
      st.regs[3] = top->io_sim_0_state_regs_3;
      st.regs[4] = top->io_sim_0_state_regs_4;
      st.regs[5] = top->io_sim_0_state_regs_5;
      st.regs[6] = top->io_sim_0_state_regs_6;
      st.regs[7] = top->io_sim_0_state_regs_7;
      st.regs[8] = top->io_sim_0_state_regs_8;
      st.regs[9] = top->io_sim_0_state_regs_9;
      st.regs[10] = top->io_sim_0_state_regs_10;
      st.regs[11] = top->io_sim_0_state_regs_11;
      st.regs[12] = top->io_sim_0_state_regs_12;
      st.regs[13] = top->io_sim_0_state_regs_13;
      st.regs[14] = top->io_sim_0_state_regs_14;
      st.regs[15] = top->io_sim_0_state_regs_15;
      st.regs[16] = top->io_sim_0_state_regs_16;
      st.regs[17] = top->io_sim_0_state_regs_17;
      st.regs[18] = top->io_sim_0_state_regs_18;
      st.regs[19] = top->io_sim_0_state_regs_19;
      st.regs[20] = top->io_sim_0_state_regs_20;
      st.regs[21] = top->io_sim_0_state_regs_21;
      st.regs[22] = top->io_sim_0_state_regs_22;
      st.regs[23] = top->io_sim_0_state_regs_23;
      st.regs[24] = top->io_sim_0_state_regs_24;
      st.regs[25] = top->io_sim_0_state_regs_25;
      st.regs[26] = top->io_sim_0_state_regs_26;
      st.regs[27] = top->io_sim_0_state_regs_27;
      st.regs[28] = top->io_sim_0_state_regs_28;
      st.regs[29] = top->io_sim_0_state_regs_29;
      st.regs[30] = top->io_sim_0_state_regs_30;
      st.regs[31] = top->io_sim_0_state_regs_31;
      st.fregs[0] = top->io_sim_0_state_fregs_0;
      st.fregs[1] = top->io_sim_0_state_fregs_1;
      st.fregs[2] = top->io_sim_0_state_fregs_2;
      st.fregs[3] = top->io_sim_0_state_fregs_3;
      st.fregs[4] = top->io_sim_0_state_fregs_4;
      st.fregs[5] = top->io_sim_0_state_fregs_5;
      st.fregs[6] = top->io_sim_0_state_fregs_6;
      st.fregs[7] = top->io_sim_0_state_fregs_7;
      st.fregs[8] = top->io_sim_0_state_fregs_8;
      st.fregs[9] = top->io_sim_0_state_fregs_9;
      st.fregs[10] = top->io_sim_0_state_fregs_10;
      st.fregs[11] = top->io_sim_0_state_fregs_11;
      st.fregs[12] = top->io_sim_0_state_fregs_12;
      st.fregs[13] = top->io_sim_0_state_fregs_13;
      st.fregs[14] = top->io_sim_0_state_fregs_14;
      st.fregs[15] = top->io_sim_0_state_fregs_15;
      st.fregs[16] = top->io_sim_0_state_fregs_16;
      st.fregs[17] = top->io_sim_0_state_fregs_17;
      st.fregs[18] = top->io_sim_0_state_fregs_18;
      st.fregs[19] = top->io_sim_0_state_fregs_19;
      st.fregs[20] = top->io_sim_0_state_fregs_20;
      st.fregs[21] = top->io_sim_0_state_fregs_21;
      st.fregs[22] = top->io_sim_0_state_fregs_22;
      st.fregs[23] = top->io_sim_0_state_fregs_23;
      st.fregs[24] = top->io_sim_0_state_fregs_24;
      st.fregs[25] = top->io_sim_0_state_fregs_25;
      st.fregs[26] = top->io_sim_0_state_fregs_26;
      st.fregs[27] = top->io_sim_0_state_fregs_27;
      st.fregs[28] = top->io_sim_0_state_fregs_28;
      st.fregs[29] = top->io_sim_0_state_fregs_29;
      st.fregs[30] = top->io_sim_0_state_fregs_30;
      st.fregs[31] = top->io_sim_0_state_fregs_31;
      st.mstatus = top->io_sim_0_state_csrs_mstatus;
      st.misa = top->io_sim_0_state_csrs_misa;
      st.mie = top->io_sim_0_state_csrs_mie;
      st.mtvec = top->io_sim_0_state_csrs_mtvec;
      st.mscratch = top->io_sim_0_state_csrs_mscratch;
      st.mepc = top->io_sim_0_state_csrs_mepc;
      st.mcause = top->io_sim_0_state_csrs_mcause;
      st.mtval = top->io_sim_0_state_csrs_mtval;
      st.mip = top->io_sim_0_state_csrs_mip;
      st.priv = top->io_sim_0_state_csrs_priv;
      st.sstatus = st.mstatus & 0x800c6162u;
      st.medeleg = top->io_sim_0_state_csrs_medeleg;
      st.mideleg = top->io_sim_0_state_csrs_mideleg;
      st.stvec = top->io_sim_0_state_csrs_stvec;
      st.sscratch = top->io_sim_0_state_csrs_sscratch;
      st.sepc = top->io_sim_0_state_csrs_sepc;
      st.scause = top->io_sim_0_state_csrs_scause;
      st.stval = top->io_sim_0_state_csrs_stval;
      st.satp = top->io_sim_0_state_csrs_satp;
      st.fflags = top->io_sim_0_state_csrs_fflags;
      st.frm = top->io_sim_0_state_csrs_frm;
      st.fcsr = top->io_sim_0_state_csrs_fcsr;
    } else if (hart == 1) {
      st.pc = top->io_sim_1_state_pc;
      st.regs[0] = top->io_sim_1_state_regs_0;
      st.regs[1] = top->io_sim_1_state_regs_1;
      st.regs[2] = top->io_sim_1_state_regs_2;
      st.regs[3] = top->io_sim_1_state_regs_3;
      st.regs[4] = top->io_sim_1_state_regs_4;
      st.regs[5] = top->io_sim_1_state_regs_5;
      st.regs[6] = top->io_sim_1_state_regs_6;
      st.regs[7] = top->io_sim_1_state_regs_7;
      st.regs[8] = top->io_sim_1_state_regs_8;
      st.regs[9] = top->io_sim_1_state_regs_9;
      st.regs[10] = top->io_sim_1_state_regs_10;
      st.regs[11] = top->io_sim_1_state_regs_11;
      st.regs[12] = top->io_sim_1_state_regs_12;
      st.regs[13] = top->io_sim_1_state_regs_13;
      st.regs[14] = top->io_sim_1_state_regs_14;
      st.regs[15] = top->io_sim_1_state_regs_15;
      st.regs[16] = top->io_sim_1_state_regs_16;
      st.regs[17] = top->io_sim_1_state_regs_17;
      st.regs[18] = top->io_sim_1_state_regs_18;
      st.regs[19] = top->io_sim_1_state_regs_19;
      st.regs[20] = top->io_sim_1_state_regs_20;
      st.regs[21] = top->io_sim_1_state_regs_21;
      st.regs[22] = top->io_sim_1_state_regs_22;
      st.regs[23] = top->io_sim_1_state_regs_23;
      st.regs[24] = top->io_sim_1_state_regs_24;
      st.regs[25] = top->io_sim_1_state_regs_25;
      st.regs[26] = top->io_sim_1_state_regs_26;
      st.regs[27] = top->io_sim_1_state_regs_27;
      st.regs[28] = top->io_sim_1_state_regs_28;
      st.regs[29] = top->io_sim_1_state_regs_29;
      st.regs[30] = top->io_sim_1_state_regs_30;
      st.regs[31] = top->io_sim_1_state_regs_31;
      st.fregs[0] = top->io_sim_1_state_fregs_0;
      st.fregs[1] = top->io_sim_1_state_fregs_1;
      st.fregs[2] = top->io_sim_1_state_fregs_2;
      st.fregs[3] = top->io_sim_1_state_fregs_3;
      st.fregs[4] = top->io_sim_1_state_fregs_4;
      st.fregs[5] = top->io_sim_1_state_fregs_5;
      st.fregs[6] = top->io_sim_1_state_fregs_6;
      st.fregs[7] = top->io_sim_1_state_fregs_7;
      st.fregs[8] = top->io_sim_1_state_fregs_8;
      st.fregs[9] = top->io_sim_1_state_fregs_9;
      st.fregs[10] = top->io_sim_1_state_fregs_10;
      st.fregs[11] = top->io_sim_1_state_fregs_11;
      st.fregs[12] = top->io_sim_1_state_fregs_12;
      st.fregs[13] = top->io_sim_1_state_fregs_13;
      st.fregs[14] = top->io_sim_1_state_fregs_14;
      st.fregs[15] = top->io_sim_1_state_fregs_15;
      st.fregs[16] = top->io_sim_1_state_fregs_16;
      st.fregs[17] = top->io_sim_1_state_fregs_17;
      st.fregs[18] = top->io_sim_1_state_fregs_18;
      st.fregs[19] = top->io_sim_1_state_fregs_19;
      st.fregs[20] = top->io_sim_1_state_fregs_20;
      st.fregs[21] = top->io_sim_1_state_fregs_21;
      st.fregs[22] = top->io_sim_1_state_fregs_22;
      st.fregs[23] = top->io_sim_1_state_fregs_23;
      st.fregs[24] = top->io_sim_1_state_fregs_24;
      st.fregs[25] = top->io_sim_1_state_fregs_25;
      st.fregs[26] = top->io_sim_1_state_fregs_26;
      st.fregs[27] = top->io_sim_1_state_fregs_27;
      st.fregs[28] = top->io_sim_1_state_fregs_28;
      st.fregs[29] = top->io_sim_1_state_fregs_29;
      st.fregs[30] = top->io_sim_1_state_fregs_30;
      st.fregs[31] = top->io_sim_1_state_fregs_31;
      st.mstatus = top->io_sim_1_state_csrs_mstatus;
      st.misa = top->io_sim_1_state_csrs_misa;
      st.mie = top->io_sim_1_state_csrs_mie;
      st.mtvec = top->io_sim_1_state_csrs_mtvec;
      st.mscratch = top->io_sim_1_state_csrs_mscratch;
      st.mepc = top->io_sim_1_state_csrs_mepc;
      st.mcause = top->io_sim_1_state_csrs_mcause;
      st.mtval = top->io_sim_1_state_csrs_mtval;
      st.mip = top->io_sim_1_state_csrs_mip;
      st.priv = top->io_sim_1_state_csrs_priv;
      st.sstatus = st.mstatus & 0x800c6162u;
      st.medeleg = top->io_sim_1_state_csrs_medeleg;
      st.mideleg = top->io_sim_1_state_csrs_mideleg;
      st.stvec = top->io_sim_1_state_csrs_stvec;
      st.sscratch = top->io_sim_1_state_csrs_sscratch;
      st.sepc = top->io_sim_1_state_csrs_sepc;
      st.scause = top->io_sim_1_state_csrs_scause;
      st.stval = top->io_sim_1_state_csrs_stval;
      st.satp = top->io_sim_1_state_csrs_satp;
      st.fflags = top->io_sim_1_state_csrs_fflags;
      st.frm = top->io_sim_1_state_csrs_frm;
      st.fcsr = top->io_sim_1_state_csrs_fcsr;
    }
    return st;
  }
};

} // namespace

std::unique_ptr<DutPort> makeDutPort() {
  return std::make_unique<DualPort>();
}
