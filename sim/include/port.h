#pragma once

#include <cstdint>
#include <memory>
#include <string>

class VerilatedContext;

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

struct DutInterrupts {
  bool software = false;
  bool timer = false;
  bool external = false;
  bool supervisorExternal = false;
};

struct DutBusIn {
  bool req_ready = false;
  bool wdata_ready = false;
  bool resp_valid = false;
  uint32_t resp_data = 0;
  bool resp_fault = false;
  bool resp_last = false;
};

struct DutBusOut {
  bool req_valid = false;
  bool req_write = false;
  uint32_t req_addr = 0;
  uint32_t req_len = 0;
  bool req_atomic = false;
  uint32_t req_atomic_op = 0;
  uint32_t req_atomic_src = 0;
  bool wdata_valid = false;
  uint32_t wdata_data = 0;
  uint8_t wdata_strb = 0;
  bool wdata_last = false;
  bool resp_ready = false;
};

struct DutTraceSample {
  CommitRecord records[2];
  int count = 0;
};

struct DutStatsPulse {
  bool branch = false;
  bool branchMiss = false;
  bool redirect = false;
  uint8_t issue = 0;
  uint8_t dispatch = 0;
  bool stallFetchEmpty = false;
  bool stallRobFull = false;
  bool stallDependency = false;
  bool stallSerial = false;
  bool stallMem = false;
  bool stallMdu = false;
  bool issue0 = false;
  bool issue1 = false;
  bool stallStageLoad = false;
  bool stallStageAsync = false;
  bool stallStageStore = false;
  bool branchMissBranch = false;
  bool branchMissJal = false;
  bool branchMissJalr = false;
  bool stallStruct = false;
  bool stallSrcEmpty = false;
  bool icacheHit = false;
  bool icacheMiss = false;
  bool dcacheHit = false;
  bool dcacheMiss = false;
};

class DutPort {
public:
  virtual ~DutPort() = default;

  virtual int numHarts() const = 0;
  virtual bool supportsDifftest() const = 0;

  virtual bool init(VerilatedContext *ctx, std::string &error) = 0;
  virtual void clearInputs() = 0;
  virtual void reset() = 0;
  virtual void finish() = 0;

  virtual void setClock(bool high) = 0;
  virtual void eval() = 0;

  virtual void setInterrupts(int hart, const DutInterrupts &irq) = 0;
  virtual void setBusIn(const DutBusIn &in) = 0;
  virtual DutBusOut busOut() const = 0;

  virtual DutTraceSample sampleTrace(int hart) const = 0;
  virtual DutStatsPulse sampleStats(int hart) const = 0;
  virtual DutState readState(int hart) const = 0;

  virtual bool enableTrace(VerilatedContext *ctx, const std::string &path,
                           std::string &error) = 0;
  virtual void dumpTrace() = 0;
  virtual void closeTrace() = 0;
};

std::unique_ptr<DutPort> makeDutPort();
