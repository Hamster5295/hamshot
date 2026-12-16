package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.Alu
import hamshot.core.CsrFile
import hamshot.core.Mdu
import hamshot.core.RegFile
import hamshot.isa.Decoder
import hamshot.isa.OpClass
import hamshot.isa.RvcExpander
import hamshot.isa.SystemOp

class Core(implicit p: HamshotParameter) extends Module {
  val io = IO(new CoreIO)

  object State extends ChiselEnum {
    val fetchReq, fetchResp, align, fetchReq2, fetchResp2, execute, memReq,
        memResp, memWb, mduReq, mduWait, trap = Value
  }

  import State._

  val state        = RegInit(fetchReq)
  val pc           = RegInit(p.resetVector.U(p.addrWidth.W))
  val fetchWordReg = RegInit(0.U(32.W))
  val instReg      = RegInit(0.U(32.W))
  val instLegalReg = RegInit(true.B)
  val instLenReg   = RegInit(4.U(3.W))
  val rawInstReg   = RegInit(0.U(32.W))
  val isCompressed = RegInit(false.B)

  val memWriteReg = RegInit(false.B)
  val memAddrReg  = RegInit(0.U(32.W))
  val memWdataReg = RegInit(0.U(32.W))
  val memStrbReg  = RegInit(0.U(4.W))
  val memAddrLow  = RegInit(0.U(2.W))
  val memRdataReg = RegInit(0.U(32.W))
  val memFaultReg = RegInit(false.B)
  val pcNextReg   = RegInit(0.U(32.W))

  val trapCauseReg     = RegInit(0.U(6.W))
  val trapTvalReg      = RegInit(0.U(32.W))
  val trapEpcReg       = RegInit(0.U(32.W))
  val trapInstReg      = RegInit(0.U(32.W))
  val trapInterruptReg = RegInit(false.B)

  val regFile = Module(new RegFile)
  val decoder = Module(new Decoder)
  val alu     = Module(new Alu)
  val mdu     = Module(new Mdu)
  val rvc     = Module(new RvcExpander)
  val csr     = Module(new CsrFile)

  decoder.io.inst := instReg

  val halfInst = Mux(pc(1), fetchWordReg(31, 16), fetchWordReg(15, 0))
  rvc.io.inst := halfInst

  val dec    = decoder.io.info
  val rs1Val = regFile.io.readData(0)
  val rs2Val = regFile.io.readData(1)

  regFile.io.readAddr(0) := dec.rs1
  regFile.io.readAddr(1) := dec.rs2

  alu.io.op := dec.aluOp
  alu.io.a  := rs1Val
  alu.io.b  := Mux(dec.useImm, dec.imm, rs2Val)

  val rfWriteValid = WireDefault(false.B)
  val rfWriteAddr  = WireDefault(dec.rd)
  val rfWriteData  = WireDefault(alu.io.result)

  regFile.io.write.valid     := rfWriteValid
  regFile.io.write.bits.addr := rfWriteAddr
  regFile.io.write.bits.data := rfWriteData

  csr.io.readAddr            := dec.csrAddr
  csr.io.write.valid         := false.B
  csr.io.write.bits.addr     := dec.csrAddr
  csr.io.write.bits.data     := 0.U
  csr.io.trap.valid          := false.B
  csr.io.trap.bits.interrupt := false.B
  csr.io.trap.bits.cause     := 0.U
  csr.io.trap.bits.tval      := 0.U
  csr.io.trap.bits.pc        := 0.U
  csr.io.mret                := false.B
  csr.io.irq.software        := io.interrupts.software
  csr.io.irq.timer           := io.interrupts.timer
  csr.io.irq.external        := io.interrupts.external
  csr.io.instRetire          := false.B

  val csrOld     = csr.io.readData
  val csrSrc     = Mux(dec.funct3(2), Cat(0.U(27.W), dec.rs1), rs1Val)
  val csrOp      = dec.funct3(1, 0)
  val csrDoWrite = (csrOp === 1.U) || (dec.rs1 =/= 0.U)
  val csrNew     = MuxLookup(csrOp, csrOld)(
    Seq(
      1.U -> csrSrc,
      2.U -> (csrOld | csrSrc),
      3.U -> (csrOld & ~csrSrc),
    ),
  )
  val csrLegal = csr.io.readValid && (!csrDoWrite || csr.io.readWrite)

  val branchTarget = pc + dec.imm
  val branchTaken  = WireDefault(false.B)
  switch(dec.funct3) {
    is("b000".U)(branchTaken := alu.io.equal)
    is("b001".U)(branchTaken := !alu.io.equal)
    is("b100".U)(branchTaken := alu.io.lt)
    is("b101".U)(branchTaken := !alu.io.lt)
    is("b110".U)(branchTaken := alu.io.ltu)
    is("b111".U)(branchTaken := !alu.io.ltu)
  }

  val memAddr    = rs1Val + dec.imm
  val memAligned = WireDefault(true.B)
  switch(dec.funct3) {
    is("b001".U)(memAligned := memAddr(0) === 0.U)
    is("b101".U)(memAligned := memAddr(0) === 0.U)
    is("b010".U)(memAligned := memAddr(1, 0) === 0.U)
  }

  val storeStrb = WireDefault("b0001".U(4.W))
  switch(dec.funct3) {
    is("b000".U)(storeStrb := ("b0001".U(4.W) << memAddr(1, 0)))
    is("b001".U)(storeStrb := ("b0011".U(4.W) << memAddr(1, 0)))
    is("b010".U)(storeStrb := "b1111".U)
  }
  val storeData = rs2Val << Cat(memAddr(1, 0), 0.U(3.W))

  val memRead  = WireDefault(false.B)
  val memWrite = WireDefault(false.B)
  val rfWrite  = WireDefault(false.B)
  val nextPc   = WireDefault(pc + instLenReg)
  val result   = WireDefault(alu.io.result)
  val trapNow  = WireDefault(false.B)

  val takeTrap   = WireDefault(false.B)
  val trapCause  = WireDefault(2.U(6.W))
  val trapTval   = WireDefault(rawInstReg)
  val trapEpc    = WireDefault(pc)
  val trapInst   = WireDefault(rawInstReg)
  val trapIsIntr = WireDefault(false.B)

  switch(dec.opClass) {
    is(OpClass.lui) {
      rfWrite := true.B
      result  := dec.imm
    }
    is(OpClass.auipc) {
      rfWrite := true.B
      result  := pc + dec.imm
    }
    is(OpClass.jal) {
      rfWrite := true.B
      result  := pc + instLenReg
      nextPc  := pc + dec.imm
    }
    is(OpClass.jalr) {
      rfWrite := true.B
      result  := pc + instLenReg
      nextPc  := (rs1Val + dec.imm) & "hfffffffe".U
    }
    is(OpClass.branch) {
      nextPc := Mux(branchTaken, branchTarget, pc + instLenReg)
    }
    is(OpClass.load) {
      memRead := true.B
      rfWrite := true.B
      when(!memAligned) {
        trapNow   := true.B
        trapCause := 4.U
        trapTval  := memAddr
      }
    }
    is(OpClass.store) {
      memWrite := true.B
      when(!memAligned) {
        trapNow   := true.B
        trapCause := 6.U
        trapTval  := memAddr
      }
    }
    is(OpClass.alu) {
      rfWrite := true.B
      result  := alu.io.result
    }
    is(OpClass.csr) {
      rfWrite := true.B
      result  := csrOld
    }
    is(OpClass.system) {
      switch(dec.systemOp) {
        is(SystemOp.ecall) {
          trapNow   := true.B
          trapCause := 11.U
          trapTval  := 0.U
        }
        is(SystemOp.ebreak) {
          trapNow   := true.B
          trapCause := 3.U
          trapTval  := pc
        }
        is(SystemOp.mret) {
          nextPc := csr.io.mretPc
        }
      }
    }
    is(OpClass.mdu) {}
  }

  val wordAddr = Cat(pc(31, 2), 0.U(2.W))

  io.imem.req.valid      := false.B
  io.imem.req.bits.addr  := wordAddr
  io.imem.resp.ready     := false.B
  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := memWriteReg
  io.dmem.req.bits.addr  := memAddrReg
  io.dmem.req.bits.wdata := memWdataReg
  io.dmem.req.bits.wstrb := memStrbReg
  io.dmem.resp.ready     := false.B
  io.sim                 := 0.U.asTypeOf(new CommitTrace)

  mdu.io.req.valid   := false.B
  mdu.io.req.bits.op := dec.funct3
  mdu.io.req.bits.a  := rs1Val
  mdu.io.req.bits.b  := rs2Val
  mdu.io.resp.ready  := false.B

  when(state === fetchReq) {
    when(csr.io.irqValid) {
      takeTrap   := true.B
      trapIsIntr := true.B
      trapCause  := csr.io.irqCause
      trapTval   := 0.U
      trapEpc    := pc
      trapInst   := 0.U
    }.elsewhen(pc(0)) {
      takeTrap  := true.B
      trapCause := 0.U
      trapTval  := pc
      trapInst  := 0.U
    }.otherwise {
      io.imem.req.valid     := true.B
      io.imem.req.bits.addr := wordAddr
      when(io.imem.req.ready) {
        state := fetchResp
      }
    }
  }
  when(state === fetchResp) {
    io.imem.resp.ready := true.B
    when(io.imem.resp.valid) {
      fetchWordReg := io.imem.resp.bits.inst(31, 0)
      instLegalReg := true.B
      when(io.imem.resp.bits.fault) {
        takeTrap  := true.B
        trapCause := 1.U
        trapTval  := pc
        trapInst  := 0.U
      }.otherwise {
        state := align
      }
    }
  }
  when(state === align) {
    when(halfInst(1, 0) =/= "b11".U) {
      instReg      := rvc.io.expanded
      instLegalReg := rvc.io.legal
      instLenReg   := 2.U
      rawInstReg   := halfInst
      isCompressed := true.B
      state        := execute
    }.elsewhen(!pc(1)) {
      instReg      := fetchWordReg
      instLegalReg := true.B
      instLenReg   := 4.U
      rawInstReg   := fetchWordReg
      isCompressed := false.B
      state        := execute
    }.otherwise {
      state := fetchReq2
    }
  }
  when(state === fetchReq2) {
    io.imem.req.valid     := true.B
    io.imem.req.bits.addr := wordAddr + 4.U
    when(io.imem.req.ready) {
      state := fetchResp2
    }
  }
  when(state === fetchResp2) {
    io.imem.resp.ready := true.B
    when(io.imem.resp.valid) {
      val raw = Cat(io.imem.resp.bits.inst(15, 0), fetchWordReg(31, 16))
      when(io.imem.resp.bits.fault) {
        takeTrap  := true.B
        trapCause := 1.U
        trapTval  := pc + 2.U
        trapInst  := 0.U
      }.otherwise {
        instReg      := raw
        instLegalReg := true.B
        instLenReg   := 4.U
        rawInstReg   := raw
        isCompressed := false.B
        state        := execute
      }
    }
  }

  when(state === execute) {
    when(!instLegalReg || !dec.legal) {
      takeTrap := true.B
    }.elsewhen(trapNow) {
      takeTrap := true.B
    }.elsewhen(dec.opClass === OpClass.csr && !csrLegal) {
      takeTrap := true.B
    }.elsewhen(memRead || memWrite) {
      memWriteReg := memWrite
      memAddrReg  := Cat(memAddr(31, 2), 0.U(2.W))
      memWdataReg := storeData
      memStrbReg  := storeStrb
      memAddrLow  := memAddr(1, 0)
      pcNextReg   := nextPc
      state       := memReq
    }.elsewhen(dec.opClass === OpClass.mdu) {
      state := mduReq
    }.otherwise {
      io.sim.valid      := true.B
      io.sim.pc         := pc
      io.sim.inst       := instReg
      io.sim.regWrite   := rfWrite && (dec.rd =/= 0.U)
      io.sim.rd         := dec.rd
      io.sim.wdata      := result
      rfWriteValid      := rfWrite && (dec.rd =/= 0.U)
      rfWriteAddr       := dec.rd
      rfWriteData       := result
      pc                := nextPc
      csr.io.instRetire := 1.U
      when(dec.opClass === OpClass.csr && csrDoWrite) {
        csr.io.write.valid     := true.B
        csr.io.write.bits.addr := dec.csrAddr
        csr.io.write.bits.data := csrNew
      }
      when(dec.opClass === OpClass.system && dec.systemOp === SystemOp.mret) {
        csr.io.mret := true.B
      }
      state := fetchReq
    }
  }

  when(state === memReq) {
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := memWriteReg
    io.dmem.req.bits.addr  := memAddrReg
    io.dmem.req.bits.wdata := memWdataReg
    io.dmem.req.bits.wstrb := memStrbReg
    when(io.dmem.req.ready) {
      state := memResp
    }
  }

  when(state === memResp) {
    io.dmem.resp.ready := true.B
    when(io.dmem.resp.valid) {
      memRdataReg := io.dmem.resp.bits.rdata
      memFaultReg := io.dmem.resp.bits.fault
      state       := memWb
    }
  }

  when(state === memWb) {
    when(memFaultReg) {
      takeTrap  := true.B
      trapCause := Mux(memWriteReg, 7.U, 5.U)
      trapTval  := Cat(memAddrReg(31, 2), memAddrLow)
    }.otherwise {
      val shifted = memRdataReg >> Cat(memAddrLow, 0.U(3.W))
      val loaded  = WireDefault(shifted)
      switch(instReg(14, 12)) {
        is("b000".U) {
          loaded := Cat(Fill(24, shifted(7)), shifted(7, 0))
        }
        is("b001".U) {
          loaded := Cat(Fill(16, shifted(15)), shifted(15, 0))
        }
        is("b010".U)(loaded := shifted)
        is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
        is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
      }
      io.sim.valid      := true.B
      io.sim.pc         := pc
      io.sim.inst       := instReg
      io.sim.regWrite   := !memWriteReg && (dec.rd =/= 0.U)
      io.sim.rd         := dec.rd
      io.sim.wdata      := loaded
      io.sim.store      := memWriteReg
      io.sim.storeAddr  := memAddrReg
      io.sim.storeData  := memWdataReg
      io.sim.storeStrb  := memStrbReg
      rfWriteValid      := !memWriteReg && (dec.rd =/= 0.U)
      rfWriteAddr       := dec.rd
      rfWriteData       := loaded
      pc                := pcNextReg
      csr.io.instRetire := 1.U
      state             := fetchReq
    }
  }

  when(state === mduReq) {
    mdu.io.req.valid := true.B
    when(mdu.io.req.ready) {
      state := mduWait
    }
  }

  when(state === mduWait) {
    mdu.io.resp.ready := true.B
    when(mdu.io.resp.valid) {
      io.sim.valid      := true.B
      io.sim.pc         := pc
      io.sim.inst       := instReg
      io.sim.regWrite   := dec.rd =/= 0.U
      io.sim.rd         := dec.rd
      io.sim.wdata      := mdu.io.resp.bits.result
      rfWriteValid      := dec.rd =/= 0.U
      rfWriteAddr       := dec.rd
      rfWriteData       := mdu.io.resp.bits.result
      pc                := pc + instLenReg
      csr.io.instRetire := 1.U
      state             := fetchReq
    }
  }

  when(takeTrap) {
    trapCauseReg     := trapCause
    trapTvalReg      := trapTval
    trapEpcReg       := trapEpc
    trapInstReg      := trapInst
    trapInterruptReg := trapIsIntr
    state            := trap
  }

  when(state === trap) {
    csr.io.trap.valid          := true.B
    csr.io.trap.bits.interrupt := trapInterruptReg
    csr.io.trap.bits.cause     := trapCauseReg
    csr.io.trap.bits.tval      := trapTvalReg
    csr.io.trap.bits.pc        := trapEpcReg
    io.sim.valid               := true.B
    io.sim.trap                := true.B
    io.sim.interrupt           := trapInterruptReg
    io.sim.pc                  := trapEpcReg
    io.sim.inst                := trapInstReg
    pc                         := csr.io.trapPc
    state                      := fetchReq
  }

  io.state.pc   := pc
  io.state.regs := regFile.io.regs
  io.state.csrs := csr.io.state

  val controlNow = state === execute && dec.legal && !trapNow &&
    (dec.opClass === OpClass.branch || dec.opClass === OpClass.jal ||
      dec.opClass === OpClass.jalr)
  io.stats.branch     := controlNow
  io.stats.branchMiss := controlNow && (nextPc =/= pc + instLenReg)
}
