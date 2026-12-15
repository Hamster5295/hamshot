package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.Alu
import hamshot.core.CsrFile
import hamshot.core.DualRegFile
import hamshot.core.FetchInst
import hamshot.core.FetchRedirect
import hamshot.core.FetchUnit
import hamshot.core.Mdu
import hamshot.isa.DecodeInfo
import hamshot.isa.Decoder
import hamshot.isa.OpClass
import hamshot.isa.SystemOp

class SourceInfo extends Bundle {
  val ready = Bool()
  val value = UInt(32.W)
  val tag   = UInt(4.W)
}

class Completion extends Bundle {
  val valid  = Bool()
  val idx    = UInt(4.W)
  val result = UInt(32.W)
  val nextPc = UInt(32.W)
  val exc    = Bool()
  val cause  = UInt(6.W)
  val tval   = UInt(32.W)
  val store  = Bool()
  val stAddr = UInt(32.W)
  val stData = UInt(32.W)
  val stStrb = UInt(4.W)
  val stEff  = UInt(32.W)
}

class RobEntry extends Bundle {
  val valid = Bool()
  val done  = Bool()

  val pc   = UInt(32.W)
  val inst = UInt(32.W)
  val raw  = UInt(32.W)
  val len  = UInt(3.W)
  val info = new DecodeInfo

  val src1Ready = Bool()
  val src2Ready = Bool()
  val src1Val   = UInt(32.W)
  val src2Val   = UInt(32.W)
  val src1Tag   = UInt(4.W)
  val src2Tag   = UInt(4.W)

  val result = UInt(32.W)
  val nextPc = UInt(32.W)

  val exc   = Bool()
  val cause = UInt(6.W)
  val tval  = UInt(32.W)

  val store     = Bool()
  val stAddr    = UInt(32.W)
  val stData    = UInt(32.W)
  val stStrb    = UInt(4.W)
  val stEffAddr = UInt(32.W)
}

class RatEntry extends Bundle {
  val valid = Bool()
  val id    = UInt(4.W)
}

class DualCore(implicit p: HamshotParameter) extends Module {
  val io = IO(new CoreIO)

  val robDepth = 16

  val fetchUnit = Module(new FetchUnit)
  val regFile   = Module(new DualRegFile)
  val decoder0  = Module(new Decoder)
  val decoder1  = Module(new Decoder)
  val alu0      = Module(new Alu)
  val alu1      = Module(new Alu)
  val mdu       = Module(new Mdu)
  val csr       = Module(new CsrFile)

  val rob = RegInit(VecInit(Seq.fill(robDepth)(0.U.asTypeOf(new RobEntry))))
  val rat = RegInit(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))

  val head    = RegInit(0.U(4.W))
  val tail    = RegInit(0.U(4.W))
  val execPtr = RegInit(0.U(4.W))
  val count   = RegInit(0.U(5.W))
  val archPc  = RegInit(p.resetVector.U(32.W))

  val serializeActive = RegInit(false.B)
  val serializeId     = RegInit(0.U(4.W))
  val storeBarrier    = RegInit(false.B)
  val storeBarrierIdx = RegInit(0.U(4.W))

  val memIdle    = 0.U(3.W)
  val memLoadReq = 1.U(3.W)
  val memLoadRsp = 2.U(3.W)
  val memStoReq  = 3.U(3.W)
  val memStoRsp  = 4.U(3.W)
  val memState   = RegInit(memIdle)
  val memIdx     = RegInit(0.U(4.W))
  val memEffAddr = RegInit(0.U(32.W))

  val mduIdle  = 0.U(2.W)
  val mduReq   = 1.U(2.W)
  val mduRsp   = 2.U(2.W)
  val mduState = RegInit(mduIdle)

  val comp = Wire(Vec(2, new Completion))
  for (k <- 0 until 2) {
    comp(k).valid  := false.B
    comp(k).idx    := 0.U
    comp(k).result := 0.U
    comp(k).nextPc := 0.U
    comp(k).exc    := false.B
    comp(k).cause  := 0.U
    comp(k).tval   := 0.U
    comp(k).store  := false.B
    comp(k).stAddr := 0.U
    comp(k).stData := 0.U
    comp(k).stStrb := 0.U
    comp(k).stEff  := 0.U
  }

  val branchFlush       = WireDefault(false.B)
  val branchFlushIdx    = WireDefault(0.U(4.W))
  val branchFlushTarget = WireDefault(0.U(32.W))

  val trapValid     = WireDefault(false.B)
  val trapInterrupt = WireDefault(false.B)
  val trapCause     = WireDefault(0.U(6.W))
  val trapTval      = WireDefault(0.U(32.W))
  val trapEpc       = WireDefault(0.U(32.W))
  val trapInst      = WireDefault(0.U(32.W))

  val csrWriteValid = WireDefault(false.B)
  val csrWriteData  = WireDefault(0.U(32.W))
  val csrReadAddr   = WireDefault(0.U(12.W))
  val mretExec      = WireDefault(false.B)

  val headNext  = (head + 1.U)(3, 0)
  val execNext1 = (execPtr + 1.U)(3, 0)
  val tailNext  = (tail + 1.U)(3, 0)

  val e0 = rob(execPtr)
  val e1 = rob(execNext1)

  def addIdx(x: UInt, y: UInt): UInt = (x + y)(3, 0)

  def isFast(op: OpClass.Type): Bool =
    op === OpClass.alu || op === OpClass.lui || op === OpClass.auipc ||
      op === OpClass.jal || op === OpClass.jalr || op === OpClass.branch

  def sourcesReady(e: RobEntry): Bool =
    (!e.info.useRs1 || e.src1Ready) && (!e.info.useRs2 || e.src2Ready)

  def branchTaken(funct3: UInt, eq: Bool, lt: Bool, ltu: Bool): Bool = {
    val result = WireDefault(false.B)
    switch(funct3) {
      is("b000".U)(result := eq)
      is("b001".U)(result := !eq)
      is("b100".U)(result := lt)
      is("b101".U)(result := !lt)
      is("b110".U)(result := ltu)
      is("b111".U)(result := !ltu)
    }
    result
  }

  val branchTaken0 =
    branchTaken(e0.info.funct3, alu0.io.equal, alu0.io.lt, alu0.io.ltu)
  val branchTaken1 =
    branchTaken(e1.info.funct3, alu1.io.equal, alu1.io.lt, alu1.io.ltu)

  alu0.io.op := e0.info.aluOp
  alu0.io.a  := e0.src1Val
  alu0.io.b  := Mux(e0.info.useImm, e0.info.imm, e0.src2Val)
  alu1.io.op := e1.info.aluOp
  alu1.io.a  := e1.src1Val
  alu1.io.b  := Mux(e1.info.useImm, e1.info.imm, e1.src2Val)

  val result0 = WireDefault(e0.info.imm)
  val nextPc0 = WireDefault(e0.pc + e0.len)
  val ctrl0   = WireDefault(false.B)
  switch(e0.info.opClass) {
    is(OpClass.lui)(result0   := e0.info.imm)
    is(OpClass.auipc)(result0 := e0.pc + e0.info.imm)
    is(OpClass.jal) {
      result0 := e0.pc + e0.len
      nextPc0 := e0.pc + e0.info.imm
      ctrl0   := true.B
    }
    is(OpClass.jalr) {
      result0 := e0.pc + e0.len
      nextPc0 := (e0.src1Val + e0.info.imm) & "hfffffffe".U
      ctrl0   := true.B
    }
    is(OpClass.branch) {
      nextPc0 := Mux(branchTaken0, e0.pc + e0.info.imm, e0.pc + e0.len)
      ctrl0   := branchTaken0
    }
    is(OpClass.alu)(result0 := alu0.io.result)
  }

  val result1 = WireDefault(e1.info.imm)
  val nextPc1 = WireDefault(e1.pc + e1.len)
  val ctrl1   = WireDefault(false.B)
  switch(e1.info.opClass) {
    is(OpClass.lui)(result1   := e1.info.imm)
    is(OpClass.auipc)(result1 := e1.pc + e1.info.imm)
    is(OpClass.jal) {
      result1 := e1.pc + e1.len
      nextPc1 := e1.pc + e1.info.imm
      ctrl1   := true.B
    }
    is(OpClass.jalr) {
      result1 := e1.pc + e1.len
      nextPc1 := (e1.src1Val + e1.info.imm) & "hfffffffe".U
      ctrl1   := true.B
    }
    is(OpClass.branch) {
      nextPc1 := Mux(branchTaken1, e1.pc + e1.info.imm, e1.pc + e1.len)
      ctrl1   := branchTaken1
    }
    is(OpClass.alu)(result1 := alu1.io.result)
  }

  val execBase = memState === memIdle && mduState === mduIdle && !storeBarrier
  val e0Fast   = e0.valid && !e0.done && !e0.exc && isFast(
    e0.info.opClass,
  ) && sourcesReady(e0)
  val e1Fast = e1.valid && !e1.done && !e1.exc && isFast(
    e1.info.opClass,
  ) && sourcesReady(e1)

  val fast0Valid = execBase && e0Fast
  val fast1Valid = fast0Valid && !ctrl0 && e1Fast

  val e0IsCsr      = e0.info.opClass === OpClass.csr
  val e0IsSys      = e0.info.opClass === OpClass.system
  val atHead       = head === execPtr
  val serialAtHead =
    atHead && e0.valid && !e0.done && !e0.exc && (e0IsCsr || e0IsSys) &&
      memState === memIdle && mduState === mduIdle && !storeBarrier

  csrReadAddr     := Mux(serialAtHead && e0IsCsr, e0.info.csrAddr, 0.U)
  csr.io.readAddr := csrReadAddr

  val csrOld = csr.io.readData
  val csrSrc = Mux(e0.info.funct3(2), Cat(0.U(27.W), e0.info.rs1), e0.src1Val)
  val csrOp  = e0.info.funct3(1, 0)
  val csrDoWrite = (csrOp === 1.U) || (e0.info.rs1 =/= 0.U)
  val csrNew     = MuxLookup(csrOp, csrOld)(
    Seq(
      1.U -> csrSrc,
      2.U -> (csrOld | csrSrc),
      3.U -> (csrOld & ~csrSrc),
    ),
  )
  val csrLegal = csr.io.readValid && (!csrDoWrite || csr.io.readWrite)

  val csrExecNow = serialAtHead && e0IsCsr
  val csrExecOk  = csrExecNow && csrLegal
  val csrExecBad = csrExecNow && !csrLegal
  val sysExecNow = serialAtHead && e0IsSys && !e0IsCsr
  val mretNow    = sysExecNow && e0.info.systemOp === SystemOp.mret
  val sysNopNow  = sysExecNow && !mretNow

  val loadAtPtr = execBase && e0.valid && !e0.done && !e0.exc &&
    e0.info.opClass === OpClass.load && sourcesReady(e0)
  val storeAtPtr = execBase && e0.valid && !e0.done && !e0.exc &&
    e0.info.opClass === OpClass.store && sourcesReady(e0)
  val mduAtPtr = execBase && e0.valid && !e0.done && !e0.exc &&
    e0.info.opClass === OpClass.mdu && sourcesReady(e0)

  val loadAddr    = e0.src1Val + e0.info.imm
  val loadAligned = WireDefault(true.B)
  switch(e0.info.funct3) {
    is("b001".U)(loadAligned := loadAddr(0) === 0.U)
    is("b101".U)(loadAligned := loadAddr(0) === 0.U)
    is("b010".U)(loadAligned := loadAddr(1, 0) === 0.U)
  }

  val storeAddr    = e0.src1Val + e0.info.imm
  val storeAligned = WireDefault(true.B)
  val storeStrb    = WireDefault("b0001".U(4.W))
  switch(e0.info.funct3) {
    is("b000".U) {
      storeStrb := ("b0001".U(4.W) << storeAddr(1, 0))
    }
    is("b001".U) {
      storeAligned := storeAddr(0) === 0.U
      storeStrb    := ("b0011".U(4.W) << storeAddr(1, 0))
    }
    is("b010".U) {
      storeAligned := storeAddr(1, 0) === 0.U
      storeStrb    := "b1111".U
    }
  }
  val storeData = e0.src2Val << Cat(storeAddr(1, 0), 0.U(3.W))

  val loadStart      = loadAtPtr && loadAligned
  val loadMisal      = loadAtPtr && !loadAligned
  val storeExecStart = storeAtPtr && storeAligned
  val storeMisal     = storeAtPtr && !storeAligned
  val mduStart       = mduAtPtr

  val fastAdvance = fast0Valid.asUInt + fast1Valid.asUInt
  val execAdvance = WireDefault(0.U(2.W))

  when(fast0Valid) {
    comp(0).valid  := true.B
    comp(0).idx    := execPtr
    comp(0).result := result0
    comp(0).nextPc := nextPc0
    execAdvance    := 1.U
    when(ctrl0) {
      branchFlush       := true.B
      branchFlushIdx    := execPtr
      branchFlushTarget := nextPc0
    }
  }
  when(fast1Valid) {
    comp(1).valid  := true.B
    comp(1).idx    := execNext1
    comp(1).result := result1
    comp(1).nextPc := nextPc1
    execAdvance    := 2.U
    when(ctrl1) {
      branchFlush       := true.B
      branchFlushIdx    := execNext1
      branchFlushTarget := nextPc1
    }
  }

  when(loadMisal) {
    comp(0).valid := true.B
    comp(0).idx   := execPtr
    comp(0).exc   := true.B
    comp(0).cause := 4.U
    comp(0).tval  := loadAddr
  }
  when(storeMisal) {
    comp(0).valid := true.B
    comp(0).idx   := execPtr
    comp(0).exc   := true.B
    comp(0).cause := 6.U
    comp(0).tval  := storeAddr
  }
  when(storeExecStart) {
    comp(0).valid  := true.B
    comp(0).idx    := execPtr
    comp(0).nextPc := e0.pc + e0.len
    comp(0).store  := true.B
    comp(0).stAddr := Cat(storeAddr(31, 2), 0.U(2.W))
    comp(0).stData := storeData
    comp(0).stStrb := storeStrb
    comp(0).stEff  := storeAddr
    execAdvance    := 1.U
  }

  mdu.io.req.valid   := false.B
  mdu.io.req.bits.op := 0.U
  mdu.io.req.bits.a  := 0.U
  mdu.io.req.bits.b  := 0.U
  mdu.io.resp.ready  := false.B

  when(mduState === mduReq) {
    val reqEntry = rob(execPtr)
    mdu.io.req.valid   := true.B
    mdu.io.req.bits.op := reqEntry.info.funct3
    mdu.io.req.bits.a  := reqEntry.src1Val
    mdu.io.req.bits.b  := reqEntry.src2Val
  }
  when(mduState === mduRsp) {
    mdu.io.resp.ready := true.B
    when(mdu.io.resp.valid) {
      val reqEntry = rob(execPtr)
      comp(0).valid  := true.B
      comp(0).idx    := execPtr
      comp(0).result := mdu.io.resp.bits.result
      comp(0).nextPc := reqEntry.pc + reqEntry.len
      execAdvance    := 1.U
    }
  }

  when(memState === memLoadRsp) {
    when(io.dmem.resp.valid) {
      val reqEntry = rob(memIdx)
      val shifted  = io.dmem.resp.bits.rdata >> Cat(memEffAddr(1, 0), 0.U(3.W))
      val loaded   = WireDefault(shifted)
      switch(reqEntry.info.funct3) {
        is("b000".U)(loaded := Cat(Fill(24, shifted(7)), shifted(7, 0)))
        is("b001".U)(loaded := Cat(Fill(16, shifted(15)), shifted(15, 0)))
        is("b010".U)(loaded := shifted)
        is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
        is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
      }
      comp(0).valid  := true.B
      comp(0).idx    := memIdx
      comp(0).nextPc := reqEntry.pc + reqEntry.len
      when(io.dmem.resp.bits.fault) {
        comp(0).exc   := true.B
        comp(0).cause := 5.U
        comp(0).tval  := memEffAddr
      }.otherwise {
        comp(0).result := loaded
        execAdvance    := 1.U
      }
    }
  }

  when(csrExecOk) {
    comp(0).valid  := true.B
    comp(0).idx    := execPtr
    comp(0).result := csrOld
    comp(0).nextPc := e0.pc + e0.len
    csrWriteValid  := csrDoWrite
    csrWriteData   := csrNew
    execAdvance    := 1.U
  }
  when(csrExecBad) {
    comp(0).valid := true.B
    comp(0).idx   := execPtr
    comp(0).exc   := true.B
    comp(0).cause := 2.U
    comp(0).tval  := e0.raw
  }
  when(mretNow) {
    comp(0).valid  := true.B
    comp(0).idx    := execPtr
    comp(0).nextPc := csr.io.mretPc
    mretExec       := true.B
    execAdvance    := 1.U
  }
  when(sysNopNow) {
    comp(0).valid  := true.B
    comp(0).idx    := execPtr
    comp(0).nextPc := e0.pc + e0.len
    execAdvance    := 1.U
  }

  csr.io.write.valid     := csrWriteValid && !trapValid
  csr.io.write.bits.addr := e0.info.csrAddr
  csr.io.write.bits.data := csrWriteData
  csr.io.mret            := mretExec && !trapValid
  csr.io.irq.software    := io.interrupts.software
  csr.io.irq.timer       := io.interrupts.timer
  csr.io.irq.external    := io.interrupts.external

  // Memory request / response interface.
  val loadReqAddr = Cat(loadAddr(31, 2), 0.U(2.W))
  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := false.B
  io.dmem.req.bits.addr  := 0.U
  io.dmem.req.bits.wdata := 0.U
  io.dmem.req.bits.wstrb := 0.U
  io.dmem.resp.ready     := false.B

  when(memState === memLoadReq) {
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := false.B
    io.dmem.req.bits.addr  := Cat(memEffAddr(31, 2), 0.U(2.W))
  }.elsewhen(memState === memLoadRsp) {
    io.dmem.resp.ready := true.B
  }.elsewhen(memState === memStoReq) {
    val st = rob(memIdx)
    io.dmem.req.valid      := true.B
    io.dmem.req.bits.write := true.B
    io.dmem.req.bits.addr  := st.stAddr
    io.dmem.req.bits.wdata := st.stData
    io.dmem.req.bits.wstrb := st.stStrb
  }.elsewhen(memState === memStoRsp) {
    io.dmem.resp.ready := true.B
  }

  // --- commit and trap combinational logic ---
  val headEntry   = rob(head)
  val headValid   = headEntry.valid
  val headExc     = headValid && headEntry.exc
  val memDataIdle = memState === memIdle
  val mduDataIdle = mduState === mduIdle

  val storeFaultTrap =
    memState === memStoRsp && io.dmem.resp.valid && io.dmem.resp.bits.fault &&
      !headExc
  val irqTake =
    csr.io.irqValid && count === 0.U && memDataIdle && mduDataIdle &&
      !headExc && !branchFlush

  when(headExc) {
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := headEntry.cause
    trapTval      := headEntry.tval
    trapEpc       := headEntry.pc
    trapInst      := headEntry.raw
  }.elsewhen(storeFaultTrap) {
    val st = rob(memIdx)
    trapValid     := true.B
    trapInterrupt := false.B
    trapCause     := 7.U
    trapTval      := st.stEffAddr
    trapEpc       := st.pc
    trapInst      := st.raw
  }.elsewhen(irqTake) {
    trapValid     := true.B
    trapInterrupt := true.B
    trapCause     := csr.io.irqCause
    trapTval      := 0.U
    trapEpc       := archPc
    trapInst      := 0.U
  }

  csr.io.trap.valid          := trapValid
  csr.io.trap.bits.interrupt := trapInterrupt
  csr.io.trap.bits.cause     := trapCause
  csr.io.trap.bits.tval      := trapTval
  csr.io.trap.bits.pc        := trapEpc

  val normalCommitBase =
    headValid && headEntry.done && !headEntry.exc &&
      headEntry.info.opClass =/= OpClass.store &&
      memState === memIdle && !trapValid && !branchFlush
  val canCommit0 = normalCommitBase
  val eHead1     = rob(headNext)
  val canCommit1 =
    canCommit0 && count > 1.U && eHead1.valid && eHead1.done && !eHead1.exc &&
      eHead1.info.opClass =/= OpClass.store

  val storeCommitStart =
    headValid && headEntry.done && !headEntry.exc &&
      headEntry.info.opClass === OpClass.store &&
      memState === memIdle && !trapValid && !branchFlush

  val storeRetire =
    memState === memStoRsp && io.dmem.resp.valid && !io.dmem.resp.bits.fault &&
      !trapValid

  val normalCommitCount =
    Cat(0.U(1.W), canCommit0.asUInt) + Cat(0.U(1.W), canCommit1.asUInt)
  val commitCount = normalCommitCount + Cat(0.U(1.W), storeRetire.asUInt)

  csr.io.instRetire := commitCount

  // --- dispatch combinational logic ---
  val f0 = fetchUnit.io.out(0)
  val f1 = fetchUnit.io.out(1)
  decoder0.io.inst := f0.inst
  decoder1.io.inst := f1.inst
  val di0 = decoder0.io.info
  val di1 = decoder1.io.info

  regFile.io.readAddr(0) := di0.rs1
  regFile.io.readAddr(1) := di0.rs2
  regFile.io.readAddr(2) := di1.rs1
  regFile.io.readAddr(3) := di1.rs2

  def resolveSource(use: Bool, addr: UInt, regData: UInt): SourceInfo = {
    val src = Wire(new SourceInfo)
    src.ready := true.B
    src.value := regData
    src.tag   := 0.U
    when(use) {
      val map = rat(addr)
      src.tag := map.id
      when(map.valid) {
        src.ready := false.B
        src.value := 0.U
        when(rob(map.id).done) {
          src.ready := true.B
          src.value := rob(map.id).result
        }.elsewhen(comp(0).valid && !comp(0).exc && comp(0).idx === map.id) {
          src.ready := true.B
          src.value := comp(0).result
        }.elsewhen(comp(1).valid && !comp(1).exc && comp(1).idx === map.id) {
          src.ready := true.B
          src.value := comp(1).result
        }
      }
    }
    src
  }

  val src1_0 = resolveSource(di0.useRs1, di0.rs1, regFile.io.readData(0))
  val src2_0 = resolveSource(di0.useRs2, di0.rs2, regFile.io.readData(1))
  val src1_1 = resolveSource(di1.useRs1, di1.rs1, regFile.io.readData(2))
  val src2_1 = resolveSource(di1.useRs2, di1.rs2, regFile.io.readData(3))

  val out0Valid     = fetchUnit.io.outValid(0)
  val out1Valid     = fetchUnit.io.outValid(1)
  val firstFetchExc = f0.fault || !f0.legal || !di0.legal
  val firstSysTrap  = di0.opClass === OpClass.system &&
    (di0.systemOp === SystemOp.ecall || di0.systemOp === SystemOp.ebreak)
  val firstExc    = out0Valid && (firstFetchExc || firstSysTrap)
  val firstSerial = firstExc || di0.opClass === OpClass.csr ||
    di0.opClass === OpClass.system
  val secondOk = out1Valid && !f1.fault && f1.legal && di1.legal &&
    di1.opClass =/= OpClass.csr && di1.opClass =/= OpClass.system
  val raw01 = di0.writeRd && di0.rd =/= 0.U &&
    ((di1.useRs1 && di1.rs1 === di0.rd) || (di1.useRs2 && di1.rs2 === di0.rd))
  val secondEligible = secondOk && !raw01

  val robSpace     = robDepth.U - count
  val dispatchBase =
    out0Valid && !serializeActive && !trapValid && !branchFlush &&
      !csr.io.irqValid && memState === memIdle && mduState === mduIdle
  val disp1      = dispatchBase && robSpace >= 1.U
  val disp2      = disp1 && !firstSerial && secondEligible && robSpace >= 2.U
  val allocCount = Cat(0.U(1.W), disp1.asUInt) + Cat(0.U(1.W), disp2.asUInt)

  fetchUnit.io.pop              := allocCount
  fetchUnit.io.redirect.valid   := trapValid || branchFlush || mretExec
  fetchUnit.io.redirect.bits.pc := Mux(
    trapValid,
    csr.io.trapPc,
    Mux(branchFlush, branchFlushTarget, csr.io.mretPc),
  )

  val entry0 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry0.valid     := true.B
  entry0.done      := false.B
  entry0.pc        := f0.pc
  entry0.inst      := f0.inst
  entry0.raw       := f0.raw
  entry0.len       := f0.len
  entry0.info      := di0
  entry0.src1Ready := src1_0.ready
  entry0.src2Ready := src2_0.ready
  entry0.src1Val   := src1_0.value
  entry0.src2Val   := src2_0.value
  entry0.src1Tag   := src1_0.tag
  entry0.src2Tag   := src2_0.tag
  entry0.nextPc    := f0.pc + f0.len
  entry0.exc       := firstExc
  entry0.cause     := Mux(
    f0.fault,
    f0.faultCause,
    Mux(
      firstSysTrap,
      Mux(di0.systemOp === SystemOp.ecall, 11.U, 3.U),
      2.U,
    ),
  )
  entry0.tval := Mux(
    f0.fault,
    f0.faultTval,
    Mux(
      firstSysTrap,
      Mux(di0.systemOp === SystemOp.ebreak, f0.pc, 0.U),
      f0.raw,
    ),
  )

  val entry1 = WireDefault(0.U.asTypeOf(new RobEntry))
  entry1.valid     := true.B
  entry1.pc        := f1.pc
  entry1.inst      := f1.inst
  entry1.raw       := f1.raw
  entry1.len       := f1.len
  entry1.info      := di1
  entry1.src1Ready := src1_1.ready
  entry1.src2Ready := src2_1.ready
  entry1.src1Val   := src1_1.value
  entry1.src2Val   := src2_1.value
  entry1.src1Tag   := src1_1.tag
  entry1.src2Tag   := src2_1.tag
  entry1.nextPc    := f1.pc + f1.len

  regFile.io.write(
    0,
  ).valid := canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U
  regFile.io.write(0).bits.addr := headEntry.info.rd
  regFile.io.write(0).bits.data := headEntry.result
  regFile.io.write(
    1,
  ).valid := canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U
  regFile.io.write(1).bits.addr := eHead1.info.rd
  regFile.io.write(1).bits.data := eHead1.result

  // Sim trace output.
  io.sim := 0.U.asTypeOf(new CommitTrace)
  when(trapValid) {
    io.sim.valid     := true.B
    io.sim.pc        := trapEpc
    io.sim.inst      := trapInst
    io.sim.trap      := true.B
    io.sim.interrupt := trapInterrupt
  }.elsewhen(storeRetire) {
    val st = rob(memIdx)
    io.sim.valid     := true.B
    io.sim.pc        := st.pc
    io.sim.inst      := st.inst
    io.sim.store     := true.B
    io.sim.storeAddr := st.stAddr
    io.sim.storeData := st.stData
    io.sim.storeStrb := st.stStrb
  }.otherwise {
    when(canCommit0) {
      io.sim.valid    := true.B
      io.sim.pc       := headEntry.pc
      io.sim.inst     := headEntry.inst
      io.sim.regWrite := headEntry.info.writeRd && headEntry.info.rd =/= 0.U
      io.sim.rd       := headEntry.info.rd
      io.sim.wdata    := headEntry.result
    }
    when(canCommit1) {
      io.sim.valid1    := true.B
      io.sim.pc1       := eHead1.pc
      io.sim.inst1     := eHead1.inst
      io.sim.regWrite1 := eHead1.info.writeRd && eHead1.info.rd =/= 0.U
      io.sim.rd1       := eHead1.info.rd
      io.sim.wdata1    := eHead1.result
    }
  }

  io.state.pc   := archPc
  io.state.regs := regFile.io.regs
  io.state.csrs := csr.io.state
  io.imem <> fetchUnit.io.imem

  // --- ROB RAT rebuild for branch flush ---
  val branchDist = (branchFlushIdx - head)(3, 0)
  val survivors  = Cat(0.U(1.W), branchDist) + 1.U

  val ratFlushed =
    WireDefault(VecInit(Seq.fill(32)(0.U.asTypeOf(new RatEntry))))
  for (r <- 0 until 32) {
    ratFlushed(r).valid := false.B
    ratFlushed(r).id    := 0.U
  }
  for (i <- 0 until robDepth) {
    val idx  = (head + i.U)(3, 0)
    val dist = (idx - head)(3, 0)
    when(i.U < survivors && rob(idx).valid && rob(idx).info.writeRd &&
      rob(idx).info.rd =/= 0.U) {
      ratFlushed(rob(idx).info.rd).valid := true.B
      ratFlushed(rob(idx).info.rd).id    := idx
    }
  }

  // --- ROB entry updates ---
  when(!trapValid) {
    for (k <- 0 until 2) {
      when(comp(k).valid) {
        rob(comp(k).idx).done   := true.B
        rob(comp(k).idx).result := comp(k).result
        rob(comp(k).idx).nextPc := comp(k).nextPc
        when(comp(k).exc) {
          rob(comp(k).idx).exc   := true.B
          rob(comp(k).idx).cause := comp(k).cause
          rob(comp(k).idx).tval  := comp(k).tval
        }
        when(comp(k).store) {
          rob(comp(k).idx).store     := true.B
          rob(comp(k).idx).stAddr    := comp(k).stAddr
          rob(comp(k).idx).stData    := comp(k).stData
          rob(comp(k).idx).stStrb    := comp(k).stStrb
          rob(comp(k).idx).stEffAddr := comp(k).stEff
        }
      }
    }

    for (i <- 0 until robDepth) {
      when(comp(0).valid && !comp(0).exc) {
        when(!rob(i).src1Ready && rob(i).src1Tag === comp(0).idx) {
          rob(i).src1Ready := true.B
          rob(i).src1Val   := comp(0).result
        }
        when(!rob(i).src2Ready && rob(i).src2Tag === comp(0).idx) {
          rob(i).src2Ready := true.B
          rob(i).src2Val   := comp(0).result
        }
      }
      when(comp(1).valid && !comp(1).exc) {
        when(!rob(i).src1Ready && rob(i).src1Tag === comp(1).idx) {
          rob(i).src1Ready := true.B
          rob(i).src1Val   := comp(1).result
        }
        when(!rob(i).src2Ready && rob(i).src2Tag === comp(1).idx) {
          rob(i).src2Ready := true.B
          rob(i).src2Val   := comp(1).result
        }
      }
    }

    when(disp1) {
      rob(tail) := entry0
    }
    when(disp2) {
      rob(tailNext) := entry1
    }

    when(branchFlush) {
      for (i <- 0 until robDepth) {
        val dist = (i.U(4.W) - head)(3, 0)
        when(rob(i).valid && dist > branchDist) {
          rob(i).valid := false.B
        }
      }
    }.otherwise {
      when(canCommit0) {
        rob(head).valid := false.B
      }
      when(canCommit1) {
        rob(headNext).valid := false.B
      }
      when(storeRetire) {
        rob(memIdx).valid := false.B
      }
    }
  }

  // --- RAT updates ---
  when(trapValid) {
    for (r <- 0 until 32) {
      rat(r).valid := false.B
    }
  }.elsewhen(branchFlush) {
    rat := ratFlushed
  }.otherwise {
    when(canCommit0 && headEntry.info.writeRd && headEntry.info.rd =/= 0.U &&
      rat(headEntry.info.rd).valid && rat(headEntry.info.rd).id === head) {
      rat(headEntry.info.rd).valid := false.B
    }
    when(canCommit1 && eHead1.info.writeRd && eHead1.info.rd =/= 0.U &&
      rat(eHead1.info.rd).valid && rat(eHead1.info.rd).id === headNext) {
      rat(eHead1.info.rd).valid := false.B
    }
    when(disp1 && di0.writeRd && di0.rd =/= 0.U) {
      rat(di0.rd).valid := true.B
      rat(di0.rd).id    := tail
    }
    when(disp2 && di1.writeRd && di1.rd =/= 0.U) {
      rat(di1.rd).valid := true.B
      rat(di1.rd).id    := tailNext
    }
  }

  // --- pointers, state, and memories ---
  when(trapValid) {
    head            := 0.U
    tail            := 0.U
    execPtr         := 0.U
    count           := 0.U
    archPc          := csr.io.trapPc
    serializeActive := false.B
    storeBarrier    := false.B
    memState        := memIdle
    mduState        := mduIdle
    for (i <- 0 until robDepth) {
      rob(i).valid := false.B
    }
  }.elsewhen(branchFlush) {
    val newTail = (branchFlushIdx + 1.U)(3, 0)
    tail            := newTail
    execPtr         := newTail
    count           := survivors
    serializeActive := false.B
  }.otherwise {
    head    := (head + commitCount)(3, 0)
    tail    := (tail + allocCount)(3, 0)
    count   := (count - commitCount + allocCount)(4, 0)
    execPtr := (execPtr + execAdvance)(3, 0)

    when(disp1 && firstSerial) {
      serializeActive := true.B
      serializeId     := tail
    }
    when((canCommit0 && head === serializeId) ||
      (canCommit1 && headNext === serializeId)) {
      serializeActive := false.B
    }

    when(storeExecStart) {
      storeBarrier    := true.B
      storeBarrierIdx := execPtr
    }
    when(storeRetire) {
      storeBarrier := false.B
    }

    when((canCommit0 && headEntry.nextPc =/= 0.U) ||
      (canCommit1 && eHead1.nextPc =/= 0.U)) {
      when(canCommit1) {
        archPc := eHead1.nextPc
      }.otherwise {
        archPc := headEntry.nextPc
      }
    }
    when(storeRetire) {
      archPc := rob(memIdx).nextPc
    }

    // Memory bus state machine.
    when(memState === memIdle) {
      when(loadStart) {
        memState   := memLoadReq
        memIdx     := execPtr
        memEffAddr := loadAddr
      }.elsewhen(storeCommitStart) {
        memState := memStoReq
        memIdx   := head
      }
    }.elsewhen(memState === memLoadReq) {
      when(io.dmem.req.ready) {
        memState := memLoadRsp
      }
    }.elsewhen(memState === memLoadRsp) {
      when(io.dmem.resp.valid) {
        memState := memIdle
      }
    }.elsewhen(memState === memStoReq) {
      when(io.dmem.req.ready) {
        memState := memStoRsp
      }
    }.elsewhen(memState === memStoRsp) {
      when(io.dmem.resp.valid) {
        memState := memIdle
      }
    }

    // MDU state machine.
    when(mduState === mduIdle) {
      when(mduStart) {
        mduState := mduReq
      }
    }.elsewhen(mduState === mduReq) {
      when(mdu.io.req.ready) {
        mduState := mduRsp
      }
    }.elsewhen(mduState === mduRsp) {
      when(mdu.io.resp.valid) {
        mduState := mduIdle
      }
    }
  }

}
