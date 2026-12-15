package hamshot

import chisel3._
import chisel3.util._
import hamshot.core.Alu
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
        memResp, memWb, mduReq, mduWait, trap, halted = Value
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

  val regFile = Module(new RegFile)
  val decoder = Module(new Decoder)
  val alu     = Module(new Alu)
  val mdu     = Module(new Mdu)
  val rvc     = Module(new RvcExpander)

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
      trapNow := !memAligned
    }
    is(OpClass.store) {
      memWrite := true.B
      trapNow  := !memAligned
    }
    is(OpClass.alu) {
      rfWrite := true.B
      result  := alu.io.result
    }
    is(OpClass.system) {
      when(dec.systemOp === SystemOp.ecall || dec.systemOp === SystemOp.ebreak) {
        trapNow := true.B
      }
    }
    is(OpClass.csr) {
      trapNow := true.B
    }
    is(OpClass.mdu) {} // started in the mduReq state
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
    io.imem.req.valid     := true.B
    io.imem.req.bits.addr := wordAddr
    when(io.imem.req.ready) {
      state := fetchResp
    }
  }
  when(state === fetchResp) {
    io.imem.resp.ready := true.B
    when(io.imem.resp.valid) {
      fetchWordReg := io.imem.resp.bits.inst
      instLegalReg := true.B
      when(io.imem.resp.bits.fault) {
        instReg    := 0.U
        rawInstReg := 0.U
        state      := trap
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
      instReg      := raw
      instLegalReg := true.B
      instLenReg   := 4.U
      rawInstReg   := raw
      isCompressed := false.B
      state        := Mux(io.imem.resp.bits.fault, trap, execute)
    }
  }

  when(state === execute) {
    when(!instLegalReg || !dec.legal || trapNow) {
      state := trap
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
      io.sim.valid    := true.B
      io.sim.pc       := pc
      io.sim.inst     := instReg
      io.sim.regWrite := rfWrite && (dec.rd =/= 0.U)
      io.sim.rd       := dec.rd
      io.sim.wdata    := result
      rfWriteValid    := rfWrite && (dec.rd =/= 0.U)
      rfWriteAddr     := dec.rd
      rfWriteData     := result
      pc              := nextPc
      state           := fetchReq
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
      state := trap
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
      io.sim.valid    := true.B
      io.sim.pc       := pc
      io.sim.inst     := instReg
      io.sim.regWrite := !memWriteReg && (dec.rd =/= 0.U)
      io.sim.rd       := dec.rd
      io.sim.wdata    := loaded
      rfWriteValid    := !memWriteReg && (dec.rd =/= 0.U)
      rfWriteAddr     := dec.rd
      rfWriteData     := loaded
      pc              := pcNextReg
      state           := fetchReq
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
      io.sim.valid    := true.B
      io.sim.pc       := pc
      io.sim.inst     := instReg
      io.sim.regWrite := dec.rd =/= 0.U
      io.sim.rd       := dec.rd
      io.sim.wdata    := mdu.io.resp.bits.result
      rfWriteValid    := dec.rd =/= 0.U
      rfWriteAddr     := dec.rd
      rfWriteData     := mdu.io.resp.bits.result
      pc              := pc + instLenReg
      state           := fetchReq
    }
  }

  when(state === trap) {
    io.sim.valid := true.B
    io.sim.trap  := true.B
    io.sim.pc    := pc
    io.sim.inst  := instReg
    state        := halted
  }
}
