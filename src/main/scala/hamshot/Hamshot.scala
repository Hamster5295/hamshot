package hamshot

import chisel3._
import chisel3.util._

class Hamshot(implicit p: HamshotParameter) extends Module {
  val io = IO(new HamshotIO)

  object State extends ChiselEnum {
    val fetchReq, fetchResp, execute, memReq, memResp, memWb, trap,
        halted = Value
  }

  import State._

  val state   = RegInit(fetchReq)
  val pc      = RegInit(p.resetVector.U(p.addrWidth.W))
  val instReg = RegInit(0.U(32.W))
  val regs    = RegInit(VecInit(Seq.fill(32)(0.U(32.W))))

  val memWriteReg = RegInit(false.B)
  val memAddrReg  = RegInit(0.U(32.W))
  val memWdataReg = RegInit(0.U(32.W))
  val memStrbReg  = RegInit(0.U(4.W))
  val memAddrLow  = RegInit(0.U(2.W))
  val memRdataReg = RegInit(0.U(32.W))
  val memFaultReg = RegInit(false.B)
  val pcNextReg   = RegInit(0.U(32.W))

  val opcode = instReg(6, 0)
  val rd     = instReg(11, 7)
  val funct3 = instReg(14, 12)
  val rs1    = instReg(19, 15)
  val rs2    = instReg(24, 20)
  val funct7 = instReg(31, 25)

  val rs1Val = regs(rs1)
  val rs2Val = regs(rs2)

  val immI = Cat(Fill(20, instReg(31)), instReg(31, 20))
  val immS = Cat(Fill(20, instReg(31)), instReg(31, 25), instReg(11, 7))
  val immB = Cat(
    Fill(19, instReg(31)),
    instReg(31),
    instReg(7),
    instReg(30, 25),
    instReg(11, 8),
    0.U(1.W),
  )
  val immU = Cat(instReg(31, 12), 0.U(12.W))
  val immJ = Cat(
    Fill(11, instReg(31)),
    instReg(31),
    instReg(19, 12),
    instReg(20),
    instReg(30, 21),
    0.U(1.W),
  )

  val ctrl = WireDefault(0.U.asTypeOf(new DecodeResult))
  ctrl.rd     := rd
  ctrl.valid  := false.B
  ctrl.nextPc := pc + 4.U

  def sext8(value:  UInt): UInt = Cat(Fill(24, value(7)), value(7, 0))
  def sext16(value: UInt): UInt = Cat(Fill(16, value(15)), value(15, 0))

  switch(opcode) {
    is("b0110111".U) { // LUI
      ctrl.valid    := true.B
      ctrl.regWrite := true.B
      ctrl.result   := immU
    }
    is("b0010111".U) { // AUIPC
      ctrl.valid    := true.B
      ctrl.regWrite := true.B
      ctrl.result   := pc + immU
    }
    is("b1101111".U) { // JAL
      ctrl.valid    := true.B
      ctrl.regWrite := true.B
      ctrl.result   := pc + 4.U
      ctrl.nextPc   := pc + immJ
    }
    is("b1100111".U) { // JALR
      when(funct3 === "b000".U) {
        ctrl.valid    := true.B
        ctrl.regWrite := true.B
        ctrl.result   := pc + 4.U
        ctrl.nextPc   := (rs1Val + immI) & "hfffffffe".U
      }
    }
    is("b1100011".U) { // BRANCH
      val take  = WireDefault(false.B)
      val legal = WireDefault(true.B)
      switch(funct3) {
        is("b000".U)(take := rs1Val === rs2Val)
        is("b001".U)(take := rs1Val =/= rs2Val)
        is("b100".U)(take := rs1Val.asSInt < rs2Val.asSInt)
        is("b101".U)(take := rs1Val.asSInt >= rs2Val.asSInt)
        is("b110".U)(take := rs1Val < rs2Val)
        is("b111".U)(take := rs1Val >= rs2Val)
        is("b010".U)(legal := false.B)
        is("b011".U)(legal := false.B)
      }
      ctrl.valid  := legal
      ctrl.nextPc := Mux(take, pc + immB, pc + 4.U)
    }
    is("b0000011".U) { // LOAD
      val addr    = rs1Val + immI
      val aligned = WireDefault(true.B)
      val legal   = WireDefault(true.B)
      switch(funct3) {
        is("b000".U) {}
        is("b001".U)(aligned := addr(0) === 0.U)
        is("b010".U)(aligned := addr(1, 0) === 0.U)
        is("b100".U) {}
        is("b101".U)(aligned := addr(0) === 0.U)
        is("b011".U)(legal := false.B)
        is("b110".U)(legal := false.B)
        is("b111".U)(legal := false.B)
      }
      ctrl.valid    := legal
      ctrl.memRead  := legal && aligned
      ctrl.trap     := !legal || !aligned
      ctrl.regWrite := legal && aligned
      ctrl.addr     := addr
      ctrl.nextPc   := pc + 4.U
    }
    is("b0100011".U) { // STORE
      val addr    = rs1Val + immS
      val aligned = WireDefault(true.B)
      val legal   = WireDefault(true.B)
      val strb    = WireDefault("b0001".U(4.W))
      switch(funct3) {
        is("b000".U) {
          aligned := true.B
          strb    := ("b0001".U(4.W) << addr(1, 0))
        }
        is("b001".U) {
          aligned := addr(0) === 0.U
          strb    := ("b0011".U(4.W) << addr(1, 0))
        }
        is("b010".U) {
          aligned := addr(1, 0) === 0.U
          strb    := "b1111".U
        }
        is("b011".U)(legal := false.B)
        is("b100".U)(legal := false.B)
        is("b101".U)(legal := false.B)
        is("b110".U)(legal := false.B)
        is("b111".U)(legal := false.B)
      }
      ctrl.valid     := legal
      ctrl.memWrite  := legal && aligned
      ctrl.trap      := !legal || !aligned
      ctrl.addr      := addr
      ctrl.storeData := rs2Val << Cat(addr(1, 0), 0.U(3.W))
      ctrl.storeStrb := strb
      ctrl.nextPc    := pc + 4.U
    }
    is("b0010011".U) { // OP-IMM
      val shift  = instReg(24, 20)
      val legal  = WireDefault(true.B)
      val result = WireDefault(rs1Val + immI)
      switch(funct3) {
        is("b000".U)(result := rs1Val + immI)
        is("b010".U) {
          result := (rs1Val.asSInt < immI.asSInt).asUInt
        }
        is("b011".U)(result := rs1Val < immI)
        is("b100".U)(result := rs1Val ^ immI)
        is("b110".U)(result := rs1Val | immI)
        is("b111".U)(result := rs1Val & immI)
        is("b001".U) {
          legal  := funct7 === 0.U
          result := rs1Val << shift
        }
        is("b101".U) {
          legal  := (funct7 === 0.U) || (funct7 === "b0100000".U)
          result := Mux(
            funct7 === "b0100000".U,
            (rs1Val.asSInt >> shift).asUInt,
            rs1Val >> shift,
          )
        }
      }
      ctrl.valid    := legal
      ctrl.regWrite := legal
      ctrl.result   := result
      ctrl.nextPc   := pc + 4.U
    }
    is("b0110011".U) { // OP
      val shamt  = rs2Val(4, 0)
      val legal  = WireDefault(true.B)
      val result = WireDefault(0.U(32.W))
      switch(funct3) {
        is("b000".U) {
          legal  := (funct7 === 0.U) || (funct7 === "b0100000".U)
          result := Mux(
            funct7 === "b0100000".U,
            rs1Val - rs2Val,
            rs1Val + rs2Val,
          )
        }
        is("b001".U) {
          legal  := funct7 === 0.U
          result := rs1Val << shamt
        }
        is("b010".U) {
          legal  := funct7 === 0.U
          result := (rs1Val.asSInt < rs2Val.asSInt).asUInt
        }
        is("b011".U) {
          legal  := funct7 === 0.U
          result := rs1Val < rs2Val
        }
        is("b100".U) {
          legal  := funct7 === 0.U
          result := rs1Val ^ rs2Val
        }
        is("b101".U) {
          legal  := (funct7 === 0.U) || (funct7 === "b0100000".U)
          result := Mux(
            funct7 === "b0100000".U,
            (rs1Val.asSInt >> shamt).asUInt,
            rs1Val >> shamt,
          )
        }
        is("b110".U) {
          legal  := funct7 === 0.U
          result := rs1Val | rs2Val
        }
        is("b111".U) {
          legal  := funct7 === 0.U
          result := rs1Val & rs2Val
        }
      }
      ctrl.valid    := legal
      ctrl.regWrite := legal
      ctrl.result   := result
      ctrl.nextPc   := pc + 4.U
    }
    is("b0001111".U) { // FENCE / FENCE.I
      ctrl.valid  := (funct3 === 0.U) || (funct3 === 1.U)
      ctrl.nextPc := pc + 4.U
    }
    is("b1110011".U) { // ECALL / EBREAK
      when(funct3 === 0.U &&
        (instReg === "h00000073".U || instReg === "h00100073".U)) {
        ctrl.valid := true.B
        ctrl.trap  := true.B
      }
    }
  }

  when(!ctrl.valid) {
    ctrl.trap := true.B
  }

  // Default outputs.
  io.imem.req.valid     := false.B
  io.imem.req.bits.addr := pc
  io.imem.resp.ready    := false.B

  io.dmem.req.valid      := false.B
  io.dmem.req.bits.write := memWriteReg
  io.dmem.req.bits.addr  := memAddrReg
  io.dmem.req.bits.wdata := memWdataReg
  io.dmem.req.bits.wstrb := memStrbReg
  io.dmem.resp.ready     := false.B

  io.sim := 0.U.asTypeOf(new CommitTrace)

  // Instruction fetch.
  when(state === fetchReq) {
    io.imem.req.valid := true.B
    when(io.imem.req.ready) {
      state := fetchResp
    }
  }
  when(state === fetchResp) {
    io.imem.resp.ready := true.B
    when(io.imem.resp.valid) {
      instReg := io.imem.resp.bits.inst
      when(io.imem.resp.bits.fault) {
        instReg := 0.U
        state   := trap
      }.otherwise {
        state := execute
      }
    }
  }

  // Decode and execute.
  when(state === execute) {
    when(ctrl.trap) {
      state := trap
    }.elsewhen(ctrl.memRead || ctrl.memWrite) {
      memWriteReg := ctrl.memWrite
      memAddrReg  := Cat(ctrl.addr(31, 2), 0.U(2.W))
      memWdataReg := ctrl.storeData
      memStrbReg  := ctrl.storeStrb
      memAddrLow  := ctrl.addr(1, 0)
      pcNextReg   := ctrl.nextPc
      state       := memReq
    }.otherwise {
      io.sim.valid    := true.B
      io.sim.pc       := pc
      io.sim.inst     := instReg
      io.sim.regWrite := ctrl.regWrite && (ctrl.rd =/= 0.U)
      io.sim.rd       := ctrl.rd
      io.sim.wdata    := ctrl.result
      when(ctrl.regWrite && (ctrl.rd =/= 0.U)) {
        regs(ctrl.rd) := ctrl.result
      }
      pc    := ctrl.nextPc
      state := fetchReq
    }
  }

  when(state === memReq) {
    io.dmem.req.valid := true.B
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
        is("b000".U)(loaded := sext8(shifted(7, 0)))
        is("b001".U)(loaded := sext16(shifted(15, 0)))
        is("b010".U)(loaded := shifted)
        is("b100".U)(loaded := Cat(0.U(24.W), shifted(7, 0)))
        is("b101".U)(loaded := Cat(0.U(16.W), shifted(15, 0)))
      }
      io.sim.valid    := true.B
      io.sim.pc       := pc
      io.sim.inst     := instReg
      io.sim.regWrite := !memWriteReg && (rd =/= 0.U)
      io.sim.rd       := rd
      io.sim.wdata    := loaded
      when(!memWriteReg && (rd =/= 0.U)) {
        regs(rd) := loaded
      }
      pc    := pcNextReg
      state := fetchReq
    }
  }

  when(state === trap) {
    io.sim.valid := true.B
    io.sim.trap  := true.B
    io.sim.pc    := pc
    io.sim.inst  := instReg
    state        := halted
  }

  // Keep x0 hard-wired to zero.
  regs(0) := 0.U
}
