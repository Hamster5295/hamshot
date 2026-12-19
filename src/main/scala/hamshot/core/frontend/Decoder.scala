package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.isa._

class DecoderIO(implicit p: HamshotParameter) extends Bundle {
  val inst = Input(UInt(32.W))
  val info = Output(new DecodeInfo)
}

/** Combinational instruction decoder; `info` is valid in the same cycle as `inst`. */
class Decoder(implicit p: HamshotParameter) extends Module {
  val io = IO(new DecoderIO)

  val inst   = io.inst
  val opcode = inst(6, 0)
  val rd     = inst(11, 7)
  val funct3 = inst(14, 12)
  val rs1    = inst(19, 15)
  val rs2    = inst(24, 20)
  val funct7 = inst(31, 25)

  val immI = Cat(Fill(20, inst(31)), inst(31, 20))
  val immS = Cat(Fill(20, inst(31)), inst(31, 25), inst(11, 7))
  val immB = Cat(
    Fill(19, inst(31)),
    inst(31),
    inst(7),
    inst(30, 25),
    inst(11, 8),
    0.U(1.W),
  )
  val immU = Cat(inst(31, 12), 0.U(12.W))
  val immJ = Cat(
    Fill(11, inst(31)),
    inst(31),
    inst(19, 12),
    inst(20),
    inst(30, 21),
    0.U(1.W),
  )

  val info = WireDefault(0.U.asTypeOf(new DecodeInfo))
  info.rd     := rd
  info.rs1    := rs1
  info.rs2    := rs2
  info.funct3 := funct3
  info.legal  := false.B

  def setAlu(op: AluOp.Type): Unit = {
    info.opClass := OpClass.alu
    info.aluOp   := op
  }

  val rmLegal = funct3 =/= 5.U && funct3 =/= 6.U

  def fpRegs(use1: Boolean, use2: Boolean, use3: Boolean = false): Unit = {
    info.opClass  := OpClass.fp
    info.useFpRs1 := use1.B
    info.useFpRs2 := use2.B
    info.useFpRs3 := use3.B
  }

  switch(opcode) {
    is("b0110111".U) { // LUI
      info.legal   := true.B
      info.opClass := OpClass.lui
      info.imm     := immU
      info.writeRd := true.B
    }
    is("b0010111".U) { // AUIPC
      info.legal   := true.B
      info.opClass := OpClass.auipc
      info.imm     := immU
      info.writeRd := true.B
    }
    is("b1101111".U) { // JAL
      info.legal   := true.B
      info.opClass := OpClass.jal
      info.imm     := immJ
      info.writeRd := true.B
    }
    is("b1100111".U) { // JALR
      when(funct3 === "b000".U) {
        info.legal   := true.B
        info.opClass := OpClass.jalr
        info.imm     := immI
        info.useRs1  := true.B
        info.writeRd := true.B
      }
    }
    is("b1100011".U) { // BRANCH
      info.imm     := immB
      info.opClass := OpClass.branch
      info.useRs1  := true.B
      info.useRs2  := true.B
      info.legal   := true.B
      when(funct3 === "b010".U || funct3 === "b011".U) {
        info.legal := false.B
      }
    }
    is("b0000011".U) { // LOAD
      info.imm     := immI
      info.opClass := OpClass.load
      info.useRs1  := true.B
      info.writeRd := true.B
      info.legal   := true.B
      when(funct3 === "b011".U || funct3 === "b110".U || funct3 === "b111".U) {
        info.legal := false.B
      }
    }
    is("b0100011".U) { // STORE
      info.imm     := immS
      info.opClass := OpClass.store
      info.useRs1  := true.B
      info.useRs2  := true.B
      info.legal   := true.B
      when(funct3 === "b011".U || funct3 === "b100".U || funct3 === "b101".U ||
        funct3 === "b110".U || funct3 === "b111".U) {
        info.legal := false.B
      }
    }
    is("b0101111".U) { // AMO / LR / SC (.W only)
      val funct5 = inst(31, 27)
      when(funct3 === "b010".U) {
        info.opClass := OpClass.atomic
        info.useRs1  := true.B
        info.writeRd := true.B
        switch(funct5) {
          is("b00010".U) { // LR.W
            when(rs2 === 0.U) {
              info.atomicOp := AtomicOp.lr
              info.legal    := true.B
            }
          }
          is("b00011".U) { // SC.W
            info.atomicOp := AtomicOp.sc
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b00001".U) { // AMOSWAP.W
            info.atomicOp := AtomicOp.swap
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b00000".U) { // AMOADD.W
            info.atomicOp := AtomicOp.add
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b00100".U) { // AMOXOR.W
            info.atomicOp := AtomicOp.xor
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b01100".U) { // AMOAND.W
            info.atomicOp := AtomicOp.bitAnd
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b01000".U) { // AMOOR.W
            info.atomicOp := AtomicOp.bitOr
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b10000".U) { // AMOMIN.W
            info.atomicOp := AtomicOp.min
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b10100".U) { // AMOMAX.W
            info.atomicOp := AtomicOp.max
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b11000".U) { // AMOMINU.W
            info.atomicOp := AtomicOp.minu
            info.useRs2   := true.B
            info.legal    := true.B
          }
          is("b11100".U) { // AMOMAXU.W
            info.atomicOp := AtomicOp.maxu
            info.useRs2   := true.B
            info.legal    := true.B
          }
        }
      }
    }
    is("b0010011".U) { // OP-IMM
      info.opClass := OpClass.alu
      info.imm     := immI
      info.useRs1  := true.B
      info.useImm  := true.B
      info.writeRd := true.B
      info.legal   := true.B
      switch(funct3) {
        is("b000".U)(setAlu(AluOp.add))
        is("b010".U)(setAlu(AluOp.slt))
        is("b011".U)(setAlu(AluOp.sltu))
        is("b100".U)(setAlu(AluOp.xor))
        is("b110".U)(setAlu(AluOp.or))
        is("b111".U)(setAlu(AluOp.and))
        is("b001".U) {
          setAlu(AluOp.sll)
          info.legal := funct7 === 0.U
        }
        is("b101".U) {
          info.legal := (funct7 === 0.U) || (funct7 === "b0100000".U)
          info.aluOp := Mux(
            funct7 === "b0100000".U,
            AluOp.sra,
            AluOp.srl,
          )
        }
      }
    }
    is("b0110011".U) { // OP
      info.useRs1  := true.B
      info.useRs2  := true.B
      info.writeRd := true.B
      when(funct7 === 1.U) {
        info.legal   := true.B
        info.opClass := OpClass.mdu
      }.otherwise {
        info.opClass := OpClass.alu
        info.legal   := true.B
        switch(funct3) {
          is("b000".U) {
            info.legal := (funct7 === 0.U) || (funct7 === "b0100000".U)
            info.aluOp := Mux(
              funct7 === "b0100000".U,
              AluOp.sub,
              AluOp.add,
            )
          }
          is("b001".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.sll
          }
          is("b010".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.slt
          }
          is("b011".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.sltu
          }
          is("b100".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.xor
          }
          is("b101".U) {
            info.legal := (funct7 === 0.U) || (funct7 === "b0100000".U)
            info.aluOp := Mux(
              funct7 === "b0100000".U,
              AluOp.sra,
              AluOp.srl,
            )
          }
          is("b110".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.or
          }
          is("b111".U) {
            info.legal := funct7 === 0.U
            info.aluOp := AluOp.and
          }
        }
      }
    }
    is("b0000111".U) { // LOAD-FP
      when(p.ExtF.B && funct3 === "b010".U) {
        info.legal     := true.B
        info.opClass   := OpClass.load
        info.imm       := immI
        info.useRs1    := true.B
        info.writeFpRd := true.B
      }
    }
    is("b0100111".U) { // STORE-FP
      when(p.ExtF.B && funct3 === "b010".U) {
        info.legal    := true.B
        info.opClass  := OpClass.store
        info.imm      := immS
        info.useRs1   := true.B
        info.useFpRs2 := true.B
      }
    }
    is("b1010011".U) { // OP-FP
      when(p.ExtF.B) {
        switch(funct7) {
          is("b0000000".U) { // FADD.S
            fpRegs(true, true)
            info.fpOp      := FpOp.add
            info.rm        := funct3
            info.rmUsed    := true.B
            info.writeFpRd := true.B
            info.legal     := rmLegal
          }
          is("b0000100".U) { // FSUB.S
            fpRegs(true, true)
            info.fpOp      := FpOp.sub
            info.rm        := funct3
            info.rmUsed    := true.B
            info.writeFpRd := true.B
            info.legal     := rmLegal
          }
          is("b0001000".U) { // FMUL.S
            fpRegs(true, true)
            info.fpOp      := FpOp.mul
            info.rm        := funct3
            info.rmUsed    := true.B
            info.writeFpRd := true.B
            info.legal     := rmLegal
          }
          is("b0001100".U) { // FDIV.S
            fpRegs(true, true)
            info.fpOp      := FpOp.div
            info.rm        := funct3
            info.rmUsed    := true.B
            info.writeFpRd := true.B
            info.legal     := rmLegal
          }
          is("b0101100".U) { // FSQRT.S
            when(rs2 === 0.U) {
              fpRegs(true, false)
              info.fpOp      := FpOp.sqrt
              info.rm        := funct3
              info.rmUsed    := true.B
              info.writeFpRd := true.B
              info.legal     := rmLegal
            }
          }
          is("b0010000".U) { // FSGNJ/N/X.S
            fpRegs(true, true)
            info.writeFpRd := true.B
            switch(funct3) {
              is("b000".U) {
                info.fpOp  := FpOp.sgnj
                info.legal := true.B
              }
              is("b001".U) {
                info.fpOp  := FpOp.sgnjn
                info.legal := true.B
              }
              is("b010".U) {
                info.fpOp  := FpOp.sgnjx
                info.legal := true.B
              }
            }
          }
          is("b0010100".U) { // FMIN/FMAX.S
            fpRegs(true, true)
            info.writeFpRd := true.B
            switch(funct3) {
              is("b000".U) {
                info.fpOp  := FpOp.min
                info.legal := true.B
              }
              is("b001".U) {
                info.fpOp  := FpOp.max
                info.legal := true.B
              }
            }
          }
          is("b1010000".U) { // FEQ/FLT/FLE.S
            fpRegs(true, true)
            info.writeRd := true.B
            switch(funct3) {
              is("b010".U) {
                info.fpOp  := FpOp.eq
                info.legal := true.B
              }
              is("b001".U) {
                info.fpOp  := FpOp.lt
                info.legal := true.B
              }
              is("b000".U) {
                info.fpOp  := FpOp.le
                info.legal := true.B
              }
            }
          }
          is("b1110000".U) { // FMV.X.W / FCLASS.S
            when(rs2 === 0.U) {
              fpRegs(true, false)
              info.writeRd := true.B
              switch(funct3) {
                is("b000".U) {
                  info.fpOp  := FpOp.fmvXW
                  info.legal := true.B
                }
                is("b001".U) {
                  info.fpOp  := FpOp.fclass
                  info.legal := true.B
                }
              }
            }
          }
          is("b1111000".U) { // FMV.W.X
            when(rs2 === 0.U && funct3 === "b000".U) {
              info.opClass   := OpClass.fp
              info.useRs1    := true.B
              info.fpOp      := FpOp.fmvWX
              info.writeFpRd := true.B
              info.legal     := true.B
            }
          }
          is("b1100000".U) { // FCVT.W[U].S
            when(rs2 === 0.U || rs2 === 1.U) {
              fpRegs(true, false)
              info.rm      := funct3
              info.rmUsed  := true.B
              info.writeRd := true.B
              info.fpOp    := Mux(rs2 === 0.U, FpOp.fcvtW, FpOp.fcvtWU)
              info.legal   := rmLegal
            }
          }
          is("b1101000".U) { // FCVT.S.W[U]
            when(rs2 === 0.U || rs2 === 1.U) {
              info.opClass   := OpClass.fp
              info.useRs1    := true.B
              info.rm        := funct3
              info.rmUsed    := true.B
              info.writeFpRd := true.B
              info.fpOp      := Mux(rs2 === 0.U, FpOp.fcvtSW, FpOp.fcvtSWU)
              info.legal     := rmLegal
            }
          }
        }
      }
    }
    is("b1000011".U) { // FMADD.S
      when(p.ExtF.B && inst(26, 25) === "b00".U) {
        fpRegs(true, true, true)
        info.fpOp      := FpOp.fmadd
        info.rs3       := inst(31, 27)
        info.rm        := funct3
        info.rmUsed    := true.B
        info.writeFpRd := true.B
        info.legal     := rmLegal
      }
    }
    is("b1000111".U) { // FMSUB.S
      when(p.ExtF.B && inst(26, 25) === "b00".U) {
        fpRegs(true, true, true)
        info.fpOp      := FpOp.fmsub
        info.rs3       := inst(31, 27)
        info.rm        := funct3
        info.rmUsed    := true.B
        info.writeFpRd := true.B
        info.legal     := rmLegal
      }
    }
    is("b1001011".U) { // FNMSUB.S
      when(p.ExtF.B && inst(26, 25) === "b00".U) {
        fpRegs(true, true, true)
        info.fpOp      := FpOp.fnmsub
        info.rs3       := inst(31, 27)
        info.rm        := funct3
        info.rmUsed    := true.B
        info.writeFpRd := true.B
        info.legal     := rmLegal
      }
    }
    is("b1001111".U) { // FNMADD.S
      when(p.ExtF.B && inst(26, 25) === "b00".U) {
        fpRegs(true, true, true)
        info.fpOp      := FpOp.fnmadd
        info.rs3       := inst(31, 27)
        info.rm        := funct3
        info.rmUsed    := true.B
        info.writeFpRd := true.B
        info.legal     := rmLegal
      }
    }
    is("b0001111".U) { // FENCE / FENCE.I
      when(funct3 === 0.U) {
        info.legal    := true.B
        info.opClass  := OpClass.system
        info.systemOp := SystemOp.fence
      }.elsewhen(funct3 === 1.U) {
        info.legal    := true.B
        info.opClass  := OpClass.system
        info.systemOp := SystemOp.fencei
      }
    }
    is("b1110011".U) { // SYSTEM / CSR
      when(funct3 === 0.U) {
        info.opClass := OpClass.system
        switch(inst) {
          is("h00000073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.ecall
          }
          is("h00100073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.ebreak
          }
          is("h10200073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.sret
          }
          is("h30200073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.mret
          }
          is("h10500073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.wfi
          }
        }
        when(rd === 0.U && funct7 === "b0001001".U) {
          info.legal    := true.B
          info.useRs1   := true.B
          info.useRs2   := true.B
          info.systemOp := SystemOp.sfenceVma
        }
      }.otherwise {
        val csrOp = funct3 =/= "b100".U
        info.opClass := OpClass.csr
        info.legal   := csrOp
        info.writeRd := true.B
        info.useRs1  := (funct3 === "b001".U) || (funct3 === "b010".U) ||
          (funct3 === "b011".U)
      }
    }
  }

  io.info := info
}
