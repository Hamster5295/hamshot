package hamshot.isa

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter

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
  info.rd      := rd
  info.rs1     := rs1
  info.rs2     := rs2
  info.funct3  := funct3
  info.csrAddr := inst(31, 20)
  info.legal   := false.B

  def setAlu(op: AluOp.Type): Unit = {
    info.opClass := OpClass.alu
    info.aluOp   := op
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
          is("h30200073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.mret
          }
          is("h10500073".U) {
            info.legal    := true.B
            info.systemOp := SystemOp.wfi
          }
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
