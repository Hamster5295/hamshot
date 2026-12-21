package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.isa._
import hamshot.isa.Insts._

/** Semantic description of one decoded instruction. */
case class InstInfo(
    inst:      BitPat,
    opClass:   OpClass.Type,
    aluOp:     AluOp.Type = AluOp.add,
    systemOp:  SystemOp.Type = SystemOp.none,
    atomicOp:  AtomicOp.Type = AtomicOp.lr,
    fpOp:      FpOp.Type = FpOp.add,
    immFmt:    ImmFormat.Type = ImmFormat.none,
    useRs1:    Boolean = false,
    useRs2:    Boolean = false,
    useImm:    Boolean = false,
    writeRd:   Boolean = false,
    rmUsed:    Boolean = false,
    useFpRs1:  Boolean = false,
    useFpRs2:  Boolean = false,
    useFpRs3:  Boolean = false,
    writeFpRd: Boolean = false,
)

class DecoderIO(implicit p: HamshotParameters[_]) extends Bundle {
  val inst = Input(UInt(32.W))
  val info = Output(new DecodeInfo)
}

/** Combinational instruction decoder; `info` is valid in the same cycle as `inst`. */
class Decoder(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new DecoderIO)

  // Instruction Fields

  val inst   = io.inst
  val opcode = inst(6, 0)
  val rd     = inst(11, 7)
  val funct3 = inst(14, 12)
  val rs1    = inst(19, 15)
  val rs2    = inst(24, 20)
  val funct7 = inst(31, 25)

  // Immediates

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

  // Decode Metadata

  val info = WireDefault(0.U.asTypeOf(new DecodeInfo))
  info.rd     := rd
  info.rs1    := rs1
  info.rs2    := rs2
  info.funct3 := funct3
  info.legal  := false.B

  val rmLegal = funct3 =/= 5.U && funct3 =/= 6.U

  // Instruction Tables

  private val baseInsts = Seq(
    // format: off

    // I
    InstInfo(LUI,       OpClass.lui,    immFmt = ImmFormat.u, writeRd = true),
    InstInfo(AUIPC,     OpClass.auipc,  immFmt = ImmFormat.u, writeRd = true),
    InstInfo(JAL,       OpClass.jal,    immFmt = ImmFormat.j, writeRd = true),
    InstInfo(JALR,      OpClass.jalr,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(BEQ,       OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(BNE,       OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(BLT,       OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(BGE,       OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(BLTU,      OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(BGEU,      OpClass.branch, immFmt = ImmFormat.b, useRs1 = true, useRs2 = true),
    InstInfo(LB,        OpClass.load,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(LH,        OpClass.load,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(LW,        OpClass.load,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(LBU,       OpClass.load,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(LHU,       OpClass.load,   immFmt = ImmFormat.i, useRs1 = true, writeRd = true),
    InstInfo(SB,        OpClass.store,  immFmt = ImmFormat.s, useRs1 = true, useRs2 = true),
    InstInfo(SH,        OpClass.store,  immFmt = ImmFormat.s, useRs1 = true, useRs2 = true),
    InstInfo(SW,        OpClass.store,  immFmt = ImmFormat.s, useRs1 = true, useRs2 = true),
    InstInfo(ADDI,      OpClass.alu,    aluOp = AluOp.add, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(SLTI,      OpClass.alu,    aluOp = AluOp.slt, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(SLTIU,     OpClass.alu,    aluOp = AluOp.sltu, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(XORI,      OpClass.alu,    aluOp = AluOp.xor, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(ORI,       OpClass.alu,    aluOp = AluOp.or, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(ANDI,      OpClass.alu,    aluOp = AluOp.and, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(SLLI,      OpClass.alu,    aluOp = AluOp.sll, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(SRLI,      OpClass.alu,    aluOp = AluOp.srl, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(SRAI,      OpClass.alu,    aluOp = AluOp.sra, immFmt = ImmFormat.i, useRs1 = true, useImm = true, writeRd = true),
    InstInfo(ADD,       OpClass.alu,    aluOp = AluOp.add, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SUB,       OpClass.alu,    aluOp = AluOp.sub, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SLL,       OpClass.alu,    aluOp = AluOp.sll, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SLT,       OpClass.alu,    aluOp = AluOp.slt, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SLTU,      OpClass.alu,    aluOp = AluOp.sltu, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(XOR,       OpClass.alu,    aluOp = AluOp.xor, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SRL,       OpClass.alu,    aluOp = AluOp.srl, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(SRA,       OpClass.alu,    aluOp = AluOp.sra, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(OR,        OpClass.alu,    aluOp = AluOp.or, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AND,       OpClass.alu,    aluOp = AluOp.and, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(FENCE,     OpClass.system, systemOp = SystemOp.fence),
    InstInfo(FENCEI,    OpClass.system, systemOp = SystemOp.fencei),
    InstInfo(ECALL,     OpClass.system, systemOp = SystemOp.ecall),
    InstInfo(EBREAK,    OpClass.system, systemOp = SystemOp.ebreak),
    InstInfo(MRET,      OpClass.system, systemOp = SystemOp.mret),
    InstInfo(SRET,      OpClass.system, systemOp = SystemOp.sret),
    InstInfo(WFI,       OpClass.system, systemOp = SystemOp.wfi),
    InstInfo(SFENCEVMA, OpClass.system, systemOp = SystemOp.sfenceVma, useRs1 = true, useRs2 = true),
    // M
    InstInfo(MUL,       OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(MULH,      OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(MULHSU,    OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(MULHU,     OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(DIV,       OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(DIVU,      OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(REM,       OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(REMU,      OpClass.mdu,    useRs1 = true, useRs2 = true, writeRd = true),
    // Zicsr
    InstInfo(CSRRW,     OpClass.csr,    useRs1 = true, writeRd = true),
    InstInfo(CSRRS,     OpClass.csr,    useRs1 = true, writeRd = true),
    InstInfo(CSRRC,     OpClass.csr,    useRs1 = true, writeRd = true),
    InstInfo(CSRRWI,    OpClass.csr,    writeRd = true),
    InstInfo(CSRRSI,    OpClass.csr,    writeRd = true),
    InstInfo(CSRRCI,    OpClass.csr,    writeRd = true),
    // A
    InstInfo(LR,        OpClass.atomic, atomicOp = AtomicOp.lr, useRs1 = true, writeRd = true),
    InstInfo(SC,        OpClass.atomic, atomicOp = AtomicOp.sc, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOSWAP,   OpClass.atomic, atomicOp = AtomicOp.swap, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOADD,    OpClass.atomic, atomicOp = AtomicOp.add, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOXOR,    OpClass.atomic, atomicOp = AtomicOp.xor, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOAND,    OpClass.atomic, atomicOp = AtomicOp.bitAnd, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOOR,     OpClass.atomic, atomicOp = AtomicOp.bitOr, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOMIN,    OpClass.atomic, atomicOp = AtomicOp.min, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOMAX,    OpClass.atomic, atomicOp = AtomicOp.max, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOMINU,   OpClass.atomic, atomicOp = AtomicOp.minu, useRs1 = true, useRs2 = true, writeRd = true),
    InstInfo(AMOMAXU,   OpClass.atomic, atomicOp = AtomicOp.maxu, useRs1 = true, useRs2 = true, writeRd = true),

    // format: on
  )

  private val fpInsts = Seq(
    // format: off

    InstInfo(LOADFP,  OpClass.load,  immFmt = ImmFormat.i, useRs1 = true, writeFpRd = true),
    InstInfo(STOREFP, OpClass.store, immFmt = ImmFormat.s, useRs1 = true, useFpRs2 = true),
    InstInfo(FADD,    OpClass.fp,    fpOp = FpOp.add, rmUsed = true, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FSUB,    OpClass.fp,    fpOp = FpOp.sub, rmUsed = true, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FMUL,    OpClass.fp,    fpOp = FpOp.mul, rmUsed = true, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FDIV,    OpClass.fp,    fpOp = FpOp.div, rmUsed = true, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FSQRT,   OpClass.fp,    fpOp = FpOp.sqrt, rmUsed = true, useFpRs1 = true, writeFpRd = true),
    InstInfo(FSGNJ,   OpClass.fp,    fpOp = FpOp.sgnj, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FSGNJN,  OpClass.fp,    fpOp = FpOp.sgnjn, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FSGNJX,  OpClass.fp,    fpOp = FpOp.sgnjx, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FMIN,    OpClass.fp,    fpOp = FpOp.min, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FMAX,    OpClass.fp,    fpOp = FpOp.max, useFpRs1 = true, useFpRs2 = true, writeFpRd = true),
    InstInfo(FEQ,     OpClass.fp,    fpOp = FpOp.eq, useFpRs1 = true, useFpRs2 = true, writeRd = true),
    InstInfo(FLT,     OpClass.fp,    fpOp = FpOp.lt, useFpRs1 = true, useFpRs2 = true, writeRd = true),
    InstInfo(FLE,     OpClass.fp,    fpOp = FpOp.le, useFpRs1 = true, useFpRs2 = true, writeRd = true),
    InstInfo(FMVXW,   OpClass.fp,    fpOp = FpOp.fmvXW, useFpRs1 = true, writeRd = true),
    InstInfo(FCLASS,  OpClass.fp,    fpOp = FpOp.fclass, useFpRs1 = true, writeRd = true),
    InstInfo(FMVWX,   OpClass.fp,    fpOp = FpOp.fmvWX, useRs1 = true, writeFpRd = true),
    InstInfo(FCVTW,   OpClass.fp,    fpOp = FpOp.fcvtW, rmUsed = true, useFpRs1 = true, writeRd = true),
    InstInfo(FCVTWU,  OpClass.fp,    fpOp = FpOp.fcvtWU, rmUsed = true, useFpRs1 = true, writeRd = true),
    InstInfo(FCVTSW,  OpClass.fp,    fpOp = FpOp.fcvtSW, rmUsed = true, useRs1 = true, writeFpRd = true),
    InstInfo(FCVTSWU, OpClass.fp,    fpOp = FpOp.fcvtSWU, rmUsed = true, useRs1 = true, writeFpRd = true),
    InstInfo(FMADD,   OpClass.fp,    fpOp = FpOp.fmadd, rmUsed = true, useFpRs1 = true, useFpRs2 = true, useFpRs3 = true, writeFpRd = true),
    InstInfo(FMSUB,   OpClass.fp,    fpOp = FpOp.fmsub, rmUsed = true, useFpRs1 = true, useFpRs2 = true, useFpRs3 = true, writeFpRd = true),
    InstInfo(FNMSUB,  OpClass.fp,    fpOp = FpOp.fnmsub, rmUsed = true, useFpRs1 = true, useFpRs2 = true, useFpRs3 = true, writeFpRd = true),
    InstInfo(FNMADD,  OpClass.fp,    fpOp = FpOp.fnmadd, rmUsed = true, useFpRs1 = true, useFpRs2 = true, useFpRs3 = true, writeFpRd = true),

    // format: on
  )

  private val allInsts      = baseInsts ++ fpInsts
  private val instByPattern =
    allInsts.map(i => i.inst.rawString -> i).toMap

  // Decode Helpers

  private def infoOf(bp: BitPat): InstInfo =
    instByPattern(bp.rawString)

  private def immFor(fmt: ImmFormat.Type): UInt = {
    val v = fmt.asUInt.litValue
    if (v == ImmFormat.i.asUInt.litValue) immI
    else if (v == ImmFormat.s.asUInt.litValue) immS
    else if (v == ImmFormat.b.asUInt.litValue) immB
    else if (v == ImmFormat.u.asUInt.litValue) immU
    else if (v == ImmFormat.j.asUInt.litValue) immJ
    else 0.U(p.XLEN.W)
  }

  private def emit(infoRow: InstInfo, legalCond: Bool = true.B): Unit = {
    info.legal     := (if (infoRow.rmUsed) legalCond && rmLegal else legalCond)
    info.opClass   := infoRow.opClass
    info.aluOp     := infoRow.aluOp
    info.systemOp  := infoRow.systemOp
    info.imm       := immFor(infoRow.immFmt)
    info.useRs1    := infoRow.useRs1.B
    info.useRs2    := infoRow.useRs2.B
    info.useImm    := infoRow.useImm.B
    info.writeRd   := infoRow.writeRd.B
    info.atomicOp  := infoRow.atomicOp
    info.fpOp      := infoRow.fpOp
    info.rs3       := (if (infoRow.useFpRs3) inst(31, 27) else 0.U(5.W))
    info.rm        := (if (infoRow.rmUsed) funct3 else 0.U(3.W))
    info.rmUsed    := infoRow.rmUsed.B
    info.useFpRs1  := infoRow.useFpRs1.B
    info.useFpRs2  := infoRow.useFpRs2.B
    info.useFpRs3  := infoRow.useFpRs3.B
    info.writeFpRd := infoRow.writeFpRd.B
  }

  // Opcode Decode

  switch(opcode) {
    is("b0110111".U)(emit(infoOf(LUI)))
    is("b0010111".U)(emit(infoOf(AUIPC)))
    is("b1101111".U)(emit(infoOf(JAL)))
    is("b1100111".U) {
      when(funct3 === "b000".U)(emit(infoOf(JALR)))
    }
    is("b1100011".U) { // BRANCH
      emit(
        infoOf(BEQ),
        legalCond = !(funct3 === "b010".U || funct3 === "b011".U),
      )
    }
    is("b0000011".U) { // LOAD
      emit(
        infoOf(LB),
        legalCond = !(funct3 === "b011".U || funct3 === "b110".U ||
          funct3 === "b111".U),
      )
    }
    is("b0100011".U) { // STORE
      emit(
        infoOf(SB),
        legalCond = !(funct3 === "b011".U || funct3 === "b100".U ||
          funct3 === "b101".U || funct3 === "b110".U ||
          funct3 === "b111".U),
      )
    }
    is("b0101111".U) { // AMO / LR / SC (.W only)
      val funct5 = inst(31, 27)
      when(funct3 === "b010".U) {
        switch(funct5) {
          is("b00010".U) { // LR.W
            when(rs2 === 0.U)(emit(infoOf(LR)))
          }
          is("b00011".U)(emit(infoOf(SC)))
          is("b00001".U)(emit(infoOf(AMOSWAP)))
          is("b00000".U)(emit(infoOf(AMOADD)))
          is("b00100".U)(emit(infoOf(AMOXOR)))
          is("b01100".U)(emit(infoOf(AMOAND)))
          is("b01000".U)(emit(infoOf(AMOOR)))
          is("b10000".U)(emit(infoOf(AMOMIN)))
          is("b10100".U)(emit(infoOf(AMOMAX)))
          is("b11000".U)(emit(infoOf(AMOMINU)))
          is("b11100".U)(emit(infoOf(AMOMAXU)))
        }
      }
    }
    is("b0010011".U) { // OP-IMM
      switch(funct3) {
        is("b000".U)(emit(infoOf(ADDI)))
        is("b010".U)(emit(infoOf(SLTI)))
        is("b011".U)(emit(infoOf(SLTIU)))
        is("b100".U)(emit(infoOf(XORI)))
        is("b110".U)(emit(infoOf(ORI)))
        is("b111".U)(emit(infoOf(ANDI)))
        is("b001".U) {
          emit(infoOf(SLLI), legalCond = funct7 === 0.U)
        }
        is("b101".U) {
          val srl = infoOf(SRLI)
          val sra = infoOf(SRAI)
          emit(
            srl,
            legalCond = (funct7 === 0.U) || (funct7 === "b0100000".U),
          )
          info.aluOp := Mux(funct7 === "b0100000".U, sra.aluOp, srl.aluOp)
        }
      }
    }
    is("b0110011".U) { // OP
      when(funct7 === 1.U) {
        emit(infoOf(MUL))
      }.otherwise {
        switch(funct3) {
          is("b000".U) {
            val add = infoOf(ADD)
            val sub = infoOf(SUB)
            emit(
              add,
              legalCond = (funct7 === 0.U) || (funct7 === "b0100000".U),
            )
            info.aluOp := Mux(funct7 === "b0100000".U, sub.aluOp, add.aluOp)
          }
          is("b001".U)(emit(infoOf(SLL), legalCond = funct7 === 0.U))
          is("b010".U)(emit(infoOf(SLT), legalCond = funct7 === 0.U))
          is("b011".U)(emit(infoOf(SLTU), legalCond = funct7 === 0.U))
          is("b100".U)(emit(infoOf(XOR), legalCond = funct7 === 0.U))
          is("b101".U) {
            val srl = infoOf(SRL)
            val sra = infoOf(SRA)
            emit(
              srl,
              legalCond = (funct7 === 0.U) || (funct7 === "b0100000".U),
            )
            info.aluOp := Mux(funct7 === "b0100000".U, sra.aluOp, srl.aluOp)
          }
          is("b110".U)(emit(infoOf(OR), legalCond = funct7 === 0.U))
          is("b111".U)(emit(infoOf(AND), legalCond = funct7 === 0.U))
        }
      }
    }
    is("b0000111".U) { // LOAD-FP
      when(p.ExtF.B && funct3 === "b010".U)(emit(infoOf(LOADFP)))
    }
    is("b0100111".U) { // STORE-FP
      when(p.ExtF.B && funct3 === "b010".U)(emit(infoOf(STOREFP)))
    }
    is("b1010011".U) { // OP-FP
      when(p.ExtF.B) {
        switch(funct7) {
          is("b0000000".U)(emit(infoOf(FADD)))
          is("b0000100".U)(emit(infoOf(FSUB)))
          is("b0001000".U)(emit(infoOf(FMUL)))
          is("b0001100".U)(emit(infoOf(FDIV)))
          is("b0101100".U) {
            when(rs2 === 0.U)(emit(infoOf(FSQRT)))
          }
          is("b0010000".U) {
            switch(funct3) {
              is("b000".U)(emit(infoOf(FSGNJ)))
              is("b001".U)(emit(infoOf(FSGNJN)))
              is("b010".U)(emit(infoOf(FSGNJX)))
            }
          }
          is("b0010100".U) {
            switch(funct3) {
              is("b000".U)(emit(infoOf(FMIN)))
              is("b001".U)(emit(infoOf(FMAX)))
            }
          }
          is("b1010000".U) {
            switch(funct3) {
              is("b010".U)(emit(infoOf(FEQ)))
              is("b001".U)(emit(infoOf(FLT)))
              is("b000".U)(emit(infoOf(FLE)))
            }
          }
          is("b1110000".U) {
            when(rs2 === 0.U) {
              switch(funct3) {
                is("b000".U)(emit(infoOf(FMVXW)))
                is("b001".U)(emit(infoOf(FCLASS)))
              }
            }
          }
          is("b1111000".U) {
            when(rs2 === 0.U && funct3 === "b000".U) {
              emit(infoOf(FMVWX))
            }
          }
          is("b1100000".U) { // FCVT.W[U].S
            when(rs2 === 0.U || rs2 === 1.U) {
              val w  = infoOf(FCVTW)
              val wu = infoOf(FCVTWU)
              emit(w)
              info.fpOp := Mux(rs2 === 0.U, w.fpOp, wu.fpOp)
            }
          }
          is("b1101000".U) { // FCVT.S.W[U]
            when(rs2 === 0.U || rs2 === 1.U) {
              val w  = infoOf(FCVTSW)
              val wu = infoOf(FCVTSWU)
              emit(w)
              info.fpOp := Mux(rs2 === 0.U, w.fpOp, wu.fpOp)
            }
          }
        }
      }
    }
    is("b1000011".U) { // FMADD.S
      when(p.ExtF.B && inst(26, 25) === "b00".U)(emit(infoOf(FMADD)))
    }
    is("b1000111".U) { // FMSUB.S
      when(p.ExtF.B && inst(26, 25) === "b00".U)(emit(infoOf(FMSUB)))
    }
    is("b1001011".U) { // FNMSUB.S
      when(p.ExtF.B && inst(26, 25) === "b00".U)(emit(infoOf(FNMSUB)))
    }
    is("b1001111".U) { // FNMADD.S
      when(p.ExtF.B && inst(26, 25) === "b00".U)(emit(infoOf(FNMADD)))
    }
    is("b0001111".U) { // FENCE / FENCE.I
      when(funct3 === 0.U)(emit(infoOf(FENCE)))
        .elsewhen(funct3 === 1.U)(emit(infoOf(FENCEI)))
    }
    is("b1110011".U) { // SYSTEM / CSR
      when(funct3 === 0.U) {
        switch(inst) {
          is("h00000073".U)(emit(infoOf(ECALL)))
          is("h00100073".U)(emit(infoOf(EBREAK)))
          is("h10200073".U)(emit(infoOf(SRET)))
          is("h30200073".U)(emit(infoOf(MRET)))
          is("h10500073".U)(emit(infoOf(WFI)))
        }
        when(rd === 0.U && funct7 === "b0001001".U) {
          emit(infoOf(SFENCEVMA))
        }
      }.otherwise {
        val csrReg = infoOf(CSRRW)
        val csrOp  = funct3 =/= "b100".U
        info.opClass := csrReg.opClass
        info.legal   := csrOp
        info.writeRd := csrReg.writeRd.B
        info.useRs1  := (funct3 === "b001".U) || (funct3 === "b010".U) ||
          (funct3 === "b011".U)
      }
    }
  }

  io.info := info
}
