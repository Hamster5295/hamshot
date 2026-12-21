package hamshot

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import hamshot.core.frontend.Decoder
import hamshot.isa._
import org.scalatest.freespec.AnyFreeSpec
import org.scalatest.matchers.must.Matchers

class DecoderSpecHarness(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new Bundle {
    val inst = Input(UInt(32.W))
    val info = Output(UInt(new DecodeInfo().getWidth.W))
  })
  val decoder = Module(new Decoder)
  decoder.io.inst := io.inst
  io.info := decoder.io.info.asUInt
}

class DecoderSpec extends AnyFreeSpec with Matchers with ChiselSim {
  private val fields = Seq(
    "legal"    -> 1,
    "opClass"  -> OpClass.getWidth,
    "aluOp"    -> AluOp.getWidth,
    "systemOp" -> SystemOp.getWidth,
    "rd"       -> 5,
    "rs1"      -> 5,
    "rs2"      -> 5,
    "funct3"   -> 3,
    "imm"      -> 32,
    "useRs1"   -> 1,
    "useRs2"   -> 1,
    "useImm"   -> 1,
    "writeRd"  -> 1,
    "atomicOp" -> AtomicOp.getWidth,
    "fpOp"     -> FpOp.getWidth,
    "rs3"      -> 5,
    "rm"       -> 3,
    "rmUsed"   -> 1,
    "useFpRs1" -> 1,
    "useFpRs2" -> 1,
    "useFpRs3" -> 1,
    "writeFpRd" -> 1,
  )

  private val totalWidth = fields.map(_._2).sum
  private val offsets = fields
    .scanLeft("" -> totalWidth) { case ((_, hi), (name, width)) =>
      name -> (hi - width)
    }
    .tail
    .toMap

  private val fieldWidths = fields.toMap

  private def field(info: BigInt, name: String): BigInt = {
    val width = fieldWidths(name)
    val lsb = offsets(name)
    (info >> lsb) & ((BigInt(1) << width) - 1)
  }

  private def enumValue(v: UInt): BigInt = v.litValue

  private def decode(inst: BigInt, extF: Boolean = false): BigInt = {
    var result = BigInt(0)
    simulate(new DecoderSpecHarness()(HamshotParameters[SimpleBiuParameters](ExtF = extF, Biu = SimpleBiuParameters()))) { dut =>
      dut.io.inst.poke(inst.U(32.W))
      dut.clock.step(1)
      result = dut.io.info.peek().litValue
    }
    result
  }

  private def decodeMany(
      insts: Seq[BigInt],
      extF: Boolean = false,
  ): Seq[BigInt] = {
    var results = Seq.empty[BigInt]
    simulate(new DecoderSpecHarness()(HamshotParameters[SimpleBiuParameters](ExtF = extF, Biu = SimpleBiuParameters()))) { dut =>
      results = insts.map { inst =>
        dut.io.inst.poke(inst.U(32.W))
        dut.clock.step(1)
        dut.io.info.peek().litValue
      }
    }
    results
  }

  private def iType(imm: Int, rs1: Int, f3: Int, rd: Int, op: Int): BigInt =
    BigInt(imm & 0xfff) << 20 |
      BigInt(rs1 & 0x1f) << 15 |
      BigInt(f3 & 0x7) << 12 |
      BigInt(rd & 0x1f) << 7 |
      BigInt(op & 0x7f)

  private def uType(imm: Int, rd: Int, op: Int): BigInt =
    BigInt(imm & 0xfffff) << 12 |
      BigInt(rd & 0x1f) << 7 |
      BigInt(op & 0x7f)

  private def sType(imm: Int, rs2: Int, rs1: Int, f3: Int, op: Int): BigInt = {
    val imm11 = imm & 0xfff
    BigInt((imm11 >> 5) & 0x7f) << 25 |
      BigInt(rs2 & 0x1f) << 20 |
      BigInt(rs1 & 0x1f) << 15 |
      BigInt(f3 & 0x7) << 12 |
      BigInt(imm11 & 0x1f) << 7 |
      BigInt(op & 0x7f)
  }

  private def rType(
      funct7: Int,
      rs2:    Int,
      rs1:    Int,
      f3:     Int,
      rd:     Int,
      op:     Int,
  ): BigInt =
    BigInt(funct7 & 0x7f) << 25 |
      BigInt(rs2 & 0x1f) << 20 |
      BigInt(rs1 & 0x1f) << 15 |
      BigInt(f3 & 0x7) << 12 |
      BigInt(rd & 0x1f) << 7 |
      BigInt(op & 0x7f)

  "decoder" - {
    "decode base, M, CSR, atomic and system instructions" in {
      val insts = Seq(
        uType(0x123, 2, 0x37), // LUI
        iType(0x123, 1, 0, 2, 0x13), // ADDI
        rType(0x20, 3, 2, 0, 4, 0x33), // SUB
        rType(1, 3, 2, 4, 4, 0x33), // DIV
        iType(0x305, 0, 1, 1, 0x73), // CSRRW
        iType(0x305, 5, 6, 1, 0x73), // CSRRWI
        rType(0x00, 0, 1, 2, 3, 0x2f), // AMOADD.W
        BigInt("0001001" + "00000" + "00001" + "000" + "00000" + "1110011", 2), // SFENCE.VMA
        BigInt("00000000000000000000000001110011", 2), // ECALL
      )
      val decoded = decodeMany(insts)
      decoded.foreach(info => field(info, "legal") mustBe 1)
      field(decoded(0), "imm") mustBe BigInt("123000", 16)
      field(decoded(0), "opClass") mustBe enumValue(OpClass.lui.asUInt)
      field(decoded(1), "opClass") mustBe enumValue(OpClass.alu.asUInt)
      field(decoded(1), "aluOp") mustBe enumValue(AluOp.add.asUInt)
      field(decoded(1), "useImm") mustBe 1
      field(decoded(2), "aluOp") mustBe enumValue(AluOp.sub.asUInt)
      field(decoded(3), "opClass") mustBe enumValue(OpClass.mdu.asUInt)
      field(decoded(4), "opClass") mustBe enumValue(OpClass.csr.asUInt)
      field(decoded(4), "useRs1") mustBe 1
      field(decoded(5), "useRs1") mustBe 0
      field(decoded(6), "atomicOp") mustBe enumValue(AtomicOp.add.asUInt)
      field(decoded(7), "systemOp") mustBe enumValue(SystemOp.sfenceVma.asUInt)
      field(decoded(8), "systemOp") mustBe enumValue(SystemOp.ecall.asUInt)
    }

    "decode all F instructions when ExtF is enabled" in {
      val insts = Seq(
        iType(4, 1, 2, 2, 0x07), // FLW
        sType(8, 3, 1, 2, 0x27), // FSW
        rType(0x00, 3, 2, 0, 1, 0x53), // FADD.S
        rType(0x2c, 0, 1, 0, 1, 0x53), // FSQRT.S
        rType(0x50, 3, 2, 2, 1, 0x53), // FEQ.S
        rType(0x70, 0, 1, 0, 1, 0x53), // FMV.X.W
        rType(0x78, 0, 1, 0, 1, 0x53), // FMV.W.X
        rType(0x60, 1, 2, 0, 1, 0x53), // FCVT.WU.S
        rType(0x68, 1, 2, 0, 1, 0x53), // FCVT.S.WU
        BigInt("00010" + "00" + "00011" + "00010" + "000" + "00001" + "1000011", 2), // FMADD.S
      )
      val decoded = decodeMany(insts, extF = true)
      decoded.foreach(info => field(info, "legal") mustBe 1)
      field(decoded(2), "opClass") mustBe enumValue(OpClass.fp.asUInt)
      field(decoded(2), "rmUsed") mustBe 1
      field(decoded(2), "rm") mustBe 0
      field(decoded(2), "useFpRs1") mustBe 1
      field(decoded(2), "useFpRs2") mustBe 1
      field(decoded(2), "writeFpRd") mustBe 1
      field(decoded(4), "writeRd") mustBe 1
      field(decoded(4), "writeFpRd") mustBe 0
      field(decoded(5), "useFpRs1") mustBe 1
      field(decoded(6), "useRs1") mustBe 1
      field(decoded(6), "writeFpRd") mustBe 1
      field(decoded(7), "useFpRs1") mustBe 1
      field(decoded(7), "writeRd") mustBe 1
      field(decoded(8), "useRs1") mustBe 1
      field(decoded(8), "writeFpRd") mustBe 1
      field(decoded(9), "useFpRs3") mustBe 1
      field(decoded(9), "rs3") mustBe 2
      field(decoded(9), "rmUsed") mustBe 1
    }

    "reject illegal and reserved encodings" in {
      val illegal = Seq(
        rType(0x7f, 1, 2, 0, 3, 0x33), // bad OP funct7
        iType(0, 1, 2, 2, 0x63), // bad branch funct3
        iType(0, 1, 3, 2, 0x03), // bad load funct3
        sType(0, 2, 1, 3, 0x23), // bad store funct3
        iType(0, 1, 4, 2, 0x73), // CSR funct3=100
        rType(0x08, 1, 2, 2, 3, 0x2f), // LR with rs2 != 0
        rType(0x00, 1, 2, 5, 3, 0x53), // FADD invalid rm
        rType(0x00, 1, 2, 6, 3, 0x53), // FADD invalid rm
        rType(0x60, 2, 1, 0, 2, 0x53), // FCVT bad rs2
        rType(0x2c, 1, 1, 0, 2, 0x53), // FSQRT bad rs2
        BigInt("00010" + "01" + "00011" + "00010" + "000" + "00001" + "1000011", 2), // bad FMA fmt
        BigInt("ffffffff", 16),
      )
      val decoded = decodeMany(illegal, extF = true)
      decoded.foreach(info => field(info, "legal") mustBe 0)
      val fpOff = decode(rType(0x00, 3, 2, 0, 1, 0x53), extF = false)
      field(fpOff, "legal") mustBe 0
    }
  }
}
