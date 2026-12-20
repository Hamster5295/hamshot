package hamshot.isa

import chisel3.util.BitPat

/** RV32IMAF instruction patterns, following hpipe's BitPat-based instruction
  * description style.
  */
object Insts {
  private def wildcard(n: Int): String = "?" * n

  private def bp(bits: String): BitPat = {
    require(bits.length == 32, s"instruction pattern must be 32 bits: '$bits'")
    BitPat("b" + bits)
  }

  private def fixedFunct3(funct3: String, opcode: String): BitPat =
    bp(wildcard(17) + funct3 + wildcard(5) + opcode)

  private def rType(funct7: String, funct3: String, opcode: String): BitPat =
    bp(funct7 + wildcard(10) + funct3 + wildcard(5) + opcode)

  private def upperType(opcode: String): BitPat =
    bp(wildcard(25) + opcode)

  private def amo(funct5: String, rs2: String = "?????"): BitPat =
    bp(funct5 + "??" + rs2 + wildcard(5) + "010" + wildcard(5) + "0101111")

  private def fp(
      funct7: String,
      funct3: String = "???",
      rs2:    String = "?????",
  ): BitPat =
    bp(funct7 + rs2 + wildcard(5) + funct3 + wildcard(5) + "1010011")

  private def fpFma(opcode: String): BitPat =
    bp(wildcard(5) + "00" + wildcard(18) + opcode)

  // I
  val LUI   = upperType("0110111")
  val AUIPC = upperType("0010111")

  val JAL  = upperType("1101111")
  val JALR = fixedFunct3("000", "1100111")

  val BEQ  = fixedFunct3("000", "1100011")
  val BNE  = fixedFunct3("001", "1100011")
  val BLT  = fixedFunct3("100", "1100011")
  val BGE  = fixedFunct3("101", "1100011")
  val BLTU = fixedFunct3("110", "1100011")
  val BGEU = fixedFunct3("111", "1100011")

  val LB  = fixedFunct3("000", "0000011")
  val LH  = fixedFunct3("001", "0000011")
  val LW  = fixedFunct3("010", "0000011")
  val LBU = fixedFunct3("100", "0000011")
  val LHU = fixedFunct3("101", "0000011")

  val SB = fixedFunct3("000", "0100011")
  val SH = fixedFunct3("001", "0100011")
  val SW = fixedFunct3("010", "0100011")

  val ADDI  = fixedFunct3("000", "0010011")
  val SLTI  = fixedFunct3("010", "0010011")
  val SLTIU = fixedFunct3("011", "0010011")
  val XORI  = fixedFunct3("100", "0010011")
  val ORI   = fixedFunct3("110", "0010011")
  val ANDI  = fixedFunct3("111", "0010011")
  val SLLI  = rType("0000000", "001", "0010011")
  val SRLI  = rType("0000000", "101", "0010011")
  val SRAI  = rType("0100000", "101", "0010011")

  val ADD  = rType("0000000", "000", "0110011")
  val SUB  = rType("0100000", "000", "0110011")
  val SLL  = rType("0000000", "001", "0110011")
  val SLT  = rType("0000000", "010", "0110011")
  val SLTU = rType("0000000", "011", "0110011")
  val XOR  = rType("0000000", "100", "0110011")
  val SRL  = rType("0000000", "101", "0110011")
  val SRA  = rType("0100000", "101", "0110011")
  val OR   = rType("0000000", "110", "0110011")
  val AND  = rType("0000000", "111", "0110011")

  val FENCE  = fixedFunct3("000", "0001111")
  val FENCEI = fixedFunct3("001", "0001111")

  val ECALL     = bp("00000000000000000000000001110011")
  val EBREAK    = bp("00000000000100000000000001110011")
  val MRET      = bp("00110000001000000000000001110011")
  val SRET      = bp("00010000001000000000000001110011")
  val WFI       = bp("00010000010100000000000001110011")
  val SFENCEVMA = bp("0001001" + wildcard(10) + "000" + "00000" + "1110011")

  // M
  val MUL    = rType("0000001", "000", "0110011")
  val MULH   = rType("0000001", "001", "0110011")
  val MULHSU = rType("0000001", "010", "0110011")
  val MULHU  = rType("0000001", "011", "0110011")
  val DIV    = rType("0000001", "100", "0110011")
  val DIVU   = rType("0000001", "101", "0110011")
  val REM    = rType("0000001", "110", "0110011")
  val REMU   = rType("0000001", "111", "0110011")

  // Zicsr
  val CSRRW  = fixedFunct3("001", "1110011")
  val CSRRS  = fixedFunct3("010", "1110011")
  val CSRRC  = fixedFunct3("011", "1110011")
  val CSRRWI = fixedFunct3("101", "1110011")
  val CSRRSI = fixedFunct3("110", "1110011")
  val CSRRCI = fixedFunct3("111", "1110011")

  // A (.W only)
  val LR      = amo("00010", rs2 = "00000")
  val SC      = amo("00011")
  val AMOSWAP = amo("00001")
  val AMOADD  = amo("00000")
  val AMOXOR  = amo("00100")
  val AMOAND  = amo("01100")
  val AMOOR   = amo("01000")
  val AMOMIN  = amo("10000")
  val AMOMAX  = amo("10100")
  val AMOMINU = amo("11000")
  val AMOMAXU = amo("11100")

  // F
  val LOADFP  = fixedFunct3("010", "0000111")
  val STOREFP = fixedFunct3("010", "0100111")

  val FADD    = fp("0000000")
  val FSUB    = fp("0000100")
  val FMUL    = fp("0001000")
  val FDIV    = fp("0001100")
  val FSQRT   = fp("0101100", rs2 = "00000")
  val FSGNJ   = fp("0010000", funct3 = "000")
  val FSGNJN  = fp("0010000", funct3 = "001")
  val FSGNJX  = fp("0010000", funct3 = "010")
  val FMIN    = fp("0010100", funct3 = "000")
  val FMAX    = fp("0010100", funct3 = "001")
  val FEQ     = fp("1010000", funct3 = "010")
  val FLT     = fp("1010000", funct3 = "001")
  val FLE     = fp("1010000", funct3 = "000")
  val FMVXW   = fp("1110000", funct3 = "000", rs2 = "00000")
  val FCLASS  = fp("1110000", funct3 = "001", rs2 = "00000")
  val FMVWX   = fp("1111000", funct3 = "000", rs2 = "00000")
  val FCVTW   = fp("1100000", rs2 = "00000")
  val FCVTWU  = fp("1100000", rs2 = "00001")
  val FCVTSW  = fp("1101000", rs2 = "00000")
  val FCVTSWU = fp("1101000", rs2 = "00001")

  val FMADD  = fpFma("1000011")
  val FMSUB  = fpFma("1000111")
  val FNMSUB = fpFma("1001011")
  val FNMADD = fpFma("1001111")
}
