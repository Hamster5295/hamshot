package hamshot.core.frontend

import chisel3._
import chisel3.util._
import hamshot.HamshotParameters
import hamshot.utils.InstFormat._

class RvcExpanderIO(implicit p: HamshotParameters[_]) extends Bundle {
  val inst     = Input(UInt(16.W))
  val expanded = Output(UInt(p.XLEN.W))
  val legal    = Output(Bool())
}

/** Combinational 16-to-32-bit RVC expander; `expanded`/`legal` are zero-cycle outputs. */
class RvcExpander(implicit p: HamshotParameters[_]) extends Module {
  val io = IO(new RvcExpanderIO)

  // Instruction Fields

  val inst     = io.inst
  val quadrant = inst(1, 0)
  val funct3   = inst(15, 13)
  val rs1      = inst(11, 7)
  val rs2      = inst(6, 2)
  val rs1c     = Cat("b01".U(2.W), inst(9, 7))
  val rs2c     = Cat("b01".U(2.W), inst(4, 2))
  val rdc      = Cat("b01".U(2.W), inst(4, 2))

  val x0 = 0.U(5.W)
  val x1 = 1.U(5.W)
  val x2 = 2.U(5.W)

  // Immediates

  val addi4spnImm = Cat(inst(10, 7), inst(12, 11), inst(5), inst(6), 0.U(2.W))
  val lwImm       = Cat(inst(5), inst(12, 10), inst(6), 0.U(2.W))
  val addiImm     = Cat(Fill(7, inst(12)), inst(6, 2))
  val jImm        = Cat(
    Fill(10, inst(12)),
    inst(8),
    inst(10, 9),
    inst(6),
    inst(7),
    inst(2),
    inst(11),
    inst(5, 3),
    0.U(1.W),
  )
  val addi16spImm =
    Cat(Fill(3, inst(12)), inst(4, 3), inst(5), inst(2), inst(6), 0.U(4.W))
  val luiImm = Cat(Fill(15, inst(12)), inst(6, 2), 0.U(12.W))
  val bImm   = Cat(
    Fill(5, inst(12)),
    inst(6, 5),
    inst(2),
    inst(11, 10),
    inst(4, 3),
    0.U(1.W),
  )
  val shamt   = inst(6, 2)
  val lwspImm = Cat(inst(3, 2), inst(12), inst(6, 4), 0.U(2.W))
  val swspImm = Cat(inst(8, 7), inst(12, 9), 0.U(2.W))

  // Opcode Constants

  val opImm  = "b0010011".U(7.W)
  val op     = "b0110011".U(7.W)
  val load   = "b0000011".U(7.W)
  val store  = "b0100011".U(7.W)
  val branch = "b1100011".U(7.W)
  val jal    = "b1101111".U(7.W)
  val jalr   = "b1100111".U(7.W)
  val lui    = "b0110111".U(7.W)
  val system = "b1110011".U(7.W)

  val expanded = WireDefault(0.U(p.XLEN.W))
  val legal    = WireDefault(false.B)

  // Emit Helper

  def emit(value: UInt, ok: Bool = true.B): Unit = {
    expanded := value
    legal    := ok
  }

  switch(quadrant) {
    // Quadrant 0
    is("b00".U) {
      switch(funct3) {
        is("b000".U(3.W)) { // C.ADDI4SPN
          emit(
            iType(Cat(0.U(2.W), addi4spnImm), x2, "b000".U(3.W), rdc, opImm),
            addi4spnImm =/= 0.U,
          )
        }
        is("b010".U(3.W)) { // C.LW
          emit(iType(Cat(0.U(25.W), lwImm), rs1c, "b010".U(3.W), rdc, load))
        }
        is("b011".U(3.W)) { // C.FLW
          emit(
            iType(
              Cat(0.U(25.W), lwImm),
              rs1c,
              "b010".U(3.W),
              rdc,
              "b0000111".U(7.W),
            ),
            p.ExtF.B,
          )
        }
        is("b110".U(3.W)) { // C.SW
          emit(
            sType(Cat(0.U(25.W), lwImm), rs2c, rs1c, "b010".U(3.W), store),
          )
        }
        is("b111".U(3.W)) { // C.FSW
          emit(
            sType(
              Cat(0.U(25.W), lwImm),
              rs2c,
              rs1c,
              "b010".U(3.W),
              "b0100111".U(7.W),
            ),
            p.ExtF.B,
          )
        }
      }
    }
    // Quadrant 1
    is("b01".U) {
      switch(funct3) {
        is("b000".U(3.W)) { // C.ADDI / C.NOP
          emit(iType(addiImm, rs1, "b000".U(3.W), rs1, opImm))
        }
        is("b001".U(3.W)) { // C.JAL
          emit(jType(jImm, x1, jal))
        }
        is("b010".U(3.W)) { // C.LI
          emit(iType(addiImm, x0, "b000".U(3.W), rs1, opImm))
        }
        is("b011".U(3.W)) { // C.ADDI16SP / C.LUI
          when(rs1 === x2) {
            emit(
              iType(addi16spImm, x2, "b000".U(3.W), x2, opImm),
              addi16spImm =/= 0.U,
            )
          }.otherwise {
            val luiImmOdd = Cat(inst(12), inst(6, 2))
            emit(
              Cat(luiImm(31, 12), rs1, lui),
              luiImmOdd =/= 0.U,
            )
          }
        }
        is("b100".U(3.W)) { // C.SRLI / C.SRAI / C.ANDI / register ops
          val shamtIllegal = inst(12)
          when(inst(11, 10) === "b00".U) {
            emit(
              iType(Cat(0.U(7.W), shamt), rs1c, "b101".U(3.W), rs1c, opImm),
              !shamtIllegal,
            )
          }.elsewhen(inst(11, 10) === "b01".U) {
            emit(
              iType(
                Cat("b0100000".U(7.W), shamt),
                rs1c,
                "b101".U(3.W),
                rs1c,
                opImm,
              ),
              !shamtIllegal,
            )
          }.elsewhen(inst(11, 10) === "b10".U) {
            emit(iType(addiImm, rs1c, "b111".U(3.W), rs1c, opImm))
          }.otherwise {
            when(!inst(12)) {
              switch(inst(6, 5)) {
                is("b00".U) {
                  emit(
                    rType(
                      "b0100000".U(7.W),
                      rs2c,
                      rs1c,
                      "b000".U(3.W),
                      rs1c,
                      op,
                    ),
                  )
                }
                is("b01".U) {
                  emit(
                    rType(
                      "b0000000".U(7.W),
                      rs2c,
                      rs1c,
                      "b100".U(3.W),
                      rs1c,
                      op,
                    ),
                  )
                }
                is("b10".U) {
                  emit(
                    rType(
                      "b0000000".U(7.W),
                      rs2c,
                      rs1c,
                      "b110".U(3.W),
                      rs1c,
                      op,
                    ),
                  )
                }
                is("b11".U) {
                  emit(
                    rType(
                      "b0000000".U(7.W),
                      rs2c,
                      rs1c,
                      "b111".U(3.W),
                      rs1c,
                      op,
                    ),
                  )
                }
              }
            }
          }
        }
        is("b101".U(3.W)) { // C.J
          emit(jType(jImm, x0, jal))
        }
        is("b110".U(3.W)) { // C.BEQZ
          emit(bType(
            Cat(0.U(19.W), bImm(12, 0)),
            x0,
            rs1c,
            "b000".U(3.W),
            branch,
          ))
        }
        is("b111".U(3.W)) { // C.BNEZ
          emit(bType(
            Cat(0.U(19.W), bImm(12, 0)),
            x0,
            rs1c,
            "b001".U(3.W),
            branch,
          ))
        }
      }
    }
    // Quadrant 2
    is("b10".U) {
      switch(funct3) {
        is("b000".U(3.W)) { // C.SLLI
          emit(
            iType(Cat(0.U(7.W), shamt), rs1, "b001".U(3.W), rs1, opImm),
            !inst(12),
          )
        }
        is("b010".U(3.W)) { // C.LWSP
          emit(
            iType(Cat(0.U(24.W), lwspImm), x2, "b010".U(3.W), rs1, load),
            rs1 =/= x0,
          )
        }
        is("b100".U(3.W)) { // C.JR / C.MV / C.EBREAK / C.JALR / C.ADD
          when(!inst(12)) {
            when(rs2 === x0) { // C.JR
              emit(iType(0.U(12.W), rs1, "b000".U(3.W), x0, jalr), rs1 =/= x0)
            }.otherwise { // C.MV
              emit(rType("b0000000".U(7.W), rs2, x0, "b000".U(3.W), rs1, op))
            }
          }.otherwise {
            when(rs1 === x0 && rs2 === x0) { // C.EBREAK
              emit("h00100073".U)
            }.elsewhen(rs2 === x0) { // C.JALR
              emit(iType(0.U(12.W), rs1, "b000".U(3.W), x1, jalr))
            }.otherwise { // C.ADD
              emit(
                rType("b0000000".U(7.W), rs2, rs1, "b000".U(3.W), rs1, op),
              )
            }
          }
        }
        is("b011".U(3.W)) { // C.FLWSP
          emit(
            iType(
              Cat(0.U(24.W), lwspImm),
              x2,
              "b010".U(3.W),
              rs1,
              "b0000111".U(7.W),
            ),
            p.ExtF.B,
          )
        }
        is("b110".U(3.W)) { // C.SWSP
          emit(
            sType(Cat(0.U(24.W), swspImm), rs2, x2, "b010".U(3.W), store),
          )
        }
        is("b111".U(3.W)) { // C.FSWSP
          emit(
            sType(
              Cat(0.U(24.W), swspImm),
              rs2,
              x2,
              "b010".U(3.W),
              "b0100111".U(7.W),
            ),
            p.ExtF.B,
          )
        }
      }
    }
  }

  // Outputs

  io.expanded := expanded
  io.legal    := legal
}
