package hamshot.cache

import chisel3._
import chisel3.util._
import hamshot.HamshotParameter
import hamshot.biu.BiuClient
import hamshot.biu.BiuRequest
import hamshot.biu.BiuResponse
import hamshot.biu.BiuWriteData

/**
  * Shared L2 cache and coherence point for the dual-core system.
  *
  * The cache is inclusive with respect to the L1 instruction/data caches:
  * every instantiated L2 line carries a four-bit directory mask (I0, D0, I1,
  * D1). L1 caches are configured write-through/no-allocate for the coherent
  * system, so L1 lines are always clean and can be invalidated with a snoop
  * request. Writes update the L2 copy and become dirty in L2; evicting a dirty
  * L2 line writes it back to the next-level memory. Evicting any line first
  * back-invalidates all recorded L1 sharers.
  *
  * All cache and coherence operations are serialized through one blocking
  * state machine. This keeps the first coherent implementation simple and
  * deterministic; multiple MSHRs can be added later without changing the
  * externally visible protocol.
  */
class L2CacheIO(implicit p: HamshotParameter) extends Bundle {
  // Port order: 0 = I0, 1 = D0, 2 = I1, 3 = D1, 4 = PTW0, 5 = PTW1.
  // Page-table-walker ports read one word through the coherent L2 but do not
  // own a directory bit because they are not caching structures.
  val clients = Vec(6, Flipped(new BiuClient))
  val snoop   = Vec(4, Decoupled(new CacheSnoopReq))
  val biu     = new BiuClient
}

class L2Cache(implicit p: HamshotParameter) extends Module {
  val io = IO(new L2CacheIO)

  private val c         = p.L2Cache
  private val sets      = c.Sets
  private val ways      = c.Ways
  private val tagBits   = c.TagBits
  private val lineWords = c.LineWords
  private val offW      = c.OffsetWidth
  private val idxW      = c.SetWidth
  private val wayW      = c.WayWidth
  private val wordW     = log2Ceil(lineWords)
  private val beatW     = math.max(wordW, 1)

  private val tagMem  = Seq.fill(ways)(Mem(sets, UInt(tagBits.W)))
  private val dataMem = Seq.fill(ways)(
    SyncReadMem(sets * lineWords, UInt(32.W)),
  )
  private val valid = RegInit(
    VecInit(Seq.fill(ways)(VecInit(Seq.fill(sets)(false.B)))),
  )
  private val dirty = RegInit(
    VecInit(Seq.fill(ways)(VecInit(Seq.fill(sets)(false.B)))),
  )
  private val dir = RegInit(
    VecInit(Seq.fill(ways)(VecInit(Seq.fill(sets)(0.U(4.W))))),
  )
  private val rr = RegInit(
    VecInit(Seq.fill(sets)(0.U(wayW.W))),
  )

  private def setOf(addr: UInt): UInt =
    addr(offW + idxW - 1, offW)
  private def tagOf(addr: UInt): UInt =
    addr(31, offW + idxW)
  private def wordOf(addr: UInt):     UInt = (addr >> 2)(wordW - 1, 0)
  private def lineAddrOf(addr: UInt): UInt =
    Cat(addr(31, offW), 0.U(offW.W))
  private def dataAddr(set: UInt, word: UInt): UInt =
    Cat(set, word)
  private def mergeBytes(old: UInt, data: UInt, strb: UInt): UInt = {
    val bytes = (0 until 4).map { i =>
      Mux(strb(i), data(8 * i + 7, 8 * i), old(8 * i + 7, 8 * i))
    }
    Cat(bytes(3), bytes(2), bytes(1), bytes(0))
  }

  private val lineBuf       = Reg(Vec(lineWords, UInt(32.W)))
  private val snoopMask     = RegInit(0.U(4.W))
  private val activeClient  = RegInit(0.U(3.W))
  private val rrPtr         = RegInit(0.U(3.W))
  private val opWrite       = RegInit(false.B)
  private val opAddr        = RegInit(0.U(32.W))
  private val opLen         = RegInit(0.U(4.W))
  private val opLine        = RegInit(0.U(32.W))
  private val opVictimLine  = RegInit(0.U(32.W))
  private val opSet         = RegInit(0.U(idxW.W))
  private val opTag         = RegInit(0.U(tagBits.W))
  private val opWay         = RegInit(0.U(wayW.W))
  private val opWord        = RegInit(0.U(wordW.W))
  private val opKeepDir     = RegInit(0.U(4.W))
  private val opVictimDirty = RegInit(false.B)
  private val opVictimValid = RegInit(false.B)
  private val wdataData     = RegInit(0.U(32.W))
  private val wdataStrb     = RegInit(0.U(4.W))
  private val fillFault     = RegInit(false.B)
  private val respFault     = RegInit(false.B)
  private val beatIdx       = RegInit(0.U(beatW.W))
  private val rdIssue       = RegInit(0.U((wordW + 1).W))
  private val wrIdx         = RegInit(0.U(wordW.W))
  private val lineAction    = RegInit(0.U(2.W))

  private val LA_RD     = 0.U(2.W)
  private val LA_VICTIM = 1.U(2.W)
  private val LA_WRITE  = 2.U(2.W)

  private val sIdle            = 0.U(5.W)
  private val sReqWdata        = 1.U(5.W)
  private val sLookup          = 2.U(5.W)
  private val sRdMissEvict     = 3.U(5.W)
  private val sWrHitInvalidate = 4.U(5.W)
  private val sLineRead        = 5.U(5.W)
  private val sVictimWbReq     = 6.U(5.W)
  private val sVictimWbSend    = 7.U(5.W)
  private val sVictimWbResp    = 8.U(5.W)
  private val sFillReq         = 9.U(5.W)
  private val sFillRecv        = 10.U(5.W)
  private val sLineWrite       = 11.U(5.W)
  private val sRespRead        = 12.U(5.W)
  private val sRespWrite       = 13.U(5.W)
  private val sWrHitCommit     = 14.U(5.W)
  private val sBypassWrReq     = 15.U(5.W)
  private val sBypassWrData    = 16.U(5.W)
  private val sBypassWrResp    = 17.U(5.W)

  private val state = RegInit(sIdle)

  // Default idle client/BIU/snoop interfaces.
  for (i <- 0 until 6) {
    io.clients(i).req.ready   := false.B
    io.clients(i).wdata.ready := false.B
    io.clients(i).resp.valid  := false.B
    io.clients(i).resp.bits   := 0.U.asTypeOf(new BiuResponse)
  }
  for (i <- 0 until 4) {
    io.snoop(i).valid     := false.B
    io.snoop(i).bits.addr := 0.U
  }
  io.biu.req.valid   := false.B
  io.biu.req.bits    := 0.U.asTypeOf(new BiuRequest)
  io.biu.wdata.valid := false.B
  io.biu.wdata.bits  := 0.U.asTypeOf(new BiuWriteData)
  io.biu.resp.ready  := false.B

  private val lastBeat = beatIdx === (lineWords - 1).U
  private val lastWord = wrIdx === (lineWords - 1).U

  // Round-robin request selection while idle over six clients.
  private def wrap6(raw: UInt): UInt =
    Mux(raw >= 6.U, raw - 6.U, raw)(2, 0)
  private val reqValid = VecInit((0 until 6).map(i => io.clients(i).req.valid))
  private val rrRot    =
    VecInit((0 until 6).map(off => reqValid(wrap6(rrPtr +& off.U))))
  private val selOff = PriorityEncoder(rrRot)
  private val selIdx = wrap6(rrPtr +& selOff)
  when(state === sIdle) {
    when(reqValid.asUInt.orR) {
      io.clients(selIdx).req.ready := true.B
    }
    when(io.clients(selIdx).req.valid && io.clients(selIdx).req.ready) {
      activeClient := selIdx
      rrPtr        := Mux(selIdx === 5.U, 0.U, selIdx + 1.U)
      opWrite      := io.clients(selIdx).req.bits.write
      opAddr       := io.clients(selIdx).req.bits.addr
      opLen        := io.clients(selIdx).req.bits.len
      opLine       := lineAddrOf(io.clients(selIdx).req.bits.addr)
      opSet        := setOf(io.clients(selIdx).req.bits.addr)
      opTag        := tagOf(io.clients(selIdx).req.bits.addr)
      opWord       := wordOf(io.clients(selIdx).req.bits.addr)
      fillFault    := false.B
      respFault    := false.B
      state        := Mux(io.clients(selIdx).req.bits.write, sReqWdata, sLookup)
    }
  }

  when(state === sReqWdata) {
    io.clients(activeClient).wdata.ready := true.B
    when(io.clients(activeClient).wdata.fire) {
      wdataData := io.clients(activeClient).wdata.bits.data
      wdataStrb := io.clients(activeClient).wdata.bits.strb
      state     := sLookup
    }
  }

  // Combinational directory lookup for the captured request.
  private val lkTagLookup = VecInit((0 until ways).map(w => tagMem(w)(opSet)))
  private val lkHitVec    = VecInit((0 until ways).map { w =>
    valid(w)(opSet) && lkTagLookup(w) === opTag
  })
  private val lkHit        = lkHitVec.asUInt.orR
  private val lkHitWay     = PriorityEncoder(lkHitVec.asUInt)
  private val lkInvalidWay = VecInit((0 until ways).map(w => !valid(w)(opSet)))
  private val lkVictim     = Mux(
    lkInvalidWay.asUInt.orR,
    PriorityEncoder(lkInvalidWay.asUInt),
    rr(opSet),
  )
  private val lkVictimValid = valid(lkVictim)(opSet)
  private val lkVictimDirty = dirty(lkVictim)(opSet)
  private val lkVictimDir   = dir(lkVictim)(opSet)
  private val writerDMask   = Mux(
    activeClient === 3.U,
    "b1000".U(4.W),
    Mux(activeClient === 1.U, "b0010".U(4.W), 0.U),
  )

  when(state === sLookup) {
    when(opWrite) {
      when(lkHit) {
        opWay     := lkHitWay
        opKeepDir := dir(lkHitWay)(opSet) & writerDMask
        snoopMask := dir(lkHitWay)(opSet) & ~writerDMask
        state     := sWrHitInvalidate
      }.otherwise {
        state := sBypassWrReq
      }
    }.otherwise {
      when(lkHit) {
        opWay := lkHitWay
        when(activeClient < 4.U) {
          dir(lkHitWay)(opSet) :=
            dir(lkHitWay)(opSet) | (1.U(4.W) << activeClient(1, 0))
        }
        lineAction := LA_RD
        rdIssue    := 0.U
        respFault  := false.B
        state      := sLineRead
      }.otherwise {
        opWay         := lkVictim
        opVictimLine  := Cat(lkTagLookup(lkVictim), opSet, 0.U(offW.W))
        opVictimValid := lkVictimValid
        opVictimDirty := lkVictimValid && lkVictimDirty
        when(lkVictimValid && lkVictimDir.orR) {
          snoopMask := lkVictimDir
          state     := sRdMissEvict
        }.elsewhen(lkVictimValid && lkVictimDirty) {
          lineAction := LA_VICTIM
          rdIssue    := 0.U
          state      := sLineRead
        }.otherwise {
          for (w <- 0 until ways) {
            when(lkVictim === w.U) {
              valid(w)(opSet) := false.B
              dirty(w)(opSet) := false.B
              dir(w)(opSet)   := 0.U
            }
          }
          state := sFillReq
        }
      }
    }
  }

  // Snoop helper: drive the lowest set directory bit.
  private val snIdx         = PriorityEncoder(snoopMask)
  private val snoopInflight =
    state === sRdMissEvict || state === sWrHitInvalidate
  when(snoopInflight && snoopMask.orR) {
    io.snoop(snIdx).valid     := true.B
    io.snoop(snIdx).bits.addr :=
      Mux(state === sRdMissEvict, opVictimLine, opLine)
    when(io.snoop(snIdx).fire) {
      snoopMask := snoopMask & ~(1.U(4.W) << snIdx)
    }
  }

  when(state === sRdMissEvict && !snoopMask.orR) {
    // All previous L1 sharers have acknowledged invalidation.
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dir(w)(opSet) := 0.U
      }
    }
    when(opVictimDirty) {
      lineAction := LA_VICTIM
      rdIssue    := 0.U
      state      := sLineRead
    }.otherwise {
      for (w <- 0 until ways) {
        when(opWay === w.U) {
          valid(w)(opSet) := false.B
          dirty(w)(opSet) := false.B
        }
      }
      state := sFillReq
    }
  }

  when(state === sWrHitInvalidate && !snoopMask.orR) {
    lineAction := LA_WRITE
    rdIssue    := 0.U
    state      := sLineRead
  }

  // Synchronous line-array read into lineBuf. rdIssue counts issued words;
  // the read port has one cycle latency, so word rdIssue-1 is captured when
  // rdIssue is presented.
  private val lineRdEn = state === sLineRead
  private val rdWord   = Mux(
    rdIssue < lineWords.U,
    rdIssue(wordW - 1, 0),
    (lineWords - 1).U(wordW.W),
  )
  private val rdAddr = dataAddr(opSet, rdWord)
  private val rdData = Wire(Vec(ways, UInt(32.W)))
  for (w <- 0 until ways) {
    rdData(w) := dataMem(w).read(rdAddr, lineRdEn && opWay === w.U)
  }
  when(state === sLineRead) {
    when(rdIssue > 0.U) {
      lineBuf((rdIssue - 1.U)(wordW - 1, 0)) := rdData(opWay)
    }
    when(rdIssue === lineWords.U) {
      when(lineAction === LA_RD) {
        respFault := false.B
        beatIdx   := Mux(opLen === 0.U, opWord, 0.U)
        state     := sRespRead
      }.elsewhen(lineAction === LA_VICTIM) {
        beatIdx := 0.U
        state   := sVictimWbReq
      }.otherwise {
        // LA_WRITE: merge the incoming word and commit below. When opWord is
        // the last word of the line it is arriving in this same cycle.
        val currentWord = Mux(
          opWord === (lineWords - 1).U,
          rdData(opWay),
          lineBuf(opWord),
        )
        lineBuf(opWord) := mergeBytes(currentWord, wdataData, wdataStrb)
        state           := sWrHitCommit
      }
    }.otherwise {
      rdIssue := rdIssue + 1.U
    }
  }

  when(state === sWrHitCommit) {
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dataMem(w).write(dataAddr(opSet, opWord), lineBuf(opWord))
        dirty(w)(opSet) := true.B
        dir(w)(opSet)   := opKeepDir
      }
    }
    respFault := false.B
    state     := sRespWrite
  }

  // Victim writeback to lower memory.
  when(state === sVictimWbReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := true.B
    io.biu.req.bits.addr  := opVictimLine
    io.biu.req.bits.len   := (lineWords - 1).U(4.W)
    when(io.biu.req.fire) {
      beatIdx := 0.U
      state   := sVictimWbSend
    }
  }
  when(state === sVictimWbSend) {
    io.biu.wdata.valid     := true.B
    io.biu.wdata.bits.data := lineBuf(beatIdx)
    io.biu.wdata.bits.strb := "b1111".U
    io.biu.wdata.bits.last := lastBeat
    when(io.biu.wdata.fire) {
      when(lastBeat) {
        state := sVictimWbResp
      }.otherwise {
        beatIdx := beatIdx + 1.U
      }
    }
  }
  when(state === sVictimWbResp) {
    io.biu.resp.ready := true.B
    when(io.biu.resp.fire) {
      for (w <- 0 until ways) {
        when(opWay === w.U) {
          valid(w)(opSet) := false.B
          dirty(w)(opSet) := false.B
          dir(w)(opSet)   := 0.U
        }
      }
      state := sFillReq
    }
  }

  // Line fill from lower memory.
  when(state === sFillReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := false.B
    io.biu.req.bits.addr  := opLine
    io.biu.req.bits.len   := (lineWords - 1).U(4.W)
    when(io.biu.req.fire) {
      beatIdx   := 0.U
      fillFault := false.B
      state     := sFillRecv
    }
  }
  when(state === sFillRecv) {
    io.biu.resp.ready := true.B
    when(io.biu.resp.fire) {
      lineBuf(beatIdx) := io.biu.resp.bits.data
      fillFault        := fillFault || io.biu.resp.bits.fault
      when(lastBeat) {
        beatIdx := 0.U
        wrIdx   := 0.U
        state   := sLineWrite
      }.otherwise {
        beatIdx := beatIdx + 1.U
      }
    }
  }
  when(state === sLineWrite) {
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dataMem(w).write(dataAddr(opSet, wrIdx), lineBuf(wrIdx))
      }
    }
    when(lastWord) {
      when(!fillFault) {
        for (w <- 0 until ways) {
          when(opWay === w.U) {
            tagMem(w).write(opSet, opTag)
            valid(w)(opSet) := true.B
            dirty(w)(opSet) := false.B
            dir(w)(opSet)   := Mux(
              activeClient < 4.U,
              1.U(4.W) << activeClient(1, 0),
              0.U,
            )
          }
        }
        rr(opSet) := (opWay + 1.U)(wayW - 1, 0)
      }
      respFault := fillFault
      beatIdx   := Mux(opLen === 0.U, opWord, 0.U)
      state     := sRespRead
    }.otherwise {
      wrIdx := wrIdx + 1.U
    }
  }

  // Single-word write that missed in L2: no-allocate coherent write through
  // the lower memory interface.
  when(state === sBypassWrReq) {
    io.biu.req.valid      := true.B
    io.biu.req.bits.write := true.B
    io.biu.req.bits.addr  := opAddr
    io.biu.req.bits.len   := 0.U
    when(io.biu.req.fire) {
      state := sBypassWrData
    }
  }
  when(state === sBypassWrData) {
    io.biu.wdata.valid     := true.B
    io.biu.wdata.bits.data := wdataData
    io.biu.wdata.bits.strb := wdataStrb
    io.biu.wdata.bits.last := true.B
    when(io.biu.wdata.fire) {
      state := sBypassWrResp
    }
  }
  when(state === sBypassWrResp) {
    io.biu.resp.ready := true.B
    when(io.biu.resp.fire) {
      respFault := io.biu.resp.bits.fault
      state     := sRespWrite
    }
  }

  // Response stream back to the active L1/PTW client. PTW reads are single
  // word transfers; L1 fills stream the whole line.
  private val respWordOnly = opLen === 0.U
  private val respLastBeat =
    Mux(respWordOnly, true.B, beatIdx === (lineWords - 1).U)
  when(state === sRespRead) {
    io.clients(activeClient).resp.valid      := true.B
    io.clients(activeClient).resp.bits.data  := lineBuf(beatIdx)
    io.clients(activeClient).resp.bits.fault := respFault && respLastBeat
    io.clients(activeClient).resp.bits.last  := respLastBeat
    when(io.clients(activeClient).resp.ready) {
      when(respLastBeat) {
        state := sIdle
      }.otherwise {
        beatIdx := beatIdx + 1.U
      }
    }
  }
  when(state === sRespWrite) {
    io.clients(activeClient).resp.valid      := true.B
    io.clients(activeClient).resp.bits.data  := 0.U
    io.clients(activeClient).resp.bits.fault := respFault
    io.clients(activeClient).resp.bits.last  := true.B
    when(io.clients(activeClient).resp.ready) {
      state := sIdle
    }
  }
}
