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
  * Port order is I0, D0, I1, D1, PTW0, PTW1. The first four clients are
  * cache-side coherent ports tracked in a four-bit directory mask; the PTW
  * ports read single words through the cache without owning a directory bit.
  * L1 data caches are write-through/no-allocate in the coherent system, so
  * writes update L2 and invalidate other L1 sharers; dirty L2 lines are written
  * back on replacement.
  *
  * Performance-oriented paths:
  * - Read hits stream the line directly out of the synchronous data array with
  *   one word issued per response beat instead of preloading a full line buffer.
  * - PTW reads fetch only the requested word from the data array.
  * - Full-word write hits bypass the read/merge step entirely; partial writes
  *   read only the target word.
  * - Line fills write the incoming beat directly into the data array and, for
  *   L1 line requests, forward the lower-level response stream directly to the
  *   requester instead of buffering and replaying the whole line.
  */
class L2CacheIO(implicit p: HamshotParameter) extends Bundle {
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
  private val opAtomic      = RegInit(false.B)
  private val opAtomicOp    = RegInit(0.U(4.W))
  private val opAtomicSrc   = RegInit(0.U(32.W))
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
  private val respData      = RegInit(0.U(32.W))
  private val beatIdx       = RegInit(0.U(beatW.W))
  private val rdIssue       = RegInit(0.U((wordW + 1).W))
  private val rdNext        = RegInit(0.U((wordW + 1).W))
  private val rdRemaining   = RegInit(0.U((wordW + 1).W))
  private val rdOutValid    = RegInit(false.B)
  private val rdOutLast     = RegInit(false.B)
  private val rdOutIdx      = RegInit(0.U(wordW.W))

  private val sIdle             = 0.U(5.W)
  private val sReqWdata         = 1.U(5.W)
  private val sLookup           = 2.U(5.W)
  private val sRdMissEvict      = 3.U(5.W)
  private val sWrHitInvalidate  = 4.U(5.W)
  private val sVictimLoad       = 5.U(5.W)
  private val sVictimWbReq      = 6.U(5.W)
  private val sVictimWbSend     = 7.U(5.W)
  private val sVictimWbResp     = 8.U(5.W)
  private val sFillReq          = 9.U(5.W)
  private val sFillRecv         = 10.U(5.W)
  private val sReadStream       = 11.U(5.W)
  private val sRespWrite        = 12.U(5.W)
  private val sWrHitCommit      = 13.U(5.W)
  private val sWrReadIssue      = 14.U(5.W)
  private val sWrReadCommit     = 15.U(5.W)
  private val sBypassWrReq      = 16.U(5.W)
  private val sBypassWrData     = 17.U(5.W)
  private val sBypassWrResp     = 18.U(5.W)
  private val sAtomicInvalidate = 19.U(5.W)
  private val sAtomicReq        = 20.U(5.W)
  private val sAtomicResp       = 21.U(5.W)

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
      opAtomic     := io.clients(selIdx).req.bits.atomic
      opAtomicOp   := io.clients(selIdx).req.bits.atomicOp
      opAtomicSrc  := io.clients(selIdx).req.bits.atomicSrc
      opAddr       := io.clients(selIdx).req.bits.addr
      opLen        := io.clients(selIdx).req.bits.len
      opLine       := lineAddrOf(io.clients(selIdx).req.bits.addr)
      opSet        := setOf(io.clients(selIdx).req.bits.addr)
      opTag        := tagOf(io.clients(selIdx).req.bits.addr)
      opWord       := wordOf(io.clients(selIdx).req.bits.addr)
      fillFault    := false.B
      respFault    := false.B
      state        := Mux(
        io.clients(selIdx).req.bits.atomic,
        sLookup,
        Mux(io.clients(selIdx).req.bits.write, sReqWdata, sLookup),
      )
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
    when(opAtomic) {
      when(lkHit) {
        opWay         := lkHitWay
        opVictimLine  := opLine
        opVictimDirty := dirty(lkHitWay)(opSet)
        snoopMask     := dir(lkHitWay)(opSet)
        state         := sAtomicInvalidate
      }.otherwise {
        state := sAtomicReq
      }
    }.elsewhen(opWrite) {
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
        respFault   := false.B
        rdNext      := Mux(opLen === 0.U, opWord, 0.U)
        rdRemaining := Mux(opLen === 0.U, 1.U, lineWords.U)
        rdOutValid  := false.B
        rdOutLast   := false.B
        state       := sReadStream
      }.otherwise {
        opWay         := lkVictim
        opVictimLine  := Cat(lkTagLookup(lkVictim), opSet, 0.U(offW.W))
        opVictimValid := lkVictimValid
        opVictimDirty := lkVictimValid && lkVictimDirty
        when(lkVictimValid && lkVictimDir.orR) {
          snoopMask := lkVictimDir
          state     := sRdMissEvict
        }.elsewhen(lkVictimValid && lkVictimDirty) {
          rdIssue := 0.U
          state   := sVictimLoad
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
    state === sRdMissEvict || state === sWrHitInvalidate ||
      state === sAtomicInvalidate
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
      rdIssue := 0.U
      state   := sVictimLoad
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

  when(state === sAtomicInvalidate && !snoopMask.orR) {
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dir(w)(opSet) := 0.U
      }
    }
    when(opVictimDirty) {
      rdIssue := 0.U
      state   := sVictimLoad
    }.otherwise {
      for (w <- 0 until ways) {
        when(opWay === w.U) {
          valid(w)(opSet) := false.B
          dirty(w)(opSet) := false.B
        }
      }
      state := sAtomicReq
    }
  }

  when(state === sWrHitInvalidate && !snoopMask.orR) {
    when(wdataStrb === "b1111".U) {
      state := sWrHitCommit
    }.otherwise {
      state := sWrReadIssue
    }
  }

  // ---------------------------------------------------------------------------
  // Shared synchronous data array read port and read-stream response path.
  // ---------------------------------------------------------------------------
  private val streamRespReady = io.clients(activeClient).resp.ready
  private val streamRespFire  =
    state === sReadStream && rdOutValid && streamRespReady
  private val streamCanIssue =
    state === sReadStream && rdRemaining =/= 0.U &&
      (!rdOutValid || streamRespFire)

  private val victimReadEn = state === sVictimLoad
  private val wrReadEn     =
    state === sWrReadIssue || state === sWrReadCommit
  private val streamReadEn =
    state === sReadStream && (streamCanIssue || rdOutValid)
  private val lineRdEn     = victimReadEn || wrReadEn || streamReadEn
  private val victimRdWord = Mux(
    rdIssue < lineWords.U,
    rdIssue(wordW - 1, 0),
    (lineWords - 1).U(wordW.W),
  )
  private val lineRdWord = Mux(
    victimReadEn,
    victimRdWord,
    Mux(
      state === sReadStream,
      Mux(streamCanIssue, rdNext(wordW - 1, 0), rdOutIdx),
      opWord,
    ),
  )
  private val rdAddr = dataAddr(opSet, lineRdWord)
  private val rdData = Wire(Vec(ways, UInt(32.W)))
  for (w <- 0 until ways) {
    rdData(w) := dataMem(w).read(rdAddr, lineRdEn && opWay === w.U)
  }

  // Stream a cached line (or a single PTW word) directly from the data array.
  when(state === sReadStream) {
    io.clients(activeClient).resp.valid      := rdOutValid
    io.clients(activeClient).resp.bits.data  := rdData(opWay)
    io.clients(activeClient).resp.bits.fault := respFault && rdOutLast
    io.clients(activeClient).resp.bits.last  := rdOutLast
    when(streamCanIssue) {
      rdNext      := rdNext + 1.U
      rdRemaining := rdRemaining - 1.U
      rdOutValid  := true.B
      rdOutLast   := rdRemaining === 1.U
      rdOutIdx    := rdNext(wordW - 1, 0)
    }
    when(streamRespFire) {
      when(rdOutLast) {
        state      := sIdle
        rdOutValid := false.B
      }.otherwise {
        when(!streamCanIssue) {
          rdOutValid := false.B
        }
      }
    }
  }

  // Victim line preload into lineBuf for writeback.
  when(state === sVictimLoad) {
    when(rdIssue > 0.U) {
      lineBuf((rdIssue - 1.U)(wordW - 1, 0)) := rdData(opWay)
    }
    when(rdIssue === lineWords.U) {
      beatIdx := 0.U
      state   := sVictimWbReq
    }.otherwise {
      rdIssue := rdIssue + 1.U
    }
  }

  // Write-hit commit: full-word stores bypass the read/merge step.
  when(state === sWrHitCommit) {
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dataMem(w).write(dataAddr(opSet, opWord), wdataData)
        dirty(w)(opSet) := true.B
        dir(w)(opSet)   := opKeepDir
      }
    }
    respData  := 0.U
    respFault := false.B
    state     := sRespWrite
  }

  // Partial write-hit: read one target word, merge and commit.
  when(state === sWrReadIssue) {
    state := sWrReadCommit
  }
  when(state === sWrReadCommit) {
    val merged = mergeBytes(rdData(opWay), wdataData, wdataStrb)
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dataMem(w).write(dataAddr(opSet, opWord), merged)
        dirty(w)(opSet) := true.B
        dir(w)(opSet)   := opKeepDir
      }
    }
    respData  := 0.U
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
      state := Mux(opAtomic, sAtomicReq, sFillReq)
    }
  }

  // Line fill from lower memory. Write beats directly into the data array.
  // L1 line requests receive the lower response stream directly; PTW word
  // requests consume the line and then read the requested word from the array.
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
  private val fillWordOnly = opLen === 0.U
  when(state === sFillRecv) {
    when(fillWordOnly) {
      io.biu.resp.ready := true.B
    }.otherwise {
      io.biu.resp.ready                   := io.clients(activeClient).resp.ready
      io.clients(activeClient).resp.valid := io.biu.resp.valid
      io.clients(activeClient).resp.bits.data  := io.biu.resp.bits.data
      io.clients(activeClient).resp.bits.fault :=
        fillFault || io.biu.resp.bits.fault
      io.clients(activeClient).resp.bits.last := lastBeat
    }
  }
  private val fillFire = state === sFillRecv && io.biu.resp.valid &&
    io.biu.resp.ready
  private val fillNextFault = fillFault || io.biu.resp.bits.fault
  when(fillFire) {
    for (w <- 0 until ways) {
      when(opWay === w.U) {
        dataMem(w).write(
          dataAddr(opSet, beatIdx),
          io.biu.resp.bits.data,
        )
      }
    }
    fillFault := fillNextFault
    when(lastBeat) {
      when(!fillNextFault) {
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
      respFault := fillNextFault
      when(fillWordOnly) {
        rdNext      := opWord
        rdRemaining := 1.U
        rdOutValid  := false.B
        rdOutLast   := false.B
        state       := sReadStream
      }.otherwise {
        state := sIdle
      }
    }.otherwise {
      beatIdx := beatIdx + 1.U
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
      respData  := 0.U
      respFault := io.biu.resp.bits.fault
      state     := sRespWrite
    }
  }

  // Atomic transaction routed to the lower memory interface after making
  // any cached L2 copy and remote L1 sharers coherent.
  when(state === sAtomicReq) {
    io.biu.req.valid          := true.B
    io.biu.req.bits.write     := false.B
    io.biu.req.bits.addr      := opAddr
    io.biu.req.bits.len       := 0.U
    io.biu.req.bits.atomic    := true.B
    io.biu.req.bits.atomicOp  := opAtomicOp
    io.biu.req.bits.atomicSrc := opAtomicSrc
    when(io.biu.req.fire) {
      state := sAtomicResp
    }
  }
  when(state === sAtomicResp) {
    io.biu.resp.ready := true.B
    when(io.biu.resp.fire) {
      respData  := io.biu.resp.bits.data
      respFault := io.biu.resp.bits.fault
      state     := sRespWrite
    }
  }

  // Single-beat write completion.
  when(state === sRespWrite) {
    io.clients(activeClient).resp.valid      := true.B
    io.clients(activeClient).resp.bits.data  := respData
    io.clients(activeClient).resp.bits.fault := respFault
    io.clients(activeClient).resp.bits.last  := true.B
    when(io.clients(activeClient).resp.ready) {
      state := sIdle
    }
  }
}
