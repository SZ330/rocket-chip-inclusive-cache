/*
 * CacheFlex: L2-way repurposing engine for the SiFive InclusiveCache (one per bank; CacheFlex requires 1 bank).
 *
 *  - SPM metadata ("directory extension"): per (set, way) {is_spm, owner_id}, same indexing as the
 *    tag directory, wiped to 0 at reset. SPM slots are kept INVALID in the tag directory, so normal
 *    lookups and coherence never see them; WAY_MAP ways are excluded from normal victim selection
 *    (Directory.io.spmWays).
 *  - TOUCH (lazy first-touch conversion of one 64 B slot): if the slot is not already SPM for the
 *    current owner, evict whatever normal line occupies (set, way) through the cache's own coherent
 *    flush flow (forced-way X request: probes inner copies, writes dirty data back), zero the slot,
 *    mark it SPM. Result 0 = no conversion, 1 = conv_clean, 2 = conv_dirty.
 *  - SPM window: Get / PutFull / PutPartial on the physical window base + way*64K + set*64 go straight
 *    to the BankedStore (no tag match, no probes). Accesses to non-SPM / foreign slots are denied.
 *  - DEALLOC (discard | preserve): sweep all sets of the returned ways; preserve spills every live slot
 *    of the current owner to backing + logical_off through a TileLink client that re-enters the memory
 *    system coherently (loops back through the system bus into this L2), others are wiped.
 */
package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import sifive.blocks.inclusivecache.cacheflex.{CacheFlexParams => CFP}

class CacheFlexCfg(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val wayMap  = UInt(params.cache.ways.W)
  val owner   = UInt(8.W)
  val backing = UInt(64.W)
}

class CacheFlexCmd(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val op  = UInt(4.W)
  val way = UInt(params.wayBits.W)
  val set = UInt(params.setBits.W)
  val aux = UInt(8.W)
}

object CacheFlexCmd
{
  // CF_CMD register word: op[3:0] | way[10:8] | set[25:16] | aux[39:32]
  def decode(params: InclusiveCacheParameters, w: UInt): CacheFlexCmd = {
    val c = Wire(new CacheFlexCmd(params))
    c.op  := w(3, 0)
    c.way := w(8 + params.wayBits - 1, 8)
    c.set := w(16 + params.setBits - 1, 16)
    c.aux := w(39, 32)
    c
  }
}

class CacheFlexBankIO(params: InclusiveCacheParameters, winEdge: TLEdgeIn, mstEdge: TLEdgeOut) extends Bundle
{
  val cfg   = Input(new CacheFlexCfg(params))
  val cmd   = Flipped(Decoupled(new CacheFlexCmd(params)))
  val resp  = Valid(UInt(64.W))
  val win_a = Flipped(Decoupled(new TLBundleA(winEdge.bundle)))
  val win_d = Decoupled(new TLBundleD(winEdge.bundle))
  val mst_a = Decoupled(new TLBundleA(mstEdge.bundle))
  val mst_d = Flipped(Decoupled(new TLBundleD(mstEdge.bundle)))
  val convClean = Output(UInt(64.W))
  val convDirty = Output(UInt(64.W))
  val spills    = Output(UInt(64.W))
  val busy      = Output(Bool())
}

class CacheFlexEngine(params: InclusiveCacheParameters, winEdge: TLEdgeIn, mstEdge: TLEdgeOut) extends Module
{
  val io = IO(new Bundle {
    val bank    = new CacheFlexBankIO(params, winEdge, mstEdge)
    val bs_adr  = Decoupled(new BankedStoreInnerAddressRW(params))
    val bs_wdat = new BankedStoreInnerPoison(params)
    val bs_rdat = Flipped(new BankedStoreInnerDecoded(params))
    val x       = Decoupled(new SinkXRequest(params))
    val xresp   = Flipped(Valid(new SourceXRequest(params)))
  })

  val ways      = params.cache.ways
  val sets      = params.cache.sets
  val beatBytes = params.inner.manager.beatBytes
  val lgBeat    = log2Ceil(beatBytes)
  val beats     = params.cache.blockBytes / beatBytes
  val beatW     = math.max(1, log2Ceil(beats))
  val wordBytes = params.micro.writeBytes
  val lineBits  = log2Ceil(params.cache.blockBytes)
  val wayBytes  = sets * params.cache.blockBytes
  require(winEdge.manager.beatBytes == beatBytes, "CacheFlex SPM window beat must equal the L2 inner beat")
  require(mstEdge.manager.beatBytes == beatBytes, "CacheFlex spill port beat must equal the L2 inner beat")
  require(params.cache.blockBytes == CFP.L2_LINE_BYTES && ways == CFP.L2_WAYS && sets == CFP.L2_SETS,
    s"CacheFlex L2 geometry must match the registry (got ${sets} sets x ${ways} ways x ${params.cache.blockBytes} B)")

  val cfg = io.bank.cfg

  // ---------------------------------------------------------------- SPM metadata (directory extension)
  val meta = SyncReadMem(sets, Vec(ways, UInt(9.W))) // bit 8: is_spm, bits 7..0: owner_id
  val wipeCnt  = RegInit(0.U((params.setBits + 1).W))
  val wipeDone = wipeCnt(params.setBits)
  when (!wipeDone) {
    meta.write(wipeCnt(params.setBits - 1, 0), VecInit(Seq.fill(ways)(0.U(9.W))))
    wipeCnt := wipeCnt + 1.U
  }
  val metaRen  = WireDefault(false.B)
  val metaRset = WireDefault(0.U(params.setBits.W))
  val metaRow  = meta.read(metaRset, metaRen)
  def isSpm(e: UInt): Bool = e(8)
  def ownerOf(e: UInt): UInt = e(7, 0)

  // ---------------------------------------------------------------- state
  object S extends ChiselEnum {
    val idle,
        tRead, tDecide, tX, tXWait, tZero, tMetaW, resp,
        wRead, wDecide, wGetReq, wGetW1, wGetW2, wGetSend, wPutBeat, wPutRd, wPutW1, wPutW2, wPutWr, wPutAck, wDenyDrain, wDenySend,
        dRead, dDecide, dWay, dBufReq, dBufW1, dBufW2, dPut, dAck, dMetaW = Value
  }
  val state = RegInit(S.idle)

  val curOp   = Reg(UInt(4.W))
  val curSet  = Reg(UInt(params.setBits.W))
  val curWay  = Reg(UInt(params.wayBits.W))
  val curAux  = Reg(UInt(8.W))
  val row     = Reg(Vec(ways, UInt(9.W)))
  val result  = Reg(UInt(64.W))
  val beat    = Reg(UInt(beatW.W))
  val dirty   = Reg(Bool())
  val buf     = Reg(Vec(beats, UInt((8 * beatBytes).W)))
  val rdData  = Reg(UInt((8 * beatBytes).W))
  val spillCnt = Reg(UInt(64.W))

  val convClean = RegInit(0.U(64.W))
  val convDirty = RegInit(0.U(64.W))
  val spillsTot = RegInit(0.U(64.W))
  io.bank.convClean := convClean
  io.bank.convDirty := convDirty
  io.bank.spills    := spillsTot
  io.bank.busy      := state =/= S.idle

  // window request (latched)
  val wa      = Reg(new TLBundleA(winEdge.bundle))
  val wOk     = Reg(Bool())
  val wBeats1 = Reg(UInt(beatW.W)) // beats - 1 of this burst
  val wIsGet  = wa.opcode === TLMessages.Get

  // defaults
  io.bank.cmd.ready  := false.B
  io.bank.resp.valid := false.B
  io.bank.resp.bits  := result
  io.bank.win_a.ready := false.B
  io.bank.win_d.valid := false.B
  io.bank.win_d.bits  := winEdge.AccessAck(wa)
  io.bank.mst_a.valid := false.B
  io.bank.mst_a.bits  := DontCare
  io.bank.mst_d.ready := false.B
  io.bs_adr.valid      := false.B
  io.bs_adr.bits.noop  := false.B
  io.bs_adr.bits.way   := curWay
  io.bs_adr.bits.set   := curSet
  io.bs_adr.bits.beat  := beat
  io.bs_adr.bits.mask  := ~0.U(params.innerMaskBits.W)
  io.bs_adr.bits.write := false.B
  io.bs_wdat.data      := 0.U
  io.x.valid           := false.B
  io.x.bits.address    := 0.U
  io.x.bits.spm        := true.B
  io.x.bits.set        := curSet
  io.x.bits.way        := curWay

  val rank = PopCount(cfg.wayMap & ((UIntToOH(curWay, ways) - 1.U)(ways - 1, 0)))
  val logicalOff = (rank << log2Ceil(wayBytes)) | (curSet << lineBits)

  switch (state) {
    is (S.idle) {
      when (wipeDone) {
        when (io.bank.cmd.valid) {
          io.bank.cmd.ready := true.B
          curOp  := io.bank.cmd.bits.op
          curSet := io.bank.cmd.bits.set
          curWay := io.bank.cmd.bits.way
          curAux := io.bank.cmd.bits.aux
          when (io.bank.cmd.bits.op === CFP.CMD_TOUCH.U) {
            state := S.tRead
          } .elsewhen (io.bank.cmd.bits.op === CFP.CMD_DEALLOC_DISCARD.U || io.bank.cmd.bits.op === CFP.CMD_DEALLOC_PRESERVE.U) {
            curSet   := 0.U
            spillCnt := 0.U
            state    := S.dRead
          } .otherwise {
            result := ~0.U(64.W) // unknown command
            state  := S.resp
          }
        } .elsewhen (io.bank.win_a.valid) {
          // window address: base + way*64K + set*64 + offset (the TL node only routes window addresses here)
          val off = io.bank.win_a.bits.address(log2Ceil(params.cache.sizeBytes) - 1, 0)
          wa     := io.bank.win_a.bits
          curWay := off(log2Ceil(params.cache.sizeBytes) - 1, log2Ceil(wayBytes))
          curSet := off(log2Ceil(wayBytes) - 1, lineBits)
          beat   := (if (beats > 1) off(lineBits - 1, lgBeat) else 0.U)
          if (beats > 1) {
            val nb = (UIntToOH(io.bank.win_a.bits.size, lineBits + 1) >> lgBeat)(lineBits - lgBeat, 0)
            wBeats1 := Mux(nb === 0.U, 0.U, nb - 1.U) // sub-beat sizes are a single beat
          } else {
            wBeats1 := 0.U
          }
          state  := S.wRead
        }
      }
    }

    // ------------------------------------------------------------------ TOUCH
    is (S.tRead) {
      metaRen := true.B; metaRset := curSet
      state := S.tDecide
    }
    is (S.tDecide) {
      row := metaRow
      val e = metaRow(curWay)
      when (isSpm(e) && ownerOf(e) === cfg.owner) {
        result := 0.U
        state  := S.resp
      } .elsewhen (isSpm(e)) {
        // another owner's slot: re-initialise for the current owner (no data leaves the slot)
        dirty := false.B
        beat  := 0.U
        state := S.tZero
      } .otherwise {
        state := S.tX
      }
    }
    is (S.tX) {
      io.x.valid := true.B
      when (io.x.fire) { state := S.tXWait }
    }
    is (S.tXWait) {
      when (io.xresp.valid) {
        dirty := io.xresp.bits.dirty
        beat  := 0.U
        state := S.tZero
      }
    }
    is (S.tZero) {
      io.bs_adr.valid      := true.B
      io.bs_adr.bits.write := true.B
      io.bs_wdat.data      := 0.U
      when (io.bs_adr.fire) {
        beat := beat + 1.U
        when (beat === (beats - 1).U) { state := S.tMetaW }
      }
    }
    is (S.tMetaW) {
      val nrow = WireInit(row)
      nrow(curWay) := Cat(1.U(1.W), cfg.owner)
      meta.write(curSet, nrow)
      when (dirty) { convDirty := convDirty + 1.U } .otherwise { convClean := convClean + 1.U }
      result := Mux(dirty, 2.U, 1.U)
      state  := S.resp
    }
    is (S.resp) {
      io.bank.resp.valid := true.B
      state := S.idle
    }

    // ------------------------------------------------------------------ SPM window access
    is (S.wRead) {
      metaRen := true.B; metaRset := curSet
      state := S.wDecide
    }
    is (S.wDecide) {
      val e  = metaRow(curWay)
      val ok = cfg.wayMap(curWay) && isSpm(e) && ownerOf(e) === cfg.owner
      wOk := ok
      when (wIsGet) {
        io.bank.win_a.ready := true.B // Get is a single A beat
        state := Mux(ok, S.wGetReq, S.wDenySend)
      } .otherwise {
        state := Mux(ok, S.wPutBeat, S.wDenyDrain)
      }
    }
    is (S.wGetReq) {
      io.bs_adr.valid := true.B
      when (io.bs_adr.fire) { state := S.wGetW1 }
    }
    is (S.wGetW1) { state := S.wGetW2 }
    is (S.wGetW2) { rdData := io.bs_rdat.data; state := S.wGetSend }
    is (S.wGetSend) {
      io.bank.win_d.valid := true.B
      io.bank.win_d.bits  := winEdge.AccessAck(wa, rdData)
      when (io.bank.win_d.fire) {
        when (wBeats1 === 0.U) {
          state := S.idle
        } .otherwise {
          wBeats1 := wBeats1 - 1.U
          beat    := beat + 1.U
          state   := S.wGetReq
        }
      }
    }
    is (S.wPutBeat) {
      // take one Put beat; full beats are written directly, partial beats are read-modify-written
      io.bank.win_a.ready := true.B
      when (io.bank.win_a.fire) {
        wa := io.bank.win_a.bits
        state := Mux(io.bank.win_a.bits.mask.andR, S.wPutWr, S.wPutRd)
      }
    }
    is (S.wPutRd) {
      io.bs_adr.valid := true.B
      when (io.bs_adr.fire) { state := S.wPutW1 }
    }
    is (S.wPutW1) { state := S.wPutW2 }
    is (S.wPutW2) { rdData := io.bs_rdat.data; state := S.wPutWr }
    is (S.wPutWr) {
      val merged = Cat((0 until beatBytes).reverse.map { i =>
        Mux(wa.mask(i), wa.data(8 * i + 7, 8 * i), rdData(8 * i + 7, 8 * i))
      })
      io.bs_adr.valid      := true.B
      io.bs_adr.bits.write := true.B
      io.bs_wdat.data      := Mux(wa.mask.andR, wa.data, merged)
      when (io.bs_adr.fire) {
        when (wBeats1 === 0.U) {
          state := S.wPutAck
        } .otherwise {
          wBeats1 := wBeats1 - 1.U
          beat    := beat + 1.U
          state   := S.wPutBeat
        }
      }
    }
    is (S.wPutAck) {
      io.bank.win_d.valid := true.B
      io.bank.win_d.bits  := winEdge.AccessAck(wa)
      when (io.bank.win_d.fire) { state := S.idle }
    }
    is (S.wDenyDrain) {
      io.bank.win_a.ready := true.B
      when (io.bank.win_a.fire) {
        wa := io.bank.win_a.bits
        when (wBeats1 === 0.U) { state := S.wDenySend } .otherwise { wBeats1 := wBeats1 - 1.U }
      }
    }
    is (S.wDenySend) {
      io.bank.win_d.valid := true.B
      io.bank.win_d.bits  := Mux(wIsGet, winEdge.AccessAck(wa, 0.U, true.B, true.B), winEdge.AccessAck(wa, true.B))
      when (io.bank.win_d.fire) {
        when (!wIsGet || wBeats1 === 0.U) {
          state := S.idle
        } .otherwise {
          wBeats1 := wBeats1 - 1.U
        }
      }
    }

    // ------------------------------------------------------------------ DEALLOC sweep
    is (S.dRead) {
      metaRen := true.B; metaRset := curSet
      state := S.dDecide
    }
    is (S.dDecide) {
      row := metaRow
      val live = VecInit((0 until ways).map(w => curAux(w) && isSpm(metaRow(w)))).asUInt
      when (live === 0.U) {
        curSet := curSet + 1.U
        state  := Mux(curSet === (sets - 1).U, S.resp, S.dRead)
        when (curSet === (sets - 1).U) { result := spillCnt }
      } .otherwise {
        curWay := 0.U
        state  := S.dWay
      }
    }
    is (S.dWay) {
      val e = row(curWay)
      when (curAux(curWay) && isSpm(e)) {
        when (curOp === CFP.CMD_DEALLOC_PRESERVE.U && ownerOf(e) === cfg.owner) {
          beat  := 0.U
          state := S.dBufReq
        } .otherwise {
          row(curWay) := 0.U
          state := Mux(curWay === (ways - 1).U, S.dMetaW, S.dWay)
          curWay := curWay + 1.U
        }
      } .otherwise {
        state := Mux(curWay === (ways - 1).U, S.dMetaW, S.dWay)
        curWay := curWay + 1.U
      }
    }
    is (S.dBufReq) {
      io.bs_adr.valid := true.B
      when (io.bs_adr.fire) { state := S.dBufW1 }
    }
    is (S.dBufW1) { state := S.dBufW2 }
    is (S.dBufW2) {
      buf(beat) := io.bs_rdat.data
      beat := beat + 1.U
      when (beat === (beats - 1).U) { beat := 0.U; state := S.dPut } .otherwise { state := S.dBufReq }
    }
    is (S.dPut) {
      val addr = (cfg.backing + logicalOff)(mstEdge.bundle.addressBits - 1, 0)
      io.bank.mst_a.valid := true.B
      io.bank.mst_a.bits  := mstEdge.Put(0.U, addr, lineBits.U, buf(beat))._2
      when (io.bank.mst_a.fire) {
        beat := beat + 1.U
        when (beat === (beats - 1).U) { state := S.dAck }
      }
    }
    is (S.dAck) {
      io.bank.mst_d.ready := true.B
      when (io.bank.mst_d.fire) {
        spillCnt  := spillCnt + 1.U
        spillsTot := spillsTot + 1.U
        row(curWay) := 0.U
        state  := Mux(curWay === (ways - 1).U, S.dMetaW, S.dWay)
        curWay := curWay + 1.U
      }
    }
    is (S.dMetaW) {
      meta.write(curSet, row)
      curSet := curSet + 1.U
      when (curSet === (sets - 1).U) {
        result := spillCnt
        state  := S.resp
      } .otherwise {
        state := S.dRead
      }
    }
  }

  val prevState = RegNext(state)
  when (state =/= prevState) { printf("L2CF: state %d -> %d set=%d way=%d op=%d\n", prevState.asUInt, state.asUInt, curSet, curWay, curOp) }
  when (io.bank.win_a.fire) { printf("L2CF: win A op=%d addr=%x size=%d\n", io.bank.win_a.bits.opcode, io.bank.win_a.bits.address, io.bank.win_a.bits.size) }

  // the master only ever has one Put in flight; ignore everything but AccessAck
  when (io.bank.mst_d.fire) { assert(io.bank.mst_d.bits.opcode === TLMessages.AccessAck, "CacheFlex spill: unexpected D opcode") }
}
