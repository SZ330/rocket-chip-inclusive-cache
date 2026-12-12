/*
 * CacheFlex L2 engine: services the core's dedicated SPM port inside one InclusiveCache bank.
 *
 *  - READ / WRITE: direct BankedStore access of one 64 B slot (way, set), bypassing tag match
 *    and coherence probes for slots already in state X (is_spm && owner_id == OWNER_ID).
 *  - Lazy first-touch conversion of a slot that is not X: a valid normal line is flushed through
 *    the regular control-flush path (probing the inner caches, writing back dirty data), then
 *    the directory entry becomes {is_spm = 1, owner_id} and the slot data is zeroed.
 *  - CP / WB: coherent bridges; the regular-memory line is flushed from the inner caches and the
 *    L2 (writing back dirty data) and then read (Get) / written (PutFull) on a private outer port,
 *    so it is never allocated in the L2 normal ways.
 *  - SWEEP: spm_deallocate; one raw directory read per set, spilling (preserve, own slots) and
 *    clearing every X entry of the returned ways. A preserve sweep first makes a read-only pass
 *    over the directory: if the spill target of any slot that would be spilled is not writable main
 *    memory (PMA), it answers backingInvalid without changing anything.
 *
 * Commands are serialized (one at a time); while a slot command runs, new inner A requests are
 * held off and the engine waits for all MSHRs to go idle before it touches the directory, so a
 * conversion never races a normal transaction on the same line.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tile.{CacheFlexConfig, CacheFlexL2Port, CacheFlexL2Cmd => Cmd, CacheFlexConv => Conv}
import MetaData._

class CacheFlexEngine(params: InclusiveCacheParameters, cfg: CacheFlexConfig, edge: TLEdgeOut) extends Module
{
  val io = IO(new Bundle {
    val port      = Flipped(new CacheFlexL2Port(cfg))
    val wayMap    = Output(UInt(params.cache.ways.W))
    val busy      = Output(Bool())  // a command is in progress (external flushes are held off)
    val blockA    = Output(Bool())  // hold off new inner A requests
    val idle      = Input(Bool())   // no MSHR is active
    val extFlush  = Input(Bool())   // an external (control register) flush is outstanding
    val dirRead   = Decoupled(UInt(params.setBits.W))
    val dirResult = Flipped(Valid(Vec(params.cache.ways, new DirectoryEntry(params))))
    val dirWrite  = Decoupled(new DirectoryWrite(params))
    val bsAdr     = Decoupled(new BankedStoreInnerAddressRW(params))
    val bsWdat    = Output(new BankedStoreInnerPoison(params))
    val bsRdat    = Input(new BankedStoreInnerDecoded(params))
    val xReq      = Decoupled(new FullRequest(params))
    val xOwn      = Output(Bool())  // the next control response belongs to the engine
    val xResp     = Flipped(Valid(new SourceXRequest(params)))
    val out       = TLBundle(edge.bundle)
  })

  require(params.cache.ways == cfg.l2Ways && params.cache.sets == cfg.l2Sets && params.cache.blockBytes == cfg.blockBytes,
    "CacheFlex: the L2 bank geometry must match the frozen CacheFlex geometry (use one L2 bank)")

  val ways       = params.cache.ways
  val lineBytes  = params.cache.blockBytes
  val wordBytes  = 8
  val nWords     = lineBytes / wordBytes
  val innerBytes = params.inner.manager.beatBytes
  val bsBeats    = lineBytes / innerBytes
  val outBytes   = edge.manager.beatBytes
  val outBeats   = lineBytes / outBytes
  val wayShift   = log2Ceil(params.cache.sets * lineBytes) // log2(way_bytes)
  require(innerBytes >= wordBytes && outBytes >= wordBytes)

  def inL2(addr: UInt): Bool =
    params.inner.manager.managers.flatMap(_.address).map(_.contains(addr)).reduce(_||_)
  // rank of way w in the WAY_MAP before the dealloc (logical_off = rank * way_bytes + set * 64)
  def spillOff(w: UInt): UInt = PopCount(req.oldMap & (UIntToOH(w, ways) - 1.U))

  // ---------------------------------------------------------------------------------------------
  // State
  val s_idle :: s_lock :: s_dread :: s_dwait :: s_cflush :: s_settle :: s_cwrite :: s_bsread :: s_merge :: s_aflush :: s_get :: s_getd :: s_bswrite :: s_put :: s_putd :: s_swzero :: s_swslot :: s_resp :: s_fwait :: Nil = Enum(19)
  val state = RegInit(s_idle)
  val fret  = Reg(UInt(state.getWidth.W)) // state after a flush completes

  val req     = Reg(new freechips.rocketchip.tile.CacheFlexL2Req(cfg))
  val wayMap  = RegInit(0.U(ways.W))
  val words   = Reg(Vec(nWords, UInt((8*wordBytes).W)))
  val conv    = Reg(UInt(Conv.width.W))
  val error   = Reg(Bool())
  val spills  = Reg(UInt(chiselTypeOf(io.port.resp.bits.spills).getWidth.W))
  val curWay  = Reg(UInt(params.wayBits.W))
  val curSet  = Reg(UInt(params.setBits.W))
  val tgt     = Reg(UInt(64.W))
  val needRead  = Reg(Bool())
  val needMerge = Reg(Bool())
  val needFlush = Reg(Bool())
  val needGet   = Reg(Bool())
  val needWrite = Reg(Bool())
  val needPut   = Reg(Bool())
  val sweep     = Reg(Bool())
  val check     = Reg(Bool())  // preserve sweep, read-only spill-target pass
  val badBack   = Reg(Bool())
  val dirtySnap = Reg(Bool())
  val flushTag  = Reg(UInt(params.tagBits.W))
  val flushSet  = Reg(UInt(params.setBits.W))
  val entries   = Reg(Vec(ways, new DirectoryEntry(params)))
  val pending   = Reg(UInt(ways.W))
  val idleCnt   = RegInit(0.U(2.W))
  val beat      = Reg(UInt(log2Ceil(max(bsBeats, outBeats) + 1).W))
  val rdPipe1   = RegInit(false.B)
  val rdPipe2   = RegInit(false.B)
  val rdBeat1   = Reg(UInt(log2Ceil(bsBeats + 1).W))
  val rdBeat2   = Reg(UInt(log2Ceil(bsBeats + 1).W))

  private def max(a: Int, b: Int) = if (a > b) a else b

  io.wayMap := wayMap
  io.busy   := state =/= s_idle
  io.blockA := state =/= s_idle && !sweep
  io.xOwn   := state === s_fwait

  // ---------------------------------------------------------------------------------------------
  // Command intake
  io.port.req.ready := state === s_idle && !io.extFlush
  when (io.port.req.fire) {
    req    := io.port.req.bits
    conv   := Conv.NONE
    error  := false.B
    spills := 0.U
    curWay := io.port.req.bits.way
    curSet := io.port.req.bits.set
    tgt    := io.port.req.bits.addr
    sweep  := io.port.req.bits.cmd === Cmd.SWEEP
    check  := io.port.req.bits.cmd === Cmd.SWEEP && io.port.req.bits.preserve
    badBack := false.B
    idleCnt := 0.U
    when (io.port.req.bits.cmd === Cmd.SWEEP) {
      curSet := 0.U
      state  := s_dread
    } .otherwise {
      state  := s_lock
    }
  }
  // WAY_MAP mirrors the core's active map (victim masking); the sweep runs before the core clears bits
  wayMap := io.port.wayMap

  // ---------------------------------------------------------------------------------------------
  // Lock: inner A is held off; wait until every MSHR has been idle for two consecutive cycles
  when (state === s_lock || state === s_settle) {
    idleCnt := Mux(io.idle, Mux(idleCnt === 2.U, 2.U, idleCnt + 1.U), 0.U)
    when (io.idle && idleCnt >= 1.U) {
      idleCnt := 0.U
      state := Mux(state === s_lock, s_dread, s_cwrite)
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Raw directory read of a whole set
  io.dirRead.valid := state === s_dread
  io.dirRead.bits  := curSet
  when (io.dirRead.fire) { state := s_dwait }

  when (state === s_dwait && io.dirResult.valid) {
    entries := io.dirResult.bits
    when (sweep && check) {
      // spill targets of this set's slots that would be spilled (live X of the current owner)
      val bad = (0 until ways).map { w =>
        val e = io.dirResult.bits(w)
        val target = req.addr +& (spillOff(w.U(params.wayBits.W)) << wayShift) + (curSet << log2Ceil(lineBytes))
        req.ways(w) && e.spm && e.owner === req.owner && !inL2(target)
      }.reduce(_||_)
      when (bad) {
        badBack := true.B
        state   := s_resp
      } .elsewhen (curSet === (params.cache.sets-1).U) {
        check  := false.B
        curSet := 0.U
        state  := s_dread
      } .otherwise {
        curSet := curSet + 1.U
        state  := s_dread
      }
    } .elsewhen (sweep) {
      pending := req.ways & Cat(io.dirResult.bits.map(_.spm).reverse)
      state   := s_swslot
    } .otherwise {
      val e = io.dirResult.bits(curWay)
      val isX = e.spm && e.owner === req.owner
      val convert = !isX
      val validLine = !e.spm && e.state =/= INVALID
      val cmd = req.cmd
      dirtySnap := e.dirty
      flushTag  := e.tag
      flushSet  := curSet
      // Data steps (each skipped when not needed), in sequencer order:
      //   read slot -> merge -> flush addr -> Get -> write slot -> PutFull
      needRead  := !convert && (cmd === Cmd.READ || cmd === Cmd.WRITE || cmd === Cmd.WB)
      needMerge := cmd === Cmd.WRITE
      needFlush := (cmd === Cmd.CP || cmd === Cmd.WB) && inL2(req.addr)
      needGet   := cmd === Cmd.CP
      needWrite := convert || cmd === Cmd.WRITE || cmd === Cmd.CP
      needPut   := cmd === Cmd.WB
      beat      := 0.U
      when (convert) {
        conv := Conv.CLEAN
        when (validLine) {
          fret  := s_settle
          state := s_cflush
        } .otherwise {
          state := s_cwrite
        }
      } .otherwise {
        state := s_bsread
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Control flushes (conversion victim, bridge target or spill target) through the MSHRs
  val (aTag, aSet, _) = params.parseAddress(tgt)
  val convFlush = state === s_cflush
  io.xReq.valid := state === s_cflush || (state === s_aflush && needFlush)
  io.xReq.bits.prio    := VecInit(1.U(3.W).asBools) // same prio as A
  io.xReq.bits.control := true.B
  io.xReq.bits.opcode  := 0.U
  io.xReq.bits.param   := 0.U
  io.xReq.bits.size    := params.offsetBits.U
  io.xReq.bits.source  := params.inner.client.clients.map(_.sourceId.start).min.U
  io.xReq.bits.offset  := 0.U
  io.xReq.bits.set     := Mux(convFlush, flushSet, aSet)
  io.xReq.bits.tag     := Mux(convFlush, flushTag, aTag)
  io.xReq.bits.put     := 0.U
  when (io.xReq.fire) { state := s_fwait }
  when (state === s_fwait && io.xResp.valid) {
    when (fret === s_settle && (io.xResp.bits.dirty || dirtySnap)) { conv := Conv.DIRTY }
    state := fret
  }

  // ---------------------------------------------------------------------------------------------
  // Conversion: the slot becomes X for the current owner, data zero
  def spmEntry(owner: UInt): DirectoryEntry = {
    val e = Wire(new DirectoryEntry(params))
    e.dirty   := false.B
    e.state   := INVALID
    e.clients := 0.U
    e.tag     := 0.U
    e.spm     := true.B
    e.owner   := owner
    e
  }
  def zeroEntry: DirectoryEntry = {
    val e = WireInit(spmEntry(0.U))
    e.spm := false.B
    e
  }

  io.dirWrite.valid := state === s_cwrite || state === s_swzero
  io.dirWrite.bits.set  := curSet
  io.dirWrite.bits.way  := curWay
  io.dirWrite.bits.data := Mux(state === s_cwrite, spmEntry(req.owner), zeroEntry)
  when (state === s_cwrite && io.dirWrite.fire) {
    words.foreach(_ := 0.U)
    beat  := 0.U
    state := s_bsread
  }

  // ---------------------------------------------------------------------------------------------
  // Data sequencer
  val beatWords = innerBytes / wordBytes
  val innerBeats = VecInit(words.grouped(beatWords).map(g => Cat(g.reverse)).toSeq)
  val bsWriting = state === s_bswrite
  io.bsAdr.valid      := (state === s_bsread && needRead && beat < bsBeats.U) || (bsWriting && needWrite)
  io.bsAdr.bits.noop  := false.B
  io.bsAdr.bits.way   := curWay
  io.bsAdr.bits.set   := curSet
  io.bsAdr.bits.beat  := beat
  io.bsAdr.bits.mask  := ~0.U(params.innerMaskBits.W)
  io.bsAdr.bits.write := bsWriting
  io.bsWdat.data      := innerBeats(beat)

  rdPipe1 := state === s_bsread && io.bsAdr.fire
  rdBeat1 := beat
  rdPipe2 := rdPipe1
  rdBeat2 := rdBeat1
  when (rdPipe2) {
    for (i <- 0 until beatWords) {
      words(rdBeat2 * beatWords.U + i.U) := io.bsRdat.data((i+1)*8*wordBytes-1, i*8*wordBytes)
    }
  }

  when (state === s_bsread) {
    when (!needRead) {
      beat  := 0.U
      state := s_merge
    } .otherwise {
      when (io.bsAdr.fire) { beat := beat + 1.U }
      when (beat === bsBeats.U && !rdPipe1 && !rdPipe2) {
        beat  := 0.U
        state := s_merge
      }
    }
  }

  when (state === s_merge) {
    when (needMerge) {
      val mask = FillInterleaved(8, req.wmask)
      val merged = (words.asUInt & ~mask) | (req.wdata & mask)
      words := merged.asTypeOf(words)
    }
    state := s_aflush
  }

  when (state === s_aflush && !needFlush) { state := s_get }
  when (state === s_aflush && needFlush && io.xReq.fire) { fret := s_get }

  // Outer Get / PutFull of one line on the private outer port
  val lgLine = log2Ceil(lineBytes).U
  val outWords = outBytes / wordBytes
  val outBeatData = VecInit(words.grouped(outWords).map(g => Cat(g.reverse)).toSeq)
  val tgtA = tgt(edge.bundle.addressBits-1, 0)
  val getA = edge.Get(0.U, tgtA, lgLine)._2
  val putA = edge.Put(0.U, tgtA, lgLine, outBeatData(beat))._2
  io.out.a.valid := (state === s_get && needGet) || (state === s_put && needPut && beat < outBeats.U)
  io.out.a.bits  := Mux(state === s_get, getA, putA)
  io.out.d.ready := state === s_getd || state === s_putd

  when (state === s_get) {
    when (!needGet) { state := s_bswrite }
    when (io.out.a.fire) { beat := 0.U; state := s_getd }
  }
  when (state === s_getd && io.out.d.fire) {
    for (i <- 0 until outWords) {
      words(beat * outWords.U + i.U) := io.out.d.bits.data((i+1)*8*wordBytes-1, i*8*wordBytes)
    }
    when (io.out.d.bits.denied || io.out.d.bits.corrupt) { error := true.B }
    beat := beat + 1.U
    when (beat === (outBeats-1).U) { beat := 0.U; state := s_bswrite }
  }

  when (state === s_bswrite) {
    when (!needWrite) {
      beat := 0.U
      state := s_put
    } .elsewhen (io.bsAdr.fire) {
      beat := beat + 1.U
      when (beat === (bsBeats-1).U) { beat := 0.U; state := s_put }
    }
  }

  when (state === s_put) {
    when (!needPut) {
      state := Mux(sweep, s_swzero, s_resp)
    } .otherwise {
      when (io.out.a.fire) { beat := beat + 1.U }
      when (beat === outBeats.U) { beat := 0.U; state := s_putd }
    }
  }
  when (state === s_putd && io.out.d.fire) {
    when (io.out.d.bits.denied || io.out.d.bits.corrupt) { error := true.B }
    when (sweep) { spills := spills + 1.U }
    state := Mux(sweep, s_swzero, s_resp)
  }

  // ---------------------------------------------------------------------------------------------
  // Sweep (spm_deallocate)
  when (state === s_swslot) {
    when (pending === 0.U) {
      when (curSet === (params.cache.sets-1).U) {
        state := s_resp
      } .otherwise {
        curSet := curSet + 1.U
        state  := s_dread
      }
    } .otherwise {
      val w = PriorityEncoder(pending)
      val e = entries(w)
      val spill = req.preserve && e.owner === req.owner
      val target = req.addr + (spillOff(w) << wayShift) + (curSet << log2Ceil(lineBytes))
      curWay    := w
      pending   := pending & ~UIntToOH(w, ways)
      tgt       := target
      needRead  := spill
      needMerge := false.B
      // the spill target may be cached: flush it (after the slot is read, before the PutFull)
      needFlush := spill && inL2(target)
      needGet   := false.B
      needWrite := false.B
      needPut   := spill
      beat      := 0.U
      state     := s_bsread
    }
  }
  when (state === s_swzero && io.dirWrite.fire) { state := s_swslot }

  // ---------------------------------------------------------------------------------------------
  // Response
  io.port.resp.valid := state === s_resp
  io.port.resp.bits.rdata  := words.asUInt
  io.port.resp.bits.conv   := conv
  io.port.resp.bits.spills := spills
  io.port.resp.bits.error  := error
  io.port.resp.bits.backingInvalid := badBack
  when (state === s_resp) { state := s_idle }
}
