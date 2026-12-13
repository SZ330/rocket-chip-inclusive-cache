/*
 * CacheFlex engine: repurposes InclusiveCache ways as a software-managed scratchpad (SPM).
 *
 *  - WAY_MAP ways are excluded from normal victim selection (Directory.io.spmWays).
 *  - Each converted 64 B line ("slot", state X) is tracked by is_spm/owner metadata held here;
 *    its directory entry is INVALID so normal lookups/probes never see it.
 *  - Slot data lives in the BankedStore rows of (way, set) and is accessed through a dedicated,
 *    lowest-priority BankedStore port (no tag match, no probes).
 *  - Lazy first-touch conversion: a resident line is coherently flushed through the existing
 *    SinkX flush path (probe inner caches, write back if dirty, invalidate); a ReleaseData of that
 *    line on the outer C channel classifies the conversion as dirty. The slot is then zeroed.
 *
 * Requests arrive from (a) the uncached TileLink SPM aperture (vector spm_ld/spm_st) and
 * (b) the core-side CacheFlex unit sideband (bridges, alloc/free, deallocation scan).
 */
package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._

object CFCmd {
  val RD    = 0.U(3.W)  // read 64 B slot (arg ignored)
  val WR    = 1.U(3.W)  // masked write of a 64 B slot
  val ALLOC = 2.U(3.W)  // arg[7:0] = ways to add, arg[15:8] = owner
  val FREE  = 3.U(3.W)  // arg[7:0] = ways to return (all X slots in them are wiped)
  val SCAN  = 4.U(3.W)  // arg[12:0] = first logical slot, arg[23:16] = way mask, arg[31:24] = owner
  val OWNER = 5.U(3.W)  // arg[7:0] = current owner
  val NOP   = 6.U(3.W)
}

class CFReq extends Bundle {
  val cmd   = UInt(3.W)
  val src   = UInt(1.W)          // 0 = TL aperture, 1 = core sideband
  val slot  = UInt(13.W)         // logical slot index (rank * 1024 + set)
  val wdata = UInt(512.W)
  val wmask = UInt(64.W)         // byte mask
  val arg   = UInt(64.W)
}

class CFResp extends Bundle {
  val src   = UInt(1.W)
  val rdata = UInt(512.W)
  val arg   = UInt(64.W)
  val err   = Bool()             // slot outside current WAY_MAP space
}

class CacheFlexEngine(params: InclusiveCacheParameters) extends Module
{
  val nWays = params.cache.ways
  val nSets = params.cache.sets
  require(params.cache.blockBytes == 64, "CacheFlex requires 64 B lines")
  val innerBytes = params.inner.manager.beatBytes
  val nBeats = 64 / innerBytes

  val io = IO(new Bundle {
    val req  = Flipped(Decoupled(new CFReq))
    val resp = Valid(new CFResp)
    // directory raw read
    val dirRead   = Decoupled(UInt(params.setBits.W))
    val dirResult = Flipped(Valid(Vec(nWays, new DirectoryEntry(params))))
    // flush path (SinkX / SourceX)
    val flushReq  = Decoupled(new SinkXRequest(params))
    val flushResp = Flipped(Decoupled(new SourceXRequest(params)))
    // outer C monitor
    val outC      = Flipped(Valid(new Bundle { val opcode = UInt(3.W); val address = UInt(params.outer.bundle.addressBits.W) }))
    // BankedStore port
    val bsAdr  = Decoupled(new BankedStoreInnerAddressRW(params))
    val bsWdat = new BankedStoreInnerPoison(params)
    val bsRdat = Flipped(new BankedStoreInnerDecoded(params))
    // MSHR activity (for alloc quiescence)
    val mshrBusy = Input(UInt(params.mshrs.W))
    // state outputs
    val wayMap    = Output(UInt(nWays.W))
    val convClean = Output(UInt(64.W))
    val convDirty = Output(UInt(64.W))
  })

  val wayMap    = RegInit(0.U(nWays.W))
  val curOwner  = RegInit(0.U(8.W))
  val convClean = RegInit(0.U(64.W))
  val convDirty = RegInit(0.U(64.W))
  io.wayMap    := wayMap
  io.convClean := convClean
  io.convDirty := convDirty

  // slot metadata: is_spm + owner per (set, way); reset-wiped by a sweep
  val isSpm   = Mem(nSets, UInt(nWays.W))
  val ownerOf = Mem(nSets, Vec(nWays, UInt(8.W)))

  // ---------------------------------------------------------------- FSM
  val s_wipe :: s_idle :: s_lookup :: s_dir :: s_dirwait :: s_flush :: s_flushwait :: s_zero :: s_rd :: s_rdwait :: s_wr :: s_resp :: s_alloc_wait :: s_alloc_quiesce :: s_free :: s_scan :: Nil = Enum(16)
  val state = RegInit(s_wipe)
  val req   = Reg(new CFReq)
  val set   = Reg(UInt(params.setBits.W))
  val way   = Reg(UInt(log2Ceil(nWays).W))
  val sweep = RegInit(0.U((params.setBits + 1).W))
  val beat  = Reg(UInt(log2Ceil(nBeats + 1).W))
  val rbeat = Reg(UInt(log2Ceil(nBeats + 1).W))
  val buf   = Reg(Vec(nBeats, UInt((innerBytes * 8).W)))
  val err   = Reg(Bool())
  val resArg = Reg(UInt(64.W))
  val flTag = Reg(UInt(params.tagBits.W))
  val sawDirty = Reg(Bool())
  val quiesceMask = Reg(UInt(params.mshrs.W))
  val waitCnt = Reg(UInt(3.W))
  val scanSlot = Reg(UInt(14.W))

  // logical rank -> physical way (rank-th set bit of WAY_MAP)
  def rankToWay(map: UInt, rank: UInt): (Bool, UInt) = {
    val hits = (0 until nWays).map { w =>
      val below = if (w == 0) 0.U else PopCount(map(w - 1, 0))
      map(w) && below === rank
    }
    (hits.reduce(_ || _), OHToUInt(hits))
  }
  def wayToRank(map: UInt, w: UInt): UInt = PopCount(map & (UIntToOH(w, nWays) - 1.U))

  io.req.ready := state === s_idle
  io.resp.valid := false.B
  io.resp.bits.src := req.src
  io.resp.bits.rdata := buf.asUInt
  io.resp.bits.arg := resArg
  io.resp.bits.err := err

  io.dirRead.valid := false.B
  io.dirRead.bits := set
  io.flushReq.valid := false.B
  io.flushReq.bits.address := params.expandAddress(flTag, set, 0.U)
  io.flushResp.ready := false.B

  io.bsAdr.valid := false.B
  io.bsAdr.bits.noop := false.B
  io.bsAdr.bits.way := way
  io.bsAdr.bits.set := set
  io.bsAdr.bits.beat := beat(params.innerBeatBits - 1, 0)
  io.bsAdr.bits.mask := ~0.U(params.innerMaskBits.W)
  io.bsAdr.bits.write := false.B
  io.bsWdat.data := 0.U

  // outer-C monitor: a ReleaseData of the line being flushed => dirty conversion
  val (cTag, cSet, _) = params.parseAddress(io.outC.bits.address)
  when (io.outC.valid && io.outC.bits.opcode === TLMessages.ReleaseData && cTag === flTag && cSet === set &&
        (state === s_flush || state === s_flushwait)) {
    sawDirty := true.B
  }

  val curSpm   = isSpm(set)
  val curOwn   = ownerOf(set)

  switch (state) {
    is (s_wipe) {   // reset sweep of metadata
      isSpm(sweep(params.setBits - 1, 0)) := 0.U
      sweep := sweep + 1.U
      when (sweep === (nSets - 1).U) { state := s_idle }
    }
    is (s_idle) {
      when (io.req.fire) {
        req := io.req.bits
        err := false.B
        resArg := 0.U
        set := io.req.bits.slot(9, 0)
        val (ok, w) = rankToWay(wayMap, io.req.bits.slot(12, 10))
        way := w
        switch (io.req.bits.cmd) {
          is (CFCmd.RD)    { state := Mux(ok, s_lookup, s_resp); err := !ok }
          is (CFCmd.WR)    { state := Mux(ok, s_lookup, s_resp); err := !ok }
          is (CFCmd.ALLOC) {
            wayMap := wayMap | io.req.bits.arg(nWays - 1, 0)
            curOwner := io.req.bits.arg(15, 8)
            waitCnt := 0.U
            state := s_alloc_wait
            resArg := wayMap | io.req.bits.arg(nWays - 1, 0)
          }
          is (CFCmd.FREE)  { sweep := 0.U; state := s_free }
          is (CFCmd.SCAN)  { scanSlot := io.req.bits.arg(12, 0); state := s_scan }
          is (CFCmd.OWNER) { curOwner := io.req.bits.arg(7, 0); state := s_resp }
          is (CFCmd.NOP)   { state := s_resp }
        }
      }
    }
    is (s_lookup) {
      val conv = curSpm(way) && curOwn(way) === curOwner
      beat := 0.U
      rbeat := 0.U
      sawDirty := false.B
      state := Mux(conv, Mux(req.cmd === CFCmd.RD || req.wmask =/= ~0.U(64.W), s_rd, s_wr), s_dir)
    }
    is (s_dir) {
      io.dirRead.valid := true.B
      when (io.dirRead.fire) { state := s_dirwait }
    }
    is (s_dirwait) {
      when (io.dirResult.valid) {
        val e = io.dirResult.bits(way)
        flTag := e.tag
        // a resident (normal) line is coherently flushed; an X slot of another owner is simply re-zeroed
        state := Mux(e.state =/= MetaData.INVALID && !curSpm(way), s_flush, s_zero)
      }
    }
    is (s_flush) {
      io.flushReq.valid := true.B
      when (io.flushReq.fire) { state := s_flushwait }
    }
    is (s_flushwait) {
      io.flushResp.ready := true.B
      when (io.flushResp.fire) { state := s_zero }
    }
    is (s_zero) {
      io.bsAdr.valid := true.B
      io.bsAdr.bits.write := true.B
      io.bsWdat.data := 0.U
      when (io.bsAdr.fire) {
        beat := beat + 1.U
        when (beat === (nBeats - 1).U) {
          val spmNow = curSpm | UIntToOH(way, nWays)
          isSpm(set) := spmNow
          val o = WireInit(curOwn)
          o(way) := curOwner
          ownerOf(set) := o
          when (sawDirty) { convDirty := convDirty + 1.U } .otherwise { convClean := convClean + 1.U }
          beat := 0.U
          rbeat := 0.U
          state := Mux(req.cmd === CFCmd.RD || req.wmask =/= ~0.U(64.W), s_rd, s_wr)
          for (i <- 0 until nBeats) { buf(i) := 0.U }
        }
      }
    }
    is (s_rd) {   // read the full slot into buf (BankedStore read data appears 2 cycles after the request)
      io.bsAdr.valid := beat < nBeats.U
      io.bsAdr.bits.write := false.B
      when (io.bsAdr.fire) { beat := beat + 1.U }
      when (rbeat === nBeats.U) {
        when (req.cmd === CFCmd.RD) { state := s_resp }
        .otherwise {
          // merge the masked bytes, then write back
          val merged = Wire(Vec(64, UInt(8.W)))
          val old = buf.asUInt
          for (b <- 0 until 64) {
            merged(b) := Mux(req.wmask(b), req.wdata(8 * b + 7, 8 * b), old(8 * b + 7, 8 * b))
          }
          req.wdata := merged.asUInt
          req.wmask := ~0.U(64.W)
          beat := 0.U
          state := s_wr
        }
      }
    }
    is (s_wr) {
      io.bsAdr.valid := true.B
      io.bsAdr.bits.write := true.B
      io.bsWdat.data := (req.wdata >> (beat * (innerBytes * 8).U))(innerBytes * 8 - 1, 0)
      when (io.bsAdr.fire) {
        beat := beat + 1.U
        when (beat === (nBeats - 1).U) {
          for (i <- 0 until nBeats) { buf(i) := req.wdata((i + 1) * innerBytes * 8 - 1, i * innerBytes * 8) }
          state := s_resp
        }
      }
    }
    is (s_alloc_wait) {      // let in-flight directory lookups (which may still pick an old victim) allocate MSHRs
      waitCnt := waitCnt + 1.U
      when (waitCnt === 4.U) { quiesceMask := io.mshrBusy; state := s_alloc_quiesce }
    }
    is (s_alloc_quiesce) {
      quiesceMask := quiesceMask & io.mshrBusy
      when ((quiesceMask & io.mshrBusy) === 0.U) { state := s_resp }
    }
    is (s_free) {             // wipe every X slot in the returned ways, one set per cycle
      val s = sweep(params.setBits - 1, 0)
      isSpm(s) := isSpm(s) & ~req.arg(nWays - 1, 0)
      sweep := sweep + 1.U
      when (sweep === (nSets - 1).U) {
        wayMap := wayMap & ~req.arg(nWays - 1, 0)
        resArg := wayMap & ~req.arg(nWays - 1, 0)
        state := s_resp
      }
    }
    is (s_scan) {             // find the next live slot owned by `owner` in a way selected by the mask
      val rank = scanSlot(13, 10)
      val sset = scanSlot(9, 0)
      val (ok, w) = rankToWay(wayMap, rank(2, 0))
      val inRange = rank < PopCount(wayMap)
      val spmBits = isSpm(sset)
      val owners  = ownerOf(sset)
      val live = ok && spmBits(w) && owners(w) === req.arg(31, 24) && req.arg(16 + nWays - 1, 16)(w)
      when (!inRange) { resArg := "hFFFFFFFF".U; state := s_resp }
      .elsewhen (live) { resArg := scanSlot; state := s_resp }
      .otherwise { scanSlot := scanSlot + 1.U }
    }
    is (s_resp) {
      io.resp.valid := true.B
      state := s_idle
    }
  }

  // BankedStore read return capture (2-cycle latency, fixed)
  val rdFire1 = RegNext(io.bsAdr.fire && !io.bsAdr.bits.write, false.B)
  val rdFire2 = RegNext(rdFire1, false.B)
  when (rdFire2 && state === s_rd) {
    buf(rbeat) := io.bsRdat.data
    rbeat := rbeat + 1.U
  }
}

case class CacheFlexL2Params(apertureBase: BigInt, apertureSize: BigInt)
