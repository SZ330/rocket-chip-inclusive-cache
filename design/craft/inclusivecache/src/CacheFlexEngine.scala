/*
 * CacheFlex engine for the SiFive InclusiveCache.
 *
 * Serves the internal SPM aperture (see contracts/interface_registry.json "rtl") that the CacheFlex
 * bridge in the BOOM/Ocelot tile uses as its dedicated SPM port. Each aperture request is executed
 * against the L2 *ways* themselves:
 *   - DATA      : read / byte-masked write of an X (SPM) slot directly in the BankedStore
 *                 (no tag match, no probes; read-modify-write of the 64 B slot)
 *   - CONVERT   : lazy first-touch conversion of (way,set): if the resident line is valid it is flushed
 *                 through the cache's own flush machinery (SinkX control request -> MSHR probes inner
 *                 caches and writes back dirty data); the slot is then zeroed and marked X with the
 *                 current owner. Returns 0 (already X), 1 (conv_clean) or 2 (conv_dirty).
 *   - META      : returns X | owner << 8 of (way,set)
 *   - SCAN      : returns the first X slot of `way` at or after `set`: found << 63 | owner << 16 | set
 *   - CLEAR_WAY : clears X of all sets of `way` (deallocation sweep)
 *   - WAYMAP    : sets WAY_MAP (excluded from victim selection) and the current owner id
 * Per-line X/owner metadata extends the L2 directory (one entry per (set, way)); X lines are kept
 * INVALID in the tag directory, so normal lookups and coherence probes never see them.
 *
 * Every operation first quiesces the bank (blocks new inner A requests and waits until no MSHR is
 * active), so no normal transaction can race with an SPM access to the same (set, way).
 */
package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.cacheflex.{CacheFlexParams => CP}

class CacheFlexEngine(params: InclusiveCacheParameters, apBase: BigInt, apSize: BigInt) extends Module
{
  val edge = params.inner
  val ways = params.cache.ways
  val sets = params.cache.sets
  val setBits = params.setBits
  val wayBits = params.wayBits
  val beatBytes = edge.manager.beatBytes
  val blockBytes = params.cache.blockBytes
  val beats = blockBytes / beatBytes
  val beatBits = log2Ceil(beats).max(1)
  val ownerBits = CP.L2_OWNER_ID_BITS
  require(blockBytes == CP.L2_LINE_BYTES, "CacheFlex requires 64 B L2 lines")
  require(sets == CP.L2_SETS && ways == CP.L2_WAYS, s"CacheFlex requires a ${CP.L2_SETS}-set ${CP.L2_WAYS}-way L2 bank, got $sets x $ways")

  val io = IO(new Bundle {
    val a = Flipped(Decoupled(new TLBundleA(edge.bundle)))
    val d = Decoupled(new TLBundleD(edge.bundle))
    // bank quiescing
    val block_a   = Output(Bool())   // stop accepting new normal A requests (message boundary handled by caller)
    val dir_block = Output(Bool())   // stop all new scheduler requests (directory read window)
    val quiet     = Input(Bool())    // no MSHR active
    // raw directory read
    val dir_read  = Decoupled(UInt(setBits.W))
    val dir_resp  = Flipped(Valid(Vec(ways, new DirectoryEntry(params))))
    // flush (SinkX control request) for conversions
    val flush      = Decoupled(new SinkXRequest(params))
    val flush_resp = Flipped(Decoupled(new SourceXRequest(params)))
    val c_dirty    = Input(Valid(UInt(setBits.W)))  // a dirty Release for this set left through SourceC
    // banked store port
    val bs_adr  = Decoupled(new BankedStoreInnerAddressRW(params))
    val bs_wdat = Output(new BankedStoreInnerPoison(params))
    val bs_rdat = Input(new BankedStoreInnerDecoded(params))
    // victim masking
    val waymap = Output(UInt(ways.W))
  })

  // ---------------------------------------------------------------- metadata (X, owner) per (set, way)
  class Meta extends Bundle { val x = Bool(); val owner = UInt(ownerBits.W) }
  // stored packed (x ## owner) so the macro compiler sees one masked memory, like the tag directory
  val metaBits = 1 + ownerBits
  val meta = freechips.rocketchip.util.DescribedSRAM(
    name = "cf_meta",
    desc = "CacheFlex per-line X/owner directory extension",
    size = sets,
    data = Vec(ways, UInt(metaBits.W)))
  def pack(m: Meta): UInt = m.asUInt
  def unpack(u: UInt): Meta = u.asTypeOf(new Meta)
  val wipeCount = RegInit(0.U((setBits + 1).W))
  val wipeDone = wipeCount(setBits)
  when (!wipeDone) { wipeCount := wipeCount + 1.U }
  // single masked write port (reset wipe, conversion, way clear) so the macro compiler maps it like cc_dir
  val metaWen   = WireDefault(!wipeDone)
  val metaWaddr = Wire(UInt(setBits.W))
  metaWaddr := wipeCount(setBits - 1, 0)
  val metaWdata = WireDefault(0.U(metaBits.W))
  val metaWmask = Wire(UInt(ways.W))
  metaWmask := Fill(ways, !wipeDone)
  when (metaWen) {
    meta.write(metaWaddr, VecInit(Seq.fill(ways)(metaWdata)), metaWmask.asBools)
  }

  val waymap = RegInit(0.U(ways.W))
  val owner  = RegInit(0.U(ownerBits.W))
  io.waymap := waymap

  // allowed clients: only the CacheFlex bridge may use the aperture (anyone else gets a denied response)
  val bridgeClients = edge.client.clients.filter(_.name.contains("cacheflex"))
  def fromBridge(source: UInt): Bool =
    if (bridgeClients.isEmpty) false.B else bridgeClients.map(_.sourceId.contains(source)).reduce(_ || _)

  // ---------------------------------------------------------------- request capture
  object S extends ChiselEnum {
    val sIdle, sPutBeats, sQuiet, sDispatch, sMetaRd, sMetaWait, sDirRd, sDirWait, sFlush, sFlushWait,
        sLineRd, sLineRdWait, sLineWr, sMetaWr, sScan, sScanWait, sClear, sResp = Value
  }
  val state = RegInit(S.sIdle)

  val r_opcode = Reg(UInt(3.W))
  val r_size   = Reg(UInt(edge.bundle.sizeBits.W))
  val r_source = Reg(UInt(edge.bundle.sourceBits.W))
  val r_addr   = Reg(UInt(edge.bundle.addressBits.W))
  val r_denied = Reg(Bool())
  val r_wdata  = Reg(Vec(blockBytes, UInt(8.W)))   // put data, line aligned
  val r_wmask  = Reg(Vec(blockBytes, Bool()))
  val r_put_beat = Reg(UInt(beatBits.W))

  val off = r_addr - apBase.U
  val op  = off(23, CP.AP_OP_SHIFT)
  val way = off(CP.AP_OP_SHIFT - 1, CP.AP_WAY_SHIFT)(wayBits - 1, 0)
  val set = off(CP.AP_WAY_SHIFT - 1, 6)(setBits - 1, 0)
  val wayOOR = off(CP.AP_OP_SHIFT - 1, CP.AP_WAY_SHIFT) >= ways.U
  val isGet = r_opcode === TLMessages.Get

  val line     = Reg(Vec(blockBytes, UInt(8.W)))  // working copy of the slot
  val result   = Reg(UInt(64.W))                  // scalar result of CONVERT/META/SCAN
  val useLine  = Reg(Bool())                      // response data comes from `line` (DATA get) vs `result`

  val aFirst = edge.first(io.a)
  io.a.ready := wipeDone && (state === S.sIdle || state === S.sPutBeats)
  when (io.a.fire) {
    val beatIdx = if (beats > 1) (io.a.bits.address(log2Ceil(blockBytes) - 1, log2Ceil(beatBytes))) else 0.U
    val curBeat = Mux(state === S.sIdle, beatIdx, r_put_beat)
    for (b <- 0 until beatBytes) {
      val idx = (curBeat << log2Ceil(beatBytes)) + b.U
      r_wdata(idx) := io.a.bits.data(8 * b + 7, 8 * b)
      r_wmask(idx) := io.a.bits.mask(b) && (io.a.bits.opcode =/= TLMessages.Get)
    }
    when (state === S.sIdle) {
      r_opcode := io.a.bits.opcode
      r_size   := io.a.bits.size
      r_source := io.a.bits.source
      r_addr   := io.a.bits.address
      r_denied := !fromBridge(io.a.bits.source)
      // clear the rest of the mask for this new message
      for (i <- 0 until blockBytes) {
        val inBeat = (i / beatBytes).U === beatIdx
        when (!inBeat) { r_wmask(i) := false.B }
      }
    }
    r_put_beat := curBeat + 1.U
    state := Mux(edge.last(io.a), S.sQuiet, S.sPutBeats)
  }

  // ---------------------------------------------------------------- quiesce
  val busy = state =/= S.sIdle && state =/= S.sPutBeats && state =/= S.sResp
  io.block_a := busy
  io.dir_block := state === S.sDirRd || state === S.sDirWait
  when (state === S.sQuiet && io.quiet) { state := S.sDispatch }

  // ---------------------------------------------------------------- metadata read
  val metaRdSet = WireDefault(set)
  val metaRdEn  = wipeDone && !metaWen  // reading whenever not writing (output = set addressed in the previous cycle)
  val metaOut   = VecInit(meta.read(metaRdSet, metaRdEn).map(unpack))
  val curMeta   = Reg(new Meta)

  // ---------------------------------------------------------------- directory read / flush
  io.dir_read.valid := state === S.sDirRd
  io.dir_read.bits  := set
  val dirEntry = Reg(new DirectoryEntry(params))
  val sawDirty = Reg(Bool())
  io.flush.valid := state === S.sFlush
  io.flush.bits.address := params.restoreAddress(params.expandAddress(dirEntry.tag, set, 0.U))
  io.flush_resp.ready := state === S.sFlushWait
  when (io.c_dirty.valid && io.c_dirty.bits === set && (state === S.sFlush || state === S.sFlushWait)) {
    sawDirty := true.B
  }

  // ---------------------------------------------------------------- banked store sequencing
  val bsBeat = Reg(UInt(beatBits.W))
  val bsIssued = Reg(UInt((beatBits + 1).W))
  io.bs_adr.valid := false.B
  io.bs_adr.bits.noop  := false.B
  io.bs_adr.bits.way   := way
  io.bs_adr.bits.set   := set
  io.bs_adr.bits.beat  := bsBeat
  io.bs_adr.bits.mask  := ~0.U(params.innerMaskBits.W)
  io.bs_adr.bits.write := state === S.sLineWr
  io.bs_wdat.data := Cat((0 until beatBytes).reverse.map(b => line((bsBeat << log2Ceil(beatBytes)) + b.U)))

  // read data returns 2 cycles after acceptance
  val rd1 = RegNext(io.bs_adr.fire && state === S.sLineRd, false.B)
  val rd1Beat = RegNext(bsBeat)
  val rd2 = RegNext(rd1, false.B)
  val rd2Beat = RegNext(rd1Beat)
  val rdReturned = RegInit(0.U((beatBits + 1).W))
  when (rd2) {
    for (b <- 0 until beatBytes) { line((rd2Beat << log2Ceil(beatBytes)) + b.U) := io.bs_rdat.data(8 * b + 7, 8 * b) }
    rdReturned := rdReturned + 1.U
  }

  // ---------------------------------------------------------------- scan / clear iterators
  val iter = Reg(UInt((setBits + 1).W))

  // ---------------------------------------------------------------- dispatch
  def startLineRead(): Unit = { bsBeat := 0.U; bsIssued := 0.U; rdReturned := 0.U; state := S.sLineRd }

  switch (state) {
    is (S.sDispatch) {
      useLine := false.B
      result := 0.U
      when (r_denied || wayOOR || op > CP.AP_OP_WAYMAP.U) {
        state := S.sResp
      } .elsewhen (op === CP.AP_OP_WAYMAP.U) {
        when (!isGet) {
          waymap := Cat((0 until ways).reverse.map(i => r_wdata(0)(i)))
          owner  := Cat((0 until ownerBits).reverse.map(i => r_wdata(1)(i)))
        }
        state := S.sResp
      } .elsewhen (op === CP.AP_OP_SCAN.U) {
        iter := set
        state := S.sScan
      } .elsewhen (op === CP.AP_OP_CLEAR_WAY.U) {
        iter := 0.U
        state := S.sClear
      } .otherwise {  // DATA, CONVERT, META all need the slot metadata
        state := S.sMetaRd
      }
    }
    is (S.sMetaRd) {
      state := S.sMetaWait
    }
    is (S.sMetaWait) {
      curMeta := metaOut(way)
      when (op === CP.AP_OP_META.U) {
        result := Cat(metaOut(way).owner, 0.U(7.W), metaOut(way).x)
        state := S.sResp
      } .elsewhen (op === CP.AP_OP_CONVERT.U) {
        when (metaOut(way).x) {
          result := 0.U
          state := S.sResp
        } .otherwise {
          sawDirty := false.B
          state := S.sDirRd
        }
      } .otherwise { // DATA: only legal on X slots (the core converts first); otherwise deny
        when (!metaOut(way).x) {
          r_denied := true.B
          state := S.sResp
        } .otherwise {
          startLineRead()
        }
      }
    }
    is (S.sDirRd) { when (io.dir_read.fire) { state := S.sDirWait } }  // granted when the scheduler is not reading
    is (S.sDirWait) {
      when (io.dir_resp.valid) {
        val e = io.dir_resp.bits(way)
        dirEntry := e
        when (e.state =/= MetaData.INVALID) {
          state := S.sFlush
        } .otherwise {
          for (i <- 0 until blockBytes) { line(i) := 0.U }
          bsBeat := 0.U
          state := S.sLineWr
        }
      }
    }
    is (S.sFlush) {
      when (io.flush.fire) { state := S.sFlushWait }
    }
    is (S.sFlushWait) {
      when (io.flush_resp.fire) {
        when (dirEntry.dirty) { sawDirty := true.B }
        for (i <- 0 until blockBytes) { line(i) := 0.U }
        bsBeat := 0.U
        state := S.sLineWr
      }
    }
    is (S.sLineRd) {
      io.bs_adr.valid := bsIssued < beats.U
      when (io.bs_adr.fire) {
        bsBeat := bsBeat + 1.U
        bsIssued := bsIssued + 1.U
      }
      when (rdReturned === beats.U) {
        when (isGet) {
          useLine := true.B
          state := S.sResp
        } .otherwise {
          // merge the put data into the slot, then write it back
          for (i <- 0 until blockBytes) { when (r_wmask(i)) { line(i) := r_wdata(i) } }
          bsBeat := 0.U
          state := S.sLineWr
        }
      }
    }
    is (S.sLineWr) {
      io.bs_adr.valid := true.B
      when (io.bs_adr.fire) {
        bsBeat := bsBeat + 1.U
        when (bsBeat === (beats - 1).U) {
          state := Mux(op === CP.AP_OP_CONVERT.U, S.sMetaWr, S.sResp)
        }
      }
    }
    is (S.sMetaWr) {
      val m = Wire(new Meta)
      m.x := true.B
      m.owner := owner
      metaWen := true.B
      metaWaddr := set
      metaWdata := pack(m)
      metaWmask := UIntToOH(way, ways)
      result := Mux(sawDirty, 2.U, 1.U)
      state := S.sResp
    }
    is (S.sScan) {
      metaRdSet := iter(setBits - 1, 0)
      state := S.sScanWait
    }
    is (S.sScanWait) {
      val m = metaOut(way)
      when (m.x) {
        result := Cat(1.U(1.W), 0.U((63 - 16 - ownerBits).W), m.owner, 0.U((16 - setBits).W), iter(setBits - 1, 0))
        state := S.sResp
      } .elsewhen (iter === (sets - 1).U) {
        result := 0.U
        state := S.sResp
      } .otherwise {
        iter := iter + 1.U
        state := S.sScan
      }
    }
    is (S.sClear) {
      metaWen := true.B
      metaWaddr := iter(setBits - 1, 0)
      metaWdata := 0.U
      metaWmask := UIntToOH(way, ways)
      iter := iter + 1.U
      when (iter === (sets - 1).U) { state := S.sResp }
    }
  }

  // ---------------------------------------------------------------- response
  val lgBeat = log2Ceil(beatBytes)
  val respBeats = Mux(isGet && r_size > lgBeat.U, 1.U << (r_size - lgBeat.U), 1.U)
  val respCount = RegInit(0.U((beatBits + 1).W))
  val firstBeat = if (beats > 1) r_addr(log2Ceil(blockBytes) - 1, log2Ceil(beatBytes)) else 0.U
  val beatSel = firstBeat + respCount
  val lineBeat = Cat((0 until beatBytes).reverse.map(b => line((beatSel << log2Ceil(beatBytes)) + b.U)))
  // scalar results are returned replicated across the beat, so any byte lane of the request sees them
  val scalarBeat = Fill(beatBytes / 8 max 1, result)(8 * beatBytes - 1, 0)
  io.d.valid := state === S.sResp
  io.d.bits := Mux(isGet,
    edge.AccessAck(r_source, r_size, Mux(useLine, lineBeat, scalarBeat), r_denied, r_denied),
    edge.AccessAck(r_source, r_size, r_denied))
  when (io.d.fire) {
    respCount := respCount + 1.U
    when (respCount + 1.U === respBeats) {
      respCount := 0.U
      state := S.sIdle
    }
  }
}
