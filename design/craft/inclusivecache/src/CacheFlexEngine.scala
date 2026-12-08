/*
 * CacheFlex L2 way-repurposing engine (SPM inside the InclusiveCache data/tag arrays).
 *
 *  - Per-line metadata extension: is_spm (8192 flops, reset to 0) + owner_id (1024 x 8 x 8b memory).
 *  - Logical SPM offset o -> rank = o / way_bytes, set = (o % way_bytes) / 64, physical way = rank-th set bit
 *    of WAY_MAP (ascending physical way order).
 *  - Dedicated SPM port: aperture requests (one 8-byte-or-smaller TL access at a time) go straight to the
 *    BankedStore sub-banks with no tag match and no coherence probes once the slot is in state X.
 *  - Lazy first-touch conversion: wait until no MSHR works on the set, read the directory entry of the target
 *    way; INVALID -> clean conversion; valid -> reuse the L2 flush machinery (X channel) which probes the inner
 *    L1 copy, writes dirty data back to memory and invalidates the line; a ReleaseData observed for that line
 *    makes it a dirty conversion. The slot is then zeroed and marked is_spm/owner.
 *  - Commands from the core (FIND_NEXT for preserve spills, WIPE for deallocation sweeps).
 */
package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._

object CacheFlexEngine {
  val CMD_FIND_NEXT = 1
  val CMD_WIPE      = 2
  val IDX_BITS      = 13 // 3 way bits + 10 set bits (1024 sets x 8 ways)
}

class CacheFlexApReq extends Bundle {
  val write  = Bool()
  val offset = UInt(32.W)   // logical SPM byte offset (aperture address - aperture base)
  val data   = UInt(64.W)
  val mask   = UInt(8.W)
}

class CacheFlexApResp extends Bundle {
  val data  = UInt(64.W)
  val error = Bool()
}

class CacheFlexEngineIO(params: InclusiveCacheParameters) extends Bundle {
  // aperture (dedicated SPM port)
  val ap_req  = Flipped(Decoupled(new CacheFlexApReq))
  val ap_resp = Decoupled(new CacheFlexApResp)
  // core sideband
  val wayMap     = Input(UInt(params.cache.ways.W))
  val owner      = Input(UInt(8.W))
  val cmd_valid  = Input(Bool())
  val cmd_bits   = Input(UInt(32.W))
  val cmd_done   = Output(Bool())
  val cmd_result = Output(UInt(32.W))
  val convClean  = Output(UInt(64.W))
  val convDirty  = Output(UInt(64.W))
  val idle       = Output(Bool())
  // scheduler hooks
  val dirReq      = Decoupled(UInt(params.setBits.W)) // ready = scheduler not using the directory this cycle
  val dirResp     = Flipped(Valid(Vec(params.cache.ways, new DirectoryEntry(params))))
  val dirWritePending = Input(Bool())
  val setBusy     = Input(Bool())                    // an MSHR is active on querySet
  val querySet    = Output(UInt(params.setBits.W))
  val flushReq    = Decoupled(new Bundle { val set = UInt(params.setBits.W); val tag = UInt(params.tagBits.W) })
  val flushResp   = Flipped(Valid(Bool()))
  val releaseSeen = Flipped(Valid(new Bundle { val set = UInt(params.setBits.W); val tag = UInt(params.tagBits.W); val dirty = Bool() }))
  // BankedStore SPM port
  val bs_adr  = Decoupled(new BankedStoreInnerAddressRW(params))
  val bs_wdat = new BankedStoreInnerPoison(params)
  val bs_rdat = Flipped(new BankedStoreInnerDecoded(params))
}

class CacheFlexEngine(params: InclusiveCacheParameters) extends Module {
  val io = IO(new CacheFlexEngineIO(params))

  val ways      = params.cache.ways
  val sets      = params.cache.sets
  val innerB    = params.inner.manager.beatBytes
  val beats     = params.cache.blockBytes / innerB
  val wayBytes  = sets * params.cache.blockBytes
  require(ways == 8 && sets == 1024 && params.cache.blockBytes == 64, "CacheFlex engine assumes the 512KiB/8-way/64B L2")
  require(innerB >= 8 && isPow2(innerB))

  // ---------------- metadata extension ----------------
  val isSpm   = RegInit(VecInit(Seq.fill(sets)(0.U(ways.W))))
  val ownerMem = Mem(sets, Vec(ways, UInt(8.W)))

  val convClean = RegInit(0.U(64.W))
  val convDirty = RegInit(0.U(64.W))
  io.convClean := convClean
  io.convDirty := convDirty

  // ---------------- logical -> physical mapping ----------------
  def rankToWay(rank: UInt, map: UInt): (Bool, UInt) = {
    // way = position of the (rank+1)-th set bit of map
    val prefix = (0 until ways).map(w => PopCount(map(w, 0)))       // #set bits in [0..w]
    val hits   = (0 until ways).map(w => map(w) && prefix(w) === (rank +& 1.U))
    (hits.reduce(_||_), OHToUInt(hits))
  }

  // ---------------- state ----------------
  val s_idle :: s_conv_quiet :: s_conv_dir :: s_conv_dir_wait :: s_flush_req :: s_flush_wait :: s_zero :: s_rd :: s_rd_wait :: s_wr :: s_resp :: s_find :: s_cmd_done :: Nil = Enum(13)
  val state = RegInit(s_idle)

  val r_req   = Reg(new CacheFlexApReq)
  val r_way   = Reg(UInt(params.wayBits.W))
  val r_set   = Reg(UInt(params.setBits.W))
  val r_beat  = Reg(UInt(params.innerBeatBits.max(1).W))
  val r_tag   = Reg(UInt(params.tagBits.W))
  val r_dirty = Reg(Bool())
  val r_err   = Reg(Bool())
  val r_rdata = Reg(UInt((innerB * 8).W))
  val zbeat   = Reg(UInt(log2Ceil(beats + 1).W))
  val rdwait  = Reg(UInt(2.W))

  // command handshake: process once per cmd_valid assertion
  val cmd_latched = RegInit(false.B)       // a command has been completed and cmd_valid is still high
  when (!io.cmd_valid) { cmd_latched := false.B }
  val cmd_op    = io.cmd_bits(1, 0)
  val cmd_mask  = io.cmd_bits(9, 2)
  val cmd_owner = io.cmd_bits(17, 10)
  val cmd_start = io.cmd_bits(30, 18)
  val find_idx  = Reg(UInt((CacheFlexEngine.IDX_BITS + 1).W))
  val cmd_res   = Reg(UInt(32.W))

  io.ap_req.ready  := state === s_idle && !(io.cmd_valid && !cmd_latched)
  io.ap_resp.valid := state === s_resp
  io.ap_resp.bits.error := r_err
  // return the 8-byte lane addressed by the request
  val laneSel = if (innerB > 8) r_req.offset(log2Ceil(innerB) - 1, 3) else 0.U
  io.ap_resp.bits.data := (r_rdata >> (laneSel << 6))(63, 0)
  io.cmd_done   := state === s_cmd_done
  io.cmd_result := cmd_res
  io.idle       := state === s_idle

  io.querySet := r_set
  io.dirReq.valid := state === s_conv_dir
  io.dirReq.bits  := r_set
  io.flushReq.valid := state === s_flush_req
  io.flushReq.bits.set := r_set
  io.flushReq.bits.tag := r_tag

  io.bs_adr.valid := state === s_zero || state === s_rd || state === s_wr
  io.bs_adr.bits.noop  := false.B
  io.bs_adr.bits.way   := r_way
  io.bs_adr.bits.set   := r_set
  io.bs_adr.bits.beat  := Mux(state === s_zero, zbeat, r_beat)
  io.bs_adr.bits.mask  := ~0.U(params.innerMaskBits.W)
  io.bs_adr.bits.write := state =/= s_rd
  // merge the written bytes into the beat read in s_rd
  val wmaskBytes = (r_req.mask.asUInt << (laneSel << 3))(innerB - 1, 0)
  val wdataBeat  = Fill(innerB / 8, r_req.data)
  val merged = Cat((0 until innerB).reverse.map { b =>
    Mux(wmaskBytes(b), wdataBeat(8 * b + 7, 8 * b), r_rdata(8 * b + 7, 8 * b))
  })
  io.bs_wdat.data := Mux(state === s_zero, 0.U, merged)

  switch (state) {
    is (s_idle) {
      when (io.cmd_valid && !cmd_latched) {
        when (cmd_op === CacheFlexEngine.CMD_WIPE.U) {
          for (s <- 0 until sets) { isSpm(s) := isSpm(s) & ~cmd_mask }
          cmd_res := 0.U
          state := s_cmd_done
        } .elsewhen (cmd_op === CacheFlexEngine.CMD_FIND_NEXT.U) {
          find_idx := cmd_start
          state := s_find
        } .otherwise {
          cmd_res := "hFFFFFFFF".U
          state := s_cmd_done
        }
      } .elsewhen (io.ap_req.fire) {
        val off  = io.ap_req.bits.offset
        val rank = off >> log2Ceil(wayBytes)
        val (ok, way) = rankToWay(rank(2, 0), io.wayMap)
        val set  = off(log2Ceil(wayBytes) - 1, 6)
        r_req  := io.ap_req.bits
        r_way  := way
        r_set  := set
        r_beat := (if (params.innerBeatBits > 0) off(5, log2Ceil(innerB)) else 0.U)
        val legal = ok && (rank >> 3) === 0.U
        r_err  := !legal
        r_rdata := 0.U
        val owners = ownerMem.read(set)
        val live = isSpm(set)(way) && owners(way) === io.owner
        state := Mux(!legal, s_resp, Mux(live, s_rd, s_conv_quiet))
      }
    }
    is (s_conv_quiet) {
      // no MSHR may be working on this set and no directory write may be in flight
      when (!io.setBusy && !io.dirWritePending) { state := s_conv_dir }
    }
    is (s_conv_dir) {
      when (io.dirReq.fire) { state := s_conv_dir_wait }
    }
    is (s_conv_dir_wait) {
      when (io.dirResp.valid) {
        val e = io.dirResp.bits(r_way)
        r_tag   := e.tag
        r_dirty := false.B
        zbeat   := 0.U
        state   := Mux(e.state === MetaData.INVALID, s_zero, s_flush_req)
      }
    }
    is (s_flush_req) {
      when (io.flushReq.fire) { state := s_flush_wait }
    }
    is (s_flush_wait) {
      when (io.releaseSeen.valid && io.releaseSeen.bits.set === r_set && io.releaseSeen.bits.tag === r_tag &&
            io.releaseSeen.bits.dirty) {
        r_dirty := true.B
      }
      when (io.flushResp.valid) { state := s_zero }
    }
    is (s_zero) {
      when (io.bs_adr.fire) {
        zbeat := zbeat + 1.U
        when (zbeat === (beats - 1).U) {
          isSpm(r_set) := isSpm(r_set) | UIntToOH(r_way, ways)
          val owners = Wire(Vec(ways, UInt(8.W)))
          owners := ownerMem.read(r_set)
          owners(r_way) := io.owner
          ownerMem.write(r_set, owners)
          when (r_dirty) { convDirty := convDirty + 1.U } .otherwise { convClean := convClean + 1.U }
          state := s_rd
        }
      }
    }
    is (s_rd) {
      when (io.bs_adr.fire) { rdwait := 0.U; state := s_rd_wait }
    }
    is (s_rd_wait) {
      rdwait := rdwait + 1.U
      when (rdwait === 1.U) {
        r_rdata := io.bs_rdat.data
        state := Mux(r_req.write, s_wr, s_resp)
      }
    }
    is (s_wr) {
      when (io.bs_adr.fire) { state := s_resp }
    }
    is (s_resp) {
      when (io.ap_resp.fire) { state := s_idle }
    }
    is (s_find) {
      val w = find_idx(12, 10)
      val st = find_idx(9, 0)
      val owners = ownerMem.read(st)
      val hit = !find_idx(13) && cmd_mask(w) && isSpm(st)(w) && owners(w) === cmd_owner
      when (find_idx(13)) {
        cmd_res := 0.U                              // bit 31 = 0 : none found
        state := s_cmd_done
      } .elsewhen (hit) {
        cmd_res := (1.U << 31) | find_idx(12, 0)    // bit 31 = found, [12:0] = way*1024 + set
        state := s_cmd_done
      } .otherwise {
        find_idx := find_idx + 1.U
      }
    }
    is (s_cmd_done) {
      cmd_latched := true.B
      state := s_idle
    }
  }
}
