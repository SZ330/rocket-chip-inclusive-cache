/*
 * CacheFlex (TASK-8, Phase 2 Stage A): the L2-side SPM engine of the CacheFlex InclusiveCache
 * (L2-001 v1.5.0 L2-c, L2-d, L2-e, L2-f, L2-h, L2-j; protocol results/phase2/rtl_cf/SIDEBAND.md).
 * Elaborated ONLY when CacheFlexKey is set.
 *
 * Mechanism (one sideband op at a time, FIFO; Stage A issues one op at a time anyway):
 *  - Slot table (L2-c): SyncReadMem(nSets) x Vec(nWays){x, owner}, wiped to 0 after reset, written only
 *    by TAG (x=1, owner) and DEALLOC (x=0). The directory entry of a live slot is INVALID.
 *  - Set quiesce (per-set serialization): before touching the directory or data of set S the engine
 *    takes the inner-A channel (external A traffic is held off at a message boundary), keeps the
 *    control (X) channel, and waits until no MSHR owns S and no request for S was accepted for two
 *    cycles. From then on only the engine creates A/X work for S; inner Releases (channel C) may still
 *    arrive and are handled by the ordinary scheduler (they never change a line's tag/validity).
 *  - PREPARE (L2-e): raw directory read of set S, entry `way`; if valid, an ordinary control FLUSH of
 *    exactly that line (tag, set) through the scheduler/MSHR flush flow (probe L1 to N if clients,
 *    Release[Data] to the outer level if dirty, directory := INVALID); then zero-fill of the slot
 *    through the SPM data port. convDirty iff the flush scheduled a ReleaseData for S, else convClean.
 *  - TAG: slot-table write x=1/owner (asserts it never re-tags another owner's live slot).
 *  - Data: dedicated SPM port in CFBankedStore (lowest priority + age promotion), guarded by the
 *    SourceD run-ahead hazard check (the evict_req/evict_safe comparator, borrowed for one cycle).
 *    Sub-8B byte enables are RMW of the whole slot here (R1).
 *  - CP_FETCH (L2-f): raw directory lookup of set(pa) under quiesce. Hit: internal non-caching Get
 *    (source `cfInnerSource`, outside every client's range => clientBit 0) through SinkA = the
 *    ordinary Get-hit MSHR flow (probe L1 to B if TRUNK, directory writeback); the AccessAckData beats
 *    are diverted into the staging buffer. Miss: outer Get (source `cfOuterSource`) whose AccessAckData
 *    beats are diverted into staging; no directory/way write; denied/corrupt => BUS_ERROR + errAddr.
 *  - WB / DEALLOC spill: internal PutFullData through SinkA = the ordinary coherent Put flow (probe
 *    L1 copies to N, merge, dirty; allocate on miss). AccessAck.denied => BUS_ERROR.
 *  - CacheFlex (TASK-8) owner-scoped PRESERVE (ISA_ABI §2 "Spill layout & scope", L2-001 v1.6.0 §5.4
 *    step 4): DEALLOC spills only x==1 slots of wayMask whose owner == req.owner; every other x==1 slot
 *    of wayMask (other owners' on PRESERVE, all of them on DISCARD) is WIPED by a zero-fill through the
 *    SPM data port, never written to the backing; x==0 slots are untouched; then x := 0 for every slot
 *    of the returned ways (step 5).
 *  - CacheFlex (TASK-8) DL_CHK (spill target validity pre-check): the same set sweep, read-only (no
 *    slot-table write, no data/directory access, no quiesce); one response per live owned slot of
 *    wayMask (live = 1, off = (rank(way, wayMap) * sets + set) * 64), then a terminator (live = 0,
 *    last = 1). The core checks backing + off for every beat before it sends the real DEALLOC.
 *  - CacheFlex (TASK-22) progress: both sweeps pulse SpmL2Port.progress once per completed set (sDlWr).
 *    A fully used 7-way PRESERVE deallocate runs ~10^5 cycles; the core counts each pulse as forward
 *    progress for its sim-only no-commit watchdog (SpmCoreHookup), so only a stalled sweep trips it.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.cacheflex._
import MetaData._

class CFSlotEntry(ownerBits: Int) extends Bundle
{
  val x     = Bool()
  val owner = UInt(ownerBits.W)
}

class CFFlushReq(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val tag = UInt(params.tagBits.W)
  val set = UInt(params.setBits.W)
}

// CacheFlex (TASK-22): one performed PREPARE (first-touch conversion), for the sim-only conversion monitor
class CFPrepEvt(params: InclusiveCacheParameters, cf: CacheFlexParams) extends InclusiveCacheBundle(params)
{
  val set     = UInt(params.setBits.W)
  val way     = UInt(params.wayBits.W)
  val owner   = UInt(cf.ownerBits.W)
  val kind    = UInt(SpmKind.width.W)   // sideband op that triggered the PREPARE
  val flushed = Bool()                  // the way held a valid line that was flushed
  val dirty   = Bool()                  // the engine's classification (= the convDirty pulse)
}

class CFEngine(params: InclusiveCacheParameters, cf: CacheFlexParams, cfInnerSource: Int, cfOuterSource: Int) extends Module
{
  val g = CFStoreGeometry(params)
  val nWays     = params.cache.ways
  val nSets     = params.cache.sets
  val slotBytes = params.cache.blockBytes
  val innerBeat = params.inner.manager.beatBytes
  val outerBeat = params.outer.manager.beatBytes
  require (cf.nWays == nWays && cf.nSets == nSets && cf.slotBytes == slotBytes,
    s"CacheFlex: CacheFlexParams geometry (${cf.nWays}x${cf.nSets}x${cf.slotBytes}) != L2 (${nWays}x${nSets}x${slotBytes})")
  require (cfInnerSource < (1 << params.inner.bundle.sourceBits))
  require (cfOuterSource < (1 << params.outer.bundle.sourceBits))
  require (cf.paddrBits <= params.inner.bundle.addressBits)

  val io = IO(new Bundle {
    val spm      = Flipped(new SpmL2Port(cf))
    val spmWays  = Output(UInt(nWays.W))                      // victim exclusion mask
    // set quiesce
    val qSet     = Output(UInt(params.setBits.W))
    val qBusy    = Input(Bool())
    val wantA    = Output(Bool())
    val ownA     = Input(Bool())
    val xIdle    = Input(Bool())
    // internal non-caching client (inner A in, inner D out)
    val a        = Decoupled(new TLBundleA(params.inner.bundle))
    val d        = Flipped(Decoupled(new TLBundleD(params.inner.bundle)))
    // outer non-allocating Get
    val oa       = Decoupled(new TLBundleA(params.outer.bundle))
    val od       = Flipped(Decoupled(new TLBundleD(params.outer.bundle)))
    // forced-line flush through the X (control) request path
    val x        = Decoupled(new CFFlushReq(params))
    val xResp    = Flipped(Valid(Bool()))
    val relData  = Input(Bool())                              // ReleaseData scheduled for qSet
    // directory raw read
    val dirRead   = Decoupled(UInt(params.setBits.W))
    val dirResult = Flipped(Valid(Vec(nWays, new DirectoryEntry(params))))
    // data store SPM port
    val bs       = Decoupled(new CFSpmStoreReq(params))
    val bsRData  = Input(Vec(g.numBanks, UInt(g.codeBits.W)))
    // SourceD run-ahead hazard check
    val haz      = Valid(new SourceDHazard(params))
    val hazSafe  = Input(Bool())
    // CacheFlex (TASK-22): sim-only conversion monitor tap (same cycle as the convClean/convDirty pulse)
    val prepEvt  = Valid(new CFPrepEvt(params, cf))
  })

  // ------------------------------------------------------------------ state
  val sIdle = 0.U(5.W)
  val sWipe = 1.U(5.W)
  val sTblRd = 2.U(5.W)
  val sTblChk = 3.U(5.W)
  val sQuiesce = 4.U(5.W)
  val sDirRd = 5.U(5.W)
  val sDirWait = 6.U(5.W)
  val sFlushReq = 7.U(5.W)
  val sFlushWait = 8.U(5.W)
  val sPrepDone = 9.U(5.W)
  val sHaz = 10.U(5.W)
  val sRdIssue = 11.U(5.W)
  val sRdW1 = 12.U(5.W)
  val sRdW2 = 13.U(5.W)
  val sWrIssue = 14.U(5.W)
  val sAfter = 15.U(5.W)
  val sASend = 16.U(5.W)
  val sDWait = 17.U(5.W)
  val sOASend = 18.U(5.W)
  val sODWait = 19.U(5.W)
  val sResp = 20.U(5.W)
  val sDlRd = 21.U(5.W)
  val sDlRow = 22.U(5.W)
  val sDlWay = 23.U(5.W)
  val sDlWr = 24.U(5.W)
  val state = RegInit(sWipe)  // (states are 5-bit constants above)

  val r = Reg(new SpmReq(cf))                // the op being processed
  val step = RegInit(0.U(4.W))               // op-local sequencing step (see sAfter)
  val ret = Reg(UInt(state.getWidth.W))      // continuation of the read/write/hazard sub-sequence
  val retPrep = Reg(UInt(state.getWidth.W))  // continuation of PREPARE
  val hazNext = Reg(UInt(state.getWidth.W))  // sRdIssue or sWrIssue after the hazard check
  val curSet = Reg(UInt(params.setBits.W))
  val curWay = Reg(UInt(params.wayBits.W))
  val zeroing = RegInit(false.B)
  val rowCnt = RegInit(0.U(max1(g.rowSelBits).W))
  val buf = Reg(Vec(slotBytes, UInt(8.W)))   // slot read/merge buffer
  val holdA = RegInit(false.B)
  val quiet = RegInit(0.U(2.W))
  val qSetR = Reg(UInt(params.setBits.W))
  val slotEnt = Reg(new CFSlotEntry(cf.ownerBits))
  val wasX0 = Reg(Bool())
  val dirtySeen = Reg(Bool())
  val convCleanP = RegInit(false.B)
  val convDirtyP = RegInit(false.B)
  val chkFault = RegInit(false.B)
  val respStatus = Reg(UInt(SpmStatus.width.W))
  val respUntagged = Reg(Bool())
  val respErrAddr = Reg(UInt(cf.paddrBits.W))
  val respData = Reg(Bool())                 // resp carries the slot data (LD)
  val dlActive = RegInit(false.B)
  val dlCand = Reg(UInt(nWays.W))            // CacheFlex (TASK-8): ways of curSet still to spill / wipe / report
  val dlSpill = Reg(UInt(nWays.W))           // CacheFlex (TASK-8): ... of which spilled (own live, PRESERVE)
  val dlErr = Reg(Bool())
  val beatCnt = RegInit(0.U(8.W))
  val errSeen = Reg(Bool())
  val cpHit = Reg(Bool())
  val flushTag = Reg(UInt(params.tagBits.W))
  val prepCount = RegInit(false.B)
  val putAcked = RegInit(false.B)
  val respLive = RegInit(false.B)            // CacheFlex (TASK-8): DL_CHK beat carries an offset
  val respOff = Reg(UInt(log2Ceil(nWays * nSets * slotBytes).W))
  val prepFlushed = Reg(Bool())              // CacheFlex (TASK-22): PREPARE flushed a valid line (monitor only)

  def max1(x: Int) = if (x < 1) 1 else x

  // CP staging buffer (L2-j; nCpStage = 1 at Stage A, <= one slot per CP op)
  val stage = Reg(Vec(slotBytes, UInt(8.W)))
  val stageValid = RegInit(false.B)

  // ------------------------------------------------------------------ slot table (L2-c)
  val tbl = SyncReadMem(nSets, Vec(nWays, new CFSlotEntry(cf.ownerBits)))
  val tblRen   = WireDefault(false.B)
  val tblRaddr = WireDefault(r.set)
  val tblRow   = tbl.read(tblRaddr, tblRen)
  val tblWen   = WireDefault(false.B)
  val tblWaddr = WireDefault(r.set)
  val tblWdata = Wire(Vec(nWays, new CFSlotEntry(cf.ownerBits)))
  val tblWmask = WireDefault(0.U(nWays.W))
  tblWdata := DontCare
  when (tblWen) { tbl.write(tblWaddr, tblWdata, tblWmask.asBools) }

  val wipeCnt = RegInit(0.U((params.setBits + 1).W))

  // ------------------------------------------------------------------ defaults
  io.spm.req.ready := false.B
  io.spm.resp.valid := state === sResp
  io.spm.resp.bits.kind := r.kind
  io.spm.resp.bits.status := respStatus
  io.spm.resp.bits.data := Mux(respData, buf.asUInt, 0.U)
  io.spm.resp.bits.untagged := respUntagged
  io.spm.resp.bits.errAddr := respErrAddr
  io.spm.resp.bits.last := Mux(r.kind === SpmKind.DL_CHK, !respLive, r.last)
  io.spm.resp.bits.live := respLive
  io.spm.resp.bits.off := respOff
  io.spm.convClean := convCleanP
  io.spm.convDirty := convDirtyP
  // CacheFlex (TASK-22): forward progress of a DEALLOC / DL_CHK sweep, one pulse per completed set. The
  // core uses it only to hold off its sim-only no-commit watchdog while the spm_deallocate is pending; a
  // stalled sweep (quiesce, Put ack, DL_CHK beat never taken) stops the pulses and the watchdog fires.
  io.spm.progress := state === sDlWr
  io.prepEvt.valid        := convCleanP || convDirtyP
  io.prepEvt.bits.set     := curSet
  io.prepEvt.bits.way     := curWay
  io.prepEvt.bits.owner   := r.owner
  io.prepEvt.bits.kind    := r.kind
  io.prepEvt.bits.flushed := prepFlushed
  io.prepEvt.bits.dirty   := convDirtyP
  convCleanP := false.B
  convDirtyP := false.B

  io.spmWays := io.spm.wayMap | Mux(dlActive, r.wayMask, 0.U)
  io.qSet := qSetR
  io.wantA := holdA

  io.a.valid := false.B
  io.a.bits := 0.U.asTypeOf(io.a.bits)
  io.d.ready := true.B
  io.oa.valid := false.B
  io.oa.bits := 0.U.asTypeOf(io.oa.bits)
  io.od.ready := true.B
  io.x.valid := false.B
  io.x.bits.tag := 0.U
  io.x.bits.set := curSet
  io.dirRead.valid := false.B
  io.dirRead.bits := qSetR
  io.bs.valid := false.B
  io.bs.bits.write := false.B
  io.bs.bits.way := curWay
  io.bs.bits.set := curSet
  io.bs.bits.row := rowCnt
  io.bs.bits.mask := ~0.U(g.numBanks.W)
  io.bs.bits.data := VecInit(Seq.tabulate(g.numBanks) { i =>
    val base = i * params.micro.writeBytes
    val rowBase = rowCnt * g.rowBytes.U
    Mux(zeroing, 0.U, Cat(Seq.tabulate(params.micro.writeBytes) { b => buf(rowBase + (base + b).U) }.reverse))
  })
  io.haz.valid := false.B
  io.haz.bits.set := curSet
  io.haz.bits.way := curWay

  // ------------------------------------------------------------------ helpers
  val isLD   = r.kind === SpmKind.LD
  val isST   = r.kind === SpmKind.ST
  val isCPC  = r.kind === SpmKind.CP_COMMIT
  val isWB   = r.kind === SpmKind.WB
  val isCPF  = r.kind === SpmKind.CP_FETCH
  val isTAG  = r.kind === SpmKind.TAG
  val isCHK  = r.kind === SpmKind.CHK
  val isDL   = r.kind === SpmKind.DEALLOC
  val isDLC  = r.kind === SpmKind.DL_CHK

  val (paTag, paSet, paOff) = params.parseAddress(r.pa)
  val lgBytes = OHToUInt(r.bytes(log2Ceil(slotBytes), 0))  // bytes is a power of two (asserted)
  val nInnerBeats = Mux(r.bytes <= innerBeat.U, 1.U, r.bytes >> log2Ceil(innerBeat))
  val nOuterBeats = Mux(r.bytes <= outerBeat.U, 1.U, r.bytes >> log2Ceil(outerBeat))
  val ownerFault = slotEnt.x && slotEnt.owner =/= r.owner

  // WB / DEALLOC put source data: slot bytes starting at subOff (WB) or 0 (DEALLOC spill)
  val putShift = Mux(isDL, 0.U, r.subOff)
  val putData  = buf.asUInt >> (putShift << 3)
  val dlRank   = PopCount(r.wayMap & ((1.U << curWay) - 1.U)(nWays-1, 0))
  val dlOff    = ((dlRank << params.setBits) | curSet) << params.offsetBits   // logical SPM offset
  val dlAddr   = r.pa + dlOff
  val putAddr  = Mux(isDL, dlAddr, r.pa)(cf.paddrBits-1, 0)
  val putBytes = Mux(isDL, slotBytes.U, r.bytes)
  val putLg    = Mux(isDL, log2Ceil(slotBytes).U, lgBytes)
  val putBeats = Mux(isDL, (slotBytes / innerBeat).U, nInnerBeats)

  // CP_COMMIT: staging (normalised to byte 0) placed at subOff, written where mask & span
  val spanMask = VecInit(Seq.tabulate(slotBytes) { b => b.U >= r.subOff && b.U < (r.subOff +& r.bytes) }).asUInt
  val stageShifted = (stage.asUInt << (r.subOff << 3))(slotBytes*8-1, 0)
  val cpMask = r.mask & spanMask

  def gotoRead(next: UInt): Unit = { ret := next; hazNext := sRdIssue; rowCnt := 0.U; state := sHaz }
  def gotoWrite(next: UInt, zero: Boolean): Unit = { ret := next; hazNext := sWrIssue; rowCnt := 0.U; zeroing := zero.B; state := sHaz }
  def respond(status: UInt): Unit = { respStatus := status; state := sResp }
  def tagWrite(): Unit = {
    tblWen := true.B
    tblWaddr := curSet
    tblWmask := UIntToOH(curWay, nWays)
    tblWdata.foreach { e => e.x := true.B; e.owner := r.owner }
    assert (!(slotEnt.x && slotEnt.owner =/= r.owner), "CacheFlex: TAG of a live slot owned by another owner")
  }

  // A PutFullData's AccessAck may arrive before its last beat was sent (SourceD acks after beat 0)
  val putAckNow = io.d.valid && !isCPF && (state === sASend || state === sDWait)
  when (putAckNow) {
    putAcked := true.B
    errSeen := io.d.bits.denied || io.d.bits.corrupt
    dlErr := dlErr || io.d.bits.denied || io.d.bits.corrupt
  }

  // ------------------------------------------------------------------ FSM
  switch (state) {
    is (sWipe) {
      tblWen := true.B
      tblWaddr := wipeCnt(params.setBits-1, 0)
      tblWmask := ~0.U(nWays.W)
      tblWdata.foreach { e => e.x := false.B; e.owner := 0.U }
      wipeCnt := wipeCnt + 1.U
      when (wipeCnt === (nSets-1).U) { state := sIdle }
    }

    is (sIdle) {
      io.spm.req.ready := true.B
      when (io.spm.req.fire) {
        val q = io.spm.req.bits
        r := q
        step := 0.U
        respData := false.B
        respUntagged := false.B
        respErrAddr := 0.U
        respStatus := SpmStatus.OK
        respLive := false.B
        curSet := q.set
        curWay := q.way
        qSetR := q.set
        val slotOp = q.kind === SpmKind.LD || q.kind === SpmKind.ST || q.kind === SpmKind.CP_COMMIT || q.kind === SpmKind.WB
        assert (!slotOp || io.spm.wayMap(q.way), "CacheFlex: SPM slot access to a way that is not in WAY_MAP")
        assert (!(q.kind === SpmKind.CP_FETCH) || !stageValid, "CacheFlex: CP staging entry reused before CP_COMMIT/CP_ABORT")
        assert (!(q.kind === SpmKind.CP_COMMIT) || stageValid, "CacheFlex: CP_COMMIT without a fetched staging entry")
        when (q.kind === SpmKind.CP_FETCH) {
          assert (q.bytes >= 8.U && q.bytes <= slotBytes.U && PopCount(q.bytes) === 1.U &&
                  (q.pa & (q.bytes - 1.U)) === 0.U, "CacheFlex: CP_FETCH must be a naturally aligned power-of-2 span within one line")
          qSetR := params.parseAddress(q.pa)._2
          holdA := true.B
          quiet := 0.U
          ret := sDirRd
          state := sQuiesce
        } .elsewhen (q.kind === SpmKind.CP_ABORT) {
          stageValid := false.B
          state := sResp
        } .elsewhen (q.kind === SpmKind.DEALLOC) {
          dlActive := true.B
          dlErr := false.B
          holdA := true.B
          curSet := 0.U
          state := sDlRd
        } .elsewhen (q.kind === SpmKind.DL_CHK) {
          // CacheFlex (TASK-8): read-only sweep of the slot table (no quiesce, no victim exclusion)
          curSet := 0.U
          state := sDlRd
        } .elsewhen (q.kind === SpmKind.LD || q.kind === SpmKind.ST || q.kind === SpmKind.CP_COMMIT ||
                     q.kind === SpmKind.WB || q.kind === SpmKind.TAG || q.kind === SpmKind.CHK) {
          state := sTblRd
        } .otherwise {
          state := sResp // unknown kind: no effect
        }
      }
    }

    // ---- slot-table lookup (owner rule, L2-e / §11)
    is (sTblRd) {
      tblRen := true.B
      tblRaddr := curSet
      state := sTblChk
    }
    is (sTblChk) {
      val e = tblRow(curWay)
      slotEnt := e
      wasX0 := !e.x
      val fault = e.x && e.owner =/= r.owner
      when (isCHK) {
        val f = chkFault || fault
        when (r.last) { chkFault := false.B; respond(Mux(f, SpmStatus.OWNER_FAULT, SpmStatus.OK)) }
          .otherwise  { chkFault := f; state := sIdle }
      } .elsewhen (isTAG) {
        when (fault) { respond(SpmStatus.OWNER_FAULT) }
          .otherwise {
            when (!e.x) {
              tblWen := true.B
              tblWaddr := curSet
              tblWmask := UIntToOH(curWay, nWays)
              tblWdata.foreach { x => x.x := true.B; x.owner := r.owner }
            }
            respond(SpmStatus.OK)
          }
      } .elsewhen (fault) {
        respond(SpmStatus.OWNER_FAULT) // zero effect (ISA-04); CP staging is kept for the abort
      } .otherwise {
        holdA := true.B
        quiet := 0.U
        ret := sAfter
        state := sQuiesce
      }
    }

    // ---- per-set serialization
    is (sQuiesce) {
      val ok = io.ownA && io.xIdle && !io.qBusy
      quiet := Mux(ok, Mux(quiet === 3.U, 3.U, quiet + 1.U), 0.U)
      when (ok && quiet >= 2.U) { state := ret }
    }

    // ---- PREPARE: forced-way flush + zero fill (entered with retPrep set)
    is (sDirRd) {
      io.dirRead.valid := true.B
      io.dirRead.bits := qSetR
      when (io.dirRead.fire) { state := sDirWait }
    }
    is (sDirWait) {
      when (io.dirResult.valid) {
        val ways = io.dirResult.bits
        when (isCPF) {
          val hits = VecInit(ways.map(w => w.state =/= INVALID && w.tag === paTag)).asUInt
          assert (PopCount(hits) <= 1.U)
          cpHit := hits.orR
          beatCnt := 0.U
          errSeen := false.B
          state := Mux(hits.orR, sASend, sOASend)
        } .otherwise {
          val e = ways(curWay)
          dirtySeen := false.B
          prepFlushed := e.state =/= INVALID
          when (e.state =/= INVALID) {
            flushTag := e.tag
            state := sFlushReq
          } .otherwise {
            state := sPrepDone
          }
        }
      }
    }
    is (sFlushReq) {
      io.x.valid := true.B
      io.x.bits.tag := flushTag
      io.x.bits.set := curSet
      when (io.relData) { dirtySeen := true.B }
      when (io.x.fire) { state := sFlushWait }
    }
    is (sFlushWait) {
      when (io.relData) { dirtySeen := true.B }
      when (io.xResp.valid) { state := sPrepDone }
    }
    is (sPrepDone) {
      // zero-fill the slot, then count the PREPARE and continue
      gotoWrite(retPrep, zero = true)
      prepCount := true.B
    }

    // ---- SourceD hazard check, then SPM data port reads / writes of slot (curSet, curWay)
    is (sHaz) {
      io.haz.valid := true.B
      when (io.hazSafe) { state := hazNext }
    }
    is (sRdIssue) {
      io.bs.valid := true.B
      io.bs.bits.write := false.B
      when (io.bs.fire) { state := sRdW1 }
    }
    is (sRdW1) { state := sRdW2 }
    is (sRdW2) {
      for (i <- 0 until g.numBanks; b <- 0 until params.micro.writeBytes) {
        buf(rowCnt * g.rowBytes.U + (i * params.micro.writeBytes + b).U) := io.bsRData(i)(8*b+7, 8*b)
      }
      when (rowCnt === (g.rowsPerSlot-1).U) { state := ret }
        .otherwise { rowCnt := rowCnt + 1.U; state := sRdIssue }
    }
    is (sWrIssue) {
      io.bs.valid := true.B
      io.bs.bits.write := true.B
      when (io.bs.fire) {
        when (rowCnt === (g.rowsPerSlot-1).U) {
          zeroing := false.B
          state := ret
          when (prepCount) {
            prepCount := false.B
            convCleanP := !dirtySeen
            convDirtyP := dirtySeen
          }
        } .otherwise { rowCnt := rowCnt + 1.U }
      }
    }

    // ---- op sequencing after the set is quiesced (LD / ST / CP_COMMIT / WB)
    is (sAfter) {
      step := step + 1.U
      switch (step) {
        is (0.U) { // PREPARE iff x == 0
          when (wasX0) { retPrep := sAfter; state := sDirRd }
        }
        is (1.U) { // TAG for LD.tag / WB source (ST and CP_COMMIT tag after their write)
          when (wasX0 && ((isLD && r.tag) || isWB)) { tagWrite() }
        }
        is (2.U) { gotoRead(sAfter) }
        is (3.U) {
          when (isLD) {
            respData := true.B
            respUntagged := wasX0 && !r.tag
            respond(SpmStatus.OK)
          } .elsewhen (isST) {
            for (b <- 0 until slotBytes) { when (r.mask(b)) { buf(b) := r.data(8*b+7, 8*b) } }
          } .elsewhen (isCPC) {
            for (b <- 0 until slotBytes) { when (cpMask(b)) { buf(b) := stageShifted(8*b+7, 8*b) } }
          } .otherwise { // WB: coherent write of `bytes` at pa
            beatCnt := 0.U
            errSeen := false.B
            putAcked := false.B
            ret := sAfter
            state := sASend
          }
        }
        is (4.U) {
          when (isWB) {
            respErrAddr := r.pa
            respond(Mux(errSeen, SpmStatus.BUS_ERROR, SpmStatus.OK))
          } .otherwise { gotoWrite(sAfter, zero = false) }
        }
        is (5.U) { // ST / CP_COMMIT: commit-gated TAG rides with the install
          when (wasX0) { tagWrite() }
          when (isCPC) { stageValid := false.B }
          respond(SpmStatus.OK)
        }
      }
    }

    // ---- internal inner-A client: CP_FETCH hit Get, WB / DEALLOC PutFullData
    is (sASend) {
      io.a.valid := io.ownA
      io.a.bits.source  := cfInnerSource.U
      io.a.bits.mask    := ~0.U(innerBeat.W)
      io.a.bits.corrupt := false.B
      when (isCPF) {
        io.a.bits.opcode  := TLMessages.Get
        io.a.bits.size    := lgBytes
        io.a.bits.address := r.pa
      } .otherwise {
        io.a.bits.opcode  := TLMessages.PutFullData
        io.a.bits.size    := putLg
        io.a.bits.address := putAddr
        io.a.bits.data    := (putData >> (beatCnt << log2Ceil(8*innerBeat)))(8*innerBeat-1, 0)
      }
      when (io.a.fire) {
        val last = isCPF || beatCnt === putBeats - 1.U
        beatCnt := Mux(last, 0.U, beatCnt + 1.U)
        when (last) { state := Mux(!isCPF && (putAcked || putAckNow), ret, sDWait) }
      }
    }
    is (sDWait) {
      when (io.d.valid) {
        when (isCPF) {
          for (k <- 0 until slotBytes / innerBeat; b <- 0 until innerBeat) {
            when (beatCnt === k.U) { stage(k*innerBeat + b) := io.d.bits.data(8*b+7, 8*b) }
          }
          val bad = io.d.bits.denied || io.d.bits.corrupt
          when (bad && !errSeen) { respErrAddr := r.pa + (beatCnt << log2Ceil(innerBeat)) }
          val err = errSeen || bad
          errSeen := err
          beatCnt := beatCnt + 1.U
          when (beatCnt === nInnerBeats - 1.U) {
            stageValid := !err
            respond(Mux(err, SpmStatus.BUS_ERROR, SpmStatus.OK))
          }
        }
      }
      when (!isCPF && (putAcked || putAckNow)) { state := ret }
    }

    // ---- outer non-allocating Get (CP_FETCH miss); beats diverted to staging
    is (sOASend) {
      io.oa.valid := true.B
      io.oa.bits.opcode  := TLMessages.Get
      io.oa.bits.param   := 0.U
      io.oa.bits.size    := lgBytes
      io.oa.bits.source  := cfOuterSource.U
      io.oa.bits.address := params.expandAddress(paTag, paSet, paOff)
      io.oa.bits.mask    := ~0.U(outerBeat.W)
      io.oa.bits.corrupt := false.B
      when (io.oa.fire) { state := sODWait }
    }
    is (sODWait) {
      when (io.od.valid) {
        for (k <- 0 until slotBytes / outerBeat; b <- 0 until outerBeat) {
          when (beatCnt === k.U) { stage(k*outerBeat + b) := io.od.bits.data(8*b+7, 8*b) }
        }
        val bad = io.od.bits.denied || io.od.bits.corrupt
        when (bad && !errSeen) { respErrAddr := r.pa + (beatCnt << log2Ceil(outerBeat)) }
        val err = errSeen || bad
        errSeen := err
        beatCnt := beatCnt + 1.U
        when (beatCnt === nOuterBeats - 1.U) {
          stageValid := !err
          respond(Mux(err, SpmStatus.BUS_ERROR, SpmStatus.OK))
        }
      }
    }

    // ---- DEALLOC: sweep every set; spill live slots of wayMask owned by req.owner if preserve; clear x
    // ---- DL_CHK (CacheFlex TASK-8): same sweep, report the offset of each live owned slot, no write
    is (sDlRd) {
      tblRen := true.B
      tblRaddr := curSet
      state := sDlRow
    }
    is (sDlRow) {
      // CacheFlex (TASK-8): DL_CHK candidates = live slots of wayMask owned by req.owner; DEALLOC
      // candidates = every live slot of wayMask: spilled if owned by req.owner and PRESERVE, else wiped by
      // zero-fill (L2-001 v1.6.0 §5.4 step 4). Only candidate ways are visited (priority-encoded), so a set
      // without candidates costs 3 cycles: the DL_CHK + DEALLOC sweeps of one spm_deallocate must stay
      // well inside BOOM's 2^14-cycle no-commit hang detector.
      val live = VecInit((0 until nWays).map { w => r.wayMask(w) && tblRow(w).x }).asUInt
      val own  = VecInit((0 until nWays).map { w => tblRow(w).owner === r.owner }).asUInt
      val cm   = Mux(isDLC, live & own, live)
      dlCand  := cm
      dlSpill := Mux(r.preserve && !isDLC, live & own, 0.U)
      step := 0.U
      curWay := PriorityEncoder(cm)
      state := Mux(cm === 0.U, sDlWr, sDlWay)
    }
    is (sDlWay) {
      // entered only with curWay a candidate (dlCand(curWay))
      when (step === 0.U && isDLC) {
        step := 1.U
        respLive := true.B
        respOff := dlOff
        respStatus := SpmStatus.OK
        state := sResp            // continues at sDlWay (step 1 -> next way) after the beat is taken
      } .elsewhen (step === 0.U && dlSpill(curWay)) {
        // read the live slot, then spill it with a coherent PutFullData
        step := 1.U
        gotoRead(sDlWay)
      } .elsewhen (step === 0.U) {
        // CacheFlex (TASK-8): wipe (other owner's live slot, or any live slot on DISCARD): zero-fill
        step := 2.U
        gotoWrite(sDlWay, zero = true)
      } .elsewhen (step === 1.U && !isDLC) {
        step := 2.U
        beatCnt := 0.U
        putAcked := false.B
        ret := sDlWay
        state := sASend
      } .otherwise {
        step := 0.U
        val rest = dlCand & ~UIntToOH(curWay, nWays)
        dlCand := rest
        curWay := PriorityEncoder(rest)
        when (rest === 0.U) { state := sDlWr }
      }
    }
    is (sDlWr) {
      tblWen := !isDLC
      tblWaddr := curSet
      tblWmask := r.wayMask
      tblWdata.foreach { e => e.x := false.B; e.owner := 0.U }
      when (curSet === (nSets-1).U) {
        dlActive := false.B
        respErrAddr := r.pa
        respLive := false.B    // DL_CHK terminator (live = 0, last = 1)
        respond(Mux(dlErr && !isDLC, SpmStatus.BUS_ERROR, SpmStatus.OK))
      } .otherwise {
        curSet := curSet + 1.U
        state := sDlRd
      }
    }

    is (sResp) {
      when (io.spm.resp.fire) {
        when (isDLC && respLive) {
          respLive := false.B
          state := sDlWay       // CacheFlex (TASK-8): DL_CHK offset beat taken, continue the sweep
        } .otherwise {
          holdA := false.B
          state := sIdle
        }
      }
    }
  }

  // Inner / outer D beats are only expected while waiting for them
  assert (!io.d.valid  || state === sDWait || (state === sASend && !isCPF), "CacheFlex: unexpected inner D beat for the CF client")
  assert (!io.od.valid || state === sODWait, "CacheFlex: unexpected outer D beat for the CF Get")
  assert (!io.xResp.valid || state === sFlushWait, "CacheFlex: unexpected X response")
}
