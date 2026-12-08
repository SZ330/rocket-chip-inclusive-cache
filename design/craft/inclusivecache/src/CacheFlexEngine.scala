/*
 * CacheFlex: the L2-side SPM engine of the CacheFlex InclusiveCache (specs/MICROARCH_RTL_SPEC.md §2,
 * specs/ISA_ABI_SPEC.md §2 / §4.1; sideband types in rocket-chip cacheflex/SpmPort.scala). Ported from
 * the VLEN=128 Stage-A engine (TASK-8 / TASK-22 of the earlier project) and adapted to ISA_ABI v2.
 * Elaborated ONLY when CacheFlexKey is set. Constants: cacheflex.CacheFlexParams (generated) only.
 *
 * Mechanism (one sideband request beat at a time, FIFO; exactly one response per request beat, in order,
 * resp.last = req.last; DL_CHK is the only kind with a response stream):
 *  - Per-line metadata (MICROARCH §2.1): the slot table `tbl` below is the L2 directory-entry extension
 *    {is_spm (= x), owner_id}; see the comment at its declaration.
 *  - Multi-slot ops (ISA_ABI §2, VLEN = 1024): the core sends ONE spm_ld / spm_st (LD, ST, TAG) as two
 *    request beats (same way, set and set + 1, last = 0 then 1, data / mask per 64 B slot). Every beat
 *    is a complete, independent slot op: its own slot-table lookup, its own first-touch conversion
 *    (PREPARE) iff that slot is not yet X, its own response. VLEN = 256 (subOff in {0, 32}, 32 B) and
 *    VLEN = 512 (64 B) are one beat; LD returns and ST / CP_COMMIT take slot-aligned data / byte masks,
 *    and a PREPARE always converts / zero-fills the whole 64 B slot.
 *  - No owner fault (ISA_ABI v2): an access to an X slot owned by another owner simply proceeds and never
 *    re-stamps owner_id; only a non-X slot is stamped (with req.owner) when it converts.
 *  - Conversion counted once per slot: a PREPARE runs iff the slot is not X, and every op that PREPAREs
 *    (LD with tag = 1, ST, CP_COMMIT, WB, TAG) also sets x = 1 within the same op, so convClean /
 *    convDirty pulse exactly once per non-X -> X transition. LD with tag = 0 of a non-X slot has no side
 *    effect at all (returns zeros, untagged = 1); a following TAG converts and stamps it.
 *  - Set quiesce (per-set serialization): before touching the directory or data of set S the engine
 *    takes the inner-A channel (external A traffic is held off at a message boundary), keeps the
 *    control (X) channel, and waits until no MSHR owns S and no request for S was accepted for two
 *    cycles. From then on only the engine creates A/X work for S; inner Releases (channel C) may still
 *    arrive and are handled by the ordinary scheduler (they never change a line's tag/validity).
 *  - PREPARE (lazy first-touch conversion, MICROARCH §2.3): raw directory read of set S, entry `way`; if
 *    valid, an ordinary control FLUSH of exactly that line (tag, set) through the scheduler/MSHR flush
 *    flow (probe the L1 copy to N, Release[Data] to the outer level if dirty, directory := INVALID);
 *    then zero-fill of the slot through the SPM data port. convDirty iff the flush scheduled a
 *    ReleaseData for S, i.e. the line was dirty in L2 OR the L1 probe returned dirty data (ProbeAckData
 *    marks the L2 line dirty before its release); else convClean (incl. an absent / invalid line).
 *  - Data: dedicated SPM port in CFBankedStore (lowest priority + age promotion), guarded by the
 *    SourceD run-ahead hazard check (the evict_req/evict_safe comparator, borrowed for one cycle).
 *    Sub-8B byte enables are RMW of the whole slot here (R1).
 *  - CP_FETCH (non-allocating spm_cp source read): raw directory lookup of set(pa) under quiesce. Hit:
 *    internal non-caching Get (source `cfInnerSource`, outside every client's range => clientBit 0)
 *    through SinkA = the ordinary Get-hit MSHR flow (probe L1 to B if TRUNK); the AccessAckData beats
 *    are diverted into the staging buffer. Miss: outer Get (source `cfOuterSource`) whose AccessAckData
 *    beats are diverted into staging; no directory/way write; denied/corrupt => BUS_ERROR + errAddr.
 *  - WB / DEALLOC spill = WRITE-THROUGH of one full 64 B line L (ISA_ABI §4.1, manager note SPE-5), the
 *    `wt` sub-sequence: quiesce set(L) (A held, no MSHR on the set), raw directory lookup of L.
 *    Hit: internal PutFullData through SinkA = the ordinary Put-hit MSHR flow (probe every L1 copy toN,
 *    write the 64 B in place; never allocates: it is a hit), re-quiesce until that MSHR has retired, raw
 *    re-read of the entry and an engine directory write of the same entry with dirty := 0 (state / tag
 *    as the Put left them: clients cleared by the toN probe, TRUNK -> TIP). Miss: no directory / way
 *    write at all. Both: outer PutFullData of the 64 B (source cfOuterSource, outer D AccessAck diverted
 *    to the engine). The op responds / the spill pulses only after that AccessAck (memory updated);
 *    denied / corrupt on either Put => BUS_ERROR (WB) / dlErr (DEALLOC).
 *  - DEALLOC sweep (MICROARCH §2.5): every set, every way of wayMask: an X slot owned by req.owner is
 *    spilled on PRESERVE to pa + logical_off (logical_off = rank(way, pre-dealloc wayMap) * 64 KiB +
 *    set * 64, ascending way order), pulsing SpmL2Port.spill once per spilled slot; every other X slot
 *    (other owners' on PRESERVE, all of them on DISCARD) is WIPED by a zero-fill through the SPM data
 *    port, never written to the backing; non-X slots are untouched (their directory entries and data are
 *    never accessed); then x := 0 for every slot of the returned ways (valid / dirty of a live slot are
 *    already clear: its directory entry is INVALID). Returned ways stay victim-masked until the sweep ends.
 *  - DL_CHK (spill target validity pre-check): the same set sweep, read-only (no slot-table write, no
 *    data/directory access, no quiesce); one response per live owned slot of wayMask (live = 1,
 *    off = logical_off), then a terminator (live = 0, last = 1).
 *  - progress (TASK-22, BOOM no-commit watchdog): both sweeps pulse SpmL2Port.progress once per completed
 *    set (sDlWr) AND once per completed slot (spill acked / wipe written / DL_CHK beat taken), so the gap
 *    between pulses is bounded by ONE spill (one coherent PutFullData), not by a whole set of spills.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.cacheflex._
import _root_.cacheflex.{CacheFlexParams => P}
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
class CFPrepEvt(params: InclusiveCacheParameters, cf: CacheFlexHwParams) extends InclusiveCacheBundle(params)
{
  val set     = UInt(params.setBits.W)
  val way     = UInt(params.wayBits.W)
  val owner   = UInt(cf.ownerBits.W)
  val kind    = UInt(SpmKind.width.W)   // sideband op that triggered the PREPARE
  val flushed = Bool()                  // the way held a valid line that was flushed
  val dirty   = Bool()                  // the engine's classification (= the convDirty pulse)
}

class CFEngine(params: InclusiveCacheParameters, cf: CacheFlexHwParams, cfInnerSource: Int, cfOuterSource: Int) extends Module
{
  val g = CFStoreGeometry(params)
  val nWays     = params.cache.ways
  val nSets     = params.cache.sets
  val slotBytes = params.cache.blockBytes
  val innerBeat = params.inner.manager.beatBytes
  val outerBeat = params.outer.manager.beatBytes
  require (cf.nWays == nWays && cf.nSets == nSets && cf.slotBytes == slotBytes,
    s"CacheFlex: CacheFlexHwParams geometry (${cf.nWays}x${cf.nSets}x${cf.slotBytes}) != L2 (${nWays}x${nSets}x${slotBytes})")
  require (nWays == P.L2_WAYS && nSets == P.L2_SETS && slotBytes == P.L2_LINE_BYTES && P.L2_SLOT_BYTES == P.L2_LINE_BYTES &&
           nSets * slotBytes == P.L2_WAY_BYTES,
    s"CacheFlex: L2 bank geometry ${nWays}x${nSets}x${slotBytes} B != registry ${P.L2_WAYS}x${P.L2_SETS}x${P.L2_LINE_BYTES} B")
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
    // directory write (write-through: clear dirty of the in-place updated line; set quiesced)
    val dirWrite  = Decoupled(new DirectoryWrite(params))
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
  // write-through sub-sequence (WB / DEALLOC spill), entered via gotoWT
  val sWtRe = 25.U(5.W)      // after the in-place Put: re-quiesce (its MSHR must have retired)
  val sWtClr = 26.U(5.W)     // raw directory re-read of set(L)
  val sWtClrW = 27.U(5.W)
  val sWtDirW = 28.U(5.W)    // directory write: same entry, dirty := 0
  val sOPSend = 29.U(5.W)    // outer PutFullData beats
  val sOPWait = 30.U(5.W)    // outer AccessAck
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
  val wt = RegInit(false.B)                  // write-through sub-sequence active (sDirRd/sDirWait mode)
  val retW = Reg(UInt(5.W))                  // continuation of the write-through
  val wtWay = Reg(UInt(params.wayBits.W))    // hit way of L
  val wtEnt = Reg(new DirectoryEntry(params))
  val opAcked = RegInit(false.B)             // outer Put AccessAck received

  def max1(x: Int) = if (x < 1) 1 else x

  // CP staging buffer (L2-j; nCpStage = 1 at Stage A, <= one slot per CP op)
  val stage = Reg(Vec(slotBytes, UInt(8.W)))
  val stageValid = RegInit(false.B)

  // ------------------------------------------------------------------ slot table = L2 directory-entry extension
  // MICROARCH_RTL_SPEC §2.1 "per-line metadata extension": is_spm (CFSlotEntry.x) and owner_id
  // (CFSlotEntry.owner) of every L2 line. Physically a separate SRAM next to the directory instead of
  // extra bits in the cc_dir words, but logically the same entry: indexed identically to the directory
  // (row = set, one entry per way), and wiped to {x = 0, owner = 0} after reset exactly like cc_dir
  // (sWipe; the engine accepts no request until the wipe is done). Keeping it out of cc_dir leaves the
  // upstream Directory / MSHR datapath untouched: a live SPM line (x = 1) always has an INVALID directory
  // entry, so normal lookups, victim hits and coherence probes never see it, and the normal flow never
  // has to read or preserve is_spm / owner_id. Written only by this engine: x := 1 (+ owner) when a
  // non-X slot converts, x := 0 (owner := 0) for every slot of the returned ways at the end of each set
  // of a DEALLOC sweep.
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
  io.dirWrite.valid := false.B
  io.dirWrite.bits.set  := qSetR
  io.dirWrite.bits.way  := wtWay
  io.dirWrite.bits.data := wtEnt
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
  val isDL   = r.kind === SpmKind.DEALLOC
  val isDLC  = r.kind === SpmKind.DL_CHK

  // CacheFlex (TASK-22): forward progress of a DEALLOC / DL_CHK sweep, one pulse per completed set. The
  // core uses it only to hold off its sim-only no-commit watchdog while the spm_deallocate is pending; a
  // stalled sweep (quiesce, Put ack, DL_CHK beat never taken) stops the pulses and the watchdog fires.
  // CacheFlex (ISA_ABI v2): also one pulse per completed slot of a sweep (spill acked, wipe written,
  // DL_CHK beat taken), so the worst-case gap is one spill, not a set of up to 7 spills.
  val dlSlotDone = state === sDlWay && (step === 2.U || (step === 1.U && isDLC))
  io.spm.progress := state === sDlWr || dlSlotDone
  // CacheFlex (ISA_ABI v2): one pulse per live owned X slot written to the backing by DEALLOC(preserve)
  // (spm_cnt_dealloc_spills), in the cycle its PutFullData has been acknowledged. Wipes never pulse.
  io.spm.spill := state === sDlWay && step === 2.U && isDL && dlSpill(curWay)

  val (paTag, paSet, paOff) = params.parseAddress(r.pa)
  val lgBytes = OHToUInt(r.bytes(log2Ceil(slotBytes), 0))  // bytes is a power of two (asserted)
  val nInnerBeats = Mux(r.bytes <= innerBeat.U, 1.U, r.bytes >> log2Ceil(innerBeat))
  val nOuterBeats = Mux(r.bytes <= outerBeat.U, 1.U, r.bytes >> log2Ceil(outerBeat))

  // WB / DEALLOC put: always one full, aligned 64 B line (bridge frozen at one slot, ISA_ABI §4.1)
  val putData  = buf.asUInt
  val dlRank   = PopCount(r.wayMap & ((1.U << curWay) - 1.U)(nWays-1, 0))
  val dlOff    = ((dlRank << params.setBits) | curSet) << params.offsetBits   // logical SPM offset
  val dlAddr   = r.pa + dlOff
  val putAddr  = Mux(isDL, dlAddr, r.pa)(cf.paddrBits-1, 0)
  val putLg    = log2Ceil(slotBytes).U
  val putBeats = (slotBytes / innerBeat).U
  val (wtTag, wtSet, _) = params.parseAddress(putAddr)
  val opBeats  = slotBytes / outerBeat

  // CP_COMMIT: staging (normalised to byte 0) placed at subOff, written where mask & span
  val spanMask = VecInit(Seq.tabulate(slotBytes) { b => b.U >= r.subOff && b.U < (r.subOff +& r.bytes) }).asUInt
  val stageShifted = (stage.asUInt << (r.subOff << 3))(slotBytes*8-1, 0)
  val cpMask = r.mask & spanMask

  def gotoRead(next: UInt): Unit = { ret := next; hazNext := sRdIssue; rowCnt := 0.U; state := sHaz }
  def gotoWrite(next: UInt, zero: Boolean): Unit = { ret := next; hazNext := sWrIssue; rowCnt := 0.U; zeroing := zero.B; state := sHaz }
  def respond(status: UInt): Unit = { respStatus := status; state := sResp }
  // write-through of buf to line putAddr, then continue at `next` (errSeen = denied/corrupt seen)
  def gotoWT(next: UInt): Unit = {
    retW := next; wt := true.B; errSeen := false.B
    qSetR := wtSet; holdA := true.B; quiet := 0.U; ret := sDirRd; state := sQuiesce
  }
  def tagWrite(): Unit = {
    tblWen := true.B
    tblWaddr := curSet
    tblWmask := UIntToOH(curWay, nWays)
    tblWdata.foreach { e => e.x := true.B; e.owner := r.owner }
    assert (!slotEnt.x, "CacheFlex: owner stamp of a slot that is already X (owner_id is never re-stamped)")
  }

  // A PutFullData's AccessAck may arrive before its last beat was sent (SourceD acks after beat 0)
  val putAckNow = io.d.valid && !isCPF && (state === sASend || state === sDWait)
  when (putAckNow) {
    putAcked := true.B
    errSeen := errSeen || io.d.bits.denied || io.d.bits.corrupt
    dlErr := dlErr || io.d.bits.denied || io.d.bits.corrupt
  }
  // the outer Put's AccessAck (may in principle precede its last beat)
  val opAckNow = io.od.valid && (state === sOPSend || state === sOPWait)
  when (opAckNow) {
    opAcked := true.B
    errSeen := errSeen || io.od.bits.denied || io.od.bits.corrupt
    dlErr := dlErr || io.od.bits.denied || io.od.bits.corrupt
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
        wt := false.B
        assert (!(q.kind === SpmKind.WB) || (q.bytes === slotBytes.U && q.subOff === 0.U && q.pa(log2Ceil(slotBytes)-1, 0) === 0.U),
          "CacheFlex: WB must be one full, 64 B-aligned slot (ISA_ABI section 4.1 bridge granularity)")
        step := 0.U
        respData := false.B
        respUntagged := false.B
        respErrAddr := 0.U
        respStatus := SpmStatus.OK
        respLive := false.B
        curSet := q.set
        curWay := q.way
        qSetR := q.set
        val slotOp = q.kind === SpmKind.LD || q.kind === SpmKind.ST || q.kind === SpmKind.CP_COMMIT || q.kind === SpmKind.WB ||
                     q.kind === SpmKind.TAG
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
                     q.kind === SpmKind.WB || q.kind === SpmKind.TAG) {
          state := sTblRd
        } .otherwise {
          state := sResp // unknown kind: no effect
        }
      }
    }

    // ---- slot-table lookup of this beat's slot (no owner rule in ISA_ABI v2: any owner's X slot proceeds)
    is (sTblRd) {
      tblRen := true.B
      tblRaddr := curSet
      state := sTblChk
    }
    is (sTblChk) {
      val e = tblRow(curWay)
      slotEnt := e
      wasX0 := !e.x
      when (isTAG && e.x) {
        respond(SpmStatus.OK)        // already X (whatever its owner): nothing to convert, owner_id unchanged
      } .elsewhen (isLD && !r.tag && !e.x) {
        // untagged read of a non-X slot: no conversion, no stamp, no data access; a slot reads as zero
        // until it converts. A later TAG (or tagged op) converts it and counts the conversion once.
        buf.foreach(_ := 0.U)
        respData := true.B
        respUntagged := true.B
        respond(SpmStatus.OK)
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
        when (wt) {
          // write-through lookup of L: hit => in-place Put (SinkA) + clean; miss => outer Put only
          val hits = VecInit(ways.map(w => w.state =/= INVALID && w.tag === wtTag)).asUInt
          assert (PopCount(hits) <= 1.U)
          wtWay := OHToUInt(hits)
          beatCnt := 0.U
          putAcked := false.B
          opAcked := false.B
          when (hits.orR) { ret := sWtRe; state := sASend } .otherwise { state := sOPSend }
        } .elsewhen (isCPF) {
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
        is (1.U) { // stamp for LD.tag / WB source / TAG (ST and CP_COMMIT stamp after their write)
          when (wasX0 && ((isLD && r.tag) || isWB || isTAG)) { tagWrite() }
          when (isTAG) { respond(SpmStatus.OK) }   // TAG of a non-X slot: PREPARE + stamp, no data access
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
          } .otherwise { // WB: write-through of the 64 B slot to pa
            gotoWT(sAfter)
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
      // DL_CHK candidates = live (X) slots of wayMask owned by req.owner; DEALLOC candidates = every live
      // slot of wayMask: spilled if owned by req.owner and PRESERVE, else wiped by zero-fill (MICROARCH
      // §2.5, ISA_ABI §2). Only candidate ways are visited (priority-encoded), so a set without candidates
      // costs 3 cycles (sDlRd, sDlRow, sDlWr); progress pulses per set and per candidate slot.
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
        gotoWT(sDlWay)          // spill = write-through to backing + logical_off; step 2 after the outer ack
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

    // ---- write-through: clear dirty of the in-place updated line, then the outer Put
    is (sWtRe) {
      quiet := 0.U
      ret := sWtClr
      state := sQuiesce
    }
    is (sWtClr) {
      io.dirRead.valid := true.B
      when (io.dirRead.fire) { state := sWtClrW }
    }
    is (sWtClrW) {
      when (io.dirResult.valid) {
        val e = io.dirResult.bits(wtWay)
        assert (e.state =/= INVALID && e.tag === wtTag, "CacheFlex: write-through line left L2 during its in-place Put")
        wtEnt := e
        wtEnt.dirty := false.B
        state := sWtDirW
      }
    }
    is (sWtDirW) {
      io.dirWrite.valid := true.B
      when (io.dirWrite.fire) { beatCnt := 0.U; state := sOPSend }
    }
    is (sOPSend) {
      io.oa.valid := true.B
      io.oa.bits.opcode  := TLMessages.PutFullData
      io.oa.bits.param   := 0.U
      io.oa.bits.size    := putLg
      io.oa.bits.source  := cfOuterSource.U
      io.oa.bits.address := params.expandAddress(wtTag, wtSet, 0.U)
      io.oa.bits.mask    := ~0.U(outerBeat.W)
      io.oa.bits.data    := (putData >> (beatCnt << log2Ceil(8*outerBeat)))(8*outerBeat-1, 0)
      io.oa.bits.corrupt := false.B
      when (io.oa.fire) {
        val last = beatCnt === (opBeats - 1).U
        beatCnt := Mux(last, 0.U, beatCnt + 1.U)
        when (last) {
          when (opAcked || opAckNow) { wt := false.B; state := retW } .otherwise { state := sOPWait }
        }
      }
    }
    is (sOPWait) {
      when (opAcked || opAckNow) { wt := false.B; state := retW }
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
  assert (!io.od.valid || state === sODWait || state === sOPSend || state === sOPWait,
    "CacheFlex: unexpected outer D beat for the CF Get / Put")
  assert (!io.xResp.valid || state === sFlushWait, "CacheFlex: unexpected X response")
}
