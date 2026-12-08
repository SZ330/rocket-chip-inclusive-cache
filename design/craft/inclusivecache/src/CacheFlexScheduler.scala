/*
 * CacheFlex (TASK-8, Phase 2 Stage A, L2-001 v1.5.0 L2-d/L2-i): bank scheduler of the CacheFlex L2.
 *
 * Derived from Scheduler.scala (Copyright 2019 SiFive, Inc., Apache-2.0). Elaborated ONLY when
 * CacheFlexKey is set; the BL / upstream build keeps using InclusiveCacheBankScheduler unchanged.
 * The MSHR, ListBuffer, SinkX/SourceX etc. modules are reused unmodified. Additions (marked CacheFlex):
 * CFDirectory / CFBankedStore, the CF engine, a shared X request slot (ctl flush + CF forced-line
 * flush), the inner-A ownership mux + inner-D diversion for the CF internal client, the outer-A
 * merge + outer-D diversion for the CF non-allocating Get, and the set-quiesce / ReleaseData snoops.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.experimental.dataview.BundleUpcastable
import chisel3.util._
import freechips.rocketchip.diplomacy.AddressSet
import freechips.rocketchip.tilelink._
import freechips.rocketchip.util._
import freechips.rocketchip.cacheflex._

class CFBankScheduler(params: InclusiveCacheParameters, cf: CacheFlexHwParams) extends Module
{
  // CacheFlex (TASK-8): sources of the CF engine's internal requests
  val cfInnerSource = params.inner.client.endSourceId          // outside every inner client's range
  val cfOuterSource = InclusiveCacheParameters.all_mshrs(params.cache, params.micro) // beyond every MSHR id
  require (cfInnerSource < (1 << params.inner.bundle.sourceBits),
    s"CacheFlex: no free inner source id for the CF client (endSourceId=${cfInnerSource})")
  require (params.outer.client.endSourceId > cfOuterSource,
    "CacheFlex: the CF L2 must declare the extra outer source id (CFInclusiveCache)")

  val io = IO(new Bundle {
    val in = Flipped(TLBundle(params.inner.bundle))
    val out = TLBundle(params.outer.bundle)
    // Way permissions
    val ways = Flipped(Vec(params.allClients, UInt(params.cache.ways.W)))
    val divs = Flipped(Vec(params.allClients, UInt((InclusiveCacheParameters.lfsrBits + 1).W)))
    // Control port
    val req = Flipped(Decoupled(new SinkXRequest(params)))
    val resp = Decoupled(new SourceXRequest(params))
    // CacheFlex (TASK-8): SPM sideband (L2 side)
    val spm = Flipped(new SpmL2Port(cf))
  })

  val sourceA = Module(new SourceA(params))
  val sourceB = Module(new SourceB(params))
  val sourceC = Module(new SourceC(params))
  val sourceD = Module(new SourceD(params))
  val sourceE = Module(new SourceE(params))
  val sourceX = Module(new SourceX(params))

  io.out.c <> sourceC.io.c
  io.out.e <> sourceE.io.e
  io.in.b <> sourceB.io.b

  val sinkA = Module(new SinkA(params))
  val sinkC = Module(new SinkC(params))
  val sinkD = Module(new SinkD(params))
  val sinkE = Module(new SinkE(params))
  val sinkX = Module(new SinkX(params))

  sinkC.io.c <> io.in.c
  sinkE.io.e <> io.in.e
  sinkX.io.x <> io.req

  io.out.b.ready := true.B // disconnected

  val directory = Module(new CFDirectory(params))
  val bankedStore = Module(new CFBankedStore(params))
  val engine = Module(new CFEngine(params, cf, cfInnerSource, cfOuterSource))
  engine.io.spm <> io.spm
  val requests = Module(new ListBuffer(ListBufferParameters(new QueuedRequest(params), 3*params.mshrs, params.secondary, false)))
  val mshrs = Seq.fill(params.mshrs) { Module(new MSHR(params)) }
  val abc_mshrs = mshrs.init.init
  val bc_mshr = mshrs.init.last
  val c_mshr = mshrs.last
  val nestedwb = Wire(new NestedWriteback(params))

  // Deliver messages from Sinks to MSHRs
  mshrs.zipWithIndex.foreach { case (m, i) =>
    m.io.sinkc.valid := sinkC.io.resp.valid && sinkC.io.resp.bits.set === m.io.status.bits.set
    m.io.sinkd.valid := sinkD.io.resp.valid && sinkD.io.resp.bits.source === i.U
    m.io.sinke.valid := sinkE.io.resp.valid && sinkE.io.resp.bits.sink   === i.U
    m.io.sinkc.bits := sinkC.io.resp.bits
    m.io.sinkd.bits := sinkD.io.resp.bits
    m.io.sinke.bits := sinkE.io.resp.bits
    m.io.nestedwb := nestedwb
  }

  // If the pre-emption BC or C MSHR have a matching set, the normal MSHR must be blocked
  val mshr_stall_abc = abc_mshrs.map { m =>
    (bc_mshr.io.status.valid && m.io.status.bits.set === bc_mshr.io.status.bits.set) ||
    ( c_mshr.io.status.valid && m.io.status.bits.set ===  c_mshr.io.status.bits.set)
  }
  val mshr_stall_bc =
    c_mshr.io.status.valid && bc_mshr.io.status.bits.set === c_mshr.io.status.bits.set
  val mshr_stall_c = false.B
  val mshr_stall = mshr_stall_abc :+ mshr_stall_bc :+ mshr_stall_c


  val stall_abc = (mshr_stall_abc zip abc_mshrs) map { case (s, m) => s && m.io.status.valid }
  if (!params.lastLevel || !params.firstLevel)
    params.ccover(stall_abc.reduce(_||_), "SCHEDULER_ABC_INTERLOCK", "ABC MSHR interlocked due to pre-emption")
  if (!params.lastLevel)
    params.ccover(mshr_stall_bc && bc_mshr.io.status.valid, "SCHEDULER_BC_INTERLOCK", "BC MSHR interlocked due to pre-emption")

  // Consider scheduling an MSHR only if all the resources it requires are available
  val mshr_request = Cat((mshrs zip mshr_stall).map { case (m, s) =>
    m.io.schedule.valid && !s &&
      (sourceA.io.req.ready || !m.io.schedule.bits.a.valid) &&
      (sourceB.io.req.ready || !m.io.schedule.bits.b.valid) &&
      (sourceC.io.req.ready || !m.io.schedule.bits.c.valid) &&
      (sourceD.io.req.ready || !m.io.schedule.bits.d.valid) &&
      (sourceE.io.req.ready || !m.io.schedule.bits.e.valid) &&
      (sourceX.io.req.ready || !m.io.schedule.bits.x.valid) &&
      (directory.io.write.ready || !m.io.schedule.bits.dir.valid)
  }.reverse)

  // Round-robin arbitration of MSHRs
  val robin_filter = RegInit(0.U(params.mshrs.W))
  val robin_request = Cat(mshr_request, mshr_request & robin_filter)
  val mshr_selectOH2 = ~(leftOR(robin_request) << 1) & robin_request
  val mshr_selectOH = mshr_selectOH2(2*params.mshrs-1, params.mshrs) | mshr_selectOH2(params.mshrs-1, 0)
  val mshr_select = OHToUInt(mshr_selectOH)
  val schedule = Mux1H(mshr_selectOH, mshrs.map(_.io.schedule.bits))
  val scheduleTag = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.tag))
  val scheduleSet = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.set))

  // When an MSHR wins the schedule, it has lowest priority next time
  when (mshr_request.orR) { robin_filter := ~rightOR(mshr_selectOH) }

  // Fill in which MSHR sends the request
  schedule.a.bits.source := mshr_select
  schedule.c.bits.source := Mux(schedule.c.bits.opcode(1), mshr_select, 0.U) // only set for Release[Data] not ProbeAck[Data]
  schedule.d.bits.sink   := mshr_select

  sourceA.io.req.valid := schedule.a.valid
  sourceB.io.req.valid := schedule.b.valid
  sourceC.io.req.valid := schedule.c.valid
  sourceD.io.req.valid := schedule.d.valid
  sourceE.io.req.valid := schedule.e.valid
  sourceX.io.req.valid := schedule.x.valid

  sourceA.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.a.bits)) := schedule.a.bits
  sourceB.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.b.bits)) := schedule.b.bits
  sourceC.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.c.bits)) := schedule.c.bits
  sourceD.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.d.bits)) := schedule.d.bits
  sourceE.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.e.bits)) := schedule.e.bits
  sourceX.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.x.bits)) := schedule.x.bits

  // CacheFlex: the CF engine's directory write (write-through dirty clear, its set quiesced) takes the
  // write port only in cycles without an MSHR directory write. The port is a 1-entry queue whose ready
  // does not depend on valid, so an engine write simply blocks MSHR dir writes for the next cycle via
  // directory.io.write.ready (already part of mshr_request); no combinational path to the engine.
  directory.io.write.valid := schedule.dir.valid || engine.io.dirWrite.valid
  directory.io.write.bits.viewAsSupertype(chiselTypeOf(schedule.dir.bits)) :=
    Mux(schedule.dir.valid, schedule.dir.bits, engine.io.dirWrite.bits)
  engine.io.dirWrite.ready := directory.io.write.ready && !schedule.dir.valid
  assert (!(schedule.dir.valid && !directory.io.write.ready), "CacheFlex: MSHR directory write without a free write port")

  // Forward meta-data changes from nested transaction completion
  val select_c  = mshr_selectOH(params.mshrs-1)
  val select_bc = mshr_selectOH(params.mshrs-2)
  nestedwb.set   := Mux(select_c, c_mshr.io.status.bits.set, bc_mshr.io.status.bits.set)
  nestedwb.tag   := Mux(select_c, c_mshr.io.status.bits.tag, bc_mshr.io.status.bits.tag)
  nestedwb.b_toN       := select_bc && bc_mshr.io.schedule.bits.dir.valid && bc_mshr.io.schedule.bits.dir.bits.data.state === MetaData.INVALID
  nestedwb.b_toB       := select_bc && bc_mshr.io.schedule.bits.dir.valid && bc_mshr.io.schedule.bits.dir.bits.data.state === MetaData.BRANCH
  nestedwb.b_clr_dirty := select_bc && bc_mshr.io.schedule.bits.dir.valid
  nestedwb.c_set_dirty := select_c  &&  c_mshr.io.schedule.bits.dir.valid && c_mshr.io.schedule.bits.dir.bits.data.dirty

  // Pick highest priority request
  // CacheFlex (TASK-8): the X (control) request slot is shared by the ctl flush register and the CF
  // engine's forced-line flushes. Only one X request is outstanding at a time (SourceX responses are
  // untagged); the ctl flush is held off while the CF engine owns the bank (wantA).
  val xOut   = RegInit(false.B)
  val xOwnCF = RegInit(false.B)
  val cfX = Wire(new FullRequest(params))
  cfX.prio    := VecInit(1.U(3.W).asBools) // same prio as A (like SinkX)
  cfX.control := true.B
  cfX.opcode  := 0.U
  cfX.param   := 0.U
  cfX.size    := params.offsetBits.U
  cfX.source  := params.inner.client.clients.map(_.sourceId.start).min.U
  cfX.offset  := 0.U
  cfX.set     := engine.io.x.bits.set
  cfX.tag     := engine.io.x.bits.tag
  cfX.put     := 0.U
  val xCfValid  = engine.io.x.valid && !xOut
  val xCtlValid = sinkX.io.req.valid && !xOut && !engine.io.wantA && !engine.io.x.valid
  val xValid = xCfValid || xCtlValid
  val xBits  = Mux(xCfValid, cfX, sinkX.io.req.bits)

  val request = Wire(Decoupled(new FullRequest(params)))
  request.valid := directory.io.ready && (sinkA.io.req.valid || xValid || sinkC.io.req.valid)
  request.bits := Mux(sinkC.io.req.valid, sinkC.io.req.bits,
                  Mux(xValid, xBits, sinkA.io.req.bits))
  sinkC.io.req.ready := directory.io.ready && request.ready
  val xReady = directory.io.ready && request.ready && !sinkC.io.req.valid
  sinkX.io.req.ready := xReady && xCtlValid
  engine.io.x.ready  := xReady && xCfValid
  sinkA.io.req.ready := directory.io.ready && request.ready && !sinkC.io.req.valid && !xValid
  when (xReady && xValid) { xOut := true.B; xOwnCF := xCfValid }
  when (sourceX.io.x.fire) { xOut := false.B }
  engine.io.xIdle := !xOut

  // If no MSHR has been assigned to this set, we need to allocate one
  val setMatches = Cat(mshrs.map { m => m.io.status.valid && m.io.status.bits.set === request.bits.set }.reverse)
  val alloc = !setMatches.orR // NOTE: no matches also means no BC or C pre-emption on this set
  // If a same-set MSHR says that requests of this type must be blocked (for bounded time), do it
  val blockB = Mux1H(setMatches, mshrs.map(_.io.status.bits.blockB)) && request.bits.prio(1)
  val blockC = Mux1H(setMatches, mshrs.map(_.io.status.bits.blockC)) && request.bits.prio(2)
  // If a same-set MSHR says that requests of this type must be handled out-of-band, use special BC|C MSHR
  // ... these special MSHRs interlock the MSHR that said it should be pre-empted.
  val nestB  = Mux1H(setMatches, mshrs.map(_.io.status.bits.nestB))  && request.bits.prio(1)
  val nestC  = Mux1H(setMatches, mshrs.map(_.io.status.bits.nestC))  && request.bits.prio(2)
  // Prevent priority inversion; we may not queue to MSHRs beyond our level
  val prioFilter = Cat(request.bits.prio(2), !request.bits.prio(0), ~0.U((params.mshrs-2).W))
  val lowerMatches = setMatches & prioFilter
  // If we match an MSHR <= our priority that neither blocks nor nests us, queue to it.
  val queue = lowerMatches.orR && !nestB && !nestC && !blockB && !blockC

  if (!params.lastLevel) {
    params.ccover(request.valid && blockB, "SCHEDULER_BLOCKB", "Interlock B request while resolving set conflict")
    params.ccover(request.valid && nestB,  "SCHEDULER_NESTB", "Priority escalation from channel B")
  }
  if (!params.firstLevel) {
    params.ccover(request.valid && blockC, "SCHEDULER_BLOCKC", "Interlock C request while resolving set conflict")
    params.ccover(request.valid && nestC,  "SCHEDULER_NESTC", "Priority escalation from channel C")
  }
  params.ccover(request.valid && queue, "SCHEDULER_SECONDARY", "Enqueue secondary miss")

  // It might happen that lowerMatches has >1 bit if the two special MSHRs are in-use
  // We want to Q to the highest matching priority MSHR.
  val lowerMatches1 =
    Mux(lowerMatches(params.mshrs-1), 1.U << (params.mshrs-1),
    Mux(lowerMatches(params.mshrs-2), 1.U << (params.mshrs-2),
    lowerMatches))

  // If this goes to the scheduled MSHR, it may need to be bypassed
  // Alternatively, the MSHR may be refilled from a request queued in the ListBuffer
  val selected_requests = Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & requests.io.valid
  val a_pop = selected_requests((0 + 1) * params.mshrs - 1, 0 * params.mshrs).orR
  val b_pop = selected_requests((1 + 1) * params.mshrs - 1, 1 * params.mshrs).orR
  val c_pop = selected_requests((2 + 1) * params.mshrs - 1, 2 * params.mshrs).orR
  val bypassMatches = (mshr_selectOH & lowerMatches1).orR &&
                      Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
  val may_pop = a_pop || b_pop || c_pop
  val bypass = request.valid && queue && bypassMatches
  val will_reload = schedule.reload && (may_pop || bypass)
  val will_pop = schedule.reload && may_pop && !bypass

  params.ccover(mshr_selectOH.orR && bypass, "SCHEDULER_BYPASS", "Bypass new request directly to conflicting MSHR")
  params.ccover(mshr_selectOH.orR && will_reload, "SCHEDULER_RELOAD", "Back-to-back service of two requests")
  params.ccover(mshr_selectOH.orR && will_pop, "SCHEDULER_POP", "Service of a secondary miss")

  // Repeat the above logic, but without the fan-in
  mshrs.zipWithIndex.foreach { case (m, i) =>
    val sel = mshr_selectOH(i)
    m.io.schedule.ready := sel
    val a_pop = requests.io.valid(params.mshrs * 0 + i)
    val b_pop = requests.io.valid(params.mshrs * 1 + i)
    val c_pop = requests.io.valid(params.mshrs * 2 + i)
    val bypassMatches = lowerMatches1(i) &&
                        Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
    val may_pop = a_pop || b_pop || c_pop
    val bypass = request.valid && queue && bypassMatches
    val will_reload = m.io.schedule.bits.reload && (may_pop || bypass)
    m.io.allocate.bits.viewAsSupertype(chiselTypeOf(requests.io.data)) := Mux(bypass, WireInit(new QueuedRequest(params), init = request.bits), requests.io.data)
    m.io.allocate.bits.set := m.io.status.bits.set
    m.io.allocate.bits.repeat := m.io.allocate.bits.tag === m.io.status.bits.tag
    m.io.allocate.valid := sel && will_reload
  }

  // Determine which of the queued requests to pop (supposing will_pop)
  val prio_requests = ~(~requests.io.valid | (requests.io.valid >> params.mshrs) | (requests.io.valid >> 2*params.mshrs))
  val pop_index = OHToUInt(Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & prio_requests)
  requests.io.pop.valid := will_pop
  requests.io.pop.bits  := pop_index

  // Reload from the Directory if the next MSHR operation changes tags
  val lb_tag_mismatch = scheduleTag =/= requests.io.data.tag
  val mshr_uses_directory_assuming_no_bypass = schedule.reload && may_pop && lb_tag_mismatch
  val mshr_uses_directory_for_lb = will_pop && lb_tag_mismatch
  val mshr_uses_directory = will_reload && scheduleTag =/= Mux(bypass, request.bits.tag, requests.io.data.tag)

  // Is there an MSHR free for this request?
  val mshr_validOH = Cat(mshrs.map(_.io.status.valid).reverse)
  val mshr_free = (~mshr_validOH & prioFilter).orR

  // Fanout the request to the appropriate handler (if any)
  val bypassQueue = schedule.reload && bypassMatches
  val request_alloc_cases =
     (alloc && !mshr_uses_directory_assuming_no_bypass && mshr_free) ||
     (nestB && !mshr_uses_directory_assuming_no_bypass && !bc_mshr.io.status.valid && !c_mshr.io.status.valid) ||
     (nestC && !mshr_uses_directory_assuming_no_bypass && !c_mshr.io.status.valid)
  request.ready := request_alloc_cases || (queue && (bypassQueue || requests.io.push.ready))
  val alloc_uses_directory = request.valid && request_alloc_cases

  // When a request goes through, it will need to hit the Directory
  directory.io.read.valid := mshr_uses_directory || alloc_uses_directory
  directory.io.read.bits.set := Mux(mshr_uses_directory_for_lb, scheduleSet,          request.bits.set)
  directory.io.read.bits.tag := Mux(mshr_uses_directory_for_lb, requests.io.data.tag, request.bits.tag)

  // Enqueue the request if not bypassed directly into an MSHR
  requests.io.push.valid := request.valid && queue && !bypassQueue
  requests.io.push.bits.data  := request.bits
  requests.io.push.bits.index := Mux1H(
    request.bits.prio, Seq(
      OHToUInt(lowerMatches1 << params.mshrs*0),
      OHToUInt(lowerMatches1 << params.mshrs*1),
      OHToUInt(lowerMatches1 << params.mshrs*2)))

  val mshr_insertOH = ~(leftOR(~mshr_validOH) << 1) & ~mshr_validOH & prioFilter
  (mshr_insertOH.asBools zip mshrs) map { case (s, m) =>
    when (request.valid && alloc && s && !mshr_uses_directory_assuming_no_bypass) {
      m.io.allocate.valid := true.B
      m.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
      m.io.allocate.bits.repeat := false.B
    }
  }

  when (request.valid && nestB && !bc_mshr.io.status.valid && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    bc_mshr.io.allocate.valid := true.B
    bc_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
    bc_mshr.io.allocate.bits.repeat := false.B
    assert (!request.bits.prio(0))
  }
  bc_mshr.io.allocate.bits.prio(0) := false.B

  when (request.valid && nestC && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    c_mshr.io.allocate.valid := true.B
    c_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
    c_mshr.io.allocate.bits.repeat := false.B
    assert (!request.bits.prio(0))
    assert (!request.bits.prio(1))
  }
  c_mshr.io.allocate.bits.prio(0) := false.B
  c_mshr.io.allocate.bits.prio(1) := false.B

  // Fanout the result of the Directory lookup
  val dirTarget = Mux(alloc, mshr_insertOH, Mux(nestB,(1 << (params.mshrs-2)).U,(1 << (params.mshrs-1)).U))
  val directoryFanout = params.dirReg(RegNext(Mux(mshr_uses_directory, mshr_selectOH, Mux(alloc_uses_directory, dirTarget, 0.U))))
  mshrs.zipWithIndex.foreach { case (m, i) =>
    m.io.directory.valid := directoryFanout(i)
    m.io.directory.bits := directory.io.result.bits
  }

  // MSHR response meta-data fetch
  sinkC.io.way :=
    Mux(bc_mshr.io.status.valid && bc_mshr.io.status.bits.set === sinkC.io.set,
      bc_mshr.io.status.bits.way,
      Mux1H(abc_mshrs.map(m => m.io.status.valid && m.io.status.bits.set === sinkC.io.set),
            abc_mshrs.map(_.io.status.bits.way)))
  sinkD.io.way := VecInit(mshrs.map(_.io.status.bits.way))(sinkD.io.source)
  sinkD.io.set := VecInit(mshrs.map(_.io.status.bits.set))(sinkD.io.source)

  // Beat buffer connections between components
  sinkA.io.pb_pop <> sourceD.io.pb_pop
  sourceD.io.pb_beat := sinkA.io.pb_beat
  sinkC.io.rel_pop <> sourceD.io.rel_pop
  sourceD.io.rel_beat := sinkC.io.rel_beat

  // BankedStore ports
  bankedStore.io.sinkC_adr <> sinkC.io.bs_adr
  bankedStore.io.sinkC_dat := sinkC.io.bs_dat
  bankedStore.io.sinkD_adr <> sinkD.io.bs_adr
  bankedStore.io.sinkD_dat := sinkD.io.bs_dat
  bankedStore.io.sourceC_adr <> sourceC.io.bs_adr
  bankedStore.io.sourceD_radr <> sourceD.io.bs_radr
  bankedStore.io.sourceD_wadr <> sourceD.io.bs_wadr
  bankedStore.io.sourceD_wdat := sourceD.io.bs_wdat
  sourceC.io.bs_dat := bankedStore.io.sourceC_dat
  sourceD.io.bs_rdat := bankedStore.io.sourceD_rdat

  // SourceD data hazard interlock
  // CacheFlex (TASK-8): the CF engine borrows the evict comparator for its SPM-port accesses
  // (SourceC simply waits one more cycle at beat 0 while it is borrowed).
  sourceD.io.evict_req := Mux(engine.io.haz.valid, engine.io.haz.bits, sourceC.io.evict_req)
  sourceD.io.grant_req := sinkD  .io.grant_req
  sourceC.io.evict_safe := sourceD.io.evict_safe && !engine.io.haz.valid
  sinkD  .io.grant_safe := sourceD.io.grant_safe
  engine.io.hazSafe := sourceD.io.evict_safe

  // ------------------------------------------------------------------------------------------
  // CacheFlex (TASK-8) plumbing of the CF engine
  // ------------------------------------------------------------------------------------------
  // X responses: route to the owner of the outstanding X request
  io.resp.valid := sourceX.io.x.valid && !xOwnCF
  io.resp.bits  := sourceX.io.x.bits
  engine.io.xResp.valid := sourceX.io.x.valid && xOwnCF
  engine.io.xResp.bits  := sourceX.io.x.bits.fail
  sourceX.io.x.ready := Mux(xOwnCF, true.B, io.resp.ready)

  // Inner A: the CF engine takes the channel at an external message boundary and keeps it while it
  // works on a set (its own Get/Put messages go through SinkA like any non-caching client).
  val cfOwnA = RegInit(false.B)
  val extAFirst = params.inner.first(io.in.a)
  val extHold = engine.io.wantA && extAFirst
  when (!cfOwnA && extHold) { cfOwnA := true.B }
  when (cfOwnA && !engine.io.wantA) { cfOwnA := false.B }
  sinkA.io.a.valid := Mux(cfOwnA, engine.io.a.valid, io.in.a.valid && !extHold)
  sinkA.io.a.bits  := Mux(cfOwnA, engine.io.a.bits,  io.in.a.bits)
  io.in.a.ready    := !cfOwnA && !extHold && sinkA.io.a.ready
  engine.io.a.ready := cfOwnA && sinkA.io.a.ready
  engine.io.ownA := cfOwnA

  // Inner D: responses to the CF client are diverted to the engine
  val dCF = sourceD.io.d.bits.source === cfInnerSource.U
  io.in.d.valid := sourceD.io.d.valid && !dCF
  io.in.d.bits  := sourceD.io.d.bits
  engine.io.d.valid := sourceD.io.d.valid && dCF
  engine.io.d.bits  := sourceD.io.d.bits
  sourceD.io.d.ready := Mux(dCF, engine.io.d.ready, io.in.d.ready)

  // Outer A: SourceA (Acquire) and the CF non-allocating Get / write-through PutFullData. A started CF
  // message is never retracted nor interleaved: the lock holds until its LAST beat has fired.
  val oaLockCF = RegInit(false.B)
  val oaSelCF = oaLockCF || (engine.io.oa.valid && !sourceA.io.a.valid)
  val oaLast = params.outer.last(io.out.a)
  when (oaSelCF && io.out.a.valid) { oaLockCF := !(io.out.a.fire && oaLast) }
  io.out.a.valid := Mux(oaSelCF, engine.io.oa.valid, sourceA.io.a.valid)
  io.out.a.bits  := Mux(oaSelCF, engine.io.oa.bits,  sourceA.io.a.bits)
  sourceA.io.a.ready := !oaSelCF && io.out.a.ready
  engine.io.oa.ready := oaSelCF && io.out.a.ready

  // Outer D: the CF Get's AccessAckData beats bypass SinkD (no BankedStore write, no MSHR)
  val odCF = io.out.d.bits.source === cfOuterSource.U
  sinkD.io.d.valid := io.out.d.valid && !odCF
  sinkD.io.d.bits  := io.out.d.bits
  engine.io.od.valid := io.out.d.valid && odCF
  engine.io.od.bits  := io.out.d.bits
  io.out.d.ready := Mux(odCF, engine.io.od.ready, sinkD.io.d.ready)

  // Set quiesce: is any MSHR working on (or a request just accepted for) the engine's set?
  engine.io.qBusy := mshrs.map(m => m.io.status.valid && m.io.status.bits.set === engine.io.qSet).reduce(_||_) ||
                     (request.valid && request.ready && request.bits.set === engine.io.qSet)
  // Dirty-writeback detection for PREPARE (convDirty): a ReleaseData scheduled for the engine's set
  engine.io.relData := sourceC.io.req.valid && sourceC.io.req.ready &&
                       sourceC.io.req.bits.set === engine.io.qSet &&
                       sourceC.io.req.bits.opcode === TLMessages.ReleaseData

  // Directory: victim exclusion + raw read; BankedStore: SPM port
  directory.io.spmWays := engine.io.spmWays
  directory.io.cfRead <> engine.io.dirRead
  engine.io.dirResult := directory.io.cfResult
  bankedStore.io.spm_adr <> engine.io.bs
  engine.io.bsRData := bankedStore.io.spm_rdat

  // The CF client never acquires, so it must never be able to own a client bit
  assert (params.clientBit(cfInnerSource.U) === 0.U)

  private def afmt(x: AddressSet) = s"""{"base":${x.base},"mask":${x.mask}}"""
  private def addresses = params.inner.manager.managers.flatMap(_.address).map(afmt _).mkString(",")
  // ------------------------------------------------------------------------------------------
  // CacheFlex (TASK-22) sim-only first-touch conversion monitor (cf.convTrace: test config only).
  // Independent of the SPM conversion counters: the kind is taken from the outer C channel (a
  // ReleaseData of exactly the flushed line between the engine's forced-line flush and the end of its
  // PREPARE), not from the engine's relData snoop that drives convClean/convDirty. Both are printed.
  // ------------------------------------------------------------------------------------------
  if (cf.convTrace) {
    val armed    = RegInit(false.B)
    val obsDirty = RegInit(false.B)
    val fTag     = Reg(UInt(params.tagBits.W))
    val fSet     = Reg(UInt(params.setBits.W))
    when (engine.io.x.fire) {
      armed := true.B
      obsDirty := false.B
      fTag := engine.io.x.bits.tag
      fSet := engine.io.x.bits.set
    }
    val relLine = io.out.c.fire && io.out.c.bits.opcode === TLMessages.ReleaseData &&
                  io.out.c.bits.address === params.expandAddress(fTag, fSet, 0.U)
    when (armed && relLine) { obsDirty := true.B }
    val ev = engine.io.prepEvt
    when (ev.valid) { armed := false.B; obsDirty := false.B }
    val mon = Module(new CFConvMonitor(params.setBits, params.wayBits, cf.ownerBits, SpmKind.width))
    mon.io.clock    := clock
    mon.io.reset    := reset.asBool
    mon.io.valid    := ev.valid
    mon.io.obsDirty := armed && obsDirty && ev.bits.flushed
    mon.io.engDirty := ev.bits.dirty
    mon.io.flushed  := ev.bits.flushed
    mon.io.set      := ev.bits.set
    mon.io.way      := ev.bits.way
    mon.io.owner    := ev.bits.owner
    mon.io.op       := ev.bits.kind
  }

  private def setBits = params.addressMapping.drop(params.offsetBits).take(params.setBits).mkString(",")
  private def tagBits = params.addressMapping.drop(params.offsetBits + params.setBits).take(params.tagBits).mkString(",")
  private def simple = s""""reset":"${reset.pathName}","tagBits":[${tagBits}],"setBits":[${setBits}],"blockBytes":${params.cache.blockBytes},"ways":${params.cache.ways}"""
  def json: String = s"""{"addresses":[${addresses}],${simple},"directory":${directory.json},"subbanks":${bankedStore.json}}"""
}

/** CacheFlex (TASK-22): sim-only conversion monitor. Everything is inside `ifndef SYNTHESIS; elaborated only
  * with CacheFlexHwParams.convTrace (WithCacheFlexConvTrace; off in every named config). One stderr line per performed PREPARE:
  *   CF_CONV cyc=<n> kind=<clean|dirty> eng=<clean|dirty> set=<s> way=<w> owner=<o> op=<k> flushed=<0|1> n_clean=<c> n_dirty=<d>
  * cyc = L2 clock cycles since reset; kind = observed on the outer C channel; eng = engine classification
  * (the convClean/convDirty pulse); n_clean / n_dirty = running totals of kind (this L2 bank). */
class CFConvMonitor(setBits: Int, wayBits: Int, ownerBits: Int, kindBits: Int) extends BlackBox with HasBlackBoxInline
{
  val io = IO(new Bundle {
    val clock    = Input(Clock())
    val reset    = Input(Bool())
    val valid    = Input(Bool())
    val obsDirty = Input(Bool())
    val engDirty = Input(Bool())
    val flushed  = Input(Bool())
    val set      = Input(UInt(setBits.W))
    val way      = Input(UInt(wayBits.W))
    val owner    = Input(UInt(ownerBits.W))
    val op       = Input(UInt(kindBits.W))
  })
  setInline("CFConvMonitor.v",
    s"""module CFConvMonitor(
       |  input clock, input reset, input valid, input obsDirty, input engDirty, input flushed,
       |  input [${setBits-1}:0] set, input [${wayBits-1}:0] way, input [${ownerBits-1}:0] owner, input [${kindBits-1}:0] op);
       |`ifndef SYNTHESIS
       |  reg [63:0] cyc;
       |  reg [63:0] nClean;
       |  reg [63:0] nDirty;
       |  always @(posedge clock) begin
       |    if (reset) begin
       |      cyc <= 64'd0; nClean <= 64'd0; nDirty <= 64'd0;
       |    end else begin
       |      cyc <= cyc + 64'd1;
       |      if (valid) begin
       |        if (obsDirty) nDirty <= nDirty + 64'd1; else nClean <= nClean + 64'd1;
       |        $$fwrite(32'h80000002, "CF_CONV cyc=%0d kind=%s eng=%s set=%0d way=%0d owner=%0d op=%0d flushed=%0d n_clean=%0d n_dirty=%0d\\n",
       |          cyc, obsDirty ? "dirty" : "clean", engDirty ? "dirty" : "clean", set, way, owner, op, flushed,
       |          obsDirty ? nClean : nClean + 64'd1, obsDirty ? nDirty + 64'd1 : nDirty);
       |      end
       |    end
       |  end
       |`endif
       |endmodule
       |""".stripMargin)
}
