/*
 * CacheFlex (TASK-8, Phase 2 Stage A, L2-001 v1.5.0): the CacheFlex InclusiveCache.
 *
 * Derived from InclusiveCache.scala (Copyright 2019 SiFive, Inc., Apache-2.0). Instantiated ONLY by
 * CacheFlexL2.coherenceManager when CacheFlexKey is set; every BL / upstream config keeps building the
 * unmodified InclusiveCache. Differences: one extra outer source id for the CF Get, the SPM sideband
 * sink `spmSinkNode`, the CF bank scheduler, and (debugInjector only) a TEST-ONLY MMIO injector in the
 * control register space at offsets 0x800..0x9ff.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config._
import freechips.rocketchip.diplomacy._


import freechips.rocketchip.regmapper._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.cacheflex._

class CFInclusiveCache(
  val cache: CacheParameters,
  val micro: InclusiveCacheMicroParameters,
  control: Option[InclusiveCacheControlParameters] = None,
  val cf: CacheFlexParams
  )(implicit p: Parameters)
    extends LazyModule
{
  // CacheFlex (TASK-8): the CF engine needs the control (X) path for its forced-line flushes
  require (control.isDefined, "CacheFlex: the CF L2 requires the InclusiveCache control port")

  val access = TransferSizes(1, cache.blockBytes)
  val xfer = TransferSizes(cache.blockBytes, cache.blockBytes)
  val atom = TransferSizes(1, cache.beatBytes)

  var resourcesOpt: Option[ResourceBindings] = None

  val device: SimpleDevice = new SimpleDevice("cache-controller", Seq("sifive,inclusivecache0", "cache")) {
    def ofInt(x: Int) = Seq(ResourceInt(BigInt(x)))

    override def describe(resources: ResourceBindings): Description = {
      resourcesOpt = Some(resources)

      val Description(name, mapping) = super.describe(resources)
      // Find the outer caches
      val outer = node.edges.out
        .flatMap(_.manager.managers)
        .filter(_.supportsAcquireB)
        .flatMap(_.resources.headOption)
        .map(_.owner.label)
        .distinct
      val nextlevel: Option[(String, Seq[ResourceValue])] =
        if (outer.isEmpty) {
          None
        } else {
          Some("next-level-cache" -> outer.map(l => ResourceReference(l)).toList)
        }

      val extra = Map(
        "cache-level"            -> ofInt(2),
        "cache-unified"          -> Nil,
        "cache-size"             -> ofInt(cache.sizeBytes * node.edges.in.size),
        "cache-sets"             -> ofInt(cache.sets * node.edges.in.size),
        "cache-block-size"       -> ofInt(cache.blockBytes),
        "sifive,mshr-count"      -> ofInt(InclusiveCacheParameters.all_mshrs(cache, micro)))
      Description(name, mapping ++ extra ++ nextlevel)
    }
  }

  val node: TLAdapterNode = TLAdapterNode(
    clientFn  = { _ => TLClientPortParameters(Seq(TLClientParameters(
      name          = s"L${cache.level} InclusiveCache",
      // CacheFlex (TASK-8): + one id (= all_mshrs) for the CF non-allocating outer Get (CP_FETCH miss)
      sourceId      = IdRange(0, InclusiveCacheParameters.all_mshrs(cache, micro) + 1),
      supportsProbe = xfer)))
    },
    managerFn = { m => TLManagerPortParameters(
      managers = m.managers.map { m => m.copy(
        regionType         = if (m.regionType >= RegionType.UNCACHED) RegionType.CACHED else m.regionType,
        resources          = Resource(device, "caches") +: m.resources,
        supportsAcquireB   = xfer,
        supportsAcquireT   = if (m.supportsAcquireT) xfer else TransferSizes.none,
        supportsArithmetic = if (m.supportsAcquireT) atom else TransferSizes.none,
        supportsLogical    = if (m.supportsAcquireT) atom else TransferSizes.none,
        supportsGet        = access,
        supportsPutFull    = if (m.supportsAcquireT) access else TransferSizes.none,
        supportsPutPartial = if (m.supportsAcquireT) access else TransferSizes.none,
        supportsHint       = access,
        alwaysGrantsT      = false,
        fifoId             = None)
      },
      beatBytes  = cache.beatBytes,
      endSinkId  = InclusiveCacheParameters.all_mshrs(cache, micro),
      minLatency = 2)
    })

  val ctlnode = control.map { c => TLRegisterNode(
    address     = Seq(AddressSet(c.address, 0xfff)),
    device      = device,
    concurrency = 1, // Only one flush at a time (else need to track who answers)
    beatBytes   = c.beatBytes)}

  // CacheFlex (TASK-8, L2-001 L2-i / SB-3): the SPM sideband sink (core = source, see SpmL2Port)
  val spmSinkNode = BundleBridgeSink[SpmL2Port](Some(() => new SpmL2Port(cf)))

  lazy val module = new Impl
  class Impl extends LazyModuleImp(this) {

    // If you have a control port, you must have at least one cache port
    require (!ctlnode.isDefined || !node.edges.in.isEmpty)

    // Extract the client IdRanges; must be the same on all ports!
    val clientIds = node.edges.in.headOption.map(_.client.clients.map(_.sourceId).sortBy(_.start))
    node.edges.in.foreach { e => require(e.client.clients.map(_.sourceId).sortBy(_.start) == clientIds.get) }

    // Use the natural ordering of clients (just like in Directory)
    node.edges.in.headOption.foreach { n =>
      println(s"L${cache.level} InclusiveCache Client Map:")
      n.client.clients.zipWithIndex.foreach { case (c,i) =>
        println(s"\t${i} <= ${c.name}")
      }
      println("")
    }

    // Flush directive
    val flushInValid   = RegInit(false.B)
    val flushInReady   = WireInit(init = false.B)
    val flushInAddress = Reg(UInt(64.W))
    val flushNoMatch   = WireInit(init = true.B)
    val flushOutValid  = RegInit(false.B)
    val flushOutReady  = WireInit(init = false.B)

    when (flushOutReady) { flushOutValid := false.B }
    when (flushInReady)  { flushInValid  := false.B }

    when (flushNoMatch && flushInValid) {
      flushInReady := true.B
      flushOutValid := true.B
    }

    val flush32 = RegField.w(32, RegWriteFn((ivalid, oready, data) => {
      when (oready) { flushOutReady := true.B }
      when (ivalid) { flushInValid := true.B }
      when (ivalid && !flushInValid) { flushInAddress := data << 4 }
      (!flushInValid, flushOutValid)
    }), RegFieldDesc("Flush32", "Flush the physical address equal to the 32-bit written data << 4 from the cache"))

    val flush64 = RegField.w(64, RegWriteFn((ivalid, oready, data) => {
      when (oready) { flushOutReady := true.B }
      when (ivalid) { flushInValid := true.B }
      when (ivalid && !flushInValid) { flushInAddress := data }
      (!flushInValid, flushOutValid)
    }), RegFieldDesc("Flush64", "Flush the phsyical address equal to the 64-bit written data from the cache"))

    // Information about the cache configuration
    val banksR  = RegField.r(8, node.edges.in.size.U,               RegFieldDesc("Banks",
      "Number of banks in the cache", reset=Some(node.edges.in.size)))
    val waysR   = RegField.r(8, cache.ways.U,                       RegFieldDesc("Ways",
      "Number of ways per bank", reset=Some(cache.ways)))
    val lgSetsR = RegField.r(8, log2Ceil(cache.sets).U,             RegFieldDesc("lgSets",
      "Base-2 logarithm of the sets per bank", reset=Some(log2Ceil(cache.sets))))
    val lgBlockBytesR = RegField.r(8, log2Ceil(cache.blockBytes).U, RegFieldDesc("lgBlockBytes",
      "Base-2 logarithm of the bytes per cache block", reset=Some(log2Ceil(cache.blockBytes))))

    // ----------------------------------------------------------------------------------------
    // CacheFlex (TASK-8): sideband source = core (spmSinkNode) or, in the TEST-ONLY debug config,
    // the MMIO injector below (selected by INJ_CTRL.en). Named profiles have no injector (IC-004).
    // ----------------------------------------------------------------------------------------
    require (node.in.size == 1, "CacheFlex: the CF L2 supports exactly one bank (nBanks = 1)")
    val core = spmSinkNode.bundle
    val spm = Wire(Flipped(new SpmL2Port(cf)))   // what the bank sees

    val injFields: Seq[(Int, Seq[RegField])] = if (!cf.debugInjector) {
      spm <> core
      Nil
    } else {
      val injEn      = RegInit(false.B)
      val injWayMap  = RegInit(0.U(cf.nWays.W))
      val injKind    = RegInit(0.U(SpmKind.width.W))
      val injSet     = RegInit(0.U(cf.setBits.W))
      val injWay     = RegInit(0.U(cf.wayBits.W))
      val injSubOff  = RegInit(0.U(log2Ceil(cf.slotBytes).W))
      val injBytes   = RegInit(0.U(9.W))
      val injFlags   = RegInit(0.U(3.W))            // bit0 last, bit1 tag, bit2 preserve
      val injOwner   = RegInit(0.U(cf.ownerBits.W))
      val injPa      = RegInit(0.U(cf.paddrBits.W))
      val injMask    = RegInit(0.U(cf.slotBytes.W))
      val injWayMask = RegInit(0.U(cf.nWays.W))
      val injReqMap  = RegInit(0.U(cf.nWays.W))
      val injData    = RegInit(VecInit(Seq.fill(cf.slotBytes / 8)(0.U(64.W))))
      val injPending = RegInit(false.B)
      val respValid  = RegInit(false.B)
      val respStatus = RegInit(0.U(SpmStatus.width.W))
      val respUntag  = RegInit(false.B)
      val respLast   = RegInit(false.B)
      val respKind   = RegInit(0.U(SpmKind.width.W))
      val respErr    = RegInit(0.U(cf.paddrBits.W))
      val respData   = RegInit(VecInit(Seq.fill(cf.slotBytes / 8)(0.U(64.W))))
      val respCount  = RegInit(0.U(32.W))
      val respLive   = RegInit(false.B)                       // CacheFlex (TASK-8): DL_CHK beat
      val respOff    = RegInit(0.U(spm.resp.bits.off.getWidth.W))
      val cntClean   = RegInit(0.U(32.W))
      val cntDirty   = RegInit(0.U(32.W))

      spm.req.valid := Mux(injEn, injPending, core.req.valid)
      core.req.ready := !injEn && spm.req.ready
      when (injEn) {
        spm.req.bits.kind     := injKind
        spm.req.bits.set      := injSet
        spm.req.bits.way      := injWay
        spm.req.bits.subOff   := injSubOff
        spm.req.bits.bytes    := injBytes
        spm.req.bits.last     := injFlags(0)
        spm.req.bits.tag      := injFlags(1)
        spm.req.bits.preserve := injFlags(2)
        spm.req.bits.owner    := injOwner
        spm.req.bits.pa       := injPa
        spm.req.bits.data     := injData.asUInt
        spm.req.bits.mask     := injMask
        spm.req.bits.wayMask  := injWayMask
        spm.req.bits.wayMap   := injReqMap
      } .otherwise {
        spm.req.bits := core.req.bits
      }
      when (injEn && spm.req.ready) { injPending := false.B }

      core.resp.valid := !injEn && spm.resp.valid
      core.resp.bits  := spm.resp.bits
      spm.resp.ready  := Mux(injEn, !respValid, core.resp.ready)
      when (injEn && spm.resp.fire) {
        respValid  := true.B
        respStatus := spm.resp.bits.status
        respUntag  := spm.resp.bits.untagged
        respLast   := spm.resp.bits.last
        respKind   := spm.resp.bits.kind
        respErr    := spm.resp.bits.errAddr
        respData   := spm.resp.bits.data.asTypeOf(respData)
        respCount  := respCount + 1.U
        respLive   := spm.resp.bits.live
        respOff    := spm.resp.bits.off
      }
      spm.wayMap := Mux(injEn, injWayMap, core.wayMap)
      core.convClean := spm.convClean
      core.convDirty := spm.convDirty
      core.progress  := spm.progress
      when (spm.convClean) { cntClean := cntClean + 1.U }
      when (spm.convDirty) { cntDirty := cntDirty + 1.U }

      val fire = RegField.w(64, RegWriteFn((ivalid, oready, data) => {
        when (ivalid) { injPending := true.B }
        (true.B, true.B)
      }), RegFieldDesc("cf_inj_fire", "CacheFlex TEST-ONLY: write = issue the staged SpmReq"))
      val status = RegField.r(64, Cat(respValid, injPending), RegFieldDesc("cf_inj_status", "bit0 req pending, bit1 resp valid"))
      val resp = RegField(64,
        RegReadFn(Cat(respCount(15, 0), 0.U(4.W), respKind, 0.U(3.W), respLive, respLast, respUntag, respStatus)),
        RegWriteFn((ivalid, data) => { when (ivalid) { respValid := false.B }; true.B }),
        RegFieldDesc("cf_inj_resp", "status[1:0] untagged[2] last[3] live[4] kind[11:8] count[31:16]; write = pop"))

      Seq(
        0x800 -> Seq(RegField(1, injEn, RegFieldDesc("cf_inj_en", "CacheFlex TEST-ONLY injector select"))),
        0x808 -> Seq(RegField(cf.nWays, injWayMap)),
        0x810 -> Seq(RegField(SpmKind.width, injKind)),
        0x818 -> Seq(RegField(cf.setBits, injSet)),
        0x820 -> Seq(RegField(cf.wayBits, injWay)),
        0x828 -> Seq(RegField(log2Ceil(cf.slotBytes), injSubOff)),
        0x830 -> Seq(RegField(9, injBytes)),
        0x838 -> Seq(RegField(3, injFlags)),
        0x840 -> Seq(RegField(cf.ownerBits, injOwner)),
        0x848 -> Seq(RegField(cf.paddrBits, injPa)),
        0x850 -> Seq(RegField(cf.slotBytes, injMask)),
        0x858 -> Seq(RegField(cf.nWays, injWayMask)),
        0x860 -> Seq(RegField(cf.nWays, injReqMap)),
        0x8c0 -> Seq(fire),
        0x8c8 -> Seq(status),
        0x8d0 -> Seq(resp),
        0x8d8 -> Seq(RegField.r(cf.paddrBits, respErr)),
        0x8e0 -> Seq(RegField.r(respOff.getWidth, respOff)),   // CacheFlex (TASK-8): DL_CHK offset
        0x940 -> Seq(RegField(32, cntClean)),
        0x948 -> Seq(RegField(32, cntDirty))) ++
      injData.zipWithIndex.map { case (d, i) => (0x880 + 8*i) -> Seq(RegField(64, d)) } ++
      respData.zipWithIndex.map { case (d, i) => (0x900 + 8*i) -> Seq(RegField.r(64, d)) }
    }

    val regmap = ctlnode.map { c =>
      c.regmap((Seq(
        0x000 -> RegFieldGroup("Config", Some("Information about the Cache Configuration"), Seq(banksR, waysR, lgSetsR, lgBlockBytesR)),
        0x200 -> (if (control.get.beatBytes >= 8) Seq(flush64) else Seq()),
        0x240 -> Seq(flush32)
      ) ++ injFields):_*)
    }

    // Create the L2 Banks
    val mods = (node.in zip node.out) map { case ((in, edgeIn), (out, edgeOut)) =>
      edgeOut.manager.managers.foreach { m =>
        require (m.supportsAcquireB.contains(xfer),
          s"All managers behind the L2 must support acquireB($xfer) " +
          s"but ${m.name} only supports (${m.supportsAcquireB})!")
        if (m.supportsAcquireT) require (m.supportsAcquireT.contains(xfer),
          s"Any probing managers behind the L2 must support acquireT($xfer) " +
          s"but ${m.name} only supports (${m.supportsAcquireT})!")
      }

      val params = InclusiveCacheParameters(cache, micro, control.isDefined, edgeIn, edgeOut)
      val scheduler = Module(new CFBankScheduler(params, cf)).suggestName("inclusive_cache_bank_sched")
      scheduler.io.spm <> spm

      scheduler.io.in <> in
      out <> scheduler.io.out
      scheduler.io.ways := DontCare
      scheduler.io.divs := DontCare

      val flushSelect = edgeIn.manager.managers.flatMap(_.address).map(_.contains(flushInAddress)).reduce(_||_)
      when (flushSelect) { flushNoMatch := false.B }

      when (flushSelect && scheduler.io.req.ready)  { flushInReady := true.B }
      when (scheduler.io.resp.valid) { flushOutValid := true.B }
      assert (!scheduler.io.resp.valid || flushSelect)

      scheduler.io.req.valid := flushInValid && flushSelect
      scheduler.io.req.bits.address := flushInAddress
      scheduler.io.resp.ready := !flushOutValid

      // Fix-up the missing addresses. We do this here so that the Scheduler can be
      // deduplicated by Firrtl to make hierarchical place-and-route easier.

      out.a.bits.address := params.restoreAddress(scheduler.io.out.a.bits.address)
      in .b.bits.address := params.restoreAddress(scheduler.io.in .b.bits.address)
      out.c.bits.address := params.restoreAddress(scheduler.io.out.c.bits.address)

      scheduler
    }

    def json = s"""{"banks":[${mods.map(_.json).mkString(",")}]}"""
  }
}
