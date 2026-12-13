/*
 * Copyright 2019 SiFive, Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You should have received a copy of LICENSE.Apache2 along with
 * this software. If not, you may obtain a copy at
 *
 *    https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config._
import freechips.rocketchip.diplomacy._


import freechips.rocketchip.regmapper._
import freechips.rocketchip.tilelink._

class InclusiveCache(
  val cache: CacheParameters,
  val micro: InclusiveCacheMicroParameters,
  control: Option[InclusiveCacheControlParameters] = None,
  cacheflex: Option[CacheFlexL2Params] = None
  )(implicit p: Parameters)
    extends LazyModule
{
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
      sourceId      = IdRange(0, InclusiveCacheParameters.out_mshrs(cache, micro)),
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

  // CacheFlex: uncached SPM aperture served directly from the L2 data ways (vector spm_ld / spm_st)
  val cfnode = cacheflex.map { cf => TLManagerNode(Seq(TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v1(
      address            = Seq(AddressSet(cf.apertureBase, cf.apertureSize - 1)),
      resources          = new SimpleDevice("cacheflex-spm", Seq("cacheflex,spm0")).reg("mem"),
      regionType         = RegionType.UNCACHED,
      executable         = false,
      supportsGet        = TransferSizes(1, 8),
      supportsPutFull    = TransferSizes(1, 8),
      supportsPutPartial = TransferSizes(1, 8),
      fifoId             = Some(0))),
    beatBytes  = 8,
    minLatency = 1)))
  }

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

    val regmap = ctlnode.map { c =>
      c.regmap(
        0x000 -> RegFieldGroup("Config", Some("Information about the Cache Configuration"), Seq(banksR, waysR, lgSetsR, lgBlockBytesR)),
        0x200 -> (if (control.get.beatBytes >= 8) Seq(flush64) else Seq()),
        0x240 -> Seq(flush32)
      )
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
      val scheduler = Module(new InclusiveCacheBankScheduler(params, cacheflex.isDefined)).suggestName("inclusive_cache_bank_sched")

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

    // ---------------------------------------------------------------- CacheFlex
    cacheflex.foreach { cf =>
      require(mods.size == 1, "CacheFlex supports a single L2 bank")
      require(cache.sets == 1024 && cache.ways == 8 && cache.blockBytes == 64,
        "CacheFlex engine is built for the 512 KiB / 8-way / 1024-set / 64 B L2 (slot/rank fields are fixed-width)")
      require(cf.apertureSize >= BigInt(cache.ways - 1) * cache.sets * cache.blockBytes && cf.apertureSize <= (BigInt(1) << 19))
      val sched = mods.head
      val (tl, tlEdge) = cfnode.get.in.head
      val arb = Module(new Arbiter(new CFReq, 2))
      // (0) TL aperture: single outstanding 8 B access
      val tlBusy  = RegInit(false.B)
      val tlA     = Reg(chiselTypeOf(tl.a.bits))
      val off     = tl.a.bits.address - cf.apertureBase.U
      arb.io.in(0).valid      := tl.a.valid && !tlBusy
      arb.io.in(0).bits.cmd   := Mux(tl.a.bits.opcode === TLMessages.Get, CFCmd.RD, CFCmd.WR)
      arb.io.in(0).bits.src   := 0.U
      arb.io.in(0).bits.slot  := off(18, 6)
      arb.io.in(0).bits.wdata := tl.a.bits.data << (off(5, 3) * 64.U)
      arb.io.in(0).bits.wmask := tl.a.bits.mask << (off(5, 3) * 8.U)
      arb.io.in(0).bits.arg   := 0.U
      tl.a.ready := arb.io.in(0).ready && !tlBusy
      when (tl.a.fire) { tlBusy := true.B; tlA := tl.a.bits }
      val tlResp   = RegInit(false.B)
      val tlRData  = Reg(UInt(64.W))
      val tlDenied = Reg(Bool())
      when (sched.io.cfResp.valid && sched.io.cfResp.bits.src === 0.U) {
        tlResp := true.B
        val toff = tlA.address - cf.apertureBase.U
        tlRData := (sched.io.cfResp.bits.rdata >> (toff(5, 3) * 64.U))(63, 0)
        tlDenied := sched.io.cfResp.bits.err
      }
      tl.d.valid := tlResp
      tl.d.bits := Mux(tlA.opcode === TLMessages.Get,
        tlEdge.AccessAck(tlA, tlRData, tlDenied, tlDenied),
        tlEdge.AccessAck(tlA, tlDenied))
      when (tl.d.fire) { tlResp := false.B; tlBusy := false.B }
      tl.b.valid := false.B
      tl.c.ready := true.B
      tl.e.ready := true.B
      // (1) core-side CacheFlex unit sideband (dedicated wires from the tile, see boom cacheflex/CacheFlexUnit.scala)
      val sbValid = WireInit(false.B)
      val sbBits  = WireInit(0.U((new CFReq).getWidth.W))
      chisel3.util.experimental.BoringUtils.addSink(sbValid, "cf_sb_req_valid")
      chisel3.util.experimental.BoringUtils.addSink(sbBits, "cf_sb_req_bits")
      arb.io.in(1).valid := sbValid
      arb.io.in(1).bits  := sbBits.asTypeOf(new CFReq)
      arb.io.in(1).bits.src := 1.U
      val sbReady     = Wire(Bool());        sbReady := arb.io.in(1).ready
      val sbRespValid = Wire(Bool());        sbRespValid := sched.io.cfResp.valid && sched.io.cfResp.bits.src === 1.U
      val sbRespData  = Wire(UInt(512.W));   sbRespData := sched.io.cfResp.bits.rdata
      val sbRespArg   = Wire(UInt(64.W));    sbRespArg := sched.io.cfResp.bits.arg
      val sbRespErr   = Wire(Bool());        sbRespErr := sched.io.cfResp.bits.err
      val convClean   = Wire(UInt(64.W));    convClean := sched.io.cfConvClean
      val convDirty   = Wire(UInt(64.W));    convDirty := sched.io.cfConvDirty
      val wayMap      = Wire(UInt(8.W));     wayMap := sched.io.cfWayMap
      chisel3.util.experimental.BoringUtils.addSource(sbReady, "cf_sb_req_ready")
      chisel3.util.experimental.BoringUtils.addSource(sbRespValid, "cf_sb_resp_valid")
      chisel3.util.experimental.BoringUtils.addSource(sbRespData, "cf_sb_resp_data")
      chisel3.util.experimental.BoringUtils.addSource(sbRespArg, "cf_sb_resp_arg")
      chisel3.util.experimental.BoringUtils.addSource(sbRespErr, "cf_sb_resp_err")
      chisel3.util.experimental.BoringUtils.addSource(convClean, "cf_l2_conv_clean")
      chisel3.util.experimental.BoringUtils.addSource(convDirty, "cf_l2_conv_dirty")
      chisel3.util.experimental.BoringUtils.addSource(wayMap, "cf_l2_way_map")
      sched.io.cfReq <> arb.io.out
    }
    if (cacheflex.isEmpty) {
      mods.foreach { m => m.io.cfReq.valid := false.B; m.io.cfReq.bits := DontCare }
    }

    def json = s"""{"banks":[${mods.map(_.json).mkString(",")}]}"""
  }
}
