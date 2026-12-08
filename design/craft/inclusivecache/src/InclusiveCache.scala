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
import chisel3.util.experimental.BoringUtils
import cacheflex.CacheFlexParams

class InclusiveCache(
  val cache: CacheParameters,
  val micro: InclusiveCacheMicroParameters,
  control: Option[InclusiveCacheControlParameters] = None,
  cacheflexBeatBytes: Int = 8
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

  // CacheFlex: dedicated SPM port (uncached TL window that maps straight onto the SPM-mode L2 ways)
  val spmdevice = new SimpleDevice("cacheflex-spm", Seq("cacheflex,spm0"))
  val spmnode = if (micro.cacheflex) Some(TLManagerNode(Seq(TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v1(
      address            = Seq(AddressSet(CacheFlexParams.SPM_APERTURE_BASE, CacheFlexParams.SPM_APERTURE_SIZE - 1)),
      resources          = spmdevice.reg("mem"),
      regionType         = RegionType.UNCACHED,
      executable         = false,
      supportsGet        = TransferSizes(1, cacheflexBeatBytes),
      supportsPutFull    = TransferSizes(1, cacheflexBeatBytes),
      supportsPutPartial = TransferSizes(1, cacheflexBeatBytes),
      fifoId             = Some(0))),
    beatBytes  = cacheflexBeatBytes,
    minLatency = 1)))) else None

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
      val scheduler = Module(new InclusiveCacheBankScheduler(params)).suggestName("inclusive_cache_bank_sched")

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

    // ---------------- CacheFlex wiring ----------------
    spmnode.foreach { n =>
      require(mods.size == 1, "CacheFlex supports a single L2 bank (1024 sets)")
      require(cacheflexBeatBytes == 8)
      val cf = mods.head.io.cf.get
      val (in, edge) = n.in(0)
      val busy    = RegInit(false.B)
      val rSource = Reg(UInt(edge.bundle.sourceBits.W))
      val rSize   = Reg(UInt(edge.bundle.sizeBits.W))
      val rIsGet  = Reg(Bool())
      cf.ap_req.valid       := in.a.valid && !busy
      in.a.ready            := cf.ap_req.ready && !busy
      cf.ap_req.bits.write  := in.a.bits.opcode =/= TLMessages.Get
      cf.ap_req.bits.offset := in.a.bits.address - CacheFlexParams.SPM_APERTURE_BASE.U
      cf.ap_req.bits.data   := in.a.bits.data
      cf.ap_req.bits.mask   := in.a.bits.mask
      when (in.a.fire) {
        busy    := true.B
        rSource := in.a.bits.source
        rSize   := in.a.bits.size
        rIsGet  := in.a.bits.opcode === TLMessages.Get
      }
      in.d.valid := cf.ap_resp.valid
      cf.ap_resp.ready := in.d.ready
      in.d.bits := Mux(rIsGet,
        edge.AccessAck(rSource, rSize, cf.ap_resp.bits.data, cf.ap_resp.bits.error, false.B),
        edge.AccessAck(rSource, rSize, cf.ap_resp.bits.error))
      when (in.d.fire) { busy := false.B }
      in.b.valid := false.B
      in.c.ready := true.B
      in.e.ready := true.B

      // sideband to/from the BOOM CacheFlex unit (same 100 MHz clock as the tile)
      val wayMap   = Wire(UInt(8.W));  wayMap   := 0.U; BoringUtils.addSink(wayMap,   "cacheflex_way_map")
      val owner    = Wire(UInt(8.W));  owner    := 0.U; BoringUtils.addSink(owner,    "cacheflex_owner")
      val cmdValid = Wire(UInt(1.W));  cmdValid := 0.U; BoringUtils.addSink(cmdValid, "cacheflex_cmd_valid")
      val cmdBits  = Wire(UInt(32.W)); cmdBits  := 0.U; BoringUtils.addSink(cmdBits,  "cacheflex_cmd_bits")
      cf.wayMap    := wayMap
      cf.owner     := owner
      cf.cmd_valid := cmdValid.asBool
      cf.cmd_bits  := cmdBits
      val cmdDone  = Wire(UInt(1.W));  cmdDone := cf.cmd_done;   BoringUtils.addSource(cmdDone, "cacheflex_cmd_done")
      val cmdRes   = Wire(UInt(32.W)); cmdRes  := cf.cmd_result; BoringUtils.addSource(cmdRes,  "cacheflex_cmd_result")
      val cClean   = Wire(UInt(64.W)); cClean  := cf.convClean;  BoringUtils.addSource(cClean,  "cacheflex_conv_clean")
      val cDirty   = Wire(UInt(64.W)); cDirty  := cf.convDirty;  BoringUtils.addSource(cDirty,  "cacheflex_conv_dirty")
      val eIdle    = Wire(UInt(1.W));  eIdle   := cf.idle;       BoringUtils.addSource(eIdle,   "cacheflex_engine_idle")
    }

    def json = s"""{"banks":[${mods.map(_.json).mkString(",")}]}"""
  }
}
