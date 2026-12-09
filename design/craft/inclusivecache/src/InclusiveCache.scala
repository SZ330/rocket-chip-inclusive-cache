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
import sifive.blocks.inclusivecache.cacheflex.{CacheFlexParams => CFP}

class InclusiveCache(
  val cache: CacheParameters,
  val micro: InclusiveCacheMicroParameters,
  control: Option[InclusiveCacheControlParameters] = None,
  val cacheflex: Boolean = false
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

  // ------------------------------------------------------------------ CacheFlex ports
  // Dedicated SPM port: an uncached manager covering the physical L2 way window
  // (base + way*wayBytes + set*blockBytes); requests go straight to the BankedStore.
  val spmNode = if (!cacheflex) None else Some(TLManagerNode(Seq(TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v1(
      address            = Seq(AddressSet(CFP.SPM_WINDOW_BASE, cache.sizeBytes - 1)),
      resources          = new SimpleDevice("cacheflex-spm", Seq("cacheflex,spm-window")).reg("mem"),
      regionType         = RegionType.UNCACHED,
      executable         = false,
      supportsGet        = TransferSizes(1, cache.blockBytes),
      supportsPutFull    = TransferSizes(1, cache.blockBytes),
      supportsPutPartial = TransferSizes(1, cache.blockBytes),
      fifoId             = Some(0),
      mayDenyGet         = true,
      mayDenyPut         = true)),
    beatBytes  = cache.beatBytes,
    minLatency = 1))))
  // Spill client: dealloc(preserve) writes SPM slots back to memory coherently through the system bus
  val spmMasterNode = if (!cacheflex) None else Some(TLClientNode(Seq(TLMasterPortParameters.v1(
    clients = Seq(TLMasterParameters.v1(name = "l2-cacheflex-spill", sourceId = IdRange(0, 1)))))))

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

    // CacheFlex control registers (written by the core's CacheFlex unit)
    val cfWayMap  = RegInit(0.U(cache.ways.W))
    val cfOwner   = RegInit(0.U(8.W))
    val cfBacking = RegInit(0.U(64.W))
    val cfCmdBusy = RegInit(false.B) // accepted command, engine working
    val cfCmdSent = RegInit(false.B) // handed to the engine
    val cfCmdOut  = RegInit(false.B) // completion pending on the register write response
    val cfCmdWord = Reg(UInt(64.W))
    val cfResult  = RegInit(0.U(64.W))
    val cfConvClean = WireDefault(0.U(64.W))
    val cfConvDirty = WireDefault(0.U(64.W))
    val cfSpills    = WireDefault(0.U(64.W))
    val cfBusy      = WireDefault(false.B)
    val cfCmd = RegField.w(64, RegWriteFn((ivalid, oready, data) => {
      val iready = !cfCmdBusy && !cfCmdOut
      when (ivalid && iready) { cfCmdBusy := true.B; cfCmdSent := false.B; cfCmdWord := data }
      when (oready && cfCmdOut) { cfCmdOut := false.B }
      (iready, cfCmdOut)
    }), RegFieldDesc("CF_CMD", "CacheFlex command (blocking until complete)"))

    val cfRegs = if (!cacheflex) Seq() else Seq(
      CFP.CF_WAYMAP     -> Seq(RegField(cache.ways, cfWayMap, RegFieldDesc("CF_WAYMAP", "ways in SPM mode"))),
      CFP.CF_OWNER      -> Seq(RegField(8, cfOwner, RegFieldDesc("CF_OWNER", "current SPM owner id"))),
      CFP.CF_BACKING    -> Seq(RegField(64, cfBacking, RegFieldDesc("CF_BACKING", "preserve spill base"))),
      CFP.CF_CMD        -> Seq(cfCmd),
      CFP.CF_RESULT     -> Seq(RegField.r(64, cfResult, RegFieldDesc("CF_RESULT", "result of the last command"))),
      CFP.CF_CONV_CLEAN -> Seq(RegField.r(64, cfConvClean, RegFieldDesc("CF_CONV_CLEAN", "clean conversions"))),
      CFP.CF_CONV_DIRTY -> Seq(RegField.r(64, cfConvDirty, RegFieldDesc("CF_CONV_DIRTY", "dirty conversions"))),
      CFP.CF_SPILLS     -> Seq(RegField.r(64, cfSpills, RegFieldDesc("CF_SPILLS", "preserve spills"))),
      CFP.CF_BUSY       -> Seq(RegField.r(1, cfBusy, RegFieldDesc("CF_BUSY", "engine busy"))))

    val regmap = ctlnode.map { c =>
      c.regmap((Seq(
        0x000 -> RegFieldGroup("Config", Some("Information about the Cache Configuration"), Seq(banksR, waysR, lgSetsR, lgBlockBytesR)),
        0x200 -> (if (control.get.beatBytes >= 8) Seq(flush64) else Seq()),
        0x240 -> Seq(flush32)
      ) ++ cfRegs): _*)
    }
    if (cacheflex) {
      require(ctlnode.isDefined, "CacheFlex needs the L2 control port")
      require(node.edges.in.size == 1, "CacheFlex supports a single L2 bank")
      require(control.get.beatBytes >= 8, "CacheFlex control registers are 64-bit")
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
      val cfEdges = spmNode.map(n => (n.in(0)._2, spmMasterNode.get.out(0)._2))
      val scheduler = Module(new InclusiveCacheBankScheduler(params, cfEdges)).suggestName("inclusive_cache_bank_sched")

      scheduler.cfio.foreach { cf =>
        val (win, _) = spmNode.get.in(0)
        val (mst, _) = spmMasterNode.get.out(0)
        cf.cfg.wayMap  := cfWayMap
        cf.cfg.owner   := cfOwner
        cf.cfg.backing := cfBacking
        cf.cmd.valid := cfCmdBusy && !cfCmdSent
        cf.cmd.bits  := CacheFlexCmd.decode(params, cfCmdWord)
        when (cf.cmd.fire) { cfCmdSent := true.B }
        when (cf.resp.valid) { cfCmdBusy := false.B; cfCmdOut := true.B; cfResult := cf.resp.bits }
        cf.win_a <> win.a
        win.d <> cf.win_d
        win.b.valid := false.B
        win.c.ready := true.B
        win.e.ready := true.B
        mst.a <> cf.mst_a
        cf.mst_d <> mst.d
        mst.b.ready := true.B
        mst.c.valid := false.B
        mst.e.valid := false.B
        cfConvClean := cf.convClean
        cfConvDirty := cf.convDirty
        cfSpills    := cf.spills
        cfBusy      := cf.busy
      }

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
      scheduler.io.req.bits.spm     := false.B
      scheduler.io.req.bits.set     := 0.U
      scheduler.io.req.bits.way     := 0.U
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
