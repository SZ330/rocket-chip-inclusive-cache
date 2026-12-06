/*
 * CacheFlex (TASK-8, Phase 2 Stage A, L2-001 v1.5.0 L2-a / SB-3): coherence-manager instantiation of
 * the CacheFlex L2. Called from WithInclusiveCache (Configs.scala) iff the coherence-manager context's
 * Parameters have CacheFlexKey set. Same wiring as the upstream closure (filter, buffers, cork,
 * physical filter, l2_ctrl), with CFInclusiveCache, plus registration of the SPM sideband sink in
 * context.anyLocationMap (CacheFlexSpmL2Location) for the post-HasTiles binding trait.
 */

package freechips.rocketchip.subsystem

import org.chipsalliance.cde.config._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.devices.tilelink._
import freechips.rocketchip.interrupts._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.util._
import freechips.rocketchip.cacheflex._
import sifive.blocks.inclusivecache._

object CacheFlexL2
{
  def coherenceManager(context: HasTileLinkLocations): (TLInwardNode, TLOutwardNode, Option[IntOutwardNode]) = {
    implicit val p = context.p
    val cf = p(CacheFlexKey).get
    require (p(BankedL2Key).nBanks == 1, "CacheFlex (Stage A): the CF L2 supports exactly one bank")
    val sbus = context.tlBusWrapperLocationMap(SBUS)
    val cbus = context.tlBusWrapperLocationMap.lift(CBUS).getOrElse(sbus)
    val InclusiveCacheParams(
      ways,
      sets,
      writeBytes,
      portFactor,
      memCycles,
      physicalFilter,
      hintsSkipProbe,
      bufInnerInterior,
      bufInnerExterior,
      bufOuterInterior,
      bufOuterExterior) = p(InclusiveCacheKey)

    val l2 = LazyModule(new CFInclusiveCache(
      CacheParameters(
        level = 2,
        ways = ways,
        sets = sets,
        blockBytes = sbus.blockBytes,
        beatBytes = sbus.beatBytes,
        hintsSkipProbe = hintsSkipProbe),
      InclusiveCacheMicroParameters(
        writeBytes = writeBytes,
        portFactor = portFactor,
        memCycles = memCycles,
        innerBuf = bufInnerInterior,
        outerBuf = bufOuterInterior),
      Some(InclusiveCacheControlParameters(
        address = InclusiveCacheParameters.L2ControlAddress,
        beatBytes = cbus.beatBytes)),
      cf))

    def skipMMIO(x: TLClientParameters) = {
      val dcacheMMIO =
        x.requestFifo &&
        x.sourceId.start % 2 == 1 && // 1 => dcache issues acquires from another master
        x.nodePath.last.name == "dcache.node"
      if (dcacheMMIO) None else Some(x)
    }

    val filter = LazyModule(new TLFilter(cfilter = skipMMIO))
    val l2_inner_buffer = bufInnerExterior()
    val l2_outer_buffer = bufOuterExterior()
    val cork = LazyModule(new TLCacheCork)
    val lastLevelNode = cork.node

    l2_inner_buffer.suggestName("InclusiveCache_inner_TLBuffer")
    l2_outer_buffer.suggestName("InclusiveCache_outer_TLBuffer")

    l2_inner_buffer.node :*= filter.node
    l2.node :*= l2_inner_buffer.node
    l2_outer_buffer.node :*= l2.node

    /* PhysicalFilters need to be on the TL-C side of a CacheCork to prevent Acquire.NtoB -> Grant.toT */
    physicalFilter match {
      case None => lastLevelNode :*= l2_outer_buffer.node
      case Some(fp) => {
        val physicalFilter = LazyModule(new PhysicalFilter(fp.copy(controlBeatBytes = cbus.beatBytes)))
        lastLevelNode :*= physicalFilter.node :*= l2_outer_buffer.node
        physicalFilter.controlNode := cbus.coupleTo("physical_filter") {
          TLBuffer(1) := TLFragmenter(cbus) := _
        }
      }
    }

    l2.ctlnode.foreach {
      _ := cbus.coupleTo("l2_ctrl") { TLBuffer(1) := TLFragmenter(cbus) := _ }
    }

    // CacheFlex (TASK-8, SB-3): the tiles do not exist yet; publish the SPM sink for the subsystem
    context.anyLocationMap += (CacheFlexSpmL2Location -> l2.spmSinkNode)

    ElaborationArtefacts.add("l2.json", l2.module.json)
    (filter.node, lastLevelNode, None)
  }
}
