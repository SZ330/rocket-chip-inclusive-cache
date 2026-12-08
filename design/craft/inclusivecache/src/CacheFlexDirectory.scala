/*
 * CacheFlex (TASK-8, Phase 2 Stage A, L2-001 v1.5.0 L2-b): Directory variant for the CacheFlex L2.
 *
 * Derived from Directory.scala (Copyright 2019 SiFive, Inc., Apache-2.0). Elaborated ONLY when
 * CacheFlexKey is set (CFInclusiveCache); the BL / upstream build keeps using Directory unchanged.
 * Differences to Directory:
 *  - victim selection goes through the eligible-way selector of L2-001 §5.3 (SPM-mode ways are never
 *    victims; bit-identical to upstream when io.spmWays === 0);
 *  - a low-priority, read-only `cfRead` port returning the raw entries of one set (used by the CF
 *    engine for the forced-way PREPARE lookup and the CP_FETCH hit check). It only issues when the
 *    scheduler is not reading and no directory write is pending, so it never perturbs the
 *    scheduler's read/bypass pipeline or the replacement LFSR.
 * The CacheFlex per-line metadata (is_spm, owner_id; MICROARCH §2.1) is NOT stored in cc_dir: it lives in
 * the CF engine's slot table (CacheFlexEngine.scala, `tbl`), the directory-entry extension indexed exactly
 * like cc_dir (set x way) and wiped at reset like cc_dir. A live SPM line's cc_dir entry is INVALID.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import MetaData._
import chisel3.experimental.dataview.BundleUpcastable
import freechips.rocketchip.util.DescribedSRAM

class CFDirectory(params: InclusiveCacheParameters) extends Module
{
  val io = IO(new Bundle {
    val write  = Flipped(Decoupled(new DirectoryWrite(params)))
    val read   = Flipped(Valid(new DirectoryRead(params))) // sees same-cycle write
    val result = Valid(new DirectoryResult(params))
    val ready  = Bool() // reset complete; can enable access
    // CacheFlex (TASK-8)
    val spmWays  = Input(UInt(params.cache.ways.W))          // SPM-mode ways (never victims)
    val cfRead   = Flipped(Decoupled(UInt(params.setBits.W))) // raw set read (CF engine)
    val cfResult = Valid(Vec(params.cache.ways, new DirectoryEntry(params)))
  })

  val codeBits = new DirectoryEntry(params).getWidth

  val cc_dir =  DescribedSRAM(
    name = "cc_dir",
    desc = "Directory RAM",
    size = params.cache.sets,
    data = Vec(params.cache.ways, UInt(codeBits.W))
  )

  val write = Queue(io.write, 1) // must inspect contents => max size 1

  // Wiping the Directory with 0s on reset has ultimate priority
  val wipeCount = RegInit(0.U((params.setBits + 1).W))
  val wipeOff = RegNext(false.B, true.B) // don't wipe tags during reset
  val wipeDone = wipeCount(params.setBits)
  val wipeSet = wipeCount(params.setBits - 1,0)

  io.ready := wipeDone
  when (!wipeDone && !wipeOff) { wipeCount := wipeCount + 1.U }
  assert (wipeDone || !io.read.valid)

  // CacheFlex (TASK-8): CF reads only in otherwise idle cycles with no pending write
  io.cfRead.ready := wipeDone && !io.read.valid && !write.valid
  val cfRen = io.cfRead.fire

  // Be explicit for dumb 1-port inference
  val ren = io.read.valid || cfRen
  val wen = (!wipeDone && !wipeOff) || write.valid
  assert (!io.read.valid || wipeDone)

  require (codeBits <= 256)

  write.ready := !io.read.valid
  when (!ren && wen) {
    cc_dir.write(
      Mux(wipeDone, write.bits.set, wipeSet),
      VecInit.fill(params.cache.ways) { Mux(wipeDone, write.bits.data.asUInt, 0.U) },
      UIntToOH(write.bits.way, params.cache.ways).asBools.map(_ || !wipeDone))
  }

  val sren = io.read.valid
  val ren1 = RegInit(false.B)
  val ren2 = if (params.micro.dirReg) RegInit(false.B) else ren1
  ren2 := ren1
  ren1 := sren

  val cfRen1 = RegNext(cfRen, false.B)
  val cfRen2 = if (params.micro.dirReg) RegNext(cfRen1, false.B) else cfRen1

  val bypass_valid = params.dirReg(write.valid)
  val bypass = params.dirReg(write.bits, ren1 && write.valid)
  val rawout = cc_dir.read(Mux(io.read.valid, io.read.bits.set, io.cfRead.bits), ren)
  val regout = params.dirReg(rawout, ren1 || cfRen1)
  val tag = params.dirReg(RegEnable(io.read.bits.tag, sren), ren1)
  val set = params.dirReg(RegEnable(io.read.bits.set, sren), ren1)

  // Compute the victim way in case of an evicition (upstream LFSR candidate)
  val victimLFSR = random.LFSR(width = 16, params.dirReg(sren))(InclusiveCacheParameters.lfsrBits-1, 0)
  val victimSums = Seq.tabulate(params.cache.ways) { i => ((1 << InclusiveCacheParameters.lfsrBits)*i / params.cache.ways).U }
  val victimLTE  = Cat(victimSums.map { _ <= victimLFSR }.reverse)
  val victimSimp = Cat(0.U(1.W), victimLTE(params.cache.ways-1, 1), 1.U(1.W))
  val victimCandOH = victimSimp(params.cache.ways-1,0) & ~(victimSimp >> 1)
  val victimCand = OHToUInt(victimCandOH)
  assert (!ren2 || victimLTE(0) === 1.U)
  assert (!ren2 || ((victimSimp >> 1) & ~victimSimp) === 0.U) // monotone
  assert (!ren2 || PopCount(victimCandOH) === 1.U)

  // CacheFlex (TASK-8): eligible-way selector (L2-001 §5.3)
  //   victimOH = (cand & elig) =/= 0 ? cand : next eligible way scanning upward (circularly) from cand
  val nWays = params.cache.ways
  val elig = (~io.spmWays)(nWays-1, 0)
  val eligRot = (Cat(elig, elig) >> victimCand)(nWays-1, 0)          // rotateRight(elig, idx(cand))
  val pickRot = PriorityEncoderOH(eligRot)
  val pickOH  = (Cat(pickRot, pickRot) << victimCand)(2*nWays-1, nWays) // rotateLeft(pick, idx(cand))
  val victimWayOH = Mux((victimCandOH & elig).orR, victimCandOH, pickOH)
  val victimWay = OHToUInt(victimWayOH)
  assert (!ren2 || elig =/= 0.U, "CacheFlex: no cache-mode way left (spmWays covers every way)")
  assert (!ren2 || PopCount(victimWayOH) === 1.U, "CacheFlex: victim is not one-hot")
  assert (!ren2 || (victimWayOH & io.spmWays) === 0.U, "CacheFlex: SPM-mode way selected as victim")

  val setQuash = bypass_valid && bypass.set === set
  val tagMatch = bypass.data.tag === tag
  val wayMatch = bypass.way === victimWay

  val ways = regout.map(d => d.asTypeOf(new DirectoryEntry(params)))
  val hits = Cat(ways.zipWithIndex.map { case (w, i) =>
    w.tag === tag && w.state =/= INVALID && (!setQuash || i.U =/= bypass.way)
  }.reverse)
  val hit = hits.orR

  io.result.valid := ren2
  io.result.bits.viewAsSupertype(chiselTypeOf(bypass.data)) := Mux(hit, Mux1H(hits, ways), Mux(setQuash && (tagMatch || wayMatch), bypass.data, Mux1H(victimWayOH, ways)))
  io.result.bits.hit := hit || (setQuash && tagMatch && bypass.data.state =/= INVALID)
  io.result.bits.way := Mux(hit, OHToUInt(hits), Mux(setQuash && tagMatch, bypass.way, victimWay))

  // CacheFlex (TASK-8): raw entries of the CF-read set
  io.cfResult.valid := cfRen2
  io.cfResult.bits  := VecInit(ways)

  params.ccover(ren2 && setQuash && tagMatch, "DIRECTORY_HIT_BYPASS", "Bypassing write to a directory hit")
  params.ccover(ren2 && setQuash && !tagMatch && wayMatch, "DIRECTORY_EVICT_BYPASS", "Bypassing a write to a directory eviction")

  def json: String = s"""{"clients":${params.clientBits},"mem":"${cc_dir.pathName}","clean":"${wipeDone.pathName}"}"""
}
