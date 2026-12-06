/*
 * CacheFlex (TASK-8, Phase 2 Stage A, L2-001 v1.5.0 L2-g): BankedStore variant with the dedicated
 * SPM data port.
 *
 * Derived from BankedStore.scala (Copyright 2019 SiFive, Inc., Apache-2.0). Elaborated ONLY when
 * CacheFlexKey is set; the BL / upstream build keeps using BankedStore unchanged. The data SRAM macros
 * (cc_banks_*) are identical to BankedStore (same number, depth and width; no byte mask): sub-8B byte
 * enables are handled by read-modify-write in the CF engine (R1).
 *
 * The SPM port is one more `req()` in the sub-bank priority chain. It addresses one full data row
 * (all numBanks sub-banks, `writeBytes` each) of slot (way, set): row index = Cat(way, set, row),
 * exactly the rows the inner beats of that line map to. It has the LOWEST priority; an age counter
 * promotes it above sourceD-read after `spmPromoteCycles` stalled cycles (never above sinkC, sourceC,
 * sinkD or sourceD-write; L2-001 R3).
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.DescribedSRAM

import scala.math.{max, min}

/** CacheFlex (TASK-8): geometry of the data store as seen by the SPM port. */
case class CFStoreGeometry(params: InclusiveCacheParameters)
{
  val innerBytes  = params.inner.manager.beatBytes
  val outerBytes  = params.outer.manager.beatBytes
  val rowBytes    = params.micro.portFactor * max(innerBytes, outerBytes)
  val rowEntries  = params.cache.sizeBytes / rowBytes
  val rowBits     = log2Ceil(rowEntries)
  val numBanks    = rowBytes / params.micro.writeBytes
  val codeBits    = 8*params.micro.writeBytes
  val rowsPerSlot = params.cache.blockBytes / rowBytes
  val rowSelBits  = log2Ceil(rowsPerSlot)
  require (rowBytes <= params.cache.blockBytes, "CacheFlex: a data row must not span two lines")
  require (rowsPerSlot * rowBytes == params.cache.blockBytes)
  require (rowBits == params.wayBits + params.setBits + rowSelBits, "CacheFlex: unexpected data-row layout")
}

class CFSpmStoreReq(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val g = CFStoreGeometry(params)
  val write = Bool()
  val way   = UInt(params.wayBits.W)
  val set   = UInt(params.setBits.W)
  val row   = UInt(max(1, g.rowSelBits).W)
  val mask  = UInt(g.numBanks.W)                        // sub-banks (writeBytes words) of the row
  val data  = Vec(g.numBanks, UInt(g.codeBits.W))
}

class CFBankedStore(params: InclusiveCacheParameters, spmPromoteCycles: Int = 16) extends Module
{
  val g = CFStoreGeometry(params)
  val io = IO(new Bundle {
    val sinkC_adr = Flipped(Decoupled(new BankedStoreInnerAddress(params)))
    val sinkC_dat = Flipped(new BankedStoreInnerPoison(params))
    val sinkD_adr = Flipped(Decoupled(new BankedStoreOuterAddress(params)))
    val sinkD_dat = Flipped(new BankedStoreOuterPoison(params))
    val sourceC_adr = Flipped(Decoupled(new BankedStoreOuterAddress(params)))
    val sourceC_dat = new BankedStoreOuterDecoded(params)
    val sourceD_radr = Flipped(Decoupled(new BankedStoreInnerAddress(params)))
    val sourceD_rdat = new BankedStoreInnerDecoded(params)
    val sourceD_wadr = Flipped(Decoupled(new BankedStoreInnerAddress(params)))
    val sourceD_wdat = Flipped(new BankedStoreInnerPoison(params))
    // CacheFlex (TASK-8): SPM port; read data valid 2 cycles after a read fires (like sourceD)
    val spm_adr  = Flipped(Decoupled(new CFSpmStoreReq(params)))
    val spm_rdat = Output(Vec(g.numBanks, UInt(g.codeBits.W)))
  })

  val innerBytes = params.inner.manager.beatBytes
  val outerBytes = params.outer.manager.beatBytes
  val rowBytes = params.micro.portFactor * max(innerBytes, outerBytes)
  require (rowBytes < params.cache.sizeBytes)
  val rowEntries = params.cache.sizeBytes / rowBytes
  val rowBits = log2Ceil(rowEntries)
  val numBanks = rowBytes / params.micro.writeBytes
  val codeBits = 8*params.micro.writeBytes

  val cc_banks = Seq.tabulate(numBanks) {
    i =>
      DescribedSRAM(
        name = s"cc_banks_$i",
        desc = "Banked Store",
        size = rowEntries,
        data = UInt(codeBits.W)
      )
  }
  // Upstream priority scheme:  sinkC > sourceC > sinkD > sourceDw > sourceDr
  // CacheFlex (TASK-8):         ... > sourceDw > [SPM if promoted] > sourceDr > [SPM]

  class Request extends Bundle {
    val wen      = Bool()
    val index    = UInt(rowBits.W)
    val bankSel  = UInt(numBanks.W)
    val bankSum  = UInt(numBanks.W) // OR of all higher priority bankSels
    val bankEn   = UInt(numBanks.W) // ports actually activated by request
    val data     = Vec(numBanks, UInt(codeBits.W))
  }

  def req[T <: BankedStoreAddress](b: DecoupledIO[T], write: Bool, d: UInt): Request = {
    val beatBytes = if (b.bits.inner) innerBytes else outerBytes
    val ports = beatBytes / params.micro.writeBytes
    val bankBits = log2Ceil(numBanks / ports)
    val words = Seq.tabulate(ports) { i =>
      val data = d((i + 1) * 8 * params.micro.writeBytes - 1, i * 8 * params.micro.writeBytes)
      data
    }
    val a = Cat(b.bits.way, b.bits.set, b.bits.beat)
    val m = b.bits.mask
    val out = Wire(new Request)

    val select = UIntToOH(a(bankBits-1, 0), numBanks/ports)
    val ready  = Cat(Seq.tabulate(numBanks/ports) { i => !(out.bankSum((i+1)*ports-1, i*ports) & m).orR } .reverse)
    b.ready := ready(a(bankBits-1, 0))

    out.wen      := write
    out.index    := a >> bankBits
    out.bankSel  := Mux(b.valid, FillInterleaved(ports, select) & Fill(numBanks/ports, m), 0.U)
    out.bankEn   := Mux(b.bits.noop, 0.U, out.bankSel & FillInterleaved(ports, ready))
    out.data     := Seq.fill(numBanks/ports) { words }.flatten

    out
  }

  // CacheFlex (TASK-8): the SPM port spans a whole row; `valid` gates which priority slot it uses
  def spmReq(valid: Bool): (Request, Bool) = {
    val b = io.spm_adr.bits
    val out = Wire(new Request)
    val ready = !(out.bankSum & b.mask).orR
    out.wen     := b.write
    out.index   := (if (g.rowSelBits == 0) Cat(b.way, b.set) else Cat(b.way, b.set, b.row(g.rowSelBits-1, 0)))
    out.bankSel := Mux(valid, b.mask, 0.U)
    out.bankEn  := Mux(ready, out.bankSel, 0.U)
    out.data    := b.data
    (out, ready)
  }

  val innerData = 0.U((8*innerBytes).W)
  val outerData = 0.U((8*outerBytes).W)
  val W = true.B
  val R = false.B

  val sinkC_req    = req(io.sinkC_adr,    W, io.sinkC_dat.data)
  val sinkD_req    = req(io.sinkD_adr,    W, io.sinkD_dat.data)
  val sourceC_req  = req(io.sourceC_adr,  R, outerData)
  val sourceD_rreq = req(io.sourceD_radr, R, innerData)
  val sourceD_wreq = req(io.sourceD_wadr, W, io.sourceD_wdat.data)

  // CacheFlex (TASK-8): starvation/age counter
  val spmAge = RegInit(0.U(log2Ceil(spmPromoteCycles + 1).W))
  val spmPromote = spmAge === spmPromoteCycles.U
  when (io.spm_adr.fire || !io.spm_adr.valid) { spmAge := 0.U }
    .elsewhen (!spmPromote) { spmAge := spmAge + 1.U }
  val (spmHi_req, spmHi_ready) = spmReq(io.spm_adr.valid &&  spmPromote)
  val (spmLo_req, spmLo_ready) = spmReq(io.spm_adr.valid && !spmPromote)
  io.spm_adr.ready := Mux(spmPromote, spmHi_ready, spmLo_ready)

  val reqs = Seq(sinkC_req, sourceC_req, sinkD_req, sourceD_wreq, spmHi_req, sourceD_rreq, spmLo_req)

  // Connect priorities; note that even if a request does not go through due to failing
  // to obtain a needed subbank, it still blocks overlapping lower priority requests.
  reqs.foldLeft(0.U) { case (sum, req) =>
    req.bankSum := sum
    req.bankSel | sum
  }
  // Access the banks
  val regout = VecInit(cc_banks.zipWithIndex.map { case (b, i) =>
    val en  = reqs.map(_.bankEn(i)).reduce(_||_)
    val sel = reqs.map(_.bankSel(i))
    val wen = PriorityMux(sel, reqs.map(_.wen))
    val idx = PriorityMux(sel, reqs.map(_.index))
    val data= PriorityMux(sel, reqs.map(_.data(i)))

    when (wen && en) { b.write(idx, data) }
    RegEnable(b.read(idx, !wen && en), RegNext(!wen && en))
  })

  val regsel_sourceC = RegNext(RegNext(sourceC_req.bankEn))
  val regsel_sourceD = RegNext(RegNext(sourceD_rreq.bankEn))
  val regsel_spm     = RegNext(RegNext(Mux(io.spm_adr.bits.write, 0.U, spmHi_req.bankEn | spmLo_req.bankEn)))

  val decodeC = regout.zipWithIndex.map {
    case (r, i) => Mux(regsel_sourceC(i), r, 0.U)
  }.grouped(outerBytes/params.micro.writeBytes).toList.transpose.map(s => s.reduce(_|_))

  io.sourceC_dat.data := Cat(decodeC.reverse)

  val decodeD = regout.zipWithIndex.map {
    // Intentionally not Mux1H and/or an indexed-mux b/c we want it 0 when !sel to save decode power
    case (r, i) => Mux(regsel_sourceD(i), r, 0.U)
  }.grouped(innerBytes/params.micro.writeBytes).toList.transpose.map(s => s.reduce(_|_))

  io.sourceD_rdat.data := Cat(decodeD.reverse)

  io.spm_rdat := VecInit(regout.zipWithIndex.map { case (r, i) => Mux(regsel_spm(i), r, 0.U) })

  private def banks = cc_banks.map("\"" + _.pathName + "\"").mkString(",")
  def json: String = s"""{"widthBytes":${params.micro.writeBytes},"mem":[${banks}]}"""
}
