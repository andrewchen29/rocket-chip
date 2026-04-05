// See LICENSE.Berkeley for license details.
// See LICENSE.SiFive for license details.

package freechips.rocketchip.tile

import chisel3._
import chisel3.util._
import chisel3.experimental.IntParam

import org.chipsalliance.cde.config._
import org.chipsalliance.diplomacy.lazymodule._

import freechips.rocketchip.rocket.{
  MStatus, HellaCacheIO, TLBPTWIO, CanHavePTW, CanHavePTWModule,
  SimpleHellaCacheIF, M_XRD, PTE, PRV, M_SZ
}
import freechips.rocketchip.tilelink.{
  TLNode, TLIdentityNode, TLClientNode, TLMasterParameters, TLMasterPortParameters
}
import freechips.rocketchip.util.InOrderArbiter

case object BuildRoCC extends Field[Seq[Parameters => LazyRoCC]](Nil)

class RoCCInstruction extends Bundle {
  val funct = Bits(7.W)
  val rs2 = Bits(5.W)
  val rs1 = Bits(5.W)
  val xd = Bool()
  val xs1 = Bool()
  val xs2 = Bool()
  val rd = Bits(5.W)
  val opcode = Bits(7.W)
}

class RoCCCommand(implicit p: Parameters) extends CoreBundle()(p) {
  val inst = new RoCCInstruction
  val rs1 = Bits(xLen.W)
  val rs2 = Bits(xLen.W)
  val status = new MStatus
}

class RoCCResponse(implicit p: Parameters) extends CoreBundle()(p) {
  val rd = Bits(5.W)
  val data = Bits(xLen.W)
}

class RoCCCoreIO(val nRoCCCSRs: Int = 0)(implicit p: Parameters) extends CoreBundle()(p) {
  val cmd = Flipped(Decoupled(new RoCCCommand))
  val resp = Decoupled(new RoCCResponse)
  val mem = new HellaCacheIO
  val busy = Output(Bool())
  val interrupt = Output(Bool())
  val exception = Input(Bool())
  val csrs = Flipped(Vec(nRoCCCSRs, new CustomCSRIO))
}

class RoCCIO(val nPTWPorts: Int, nRoCCCSRs: Int)(implicit p: Parameters) extends RoCCCoreIO(nRoCCCSRs)(p) {
  val ptw = Vec(nPTWPorts, new TLBPTWIO)
  val fpu_req = Decoupled(new FPInput)
  val fpu_resp = Flipped(Decoupled(new FPResult))
}

/** Base classes for Diplomatic TL2 RoCC units **/
abstract class LazyRoCC(
  val opcodes: OpcodeSet,
  val nPTWPorts: Int = 0,
  val usesFPU: Boolean = false,
  val roccCSRs: Seq[CustomCSR] = Nil
)(implicit p: Parameters) extends LazyModule {
  val module: LazyRoCCModuleImp
  require(roccCSRs.map(_.id).toSet.size == roccCSRs.size)
  val atlNode: TLNode = TLIdentityNode()
  val tlNode: TLNode = TLIdentityNode()
  val stlNode: TLNode = TLIdentityNode()
}

class LazyRoCCModuleImp(outer: LazyRoCC) extends LazyModuleImp(outer) {
  val io = IO(new RoCCIO(outer.nPTWPorts, outer.roccCSRs.size))
  io := DontCare
}

/** Mixins for including RoCC **/

trait HasLazyRoCC extends CanHavePTW { this: BaseTile =>
  val roccs = p(BuildRoCC).map(_(p))
  val roccCSRs = roccs.map(_.roccCSRs) // the set of custom CSRs requested by all roccs
  require(roccCSRs.flatten.map(_.id).toSet.size == roccCSRs.flatten.size,
    "LazyRoCC instantiations require overlapping CSRs")
  roccs.map(_.atlNode).foreach { atl => tlMasterXbar.node :=* atl }
  roccs.map(_.tlNode).foreach { tl => tlOtherMastersNode :=* tl }
  roccs.map(_.stlNode).foreach { stl => stl :*= tlSlaveXbar.node }

  nPTWPorts += roccs.map(_.nPTWPorts).sum
  nDCachePorts += roccs.size
}

trait HasLazyRoCCModule extends CanHavePTWModule
    with HasCoreParameters { this: RocketTileModuleImp =>

  val (respArb, cmdRouter) = if(outer.roccs.nonEmpty) {
    val respArb = Module(new RRArbiter(new RoCCResponse()(outer.p), outer.roccs.size))
    val cmdRouter = Module(new RoccCommandRouter(outer.roccs.map(_.opcodes))(outer.p))
    outer.roccs.zipWithIndex.foreach { case (rocc, i) =>
      rocc.module.io.ptw ++=: ptwPorts
      rocc.module.io.cmd <> cmdRouter.io.out(i)
      val dcIF = Module(new SimpleHellaCacheIF()(outer.p))
      dcIF.io.requestor <> rocc.module.io.mem
      dcachePorts += dcIF.io.cache
      respArb.io.in(i) <> Queue(rocc.module.io.resp)
    }
    (Some(respArb), Some(cmdRouter))
  } else {
    (None, None)
  }
  val roccCSRIOs = outer.roccs.map(_.module.io.csrs)
}

case class CIMConfig() {
  val rram_bank_size = 48
  // Reduced array sizes for RV32 compatibility and faster VCS compilation
  // Original: 1024x1024 = 1M registers (caused VCS to hang for 4+ hours)
  // Reduced: 64x64 = 4K registers (manageable for simulation)
  val rram_row_size = 64
  val rram_col_size = 64

  val sram_bank_size = 8
  val sram_row_size = 64
  val sram_col_size = 64

  val regfile_size = 256
}

class CIMCoprocessor(opcodes: OpcodeSet, val cimConfig: CIMConfig = CIMConfig())(implicit p: Parameters) extends LazyRoCC(opcodes, roccCSRs = Seq(CustomCSR(0x7c2, BigInt((1L << 32) - 1), Some(BigInt(0))))) {
  override lazy val module = new CIMCoprocessorModuleImp(this)
  // Set a unique module name for the CIM coprocessor
  override lazy val desiredName = "CIMCoprocessor"
  // Prevent this module from being inlined into the parent (RocketTile)
  // By default, LazyModules with only identity nodes are inlined
  override def shouldBeInlined: Boolean = false
}
class RRAMCell extends Bundle {
  val data = UInt(2.W)
}

class CIMCoprocessorModuleImp(outer: CIMCoprocessor)(implicit p: Parameters) extends LazyRoCCModuleImp(outer)
  with HasCoreParameters {
  // Set explicit module name to preserve as separate Verilog module
  override def desiredName: String = "CIMCoprocessorModule"

  // Access CIMConfig values from outer LazyModule
  val config = outer.cimConfig

  // consider one bank for now
  // Use dontTouch to prevent FIRRTL from optimizing away these arrays
  // even if their outputs are not directly connected to module outputs
  val rram = RegInit(VecInit.fill(config.rram_col_size, config.rram_row_size)(0.U(2.W).asTypeOf(new RRAMCell)))
  val sram = RegInit(VecInit.fill(config.sram_col_size, config.sram_row_size)(0.U(xLen.W)))
  val regfile = Mem(config.regfile_size, UInt(xLen.W))

  // Mark arrays as dontTouch to prevent DCE
  dontTouch(rram)
  dontTouch(sram)

  val cim_csr = io.csrs.head.value

  val rw_mask = cim_csr(2,0)

  // SRAM configs
  val sram_bank_sel = cim_csr(6,3)
  val sram_format = cim_csr(7)

  // RRAM configs
  val scale_part_2 = cim_csr(13,7)
  val accu_num = cim_csr(15,14)
  val rram_format = cim_csr(17,16)
  val rram_bank_sel = cim_csr(26,18)
  val rram_align_mode = cim_csr(27)

  val test_mode = cim_csr(28)

  val cmd = Queue(io.cmd)
  val cmd_inst = cmd.bits.inst.asTypeOf(UInt(32.W))

  val is_sram = cmd.bits.inst.opcode(6,2) === "b00010".U
  val is_rram = cmd.bits.inst.opcode(6,2) === "b01010".U
  val is_functions = cmd.bits.inst.opcode(6,2) === "b10110".U

  val data_addr = cmd_inst(26,17)
  val rram_wl_addr = cmd_inst(16,7)
  val rram_bl_addr = cmd_inst(23,17)
  val rram_data_addr = cmd_inst(26,17)
  val rram_funct = cmd_inst(31,30)
  val rram_ymux = cmd_inst(29,27)

  val rram_mode = cmd_inst(26)
  val rram_cell_type = cmd_inst(25,24)

  // State tracking for RRAM write operations
  val rram_write_pending = RegInit(false.B)
  val rram_write_wl_addr = Reg(UInt(10.W))
  val rram_write_ymux = Reg(UInt(3.W))

  // Decode operations
  val doRRAMRead  = is_rram && rram_funct === 0.U && rram_mode === 0.U
  val doRRAMWrite = is_rram && rram_funct === 0.U && rram_mode === 1.U

  // Memory response handling for RRAM write
  // Capture the memory response data - use dontTouch to prevent DCE
  val mem_resp_data = dontTouch(WireDefault(io.mem.resp.bits.data))

  when (io.mem.resp.valid && rram_write_pending) {
    // Write response data to 8 consecutive RRAM locations
    for (i <- 0 until 8) {
      // Write only the last 16 bits to 16 bits of RRAM cell
      val cell_data = mem_resp_data(i*2+1, i*2)
      val col_offset = (i * 8).U(10.W)
      rram(rram_write_wl_addr(5,0))((rram_write_ymux +& col_offset)(5,0)).data := cell_data
    }
    rram_write_pending := false.B
  }

  // Control logic for memory requests
  when (io.mem.req.fire && doRRAMWrite) {
    rram_write_pending := true.B
    rram_write_wl_addr := rram_wl_addr
    rram_write_ymux := rram_ymux
  }

  // RRAM Read: Concatenate 8 consecutive RRAM cells into 16-bit value (2 bits per cell)
  val rram_read_data_16b = Wire(UInt(16.W))
  val rram_cells = Wire(Vec(8, UInt(2.W)))
  for (i <- 0 until 8) {
    // Read 2-bit data from each RRAM cell
    val col_offset = (i * 8).U(10.W)
    rram_cells(i) := rram(rram_wl_addr(5,0))((rram_ymux +& col_offset)(5,0)).data
  }
  // Concatenate 8 cells (2 bits each) into 16-bit value
  rram_read_data_16b := Cat(rram_cells(7), rram_cells(6), rram_cells(5), rram_cells(4),
                            rram_cells(3), rram_cells(2), rram_cells(1), rram_cells(0))

  // Zero-extend to xLen bits (16 bits in LSB, rest padded with zeros)
  val rram_read_data = dontTouch(Cat(0.U((xLen - 16).W), rram_read_data_16b))

  when (cmd.fire && doRRAMRead) {
    regfile(data_addr) := rram_read_data
  }

  // Add a read from regfile to make it observable (prevents DCE)
  // This creates a data path from regfile that FIRRTL can see
  val regfile_read_data = dontTouch(regfile(data_addr))

  // Stall conditions
  val stallRRAMWrite = doRRAMWrite && !io.mem.req.ready
  val stallResp = cmd.bits.inst.xd && !io.resp.ready

  cmd.ready := !rram_write_pending && !stallRRAMWrite && !stallResp

  // Response data multiplexer
  // Include regfile_read_data to make the regfile observable
  val resp_data = MuxCase(0.U, Seq(
    test_mode    -> cim_csr,
    doRRAMRead   -> rram_read_data,
    // When reading from CIM internal register, return regfile data
    (is_rram && rram_funct === 1.U) -> regfile_read_data
  ))

  // Mark response data as dontTouch to prevent DCE
  dontTouch(resp_data)

  // PROC RESPONSE INTERFACE
  //
  // IMPORTANT: The Rocket Core writes RoCC responses to the GPR register file
  // unconditionally when io.resp.valid is true, regardless of the wxd bit in
  // the decoded instruction. The wxd bit only controls scoreboard hazard checking,
  // NOT whether the response data is actually written to registers.
  //
  // Since CIM uses non-standard instruction encoding where bits[14:12] are part
  // of wl_addr (not xd/xs1/xs2), and CIM internal operations write to internal
  // CIM registers (not GPRs), we should NEVER send responses to avoid corrupting
  // GPRs. The only exception is test_mode which explicitly wants to return data.
  //
  // For normal CIM operations (RRAM read/write, IMC, NMC), the results stay
  // within the CIM coprocessor and are NOT returned to the CPU.
  val shouldRespond = test_mode  // Only respond in test mode, never for normal CIM ops
  io.resp.valid := cmd.valid && shouldRespond && !rram_write_pending && !stallRRAMWrite
  io.resp.bits.data := resp_data
  // Preserve rd field from instruction for correct scoreboard clearing
  // Core uses io.resp.bits.rd to determine which scoreboard bit to clear
  io.resp.bits.rd := cmd.bits.inst.rd

  io.busy := cmd.valid || rram_write_pending
  io.interrupt := false.B

  // ASSERTIONS: Catch architectural mismatches between CIM and Core expectations
  when (io.resp.fire) {
    assert(io.resp.bits.rd === cmd.bits.inst.rd,
      "CIM response rd must match instruction rd for correct scoreboard clearing")
    assert(test_mode,
      "CIM response should only be sent in test mode")
  }

  // Verify instruction encoding matches operation type to prevent Core/CIM mismatch
  // CIM does not write to GPR, so RRAM operations should have xd=0
  when (cmd.fire && is_rram) {
    assert(!cmd.bits.inst.xd,
      "CIM RRAM operations should have xd=0 (CIM does not write to GPR)")
  }

  // MEMORY REQUEST INTERFACE
  io.mem.req.valid := cmd.valid && doRRAMWrite && !rram_write_pending && !stallResp
  io.mem.req.bits.addr := data_addr // Might need to align to 8-byte boundary
  io.mem.req.bits.tag := 0.U
  io.mem.req.bits.cmd := M_XRD
  io.mem.req.bits.size := log2Ceil(8).U
  io.mem.req.bits.signed := false.B
  io.mem.req.bits.data := 0.U
  io.mem.req.bits.phys := false.B
  io.mem.req.bits.dprv := cmd.bits.status.dprv
  io.mem.req.bits.dv := cmd.bits.status.dv
  io.mem.req.bits.no_resp := false.B
}

class AccumulatorExample(opcodes: OpcodeSet, val n: Int = 4)(implicit p: Parameters) extends LazyRoCC(opcodes) {
  override lazy val module = new AccumulatorExampleModuleImp(this)
}

class AccumulatorExampleModuleImp(outer: AccumulatorExample)(implicit p: Parameters) extends LazyRoCCModuleImp(outer)
    with HasCoreParameters {
  val regfile = Mem(outer.n, UInt(xLen.W))
  val busy = RegInit(VecInit(Seq.fill(outer.n){false.B}))

  val cmd = Queue(io.cmd)
  val funct = cmd.bits.inst.funct
  val addr = cmd.bits.rs2(log2Up(outer.n)-1,0)
  val doWrite = funct === 0.U
  val doRead = funct === 1.U
  val doLoad = funct === 2.U
  val doAccum = funct === 3.U
  val memRespTag = io.mem.resp.bits.tag(log2Up(outer.n)-1,0)

  // datapath
  val addend = cmd.bits.rs1
  val accum = regfile(addr)
  val wdata = Mux(doWrite, addend, accum + addend)

  when (cmd.fire && (doWrite || doAccum)) {
    regfile(addr) := wdata
  }

  when (io.mem.resp.valid) {
    regfile(memRespTag) := io.mem.resp.bits.data
    busy(memRespTag) := false.B
  }

  // control
  when (io.mem.req.fire) {
    busy(addr) := true.B
  }

  val doResp = cmd.bits.inst.xd
  val stallReg = busy(addr)
  val stallLoad = doLoad && !io.mem.req.ready
  val stallResp = doResp && !io.resp.ready

  cmd.ready := !stallReg && !stallLoad && !stallResp
    // command resolved if no stalls AND not issuing a load that will need a request

  // PROC RESPONSE INTERFACE
  io.resp.valid := cmd.valid && doResp && !stallReg && !stallLoad
    // valid response if valid command, need a response, and no stalls
  io.resp.bits.rd := cmd.bits.inst.rd
    // Must respond with the appropriate tag or undefined behavior
  io.resp.bits.data := accum
    // Semantics is to always send out prior accumulator register value

  io.busy := cmd.valid || busy.reduce(_||_)
    // Be busy when have pending memory requests or committed possibility of pending requests
  io.interrupt := false.B
    // Set this true to trigger an interrupt on the processor (please refer to supervisor documentation)

  // MEMORY REQUEST INTERFACE
  io.mem.req.valid := cmd.valid && doLoad && !stallReg && !stallResp
  io.mem.req.bits.addr := addend
  io.mem.req.bits.tag := addr
  io.mem.req.bits.cmd := M_XRD // perform a load (M_XWR for stores)
  io.mem.req.bits.size := log2Ceil(8).U
  io.mem.req.bits.signed := false.B
  io.mem.req.bits.data := 0.U // we're not performing any stores...
  io.mem.req.bits.phys := false.B
  io.mem.req.bits.dprv := cmd.bits.status.dprv
  io.mem.req.bits.dv := cmd.bits.status.dv
  io.mem.req.bits.no_resp := false.B
}

class  TranslatorExample(opcodes: OpcodeSet)(implicit p: Parameters) extends LazyRoCC(opcodes, nPTWPorts = 1) {
  override lazy val module = new TranslatorExampleModuleImp(this)
}

class TranslatorExampleModuleImp(outer: TranslatorExample)(implicit p: Parameters) extends LazyRoCCModuleImp(outer)
    with HasCoreParameters {
  val req_addr = Reg(UInt(coreMaxAddrBits.W))
  val req_rd = Reg(chiselTypeOf(io.resp.bits.rd))
  val req_offset = req_addr(pgIdxBits - 1, 0)
  val req_vpn = req_addr(coreMaxAddrBits - 1, pgIdxBits)
  val pte = Reg(new PTE)

  val s_idle :: s_ptw_req :: s_ptw_resp :: s_resp :: Nil = Enum(4)
  val state = RegInit(s_idle)

  io.cmd.ready := (state === s_idle)

  when (io.cmd.fire) {
    req_rd := io.cmd.bits.inst.rd
    req_addr := io.cmd.bits.rs1
    state := s_ptw_req
  }

  private val ptw = io.ptw(0)

  when (ptw.req.fire) { state := s_ptw_resp }

  when (state === s_ptw_resp && ptw.resp.valid) {
    pte := ptw.resp.bits.pte
    state := s_resp
  }

  when (io.resp.fire) { state := s_idle }

  ptw.req.valid := (state === s_ptw_req)
  ptw.req.bits.valid := true.B
  ptw.req.bits.bits.addr := req_vpn

  io.resp.valid := (state === s_resp)
  io.resp.bits.rd := req_rd
  io.resp.bits.data := Mux(pte.leaf(), Cat(pte.ppn, req_offset), -1.S(xLen.W).asUInt)

  io.busy := (state =/= s_idle)
  io.interrupt := false.B
  io.mem.req.valid := false.B
}

class  CharacterCountExample(opcodes: OpcodeSet)(implicit p: Parameters) extends LazyRoCC(opcodes) {
  override lazy val module = new CharacterCountExampleModuleImp(this)
  override val atlNode = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("CharacterCountRoCC")))))
}

class CharacterCountExampleModuleImp(outer: CharacterCountExample)(implicit p: Parameters) extends LazyRoCCModuleImp(outer)
  with HasCoreParameters
  with HasL1CacheParameters {
  val cacheParams = tileParams.dcache.get

  private val blockOffset = blockOffBits
  private val beatOffset = log2Up(cacheDataBits/8)

  val needle = Reg(UInt(8.W))
  val addr = Reg(UInt(coreMaxAddrBits.W))
  val count = Reg(UInt(xLen.W))
  val resp_rd = Reg(chiselTypeOf(io.resp.bits.rd))

  val addr_block = addr(coreMaxAddrBits - 1, blockOffset)
  val offset = addr(blockOffset - 1, 0)
  val next_addr = (addr_block + 1.U) << blockOffset.U

  val s_idle :: s_acq :: s_gnt :: s_check :: s_resp :: Nil = Enum(5)
  val state = RegInit(s_idle)

  val (tl_out, edgesOut) = outer.atlNode.out(0)
  val gnt = tl_out.d.bits
  val recv_data = Reg(UInt(cacheDataBits.W))
  val recv_beat = RegInit(0.U(log2Up(cacheDataBeats+1).W))

  val data_bytes = VecInit(Seq.tabulate(cacheDataBits/8) { i => recv_data(8 * (i + 1) - 1, 8 * i) })
  val zero_match = data_bytes.map(_ === 0.U)
  val needle_match = data_bytes.map(_ === needle)
  val first_zero = PriorityEncoder(zero_match)

  val chars_found = PopCount(needle_match.zipWithIndex.map {
    case (matches, i) =>
      val idx = Cat(recv_beat - 1.U, i.U(beatOffset.W))
      matches && idx >= offset && i.U <= first_zero
  })
  val zero_found = zero_match.reduce(_ || _)
  val finished = Reg(Bool())

  io.cmd.ready := (state === s_idle)
  io.resp.valid := (state === s_resp)
  io.resp.bits.rd := resp_rd
  io.resp.bits.data := count
  tl_out.a.valid := (state === s_acq)
  tl_out.a.bits := edgesOut.Get(
                       fromSource = 0.U,
                       toAddress = addr_block << blockOffset,
                       lgSize = lgCacheBlockBytes.U)._2
  tl_out.d.ready := (state === s_gnt)

  when (io.cmd.fire) {
    addr := io.cmd.bits.rs1
    needle := io.cmd.bits.rs2
    resp_rd := io.cmd.bits.inst.rd
    count := 0.U
    finished := false.B
    state := s_acq
  }

  when (tl_out.a.fire) { state := s_gnt }

  when (tl_out.d.fire) {
    recv_beat := recv_beat + 1.U
    recv_data := gnt.data
    state := s_check
  }

  when (state === s_check) {
    when (!finished) {
      count := count + chars_found
    }
    when (zero_found) { finished := true.B }
    when (recv_beat === cacheDataBeats.U) {
      addr := next_addr
      state := Mux(zero_found || finished, s_resp, s_acq)
      recv_beat := 0.U
    } .otherwise {
      state := s_gnt
    }
  }

  when (io.resp.fire) { state := s_idle }

  io.busy := (state =/= s_idle)
  io.interrupt := false.B
  io.mem.req.valid := false.B
  // Tie off unused channels
  tl_out.b.ready := true.B
  tl_out.c.valid := false.B
  tl_out.e.valid := false.B
}

class BlackBoxExample(opcodes: OpcodeSet, blackBoxFile: String)(implicit p: Parameters)
    extends LazyRoCC(opcodes) {
  override lazy val module = new BlackBoxExampleModuleImp(this, blackBoxFile)
}

class BlackBoxExampleModuleImp(outer: BlackBoxExample, blackBoxFile: String)(implicit p: Parameters)
    extends LazyRoCCModuleImp(outer)
    with RequireSyncReset
    with HasCoreParameters {

  val blackbox = {
    val roccIo = io
    Module(
      new BlackBox( Map( "xLen" -> IntParam(xLen),
                         "PRV_SZ" -> IntParam(PRV.SZ),
                         "coreMaxAddrBits" -> IntParam(coreMaxAddrBits),
                         "dcacheReqTagBits" -> IntParam(roccIo.mem.req.bits.tag.getWidth),
                         "M_SZ" -> IntParam(M_SZ),
                         "mem_req_bits_size_width" -> IntParam(roccIo.mem.req.bits.size.getWidth),
                         "coreDataBits" -> IntParam(coreDataBits),
                         "coreDataBytes" -> IntParam(coreDataBytes),
                         "paddrBits" -> IntParam(paddrBits),
                         "vaddrBitsExtended" -> IntParam(vaddrBitsExtended),
                         "FPConstants_RM_SZ" -> IntParam(FPConstants.RM_SZ),
                         "fLen" -> IntParam(fLen),
                         "FPConstants_FLAGS_SZ" -> IntParam(FPConstants.FLAGS_SZ)
                   ) ) with HasBlackBoxResource {
        val io = IO( new Bundle {
                      val clock = Input(Clock())
                      val reset = Input(Reset())
                      val rocc = chiselTypeOf(roccIo)
                    })
        override def desiredName: String = blackBoxFile
        addResource(s"/vsrc/$blackBoxFile.v")
      }
    )
  }

  blackbox.io.clock := clock
  blackbox.io.reset := reset
  blackbox.io.rocc.cmd <> io.cmd
  io.resp <> blackbox.io.rocc.resp
  io.mem <> blackbox.io.rocc.mem
  io.busy := blackbox.io.rocc.busy
  io.interrupt := blackbox.io.rocc.interrupt
  blackbox.io.rocc.exception := io.exception
  io.ptw <> blackbox.io.rocc.ptw
  io.fpu_req <> blackbox.io.rocc.fpu_req
  blackbox.io.rocc.fpu_resp <> io.fpu_resp

}

class OpcodeSet(val opcodes: Seq[UInt]) {
  def |(set: OpcodeSet) =
    new OpcodeSet(this.opcodes ++ set.opcodes)

  def matches(oc: UInt) = opcodes.map(_ === oc).reduce(_ || _)
}

object OpcodeSet {
  def custom0 = new OpcodeSet(Seq("b0001011".U))
  def custom1 = new OpcodeSet(Seq("b0101011".U))
  def custom2 = new OpcodeSet(Seq("b1011011".U))
  def custom3 = new OpcodeSet(Seq("b1111011".U))
  def all = custom0 | custom1 | custom2 | custom3
}

class RoccCommandRouter(opcodes: Seq[OpcodeSet])(implicit p: Parameters)
    extends CoreModule()(p) {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new RoCCCommand))
    val out = Vec(opcodes.size, Decoupled(new RoCCCommand))
    val busy = Output(Bool())
  })

  val cmd = Queue(io.in)
  val cmdReadys = io.out.zip(opcodes).map { case (out, opcode) =>
    val me = opcode.matches(cmd.bits.inst.opcode)
    out.valid := cmd.valid && me
    out.bits := cmd.bits
    out.ready && me
  }
  cmd.ready := cmdReadys.reduce(_ || _)
  io.busy := cmd.valid

  assert(PopCount(cmdReadys) <= 1.U,
    "Custom opcode matched for more than one accelerator")
}
