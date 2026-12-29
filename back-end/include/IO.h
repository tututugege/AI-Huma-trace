#pragma once

#include "InstructionBuffer.h"
#include "config.h"
#include "wire_types.h"
#include "util.h"
#include <bitset>
#include <cstdint>
#include <cstring>
#include <sys/types.h>

struct DecRenIO {

  Uop uop[DECODE_WIDTH] = {};
  wire<1> valid[DECODE_WIDTH] = {};
};

struct RenDecIO {

  wire<1> ready = {};
};

struct RenRobIO {

  wire<1> walking = {};
};

// IDU -> FtqIbuf consume handshake (only what FtqIbuf needs).
struct IduConsumeIO {
  wire<1> fire[DECODE_WIDTH] = {};
};

struct PreFrontIO {

  wire<1> fire[BACKEND_FETCH_WIDTH] = {};
  wire<1> ready = {};
};

struct FrontPreIO {

  wire<32> inst[BACKEND_FETCH_WIDTH] = {};
  wire<XLEN> pc[BACKEND_FETCH_WIDTH] = {};
  wire<1> is_rvc[BACKEND_FETCH_WIDTH] = {};   // the instruction is 16 bits (RVC=1)
  wire<1> valid[BACKEND_FETCH_WIDTH] = {};
  wire<1> predict_dir[BACKEND_FETCH_WIDTH] = {};

  wire<XLEN> predict_next_fetch_address[BACKEND_FETCH_WIDTH] = {};
  wire<1> page_fault_inst[BACKEND_FETCH_WIDTH] = {};
  wire<1> pf_inst_hi[BACKEND_FETCH_WIDTH] = {};
  wire<FTQ_IDX_WIDTH> ftq_idx = 0;
  // Unified FTQ-64 frontend write requests (unconditional per cycle, not held on ibuf stall)
  FtqFrontS0Req ftq_s0{};
  FtqFrontS2Req ftq_s2{};
  FtqFrontPdReq ftq_pd{};
};

// Circular ROB-pointer age comparison: returns true iff (a_flag, a_idx) is strictly younger than (b_flag, b_idx).
inline bool is_younger_rob(uint32_t a_idx, uint32_t a_flag, uint32_t b_idx, uint32_t b_flag) {
  return (a_flag == b_flag) ? (a_idx > b_idx) : (a_idx < b_idx);
}

struct DecBroadcastIO {

  wire<1> mispred;
  wire<ROB_IDX_WIDTH> redirect_rob_idx;
  wire<1> redirect_rob_flag;

  DecBroadcastIO() {
    mispred = {};
    redirect_rob_idx = {};
    redirect_rob_flag = {};
  }
};

// What an FTQ PC read returns (FtqIbuf::ftq_pc: a combinational read of the registered FTQ array)
struct FtqPc {
  wire<XLEN> pc = {};
  wire<1> is_rvc = {};
  wire<1> pred_taken = {};
  wire<XLEN> next_pc = {};
};

// Single-branch/cycle FTQ train_ptr drain output + single-block/cycle arch history/RAS update (EXP-109)
struct FtqTrainIO {
  // Single needing-train branch/cycle directly into BPU T0
  wire<1> valid = false;
  wire<XLEN> base_pc = 0;
  wire<1> is_rvc = false;
  wire<1> pred_dir = false;
  wire<1> actual_dir = false;
  uint8_t br_type = 0;
  wire<XLEN> target = 0;
  uint16_t blk_id = 0;
  // Single committed block/cycle architectural GHR & RAS update
  wire<1> arch_taken_valid = false;
  uint8_t arch_hsym = 0;
  uint8_t arch_ras_op = 0;
  wire<XLEN> arch_ras_val = 0;
};

struct PreIssueIO {
  InstructionBufferEntry entries[DECODE_WIDTH];

  PreIssueIO() {
    for (auto &e : entries) {
      e = {};
    }
  }
};

// Backward-compatible alias for existing modules.

struct RobCommitIO {

  struct RobCommitEntry {
    wire<1> valid = {};
    Uop uop = {};
  };

  RobCommitEntry commit_entry[COMMIT_WIDTH] = {};
};

struct RobDisIO {
  struct TmaMeta {
    wire<1> head_is_memory = {};
    wire<1> head_is_miss = {};
  } tma;

  wire<1> ready = {};
  wire<1> empty = {};
  wire<1> stall = {};
  wire<ROB_IDX_WIDTH> enq_idx = {};
  wire<1> rob_flag = {};
  int free_cnt = 0;  // free entries; enq_idx is the tail entry
};

struct DisRobIO {

  Uop uop[DECODE_WIDTH] = {};
  wire<1> valid[DECODE_WIDTH] = {};
  wire<1> dis_fire[DECODE_WIDTH] = {};
};

struct RenDisIO {

  Uop uop[DECODE_WIDTH] = {};
  wire<1> valid[DECODE_WIDTH] = {};
};

struct DisRenIO {

  wire<1> ready = {};
};

struct PrfAwakeIO {

  WakeInfo wake[LSU_LOAD_WB_WIDTH] = {};
};

// S6a: Bit-partitioned INT PRF <-> Rename / ROB interfaces
struct PrfRenIO {
  int hi_free_cnt = PRF_HI_REACH_NUM;  // pure-FF min_b(loc_free_cnt[b]) + sh_free_cnt (0..PRF_HI_REACH_NUM)
};

struct RenPrfIO {
  wire<1> reclaim_valid[COMMIT_WIDTH] = {};
  wire<PRF_IDX_WIDTH> reclaim_preg[COMMIT_WIDTH] = {};
};

// wake-up channels of the issue-queue bus: the ones of config.h (MAX_WAKEUP_PORTS) + the LSU channels (3 per load port: [p] L1 spec, [LD+p] L3, [2*LD+p] L2b STLF / L2a fallback, +2 V2 WBP [3*LD..3*LD+1])
constexpr int LSU_EARLY_WAKE_PORTS = 3 * LSU_LOAD_WB_WIDTH + 2;
constexpr int WAKE_CH_ALL = MAX_WAKEUP_PORTS + LSU_EARLY_WAKE_PORTS;

// Wake-ups driven by the LSU itself: [p] L1 spec, [LD + p] L3, [2*LD + p] L2b confirmed STLF / L2a fallback, [3*LD..3*LD+1] V2 WBP
struct LsuAwakeIO {
  WakeInfo wake[LSU_EARLY_WAKE_PORTS] = {};
  WakeInfo cancel[LSU_LOAD_WB_WIDTH] = {};
  uint8_t spec_l1_mask = 0;  // bit k in 0..LD-1: wake[k] is an L1 speculative wake requiring RR-stage cancel tracking
  int rq_active = 0;         // registered occupancy of physical ReplayQueue[LSU_RQ_SIZE]
};

struct DisIssIO {

  struct DisIssReq {
    wire<1> valid = {};
    Uop uop = {};
    uint8_t sub_iq = 0;  // IQ_MEM target sub-queue: 0 = LD0, 1 = LD1, 2 = STA
  };

  DisIssReq req[IQ_NUM][MAX_IQ_DISPATCH_WIDTH] = {};
};

struct IssDisIO {

  wire<IQ_READY_NUM_WIDTH> ready_num[IQ_NUM];
  wire<IQ_LD_READY_NUM_WIDTH> ready_num_ld0 = 0;
  wire<IQ_LD_READY_NUM_WIDTH> ready_num_ld1 = 0;
  wire<IQ_STA_READY_NUM_WIDTH> ready_num_sta = 0;

  IssDisIO() {
    for (auto &v : ready_num)
      v = 0;
  }
};

struct IssAwakeIO {

  WakeInfo wake[WAKE_CH_ALL] = {};
  WakeInfo cancel[ALU_NUM] = {};  // cancelled 1-cycle ALU destinations from L1-spec wakeup (grandchild cancel to Dispatch)
  // the same bus as a lookup: preg p is on it iff woke_at[p] == epoch (each drive of the bus starts a new epoch)
  uint64_t epoch = 1;
  uint64_t woke_at[TAG_NUM] = {};
  uint64_t woke_enq_at[TAG_NUM] = {};
  bool woken(uint32_t preg) const { return preg < TAG_NUM && woke_at[preg] == epoch; }
  bool woken_enq(uint32_t preg) const { return preg < TAG_NUM && woke_enq_at[preg] == epoch; }
};

struct RobBroadcastIO {

  wire<1> flush = {};
  wire<1> flush_now = {};   // the flush decided in this cycle, also when `flush` is delayed (CFG_FLUSH_REG): the qualifier of this cycle's commit
  wire<1> hi_ovf_flush = {}; // S6a: registered flush_self caused by PRF Hi-pool overflow (triggers 1-uop replay in Ren -> zero livelock)
  wire<1> mret = {};
  wire<1> sret = {};
  wire<1> ecall = {};
  wire<1> breakpoint = {};  // ebreak of the semihosting marker sequence: a breakpoint exception (cause 3)
  wire<1> exception = {};
  wire<1> fence = {};
  wire<1> fence_i = {};

  wire<1> page_fault_inst = {};
  wire<1> page_fault_load = {};
  wire<1> page_fault_store = {};
  wire<1> misalign_load = {};
  wire<1> misalign_store = {};
  wire<1> illegal_inst = {};
  wire<1> interrupt = {};
  wire<1> flush_self = {};  // LSU_RAWQ: head load violated RAW, flushes without committing and refetches from its own pc
  wire<XLEN> trap_val = {};
  wire<XLEN> pc = {};
  wire<1> is_rvc = {};   // the instruction at pc is 16 bits: the refetch after it starts at pc + 2

  wire<ROB_IDX_WIDTH> head_rob_idx = {};
  wire<1> head_valid = {};
  wire<ROB_IDX_WIDTH> head_incomplete_rob_idx = {};
  wire<1> head_incomplete_valid = {};
};

struct IssPrfIO {

  struct IssPrfEntry {
    wire<1> valid = {};
    Uop uop = {};
    uint8_t spec_mask = 0;  // 4-bit load-port mask of unverified L1-spec loads that woke this uop
    uint8_t src_byp = 0;    // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu, bit4: s3_lsu
    bool rf_park = false;   // true if uop may perform an INT or FP PRF bank read in RR (parked 1 cycle in IQ for RF cancel/replay)
  };

  IssPrfEntry iss_entry[ISSUE_WIDTH] = {};
};

struct ExeIssIO {

  wire<1> div_wb_in2 = 0;
  wire<1> div_wake_valid = 0;
  wire<PRF_IDX_WIDTH> div_wake_preg = 0;
  int inflight_loads = 0;       // LSU_RQ: registered loads currently in EXU RR + EX AGU slots
  uint32_t rf_cancel_mask = 0;  // bit p (0..ISSUE_WIDTH-1): RR-stage INT or FP PRF bank conflict cancelled port p
};

struct LsuVioReq {
  wire<1> valid = {};
  wire<ROB_IDX_WIDTH> rob_idx = {};
  wire<1> rob_flag = {};
};

struct PrfRobIO {
  LsuVioReq hi_ovf_vio{};  // oldest INT WB lane that overflowed the shared Hi pool (triggers ROB flush_self)
};

struct ExuRobIO {

  struct ExuRobEntry {
    wire<1> valid = {};
    Uop uop = {};
  };

  ExuRobEntry entry[ROB_WB_WIDTH] = {};
  LsuVioReq vio_req[LSU_STA_COUNT] = {};  // LSU_RAWQ: oldest RAW-violating load per STA check port
};

struct ExuIdIO {

  wire<1> mispred;
  wire<XLEN> redirect_pc;
  wire<ROB_IDX_WIDTH> redirect_rob_idx;
  wire<1> redirect_rob_flag;
  wire<FTQ_IDX_WIDTH>
      ftq_idx; // FTQ index of mispredicting branch, for tail recovery
  wire<4> ftq_off;  // BPA_REPAIR: slot of the mispredicting branch in its fetch block
  wire<3> br_type;  // BPA_REPAIR: its type (BR_* encoding of the BPU)
  wire<1> br_taken; // EXP-109: actual direction of the mispredicting branch (for FTQ in-place end_taken)

  ExuIdIO() {
    ftq_off = 0;
    br_type = 0;
    br_taken = false;
    mispred = {};
    redirect_pc = {};
    redirect_rob_idx = {};
    redirect_rob_flag = {};
    ftq_idx = 0;
  }
};


struct CsrInterruptInjectIO {
  wire<1> external_irq_pending_valid = {};
  wire<1> external_irq_pending = {};
  wire<1> supervisor_external_irq_pending_valid = {};
  wire<1> supervisor_external_irq_pending = {};
  wire<1> timer_irq_pending_valid = {};
  wire<1> timer_irq_pending = {};
  uint64_t mtime = 0;   // CLINT live mtime for Zicntr time CSR & Sstc stimecmp
};

struct CsrStatusIO {

  wire<XLEN> sstatus = {};
  wire<XLEN> mstatus = {};
  wire<XLEN> satp = {};
  wire<2> privilege = {};
  wire<1> menvcfg_stce = {};
  wire<11> mcounteren = {};
  wire<11> scounteren = {};
};

// What the commit does to the CSR file at the clock edge (Csr::seq): the interrupt is taken, a CSR instruction writes
// (from its uop and the value of its fact), an instruction set mstatus.FS to Dirty (a fact of the trace).
struct RobCsrIO {

  wire<1> interrupt_resp = {};
  wire<1> commit = {};       // a CSR instruction commits; it writes when `we`
  wire<1> we = {};
  wire<12> idx = {};
  wire<32> wcmd = {};
  wire<XLEN> wdata = {};
  wire<1> fs_dirty = {};
  uint8_t retire_cnt = 0;    // non-trapping instructions committed this cycle (0..COMMIT_WIDTH) for minstret
};

struct PtwWalkReq {
  wire<XLEN> vaddr = {};
  wire<XLEN> satp = {};
};

struct PtwWalkResp {
  wire<1> fault = {};
  wire<XLEN> vaddr = {};
  wire<XLEN> leaf_pte = {};   // the PTE (rv64: 8 bytes)
  wire<8> leaf_level = {}; // Sv32: 1 = L1 (megapage) leaf, 0 = L0 leaf; Sv39: 2 = 1 GiB, 1 = 2 MiB, 0 = 4 KiB
};

struct MemReqMeta {
  wire<ROB_IDX_WIDTH> rob_idx{};
};

struct MemRespMeta {
  wire<ROB_IDX_WIDTH> rob_idx{};
};

// The stores committed this cycle to a modeled device (CLINT timer / timecmp, interrupt controller, ...): the
// environment applies them at commit (the RTL testbench does the same, rtl/docs/modules/soc_top.md). One slot per
// commit slot; LSU drives it from the ROB's commit and its registered STQ.
struct CommitStore {
  bool valid = false;
  uint64_t paddr = 0;
  uint64_t data = 0;
  uint8_t func3 = 0;
};
struct CommitStoreIO {
  CommitStore slot[COMMIT_WIDTH] = {};
};

struct PeripheralReqIO {
  wire<1> is_mmio = {};
  wire<1> wen = {};
  wire<PA_BITS> mmio_addr = {};
  wire<32> mmio_wdata = {};
  wire<3> mmio_fun3 = {};
};
struct PeripheralRespIO {
  wire<1> is_mmio = {};
  wire<1> ready = {};
  wire<XLEN> mmio_rdata = {};
};
enum class ReplayType : wire<2> {
  HIT = 0,
  CONFLICT = 1,//mshr conflict, fill confilct
  MSHR_HIT = 2,
  MSHR_FULL = 3,
};

enum class StoreState : uint8_t {
  Empty,
  Allocated,
  WaitAddr,
  WaitData,
  WaitTlb,
  WaitTlbRetry,
  WaitDone,
  Ready,
  WaitCommit,
  Committed,
  WaitDcacheResp,
  WaitMmioResp,
  Replaying,
  PageFault,
  WaitFinish,
  Done
};
// STQ entry (here for StoreReq)
struct StqEntry {

  wire<1> data_valid = false;
  wire<XLEN> data = 0;
  wire<3>  func3 = 0;



  wire<XLEN> vaddr = 0;

  wire<1> paddr_valid = false;
  wire<PA_BITS> paddr = 0;
  wire<1> page_fault = false;
  
  wire<1> suppress_write = 0; // For MMIO: bits to suppress in the write (e.g., for LR/SC)

  wire<1> is_mmio = false;
  wire<1> sc_pass = false; // For SC: whether the store-conditional succeeded
  wire<PRF_IDX_WIDTH> dest_preg = 0; // SC returns 0/1 through STA writeback
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
  wire<1> stq_flag = 0;
};

struct LoadReq {
  wire<1> valid;
  wire<PA_BITS> addr;
  wire<32> req_id;
  wire<1> replay;
  wire<32> pc = 0;   // EXP-048: the load's PC (L1D prefetcher training, Berti)
  wire<XLEN> vaddr = 0;   // EXP-048: the load's virtual address (Berti & VIPT S1 indexing)
  wire<1> pa_known = true;    // Scheme A: 1 if addr is already known in C1 (P3 probe / AMO / replay pa_v); 0 = C2 DTLB supplies PA
  uint16_t utag = 0;          // Scheme A: 10-bit ASID-mixed linear-address micro-tag
  wire<1> utag_valid = false; // Scheme A: utag is valid for fast-path prediction & MSHR/fill install
  wire<1> utag_bypass = false;// Scheme A: bypass utag (P3 probe / AMO / utag_replayed_q anti-ping-pong)
};

struct StoreReq {
  wire<1> valid;
  wire<PA_BITS> addr;      // 64B-aligned cache line PA (PA[PA_BITS-1:6] << 6)
  wire<32> req_id;         // Micro-WCB slot index (0..LSU_WCB_ENTRIES-1)
  wire<1> replay;
  wire<2> vcolor = 0;      // VIPT VA[13:12] carried from Micro-WCB
  wire<8> wmask = 0;       // 8-bit 8B word-bank dirty mask (from 64-bit byte_mask)
  uint16_t utag = 0;       // Scheme A: 10-bit utag carried from Micro-WCB for store-miss MSHR fill
  wire<1> utag_valid = false;
  uint64_t dbg_bmask = 0;  // Shadow data-coherence verifier payload (VIPT_DATA_CHECK=1 only)
  const uint8_t *dbg_data = nullptr;
};


// load response
struct LoadResp {
  wire<1> valid;
  wire<32> req_id;
  wire<1> retry;
  wire<1> bank_conflict;
  wire<1> utag_misp = false; // Scheme A: PA hit in L1D but utag mispredicted -> set utag_replayed_q=1
  ReplayType replay;
};

// A1-v2: Cycle-3 pure-FF load verification response from dcache_s3_ld -> LSU (0.00 ns dtlb comb in C2!)
struct LoadS3Resp {
  wire<1> valid = false;
  wire<32> req_id = 0;
  wire<1> verify_fail = false;
  wire<1> wb_fwd = false;
  wire<1> tlb_cancel = false;
  wire<1> utag_misp = false;
  ReplayType replay = ReplayType::HIT;
};

// Scheme A: 1-cycle registered WriteBuffer / fr_word forwarding sideband (off 3c fast data path -> L_WBP)
struct WbFwdResp {
  wire<1> valid = false;
  wire<32> req_id = 0;
};

// Scheme A: Cycle-2 DTLB sideband from LSU to DCache/WB/MSHR (parallel with u_utag fast data track)
struct LsuDtlbS2IO {
  wire<1> tlb_ok[LSU_LDU_COUNT] = {};
  wire<PA_BITS> paddr[LSU_LDU_COUNT] = {};
  uint16_t eff_asid = 0;  // pure-FF effective Sv39 ASID (0 in bare/M-mode) -> dcache_pf same-page utag
};

// store response
struct StoreResp {
  wire<1> valid;
  wire<1> bank_conflict;
  ReplayType replay;
  wire<32>  req_id;
};

// request ports (loads and stores)
struct DCacheReqPorts {

  LoadReq load_ports[LSU_LDU_COUNT];
  StoreReq store_ports[DCACHE_STORE_PORTS];

  void clear() {
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      load_ports[i].valid = false;
      load_ports[i].replay = false;
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
      store_ports[i].valid = false;
      store_ports[i].replay = false;
      store_ports[i].wmask = 0;
      store_ports[i].dbg_bmask = 0;
    }
  }
};

// response ports
struct DCacheRespPorts {
  LoadResp load_resps[LSU_LDU_COUNT];
  StoreResp store_resps[DCACHE_STORE_PORTS];

  void clear() {
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      load_resps[i].valid = false;
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
      store_resps[i].valid = false;
    }
  }
};
struct LsuDcacheIO {
  DCacheReqPorts req_ports;
  wire<LSU_LDU_WIDTH+1> icache_req;

  LsuDcacheIO() { icache_req = LSU_LDU_COUNT; }
};

struct DcacheLsuIO {
  DCacheRespPorts resp_ports;
  LoadS3Resp s3_resps[LSU_LDU_COUNT];
  WbFwdResp wb_fwd[LSU_LDU_COUNT];
  wire<1> mshr_fill;
  wire<PA_BITS> mshr_fill_addr;
  // per load port: a hidden bank-conflict retry is latched in the DCache (registered bit). The LSU must leave the port idle,
  // otherwise a new request wins the port every cycle and the retry starves (LSU_PIPE_RBLK).
  wire<1> load_retry_busy[LSU_LDU_COUNT] = {};
  wire<1> store_retry_busy[DCACHE_STORE_PORTS] = {};  // same for the store ports
  // Dirty eviction snoop & WB occupancy exported to MemRouteBlock so parallel MASTER_PTW_R / ICache L2 reads
  // cannot return stale data if a normal fill evicts a dirty PTE / code line during a 4-color P3 scan.
  bool dirty_evict_valid = false;
  uint64_t dirty_evict_addr = 0;
  uint32_t wb_valid_mask = 0;
  uint64_t wb_line_addr[DCACHE_WB_ENTRIES] = {};

  // no response this cycle: the response valids and the stand-alone signals (mshr_fill, the retry-busy bits)
  void clear_valid() {
    resp_ports.clear();
    for (auto &s : s3_resps) s = {};
    for (auto &w : wb_fwd) w = {};
    mshr_fill = false;
    for (auto &b : load_retry_busy) b = false;
    for (auto &b : store_retry_busy) b = false;
    dirty_evict_valid = false;
    dirty_evict_addr = 0;
    wb_valid_mask = 0;
  }
};

struct LsuDisIO {

  wire<STQ_IDX_WIDTH> stq_tail;                     // allocation pointer
  wire<1> stq_tail_flag;                            // wrap bit of stq_tail
  wire<bit_width_for_count(STQ_SIZE + 1)> stq_free; // free entries
  wire<bit_width_for_count(LDQ_SIZE + 1)> ldq_free; // free LDQ entries
  wire<LDQ_IDX_WIDTH> ldq_alloc_idx[MAX_LDQ_DISPATCH_WIDTH];
  wire<1> ldq_alloc_valid[MAX_LDQ_DISPATCH_WIDTH];

  LsuDisIO() {
    stq_tail = 0;
    stq_tail_flag = 0;
    stq_free = 0;
    ldq_free = 0;
    for (auto &v : ldq_alloc_idx)
      v = 0;
    for (auto &v : ldq_alloc_valid)
      v = 0;
  }
};

struct LsuRobIO {
  struct TmaMeta {
    std::bitset<ROB_NUM> miss_mask;
  } tma;
  wire<1> committed_store_pending;
  wire<1> vio_pending;  // W10A: pure-FF mirror of |vio_req_q[*].valid (1c commit guard so flush_self latches first)

  LsuRobIO() {
    tma.miss_mask.reset();
    committed_store_pending = 0;
    vio_pending = 0;
  }
};

struct LsuExeIO {

  struct LsuExeRespEntry {
    wire<1> valid = {};
    bool from_l3 = false;   // true iff driven by lp_l3 direct writeback (not WBP/SC/AMO)
    Uop uop = {};
  };

  LsuExeRespEntry wb_req[LSU_LOAD_WB_WIDTH] = {};
  LsuExeRespEntry sta_wb_req[LSU_STA_COUNT] = {};
  LsuVioReq vio_req[LSU_STA_COUNT] = {};  // LSU_RAWQ: oldest RAW-violating load per STA check port
  bool l3_busy_fail[LSU_LOAD_WB_WIDTH] = {};       // diag: busy[p] && s3_fail on lp_l3
  uint16_t l3_fail_preg[LSU_LOAD_WB_WIDTH] = {};   // diag: dest_preg of failed lp_l3
};

// Dispatch -> LSU: the LSQ allocations of the fired loads and stores; the LSU reads the instruction's fields (ROB entry,
// STQ / LDQ entry, funct3, pc) from its pool entry `id`.
struct DisLsuIO {
  wire<1> alloc_req[MAX_STQ_DISPATCH_WIDTH] = {};
  uint16_t id[MAX_STQ_DISPATCH_WIDTH] = {};
  wire<1> amo_rmw = 0;   // lane-0 store allocation is a serialized AMO.RMW handled by post-STQ lp_amo
  wire<5> amo_op = 0;    // funct7[6:2] of the lane-0 AMO.RMW
  wire<1> ldq_alloc_req[MAX_LDQ_DISPATCH_WIDTH] = {};
  uint16_t ldq_id[MAX_LDQ_DISPATCH_WIDTH] = {};
};

struct ExeLsuIO {

  struct ExeLsuReqEntry {
    wire<1> valid = {};
    wire<1> raw = {};   // the AGU holds a uop this cycle, whether a flush / mispredict kills it or not (the replay port allocation looks at this)
    Uop uop = {};
  };

  ExeLsuReqEntry agu_req[LSU_AGU_COUNT] = {};
  ExeLsuReqEntry sdu_req[LSU_SDU_COUNT] = {};
};
