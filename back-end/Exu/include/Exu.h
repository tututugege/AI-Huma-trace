#pragma once
#include "IO.h"
#include "ExuTypes.h"
#include "Fu.h"
#include "config.h"
#include "FTQ.h"
#include <vector>
#include <utility>

// One functional unit: static description + its state. A unit holds at most one issued uop in its input slot (valid from the
// cycle after issue until the unit takes it); PIPE units a ring of in-flight uops, ITER units one busy-until uop.
struct FuUnit {
  FuKind kind = FuKind::ALU;
  FuMode mode = FuMode::SINGLE;
  int port = -1;
  uint64_t support_mask = 0;
  int lsu_agu_port = -1;
  int lsu_sdu_port = -1;
  int depth = 0;  // PIPE: latency == capacity

  struct PipeEntry {
    ExuInst uop;
    int64_t done_cycle = 0;
  };
  std::vector<PipeEntry> ring;  // PIPE
  int head = 0, count = 0;
  bool busy = false;  // ITER
  int64_t done = 0;
  ExuInst cur{};
  ExuInst out{};  // SINGLE: result of this cycle

  bool idle() const { return mode == FuMode::SINGLE ? true : mode == FuMode::PIPE ? count == 0 : !busy; }
  PipeEntry &front() { return ring[head]; }
  void pop_front() { head = head + 1 == depth ? 0 : head + 1; count--; }
  void push_back(const PipeEntry &e) {
    int i = head + count;
    if (i >= depth) i -= depth;
    ring[i] = e;
    count++;
  }
};

// Execution units. Contract (checked by scripts/comb/comb_graph.py against the code): the signals each phase reads (in)
// and writes (out), and the outputs only this module drives.
//   CONTRACT comb_hi_state  in: in.dec_bcast  out: out.prf2ren out.prf2rob
//   CONTRACT comb_exec  in: in.dec_bcast in.rob_bcast  out: out.exe2iss out.exe2lsu out.exu2id out.exu2rob out.prf_awake
class Exu {
public:
  void comb_hi_state();  // S6a: pure-FF shared Hi pool free count -> Ren & WB overflow -> ROB flush_self
  void comb_exec();      // late load wakeup, the FUs, the port readiness for issue
  Exu(SimContext *ctx);

  SimContext *ctx;

  void init();
  void seq();           // the write-back register; the FU state is updated in place (each phase runs once per cycle, in order)
  // Pure-FF snapshot of scheduled FPU/I2F FP writes (and optional FP2 F2I INT writes) completing at next_cyc and next_cyc+1
  void compute_fpu_wb_due(int64_t next_cyc, uint8_t bank_now[FPRF_WR_BANK_NUM],
                          uint8_t bank_next[FPRF_WR_BANK_NUM],
                          uint8_t f2i_now[PRF_BANK_NUM] = nullptr,
                          uint8_t f2i_next[PRF_BANK_NUM] = nullptr) const;

  // Outputs: the signals this module drives (it alone).
  struct Out {
    ExeIssIO exe2iss;
    ExeLsuIO exe2lsu;
    ExuIdIO exu2id;
    ExuRobIO exu2rob;
    PrfAwakeIO prf_awake;
    PrfRenIO prf2ren;
    PrfRobIO prf2rob;
  } out;
  // Inputs: the signals this module reads (const: it cannot write them), bound by BackTop::init.
  struct In {
    const DecBroadcastIO *dec_bcast = nullptr;
    const IssPrfIO *iss2prf = nullptr;
    const LsuAwakeIO *lsu_awake = nullptr;  // used only in seq() to cancel unverified L1-spec ops in rr_q
    const LsuExeIO *lsu2exe = nullptr;
    const RenPrfIO *ren2prf = nullptr;      // used only in seq() to reclaim committed old_dest_preg Hi slots
    const RobBroadcastIO *rob_bcast = nullptr;
  } in;

  const class FtqIbuf *ftq = nullptr;
  const class Rob *rob = nullptr;

private:
  // phases of one cycle, run in the order of the methods above
  void load_wake();
  void exec();
  void ready();
  void begin_cycle();   // called by load_wake(), the first phase of the cycle
  // The write-back register for loads that the LSU did not wake early: wakes consumers one cycle later (load_wake -> prf_awake).
  struct LoadWake {
    wire<1> valid = false;
    wire<PRF_IDX_WIDTH> preg = 0;
    wire<ROB_IDX_WIDTH> rob_idx = 0;
    wire<1> rob_flag = 0;
  };
  // 1-cycle pipeline register for LSU -> ROB completions (cuts LSU -> exu_ctrl_wb_rob -> ROB/trap_val_q)
  struct LsuRobReg {
    bool valid = false;
    Uop uop{};
  };
  // Registered INT write-back pipeline stage (matches RTL prf_wb_pipe INT_WL = ALU_NUM + LSU_LOAD_WB_WIDTH + 1 lanes)
  static constexpr int INT_WB_LANES = ALU_NUM + LSU_LOAD_WB_WIDTH + 1;
  // Registered FP write-back pipeline stage (5 FPU/I2F ports + 4 LSU LD ports)
  static constexpr int FP_EXU_WB_LANES = 5;  // INT port 2, INT port 3, FP ports 13, 14, 15
  static constexpr int FP_WB_LANES = FP_EXU_WB_LANES + LSU_LOAD_WB_WIDTH;
  struct WbPipeEntry {
    bool wen = false;
    uint16_t preg = 0;
    bool is_wide = false;
    uint16_t rob_idx = 0;
    bool rob_flag = false;
    uint64_t val = 0;
  };
  // registers: q_ (read in comb through const Regs &q) and d (written by comb); seq: q_ = d. (The FU state in `units`
  // is still updated in place in comb: not yet under the contract.)
  struct Regs {
    LoadWake lwake_r[LSU_LOAD_WB_WIDTH] = {};
    LsuRobReg lsu_ld_rob_q[LSU_LOAD_WB_WIDTH] = {};
    LsuRobReg lsu_sta_rob_q[LSU_STA_COUNT] = {};
    LsuVioReq lsu_vio_rob_q[LSU_STA_COUNT] = {};
    WbPipeEntry wb_pipe_q[INT_WB_LANES] = {};    // [0..ALU-1]: ALU/BRU ports, [ALU..ALU+LD-1]: LSU LD, [ALU+LD]: FP_LAST
    WbPipeEntry wb_fp_pipe_q[FP_WB_LANES] = {};  // [0..4]: FPU/I2F ports, [5..5+LD-1]: LSU LD FP writes
    IssPrfIO rr_q{};  // ISS -> RR pipeline stage register
    // S6a: RV64+Sv39 bit-partitioned INT PRF (256x40b Lo + 4B x 20 Local + 12 Shared = 92x24b Hi pool)
    bool hi_meta_valid[PRF_NUM] = {};
    uint8_t hi_meta_idx[PRF_NUM] = {};  // 0..PRF_HI_LOCAL_NUM-1: local[preg&3], PRF_HI_LOCAL_NUM..31: shared
    bool loc_free[PRF_BANK_NUM][PRF_HI_LOCAL_NUM] = {};
    bool loc_spec[PRF_BANK_NUM][PRF_HI_LOCAL_NUM] = {};
    uint16_t loc_rob_idx[PRF_BANK_NUM][PRF_HI_LOCAL_NUM] = {};
    bool loc_rob_flag[PRF_BANK_NUM][PRF_HI_LOCAL_NUM] = {};
    bool sh_free[PRF_HI_SHARED_NUM] = {};
    bool sh_spec[PRF_HI_SHARED_NUM] = {};
    uint16_t sh_rob_idx[PRF_HI_SHARED_NUM] = {};
    bool sh_rob_flag[PRF_HI_SHARED_NUM] = {};
    int hi_free_cnt = PRF_HI_REACH_NUM;  // min_b(loc_free_cnt[b]) + sh_free_cnt (0..32)
    bool rob_flush_q = false;
    bool rob_flush_keep_head_q = false;
    uint16_t rob_flush_head_idx_q = 0;
    bool rob_flush_head_flag_q = false;
  };
  Regs q_;
  WbPipeEntry wb_exu_cur_[ALU_NUM + 1] = {};          // scratch populated in exec() for ALU ports 0..5 + FP_LAST, latched in seq()
  WbPipeEntry wb_fp_exu_cur_[FP_EXU_WB_LANES] = {};   // scratch populated in exec() for FP-writing EXU ports, latched in seq()
  WbPipeEntry fdiv_byp_cur_{};                        // scratch populated in exec() when FDIV completes this cycle (live bypass)
  std::vector<FuUnit> units;
  bool port_slot_valid[ISSUE_WIDTH] = {};
  ExuInst port_slot[ISSUE_WIDTH] = {};
  std::vector<int> port_fus[ISSUE_WIDTH];  // FU indices of each port, in write-back priority order
  uint64_t port_fu_mask[ISSUE_WIDTH] = {};
  uint64_t active_pipe_iter_mask_ = 0;     // bitmask of PIPE/ITER units currently holding >= 1 uop
  int div_fu_idx = -1;
};
