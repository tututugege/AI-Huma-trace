#pragma once
#include "IO.h"
#include "config.h"
#include <cstring>

class BackTop;

// One register domain of the renamer: the speculative and architectural RAT and the free
// list (a ring: the speculative head, the commit head, the tail). Integer: x0..x31,
// tags 0..PRF_NUM-1. FP: f0..f31, tags FP_TAG_BASE + 0..FPRF_NUM-1.
template <int NA, int NP> struct RenDomain {
  reg<PRF_IDX_WIDTH> arch[NA], spec[NA];
  reg<PRF_IDX_WIDTH> free_list[NP];
  reg<PRF_IDX_WIDTH> head, head_commit, tail;

  static int dist(int from, int to) { return to >= from ? to - from : to - from + NP; }
  int free_count() const { return dist(head, tail); }
  // identity map of the architectural registers onto tags base + 0..NA-1, the other tags free
  void reset(int base) {
    for (int i = 0; i < NA; i++) arch[i] = spec[i] = base + i;
    for (int i = NA; i < NP; i++) free_list[i - NA] = base + i;
    head = head_commit = 0;
    tail = NP - NA;
  }
  void take() { Assert(head != tail && "Ren: allocate when the free list is empty"); head = (head + 1) % NP; }
  void reclaim(int old) { free_list[tail] = old; tail = (tail + 1) % NP; }   // an old destination back to the free list
  void commit_alloc() { Assert(head_commit != head && "Ren: commit reclaim when no pending spec allocation"); head_commit = (head_commit + 1) % NP; }
  void restore_arch() { std::memcpy(spec, arch, sizeof(spec)); head = head_commit; }   // a flush
};

// Per-bank INT free list with explicit wrap bit (supports 0..NP_B free entries unambiguously).
template <int NP_B> struct RenBankFl {
  static_assert(is_power_of_two_u64(NP_B), "RenBankFl size must be a power of two");
  static constexpr int kMask = NP_B - 1;
  static constexpr int kModMask = 2 * NP_B - 1;
  reg<PRF_IDX_WIDTH> free_list[NP_B] = {};
  int head = 0, head_commit = 0, tail = 0;

  static int dist(int from, int to) { return (to - from) & kModMask; }
  int free_count() const { return dist(head, tail); }
  void reset(int bank, int na, int np) {
    int n = 0;
    for (int p = na; p < np; p++) {
      if ((p & (PRF_BANK_NUM - 1)) == bank) free_list[n++] = p;
    }
    head = head_commit = 0;
    tail = n;
  }
  void take() { Assert(head != tail && "RenBankFl: allocate when empty"); head = (head + 1) & kModMask; }
  void reclaim(int old) {
    Assert(dist(head_commit, tail) < NP_B && "RenBankFl: reclaim overflow");
    free_list[tail & kMask] = old;
    tail = (tail + 1) & kModMask;
  }
  void commit_alloc() { Assert(head_commit != head && "RenBankFl: commit_alloc when empty"); head_commit = (head_commit + 1) & kModMask; }
  void restore_arch() { head = head_commit; }
};

// Rename. Contract (checked by scripts/comb/comb_graph.py against the code): the signals each phase reads (in) and writes
// (out), and the outputs only this module drives.
//   CONTRACT comb_rename  in: in.prf2ren  out: out.ren2dis out.ren2prf out.ren2rob
//   CONTRACT comb_fire  in: in.dec_bcast in.dis2ren in.rob_bcast  out: out.ren2dec
class Ren {
public:
  struct RenLogEntry {
    reg<1> dest_en = 0;
    reg<1> dest_fp = 0;
    reg<AREG_IDX_WIDTH> dest_areg = 0;
    reg<PRF_IDX_WIDTH> dest_preg = 0;
    reg<PRF_IDX_WIDTH> old_dest_preg = 0;
    reg<1> me_elim = 0;
  };
  struct RenCkptEntry {
    bool valid = false;
    int rob_idx = 0;
    reg<PRF_IDX_WIDTH> x_spec[ARF_NUM] = {};
    reg<PRF_IDX_WIDTH> f_spec[FP_ARF_NUM] = {};
    reg<PRF_IDX_WIDTH> x_head = 0;
    reg<PRF_IDX_WIDTH> f_head = 0;
    int x_b_head[PRF_BANK_NUM] = {};
  };

  void comb_rename();  // allocate the destination registers and rename the group of q.inst_r -> ren2dis
  void comb_fire();    // dispatch handshake -> ren2dec
  Ren(SimContext *ctx) { this->ctx = ctx; }
  SimContext *ctx;
  // Outputs: the signals this module drives (it alone).
  struct Out {
    RenDisIO ren2dis;
    RenDecIO ren2dec;
    RenPrfIO ren2prf;
    RenRobIO ren2rob;
  } out;
  // Inputs: the signals this module reads (const: it cannot write them), bound by BackTop::init.
  struct In {
    const DecRenIO *dec2ren = nullptr;
    const DecBroadcastIO *dec_bcast = nullptr;
    const DisRenIO *dis2ren = nullptr;
    const PrfRenIO *prf2ren = nullptr;
    const RobBroadcastIO *rob_bcast = nullptr;
    const RobCommitIO *rob_commit = nullptr;   // (seq: the committed destinations)
  } in;

  void init();
  void seq();

  // Registers: read by the comb phases, updated only by seq (from the registers and this cycle's wires).
  using IntDomain = RenDomain<ARF_NUM, PRF_NUM>;
  using FpDomain = RenDomain<FP_ARF_NUM, FPRF_NUM>;
  struct Regs {
    Uop s1_inst[DECODE_WIDTH];  // Stage 1 pre-rename register (IDU -> S1 -> S2)
    reg<1> s1_valid[DECODE_WIDTH];
    Uop inst_r[DECODE_WIDTH];   // Stage 2 group waiting for dispatch
    reg<1> inst_valid[DECODE_WIDTH];
    IntDomain x;
    FpDomain f;
    RenBankFl<PRF_NUM / PRF_BANK_NUM> xb[PRF_BANK_NUM];
    uint8_t rr_all = 0, rr_alu = 0, rr_ld = 0;
    int arch_cnt[PRF_NUM];      // move elimination: number of x.arch entries that name each integer tag (freed at 0)
    reg<1> cnt_pipe_valid[COMMIT_WIDTH];            // 1-cycle pipelined commit -> ren_arch_cnt (cuts u_rob -> u_ren/u_cnt)
    reg<PRF_IDX_WIDTH> cnt_pipe_dest[COMMIT_WIDTH];
    reg<PRF_IDX_WIDTH> cnt_pipe_old[COMMIT_WIDTH];
    reg<1> reclaim_q_valid[COMMIT_WIDTH];           // 1-cycle pipelined INT free-list reclaim (after ren_arch_cnt)
    reg<PRF_IDX_WIDTH> reclaim_q_preg[COMMIT_WIDTH];
    reg<1> fp_reclaim_q_valid[COMMIT_WIDTH];        // W4-8A: 1-cycle pipelined FP free-list reclaim (cuts rob_commit -> u_fp/u_fl)
    reg<PRF_IDX_WIDTH> fp_reclaim_q_preg[COMMIT_WIDTH];
    // Sparse checkpoint + local ROB-indexed rename log + 8-wide forward walk
    RenLogEntry ren_log[ROB_NUM];
    int ren_rob_head = 0;
    int ren_rob_tail = 0;
    int ren_log_used = 0;
    RenCkptEntry ckpt[REN_CKPT_NUM];
    int ckpt_head = 0;
    int ckpt_tail = 0;
    int ckpt_count = 0;
    bool walk_active = false;
    int walk_ptr = 0;
    int walk_rem = 0;
    bool hi_replay_1 = false;  // S6a: serialize 1 uop into empty backend after Hi-pool overflow flush_self (zero livelock)
  };

private:
  Regs q_;
  // wires of this cycle (comb_rename / comb_fire -> seq)
  wire<PRF_IDX_WIDTH> alloc_reg_[DECODE_WIDTH];   // the destination tag taken from the free list (0: none)
  bool elim_[DECODE_WIDTH];                       // move elimination: renamed away, takes no free tag
  bool fire_[DECODE_WIDTH];                       // the slot went to dispatch
  bool s2_ready_ = false;                         // Stage 2 ready to accept next group from Stage 1
};
