#pragma once
// Single-set unified 2-Ahead + S3 Late-Override block branch predictor (fe-2ahead + unified S3).
// Matches rtl/frontend/bpu/ cycle-for-cycle (rtl/docs/modules/bpu.md).
//
//   A0 / A1         2-Ahead read: S0 launches 2-way skewed 6-table Ahead ExBlockTage + 4-table Ahead ITT read
//                   keyed by itself (A0); raw result is registered (A1) for the block two S0 issues later.
//   S0 (0 bubble)   uFTB (256 = 64x4 FF) lookup with A1 directions/ITT; pushes spec hist/RAS.
//                   Simultaneously launches 1RW SRAM reads for u_ftb1 + Compact SC (8m) + BackTAGE 4t (8m) from pure FFs!
//   S1 (1 bubble)   Main FTB1 tag match + self0 capture; PURE FF latch of SC & BackTAGE SRAM Q (0 logic, ~0.45 ns).
//   S2 (2 bubbles)  (1) Untouched bpu_eval S2 final eval/override, FTQ write & u_rf_rec write.
//                   (2) Decoupled pure-FF parallel late eval: BackTAGE 4t (pol=2) -> SC (c2_pack8_blklht 5b static)
//                       -> LoopPredHw (64e 16x4 + ovl16 FF) -> latch r_s3_q (priority: L_hw > SC > BackTAGE > S2).
//   S3 (3 bubbles)  Pure-FF s3_patch: on rare flip, in-place FTQ patch at s2_ptr-1 + 1-cycle PD guard, O(1) history
//                   recovery, 0 cold-redirect stall, 0 ICache/InstFIFO rollback! Single-port u_rec[512] write from r_s3_q.
//   Train           1-branch/cycle commit queue; T0 pops u_rec -> T1 builds plans -> T2 writes ExTAGE/ITT/BackTAGE(WrBuf)
//                   + SC 2-bit filtered 1RW RMW commit queue (Predict-Always-Wins on idle S0 cycles).
#include "BPU.h"
#include "BpuFtb.h"
#include "fpr.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

struct FrontTopIn;
struct FrontReadData;
class SimContext;
class FtqIbuf;

namespace bpuf {

constexpr int MAIN_LAT = 2;              // S0 -> S1 -> S2 (main eval) -> S3 (pure-FF patch)
inline int cfg_pair() { return 1; }
constexpr int PQ = 64;                   // PTAB checkpoint records
constexpr int HR_BITS = BPU_HR_BITS;     // 1024-bit unified circular GHR ring (ExTAGE<=178, SC<=40, BackTAGE<=700)
constexpr uint32_t HR_MASK = HR_BITS - 1u;

struct HistRing {
  uint64_t bits[HR_BITS / 64] = {};
  uint32_t head = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  uint16_t sc_fh[SC_GEHL_N] = {};
  uint16_t bt_fh[BT_FH_K][BT_TN] = {};

  bool back(uint32_t k) const { const uint32_t p = (head - 1 - k) & HR_MASK; return (bits[p >> 6] >> (p & 63)) & 1; }
  void push(bool dir) {
    for (int i = 0; i < EX_TN; i++) {
      const uint32_t p = (head - uint32_t(EX_GHR_LEN[i])) & HR_MASK;
      const uint32_t ob = (bits[p >> 6] >> (p & 63)) & 1u;
      for (int k = 0; k < EX_FH_K; k++) {
        const uint32_t len = uint32_t(EX_FH_LEN[k]);
        uint32_t v = ex_fh[k][i];
        const uint32_t hi = (v >> (len - 1)) & 1u;
        v = ((v << 1) & ((1u << len) - 1u)) | (uint32_t(dir) ^ hi);
        v ^= ob << (uint32_t(EX_GHR_LEN[i]) % len);
        ex_fh[k][i] = static_cast<uint16_t>(v);
      }
    }
    for (int g = 0; g < SC_GEHL_N; g++) {
      const uint32_t p = (head - uint32_t(SC_GHR_LEN[g])) & HR_MASK;
      const uint32_t ob = (bits[p >> 6] >> (p & 63)) & 1u;
      const uint32_t len = uint32_t(SC_FH_LEN);
      uint32_t v = sc_fh[g];
      const uint32_t hi = (v >> (len - 1)) & 1u;
      v = ((v << 1) & ((1u << len) - 1u)) | (uint32_t(dir) ^ hi);
      v ^= ob << (uint32_t(SC_GHR_LEN[g]) % len);
      sc_fh[g] = static_cast<uint16_t>(v);
    }
    for (int i = 0; i < BT_TN; i++) {
      const uint32_t gl = uint32_t(BT_GHR_LEN[i]);
      const uint32_t p = (head - gl) & HR_MASK;
      const uint32_t ob = (bits[p >> 6] >> (p & 63)) & 1u;
      for (int k = 0; k < BT_FH_K; k++) {
        const uint32_t len = uint32_t(BT_FH_LEN[k]);
        uint32_t v = bt_fh[k][i];
        const uint32_t hi = (v >> (len - 1)) & 1u;
        v = ((v << 1) & ((1u << len) - 1u)) | (uint32_t(dir) ^ hi);
        v ^= ob << (gl % len);
        bt_fh[k][i] = static_cast<uint16_t>(v);
      }
    }
    const uint32_t p = head;
    bits[p >> 6] = (bits[p >> 6] & ~(1ull << (p & 63))) | (uint64_t(dir) << (p & 63));
    head = (head + 1) & HR_MASK;
  }
};

struct RasC {
  target_addr_t st[RAS_DEPTH] = {};
  uint8_t ptr = 0, cnt = 0;
  target_addr_t top() const { return st[ptr]; }
  void push(target_addr_t v) { ptr = (ptr + 1) % RAS_DEPTH; st[ptr] = v; if (cnt < RAS_DEPTH) cnt++; }
  void pop() { if (cnt > 0) { ptr = (ptr + RAS_DEPTH - 1) % RAS_DEPTH; cnt--; } }
};

constexpr int RASQ = 64;
struct RasQ {
  target_addr_t st[RASQ] = {};
  uint8_t nos[RASQ] = {};
  uint8_t tosr = 0, tosw = 0, cnt = 0;
  target_addr_t top() const { return st[tosr]; }
  void push(target_addr_t v) { st[tosw] = v; nos[tosw] = tosr; tosr = tosw; tosw = (tosw + 1) % RASQ; if (cnt < RAS_DEPTH) cnt++; }
  void pop() { if (cnt > 0) { tosr = nos[tosr]; cnt--; } }
  static RasQ from_commit(const RasC &a) {
    RasQ q;
    for (int k = int(a.cnt) - 1; k >= 0; k--) q.push(a.st[(a.ptr + RAS_DEPTH - k) % RAS_DEPTH]);
    return q;
  }
};

// Stored in u_rf_rec[256]: 337b (main) + 2b (head 8->10) + 52b (SC) + 128b (BackTAGE bt_fh) = 519b <= 4x140 = 560b!
struct Ckpt {
  pc_t base = 0;
  uint32_t head = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  uint16_t sc_fh[SC_GEHL_N] = {};         // sc_fh[0] exact 4b + sc_fh[1..2] 2x9b = 22b
  uint16_t bt_fh[BT_FH_K][BT_TN] = {};    // 4x(9+12+11) = 128b
  uint16_t cghr = 0;                      // 12b
  uint16_t bw_hist = 0;                   // 10b
  uint8_t imli = 0;                       // 8b
  uint8_t ras_tosr = 0, ras_tosw = 0, ras_cnt = 0;
  target_addr_t ras_top = 0;
  bool ah_v = false;
  pc_t ah_key_base = 0;
};

struct S0Guess {
  bool hit = false, taken = false;
  uint8_t slot = 0, type = 0;
  bool rvc = false, carried = false;
  pc_t next = 0;
  uint8_t nbits = 0, bits = 0;
  uint8_t ras_op = 0;
  target_addr_t ras_val = 0;
  uint8_t cghr_n = 0, cghr_bits = 0, sc_br_bwd = 0;
};

struct TrainPipeEnt {
  bool valid = false;
  FtbBlkRec rc{};
  FtbTrkBr br{};
  FtbBrqEnt q{};
};

struct MainOut {
  pc_t next = 0;
  uint8_t slot = 0, type = 0;
  bool taken = false;
  uint8_t nbits = 0, bits = 0, ras_op = 0;
  target_addr_t ras_val = 0;
  uint8_t cghr_n = 0, cghr_bits = 0, sc_br_bwd = 0;
  bool rvc = false, carried = false;
  bool dir[FW] = {};
};

struct Blk {
  bool valid = false, sq = false;
  bool ah_v = false, ah_hit = false;
  bool s0_uftb_hit = false, s0_aftb_hit = false, s0_aftb_used = false, s0_g_hit = false;
  uint8_t s0_aftb_way = 0;
  bool s0_aftb_inv_v = false;
  uint8_t s0_aftb_inv_way = 0;
  pc_t ah_key_base = 0;
  pc_t prev_base = 0;
  uint16_t ah_key_ex_fh[EX_FH_K][EX_TN] = {};
  pc_t base = 0, bnd = 0;
  S0Guess g;
  Ckpt ck;
  BpuFtb::AhDirIttOut ah_dir_itt{};
  BpuFtb::AhMeta ah_meta{};
  uint16_t s0_blk_lht = 0;  // 10-bit pre-update blk_lht value (exact O(1) undo on S2/S3 ovr; 0 640b snapshots!)
};

struct RecP { Ckpt ck; pc_t base = 0; uint16_t id = 0; uint8_t epoch = 0; bool valid = false; };

// Registered output of S2-pureFF late evaluation -> pure-FF S3-patch & single-port u_rec write!
struct S3Blk {
  bool valid = false, s3_ovr = false, ftb_hit = false, s2_out_taken = false, s2_ah_self0 = false;
  uint16_t rec_id = 0;
  uint8_t sc_pred_mask = 0, sc_low_conf_mask = 0x0fu;
  uint16_t can_skip_mask = 0;
  Blk blk{};
  FtbEnt ftb_ent{};
  MainOut s3_out{};
  BpuFtb::S2Meta s2_meta{};
  BpuFtb::AhMeta s2_ah_meta{};
  BackTage::Meta bt_meta{};
  LoopPredHw::S2Update lp_upd{};
};

struct Decision {
  bool valid = false, s2_ah_self0 = false;
  const Blk *blk = nullptr;
  MainOut out;
  BpuFtb::S2Meta s2_meta{};
  BpuFtb::AhMeta s2_ah_meta{};
  bool s2_itt_hit = false;
  target_addr_t s2_itt_tgt = 0;
  FtbEnt s2_dec_ent{};
  bool ovr = false, sc_ovr = false, sc_patch = false;
  uint8_t squash_n = 0;
  MainOut ovr_out;
  MainOut sc_out;
};

// MODULE front.core.bpu_pipe
//   CONTRACT comb_front  in: in.global_refetch in.global_reset in.in.arch in.in.ctrl in.in.redirect in.in.train in.pipe_dec in.rd.q  out: out.bpu_can_run out.bpu_output out.bpu_seq_txn out.pmu_l1_ovr out.pmu_ptab_stall
class BpuPipe {
 public:
  struct In {
    const bool *global_reset = nullptr;
    const bool *global_refetch = nullptr;
    const FrontTopIn *in = nullptr;
    const FrontReadData *rd = nullptr;
    const Decision *pipe_dec = nullptr;
  } in;
  const ::FtqIbuf *ftq = nullptr;
  SimContext *ctx = nullptr;
  struct SeqTxn { bool valid = false, reset = false; };
  struct Out {
    OutputPayload bpu_output{};
    bool bpu_can_run = false;
    SeqTxn bpu_seq_txn{};
    bool pmu_l1_ovr = false;
    bool pmu_ptab_stall = false;
  } out;
  void comb_front();

  struct State {
    pc_t pc = RESET_PC;
    pc_t prev_base = 0;
    Ckpt pq[PQ];
    uint8_t pq_h = 0, pq_n = 0;
    uint16_t blk_seq = 0;
    uint8_t epoch = 0;
    Blk R[MAIN_LAT];
    S3Blk R_s3{};
    // S0-launched 1RW SRAM outputs latched in S1 (pure FF) -> consumed in S2-pureFF!
    CompactSc::Raw s1_sc_raw{};
    CompactSc::Raw s2_sc_raw{};
    BackTage::Raw s1_bt_raw{};
    BackTage::Raw s2_bt_raw{};
    FtbEnt s1_ftb_set[FTB_S1_W]{}; // S0-launched Main FTB1 SRAM read output, matched in S1
    FtbRaw ftb_raw;                // S1-matched Main FTB1 entry registered for S2
    bool replay_pending = false;
    FtbAhPipe ah_pipe;             // A0: 2-Ahead read launched this cycle
    FtbAhPipe ah_a1_raw;           // A1: registered A0 result, used by the next S0 issue
    FtbTrkState ftb_trk;
    HistRing spec, arch;
    uint16_t spec_cghr = 0, arch_cghr = 0;
    uint16_t spec_bw_hist = 0, arch_bw_hist = 0;
    uint8_t spec_imli = 0, arch_imli = 0;
    ScBlkLhtArr spec_blk_lht{}, arch_blk_lht{};
    RasQ sras;
    RasC aras;
    // 1-entry pending Main FTB write buffer (prediction reads always win the 1RW banks)
    FtbWrBuf ftb1_wb{};
    // 1RW AFTB write buffer FIFO (prediction A0 reads always win the 1RW 1-bank SRAM)
    struct AftbWrReq {
      bool valid = false;
      uint32_t set = 0;
      uint16_t tag = 0;
      uint8_t way = 0;
      FtbEnt ent{};
    };
    struct AftbEnqPipe {
      bool valid = false;
      uint32_t set = 0;
      uint16_t tag = 0;
      bool hit = false;
      uint8_t way = 0;
      bool inv_v = false;
      uint8_t inv_way = 0;
      FtbEnt ent{};
    };
    AftbEnqPipe aftb_enq_q{};
    AftbWrReq aftb_wrbuf[AFTB_WRBUF]{};
    uint8_t aftb_wb_n = 0;
    // 2-cycle 1RW predecode false-branch clear FSM for u_ftb1 (matches bpu_ftb_tab.sv g_clr_sram)
    bool clr_pend_v = false;
    pc_t clr_pend_base = 0, clr_pend_pc = 0;
    bool clr_t1_v = false;
    pc_t clr_t1_base = 0, clr_t1_pc = 0;
    FtbEnt clr_t1_set[FTB_S1_W]{};
    // T0 -> T1 commit training register (bpu_ftb_brq.sv)
    TrainPipeEnt train_pipe{};
    // 2-bank 1RW u_rec (BRQ pre-read valid; u_rf_rec is 0-cycle read-priority 1RW using out_rf_valid)
    bool brq_rd_v = false;
    // T1 -> T2 ExTAGE / ITT / BackTAGE / uFTB write pipeline registers
    BpuFtb::TageUpdPipe tage_upd_q{};
    BpuFtb::IttUpdPipe itt_upd_q{};
    BackTage::UpdPipe bt_upd_q{};
    struct UftbWrPipe {
      bool valid = false;
      pc_t base = 0;
      FtbEnt ent{};
      bool has_taken = false;
      bool is_fastfill = false;
      bool is_ah_cold = false;
      uint8_t pref_off = 0;
    } uftb_wr_q{};
    // 1-cycle delayed S0->S1 uFTB read-hit touch register for EXCL3 2-bit SRRIP (0 S0 critical path!)
    struct UftbRdPipe {
      bool valid = false;
      bool ah_cold = false;
      bool aftb_hit = false;
      uint32_t set = 0;
      uint8_t way = 0;
    } uftb_rd_q{};
    // W0/C0 pre-decoded Compact 2-Slot uFTB write & clear pipeline registers (matches bpu_uftb.sv bit-for-bit)
    struct UftbClrPipe {
      bool valid = false;
      pc_t base = 0;
      uint8_t off = 0;
    } uftb_clr_q{};
    struct UftbW1Pipe {
      bool fire = false;
      uint32_t set = 0;
      uint8_t way = 0;
      uint16_t tag = 0;
      FtbEnt ent{};
      uint8_t ins_rrpv = 0;
      uint8_t rrpv_age_delta = 0;
    } uftb_w1_q{};
    struct UftbC1Pipe {
      bool fire = false;
      uint32_t set = 0;
      uint8_t way = 0;
      uint8_t smask = 0;
      bool kill_way = false;
      bool kill_car = false;
    } uftb_c1_q{};
  };

  struct Txn {
    bool rec_v = false;
    RecP rec;
    bool pmu_l1_ovr = false;
    bool pmu_ptab_stall = false;
    bool ftb_rec_v = false;
    FtbBlkRec ftb_rec{};
    BpuFtb::CommitPlan cp{};
    ExBlockTage::WritePlan t2_tage_wp{};
    BlockItt::WritePlan t2_itt_wp{};
    BackTage::WritePlan t2_bt_wp{};
    BpuFtb::TageUpdPipe next_tage_upd{};
    BpuFtb::IttUpdPipe next_itt_upd{};
    BackTage::UpdPipe next_bt_upd{};
    CompactSc::UpdReq next_sc_upd{};
    bool s0_late_rd_busy = false;
    bool s3_loop_upd_v = false;
    LoopPredHw::S2Update s3_loop_upd{};
    bool do_loop_refetch = false;
    struct LoopCmEv { pc_t pc = 0; uint8_t ty = 0; bool actual_dir = false; bool pred_dir = false; };
    bool loop_cm_v = false;
    LoopCmEv loop_cm_ev{};
    bool st_eval = false, st_s3_ovr = false, st_s2_ovr = false;
    bool st_bt_flip = false, st_sc_flip = false, st_loop_flip = false;
    bool st_s0_issued = false, st_s0_ah_v = false, st_s0_ah_cold = false;
    bool st_s0_uftb_hit = false, st_s0_ah_cold_uhit = false, st_s0_aftb_hit = false, st_s0_aftb_only = false, st_s0_both_miss = false;
    bool uftb_rd_hit = false;
    bool uftb_rd_ah_cold = false;
    bool uftb_rd_aftb_hit = false;
    uint32_t uftb_rd_set = 0;
    uint8_t uftb_rd_way = 0;
    bool st_s0_aftb_false_hit = false;
    bool st_s1_ovr = false, st_s2_ovr_miss = false, st_s2_ovr_hit = false;
    bool st_aftb_wr_done = false, st_aftb_wr_conflict = false;
    bool cp_rc_ah_v = false;
    bool do_aftb_wr = false;
    uint32_t aftb_wr_set = 0;
    uint8_t aftb_wr_way = 0;
    FtbEnt aftb_wr_ent{};
    State::AftbEnqPipe aftb_ff_req{};
    bool do_ftb1_wr = false;
    FtbWrBuf ftb1_wr{};
    FtbWrBuf next_ftb1_wb{};
    bool do_clr_ftb0 = false;
    pc_t clr_ftb0_base = 0, clr_ftb0_pc = 0;
    bool do_fast_ftb0 = false;
    bool fast_ftb0_ah_cold = false;
    uint8_t fast_ftb0_pref_off = 0;
    pc_t fast_ftb0_base = 0;
    FtbEnt fast_ftb0_ent{};
    bool do_clr_wr = false;
    uint32_t clr_wr_set = 0;
    uint16_t clr_wr_tg = 0;
    uint8_t clr_wr_way = 0;
    FtbEnt clr_wr_ent{};
    bool do_clr_rd = false;
    uint32_t clr_rd_set = 0;
    pc_t clr_rd_base = 0, clr_rd_pc = 0;
    bool next_clr_t1_v = false;
    bool next_clr_pend_v = false;
    pc_t next_clr_pend_base = 0, next_clr_pend_pc = 0;
    TrainPipeEnt next_train_pipe{};
    uint8_t ah1_ex_tbl_busy[EX_TN] = {};
    void clear() {
      rec_v = false;
      pmu_l1_ovr = false;
      pmu_ptab_stall = false;
      ftb_rec_v = false;
      cp.valid = false;
      t2_tage_wp.valid = false;
      t2_itt_wp.wr_mask = 0;
      t2_bt_wp.valid = false;
      next_tage_upd.valid = false;
      next_itt_upd.valid = false;
      next_bt_upd.valid = false;
      next_sc_upd.valid = false;
      s0_late_rd_busy = false;
      s3_loop_upd_v = false;
      do_loop_refetch = false;
      loop_cm_v = false;
      st_eval = st_s3_ovr = st_s2_ovr = false;
      st_bt_flip = st_sc_flip = st_loop_flip = false;
      st_s0_issued = st_s0_ah_v = st_s0_ah_cold = false;
      st_s0_uftb_hit = st_s0_ah_cold_uhit = st_s0_aftb_hit = st_s0_aftb_only = st_s0_both_miss = false;
      uftb_rd_hit = false;
      uftb_rd_ah_cold = false;
      uftb_rd_aftb_hit = false;
      uftb_rd_set = 0;
      uftb_rd_way = 0;
      st_s0_aftb_false_hit = false;
      st_s1_ovr = st_s2_ovr_miss = st_s2_ovr_hit = false;
      st_aftb_wr_done = st_aftb_wr_conflict = false;
      cp_rc_ah_v = false;
      do_aftb_wr = false;
      aftb_ff_req.valid = false;
      do_ftb1_wr = false;
      next_ftb1_wb.valid = false;
      do_clr_ftb0 = do_fast_ftb0 = do_clr_wr = do_clr_rd = false;
      fast_ftb0_ah_cold = false;
      fast_ftb0_pref_off = 0;
      next_clr_t1_v = false;
      next_clr_pend_v = false;
      next_train_pipe.valid = false;
      std::memset(ah1_ex_tbl_busy, 0, sizeof ah1_ex_tbl_busy);
    }
  };

 private:
  Txn txn_d_;
  bool txn_d_valid_ = false;
  static constexpr int hsym_ = HSYM_BITS;
  State st_;
  State *const stp_ = &st_;
  BpuFtb ftb_;
  FtbBlkRec ftb_rec_[FTB_REC_N];
  RecP rec_[256];

  static pc_t block_bnd(pc_t base) {
    const pc_t mask = ~static_cast<pc_t>(4096u - 1u);
    const pc_t plus = base + FW * SLOT_BYTES;
    return (base & mask) != (plus & mask) ? (plus & mask) : plus;
  }

  static Ckpt take_ckpt(const HistRing &h, const RasQ &r, uint16_t cghr, uint16_t bw_hist, uint8_t imli) {
    Ckpt c;
    c.head = h.head;
    std::memcpy(c.ex_fh, h.ex_fh, sizeof(c.ex_fh));
    std::memcpy(c.sc_fh, h.sc_fh, sizeof(c.sc_fh));
    std::memcpy(c.bt_fh, h.bt_fh, sizeof(c.bt_fh));
    c.cghr = cghr;
    c.bw_hist = bw_hist;
    c.imli = imli;
    c.ras_tosr = r.tosr; c.ras_tosw = r.tosw; c.ras_cnt = r.cnt; c.ras_top = r.top();
    return c;
  }

  static void restore(const Ckpt &c, HistRing &h, RasQ &r, uint16_t &cghr, uint16_t &bw_hist, uint8_t &imli) {
    h.head = c.head;
    std::memcpy(h.ex_fh, c.ex_fh, sizeof(h.ex_fh));
    std::memcpy(h.sc_fh, c.sc_fh, sizeof(h.sc_fh));
    std::memcpy(h.bt_fh, c.bt_fh, sizeof(h.bt_fh));
    cghr = c.cghr;
    bw_hist = c.bw_hist;
    imli = c.imli;
    r.tosr = c.ras_tosr; r.tosw = c.ras_tosw; r.cnt = c.ras_cnt;
  }

  static void push_bits(uint8_t nbits, uint8_t bits, uint8_t rop, target_addr_t rval, HistRing &h, RasQ &r) {
    for (int i = 0; i < nbits; i++) h.push((bits >> i) & 1);
    if (rop == 1) r.push(rval); else if (rop == 2) r.pop();
  }

  static void push_arch(HistRing &a, pc_t pc, bool taken, pc_t tgt, uint8_t ty) {
    if (ty == BR_NONCTL || !taken) return;
    const uint8_t b = hist_sym(pc, tgt);
    for (int i = 0; i < hsym_; i++) a.push((b >> i) & 1);
  }

  template <class A, class B>
  static bool disagree(const A &o, const B &g) {
    return o.next != g.next || o.taken != g.taken || o.ras_op != g.ras_op ||
           (o.ras_op == 1 && o.ras_val != g.ras_val) || o.nbits != g.nbits || (o.nbits && o.bits != g.bits);
  }

  static void hp(const char *tag, pc_t a, pc_t b, uint8_t nb, uint8_t bits) {
    if (fpr::on() && fpr::in_dump())
      std::fprintf(stderr, "HP c=%llu %s %08llx->%08llx n=%u b=%x\n",
                   (unsigned long long)fpr::cycle(), tag, (unsigned long long)a, (unsigned long long)b, nb, bits);
  }

  bool repair_blk(const InputPayload &in, State &n) const {
    const RecP &rc = rec_[in.rf_blk & 255];
    if (!rc.valid || rc.id != in.rf_blk || rc.epoch != n.epoch) return false;
    const bool carried = (in.rf_pc + SLOT_BYTES == rc.base);
    if (!carried) {
      if (in.rf_pc < rc.base) return false;
      const pc_t diff = in.rf_pc - rc.base;
      if ((diff & (SLOT_BYTES - 1)) || (diff >> SLOT_SHIFT) >= FW) return false;
    }
    restore(rc.ck, n.spec, n.sras, n.spec_cghr, n.spec_bw_hist, n.spec_imli);
    n.spec_blk_lht = n.arch_blk_lht;
    const bool tk = (in.rf_type == BR_DIRECT) ? (in.refetch_address != in.rf_pc + ilen_of(in.rf_is_rvc)) : true;
    const uint8_t nb = tk ? hsym_ : 0, bs = tk ? hist_sym(in.rf_pc, in.refetch_address) : 0;
    const uint8_t rop = br_call(in.rf_type) ? 1 : (in.rf_type == BR_RET ? 2 : 0);
    hp("REPAIR", in.rf_pc, in.refetch_address, nb, bs);
    push_bits(nb, bs, rop, in.rf_pc + ilen_of(in.rf_is_rvc), n.spec, n.sras);
    if (in.rf_type == BR_DIRECT) {
      ScHistHelpers::push_scalar(n.spec_cghr, n.spec_bw_hist, n.spec_imli, tk, in.refetch_address < in.rf_pc);
      ScHistHelpers::push_blk_lht(n.spec_blk_lht, static_cast<uint32_t>(rc.base >> SLOT_SHIFT), tk);
    }
    return true;
  }

  static void ftb_emit_warm(FtbTrkState &ft, BpuFtb &ftb) {
    if (!ft.v || ft.nbr == 0) return;
    FtbTrainEv ev{};
    ev.start = ft.start;
    std::memcpy(ev.ex_fh, ft.ex_fh, sizeof ev.ex_fh);
    ev.nbr = ft.nbr;
    for (int i = 0; i < ft.nbr; i++) ev.br[i] = ft.br[i];
    ftb.apply_train_ev(ev);
  }

  static void fill_ftb_rec(FtbBlkRec &dst, uint16_t id, pc_t base, const Ckpt &ck,
                           bool ah_v, pc_t ah_key_base, const uint16_t ah_key_ex_fh[EX_FH_K][EX_TN],
                           const BpuFtb::S2Meta &s2m, const BpuFtb::AhMeta &ahm,
                           bool ah_self0, pc_t prev_base, uint16_t blk_lht,
                           uint8_t sc_pm, uint8_t sc_lm, const BackTage::Meta &btm) {
    dst.valid = true;
    dst.id = id;
    dst.base = base;
    std::memcpy(dst.ex_fh, ck.ex_fh, sizeof dst.ex_fh);
    dst.path_bit = ah_v && ahm.path_bit;
    dst.ah_v = ah_v;
    std::memcpy(dst.train_idx, ahm.train_idx, sizeof dst.train_idx);
    dst.ah_self0 = ah_self0;
    dst.ah_key_base = ah_key_base;
    dst.prev_base = prev_base;
    std::memcpy(dst.ah_key_ex_fh, ah_key_ex_fh, sizeof dst.ah_key_ex_fh);
    dst.ftb1_meta = s2m.ftb;
    dst.ah_ex_tage_meta = ahm.ex_tage;
    dst.ah_itt_meta = ahm.itt;
    std::memcpy(dst.sc_fh, ck.sc_fh, sizeof dst.sc_fh);
    dst.sc_cghr = ck.cghr;
    dst.sc_bw_hist = ck.bw_hist;
    dst.sc_imli = ck.imli;
    dst.sc_blk_lht = blk_lht;
    dst.sc_pred_mask = sc_pm;
    dst.sc_low_conf_mask = sc_lm;
    dst.bt_meta = btm;
  }

 public:
  void warm_commit(pc_t pc, uint8_t ty, bool dir, pc_t target, bool rvc) {
    State &n = st_;
    FtbTrkState &ft = n.ftb_trk;
    auto sync_ft_hist = [&] {
      std::memcpy(ft.ex_fh, n.arch.ex_fh, sizeof ft.ex_fh);
    };
    if (!ft.v || pc != ft.expect) {
      ftb_emit_warm(ft, ftb_);
      ft.v = true; ft.start = pc; ft.expect = pc; ft.nbr = 0;
      sync_ft_hist();
    }
    pc_t bnd = block_bnd(ft.start);
    if (pc >= bnd) {
      ftb_emit_warm(ft, ftb_);
      ft.start = pc; ft.expect = pc; ft.nbr = 0;
      sync_ft_hist();
      bnd = block_bnd(ft.start);
    }
    const uint8_t off = static_cast<uint8_t>((pc - ft.start) >> SLOT_SHIFT);
    const bool taken = (ty != BR_NONCTL) && dir;
    if (ty != BR_NONCTL && ft.nbr < FW) {
      FtbTrkBr &b = ft.br[ft.nbr++];
      b.offset = off; b.carried = false; b.is_rvc = rvc; b.type = ty;
      b.actual_dir = taken; b.pred_dir = false; b.target = target;
    }
    push_arch(n.arch, pc, taken, target, ty);
    if (ty == BR_DIRECT) {
      ScHistHelpers::push_scalar(n.arch_cghr, n.arch_bw_hist, n.arch_imli, taken, target < pc);
      ScHistHelpers::push_blk_lht(n.arch_blk_lht, static_cast<uint32_t>(ft.start >> SLOT_SHIFT), taken);
    }
    if (br_call(ty)) n.aras.push(pc + ilen_of(rvc));
    else if (ty == BR_RET) n.aras.pop();
    if (taken) {
      ftb_emit_warm(ft, ftb_);
      ft.start = target; ft.expect = target; ft.nbr = 0;
      sync_ft_hist();
    } else {
      const pc_t nxt = pc + ilen_of(rvc);
      if (nxt >= bnd) {
        ftb_emit_warm(ft, ftb_);
        ft.start = bnd; ft.nbr = 0;
        sync_ft_hist();
      }
      ft.expect = nxt;
    }
  }
  void warm_finish() {
    (*stp_).spec = (*stp_).arch;
    (*stp_).sras = RasQ::from_commit((*stp_).aras);
    (*stp_).spec_cghr = (*stp_).arch_cghr;
    (*stp_).spec_bw_hist = (*stp_).arch_bw_hist;
    (*stp_).spec_imli = (*stp_).arch_imli;
    (*stp_).spec_blk_lht = (*stp_).arch_blk_lht;
  }

  struct S3StatDelta {
    uint64_t eval_blks = 0, s3_ovr = 0, s2_ovr = 0;
    uint64_t bt_flip = 0, sc_flip = 0, loop_flip = 0;
    uint64_t rmw_enq = 0, rmw_drop = 0, rmw_rd = 0, rmw_wr = 0;
    uint64_t bt_wb_enq = 0, bt_wb_drop = 0, bt_wb_wr = 0;
    uint64_t s0_idle = 0, s0_busy = 0;
    uint64_t s0_issued = 0, s0_ah_v = 0, s0_ah_cold = 0;
    uint64_t s0_uftb_hit = 0, s0_ah_cold_uhit = 0, s0_aftb_hit = 0, s0_aftb_only = 0, s0_both_miss = 0;
    uint64_t s0_aftb_false_hit = 0;
    uint64_t s1_ovr = 0, s2_ovr_miss = 0, s2_ovr_hit = 0;
    uint64_t aftb_wr_enq = 0, aftb_wr_done = 0, aftb_wr_conflict = 0, aftb_wr_drop = 0;
    uint64_t aftb_ff_enq = 0, aftb_cm_enq = 0;
  };
  S3StatDelta last_s3_delta_{};

  BpuPipe() { reset(); }
  void comb_cycle(const InputPayload &in, const Decision &d, OutputPayload &out) { comb(in, d, out, txn_d_); txn_d_valid_ = true; }
  void seq(bool next_rf_valid = false) {
    last_s3_delta_ = {};
    if (txn_d_valid_) commit(txn_d_, next_rf_valid, last_s3_delta_);
    txn_d_valid_ = false;
  }
  const S3StatDelta &last_s3_delta() const { return last_s3_delta_; }

  void dump_hist(uint32_t c) const {
    auto fhash = [](const HistRing &h) { uint64_t x = 1469598103934665603ull; for (int k = 0; k < EX_FH_K; k++) for (int i = 0; i < EX_TN; i++) x = (x ^ h.ex_fh[k][i]) * 1099511628211ull; return x; };
    auto recent = [](const HistRing &h) { uint64_t x = 0; for (int k = 0; k < 64; k++) x |= uint64_t(h.back(k)) << k; return x; };
    std::fprintf(stderr, "H c=%u sr=%016llx sf=%016llx ar=%016llx af=%016llx\n", c, (unsigned long long)recent(st_.spec), (unsigned long long)fhash(st_.spec), (unsigned long long)recent(st_.arch),
                 (unsigned long long)fhash(st_.arch));
  }

  static constexpr int depth() { return MAIN_LAT; }
  uint8_t hold_n() const { return ((*stp_).R[0].valid && (*stp_).R[0].sq) ? 1 : 0; }
  uint8_t eff_hold_n(const Decision &d) const {
    const uint8_t base = hold_n();
    return (d.sc_ovr && d.squash_n > base) ? d.squash_n : base;
  }
  bool pd_must_wait(uint32_t pd_idx, uint32_t s2_idx, const Decision &d) const {
    return d.sc_patch && (pd_idx == ((s2_idx - 1u) & (FTQ_SIZE - 1u)));
  }

  void reset() {
    for (auto &r : rec_) r.valid = false;
    for (auto &r : ftb_rec_) r.valid = false;
    ftb_.reset();
    st_ = State{};
  }

  void decide(bool refetch, Decision &d) const {
    d = Decision{};
    if (refetch) return;
    // Pure-FF S3-patch override (0 logic levels from R_s3 FFs!)
    if ((*stp_).R_s3.valid && (*stp_).R_s3.s3_ovr) {
      d.sc_ovr = d.ovr = d.sc_patch = true;
      d.sc_out = d.ovr_out = (*stp_).R_s3.s3_out;
      d.squash_n = uint8_t(((*stp_).R[1].valid ? 1 : 0) + ((*stp_).R[0].valid ? 1 : 0));
      return;
    }
    // Untouched S2 bpu_eval decision
    const Blk &b = (*stp_).R[MAIN_LAT - 1];
    if (!b.valid) return;
    d.valid = true;
    d.blk = &b;
    ftb_.s2_select(b.base, b.bnd, (*stp_).ftb_raw, b.ah_v, b.ah_dir_itt, b.ah_meta, b.ck.ex_fh,
                   b.ck.ras_cnt, b.ck.ras_top, d.out, &d.s2_meta, &d.s2_ah_meta, &d.s2_ah_self0,
                   &d.s2_itt_hit, &d.s2_itt_tgt, &d.s2_dec_ent);
    d.ovr = disagree(d.out, b.g);
    d.ovr_out = d.out;
    if (d.ovr) d.squash_n = (*stp_).R[0].valid ? 1 : 0;
  }

  void comb(const InputPayload &in, const Decision &d, OutputPayload &out, Txn &t) {
    out = {};
    t.clear();
    State &n = st_;
    const uint16_t seq0 = n.blk_seq;
    const uint8_t epoch0 = n.epoch;

    // Capture all pre-mutation FF states for S0/S1/S2/S3!
    const pc_t s0_pc_start = n.pc;
    const uint16_t s0_cghr_start = n.spec_cghr;
    const uint16_t s0_bw_start = n.spec_bw_hist;
    const uint8_t s0_imli_start = n.spec_imli;
    const uint16_t s0_blk_lht_start = n.spec_blk_lht.e[ScHistHelpers::blk_lht_idx(static_cast<uint32_t>(s0_pc_start >> SLOT_SHIFT))];
    uint16_t s0_sc_fh_start[SC_GEHL_N];
    uint16_t s0_bt_fh_start[BT_FH_K][BT_TN];
    std::memcpy(s0_sc_fh_start, n.spec.sc_fh, sizeof s0_sc_fh_start);
    std::memcpy(s0_bt_fh_start, n.spec.bt_fh, sizeof s0_bt_fh_start);
    const bool s1_valid = n.R[0].valid;
    const pc_t s1_base = s1_valid ? n.R[0].base : 0;
    const uint16_t s1_blk_lht = s1_valid ? n.R[0].s0_blk_lht : 0;
    const bool s1_ah_v = s1_valid && n.R[0].ah_v;
    const bool s2_valid = n.R[MAIN_LAT - 1].valid;
    const pc_t s2_base = s2_valid ? n.R[MAIN_LAT - 1].base : 0;
    const uint16_t s2_blk_lht = s2_valid ? n.R[MAIN_LAT - 1].s0_blk_lht : 0;
    const S3Blk &s3_blk = n.R_s3;
    const bool s3_was_valid = s3_blk.valid;
    const bool s3_ovr_ff = s3_was_valid && s3_blk.s3_ovr;
    const bool s2_ftb_hit = n.ftb_raw.ftb_hit;
    FtbEnt s2_ftb_ent;
    if (s2_ftb_hit) s2_ftb_ent = n.ftb_raw.ent;
    else s2_ftb_ent = FtbEnt{};

    Ckpt pd_rec; bool pd_have = false;
    if (in.pd.valid && n.pq_n > 0) {
      pd_rec = n.pq[n.pq_h]; pd_have = true;
      n.pq_h = uint8_t((n.pq_h + 1) % PQ); n.pq_n--;
    }

    // A0 2-Ahead read launched this cycle (keyed by a block base and its checkpointed history)
    bool s0_launched = false;
    pc_t s0_ah_base = 0;
    uint16_t s0_ah_ex_fh[EX_FH_K][EX_TN] = {};
    auto launch_a0 = [&](pc_t key_base, const uint16_t key_ex_fh[EX_FH_K][EX_TN]) {
      s0_launched = true;
      s0_ah_base = key_base;
      std::memcpy(s0_ah_ex_fh, key_ex_fh, sizeof s0_ah_ex_fh);
      n.ah_pipe.valid = true;
      n.ah_pipe.key_base = key_base;
      std::memcpy(n.ah_pipe.key_ex_fh, key_ex_fh, sizeof n.ah_pipe.key_ex_fh);
    };
    const bool old_ah_a0_valid = n.ah_pipe.valid;
    const pc_t old_ah_a0_key_base = n.ah_pipe.key_base;
    uint16_t old_ah_a0_key_ex_fh[EX_FH_K][EX_TN];
    std::memcpy(old_ah_a0_key_ex_fh, n.ah_pipe.key_ex_fh, sizeof old_ah_a0_key_ex_fh);
    const bool need_self0_copy = s1_valid && !s1_ah_v && old_ah_a0_valid && (old_ah_a0_key_base == s1_base);
    FtbAhPipe self0_ah_copy;
    if (need_self0_copy) self0_ah_copy = n.ah_pipe;

    auto s0_issue = [&](pc_t pc) {
      Blk &b = n.R[0];
      b = Blk{};
      b.base = pc;
      b.bnd = block_bnd(b.base);
      b.prev_base = n.prev_base;
      const FtbAhPipe &ah_src = n.ah_a1_raw;
      b.ah_v = ah_src.valid;
      b.ah_key_base = ah_src.key_base;
      std::memcpy(b.ah_key_ex_fh, ah_src.key_ex_fh, sizeof b.ah_key_ex_fh);
      if (ah_src.valid) {
        ftb_.ahead_dir_itt_select(b.base, n.spec.ex_fh, ah_src, b.ah_dir_itt, &b.ah_meta, b.prev_base, false);
      }
      BpuFtb::S0AftbInfo ainfo{};
      b.g = ftb_.s0_lookup_with_ah<S0Guess>(b.base, b.bnd, b.ah_dir_itt, n.sras.cnt, n.sras.top(), &ah_src, &ainfo);
      b.s0_uftb_hit = ainfo.uftb_hit;
      b.s0_aftb_hit = ainfo.aftb_hit;
      b.s0_aftb_used = ainfo.aftb_used;
      b.s0_g_hit = b.g.hit;
      b.s0_aftb_way = ainfo.aftb_way;
      b.s0_aftb_inv_v = ainfo.aftb_inv_v;
      b.s0_aftb_inv_way = ainfo.aftb_inv_way;
      b.ah_hit = b.g.hit && b.ah_v;
      t.st_s0_issued = true;
      t.st_s0_ah_v = b.ah_v;
      t.st_s0_ah_cold = !b.ah_v;
      t.st_s0_uftb_hit = ainfo.uftb_hit;
      t.st_s0_ah_cold_uhit = !b.ah_v && ainfo.uftb_hit;
      t.uftb_rd_hit = ainfo.uftb_hit;
      t.uftb_rd_ah_cold = !b.ah_v;
      t.uftb_rd_aftb_hit = ainfo.aftb_hit;
      t.uftb_rd_set = ainfo.uftb_set;
      t.uftb_rd_way = ainfo.uftb_way;
      t.st_s0_aftb_hit = ainfo.aftb_hit;
      t.st_s0_aftb_only = !ainfo.uftb_hit && ainfo.aftb_hit;
      t.st_s0_both_miss = !b.g.hit;
      const uint32_t bw = static_cast<uint32_t>(b.base >> SLOT_SHIFT);
      b.s0_blk_lht = n.spec_blk_lht.e[ScHistHelpers::blk_lht_idx(bw)];
      b.ck = take_ckpt(n.spec, n.sras, n.spec_cghr, n.spec_bw_hist, n.spec_imli);
      b.ck.base = b.base;
      b.ck.ah_v = b.ah_v;
      b.ck.ah_key_base = b.ah_key_base;
      b.valid = true;
      b.sq = n.R[1].valid;
      hp("S0", b.base, b.g.next, b.g.nbits, b.g.bits);
      push_bits(b.g.nbits, b.g.bits, b.g.ras_op, b.g.ras_val, n.spec, n.sras);
      ScHistHelpers::push_blk(n.spec_blk_lht, bw, b.g.cghr_n, b.g.cghr_bits, b.g.sc_br_bwd,
                              n.spec_cghr, n.spec_bw_hist, n.spec_imli);

      if (n.ah_pipe.valid) {
        n.ah_a1_raw = n.ah_pipe;
      } else {
        n.ah_a1_raw.valid = false;
        n.ah_a1_raw.key_base = n.ah_pipe.key_base;
        std::memcpy(n.ah_a1_raw.key_ex_fh, n.ah_pipe.key_ex_fh, sizeof n.ah_a1_raw.key_ex_fh);
      }
      n.ah_a1_raw.path_bit = b.base != block_bnd(old_ah_a0_key_base);
      launch_a0(b.base, b.ck.ex_fh);

      n.pc = b.g.next;
      n.prev_base = b.base;
      out.icache_read_valid = true;
      out.fetch_address = b.base;
    };

    // Single-port 2-bank 1RW u_rec[512] write at S3 from pure FF R_s3 (0 S2 setup path, 0 2nd write port!)
    if (s3_was_valid && !in.refetch) {
      out.s3_valid = true;
      out.s3_can_skip_mask = s3_blk.can_skip_mask;
      t.ftb_rec_v = true;
      fill_ftb_rec(t.ftb_rec, s3_blk.rec_id, s3_blk.blk.base, s3_blk.blk.ck,
                   s3_blk.blk.ah_v, s3_blk.blk.ah_key_base, s3_blk.blk.ah_key_ex_fh,
                   s3_blk.s2_meta, s3_blk.s2_ah_meta, s3_blk.s2_ah_self0,
                   s3_blk.blk.prev_base, s3_blk.blk.s0_blk_lht,
                   s3_blk.sc_pred_mask, s3_blk.sc_low_conf_mask, s3_blk.bt_meta);
    }

    if (d.valid) {
      if (n.pq_n < PQ) { n.pq[(n.pq_h + n.pq_n) % PQ] = d.blk->ck; n.pq_n++; }
      out.PTAB_write_enable = true;
      out.out_pred_base_pc = d.blk->base;
      for (int i = 0; i < FW; i++) out.out_pred_dir[i] = d.out.dir[i];
      out.out_blk_id = seq0;
      out.predict_next_fetch_address = d.out.next;
      t.rec_v = true;
      t.rec.ck = d.blk->ck; t.rec.base = d.blk->base; t.rec.id = seq0; t.rec.epoch = epoch0; t.rec.valid = true;
      if (d.s2_meta.ftb.hit && !d.blk->s0_g_hit && d.out.taken) {
        t.do_fast_ftb0 = true;
        t.fast_ftb0_ah_cold = !d.blk->ah_v;
        t.fast_ftb0_pref_off = d.out.slot;
        t.fast_ftb0_base = d.blk->base;
        t.fast_ftb0_ent = d.s2_meta.ftb.ent;
      }
      if (!in.refetch && !d.sc_ovr && d.blk->ah_v) {
        if (d.blk->s0_aftb_used && (!d.s2_meta.ftb.hit || d.ovr)) {
          t.st_s0_aftb_false_hit = true;
        }
        const bool miss_fill = !d.blk->s0_aftb_hit && d.s2_meta.ftb.hit && d.out.taken;
        const bool stale_ref = d.blk->s0_aftb_hit && d.s2_meta.ftb.hit && d.blk->s0_aftb_used && d.ovr;
        const bool alias_inv = d.blk->s0_aftb_hit && !d.s2_meta.ftb.hit;
        if (miss_fill || stale_ref || alias_inv) {
          t.aftb_ff_req.valid = true;
          t.aftb_ff_req.set = ftb_.aftb_.index(d.blk->ah_key_base);
          t.aftb_ff_req.tag = ftb_.aftb_.tag(d.blk->base);
          t.aftb_ff_req.hit = d.blk->s0_aftb_hit;
          t.aftb_ff_req.way = d.blk->s0_aftb_way;
          t.aftb_ff_req.inv_v = d.blk->s0_aftb_inv_v;
          t.aftb_ff_req.inv_way = d.blk->s0_aftb_inv_way;
          if (alias_inv) {
            t.aftb_ff_req.ent = FtbEnt{};
          } else {
            t.aftb_ff_req.ent = d.s2_meta.ftb.ent;
            t.aftb_ff_req.ent.valid = true;
            t.aftb_ff_req.ent.tag = t.aftb_ff_req.tag;
          }
        }
      }
      n.blk_seq = seq0 + 1;
    }

    if (!in.refetch) {
      if (d.sc_ovr) t.st_s3_ovr = true;
      else if (d.ovr) {
        t.st_s2_ovr = true;
        if (d.blk && !d.blk->s0_g_hit) t.st_s2_ovr_miss = true;
        else t.st_s2_ovr_hit = true;
      }
    }

    // ---- S3 pure-FF LoopPredHw apply_s3 (graduating R_s3, decoupled from S2!) ----
    const LoopPredHw::S2Update s3_lp_bypass =
        (s3_was_valid && !in.refetch) ? s3_blk.lp_upd : LoopPredHw::S2Update{};
    if (s3_was_valid && !in.refetch && s3_blk.lp_upd.n > 0) {
      t.s3_loop_upd_v = true;
      t.s3_loop_upd = s3_blk.lp_upd;
    }

    // ---- S2-pureFF parallel late evaluation -> latch R_s3 (100% decoupled from S2 bpu_eval outputs!) ----
    if (d.valid && !in.refetch) {
      const Blk &s2_ref = n.R[MAIN_LAT - 1];
      t.st_eval = s2_ftb_hit;
      const BackTageIdx bt_ix = make_btage_index(s2_ref.base, s2_ref.ck.bt_fh);
      MainOut s3_o{};
      BackTage::Meta bt_m{};
      uint8_t sc_pm = 0, sc_lm = 0x0fu;
      uint16_t cskip_m = 0;
      LoopPredHw::S2Update lupd{};
      BpuFtb::S2LateStats lstat{};
      const bool fl = ftb_.s2_late_eval(
          s2_ref.base, s2_ref.bnd, s2_ftb_hit, d.s2_dec_ent,
          s2_ref.ah_v || d.s2_ah_self0, d.s2_ah_meta,
          d.s2_itt_hit, d.s2_itt_tgt, s2_ref.ck.ras_cnt, s2_ref.ck.ras_top,
          d.out, bt_ix, n.s2_bt_raw, n.s2_sc_raw, s3_lp_bypass,
          s3_o, bt_m, sc_pm, sc_lm, cskip_m, lupd, lstat);
      const bool ovr_s3 = fl && disagree(s3_o, d.out);
      if (ovr_s3) {
        t.st_bt_flip = lstat.bt_flipped;
        t.st_sc_flip = lstat.sc_flipped;
        t.st_loop_flip = lstat.loop_flipped;
      }
      n.R_s3.valid = true;
      n.R_s3.s3_ovr = ovr_s3;
      n.R_s3.ftb_hit = s2_ftb_hit;
      n.R_s3.s2_out_taken = d.out.taken;
      n.R_s3.s2_ah_self0 = d.s2_ah_self0;
      n.R_s3.rec_id = seq0;
      n.R_s3.sc_pred_mask = sc_pm;
      n.R_s3.sc_low_conf_mask = sc_lm;
      n.R_s3.can_skip_mask = cskip_m;
      n.R_s3.blk = s2_ref;
      n.R_s3.ftb_ent = s2_ftb_ent;
      n.R_s3.s3_out = ovr_s3 ? s3_o : d.out;
      n.R_s3.s2_meta = d.s2_meta;
      n.R_s3.s2_ah_meta = d.s2_ah_meta;
      n.R_s3.bt_meta = bt_m;
      n.R_s3.lp_upd = lupd;
    } else {
      n.R_s3.valid = false;
    }

    auto clear_R = [&] { for (int i = 0; i < MAIN_LAT; i++) n.R[i].valid = false; };
    if (in.refetch) {
      clear_R();
      n.R_s3.valid = false;
      n.replay_pending = false;
      n.ah_pipe.valid = false;
      n.ah_a1_raw.valid = false;
      n.pc = in.refetch_address;
      n.prev_base = 0;
      t.do_loop_refetch = true;
      if (in.refetch_pd && in.pd.valid && in.pd.flush && pd_have) {
        restore(pd_rec, n.spec, n.sras, n.spec_cghr, n.spec_bw_hist, n.spec_imli);
        n.spec_blk_lht = n.arch_blk_lht;
        hp("PDFIX", 0, 0, in.pd.nbits, in.pd.bits);
        push_bits(in.pd.nbits, in.pd.bits, in.pd.ras_op, in.pd.ras_val, n.spec, n.sras);
      } else if (!(in.rf_valid && repair_blk(in, n))) {
        hp("RARCH", in.rf_pc, in.refetch_address, 0, 0);
        n.spec = n.arch; n.sras = RasQ::from_commit(n.aras);
        n.spec_cghr = n.arch_cghr;
        n.spec_bw_hist = n.arch_bw_hist;
        n.spec_imli = n.arch_imli;
        n.spec_blk_lht = n.arch_blk_lht;
        n.epoch = epoch0 + 1;
      }
      n.pq_n = 0;
    } else if (d.ovr) {
      const Blk &ob = d.sc_ovr ? s3_blk.blk : n.R[MAIN_LAT - 1];
      if (d.sc_ovr) n.R_s3.valid = false;
      clear_R();
      n.ah_a1_raw.valid = false;
      const pc_t s0_pc_before_redirect = n.pc;
      uint16_t s0_fh_before_redirect[EX_FH_K][EX_TN];
      std::memcpy(s0_fh_before_redirect, n.spec.ex_fh, sizeof s0_fh_before_redirect);
      restore(ob.ck, n.spec, n.sras, n.spec_cghr, n.spec_bw_hist, n.spec_imli);
      // Exact O(1) youngest-to-oldest undo of spec_blk_lht using 10b s0_blk_lht per stage (0 640b snapshots!)
      if (s1_valid) {
        n.spec_blk_lht.e[ScHistHelpers::blk_lht_idx(static_cast<uint32_t>(s1_base >> SLOT_SHIFT))] = s1_blk_lht;
      }
      if (d.sc_ovr && s2_valid) {
        n.spec_blk_lht.e[ScHistHelpers::blk_lht_idx(static_cast<uint32_t>(s2_base >> SLOT_SHIFT))] = s2_blk_lht;
      }
      const uint32_t ob_w = static_cast<uint32_t>(ob.base >> SLOT_SHIFT);
      n.spec_blk_lht.e[ScHistHelpers::blk_lht_idx(ob_w)] = ob.s0_blk_lht;
      hp(d.sc_ovr ? "S3OVR" : "OVR", 0, d.ovr_out.next, d.ovr_out.nbits, d.ovr_out.bits);
      push_bits(d.ovr_out.nbits, d.ovr_out.bits, d.ovr_out.ras_op, d.ovr_out.ras_val, n.spec, n.sras);
      ScHistHelpers::push_blk(n.spec_blk_lht, ob_w, d.ovr_out.cghr_n, d.ovr_out.cghr_bits, d.ovr_out.sc_br_bwd,
                              n.spec_cghr, n.spec_bw_hist, n.spec_imli);
      n.pc = d.ovr_out.next;
      n.prev_base = ob.base;
      if (in.icache_read_ready) launch_a0(s0_pc_before_redirect, s0_fh_before_redirect);
      n.ah_pipe.valid = false;
      n.replay_pending = true;
      n.ah_pipe.key_base = ob.base;
      std::memcpy(n.ah_pipe.key_ex_fh, ob.ck.ex_fh, sizeof n.ah_pipe.key_ex_fh);
      if (d.sc_patch && s3_blk.ftb_hit && !ob.s0_g_hit && d.ovr_out.taken && !s3_blk.s2_out_taken) {
        t.do_fast_ftb0 = true;
        t.fast_ftb0_ah_cold = !ob.ah_v;
        t.fast_ftb0_pref_off = d.ovr_out.slot;
        t.fast_ftb0_base = ob.base;
        t.fast_ftb0_ent = s3_blk.ftb_ent;
      }
    } else {
      if (n.R[0].valid) n.R[1] = n.R[0];
      else n.R[1].valid = false;
      n.R[0].valid = false;
      if (n.replay_pending) {
        n.replay_pending = false;
        if (in.icache_read_ready) s0_issue(n.pc);
        else launch_a0(old_ah_a0_key_base, old_ah_a0_key_ex_fh);
      } else {
        t.pmu_ptab_stall = !in.icache_read_ready;
        if (in.icache_read_ready) s0_issue(n.pc);
      }
    }

    // ---- Step 1: T0 pops one branch from the commit queue into T0 -> T1; T1 builds write plans ----
    FtbTrkState &ft = n.ftb_trk;
    const bool brq_can_pop = (ft.brq_n > 0) && n.brq_rd_v;
    if (brq_can_pop) {
      const FtbBrqEnt &q = ft.brq[ft.brq_h];
      const FtbBlkRec &rc = ftb_rec_[q.blk_id & (FTB_REC_N - 1)];
      const bool carried = (q.pc + SLOT_BYTES == rc.base);
      const bool valid_rec = rc.valid && rc.id == q.blk_id && (carried || (q.pc >= rc.base && q.pc < block_bnd(rc.base)));
      ft.brq_h = static_cast<uint8_t>((ft.brq_h + 1) % FTB_BRQ_N);
      ft.brq_n--;
      if (valid_rec) {
        FtbTrkBr &br = t.next_train_pipe.br;
        br = FtbTrkBr{};
        br.offset = carried ? 0 : static_cast<uint8_t>((q.pc - rc.base) >> SLOT_SHIFT);
        br.carried = carried;
        br.is_rvc = q.is_rvc;
        br.type = q.type;
        br.actual_dir = q.actual_dir;
        br.pred_dir = q.pred_dir;
        br.target = q.target;
        t.next_train_pipe.valid = true;
        t.next_train_pipe.rc = rc;
        t.next_train_pipe.q = q;
        if (q.type == BR_DIRECT) {
          ScHistHelpers::push_blk_lht(n.arch_blk_lht, static_cast<uint32_t>(rc.base >> SLOT_SHIFT), q.actual_dir);
        }
      }
    }
    if (n.train_pipe.valid) {
      const auto &e = n.train_pipe;
      t.cp_rc_ah_v = e.rc.ah_v;
      ftb_.compute_commit_plan(e.rc, e.br, t.cp);
      if (t.cp.tage_upd.valid) t.next_tage_upd = t.cp.tage_upd;
      if (t.cp.itt_upd.valid) t.next_itt_upd = t.cp.itt_upd;
      if (t.cp.bt_upd.valid) t.next_bt_upd = t.cp.bt_upd;
      if (t.cp.sc_upd.valid) t.next_sc_upd = t.cp.sc_upd;
      if (e.q.type == BR_DIRECT) {
        t.loop_cm_v = true;
        t.loop_cm_ev = Txn::LoopCmEv{e.q.pc, e.q.type, e.q.actual_dir, e.q.pred_dir};
      }
      fpr::up(static_cast<uint32_t>(e.q.pc), e.q.actual_dir, e.q.type, static_cast<uint32_t>(e.q.target), e.q.pred_dir,
              TN, e.q.is_rvc, static_cast<uint64_t>(static_cast<uint32_t>(e.rc.base)),
              (static_cast<uint32_t>(e.br.carried) << 4) | static_cast<uint32_t>(e.br.offset));
    }

    // T2: compute ExTAGE / ITT / BackTAGE write plans from registered T1->T2 pipeline registers
    if (n.tage_upd_q.valid) ftb_.compute_tage_plan(n.tage_upd_q, t.t2_tage_wp);
    if (n.itt_upd_q.valid) ftb_.compute_itt_plan(n.itt_upd_q, t.t2_itt_wp);
    if (n.bt_upd_q.valid) ftb_.back_tage_.compute_plan(n.bt_upd_q, t.t2_bt_wp);

    // Per-way 1RW bank_busy for Skew-TAGE (each 512x128b bank = 2 x 512x72_wm macros, 1 per way) + ITT
    const uint32_t ah_ex_bmask = uint32_t(ftb_.ah_ex_tage_.nbanks - 1);
    uint8_t ah1_ex_tage_busy[EX_TN] = {};
    uint8_t ah1_ex_tage_busy_w[2][EX_TN] = {};
    uint8_t ah1_itt_busy[ITT_MAX_EXT] = {};
    if (t.t2_tage_wp.valid) {
      for (int k = 0; k < EX_TN; k++) {
        if ((t.t2_tage_wp.tbl_wr_mask >> k) & 1u) {
          const uint8_t bbit = static_cast<uint8_t>(1u << (t.t2_tage_wp.tbl_idx[k] & ah_ex_bmask));
          const uint8_t tw = t.t2_tage_wp.tbl_way[k] & 1u;
          ah1_ex_tage_busy_w[tw][k] |= bbit;
          ah1_ex_tage_busy[k] |= bbit;
        }
      }
    }
    for (int k = 0; k < ITT_MAX_EXT; k++) {
      if ((t.t2_itt_wp.wr_mask >> k) & 1u) {
        ah1_itt_busy[k] |= static_cast<uint8_t>(1u << (t.t2_itt_wp.idx[k] & uint32_t(BPU_AH1_BANKS - 1)));
      }
    }

    // ---- Step 2: S0 1RW SRAM reads (u_ftb1 + SC + BackTAGE), S1 latch -> S2 FF, A0 Ahead reads ----
    uint32_t ftb1_rd_mask = 0;
    const bool ftb1_spec_read = !in.refetch && in.icache_read_ready;
    const bool s0_late_rd = !in.refetch && in.icache_read_ready && !s3_ovr_ff;
    if (ftb1_spec_read) {
      ftb1_rd_mask |= 1u << s2_bank_of_w(static_cast<uint32_t>(s0_pc_start >> SLOT_SHIFT));
    }
    // S1: Main FTB1 tag match + PURE FF latch of S0-launched SC & BackTAGE SRAM Q!
    if (s1_valid) {
      ftb_.s1_match_set(s1_base, n.s1_ftb_set, n.ftb_raw);
      if (n.R[1].valid && need_self0_copy) {
        n.ftb_raw.self0_v = true;
        n.ftb_raw.self0_pipe = self0_ah_copy;
      }
      if (n.s1_sc_raw.valid) n.s2_sc_raw = n.s1_sc_raw;
      else n.s2_sc_raw.valid = false;
      if (n.s1_bt_raw.valid) n.s2_bt_raw = n.s1_bt_raw;
      else n.s2_bt_raw.valid = false;
    } else {
      n.ftb_raw.ftb_hit = false;
      n.ftb_raw.ftb_meta.hit = false;
      n.s2_sc_raw.valid = false;
      n.s2_bt_raw.valid = false;
    }
    // S0: launch synchronous 1RW SRAM reads from pure FFs (pc_q, spec_q)
    if (ftb1_spec_read) {
      ftb_.s0_read_set(s0_pc_start, n.s1_ftb_set);
    }
    if (s0_late_rd) {
      t.s0_late_rd_busy = true;
      const CompactSc::ReadIdx sc_ix = ftb_.sc_.make_idx(
          static_cast<uint32_t>(s0_pc_start >> SLOT_SHIFT),
          s0_sc_fh_start, s0_cghr_start, s0_bw_start, s0_imli_start, s0_blk_lht_start);
      ftb_.sc_.read_s0(sc_ix, n.s1_sc_raw);
      const BackTageIdx bt_ix = make_btage_index(s0_pc_start, s0_bt_fh_start);
      ftb_.back_tage_.read_s0(bt_ix, n.s1_bt_raw);
    } else {
      n.s1_sc_raw.valid = false;
      n.s1_bt_raw.valid = false;
    }

    if (s0_launched) {
      const FtbBlkIdx ah_ix = BpuFtb::make_ahead_index(s0_ah_base, 0, s0_ah_ex_fh);
      const ExTageIdx ah_ex_ix = make_ahead_ex_tage_index(s0_ah_base, 0, s0_ah_ex_fh, ftb_.ah_ex_tage_.S);
      uint8_t ah1_t_sup0 = 0, ah1_t_sup1 = 0, ah1_i_sup = 0;
      for (int k = 0; k < EX_TN; k++) {
        const uint32_t bk0 = ah_ex_ix.idx[k] & ah_ex_bmask;
        const uint32_t bk1 = ah_ex_ix.idx1[k] & ah_ex_bmask;
        if ((ah1_ex_tage_busy_w[0][k] >> bk0) & 1u) ah1_t_sup0 |= static_cast<uint8_t>(1u << k);
        else { ah1_ex_tage_busy_w[0][k] |= static_cast<uint8_t>(1u << bk0); ah1_ex_tage_busy[k] |= static_cast<uint8_t>(1u << bk0); }
        if ((ah1_ex_tage_busy_w[1][k] >> bk1) & 1u) ah1_t_sup1 |= static_cast<uint8_t>(1u << k);
        else { ah1_ex_tage_busy_w[1][k] |= static_cast<uint8_t>(1u << bk1); ah1_ex_tage_busy[k] |= static_cast<uint8_t>(1u << bk1); }
      }
      for (int k = 0; k < ITT_MAX_EXT; k++) {
        const uint32_t bk = ah_ix.itt_idx[k] & uint32_t(BPU_AH1_BANKS - 1);
        if ((ah1_itt_busy[k] >> bk) & 1u) ah1_i_sup |= static_cast<uint8_t>(1u << k);
        else ah1_itt_busy[k] |= static_cast<uint8_t>(1u << bk);
      }
      ftb_.ahead_read_tage_itt_ways(s0_ah_base, s0_ah_ex_fh, n.ah_pipe.raw, ah1_t_sup0, ah1_t_sup1, ah1_i_sup);
      ftb_.aftb_.read_set(s0_ah_base, n.ah_pipe.aftb_set);
    }
    for (int k = 0; k < EX_TN; k++) t.ah1_ex_tbl_busy[k] = ah1_ex_tage_busy[k];

    // 1-bank 1RW AFTB write buffer arbitration (Prediction Always Wins: drain head when !s0_launched)
    if (n.aftb_wb_n > 0) {
      if (!s0_launched) {
        t.do_aftb_wr = true;
        t.aftb_wr_set = n.aftb_wrbuf[0].set;
        t.aftb_wr_way = n.aftb_wrbuf[0].way;
        t.aftb_wr_ent = n.aftb_wrbuf[0].ent;
        t.st_aftb_wr_done = true;
      } else {
        t.st_aftb_wr_conflict = true;
      }
    }

    // ---- Step 3: Main FTB 1-entry write buffer & 2-cycle 1RW false-branch clear FSM ----
    auto arbitrate_ftb_wb = [](const FtbWrBuf &old_wb, bool new_v, uint32_t new_s, uint8_t new_w, const FtbEnt &new_e,
                               uint32_t &rd_mask, uint32_t bank_mask,
                               bool &do_wr, FtbWrBuf &wr_out, FtbWrBuf &next_wb) {
      FtbWrBuf nw{};
      nw.valid = new_v; nw.set = new_s; nw.way = new_w; nw.ent = new_e;
      do_wr = false;
      if (old_wb.valid) {
        const uint32_t obk = old_wb.set & bank_mask;
        if (((rd_mask >> obk) & 1u) == 0) {
          do_wr = true;
          wr_out = old_wb;
          rd_mask |= (1u << obk);
        }
      }
      if (new_v) next_wb = nw;
      else if (old_wb.valid && !do_wr) next_wb = old_wb;
      else next_wb = FtbWrBuf{};
    };

    arbitrate_ftb_wb(n.ftb1_wb, t.cp.valid && t.cp.ftb1_wr, t.cp.ftb1_s, t.cp.ftb1_way, t.cp.ftb1_ent,
                     ftb1_rd_mask, uint32_t(BPU_FTB1_BANKS - 1),
                     t.do_ftb1_wr, t.ftb1_wr, t.next_ftb1_wb);

    const bool new_clr = in.pd.valid && in.pd.nb_valid && pd_have;
    const pc_t new_clr_base = pd_rec.base;
    const pc_t new_clr_pc = in.pd.nb_pc;
    if (new_clr) {
      t.do_clr_ftb0 = true;
      t.clr_ftb0_base = new_clr_base;
      t.clr_ftb0_pc = new_clr_pc;
    }
    if (n.clr_t1_v || n.clr_pend_v || new_clr) {
      const bool clr_car = (n.clr_t1_pc + SLOT_BYTES == n.clr_t1_base);
      const bool clr_vok = clr_car || (n.clr_t1_pc >= n.clr_t1_base);
      const uint32_t clr_off = clr_car ? 0u : static_cast<uint32_t>((n.clr_t1_pc - n.clr_t1_base) >> SLOT_SHIFT);
      const uint32_t t1_set = ftb_.ftb1_.index(n.clr_t1_base);
      const uint16_t t1_tg = ftb_.ftb1_.tag(n.clr_t1_base);
      const uint32_t t1bk = t1_set & uint32_t(BPU_FTB1_BANKS - 1);
      bool c_hit = false;
      uint8_t c_way = 0;
      FtbEnt c_ent{};
      if (n.clr_t1_v && clr_vok) {
        for (int w = 0; w < FTB_S1_W; w++) {
          if (!c_hit && n.clr_t1_set[w].valid && n.clr_t1_set[w].tag == t1_tg) {
            c_hit = true;
            c_way = static_cast<uint8_t>(w);
            c_ent = n.clr_t1_set[w];
            bool s_any = false;
            for (int k = 0; k < FTB_SLOTS; k++) {
              if (c_ent.s[k].valid && c_ent.s[k].offset == clr_off) {
                c_ent.s[k] = FtbSlot{};
                if (clr_off == 0) c_ent.carried = false;
              } else if (c_ent.s[k].valid) s_any = true;
            }
            if (!s_any) { c_ent.valid = false; c_ent.carried = false; }
          }
        }
      }
      const bool new_ftb_wr = t.cp.valid && t.cp.ftb1_wr;
      const bool clr_wr_fire = n.clr_t1_v && !t.do_ftb1_wr && !new_ftb_wr && (((ftb1_rd_mask >> t1bk) & 1u) == 0) && c_hit;
      if (clr_wr_fire) {
        t.do_clr_wr = true;
        t.clr_wr_set = t1_set;
        t.clr_wr_tg = t1_tg;
        t.clr_wr_way = c_way;
        t.clr_wr_ent = c_ent;
      }
      t.next_clr_t1_v = n.clr_t1_v && c_hit && !clr_wr_fire;
      bool clr_consumed = false;
      const pc_t cbase = n.clr_pend_v ? n.clr_pend_base : new_clr_base;
      const pc_t cpc = n.clr_pend_v ? n.clr_pend_pc : new_clr_pc;
      const uint32_t cset = ftb_.ftb1_.index(cbase);
      const uint32_t cbk = cset & uint32_t(BPU_FTB1_BANKS - 1);
      if (!t.next_clr_t1_v && (n.clr_pend_v || new_clr)) {
        if ((((ftb1_rd_mask >> cbk) & 1u) == 0) && !(clr_wr_fire && (cbk == t1bk))) {
          t.do_clr_rd = true;
          t.clr_rd_set = cset;
          t.clr_rd_base = cbase;
          t.clr_rd_pc = cpc;
          t.next_clr_t1_v = true;
          clr_consumed = true;
        }
      }
      if (new_clr && !(clr_consumed && !n.clr_pend_v)) {
        t.next_clr_pend_v = true;
        t.next_clr_pend_base = new_clr_base;
        t.next_clr_pend_pc = new_clr_pc;
      } else if (n.clr_pend_v && !clr_consumed) {
        t.next_clr_pend_v = true;
        t.next_clr_pend_base = n.clr_pend_base;
        t.next_clr_pend_pc = n.clr_pend_pc;
      }
    }

    // ---- Step 4: Architectural history/RAS (1 block/cycle) & 1-entry T0 handoff (EXP-109) ----
    if (in.arch_taken_valid) {
      for (int i = 0; i < hsym_; i++) n.arch.push((in.arch_hsym >> i) & 1);
    }
    if (in.arch_ras_op == 1) n.aras.push(in.arch_ras_val);
    else if (in.arch_ras_op == 2) n.aras.pop();
    if (in.train_valid) {
      const uint8_t ty = in.train_br_type;
      const bool taken = (ty != BR_NONCTL) && in.train_actual_dir;
      if (ty == BR_DIRECT) {
        ScHistHelpers::push_scalar(n.arch_cghr, n.arch_bw_hist, n.arch_imli, taken, in.train_target < in.train_pc);
      }
      if (ty != BR_NONCTL && ft.brq_n < FTB_BRQ_N) {
        FtbBrqEnt &q = ft.brq[(ft.brq_h + ft.brq_n) % FTB_BRQ_N];
        q.blk_id = in.train_blk_id; q.pc = in.train_pc; q.is_rvc = in.train_is_rvc;
        q.type = ty; q.actual_dir = taken; q.pred_dir = in.train_pred_dir;
        q.target = in.train_target;
        ft.brq_n++;
      }
    }
    // 2-bank (even/odd) 1RW u_rec pre-read for next cycle's T0 handoff (write-priority on S3 ftb_rec_v)
    if (ft.brq_n > 0) {
      const uint16_t next_id = ft.brq[ft.brq_h].blk_id;
      const bool conflict = t.ftb_rec_v && ((next_id & 1u) == (t.ftb_rec.id & 1u));
      n.brq_rd_v = !conflict;
    } else {
      n.brq_rd_v = false;
    }
  }

  void commit(const Txn &t, bool next_rf_valid, S3StatDelta &sd) {
    // Pure 1RW read-priority u_rf_rec[256] + single-write-port 2-bank 1RW u_rec[512]
    if (t.rec_v && !next_rf_valid) rec_[t.rec.id & 255] = t.rec;
    if (t.ftb_rec_v) ftb_rec_[t.ftb_rec.id & (FTB_REC_N - 1)] = t.ftb_rec;
    if (t.st_eval) sd.eval_blks++;
    if (t.st_s3_ovr) sd.s3_ovr++;
    if (t.st_s2_ovr) sd.s2_ovr++;
    if (t.st_bt_flip) sd.bt_flip++;
    if (t.st_sc_flip) sd.sc_flip++;
    if (t.st_loop_flip) sd.loop_flip++;
    if (t.st_s0_issued) sd.s0_issued++;
    if (t.st_s0_ah_v) sd.s0_ah_v++;
    if (t.st_s0_ah_cold) sd.s0_ah_cold++;
    if (t.st_s0_uftb_hit) sd.s0_uftb_hit++;
    if (t.st_s0_ah_cold_uhit) sd.s0_ah_cold_uhit++;
    if (t.st_s0_aftb_hit) sd.s0_aftb_hit++;
    if (t.st_s0_aftb_only) sd.s0_aftb_only++;
    if (t.st_s0_both_miss) sd.s0_both_miss++;
    if (t.st_s0_aftb_false_hit) sd.s0_aftb_false_hit++;
    if (t.st_s1_ovr) sd.s1_ovr++;
    if (t.st_s2_ovr_miss) sd.s2_ovr_miss++;
    if (t.st_s2_ovr_hit) sd.s2_ovr_hit++;
    if (t.st_aftb_wr_done) sd.aftb_wr_done++;
    if (t.st_aftb_wr_conflict) sd.aftb_wr_conflict++;

    // Snapshot T0 1RW SRAM read BEFORE T1/commit writes (read/write are bank-disjoint by construction)
    if (t.do_clr_rd) {
      for (int w = 0; w < FTB_S1_W; w++) st_.clr_t1_set[w] = ftb_.ftb1_.e[t.clr_rd_set * FTB_S1_W + w];
      st_.clr_t1_base = t.clr_rd_base;
      st_.clr_t1_pc = t.clr_rd_pc;
    }
    // ---- Compact 2-Slot uFTB (32x8w) W0/C0 pre-decode -> W1/C1/RD apply (EXCL3 4-tier 2b-SRRIP) ----
    auto apply_rd_rrpv = [](uint8_t cur_r, bool ah_cold, bool aftb_hit) -> uint8_t {
      // 4-tier 2b-RRPV: 0=ah_cold VIP, 1=AFTB-miss VIP, 2=fresh FF, 3=redundant AFTB-hit victim
      if (ah_cold) return 0;
      if (!aftb_hit) return (cur_r == 0) ? 0 : 1;
      return (cur_r == 0) ? 0 : 3; // protect dual-use ah_cold(0), demote redundant non-cold to victim(3)
    };
    State::UftbW1Pipe w1_d;
    w1_d.fire = false;
    if (st_.uftb_wr_q.valid) {
      const uint32_t wr_s = ftb_.ftb0_.index(st_.uftb_wr_q.base);
      const uint16_t wr_tg = ftb_.ftb0_.tag(st_.uftb_wr_q.base);
      bool v_cur[FTB_S0_W];
      uint16_t t_cur[FTB_S0_W];
      uint8_t r_cur[FTB_S0_W];
      for (int w = 0; w < FTB_S0_W; w++) {
        v_cur[w] = ftb_.ftb0_.e[wr_s * FTB_S0_W + w].valid;
        t_cur[w] = ftb_.ftb0_.e[wr_s * FTB_S0_W + w].tag;
        r_cur[w] = ftb_.ftb0_.rrpv[wr_s * FTB_S0_W + w];
      }
      if (st_.uftb_c1_q.fire && st_.uftb_c1_q.kill_way && st_.uftb_c1_q.set == wr_s) {
        v_cur[st_.uftb_c1_q.way] = false;
      }
      if (st_.uftb_rd_q.valid && st_.uftb_rd_q.set == wr_s) {
        r_cur[st_.uftb_rd_q.way] = apply_rd_rrpv(r_cur[st_.uftb_rd_q.way], st_.uftb_rd_q.ah_cold, st_.uftb_rd_q.aftb_hit);
      }
      if (st_.uftb_w1_q.fire && st_.uftb_w1_q.set == wr_s) {
        v_cur[st_.uftb_w1_q.way] = true;
        t_cur[st_.uftb_w1_q.way] = st_.uftb_w1_q.tag;
        if (st_.uftb_w1_q.rrpv_age_delta > 0) {
          for (int w = 0; w < FTB_S0_W; w++) {
            r_cur[w] = static_cast<uint8_t>(std::min<int>(3, int(r_cur[w]) + int(st_.uftb_w1_q.rrpv_age_delta)));
          }
        }
        r_cur[st_.uftb_w1_q.way] = st_.uftb_w1_q.ins_rrpv;
      }
      bool hit_f = false, inv_f = false;
      uint8_t sel_w = 0;
      uint8_t age_delta = 0;
      for (int w = 0; w < FTB_S0_W; w++) if (!inv_f && !v_cur[w]) { inv_f = true; sel_w = static_cast<uint8_t>(w); }
      for (int w = 0; w < FTB_S0_W; w++) if (!hit_f && v_cur[w] && t_cur[w] == wr_tg) { hit_f = true; sel_w = static_cast<uint8_t>(w); }

      const bool is_cold_prio = st_.uftb_wr_q.is_ah_cold;
      const uint8_t base_ins_rrpv = is_cold_prio ? 0u : 2u;
      uint8_t new_rrpv = base_ins_rrpv;

      if (!hit_f && !inv_f) {
        uint8_t max_r = 0;
        for (int w = 0; w < FTB_S0_W; w++) if (r_cur[w] > max_r) max_r = r_cur[w];
        age_delta = static_cast<uint8_t>(3u - max_r);
        for (int w = 0; w < FTB_S0_W; w++) {
          if (r_cur[w] + age_delta >= 3) { sel_w = static_cast<uint8_t>(w); break; }
        }
      } else if (hit_f) {
        if (!is_cold_prio && !st_.uftb_wr_q.is_fastfill) {
          new_rrpv = r_cur[sel_w];
        } else {
          new_rrpv = st_.uftb_wr_q.has_taken ? std::min<uint8_t>(r_cur[sel_w], base_ins_rrpv) : r_cur[sel_w];
        }
      }

      FtbEnt ex_buf{};
      const FtbEnt *existing_ptr = nullptr;
      if (hit_f) {
        if (st_.uftb_w1_q.fire && st_.uftb_w1_q.set == wr_s && st_.uftb_w1_q.way == sel_w) {
          existing_ptr = &st_.uftb_w1_q.ent;
        } else {
          ex_buf = ftb_.ftb0_.e[wr_s * FTB_S0_W + sel_w];
          if (st_.uftb_c1_q.fire && st_.uftb_c1_q.set == wr_s && st_.uftb_c1_q.way == sel_w) {
            if (st_.uftb_c1_q.kill_way) ex_buf.valid = false;
            for (int k = 0; k < FTB_SLOTS; k++) if ((st_.uftb_c1_q.smask >> k) & 1u) ex_buf.s[k].valid = false;
            if (st_.uftb_c1_q.kill_car) ex_buf.carried = false;
          }
          existing_ptr = &ex_buf;
        }
      }
      FtbEnt u{};
      bool skip_wr = false;
      const bool any_v = BpuFtb::build_uftb_ent(
          st_.uftb_wr_q.ent, wr_tg, existing_ptr,
          true, st_.uftb_wr_q.pref_off, st_.uftb_wr_q.has_taken, u, skip_wr);
      w1_d.fire = any_v && !skip_wr && (hit_f || st_.uftb_wr_q.has_taken);
      w1_d.set = wr_s;
      w1_d.way = sel_w;
      w1_d.tag = wr_tg;
      w1_d.ent = u;
      w1_d.ins_rrpv = new_rrpv;
      w1_d.rrpv_age_delta = age_delta;
    }
    State::UftbC1Pipe c1_d;
    c1_d.fire = false;
    if (st_.uftb_clr_q.valid) {
      const uint32_t clr_s = ftb_.ftb0_.index(st_.uftb_clr_q.base);
      const uint16_t clr_tg = ftb_.ftb0_.tag(st_.uftb_clr_q.base);
      auto get_eff_ent = [&](int w) -> FtbEnt {
        if (st_.uftb_w1_q.fire && st_.uftb_w1_q.set == clr_s && st_.uftb_w1_q.way == w) {
          return st_.uftb_w1_q.ent;
        }
        FtbEnt e = ftb_.ftb0_.e[clr_s * FTB_S0_W + w];
        if (st_.uftb_c1_q.fire && st_.uftb_c1_q.set == clr_s && st_.uftb_c1_q.way == w) {
          if (st_.uftb_c1_q.kill_way) e.valid = false;
          for (int k = 0; k < FTB_SLOTS; k++) if ((st_.uftb_c1_q.smask >> k) & 1u) e.s[k].valid = false;
          if (st_.uftb_c1_q.kill_car) e.carried = false;
        }
        return e;
      };
      bool clr_f = false;
      uint8_t clr_w = 0;
      FtbEnt ce{};
      for (int w = 0; w < FTB_S0_W; w++) {
        const FtbEnt e = get_eff_ent(w);
        if (!clr_f && e.valid && e.tag == clr_tg) { clr_f = true; clr_w = static_cast<uint8_t>(w); ce = e; }
      }
      uint8_t smask = 0;
      bool any_rem = false;
      if (clr_f) {
        for (int k = 0; k < FTB_SLOTS; k++) {
          if (ce.s[k].valid && ce.s[k].offset == st_.uftb_clr_q.off) smask |= static_cast<uint8_t>(1u << k);
          else if (ce.s[k].valid) any_rem = true;
        }
      }
      c1_d.fire = clr_f && (smask != 0);
      c1_d.set = clr_s;
      c1_d.way = clr_w;
      c1_d.smask = smask;
      c1_d.kill_way = !any_rem;
      c1_d.kill_car = !any_rem || (st_.uftb_clr_q.off == 0);
    }
    if (st_.uftb_c1_q.fire) {
      const uint8_t cw = st_.uftb_c1_q.way;
      if (!(st_.uftb_w1_q.fire && st_.uftb_w1_q.set == st_.uftb_c1_q.set && st_.uftb_w1_q.way == cw)) {
        FtbEnt &e = ftb_.ftb0_.e[st_.uftb_c1_q.set * FTB_S0_W + cw];
        if (st_.uftb_c1_q.kill_way) e.valid = false;
        for (int k = 0; k < FTB_SLOTS; k++) if ((st_.uftb_c1_q.smask >> k) & 1u) e.s[k].valid = false;
        if (st_.uftb_c1_q.kill_car) e.carried = false;
      }
    }
    if (st_.uftb_rd_q.valid) {
      uint8_t &rv = ftb_.ftb0_.rrpv[st_.uftb_rd_q.set * FTB_S0_W + st_.uftb_rd_q.way];
      rv = apply_rd_rrpv(rv, st_.uftb_rd_q.ah_cold, st_.uftb_rd_q.aftb_hit);
    }
    if (st_.uftb_w1_q.fire) {
      if (st_.uftb_w1_q.rrpv_age_delta > 0) {
        for (int w = 0; w < FTB_S0_W; w++) {
          uint8_t &rv = ftb_.ftb0_.rrpv[st_.uftb_w1_q.set * FTB_S0_W + w];
          rv = static_cast<uint8_t>(std::min<int>(3, int(rv) + int(st_.uftb_w1_q.rrpv_age_delta)));
        }
      }
      ftb_.ftb0_.rrpv[st_.uftb_w1_q.set * FTB_S0_W + st_.uftb_w1_q.way] = st_.uftb_w1_q.ins_rrpv;
      ftb_.ftb0_.e[st_.uftb_w1_q.set * FTB_S0_W + st_.uftb_w1_q.way] = st_.uftb_w1_q.ent;
    }

    if (t.cp.valid) ftb_.apply_commit_ftb_meta(t.cp);
    ftb_.apply_tage_itt_plans(t.t2_tage_wp, t.t2_itt_wp);
    ftb_.back_tage_.apply_plan_1bank(t.t2_bt_wp, t.s0_late_rd_busy, sd.bt_wb_enq, sd.bt_wb_drop, sd.bt_wb_wr);
    ftb_.sc_.step_rmw(t.next_sc_upd, t.s0_late_rd_busy,
                      sd.rmw_enq, sd.rmw_drop, sd.rmw_rd, sd.rmw_wr, sd.s0_idle, sd.s0_busy);
    if (t.loop_cm_v) {
      ftb_.loop_.commit_branch(t.loop_cm_ev.pc, t.loop_cm_ev.ty, t.loop_cm_ev.actual_dir, t.loop_cm_ev.pred_dir);
    }
    if (t.do_loop_refetch) ftb_.loop_.on_refetch();
    else if (t.s3_loop_upd_v) ftb_.loop_.apply_s3(t.s3_loop_upd);

    if (t.do_ftb1_wr) ftb_.apply_ftb1_write(t.ftb1_wr.set, t.ftb1_wr.way, t.ftb1_wr.ent);
    if (t.do_clr_wr) ftb_.apply_ftb1_clr_write(t.clr_wr_set, t.clr_wr_tg, t.clr_wr_way, t.clr_wr_ent);
    // 1-bank 1RW AFTB write execution (when !s0_launched) + registered S2->S3 aftb_enq_q enqueue into WrBuf=4
    {
      if (t.do_aftb_wr && st_.aftb_wb_n > 0) {
        ftb_.aftb_.write_way(t.aftb_wr_set, t.aftb_wr_way, t.aftb_wr_ent);
        for (int i = 0; i + 1 < int(st_.aftb_wb_n); i++) {
          st_.aftb_wrbuf[i] = st_.aftb_wrbuf[i + 1];
        }
        st_.aftb_wb_n--;
        st_.aftb_wrbuf[st_.aftb_wb_n] = State::AftbWrReq{};
      }
      const State::AftbEnqPipe rq = st_.aftb_enq_q;
      if (rq.valid) {
        sd.aftb_wr_enq++;
        sd.aftb_ff_enq++;
        uint8_t w = 0;
        if (!ftb_.aftb_.wrb.lookup(rq.set, rq.tag, w)) {
          if (rq.hit) w = rq.way;
          else if (rq.inv_v) w = rq.inv_way;
          else w = ftb_.aftb_.plru.victim(rq.set);
        }
        if (rq.ent.valid) {
          ftb_.aftb_.wrb.insert(rq.set, rq.tag, w);
          ftb_.aftb_.plru.touch(rq.set, w);
        }
        bool coalesced = false;
        for (int i = 0; i < int(st_.aftb_wb_n); i++) {
          if (st_.aftb_wrbuf[i].set == rq.set && (st_.aftb_wrbuf[i].way == w || st_.aftb_wrbuf[i].tag == rq.tag)) {
            st_.aftb_wrbuf[i].tag = rq.tag;
            st_.aftb_wrbuf[i].way = w;
            st_.aftb_wrbuf[i].ent = rq.ent;
            coalesced = true;
            break;
          }
        }
        if (!coalesced) {
          if (int(st_.aftb_wb_n) < AFTB_WRBUF) {
            st_.aftb_wrbuf[st_.aftb_wb_n++] = State::AftbWrReq{true, rq.set, rq.tag, w, rq.ent};
          } else {
            sd.aftb_wr_drop++;
          }
        }
      }
      if (t.aftb_ff_req.valid) st_.aftb_enq_q = t.aftb_ff_req;
      else st_.aftb_enq_q.valid = false;
    }
    ftb_.ah_ex_tage_.try_rst(t.ah1_ex_tbl_busy);

    st_.uftb_rd_q.valid = t.uftb_rd_hit;
    st_.uftb_rd_q.ah_cold = t.uftb_rd_ah_cold;
    st_.uftb_rd_q.aftb_hit = t.uftb_rd_aftb_hit;
    st_.uftb_rd_q.set = t.uftb_rd_set;
    st_.uftb_rd_q.way = t.uftb_rd_way;

    if (w1_d.fire) st_.uftb_w1_q = w1_d;
    else st_.uftb_w1_q.fire = false;
    if (c1_d.fire) st_.uftb_c1_q = c1_d;
    else st_.uftb_c1_q.fire = false;
    if (t.cp.valid) {
      st_.uftb_wr_q.valid = true;
      st_.uftb_wr_q.base = t.cp.ev.start;
      st_.uftb_wr_q.ent = t.cp.ftb1_ent;
      st_.uftb_wr_q.has_taken = t.cp.ev_has_taken && !t.cp_rc_ah_v;
      st_.uftb_wr_q.is_fastfill = false;
      st_.uftb_wr_q.is_ah_cold = !t.cp_rc_ah_v;
      st_.uftb_wr_q.pref_off = (t.cp.ev.nbr > 0) ? t.cp.ev.br[0].offset : 0;
    } else if (t.do_fast_ftb0) {
      st_.uftb_wr_q.valid = true;
      st_.uftb_wr_q.base = t.fast_ftb0_base;
      st_.uftb_wr_q.ent = t.fast_ftb0_ent;
      st_.uftb_wr_q.has_taken = true;
      st_.uftb_wr_q.is_fastfill = true;
      st_.uftb_wr_q.is_ah_cold = t.fast_ftb0_ah_cold;
      st_.uftb_wr_q.pref_off = t.fast_ftb0_pref_off;
    } else {
      st_.uftb_wr_q.valid = false;
    }
    st_.uftb_clr_q.valid = false;
    if (t.do_clr_ftb0) {
      const bool ccar = (t.clr_ftb0_pc + SLOT_BYTES == t.clr_ftb0_base);
      const bool cvok = ccar || (t.clr_ftb0_pc >= t.clr_ftb0_base);
      if (cvok) {
        st_.uftb_clr_q.valid = true;
        st_.uftb_clr_q.base = t.clr_ftb0_base;
        st_.uftb_clr_q.off = ccar ? 0u : static_cast<uint8_t>(((t.clr_ftb0_pc - t.clr_ftb0_base) >> SLOT_SHIFT) & 0xfu);
      }
    }

    if (t.next_ftb1_wb.valid) st_.ftb1_wb = t.next_ftb1_wb;
    else st_.ftb1_wb.valid = false;
    st_.clr_t1_v = t.next_clr_t1_v;
    st_.clr_pend_v = t.next_clr_pend_v;
    st_.clr_pend_base = t.next_clr_pend_base;
    st_.clr_pend_pc = t.next_clr_pend_pc;
    if (t.next_train_pipe.valid) st_.train_pipe = t.next_train_pipe;
    else st_.train_pipe.valid = false;
    if (t.next_tage_upd.valid) st_.tage_upd_q = t.next_tage_upd;
    else st_.tage_upd_q.valid = false;
    if (t.next_itt_upd.valid) st_.itt_upd_q = t.next_itt_upd;
    else st_.itt_upd_q.valid = false;
    if (t.next_bt_upd.valid) st_.bt_upd_q = t.next_bt_upd;
    else st_.bt_upd_q.valid = false;
  }
};

}  // namespace bpuf
