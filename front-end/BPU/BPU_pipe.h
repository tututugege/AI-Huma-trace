#pragma once
// Single-set unified 2-Ahead block branch predictor (fe-2ahead).
// Matches rtl/frontend/bpu/ cycle-for-cycle (rtl/docs/modules/bpu.md).
//
//   A0 / A1         2-Ahead read: the block issued in S0 launches the 2-way 6-table Ahead ExBlockTage + 4-table Ahead ITT read
//                   keyed by itself (A0); the raw result is registered (A1) and selects the directions / ITT target of the block
//                   issued two S0 issues later.
//   S0 (0 bubble)   uFTB (256 = 64x4 FF) lookup with the A1 directions / ITT target; pushes spec hist/RAS.
//   S1 (1 bubble)   Exact-PC Main FTB 1RW SRAM read (u_ftb1, 2 banks); self0: an A0 read keyed by this block itself
//                   is reused when the block has no 2-Ahead read of its own.
//   S2 (2 bubbles)  Final evaluation & override (same-cycle S0 re-issue, BPU_FAST_OVR); writes Unified FTQ-64,
//                   rec_[256] & ftb_rec_[512]; uFTB FastFill on a Main-FTB-hit taken block the uFTB missed.
//   Train           1-branch/cycle commit queue; T0 pops the record, T1 (one register later) writes via ftb_rec meta + WRBypass + PLRU.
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

constexpr int MAIN_LAT = 2;     // S0 -> S1 (1RW SRAM read) -> S2 (final eval/override)
inline int cfg_pair() { return 1; }
constexpr int PQ = 64;          // PTAB checkpoint records
constexpr int HR_BITS = 256;    // circular global-history ring (covers max history EX_GHR_LEN[5] = 178)
constexpr uint32_t HR_MASK = HR_BITS - 1u;

struct HistRing {
  uint64_t bits[HR_BITS / 64] = {};
  uint32_t head = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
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

struct Ckpt {
  pc_t base = 0;
  uint32_t head = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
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
  bool rvc = false, carried = false;
  bool dir[FW] = {};
  PredMeta meta;
};

struct Blk {
  bool valid = false, sq = false;
  bool ah_v = false, ah_hit = false;
  pc_t ah_key_base = 0;
  pc_t prev_base = 0;
  uint16_t ah_key_ex_fh[EX_FH_K][EX_TN] = {};
  pc_t base = 0, bnd = 0;
  S0Guess g;
  Ckpt ck;
  BpuFtb::AhDirIttOut ah_dir_itt{};
  BpuFtb::AhMeta ah_meta{};
};

struct RecP { Ckpt ck; pc_t base = 0; uint16_t id = 0; uint8_t epoch = 0; bool valid = false; };

struct Decision {
  bool valid = false, ovr = false, s2_ah_self0 = false;
  uint8_t squash_n = 0;
  const Blk *blk = nullptr;
  MainOut out;
  BpuFtb::S2Meta s2_meta{};
  BpuFtb::AhMeta s2_ah_meta{};
};

// MODULE front.core.bpu_pipe
//   CONTRACT comb_front  in: in.global_refetch in.global_reset in.in.ctrl in.in.redirect in.in.train in.pipe_dec in.rd.q  out: out.bpu_can_run out.bpu_output out.bpu_seq_txn out.pmu_l1_ovr out.pmu_ptab_stall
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
    FtbEnt s1_ftb_set[FTB_S1_W]{}; // S0-launched Main FTB1 SRAM read output, matched in S1
    FtbRaw ftb_raw;                // S1-matched Main FTB1 entry registered for S2
    bool replay_pending = false;
    FtbAhPipe ah_pipe;     // A0: 2-Ahead read launched this cycle
    FtbAhPipe ah_a1_raw;   // A1: registered A0 result, used by the next S0 issue
    FtbTrkState ftb_trk;
    HistRing spec, arch;
    RasQ sras;
    RasC aras;
    // 1-entry pending Main FTB write buffer (prediction reads always win the 1RW banks)
    FtbWrBuf ftb1_wb{};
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
    // T1 -> T2 ExTAGE / ITT / uFTB write pipeline registers (bpu_ftb_arrays.sv)
    BpuFtb::TageUpdPipe tage_upd_q{};
    BpuFtb::IttUpdPipe itt_upd_q{};
    struct UftbWrPipe {
      bool valid = false;
      pc_t base = 0;
      FtbEnt ent{};
      bool has_taken = false;
    } uftb_wr_q{};
    // W0/C0 pre-decoded uFTB write & clear pipeline registers (matches bpu_uftb.sv btbx_u256_opt bit-for-bit)
    struct UftbClrPipe {
      bool valid = false;
      pc_t base = 0;
      uint8_t off = 0;
    } uftb_clr_q{};
    struct UftbW1Pipe {
      bool fire = false;
      uint32_t set = 0;
      uint8_t woh = 0;
      uint16_t tag = 0;
      FtbEnt ent{};
      uint8_t plru = 0;
    } uftb_w1_q{};
    struct UftbC1Pipe {
      bool fire = false;
      uint32_t set = 0;
      uint8_t woh = 0;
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
    BpuFtb::TageUpdPipe next_tage_upd{};
    BpuFtb::IttUpdPipe next_itt_upd{};
    bool do_ftb1_wr = false;
    FtbWrBuf ftb1_wr{};
    FtbWrBuf next_ftb1_wb{};
    bool do_clr_ftb0 = false;
    pc_t clr_ftb0_base = 0, clr_ftb0_pc = 0;
    bool do_fast_ftb0 = false;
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
      cp = BpuFtb::CommitPlan{};
      t2_tage_wp = ExBlockTage::WritePlan{};
      t2_itt_wp = BlockItt::WritePlan{};
      next_tage_upd = BpuFtb::TageUpdPipe{};
      next_itt_upd = BpuFtb::IttUpdPipe{};
      do_ftb1_wr = false;
      next_ftb1_wb = FtbWrBuf{};
      do_clr_ftb0 = do_fast_ftb0 = do_clr_wr = do_clr_rd = false;
      next_clr_t1_v = false;
      next_clr_pend_v = false;
      next_train_pipe = TrainPipeEnt{};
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

  // Same-Page Line-Straddle 2-Fetch: full 32B block (16 halfwords), truncating only at 4KB page boundary.
  static pc_t block_bnd(pc_t base) {
    const pc_t mask = ~static_cast<pc_t>(4096u - 1u);
    const pc_t plus = base + FW * SLOT_BYTES;
    return (base & mask) != (plus & mask) ? (plus & mask) : plus;
  }

  static Ckpt take_ckpt(const HistRing &h, const RasQ &r) {
    Ckpt c;
    c.head = h.head;
    std::memcpy(c.ex_fh, h.ex_fh, sizeof(c.ex_fh));
    c.ras_tosr = r.tosr; c.ras_tosw = r.tosw; c.ras_cnt = r.cnt; c.ras_top = r.top();
    return c;
  }

  static void restore(const Ckpt &c, HistRing &h, RasQ &r) {
    h.head = c.head;
    std::memcpy(h.ex_fh, c.ex_fh, sizeof(h.ex_fh));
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

  static bool disagree(const MainOut &o, const S0Guess &g) {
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
    restore(rc.ck, n.spec, n.sras);
    const bool tk = (in.rf_type == BR_DIRECT) ? (in.refetch_address != in.rf_pc + ilen_of(in.rf_is_rvc)) : true;
    const uint8_t nb = tk ? hsym_ : 0, bs = tk ? hist_sym(in.rf_pc, in.refetch_address) : 0;
    const uint8_t rop = br_call(in.rf_type) ? 1 : (in.rf_type == BR_RET ? 2 : 0);
    hp("REPAIR", in.rf_pc, in.refetch_address, nb, bs);
    push_bits(nb, bs, rop, in.rf_pc + ilen_of(in.rf_is_rvc), n.spec, n.sras);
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
                           bool ah_self0 = false, pc_t prev_base = 0) {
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
    // A block is cut only at a taken branch or its boundary, never at a predicted-taken / actually-not-taken branch:
    // the old prediction here came from the S2 ExBlockTage of the two-set predictor, which the single-set design never
    // trained (always not taken), so dropping it keeps the warm-up result unchanged.
    const bool taken = (ty != BR_NONCTL) && dir;
    if (ty != BR_NONCTL && ft.nbr < FW) {
      FtbTrkBr &b = ft.br[ft.nbr++];
      b.offset = off; b.carried = false; b.is_rvc = rvc; b.type = ty;
      b.actual_dir = taken; b.pred_dir = false; b.alt_pred = false; b.pcpn = TN; b.target = target;
    }
    push_arch(n.arch, pc, taken, target, ty);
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
  void warm_finish() { (*stp_).spec = (*stp_).arch; (*stp_).sras = RasQ::from_commit((*stp_).aras); }

  BpuPipe() { reset(); }
  void comb_cycle(const InputPayload &in, const Decision &d, OutputPayload &out) { comb(in, d, out, txn_d_); txn_d_valid_ = true; }
  void seq(bool next_rf_valid = false) { if (txn_d_valid_) commit(txn_d_, next_rf_valid); txn_d_valid_ = false; }

  void dump_hist(uint32_t c) const {
    auto fhash = [](const HistRing &h) { uint64_t x = 1469598103934665603ull; for (int k = 0; k < EX_FH_K; k++) for (int i = 0; i < EX_TN; i++) x = (x ^ h.ex_fh[k][i]) * 1099511628211ull; return x; };
    auto recent = [](const HistRing &h) { uint64_t x = 0; for (int k = 0; k < 64; k++) x |= uint64_t(h.back(k)) << k; return x; };
    std::fprintf(stderr, "H c=%u sr=%016llx sf=%016llx ar=%016llx af=%016llx\n", c, (unsigned long long)recent(st_.spec), (unsigned long long)fhash(st_.spec), (unsigned long long)recent(st_.arch),
                 (unsigned long long)fhash(st_.arch));
  }

  static constexpr int depth() { return MAIN_LAT; }
  uint8_t hold_n() const { return ((*stp_).R[0].valid && (*stp_).R[0].sq) ? 1 : 0; }

  void reset() {
    for (auto &r : rec_) r.valid = false;
    for (auto &r : ftb_rec_) r.valid = false;
    ftb_.reset();
    st_ = State{};
  }

  void decide(bool refetch, Decision &d) const {
    d.valid = d.ovr = d.s2_ah_self0 = false;
    d.squash_n = 0;
    const Blk &b = (*stp_).R[MAIN_LAT - 1];
    if (refetch || !b.valid) return;
    d.valid = true;
    d.blk = &b;
    ftb_.s2_select(b.base, b.bnd, (*stp_).ftb_raw, b.ah_v, b.ah_dir_itt, b.ah_meta, b.ck.ex_fh,
                   b.ck.ras_cnt, b.ck.ras_top, d.out, &d.s2_meta, &d.s2_ah_meta, &d.s2_ah_self0);
    d.ovr = disagree(d.out, b.g);
    if (d.ovr) d.squash_n = (*stp_).R[0].valid ? 1 : 0;
  }

  void comb(const InputPayload &in, const Decision &d, OutputPayload &out, Txn &t) {
    out = {};
    t.clear();
    State &n = st_;
    const uint16_t seq0 = n.blk_seq;
    const uint8_t epoch0 = n.epoch;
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
    const FtbAhPipe old_ah_a0 = n.ah_pipe;
    const FtbAhPipe old_ah_a1_raw = n.ah_a1_raw;

    auto s0_issue = [&](pc_t pc) {
      Blk &b = n.R[0];
      b = Blk{};
      b.base = pc;
      b.bnd = block_bnd(b.base);
      b.prev_base = n.prev_base;
      // A1 (the read launched two issues ago) gives this block's directions / ITT target
      const FtbAhPipe &ah_src = old_ah_a1_raw;
      b.ah_v = ah_src.valid;
      b.ah_key_base = ah_src.key_base;
      std::memcpy(b.ah_key_ex_fh, ah_src.key_ex_fh, sizeof b.ah_key_ex_fh);
      if (ah_src.valid) {
        ftb_.ahead_dir_itt_select(b.base, n.spec.ex_fh, ah_src, b.ah_dir_itt, &b.ah_meta, b.prev_base, false);
      }
      b.g = ftb_.s0_lookup_with_ah<S0Guess>(b.base, b.bnd, b.ah_dir_itt, n.sras.cnt, n.sras.top());
      b.ah_hit = b.g.hit && b.ah_v;

      b.ck = take_ckpt(n.spec, n.sras);
      b.ck.base = b.base;
      b.ck.ah_v = b.ah_v;
      b.ck.ah_key_base = b.ah_key_base;
      b.valid = true;
      b.sq = n.R[1].valid;
      hp("S0", b.base, b.g.next, b.g.nbits, b.g.bits);
      push_bits(b.g.nbits, b.g.bits, b.g.ras_op, b.g.ras_val, n.spec, n.sras);

      n.ah_a1_raw = old_ah_a0;          // A0 -> A1
      n.ah_a1_raw.path_bit = b.base != block_bnd(old_ah_a0.key_base);
      launch_a0(b.base, b.ck.ex_fh);    // A0 keyed by this block

      n.pc = b.g.next;
      n.prev_base = b.base;
      out.icache_read_valid = true;
      out.fetch_address = b.base;
    };

    if (d.valid) {
      if (n.pq_n < PQ) { n.pq[(n.pq_h + n.pq_n) % PQ] = d.blk->ck; n.pq_n++; }
      out.PTAB_write_enable = true;
      out.out_pred_base_pc = d.blk->base;
      for (int i = 0; i < FW; i++) out.out_pred_dir[i] = d.out.dir[i];
      out.meta = d.out.meta;
      out.predict_next_fetch_address = d.out.next;
      t.rec_v = true;
      t.rec.ck = d.blk->ck; t.rec.base = d.blk->base; t.rec.id = seq0; t.rec.epoch = epoch0; t.rec.valid = true;
      t.ftb_rec_v = true;
      fill_ftb_rec(t.ftb_rec, seq0, d.blk->base, d.blk->ck,
                   d.blk->ah_v, d.blk->ah_key_base, d.blk->ah_key_ex_fh,
                   d.s2_meta, d.s2_ah_meta, d.s2_ah_self0, d.blk->prev_base);
      // uFTB FastFill: Main FTB hit, uFTB missed, taken -> mirror the entry into the uFTB now (not at commit)
      if (d.s2_meta.ftb.hit && !d.blk->g.hit && d.out.taken) {
        t.do_fast_ftb0 = true;
        t.fast_ftb0_base = d.blk->base;
        t.fast_ftb0_ent = d.s2_meta.ftb.ent;
      }
      for (int i = 0; i < FW; i++) out.meta.blk_id[i] = seq0;
      n.blk_seq = seq0 + 1;
    }

    const Blk s1_blk = n.R[0];  // registered S1 block matching S0-launched Main FTB1 read this cycle
    const Blk s2_blk = n.R[MAIN_LAT - 1];  // registered last-stage block evaluated by decide() before R shifts!
    const pc_t s0_pc_start = n.pc;
    n.R[1] = n.R[0];
    n.R[0].valid = false;

    auto clear_R = [&] { for (int i = 0; i < MAIN_LAT; i++) n.R[i].valid = false; };
    if (in.refetch) {
      clear_R();
      n.replay_pending = false;
      n.ah_pipe.valid = false;
      n.ah_a1_raw.valid = false;
      n.pc = in.refetch_address;
      n.prev_base = 0;
      if (in.refetch_pd && in.pd.valid && in.pd.flush && pd_have) {
        restore(pd_rec, n.spec, n.sras);
        hp("PDFIX", 0, 0, in.pd.nbits, in.pd.bits);
        push_bits(in.pd.nbits, in.pd.bits, in.pd.ras_op, in.pd.ras_val, n.spec, n.sras);
      } else if (!(in.rf_valid && repair_blk(in, n))) {
        hp("RARCH", in.rf_pc, in.refetch_address, 0, 0);
        n.spec = n.arch; n.sras = RasQ::from_commit(n.aras); n.epoch = epoch0 + 1;
      }
      n.pq_n = 0;
    } else if (d.ovr) {
      // S2 override, same cycle (BPU_FAST_OVR): restore to the S2 block, push its corrected outcome, redirect S0,
      // and re-launch the A0 read keyed by the S2 block
      clear_R();
      n.ah_a1_raw.valid = false;
      const pc_t s0_pc_before_redirect = n.pc;
      uint16_t s0_fh_before_redirect[EX_FH_K][EX_TN];
      std::memcpy(s0_fh_before_redirect, n.spec.ex_fh, sizeof s0_fh_before_redirect);
      restore(s2_blk.ck, n.spec, n.sras);
      hp("OVR", 0, d.out.next, d.out.nbits, d.out.bits);
      push_bits(d.out.nbits, d.out.bits, d.out.ras_op, d.out.ras_val, n.spec, n.sras);
      n.pc = d.out.next;
      n.prev_base = s2_blk.base;
      // Let the ordinary read proceed electrically. Its result is squashed.
      if (in.icache_read_ready) launch_a0(s0_pc_before_redirect, s0_fh_before_redirect);
      n.ah_pipe.valid = false;
      n.replay_pending = true;
      n.ah_pipe.key_base = s2_blk.base;
      std::memcpy(n.ah_pipe.key_ex_fh, s2_blk.ck.ex_fh, sizeof n.ah_pipe.key_ex_fh);
    } else if (n.replay_pending) {
      // Single read port. Give the redirected issue priority, replay only in an idle slot.
      n.replay_pending = false;
      if (in.icache_read_ready) s0_issue(n.pc);
      else launch_a0(old_ah_a0.key_base, old_ah_a0.key_ex_fh);
    } else {
      t.pmu_ptab_stall = !in.icache_read_ready;
      if (in.icache_read_ready) s0_issue(n.pc);
    }

    // ---- Step 1: T0 pops one branch from the commit queue into the T0 -> T1 register; T1 builds the write plan ----
    FtbTrkState &ft = n.ftb_trk;
    TrainPipeEnt pop_ent{};
    const bool brq_can_pop = (ft.brq_n > 0) && n.brq_rd_v;
    if (brq_can_pop) {
      const FtbBrqEnt &q = ft.brq[ft.brq_h];
      const FtbBlkRec &rc = ftb_rec_[q.blk_id & (FTB_REC_N - 1)];
      const bool carried = (q.pc + SLOT_BYTES == rc.base);
      const bool valid_rec = rc.valid && rc.id == q.blk_id && (carried || (q.pc >= rc.base && q.pc < block_bnd(rc.base)));
      ft.brq_h = static_cast<uint8_t>((ft.brq_h + 1) % FTB_BRQ_N);
      ft.brq_n--;
      if (valid_rec) {
        FtbTrkBr br{};
        br.offset = carried ? 0 : static_cast<uint8_t>((q.pc - rc.base) >> SLOT_SHIFT);
        br.carried = carried;
        br.is_rvc = q.is_rvc;
        br.type = q.type;
        br.actual_dir = q.actual_dir;
        br.pred_dir = q.pred_dir;
        br.alt_pred = q.alt_pred;
        br.pcpn = q.pcpn;
        br.target = q.target;
        pop_ent.valid = true;
        pop_ent.rc = rc;
        pop_ent.br = br;
        pop_ent.q = q;
      }
    }
    if (n.train_pipe.valid) {
      const auto &e = n.train_pipe;
      ftb_.compute_commit_plan(e.rc, e.br, t.cp);
      t.next_tage_upd = t.cp.tage_upd;
      t.next_itt_upd = t.cp.itt_upd;
      fpr::up(static_cast<uint32_t>(e.q.pc), e.q.actual_dir, e.q.type, static_cast<uint32_t>(e.q.target), e.q.pred_dir,
              e.q.pcpn, e.q.is_rvc, static_cast<uint64_t>(static_cast<uint32_t>(e.rc.base)),
              (static_cast<uint32_t>(e.br.carried) << 4) | static_cast<uint32_t>(e.br.offset));
    }
    t.next_train_pipe = pop_ent;

    // T2: compute ExTAGE / ITT write plans from registered tage_upd_q / itt_upd_q (1-cycle pipeline)
    ftb_.compute_tage_plan(n.tage_upd_q, t.t2_tage_wp);
    ftb_.compute_itt_plan(n.itt_upd_q, t.t2_itt_wp);

    // Per-table 1RW bank masks of the Ahead ExBlockTage / ITT written this cycle (a write wins over a read: the read is suppressed)
    const uint32_t ah_ex_bmask = uint32_t(ftb_.ah_ex_tage_.nbanks - 1);
    uint8_t ah1_ex_tage_busy[EX_TN] = {};
    uint8_t ah1_itt_busy[ITT_MAX_EXT] = {};
    if (t.t2_tage_wp.valid) {
      for (int k = 0; k < EX_TN; k++) {
        if ((t.t2_tage_wp.tbl_wr_mask >> k) & 1u) {
          ah1_ex_tage_busy[k] |= static_cast<uint8_t>(1u << (t.t2_tage_wp.tbl_idx[k] & ah_ex_bmask));
        }
      }
    }
    for (int k = 0; k < ITT_MAX_EXT; k++) {
      if ((t.t2_itt_wp.wr_mask >> k) & 1u) {
        ah1_itt_busy[k] |= static_cast<uint8_t>(1u << (t.t2_itt_wp.idx[k] & uint32_t(BPU_AH1_BANKS - 1)));
      }
    }

    // ---- Step 2: S0 Main FTB1 SRAM read, S1 match -> S2 register, and A0 Ahead ExBlockTage / ITT reads ----
    // Matches bpu.sv ftb1_spec_read = !refetch && icache_read_ready (launched at s0_pc_start before S2 override)
    uint32_t ftb1_rd_mask = 0;
    const bool ftb1_spec_read = !in.refetch && in.icache_read_ready;
    if (ftb1_spec_read) {
      ftb1_rd_mask |= 1u << s2_bank_of_w(static_cast<uint32_t>(s0_pc_start >> SLOT_SHIFT));
    }
    // S1 matches previous cycle's S0 SRAM read against s1_blk.base and registers s2_ftb_*_q
    if (s1_blk.valid) {
      ftb_.s1_match_set(s1_blk.base, n.s1_ftb_set, n.ftb_raw);
      if (n.R[1].valid && !s1_blk.ah_v && old_ah_a0.valid && old_ah_a0.key_base == s1_blk.base) {
        n.ftb_raw.self0_v = true;
        n.ftb_raw.self0_pipe = old_ah_a0;
      }
    } else {
      n.ftb_raw.ftb_hit = false;
      n.ftb_raw.ftb_meta.hit = false;
    }
    // S0 launches synchronous Main FTB1 SRAM read for next cycle's S1
    if (ftb1_spec_read) {
      ftb_.s0_read_set(s0_pc_start, n.s1_ftb_set);
    }

    if (s0_launched) {
      const FtbBlkIdx ah_ix = BpuFtb::make_ahead_index(s0_ah_base, 0, s0_ah_ex_fh);
      const ExTageIdx ah_ex_ix = make_ahead_ex_tage_index(s0_ah_base, 0, s0_ah_ex_fh, ftb_.ah_ex_tage_.S);
      uint8_t ah1_t_sup = 0, ah1_i_sup = 0;
      for (int k = 0; k < EX_TN; k++) {
        const uint32_t bk = ah_ex_ix.idx[k] & ah_ex_bmask;
        if ((ah1_ex_tage_busy[k] >> bk) & 1u) ah1_t_sup |= static_cast<uint8_t>(1u << k);
        else ah1_ex_tage_busy[k] |= static_cast<uint8_t>(1u << bk);
      }
      for (int k = 0; k < ITT_MAX_EXT; k++) {
        const uint32_t bk = ah_ix.itt_idx[k] & uint32_t(BPU_AH1_BANKS - 1);
        if ((ah1_itt_busy[k] >> bk) & 1u) ah1_i_sup |= static_cast<uint8_t>(1u << k);
        else ah1_itt_busy[k] |= static_cast<uint8_t>(1u << bk);
      }
      ftb_.ahead_read_tage_itt(s0_ah_base, s0_ah_ex_fh, n.ah_pipe.raw, ah1_t_sup, ah1_i_sup);
    }
    for (int k = 0; k < EX_TN; k++) t.ah1_ex_tbl_busy[k] = ah1_ex_tage_busy[k];

    // ---- Step 3: Main FTB 1-entry write buffer (only registered wb_v_q arbitrates SRAM; new_ftb_wr enters wb) ----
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
    // 2-cycle 1RW u_ftb1 false-branch clear FSM (matches bpu_ftb_tab.sv g_clr_sram bit-for-bit)
    {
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

    // ---- Step 4: Architectural history/RAS advance & commit push into 16-entry BRQ ----
    for (int i = 0; i < COMMIT_WIDTH; i++) {
      if (!in.in_upd_valid[i]) continue;
      const uint8_t ty = in.in_actual_br_type[i];
      const bool taken = (ty != BR_NONCTL) && in.in_actual_dir[i];
      const pc_t pc = in.in_update_base_pc[i];
      push_arch(n.arch, pc, taken, in.in_actual_targets[i], ty);
      if (br_call(ty)) n.aras.push(pc + ilen_of(in.in_update_is_rvc[i]));
      else if (ty == BR_RET) n.aras.pop();
      if (ty != BR_NONCTL && ft.brq_n < FTB_BRQ_N) {
        FtbBrqEnt &q = ft.brq[(ft.brq_h + ft.brq_n) % FTB_BRQ_N];
        q.blk_id = in.in_blk_id[i]; q.pc = pc; q.is_rvc = in.in_update_is_rvc[i];
        q.type = ty; q.actual_dir = taken; q.pred_dir = in.in_pred_dir[i];
        q.alt_pred = in.in_alt_pred[i]; q.pcpn = in.in_pcpn[i]; q.target = in.in_actual_targets[i];
        ft.brq_n++;
      }
    }
    // 2-bank (even/odd) 1RW u_rec pre-read for next cycle's BRQ head (write-priority on S2 d_valid)
    if (ft.brq_n > 0) {
      const uint16_t next_id = ft.brq[ft.brq_h].blk_id;
      const bool conflict = t.ftb_rec_v && ((next_id & 1u) == (seq0 & 1u));
      n.brq_rd_v = !conflict;
    } else {
      n.brq_rd_v = false;
    }
  }

  void commit(const Txn &t, bool next_rf_valid = false) {
    // Pure 1RW read-priority u_rf_rec[256] (matches bpu.sv u_rf_rec .we(d_valid && !next_rf_valid))
    if (t.rec_v && !next_rf_valid) rec_[t.rec.id & 255] = t.rec;
    if (t.ftb_rec_v) ftb_rec_[t.ftb_rec.id & (FTB_REC_N - 1)] = t.ftb_rec;

    // Snapshot T0 1RW SRAM read BEFORE T1/commit writes (read/write are bank-disjoint by construction)
    if (t.do_clr_rd) {
      for (int w = 0; w < FTB_S1_W; w++) st_.clr_t1_set[w] = ftb_.ftb1_.e[t.clr_rd_set * FTB_S1_W + w];
      st_.clr_t1_base = t.clr_rd_base;
      st_.clr_t1_pc = t.clr_rd_pc;
    }
    // ---- uFTB W0/C0 pre-decode (from pre-clock ftb0_ + W1/C1->W0 bypass) -> W1/C1 apply ----
    State::UftbW1Pipe w1_d{};
    {
      const uint32_t wr_s = ftb_.ftb0_.index(st_.uftb_wr_q.base);
      const uint16_t wr_tg = ftb_.ftb0_.tag(st_.uftb_wr_q.base);
      bool v_cur[FTB_S0_W];
      uint16_t t_cur[FTB_S0_W];
      for (int w = 0; w < FTB_S0_W; w++) {
        v_cur[w] = ftb_.ftb0_.e[wr_s * FTB_S0_W + w].valid;
        t_cur[w] = ftb_.ftb0_.e[wr_s * FTB_S0_W + w].tag;
      }
      uint8_t pb = ftb_.ftb0_.plru.bits[wr_s];
      // C1 -> W0 bypass first, then W1 -> W0 bypass (W1 wins over C1 on same set & way)
      if (st_.uftb_c1_q.fire && st_.uftb_c1_q.kill_way && st_.uftb_c1_q.set == wr_s) {
        for (int w = 0; w < FTB_S0_W; w++) if ((st_.uftb_c1_q.woh >> w) & 1u) v_cur[w] = false;
      }
      if (st_.uftb_w1_q.fire && st_.uftb_w1_q.set == wr_s) {
        for (int w = 0; w < FTB_S0_W; w++) {
          if ((st_.uftb_w1_q.woh >> w) & 1u) { v_cur[w] = true; t_cur[w] = st_.uftb_w1_q.tag; }
        }
        pb = st_.uftb_w1_q.plru;
      }
      const uint8_t vic = ((pb & 1u) == 0) ? ((pb & 2u) ? 1u : 0u) : ((pb & 4u) ? 3u : 2u);
      bool hit_f = false, inv_f = false;
      uint8_t sel_w = vic;
      for (int w = 0; w < FTB_S0_W; w++) if (!inv_f && !v_cur[w]) { inv_f = true; sel_w = static_cast<uint8_t>(w); }
      for (int w = 0; w < FTB_S0_W; w++) if (!hit_f && v_cur[w] && t_cur[w] == wr_tg) { hit_f = true; sel_w = static_cast<uint8_t>(w); }
      bool any_v = false, has_off0 = false;
      FtbEnt u{};
      u.valid = true;
      u.tag = wr_tg;
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (st_.uftb_wr_q.ent.s[k].valid) {
          u.s[k] = st_.uftb_wr_q.ent.s[k];
          if (u.s[k].offset == 0) has_off0 = true;
          any_v = true;
        }
      }
      u.carried = has_off0 && st_.uftb_wr_q.ent.carried;
      w1_d.fire = st_.uftb_wr_q.valid && any_v && (hit_f || st_.uftb_wr_q.has_taken);
      w1_d.set = wr_s;
      w1_d.woh = static_cast<uint8_t>(1u << sel_w);
      w1_d.tag = wr_tg;
      w1_d.ent = u;
      uint8_t pn = pb;
      if (sel_w < 2) { pn |= 1u; if (sel_w == 0) pn |= 2u; else pn &= ~2u; }
      else           { pn &= ~1u; if (sel_w == 2) pn |= 4u; else pn &= ~4u; }
      w1_d.plru = pn;
    }
    State::UftbC1Pipe c1_d{};
    {
      const uint32_t clr_s = ftb_.ftb0_.index(st_.uftb_clr_q.base);
      const uint16_t clr_tg = ftb_.ftb0_.tag(st_.uftb_clr_q.base);
      bool clr_f = false;
      uint8_t clr_w = 0;
      for (int w = 0; w < FTB_S0_W; w++) {
        const FtbEnt &e = ftb_.ftb0_.e[clr_s * FTB_S0_W + w];
        if (!clr_f && e.valid && e.tag == clr_tg) { clr_f = true; clr_w = static_cast<uint8_t>(w); }
      }
      const FtbEnt &ce = ftb_.ftb0_.e[clr_s * FTB_S0_W + clr_w];
      uint8_t smask = 0;
      bool any_rem = false;
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (ce.s[k].valid && ce.s[k].offset == st_.uftb_clr_q.off) smask |= static_cast<uint8_t>(1u << k);
        else if (ce.s[k].valid) any_rem = true;
      }
      c1_d.fire = st_.uftb_clr_q.valid && clr_f && (smask != 0);
      c1_d.set = clr_s;
      c1_d.woh = static_cast<uint8_t>(1u << clr_w);
      c1_d.smask = smask;
      c1_d.kill_way = !any_rem;
      c1_d.kill_car = !any_rem || (st_.uftb_clr_q.off == 0);
    }
    // W1 / C1 array update (W1 wins over C1 on exact same set & way; C1 touches only valid + carried bits)
    if (st_.uftb_c1_q.fire) {
      for (int w = 0; w < FTB_S0_W; w++) {
        if (((st_.uftb_c1_q.woh >> w) & 1u) == 0) continue;
        if (st_.uftb_w1_q.fire && st_.uftb_w1_q.set == st_.uftb_c1_q.set && ((st_.uftb_w1_q.woh >> w) & 1u)) continue;
        FtbEnt &e = ftb_.ftb0_.e[st_.uftb_c1_q.set * FTB_S0_W + w];
        if (st_.uftb_c1_q.kill_way) e.valid = false;
        for (int k = 0; k < FTB_SLOTS; k++) if ((st_.uftb_c1_q.smask >> k) & 1u) e.s[k].valid = false;
        if (st_.uftb_c1_q.kill_car) e.carried = false;
      }
    }
    if (st_.uftb_w1_q.fire) {
      ftb_.ftb0_.plru.bits[st_.uftb_w1_q.set] = st_.uftb_w1_q.plru;
      for (int w = 0; w < FTB_S0_W; w++) {
        if ((st_.uftb_w1_q.woh >> w) & 1u) ftb_.ftb0_.e[st_.uftb_w1_q.set * FTB_S0_W + w] = st_.uftb_w1_q.ent;
      }
    }

    if (t.cp.valid) ftb_.apply_commit_ftb_meta(t.cp);
    ftb_.apply_tage_itt_plans(t.t2_tage_wp, t.t2_itt_wp);
    if (t.do_ftb1_wr) ftb_.apply_ftb1_write(t.ftb1_wr.set, t.ftb1_wr.way, t.ftb1_wr.ent);
    if (t.do_clr_wr) ftb_.apply_ftb1_clr_write(t.clr_wr_set, t.clr_wr_tg, t.clr_wr_way, t.clr_wr_ent);
    ftb_.ah_ex_tage_.try_rst(t.ah1_ex_tbl_busy);

    st_.uftb_w1_q = w1_d;
    st_.uftb_c1_q = c1_d;
    st_.uftb_wr_q.valid = t.cp.valid || t.do_fast_ftb0;
    if (t.cp.valid) {
      st_.uftb_wr_q.base = t.cp.ev.start;
      st_.uftb_wr_q.ent = t.cp.ftb1_ent;
      st_.uftb_wr_q.has_taken = t.cp.ev_has_taken;
    } else if (t.do_fast_ftb0) {
      st_.uftb_wr_q.base = t.fast_ftb0_base;
      st_.uftb_wr_q.ent = t.fast_ftb0_ent;
      st_.uftb_wr_q.has_taken = true;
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

    st_.ftb1_wb = t.next_ftb1_wb;
    st_.clr_t1_v = t.next_clr_t1_v;
    st_.clr_pend_v = t.next_clr_pend_v;
    st_.clr_pend_base = t.next_clr_pend_base;
    st_.clr_pend_pc = t.next_clr_pend_pc;
    st_.train_pipe = t.next_train_pipe;
    st_.tage_upd_q = t.next_tage_upd;
    st_.itt_upd_q = t.next_itt_upd;
  }
};

}  // namespace bpuf
