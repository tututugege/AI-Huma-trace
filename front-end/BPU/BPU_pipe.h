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
constexpr int HR_BITS = BPU_HR_BITS;     // 672-bit linear shift register (480 + 64*3; zero wraparound in 64e FTQ)
constexpr int ARCH_SR_BITS = 480;        // Architectural linear shift register (covers BT_GHR_LEN[3]=480)

struct HistRing {
  static constexpr int SR_WORDS = (HR_BITS + 63) / 64;  // 11 words (64*10 + 32 = 672 bits)
  static constexpr uint64_t SR_TOP_MASK =
      (HR_BITS % 64 == 0) ? ~0ull : ((1ull << (HR_BITS % 64)) - 1ull);
  static constexpr uint32_t SYM_CNT_MASK = 63u;         // 6-bit modulo-64 symbol counter
  static_assert(HR_BITS == 672 && ARCH_SR_BITS == 480, "P0-6 linear SR geometry");

  uint64_t sr[SR_WORDS] = {};            // sr[0] bit 0 = newest (back(0)); linear SR, no circular wraparound
  uint8_t sym_cnt = 0;                   // 6-bit modulo-64 symbol push counter
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  uint16_t sc_fh[SC_GEHL_N] = {};
  uint16_t bt_fh[BT_FH_K][BT_TN] = {};

  bool back(uint32_t k) const {
    return (k < uint32_t(HR_BITS)) ? (((sr[k >> 6] >> (k & 63u)) & 1ull) != 0) : false;
  }
  uint8_t tail8() const { return static_cast<uint8_t>(sr[0] & 0xffu); }
  void mask_to_arch_bits() {
    // Keep bits [479:0] (words 0..6 + low 32 bits of word 7); zero bits [671:480] to match RTL 480b arch_sr_q.
    sr[7] &= 0xffffffffull;
    for (int w = 8; w < SR_WORDS; w++) sr[w] = 0ull;
  }
  void shr_symbols(uint32_t delta, uint8_t phr_tail) {
    const uint32_t sbits = delta * uint32_t(HSYM_BITS);
    if (sbits > 0u) {
      const uint32_t wsh = sbits >> 6;
      const uint32_t bsh = sbits & 63u;
      uint64_t nxt[SR_WORDS] = {};
      for (int w = 0; w < SR_WORDS; w++) {
        const int src = w + int(wsh);
        if (src < SR_WORDS) {
          const uint64_t lo = sr[src] >> bsh;
          const uint64_t hi = (bsh != 0u && (src + 1) < SR_WORDS) ? (sr[src + 1] << (64u - bsh)) : 0ull;
          nxt[w] = lo | hi;
        }
      }
      std::memcpy(sr, nxt, sizeof(sr));
      sr[SR_WORDS - 1] &= SR_TOP_MASK;
    }
    sr[0] = (sr[0] & ~0xffull) | uint64_t(phr_tail);
  }
  // Overlapping PHR update (FH13): shift linear SR left by `sh=3` bits and XOR 8-bit PC-only footprint `fp` into [7:0].
  void push_phr(uint8_t fp, int sh = HSYM_BITS) {
    auto rotl_w = [](uint32_t v, uint32_t s, uint32_t w) -> uint32_t {
      const uint32_t m = (1u << w) - 1u;
      v &= m;
      s %= w;
      return ((v << s) | (v >> (w - s))) & m;
    };
    uint32_t ex_ob[EX_TN][4] = {};
    uint32_t sc_ob[SC_GEHL_N][4] = {};
    uint32_t bt_ob[BT_TN][4] = {};
    for (int i = 0; i < EX_TN; i++) {
      const uint32_t gl = uint32_t(EX_GHR_LEN[i]);
      for (int m = 0; m < sh; m++) ex_ob[i][m] = back(gl - 1u - uint32_t(m)) ? 1u : 0u;
    }
    for (int g = 0; g < SC_GEHL_N; g++) {
      const uint32_t gl = uint32_t(SC_GHR_LEN[g]);
      for (int m = 0; m < sh; m++) sc_ob[g][m] = back(gl - 1u - uint32_t(m)) ? 1u : 0u;
    }
    for (int i = 0; i < BT_TN; i++) {
      const uint32_t gl = uint32_t(BT_GHR_LEN[i]);
      for (int m = 0; m < sh; m++) bt_ob[i][m] = back(gl - 1u - uint32_t(m)) ? 1u : 0u;
    }
    // Shift linear SR left by `sh` bits, mask to HR_BITS, and XOR 8-bit `fp` into newest 8 bits [7:0]
    for (int w = SR_WORDS - 1; w > 0; w--) {
      sr[w] = (sr[w] << sh) | (sr[w - 1] >> (64 - sh));
    }
    sr[0] = (sr[0] << sh) ^ uint64_t(fp);
    sr[SR_WORDS - 1] &= SR_TOP_MASK;
    sym_cnt = static_cast<uint8_t>((uint32_t(sym_cnt) + 1u) & SYM_CNT_MASK);
    // Exact folded history update (short tables L<8 read newest L bits directly; L>=8 use rotl ^ ob ^ fp)
    for (int i = 0; i < EX_TN; i++) {
      const uint32_t gl = uint32_t(EX_GHR_LEN[i]);
      if (gl < 8u) {
        const uint32_t exact = static_cast<uint32_t>(sr[0] & ((1ull << gl) - 1ull));
        for (int k = 0; k < EX_FH_K; k++) ex_fh[k][i] = static_cast<uint16_t>(exact);
      } else {
        for (int k = 0; k < EX_FH_K; k++) {
          const uint32_t len = uint32_t(EX_FH_LEN[k]);
          uint32_t v = rotl_w(ex_fh[k][i], uint32_t(sh), len);
          for (int m = 0; m < sh; m++) v ^= ex_ob[i][m] << ((gl - 1u - uint32_t(m) + uint32_t(sh)) % len);
          v ^= uint32_t(fp);
          ex_fh[k][i] = static_cast<uint16_t>(v);
        }
      }
    }
    for (int g = 0; g < SC_GEHL_N; g++) {
      const uint32_t gl = uint32_t(SC_GHR_LEN[g]);
      if (gl < 8u) {
        sc_fh[g] = static_cast<uint16_t>(sr[0] & ((1ull << gl) - 1ull));
      } else {
        const uint32_t len = uint32_t(SC_FH_LEN);
        uint32_t v = rotl_w(sc_fh[g], uint32_t(sh), len);
        for (int m = 0; m < sh; m++) v ^= sc_ob[g][m] << ((gl - 1u - uint32_t(m) + uint32_t(sh)) % len);
        v ^= uint32_t(fp);
        sc_fh[g] = static_cast<uint16_t>(v);
      }
    }
    for (int i = 0; i < BT_TN; i++) {
      const uint32_t gl = uint32_t(BT_GHR_LEN[i]);
      for (int k = 0; k < BT_FH_K; k++) {
        const uint32_t len = uint32_t(BT_FH_LEN[k]);
        uint32_t v = rotl_w(bt_fh[k][i], uint32_t(sh), len);
        for (int m = 0; m < sh; m++) v ^= bt_ob[i][m] << ((gl - 1u - uint32_t(m) + uint32_t(sh)) % len);
        v ^= uint32_t(fp);
        bt_fh[k][i] = static_cast<uint16_t>(v);
      }
    }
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
  uint8_t sym_cnt = 0;                    // 6-bit modulo-64 symbol counter (replaces 9-bit ring head)
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};    // 6x(11+10) = 126b
  uint16_t sc_fh[SC_GEHL_N] = {};         // sc_fh[0] exact 4b + sc_fh[1..2] 2x9b = 22b
  uint16_t bt_fh[BT_FH_K][BT_TN] = {};    // 4x(10+11) = 84b
  uint16_t cghr = 0;                      // 12b
  uint16_t bw_hist = 0;                   // 10b
  uint8_t imli = 0;                       // 8b
  uint8_t phr_tail = 0;                   // 8b exact G[0..7] for overlapping PHR rollback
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

// Compact 78-bit pre-evaluated B0 redirect-recovery prediction (EXP-122 AAT-Lite, Seznec RR-2825 §6):
//   valid(1) + base_tag(12) + taken(1) + next(38) + slot(4) + type(3) + rvc(1) + carried(1)
//   + hbits(3) + pc_hbits(3) + cghr_n(3) + cghr_bits(4) + sc_br_bwd(4) = 78b.
//   Fits inside existing u_rf_rec[256] 4 x sm12_hsrf_256x140 (463b live + 78b = 541b <= 560b, 0 extra macros!).
struct AatPred {
  bool valid = false;
  uint16_t base_tag = 0;
  bool taken = false;
  pc_t next = 0;
  uint8_t slot = 0;
  uint8_t type = BR_NONCTL;
  bool rvc = false;
  bool carried = false;
  uint8_t hbits = 0;
  uint8_t cghr_n = 0;
  uint8_t cghr_bits = 0;
  uint8_t sc_br_bwd = 0;
};

inline uint16_t aat_base_tag(pc_t pc) {
  const uint32_t w = static_cast<uint32_t>(pc >> SLOT_SHIFT);
  return static_cast<uint16_t>((w ^ (w >> 12) ^ (w >> 24)) & 0xfffu);
}

inline S0Guess aat_pred_to_s0(pc_t base, pc_t bnd, const AatPred &p, uint8_t rcnt, target_addr_t rtop) {
  S0Guess g{};
  g.hit = true;
  g.taken = p.taken;
  g.slot = p.slot;
  g.type = p.type;
  g.rvc = p.rvc;
  g.carried = p.carried;
  g.cghr_n = p.cghr_n;
  g.cghr_bits = p.cghr_bits;
  g.sc_br_bwd = p.sc_br_bwd;
  if (!p.taken) {
    g.next = bnd;
    g.nbits = 0;
    g.bits = 0;
    g.ras_op = 0;
    g.ras_val = 0;
    return g;
  }
  const pc_t bpc = (p.slot == 0 && p.carried)
                       ? (base - SLOT_BYTES)
                       : (base + static_cast<pc_t>(p.slot) * SLOT_BYTES);
  g.nbits = HSYM_BITS;
  g.bits = p.hbits; // FH13: pure PC-only linear PHR footprint (zero target/RAS dependency!)
  if (p.type == BR_RET && rcnt > 0) {
    g.next = rtop;
    g.ras_op = 2;
    g.ras_val = 0;
  } else {
    g.next = sv39_va_roundtrip(p.next);
    if (br_call(p.type)) { g.ras_op = 1; g.ras_val = bpc + ilen_of(p.rvc); }
    else if (p.type == BR_RET) { g.ras_op = 2; g.ras_val = 0; }
    else { g.ras_op = 0; g.ras_val = 0; }
  }
  return g;
}

template <class OutT>
inline AatPred make_aat_pred(pc_t base, const OutT &o) {
  AatPred p{};
  p.valid = true;
  p.base_tag = aat_base_tag(base);
  p.taken = o.taken;
  p.next = o.taken ? sv39_va_roundtrip(o.next) : 0;
  p.slot = o.slot;
  p.type = o.type;
  p.rvc = o.rvc;
  p.carried = o.carried;
  p.hbits = o.taken ? o.bits : 0;
  p.cghr_n = o.cghr_n;
  p.cghr_bits = o.cghr_bits;
  p.sc_br_bwd = o.sc_br_bwd;
  return p;
}

struct Blk {
  bool valid = false, sq = false;
  bool ah_v = false, ah_hit = false, ah_aftb_v = true;
  bool s0_uftb_hit = false, s0_aftb_hit = false, s0_aftb_used = false, s0_g_hit = false;
  bool s0_aat_used = false;
  uint8_t s0_aftb_way = 0;
  bool s0_aftb_inv_v = false;
  uint8_t s0_aftb_inv_way = 0;
  pc_t ah_key_base = 0;
  pc_t prev_base = 0;  // Kept only for s1_m1_ok A0(M-1) matching (MORSL removed)
  uint16_t ah_key_ex_fh[EX_FH_K][EX_TN] = {};
  pc_t base = 0, bnd = 0;
  S0Guess g;
  Ckpt ck;
  BpuFtb::AhDirIttOut ah_dir_itt{};
  BpuFtb::AhMeta ah_meta{};
};

struct RecP {
  Ckpt ck;
  pc_t base = 0;
  uint16_t id = 0;
  uint8_t epoch = 0;
  bool valid = false;
  AatPred aat{};
};

// Registered output of S2-pureFF late evaluation -> pure-FF S3-patch & single-port u_rec / u_rf_rec write!
struct S3Blk {
  bool valid = false, s3_ovr = false, ftb_hit = false, s2_out_taken = false, s2_ah_self0 = false;
  uint16_t rec_id = 0;
  uint8_t epoch = 0;
  uint8_t sc_pred_mask = 0, sc_low_conf_mask = 0x0fu;
  uint16_t can_skip_mask = 0;
  Blk blk{};
  FtbEnt ftb_ent{};
  MainOut s3_out{};
  MainOut s3_late_out{};
  BpuFtb::S2Meta s2_meta{};
  BpuFtb::AhMeta s2_ah_meta{};
  BackTage::Meta bt_meta{};
  LoopPredHw::S2Update lp_upd{};
  bool use_r0_aat = false;
  AatPred r0_aat{};
};

// S2 -> S3 pipelined AAT-Lite Stage 1+2 payload (Wall #1 cut)
struct AatS3Pipe {
  bool valid = false;
  pc_t alt_pc = 0;
  uint16_t alt_ex_fh[EX_FH_K][EX_TN] = {};
  FtbEnt alt_ent{};
  FtbAhPipe ah_m1{};
  uint8_t ob_ras_cnt = 0;
  target_addr_t ob_ras_top = 0;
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
    uint8_t a2_gen = 0;
    sring<Blk, MAIN_LAT> R{};
    S3Blk R_s3{};
    // S0-launched 1RW SRAM outputs latched in S1 (pure FF) -> consumed in S2-pureFF via 0-copy ShiftRing!
    sring<CompactSc::Raw, 2> sc_raw{};  // [0]=s1_sc_raw, [1]=s2_sc_raw
    sring<BackTage::Raw, 2> bt_raw{};   // [0]=s1_bt_raw, [1]=s2_bt_raw
    cowref<FtbEnt, FTB_S1_W> s1_ftb_set{};  // CoW ref to S0-launched Main FTB1 SRAM read set, matched in S1
    uint16_t s1_ftb_tags[FTB_S1_W] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
    FtbRaw ftb_raw;                // S1-matched Main FTB1 entry registered for S2
    bool replay_pending = false;
    sring<FtbAhPipe, 2> ah_ring{}; // [0]=A0 (ah_pipe), [1]=A1 (ah_a1_raw), 0-copy shift on S0 issue
    FtbAhPipe &ah_pipe() { return ah_ring[0]; }
    const FtbAhPipe &ah_pipe() const { return ah_ring[0]; }
    FtbAhPipe &ah_a1_raw() { return ah_ring[1]; }
    const FtbAhPipe &ah_a1_raw() const { return ah_ring[1]; }
    FtbTrkState ftb_trk;
    HistRing spec, arch;
    uint16_t spec_cghr = 0, arch_cghr = 0;
    uint16_t spec_bw_hist = 0, arch_bw_hist = 0;
    uint8_t spec_imli = 0, arch_imli = 0;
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
    // EXP-122 AAT-Lite & OVR_B1 pure-FF pipeline state (0 extra SRAM macros!)
    bool ah_a1_hold_b1 = false;     // 1-FF hold of ah_a1_raw across B0 after s2_ovr so B1 stays 3-block ahead warm
    bool ah_a0_preloaded = false;   // A0 already preloaded at cycle T (sc_patch), do not clobber on replay stall
    AatPred rf_b0_pred_q{};         // Pure-FF latched AaT/AaN prediction for cold B0
    bool s2_ah_m1_v = false;        // S1->S2 latched ah_m1 (A0 of M-1) for pure-FF S2 AAT-Lite eval
    FtbAhPipe s2_ah_m1{};
    // S2->S3 AAT-Lite pipeline register + 1-entry S4 u_rf_rec write buffer (Wall #1 cut)
    AatS3Pipe aat_s3{};
    bool s2_ovr_aat_en = false;
    RecP r_s4_rf{};
    // 32x2w (64-entry) pure-FF cold-B0 AAT cache for rf_s0_go (Wall #2A cut: 0 u_ftb0 on refetch!)
    static constexpr int RF_CACHE_SETS = 16;
    static constexpr int RF_CACHE_WAYS = 2;
    AatPred rf_b0_cache[RF_CACHE_SETS][RF_CACHE_WAYS]{};
    uint8_t rf_b0_lru[RF_CACHE_SETS]{};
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
  RecP rec_[FTB_RF_REC_N];

  static pc_t block_bnd(pc_t base) {
    const pc_t mask = ~static_cast<pc_t>(4096u - 1u);
    const pc_t plus = base + FW * SLOT_BYTES;
    return (base & mask) != (plus & mask) ? (plus & mask) : plus;
  }

  static Ckpt take_ckpt(const HistRing &h, const RasQ &r, uint16_t cghr, uint16_t bw_hist, uint8_t imli) {
    Ckpt c;
    c.sym_cnt = h.sym_cnt;
    std::memcpy(c.ex_fh, h.ex_fh, sizeof(c.ex_fh));
    std::memcpy(c.sc_fh, h.sc_fh, sizeof(c.sc_fh));
    std::memcpy(c.bt_fh, h.bt_fh, sizeof(c.bt_fh));
    c.cghr = cghr;
    c.bw_hist = bw_hist;
    c.imli = imli;
    c.phr_tail = h.tail8();
    c.ras_tosr = r.tosr; c.ras_tosw = r.tosw; c.ras_cnt = r.cnt; c.ras_top = r.top();
    return c;
  }

  static void restore(const Ckpt &c, HistRing &h, RasQ &r, uint16_t &cghr, uint16_t &bw_hist, uint8_t &imli) {
    const uint32_t delta = (uint32_t(h.sym_cnt) - uint32_t(c.sym_cnt)) & HistRing::SYM_CNT_MASK;
    h.shr_symbols(delta, c.phr_tail);
    h.sym_cnt = c.sym_cnt;
    std::memcpy(h.ex_fh, c.ex_fh, sizeof(h.ex_fh));
    std::memcpy(h.sc_fh, c.sc_fh, sizeof(h.sc_fh));
    std::memcpy(h.bt_fh, c.bt_fh, sizeof(h.bt_fh));
    cghr = c.cghr;
    bw_hist = c.bw_hist;
    imli = c.imli;
    r.tosr = c.ras_tosr; r.tosw = c.ras_tosw; r.cnt = c.ras_cnt;
  }

  static void push_bits(uint8_t nbits, uint8_t bits, uint8_t rop, target_addr_t rval, HistRing &h, RasQ &r) {
    if (nbits > 0) h.push_phr(bits, nbits);
    if (rop == 1) r.push(rval); else if (rop == 2) r.pop();
  }

  static void push_arch(HistRing &a, pc_t pc, bool taken, pc_t tgt, uint8_t ty) {
    if (ty == BR_NONCTL || !taken) return;
    a.push_phr(hist_sym(pc, tgt), hsym_);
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

  bool repair_blk(const InputPayload &in, State &n) const;

  static void ftb_emit_warm(FtbTrkState &ft, BpuFtb &ftb);

  static void fill_ftb_rec(FtbBlkRec &dst, uint16_t id, pc_t base, const Ckpt &ck,
                           bool ah_v, pc_t ah_key_base, const uint16_t ah_key_ex_fh[EX_FH_K][EX_TN],
                           const BpuFtb::S2Meta &s2m, const BpuFtb::AhMeta &ahm,
                           bool ah_self0,
                           uint8_t sc_pm, uint8_t sc_lm, const BackTage::Meta &btm);

 public:
  void warm_commit(pc_t pc, uint8_t ty, bool dir, pc_t target, bool rvc);
  void warm_finish();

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

  void dump_hist(uint32_t c) const;

  static constexpr int depth() { return MAIN_LAT; }
  uint8_t hold_n() const { return ((*stp_).R[0].valid && (*stp_).R[0].sq) ? 1 : 0; }
  uint8_t eff_hold_n(const Decision &d) const {
    const uint8_t base = hold_n();
    return (d.sc_ovr && d.squash_n > base) ? d.squash_n : base;
  }
  bool pd_must_wait(uint32_t pd_idx, uint32_t s2_idx, const Decision &d) const {
    return d.sc_patch && (pd_idx == ((s2_idx - 1u) & (FTQ_SIZE - 1u)));
  }

  void reset();

  void decide(bool refetch, Decision &d) const;

  void comb(const InputPayload &in, const Decision &d, OutputPayload &out, Txn &t);

  void commit(const Txn &t, bool next_rf_valid, S3StatDelta &sd);
};

}  // namespace bpuf
