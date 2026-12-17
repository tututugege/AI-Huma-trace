#pragma once
// Timing-safe, macro-compact S0-rd -> S1-latch -> S2-pureFF -> S3-patch Statistical Corrector (c2_pack8_blklht).
//
// SMIC 12nm 9T HS 1RW RF physical mapping (8 macros total, 100% 1-Bank 1RW Predict-Always-Wins):
//   - Fused 3x4w Bias (Bias + BiasSK + BiasBK): 1 x sm12_hsrf_512x72_wm (512 sets x 3 x 4w x 5b = 60b/row <= 72b)
//   - 6 x Feature tables (G0, G1, G2, C0, I0, BlkLHT0): 6 x sm12_hsrf_256x64_wm (512 sets x 4 slots x 5b packed 2 cols/row = 40b/row <= 64b)
//   - 1 x BW table (BW0): 1 x sm12_hsrf_256x64_wm (256 sets x 2w(tp=0/1) x 4 slots x 5b = 40b/row <= 64b)
//   - Block-LHT: 64 x 10b FF array indexed by block PC (undo on S2/S3 override via 10b s0_blk_lht per stage; 0 640b snapshots!)
//   - 5-bit static counters ([-16, 15], 0 wt_*_q) -> uniform 10-term adder tree in S2-pureFF!
//   - Training: 1-Bank 1RW Predict-Always-Wins + bounded RMW commit queue + 2-bit/slot S2 pre-filter (0 u_sc_meta, 0 WRBypass CAMs).
#include "config.h"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace bpuf {

constexpr int SC_GEHL_N = 3;
constexpr int SC_FH_LEN = 9;
constexpr int SC_GHR_LEN[SC_GEHL_N] = {4, 10, 40};  // G0(L=4 -> exact 4b!), G1(L=10 -> 9b), G2(L=40 -> 9b)
constexpr uint16_t SC_CGHR_MASK = 0xfffu;            // 12-bit conditional GHR (exact for C0 len=12)
constexpr uint16_t SC_BW_MASK = 0x3ffu;              // 10-bit backward taken history
constexpr int SC_BLKLHT_N = BPU_SC_BLKLHT_N;         // 64 x 10b FF block-indexed LHT
constexpr int SC_BLKLHT_BITS = BPU_SC_BLKLHT_B;
constexpr uint16_t SC_BLKLHT_MASK = (1u << SC_BLKLHT_BITS) - 1u;

struct ScBlkLhtArr {
  uint16_t e[SC_BLKLHT_N] = {};
};

struct ScHistHelpers {
  static inline uint32_t blk_lht_idx(uint32_t base_w) {
    return (base_w ^ (base_w >> 6)) & uint32_t(SC_BLKLHT_N - 1);
  }
  static inline void push_scalar(uint16_t &cghr, uint16_t &bw_hist, uint8_t &imli, bool tk, bool bwd) {
    cghr = uint16_t(((uint32_t(cghr) << 1) | uint32_t(tk)) & SC_CGHR_MASK);
    bw_hist = uint16_t(((uint32_t(bw_hist) << 1) | uint32_t(tk && bwd)) & SC_BW_MASK);
    if (bwd) {
      if (!tk) imli = 0;
      else if (imli < 255) imli++;
    }
  }
  static inline void push_blk_lht(ScBlkLhtArr &lht, uint32_t base_w, bool tk) {
    const uint32_t idx = blk_lht_idx(base_w);
    lht.e[idx] = uint16_t(((lht.e[idx] << 1) | uint16_t(tk)) & SC_BLKLHT_MASK);
  }
  static inline void push_blk(ScBlkLhtArr &lht, uint32_t base_w, uint8_t n, uint8_t dirs, uint8_t bwd_b,
                              uint16_t &cghr, uint16_t &bw_h, uint8_t &imli) {
    for (int i = 0; i < n; i++) {
      const bool tk = ((dirs >> i) & 1u) != 0;
      push_scalar(cghr, bw_h, imli, tk, ((bwd_b >> i) & 1u) != 0);
      push_blk_lht(lht, base_w, tk);
    }
  }
};

struct CompactSc {
  static constexpr int SLOTS = 4;
  static constexpr int TBL_N = 10;  // 3 fused bias (1 macro) + 7 feature tables (7 macros) = 8 macros
  static constexpr int MAX_WAYS = 4;
  static constexpr int UPD_N = 128;
  static constexpr int RMW_Q_N = BPU_SC_RMW_Q;
  static constexpr int CTR_LO = -(1 << (BPU_SC_CTR_BITS - 1));      // -16
  static constexpr int CTR_HI = (1 << (BPU_SC_CTR_BITS - 1)) - 1;   // +15
  static constexpr int INIT_UPD_TH = 16 << 3;
  static constexpr int MIN_THRES = 4;

  static constexpr int T_BIAS   = 0;
  static constexpr int T_BIASSK = 1;
  static constexpr int T_BIASBK = 2;
  static constexpr int T_G0     = 3;
  static constexpr int T_G1     = 4;
  static constexpr int T_G2     = 5;
  static constexpr int T_C0     = 6;
  static constexpr int T_BW0    = 7;
  static constexpr int T_I0     = 8;
  static constexpr int T_L0     = 9;

  static inline bool is_bias_tbl(int t) { return t <= T_BIASBK; }
  static inline bool is_bw_tbl(int t)   { return t == T_BW0; }

  // Counter arrays:
  //   - Bias tables (0..2): slot 0 only (block-shared 512x4w x 3 tables x 5b = 60b/row in 1x 512x72_wm)
  //   - Non-bias tables (3..9): 512x1w (4 slots packed) or BW0 256x2w (4 slots packed) -> 1x 256x64_wm each
  int8_t tbl[TBL_N][SLOTS][MAX_WAYS][512] = {};
  int updateThreshold = 16 << 3;
  int8_t pUpdateThreshold[UPD_N] = {};
  int8_t firstH = 0, secondH = 0;

  struct ReadIdx {
    uint32_t w = 0;
    uint16_t set[TBL_N] = {};
  };

  struct RawSlot {
    int8_t bias[4] = {}, biasSK[4] = {}, biasBK[4] = {};
    int8_t bw[2] = {};
    int8_t w[TBL_N] = {};
  };

  struct Raw {
    bool valid = false;
    RawSlot s[SLOTS];
  };

  struct UpdReq {
    bool valid = false;
    bool real_dir = false;
    bool tage_pred = false;
    bool prov_hit = false;
    bool alt_pred = false;
    int slot = 0;
    uint8_t prov_cnt = 0, base_cnt = 1;
    uint8_t bway[3] = {};
    ReadIdx ix{};
  };

  struct RmwRdReg {
    bool valid = false;
    UpdReq req{};
    int8_t w_read[TBL_N] = {};
  };

  struct WritePlan {
    bool valid = false;
    bool do_upd_secondH = false, secondH_up = false;
    bool do_upd_firstH = false, firstH_up = false;
    bool do_upd_tables = false, sc_wrong = false;
    int slot = 0;
    uint32_t iupd = 0, wr_mask = 0;
    uint16_t set[TBL_N] = {};
    uint8_t way[TBL_N] = {};
    int8_t new_val[TBL_N] = {};
  };

  // Bounded 1RW RMW commit queue + 1-hot 3-stage pure-FF RMW pipeline (Read -> Latch 50b -> Compute -> Write)
  UpdReq rmw_q[RMW_Q_N]{};
  uint8_t rmw_q_h = 0, rmw_q_n = 0;
  RmwRdReg rmw_rd_q{};
  RmwRdReg rmw_cmp_q{};
  WritePlan rmw_wb_q{};

  static inline void ctr_upd(int8_t &v, bool up, int lo, int hi) {
    if (up) { if (v < hi) v++; }
    else if (v > lo) v--;
  }
  static inline int8_t sat_upd(int8_t v, bool up) {
    const int nv = int(v) + (up ? 1 : -1);
    return int8_t(nv > CTR_HI ? CTR_HI : (nv < CTR_LO ? CTR_LO : nv));
  }
  static inline uint32_t g_index(uint32_t pcw, uint64_t hist, int len, uint32_t mask) {
    const uint64_t bh = hist & ((1ULL << len) - 1ULL);
    return uint32_t(uint64_t(pcw) ^ bh ^ (bh >> 8) ^ (bh >> 16)) & mask;
  }
  static inline void conf_of(bool ph, uint8_t pc, uint8_t bc, bool &lo, bool &med, bool &hi) {
    if (ph) {
      const int a = std::abs(2 * (int(pc) - 4) + 1);
      lo = (a == 1); med = (a == 5); hi = (a >= 7);
    } else {
      lo = (bc == 1 || bc == 2); med = !lo; hi = false;
    }
  }
  static inline void bias_ways_of(bool tp, bool ph, uint8_t pc, uint8_t bc, bool ap,
                                  uint8_t &w0, uint8_t &w1, uint8_t &w2, bool &lo, bool &med, bool &hi) {
    conf_of(ph, pc, bc, lo, med, hi);
    const bool ad = (ap != tp);
    w0 = uint8_t((uint32_t(lo && ad) << 1) | uint32_t(tp));
    w1 = uint8_t((uint32_t(hi) << 1) | uint32_t(tp));
    w2 = uint8_t((uint32_t(ad) << 1) | uint32_t(tp));
  }

  void init() {
    const int8_t iv_b[4]   = {int8_t(CTR_LO), int8_t(CTR_HI), -1, 0};
    const int8_t iv_sk[4]  = {int8_t(CTR_LO / 4), int8_t(CTR_HI / 4), int8_t(CTR_LO), int8_t(CTR_HI)};
    const int8_t iv_bk4[4] = {int8_t(CTR_LO / 2), int8_t(CTR_HI / 2), -1, 0};
    for (int t = 0; t < TBL_N; t++) {
      for (int sl = 0; sl < SLOTS; sl++) {
        for (int w = 0; w < MAX_WAYS; w++) {
          if (t == T_BIAS) {
            for (int j = 0; j < 512; j++) tbl[t][sl][w][j] = iv_b[w & 3];
          } else if (t == T_BIASSK) {
            for (int j = 0; j < 512; j++) tbl[t][sl][w][j] = iv_sk[w & 3];
          } else if (t == T_BIASBK) {
            for (int j = 0; j < 512; j++) tbl[t][sl][w][j] = iv_bk4[w & 3];
          } else {
            for (int j = 0; j < 512; j++) tbl[t][sl][w][j] = (j & 1) ? 0 : -1;
          }
        }
      }
    }
    updateThreshold = INIT_UPD_TH;
    std::memset(pUpdateThreshold, 0, sizeof pUpdateThreshold);
    firstH = secondH = 0;
    rmw_q_h = rmw_q_n = 0;
    for (auto &e : rmw_q) e = UpdReq{};
    rmw_rd_q = RmwRdReg{};
    rmw_cmp_q = RmwRdReg{};
    rmw_wb_q = WritePlan{};
  }

  ReadIdx make_idx(uint32_t w, const uint16_t sc_fh[SC_GEHL_N], uint16_t cghr,
                   uint16_t bw_hist, uint8_t imli, uint16_t blk_lht) const {
    ReadIdx ix{};
    ix.w = w;
    const uint16_t brow = uint16_t((w ^ (w >> 2)) & 511u);
    ix.set[T_BIAS] = ix.set[T_BIASSK] = ix.set[T_BIASBK] = brow;
    for (int g = 0; g < SC_GEHL_N; g++) {
      ix.set[T_G0 + g] = uint16_t((w ^ (w >> 9) ^ uint32_t(sc_fh[g])) & 511u);
    }
    ix.set[T_C0]  = uint16_t(g_index(w, cghr, 12, 511u));
    ix.set[T_BW0] = uint16_t(g_index(w, bw_hist, 10, 255u));
    ix.set[T_I0]  = uint16_t((w ^ uint32_t(imli) ^ (uint32_t(imli) << 4)) & 511u);
    ix.set[T_L0]  = uint16_t(g_index(w, blk_lht, 10, 511u));
    return ix;
  }

  // S0 synchronous 1RW SRAM read -> pure FF latch in S1 (ZERO bypass mux on SRAM Q!)
  void read_s0(const ReadIdx &ix, Raw &r) const {
    r = Raw{};
    r.valid = true;
    const uint16_t sb = ix.set[T_BIAS];
    for (int sl = 0; sl < SLOTS; sl++) {
      for (int w = 0; w < 4; w++) {
        r.s[sl].bias[w]   = tbl[T_BIAS][0][w][sb];
        r.s[sl].biasSK[w] = tbl[T_BIASSK][0][w][sb];
        r.s[sl].biasBK[w] = tbl[T_BIASBK][0][w][sb];
      }
      r.s[sl].bw[0] = tbl[T_BW0][sl][0][ix.set[T_BW0]];
      r.s[sl].bw[1] = tbl[T_BW0][sl][1][ix.set[T_BW0]];
      r.s[sl].w[T_G0] = tbl[T_G0][sl][0][ix.set[T_G0]];
      r.s[sl].w[T_G1] = tbl[T_G1][sl][0][ix.set[T_G1]];
      r.s[sl].w[T_G2] = tbl[T_G2][sl][0][ix.set[T_G2]];
      r.s[sl].w[T_C0] = tbl[T_C0][sl][0][ix.set[T_C0]];
      r.s[sl].w[T_I0] = tbl[T_I0][sl][0][ix.set[T_I0]];
      r.s[sl].w[T_L0] = tbl[T_L0][sl][0][ix.set[T_L0]];
    }
  }

  void eval_weights(uint32_t w, const int8_t wt[TBL_N], int &lsum, int &thres, uint32_t &iupd) const {
    iupd = (w ^ (w >> 2)) & (UPD_N - 1);
    int sum = 0;
    for (int t = 0; t < TBL_N; t++) sum += 2 * int(wt[t]) + 1;
    lsum = sum;
    thres = (updateThreshold >> 3) + int(pUpdateThreshold[iupd]);
    if (thres < MIN_THRES) thres = MIN_THRES;
  }

  // Pure-FF S2 evaluation (10-term static 5-bit adder tree, decoupled from S2 bpu_eval)
  bool eval_slot(uint32_t w, const Raw &raw, int sl, bool tp, bool ph, uint8_t pc, uint8_t bc, bool ap,
                 bool *fl = nullptr, bool *sc_pred_out = nullptr, bool *sc_low_conf_out = nullptr) const {
    uint8_t w0 = 0, w1 = 0, w2 = 0;
    bool lo = false, med = false, hi = false;
    bias_ways_of(tp, ph, pc, bc, ap, w0, w1, w2, lo, med, hi);
    int8_t wt[TBL_N] = {};
    const RawSlot &rs = raw.s[sl];
    wt[T_BIAS]   = rs.bias[w0];
    wt[T_BIASSK] = rs.biasSK[w1];
    wt[T_BIASBK] = rs.biasBK[w2];
    wt[T_G0]     = rs.w[T_G0];
    wt[T_G1]     = rs.w[T_G1];
    wt[T_G2]     = rs.w[T_G2];
    wt[T_C0]     = rs.w[T_C0];
    wt[T_BW0]    = rs.bw[tp ? 1 : 0];
    wt[T_I0]     = rs.w[T_I0];
    wt[T_L0]     = rs.w[T_L0];
    int lsum = 0, thres = 16;
    uint32_t iupd = 0;
    eval_weights(w, wt, lsum, thres, iupd);
    const bool sc_pred = (lsum >= 0);
    const int al = std::abs(lsum);
    if (sc_pred_out) *sc_pred_out = sc_pred;
    if (sc_low_conf_out) *sc_low_conf_out = (al < thres);
    bool flip = false;
    if (sc_pred != tp) {
      bool use_sc = true;
      if (hi) {
        if (al < (thres >> 2)) use_sc = false;
        else if (al < (thres >> 1)) use_sc = (secondH < 0);
      } else if (med && al < (thres >> 2)) {
        use_sc = (firstH < 0);
      }
      flip = use_sc;
    }
    if (fl) *fl = flip;
    return flip ? sc_pred : tp;
  }

  void read_live_for_upd(const UpdReq &u, int8_t w_out[TBL_N]) const {
    const uint8_t tp = u.tage_pred ? 1 : 0;
    for (int t = 0; t < TBL_N; t++) {
      const uint16_t s = u.ix.set[t];
      const int sl = is_bias_tbl(t) ? 0 : u.slot;
      const uint8_t way = is_bias_tbl(t) ? u.bway[t] : (is_bw_tbl(t) ? tp : 0);
      w_out[t] = tbl[t][sl][way][s];
    }
  }

  void compute_write_plan(const UpdReq &u, const int8_t wt[TBL_N], WritePlan &wp) const {
    wp = WritePlan{};
    if (!u.valid) return;
    wp.valid = true;
    wp.slot = u.slot;
    bool lo = false, med = false, hi = false;
    conf_of(u.prov_hit, u.prov_cnt, u.base_cnt, lo, med, hi);
    int lsum = 0, th = 16;
    eval_weights(u.ix.w, wt, lsum, th, wp.iupd);
    const bool sc_pred = (lsum >= 0);
    const int al = std::abs(lsum);
    if (u.tage_pred != sc_pred && al < th) {
      if (hi && al >= (th >> 2) && al < (th >> 1)) {
        wp.do_upd_secondH = true;
        wp.secondH_up = (u.tage_pred == u.real_dir);
      }
      if (med && al < (th >> 2)) {
        wp.do_upd_firstH = true;
        wp.firstH_up = (u.tage_pred == u.real_dir);
      }
    }
    if (sc_pred != u.real_dir || al < th) {
      wp.do_upd_tables = true;
      wp.sc_wrong = (sc_pred != u.real_dir);
      const uint8_t tp = u.tage_pred ? 1 : 0;
      for (int t = 0; t < TBL_N; t++) {
        const int8_t nv = sat_upd(wt[t], u.real_dir);
        if (nv != wt[t]) {
          wp.wr_mask |= (1u << t);
          wp.set[t] = u.ix.set[t];
          wp.way[t] = is_bias_tbl(t) ? u.bway[t] : (is_bw_tbl(t) ? tp : 0);
          wp.new_val[t] = nv;
        }
      }
    }
  }

  void apply_scalar_updates(const WritePlan &wp) {
    if (!wp.valid) return;
    if (wp.do_upd_secondH) ctr_upd(secondH, wp.secondH_up, -64, 63);
    if (wp.do_upd_firstH)  ctr_upd(firstH, wp.firstH_up, -64, 63);
    if (wp.do_upd_tables) {
      if (wp.sc_wrong) { if (updateThreshold < 2047) updateThreshold++; }
      else if (updateThreshold > 0) updateThreshold--;
      ctr_upd(pUpdateThreshold[wp.iupd], wp.sc_wrong, -64, 63);
    }
  }

  void apply_sram_write(const WritePlan &wp) {
    if (!wp.valid || wp.wr_mask == 0) return;
    for (int t = 0; t < TBL_N; t++) {
      if (((wp.wr_mask >> t) & 1u) == 0) continue;
      const int sl = is_bias_tbl(t) ? 0 : wp.slot;
      tbl[t][sl][wp.way[t]][wp.set[t]] = wp.new_val[t];
    }
  }

  // Cycle-accurate 1-Bank 1RW Predict-Always-Wins + RMW Commit Queue (100% 1RW compliant!)
  void step_rmw(const UpdReq &new_req, bool s0_rd_busy,
                uint64_t &st_enq, uint64_t &st_drop, uint64_t &st_rd, uint64_t &st_wr,
                uint64_t &st_idle, uint64_t &st_busy) {
    if (s0_rd_busy) st_busy++;
    else st_idle++;

    // 1. Capture pre-edge pure-FF RMW state (strict 1-hot: at most 1 of {rmw_rd_q, rmw_cmp_q, rmw_wb_q} valid)
    const bool prev_wb_v  = rmw_wb_q.valid;
    const bool prev_cmp_v = rmw_cmp_q.valid;
    const bool prev_rd_v  = rmw_rd_q.valid;
    const WritePlan prev_wb  = rmw_wb_q;
    const auto      prev_cmp = rmw_cmp_q;
    const auto      prev_rd  = rmw_rd_q;

    // 2. Idle S0 SRAM port arbitration from PURE FFs (Predict ALWAYS wins; Write > Read)
    if (!s0_rd_busy) {
      if (prev_wb_v) {
        apply_sram_write(prev_wb);
        rmw_wb_q.valid = false;
        st_wr++;
      } else if (!prev_cmp_v && !prev_rd_v && rmw_q_n > 0) {
        const UpdReq &hd = rmw_q[rmw_q_h];
        rmw_rd_q.valid = true;
        rmw_rd_q.req = hd;
        read_live_for_upd(hd, rmw_rd_q.w_read);
        rmw_q_h = uint8_t((rmw_q_h + 1u) % uint32_t(RMW_Q_N));
        rmw_q_n--;
        st_rd++;
      }
    }

    // 3. Latch stage (SRAM Q -> 50b pure-FF rmw_cmp_q ONLY; zero arithmetic after half-cycle SRAM Q!)
    if (prev_rd_v) {
      rmw_cmp_q = prev_rd;
      rmw_rd_q.valid = false;
    }

    // 4. Compute stage (100% pure-FF rmw_cmp_q -> scalars + rmw_wb_q; breaks SRAM Q -> 10-add -> pupd_th path!)
    if (prev_cmp_v) {
      WritePlan wp{};
      compute_write_plan(prev_cmp.req, prev_cmp.w_read, wp);
      apply_scalar_updates(wp);
      if (wp.valid && wp.wr_mask != 0) rmw_wb_q = wp;
      rmw_cmp_q.valid = false;
    }

    // 3. Enqueue newly committed pre-filtered conditional branch from T1 into RMW queue
    if (new_req.valid) {
      st_enq++;
      if (int(rmw_q_n) < RMW_Q_N) {
        rmw_q[(rmw_q_h + rmw_q_n) % RMW_Q_N] = new_req;
        rmw_q_n++;
      } else {
        st_drop++;
      }
    }
  }
};

}  // namespace bpuf
