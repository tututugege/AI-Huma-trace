#pragma once
// 6-table long-history skewed 2-way block TAGE (ExBlockTage), used as the 2-Ahead direction predictor
// (u_ah_ex_tage; rtl/docs/modules/bpu.md), and the shared 1RW bank geometry.
//   - u_ftb1: 4-bank 1RW Main FTB (2048x4 BTB-X); u_ah_ex_tage / u_aitt: multi-bank 1RW, zero T0 read (meta + WRBypass)
//   - Way-1 skewed indexing (0 extra macros, 0 extra u_rec bits: idx1 is a pure bijection of (wk, train_idx[t]))
//   - Per-way 1RW bank_busy arbitration (S1a: Folded 2-Slot + 2-Bank 1024x32b = 24 x 1024x32_wm macros, 1 per way/bank)
//   - Unified single folded-history engine ex_fh[3][6] (lengths {5, 11, 22, 44, 89, 178}).
#include "config.h"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace bpuf {

// 1RW bank geometry (BPU_FTB1_BANKS / BPU_FTB1_SETS exported from config.h)
constexpr int BPU_S2_TAGE_BANKS = 8;  // ExBlockTage default bank count (the 2-Ahead instance passes its own)
constexpr int BPU_AH1_BANKS     = 2;  // Ahead ITT: 2-bank 1RW

// EXP-118 bk54: 0-gate wire permutation {set[10:6], set[3:0], set[5:4]} -> bank = set[5:4]
inline uint32_t ftb1_bank_of_set(uint32_t set) { return (set >> 4) & uint32_t(BPU_FTB1_BANKS - 1); }
inline uint32_t s2_bank_of_w(uint32_t w) { return ftb1_bank_of_set((w ^ (w >> clog2(BPU_FTB1_SETS))) & uint32_t(BPU_FTB1_SETS - 1)); }

// 38-bit Sv39 VA target compression (stores pc[38:1], sign-extends bit 38 to [63:39], bit 0 = 0)
inline uint64_t sv39_va_roundtrip(uint64_t pc) {
  const int64_t s = static_cast<int64_t>((pc >> 1) << 26) >> 25;
  return static_cast<uint64_t>(s);
}

constexpr int EX_TN = 6;
constexpr int EX_FH_K = 3;
constexpr int EX_TAGE_N = 4096;
constexpr int EX_TAGE_BASE_N = 4096;
constexpr uint16_t EX_TAGE_TAG_MASK = 0x7ffu;  // 11-bit tags
constexpr int EX_TAGE_URST = 11;
constexpr int EX_GHR_LEN[EX_TN] = {5, 11, 22, 44, 89, 178};
constexpr int EX_FH_LEN[EX_FH_K] = {12, 11, 10};
// Ahead 4-table TAGE & 3-table ITT directly project from the single unified ex_fh (lengths {5, 11, 44, 178})
constexpr int AH_EX_MAP[4] = {0, 1, 3, 5};

constexpr int BPU_WRB_N = 8;  // 8-entry fully-associative WRBypass CAM+Mem (tiny FF array)

inline uint32_t rotl11(uint32_t x, int r) {
  x &= 0x7ffu;
  return ((x << r) | (x >> (11 - r))) & 0x7ffu;
}

// Pure bijection reconstructing skewed way-1 index solely from (key_base, way0_idx[t]) — 0 extra u_rec bits!
inline uint32_t ex_tage_skew_idx1(uint32_t wk, uint32_t idx0, int t, uint32_t m) {
  const uint32_t wk_skew = rotl11(wk & 0x7ffu, 4) ^ rotl11((wk >> 11) & 0x7ffu, 7) ^ ((wk >> 22) & 0x7ffu);
  const uint32_t fh0_11 = (idx0 ^ wk ^ (wk >> 11)) & 0x7ffu;
  return (wk_skew ^ rotl11(fh0_11, 5) ^ (0x35au + uint32_t(t) * 0x137u)) & m;
}

struct ExTageIdx {
  uint32_t w = 0;
  uint32_t base_idx = 0;
  uint32_t idx[EX_TN] = {};
  uint32_t idx1[EX_TN] = {};  // Skewed way-1 index (derived from wk + idx[t], 0 extra u_rec bits)
  uint16_t tag[EX_TN] = {};
  uint32_t idx_of(int t, int way) const { return (way == 1) ? idx1[t] : idx[t]; }
};

inline ExTageIdx make_ahead_ex_tage_index(uint64_t key_base, uint64_t cur_base,
                                          const uint16_t ex_fh[EX_FH_K][EX_TN],
                                          int sets = EX_TAGE_N,
                                          const uint16_t (*tag_ex_fh)[EX_TN] = nullptr,
                                          uint64_t prev_base = 0,
                                          bool is_self0 = false) {
  ExTageIdx ix;
  const uint32_t wk = static_cast<uint32_t>(key_base >> 1);
  const uint32_t wc = static_cast<uint32_t>(cur_base >> 1);
  const uint32_t m = static_cast<uint32_t>(sets - 1);
  const uint16_t (*tfh)[EX_TN] = (tag_ex_fh != nullptr) ? tag_ex_fh : ex_fh;
  const uint32_t sec = (!is_self0 && prev_base != 0)
                           ? (static_cast<uint32_t>(prev_base >> 1) ^ static_cast<uint32_t>(prev_base >> 7))
                           : 0u;
  const uint32_t self_xor = is_self0 ? 0x555u : 0u;
  ix.w = (wc != 0) ? wc : wk;
  ix.base_idx = (wk ^ (wk >> 12)) & uint32_t(EX_TAGE_BASE_N - 1);
  for (int t = 0; t < EX_TN; t++) {
    const uint32_t fh0 = uint32_t(ex_fh[0][t]);
    ix.idx[t] = (wk ^ (wk >> 11) ^ fh0) & m;
    ix.idx1[t] = ex_tage_skew_idx1(wk, ix.idx[t], t, m);
    ix.tag[t] = static_cast<uint16_t>((wc ^ (wc >> 11) ^ wk ^ uint32_t(tfh[1][t]) ^ (uint32_t(tfh[2][t]) << 1) ^ sec ^ self_xor) & EX_TAGE_TAG_MASK);
  }
  return ix;
}

struct TageWrBypass {
  struct Ent {
    bool valid = false;
    uint8_t tbl = 0;  // 0..EX_TN-1 for tagged, EX_TN for base
    uint8_t sl = 0;
    uint16_t idx = 0;
    uint8_t cnt = 0;
    uint8_t u = 0;
  };
  Ent e[BPU_WRB_N];
  uint8_t ptr = 0;

  void reset() {
    for (int i = 0; i < BPU_WRB_N; i++) e[i] = Ent{};
    ptr = 0;
  }
  bool lookup(uint8_t tbl, uint8_t sl, uint16_t idx, uint8_t &cnt_out, uint8_t &u_out) const {
    for (int i = 0; i < BPU_WRB_N; i++) {
      if (e[i].valid && e[i].tbl == tbl && e[i].sl == sl && e[i].idx == idx) {
        cnt_out = e[i].cnt;
        u_out = e[i].u;
        return true;
      }
    }
    return false;
  }
  void insert(uint8_t tbl, uint8_t sl, uint16_t idx, uint8_t cnt, uint8_t u) {
    for (int i = 0; i < BPU_WRB_N; i++) {
      if (e[i].valid && e[i].tbl == tbl && e[i].sl == sl && e[i].idx == idx) {
        e[i].cnt = cnt;
        e[i].u = u;
        return;
      }
    }
    e[ptr] = Ent{true, tbl, sl, idx, cnt, u};
    ptr = static_cast<uint8_t>((ptr + 1) % BPU_WRB_N);
  }
};

// 6-table long-history skewed 2-way Block-TAGE for 2-Ahead prediction (S1a: Folded 2-Slot + 2-Bank Write-Wins)
struct ExBlockTage {
  static constexpr int SLOTS = 4;
  static constexpr int PHYS_SLOTS = BPU_EX_TAGE_SLOTS;  // 2 physical folded slots (32b/row)
  static constexpr int MAXW = 2;
  int N = EX_TAGE_N;
  int W = 1;
  int S = EX_TAGE_N;
  int nbanks = BPU_EX_TAGE_BANKS;
  uint8_t active_mask = 0x3fu;
  uint32_t mask = EX_TAGE_N - 1;
  std::vector<uint8_t> base[PHYS_SLOTS];
  std::vector<uint16_t> tag[EX_TN][PHYS_SLOTS][MAXW];
  std::vector<uint8_t> cnt[EX_TN][PHYS_SLOTS][MAXW];
  std::vector<uint8_t> useful[EX_TN][PHYS_SLOTS][MAXW];
  uint8_t use_alt[16] = {};
  uint8_t lsfr = 8;
  uint32_t reset_cnt = 0;
  uint8_t rst_pend_mask = 0;
  uint32_t rst_row = 0;
  uint8_t rst_sl = 0;
  TageWrBypass wrb;

  struct RawSlot {
    uint8_t base_cnt = 1;
    uint8_t sup_mask_w[MAXW] = {};
    uint16_t tag[EX_TN][MAXW] = {};
    uint8_t cnt[EX_TN][MAXW] = {};
    uint8_t useful[EX_TN][MAXW] = {};
  };
  struct Raw {
    RawSlot s[PHYS_SLOTS];
  };
  struct Pred {
    bool pred = false;
    bool alt = false;
    uint8_t pcpn = EX_TN;
    bool used_alt = false;
    uint8_t prov_cnt = 4;
    uint8_t base_cnt = 1;
  };
  struct SlotMeta {
    uint8_t pcpn = EX_TN;
    uint8_t prov_way = 0;
    bool pred = false;
    bool alt = false;
    uint8_t base_cnt = 1;
    uint8_t prov_cnt = 4;
    uint8_t prov_u = 0;
    uint8_t useful[EX_TN][MAXW] = {};
  };
  struct Meta {
    SlotMeta s[SLOTS];
  };
  struct WritePlan {
    bool valid = false;
    int sl = 0;
    uint32_t w = 0;
    bool real_dir = false;
    uint8_t pcpn = EX_TN;
    bool pdir = false;
    bool weak = false;
    bool alt = false;
    uint32_t base_idx = 0;
    bool base_wr = false;
    uint8_t base_val = 1;
    uint8_t tbl_wr_mask = 0;
    bool tbl_is_alloc[EX_TN] = {};
    uint8_t tbl_way[EX_TN] = {};
    uint32_t tbl_idx[EX_TN] = {};
    uint16_t tbl_tag[EX_TN] = {};
    uint8_t tbl_cnt[EX_TN] = {};
    uint8_t tbl_u[EX_TN] = {};
  };

  void init(int entries = EX_TAGE_N, int banks = BPU_S2_TAGE_BANKS, uint8_t amask = 0x3fu, int ways = 1) {
    W = (ways >= 2) ? 2 : 1;
    N = entries;
    S = N / W;
    nbanks = banks;
    active_mask = amask;
    mask = static_cast<uint32_t>(S - 1);
    for (int sl = 0; sl < PHYS_SLOTS; sl++) {
      base[sl].assign(EX_TAGE_BASE_N, 1);
      for (int t = 0; t < EX_TN; t++) {
        for (int w = 0; w < MAXW; w++) {
          if (w < W) {
            tag[t][sl][w].assign(S, 0);
            cnt[t][sl][w].assign(S, 0);
            useful[t][sl][w].assign(S, 0);
          } else {
            tag[t][sl][w].clear();
            cnt[t][sl][w].clear();
            useful[t][sl][w].clear();
          }
        }
      }
    }
    for (int i = 0; i < 16; i++) use_alt[i] = 7;
    lsfr = 8;
    reset_cnt = 0;
    rst_pend_mask = 0;
    rst_row = 0;
    rst_sl = 0;
    wrb.reset();
  }

  void read_ways(const ExTageIdx &ix, Raw &r, uint8_t sup_mask0, uint8_t sup_mask1) const {
    const uint8_t inact = static_cast<uint8_t>(~active_mask & 0x3fu);
    const uint8_t eff_w[MAXW] = {
        static_cast<uint8_t>(sup_mask0 | inact),
        static_cast<uint8_t>(sup_mask1 | inact),
    };
    for (int sl = 0; sl < PHYS_SLOTS; sl++) {
      r.s[sl].base_cnt = base[sl][ix.base_idx];
      r.s[sl].sup_mask_w[0] = eff_w[0];
      r.s[sl].sup_mask_w[1] = eff_w[1];
      for (int t = 0; t < EX_TN; t++) {
        for (int w = 0; w < W; w++) {
          if ((eff_w[w] >> t) & 1u) {
            r.s[sl].tag[t][w] = 0;
            r.s[sl].cnt[t][w] = 0;
            r.s[sl].useful[t][w] = 1;
          } else {
            const uint32_t ti = ix.idx_of(t, w) & mask;
            r.s[sl].tag[t][w] = tag[t][sl][w][ti];
            r.s[sl].cnt[t][w] = cnt[t][sl][w][ti];
            r.s[sl].useful[t][w] = useful[t][sl][w][ti];
          }
        }
      }
    }
  }

  void select_slot(const ExTageIdx &ix, const RawSlot &r, Pred &o, SlotMeta *meta_out = nullptr,
                   int base_override = -1) const {
    int pcpn = EX_TN, altpcpn = EX_TN;
    int prov_w = 0, alt_w = 0;
    for (int t = 0; t < EX_TN; t++) {
      for (int w = 0; w < W; w++) {
        if (((r.sup_mask_w[w] >> t) & 1u) != 0) continue;
        if (r.tag[t][w] == ix.tag[t]) {
          altpcpn = pcpn;
          alt_w = prov_w;
          pcpn = t;
          prov_w = w;
          break;
        }
      }
    }
    o.base_cnt = (base_override >= 0) ? static_cast<uint8_t>(base_override) : r.base_cnt;
    const bool bp = o.base_cnt >= 2;
    o.pcpn = static_cast<uint8_t>(pcpn);
    o.alt = (altpcpn == EX_TN) ? bp : (r.cnt[altpcpn][alt_w] >= 4);
    o.prov_cnt = (pcpn == EX_TN) ? o.base_cnt : r.cnt[pcpn][prov_w];
    const bool pp = (pcpn == EX_TN) ? bp : (o.prov_cnt >= 4);
    const bool weak = (pcpn != EX_TN) && (o.prov_cnt == 3 || o.prov_cnt == 4);
    const bool ulow = (pcpn != EX_TN) && (r.useful[pcpn][prov_w] == 0);
    const uint8_t ua = use_alt[(ix.w >> 2) & 15u];
    o.used_alt = (pcpn != EX_TN) && weak && ulow && (ua <= 8);
    o.pred = o.used_alt ? o.alt : pp;
    if (meta_out) {
      meta_out->pcpn = o.pcpn;
      meta_out->prov_way = static_cast<uint8_t>(prov_w);
      meta_out->pred = o.pred;
      meta_out->alt = o.alt;
      meta_out->base_cnt = o.base_cnt;
      meta_out->prov_cnt = o.prov_cnt;
      meta_out->prov_u = (pcpn != EX_TN) ? r.useful[pcpn][prov_w] : 0;
      for (int t = 0; t < EX_TN; t++) {
        for (int w = 0; w < W; w++) meta_out->useful[t][w] = r.useful[t][w];
      }
    }
  }

  // Used only by FastWarm
  void update_slot(const ExTageIdx &ix, int sl, bool real_dir, Pred *pred_out = nullptr, int base_override = -1) {
    if (sl < 0 || sl >= SLOTS) return;
    const int phys_sl = sl & (PHYS_SLOTS - 1);
    ExTageIdx fix = ix;
    if (sl >= PHYS_SLOTS) {
      for (int t = 0; t < EX_TN; t++) fix.tag[t] ^= 0x400u;
    }
    Pred p;
    RawSlot r;
    const uint8_t inact = static_cast<uint8_t>(~active_mask & 0x3fu);
    r.sup_mask_w[0] = inact;
    r.sup_mask_w[1] = inact;
    r.base_cnt = base[phys_sl][fix.base_idx];
    for (int t = 0; t < EX_TN; t++) {
      for (int w = 0; w < W; w++) {
        const uint32_t ti = fix.idx_of(t, w) & mask;
        r.tag[t][w] = tag[t][phys_sl][w][ti];
        r.cnt[t][w] = cnt[t][phys_sl][w][ti];
        r.useful[t][w] = useful[t][phys_sl][w][ti];
      }
    }
    SlotMeta m;
    select_slot(fix, r, p, &m, base_override);
    if (pred_out) *pred_out = p;
    WritePlan wp;
    Pred p_tmp;
    compute_plan_from_meta(fix, phys_sl, real_dir, true, m, wp, p_tmp, base_override);
    apply_plan(wp);
  }

  uint16_t wrb_key(uint32_t ti, uint8_t way) const {
    return (W == 1) ? static_cast<uint16_t>(ti) : static_cast<uint16_t>((ti << 1) | (way & 1u));
  }

  // ZERO-T0-READ pure-const commit plan using ftb_rec Meta + WRBypass!
  void compute_plan_from_meta(const ExTageIdx &ix, int sl, bool real_dir, bool meta_valid,
                              const SlotMeta &m, WritePlan &wp, Pred &p_out,
                              int base_override = -1, bool allow_alloc = true) const {
    wp = WritePlan{};
    p_out = Pred{};
    if (sl < 0 || sl >= PHYS_SLOTS) return;
    wp.valid = true;
    wp.sl = sl;
    wp.w = ix.w;
    wp.real_dir = real_dir;
    wp.base_idx = ix.base_idx;

    const int pcpn = meta_valid ? int(m.pcpn) : EX_TN;
    const uint8_t pw = (meta_valid && m.prov_way < W) ? m.prov_way : 0;
    const bool alt = meta_valid ? m.alt : (base_override >= 0 ? (base_override >= 2) : false);
    uint8_t bc = (base_override >= 0) ? static_cast<uint8_t>(base_override) : (meta_valid ? m.base_cnt : 1);
    uint8_t dummy_u = 0;
    if (base_override < 0) {
      wrb.lookup(EX_TN, static_cast<uint8_t>(sl), static_cast<uint16_t>(ix.base_idx), bc, dummy_u);
    }

    uint8_t c = meta_valid ? m.prov_cnt : bc;
    uint8_t u = meta_valid ? m.prov_u : 0;
    if (pcpn < EX_TN) {
      const uint32_t pi = ix.idx_of(pcpn, pw) & mask;
      wrb.lookup(static_cast<uint8_t>(pcpn), static_cast<uint8_t>(sl), wrb_key(pi, pw), c, u);
    }

    p_out.pcpn = static_cast<uint8_t>(pcpn);
    p_out.alt = alt;
    p_out.base_cnt = bc;
    p_out.prov_cnt = (pcpn == EX_TN) ? bc : c;
    p_out.pred = meta_valid ? m.pred : (bc >= 2);
    wp.pcpn = static_cast<uint8_t>(pcpn);
    wp.alt = alt;

    if (pcpn == EX_TN) {
      if (base_override < 0) {
        const uint8_t nbc = real_dir ? (bc < 3 ? bc + 1 : 3) : (bc > 0 ? bc - 1 : 0);
        if (nbc != bc) {
          wp.base_wr = true;
          wp.base_val = nbc;
        }
      }
    } else {
      const uint32_t pi = ix.idx_of(pcpn, pw) & mask;
      const bool pdir = (c >= 4);
      const bool weak = (c == 3 || c == 4);
      wp.pdir = pdir;
      wp.weak = weak;
      const uint8_t nc = real_dir ? (c < 7 ? c + 1 : 7) : (c > 0 ? c - 1 : 0);
      const uint8_t nu = (pdir != alt)
                             ? ((pdir == real_dir) ? (u < 3 ? uint8_t(u + 1) : 3) : (u > 0 ? uint8_t(u - 1) : 0))
                             : u;
      if (nc != c || nu != u) {
        wp.tbl_wr_mask |= static_cast<uint8_t>(1u << pcpn);
        wp.tbl_is_alloc[pcpn] = false;
        wp.tbl_way[pcpn] = pw;
        wp.tbl_idx[pcpn] = pi;
        wp.tbl_tag[pcpn] = ix.tag[pcpn];
        wp.tbl_cnt[pcpn] = nc;
        wp.tbl_u[pcpn] = nu;
      }
    }

    if (allow_alloc && (!meta_valid || (p_out.pred != real_dir))) {
      int free_t[EX_TN];
      uint8_t free_w[EX_TN];
      int nf = 0;
      const int start_t = (pcpn == EX_TN) ? 0 : (pcpn + 1);
      uint8_t u_eff[EX_TN][MAXW] = {};
      for (int t = start_t; t < EX_TN; t++) {
        if (!((active_mask >> t) & 1u)) continue;
        int cand_w = -1;
        int nzero = 0;
        for (int w = 0; w < W; w++) {
          const uint32_t ti = ix.idx_of(t, w) & mask;
          uint8_t ut = meta_valid ? m.useful[t][w] : 0;
          uint8_t ct_dummy = 0;
          wrb.lookup(static_cast<uint8_t>(t), static_cast<uint8_t>(sl), wrb_key(ti, static_cast<uint8_t>(w)), ct_dummy, ut);
          u_eff[t][w] = ut;
          if (ut == 0) {
            nzero++;
            if (cand_w < 0) cand_w = w;
          }
        }
        if (nzero > 0) {
          if (W == 2 && nzero == 2) cand_w = (lsfr & 1u);
          free_t[nf] = t;
          free_w[nf] = static_cast<uint8_t>(cand_w);
          nf++;
        }
      }
      if (nf > 0) {
        int pick = 0;
        if (nf > 1 && ((lsfr & 3u) == 0)) pick = 1;
        const int chosen = free_t[pick];
        const uint8_t cw = free_w[pick];
        const uint32_t ci = ix.idx_of(chosen, cw) & mask;
        wp.tbl_wr_mask |= static_cast<uint8_t>(1u << chosen);
        wp.tbl_is_alloc[chosen] = true;
        wp.tbl_way[chosen] = cw;
        wp.tbl_idx[chosen] = ci;
        wp.tbl_tag[chosen] = ix.tag[chosen];
        wp.tbl_cnt[chosen] = real_dir ? 4 : 3;
        wp.tbl_u[chosen] = 0;
      } else {
        for (int t = start_t; t < EX_TN; t++) {
          if (!((active_mask >> t) & 1u)) continue;
          uint8_t dw = 0;
          if (W == 2) {
            dw = (u_eff[t][1] < u_eff[t][0]) ? 1 : 0;
            if (u_eff[t][dw] == 0) dw = static_cast<uint8_t>(1u - dw);
          }
          if (u_eff[t][dw] > 0) {
            const uint32_t ti = ix.idx_of(t, dw) & mask;
            wp.tbl_wr_mask |= static_cast<uint8_t>(1u << t);
            wp.tbl_is_alloc[t] = false;
            wp.tbl_way[t] = dw;
            wp.tbl_idx[t] = ti;
            wp.tbl_tag[t] = 0;
            wp.tbl_cnt[t] = 0;
            wp.tbl_u[t] = static_cast<uint8_t>(u_eff[t][dw] - 1);
          }
        }
      }
    }
  }

  void apply_plan(const WritePlan &wp, bool do_base = true) {
    if (!wp.valid) return;
    if (wp.pcpn < EX_TN && wp.weak && wp.pdir != wp.alt) {
      uint8_t &ua = use_alt[(wp.w >> 2) & 15u];
      if (wp.alt == wp.real_dir) { if (ua > 0) ua--; }
      else { if (ua < 15) ua++; }
    }
    const uint8_t fb = ((lsfr >> 3) ^ (lsfr >> 2)) & 1u;
    lsfr = static_cast<uint8_t>(((lsfr << 1) | fb) & 0xfu);
    if (lsfr == 0) lsfr = 1;
    reset_cnt = reset_cnt + 1;
    if ((reset_cnt & ((1u << EX_TAGE_URST) - 1u)) == 0) {
      rst_pend_mask = active_mask;
      rst_row = (reset_cnt >> EX_TAGE_URST) & mask;
      rst_sl = static_cast<uint8_t>(wp.sl);
    }
    if (wp.base_wr && do_base) {
      base[wp.sl][wp.base_idx] = wp.base_val;
      wrb.insert(EX_TN, static_cast<uint8_t>(wp.sl), static_cast<uint16_t>(wp.base_idx), wp.base_val, 0);
    }
    for (int t = 0; t < EX_TN; t++) {
      if (((wp.tbl_wr_mask >> t) & 1u) == 0) continue;
      const uint32_t ti = wp.tbl_idx[t] & mask;
      const uint8_t tw = wp.tbl_way[t];
      const uint16_t wk = wrb_key(ti, tw);
      if (wp.tbl_is_alloc[t]) {
        tag[t][wp.sl][tw][ti] = wp.tbl_tag[t];
        cnt[t][wp.sl][tw][ti] = wp.tbl_cnt[t];
        useful[t][wp.sl][tw][ti] = wp.tbl_u[t];
        wrb.insert(static_cast<uint8_t>(t), static_cast<uint8_t>(wp.sl), wk, wp.tbl_cnt[t], wp.tbl_u[t]);
      } else if (t == wp.pcpn) {
        cnt[t][wp.sl][tw][ti] = wp.tbl_cnt[t];
        useful[t][wp.sl][tw][ti] = wp.tbl_u[t];
        wrb.insert(static_cast<uint8_t>(t), static_cast<uint8_t>(wp.sl), wk, wp.tbl_cnt[t], wp.tbl_u[t]);
      } else {
        useful[t][wp.sl][tw][ti] = wp.tbl_u[t];
      }
    }
  }

  void try_rst(const uint8_t tbl_busy_mask[EX_TN]) {
    if (rst_pend_mask == 0) return;
    const uint32_t bk = rst_row & static_cast<uint32_t>(nbanks - 1);
    for (int t = 0; t < EX_TN; t++) {
      if (((rst_pend_mask >> t) & 1u) && (((tbl_busy_mask[t] >> bk) & 1u) == 0)) {
        for (int w = 0; w < W; w++) useful[t][rst_sl][w][rst_row] &= 1u;
        rst_pend_mask &= static_cast<uint8_t>(~(1u << t));
      }
    }
  }
};

}  // namespace bpuf
