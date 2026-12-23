#pragma once
#include "PfStats.h"
#include "simd_ops.h"
#include <algorithm>
#include <cstdint>

// EXP-048 M3: Hardware-faithful Berti (PF_KIND=4) — exact 1-op/cycle RTL specification for dcache_pf_berti_*.sv:
//   * 20-bit wrapping cycle counter, 16-entry pf_issue CAM, 64-entry pf_lat CAM, 16-entry infl CAM
//   * 8x16 history table with set-wide (pc, line) dedup, 1 write + 1 search per cycle
//   * 16x16 PC delta table with 4-bit exact LRU, parallel slot-hit + up to 2 new-delta allocs per search
//   * 4-entry train FIFO (accepts up to 2/cycle, drains 1/cycle) + 4-entry search FIFO (1/cycle)
//   * 16-delta tournament burst generator (1 candidate/cycle -> same-page to reqq or cross-page to g_pf_xq)
// ---------------------------------------------------------------------------------------------------------------
class BertiHw {
 public:
  static constexpr int HSETS = 8, HWAYS = 16, DPCS = 16, DDELTAS = 16, INFL = 16;
  static constexpr int PFI_N = 16, PFL_N = 64, ROUND = 16, HI_COV = 11, LO_COV = 6, DEG = 12;
  static constexpr int TRNQ_N = 4, SRCHQ_N = 4;
  static constexpr uint32_t CYC_MASK = (1u << 20) - 1u;

  struct TrnEv { uint32_t pc = 0, vline = 0, pline = 0; bool vaneg = false, miss = false; };
  struct SrchEv { uint32_t pc = 0, line = 0, t_dem = 0; uint16_t lat = 0; };
  struct SrchRes { bool v = false; uint32_t pc = 0; uint16_t uniq = 0; int8_t d[HWAYS] = {}; };
  struct H { bool v = false; uint32_t pc = 0, line = 0, t = 0; };
  struct Dl { bool v = false; int8_t d = 0; uint8_t cov = 0, last_cov = 0, st = 0; };
  struct TabStage1 {
    bool v = false, hit_pc = false, unm0_any = false, unm1_any = false;
    uint32_t pc = 0;
    int upd_idx = 0;
    uint8_t old_lru = 0, cnt = 0;
    int8_t unm0_d = 0, unm1_d = 0;
    Dl hit_dl[DDELTAS] = {};
  };
  struct P { bool v = false; uint32_t pc = 0; uint8_t cnt = 0, lru = 0; Dl dl[DDELTAS]; };
  struct F { bool v = false; uint32_t pline = 0, vline = 0, pc = 0, t = 0; };
  struct PfI { bool v = false; uint32_t pline = 0, t = 0; };
  struct PfL { bool v = false; uint32_t pline = 0; uint16_t lat = 0; };

  struct Gen {
    uint16_t mask = 0;
    int8_t d[DDELTAS] = {};
    uint8_t st[DDELTAS] = {}, cov[DDELTAS] = {};
    uint32_t vline = 0, pline = 0;
    bool vaneg = false;
    uint8_t left = 0;
  };

  uint32_t cyc = 0;
  H hist[HSETS][HWAYS];
  uint16_t hist_vm[HSETS] = {};
  alignas(32) uint32_t hist_pc[HSETS][HWAYS] = {};
  uint8_t hptr[HSETS] = {};
  P tab[DPCS];
  uint16_t tab_vm = 0;
  alignas(32) uint32_t tab_pc[DPCS] = {};
  F infl[INFL];
  uint16_t infl_vm = 0;
  alignas(32) uint32_t infl_pline[INFL] = {};
  uint8_t infl_ptr = 0;
  PfI pfi[PFI_N];
  uint16_t pfi_vm = 0;
  alignas(32) uint32_t pfi_pline[PFI_N] = {};
  uint8_t pfi_ptr = 0;
  PfL pfl[PFL_N];
  uint64_t pfl_vm = 0;
  alignas(32) uint32_t pfl_pline[PFL_N] = {};
  uint8_t pfl_ptr = 0;
  TrnEv trnq[TRNQ_N];
  int trnq_n = 0;
  struct HistStage1 {
    bool v = false;
    uint32_t pc = 0;
    uint16_t ok = 0;
    int8_t d[HWAYS] = {};
  };
  struct TabStage1a {
    bool v = false;
    uint32_t pc = 0;
    int upd_idx = 0;
    uint8_t old_lru = 0;
    uint8_t cnt = 0;
    Dl cur_dl[DDELTAS];
    uint16_t uniq = 0;
    int8_t d[HWAYS] = {};
  };
  SrchEv srchq[SRCHQ_N];
  int srchq_n = 0;
  HistStage1 hist1_pipe;
  SrchRes srch_pipe;
  TabStage1a tab1a_pipe;
  TabStage1 tab_pipe;
  Gen gen;
  int alloc_per_srch = 2;

  static int hset(uint32_t pc) { return int((pc >> 1) ^ (pc >> 4) ^ (pc >> 7)) & (HSETS - 1); }

  inline int find_pfi(uint32_t pline) const {
    if (!pfi_vm) return -1;
    const uint32_t m = uint32_t(pfi_vm) & simd::eq_u32_16(pfi_pline, pline);
    return m ? __builtin_ctz(m) : -1;
  }
  inline void set_pfi(int i, uint32_t pline, uint32_t t) {
    pfi[i] = {true, pline, t};
    pfi_pline[i] = pline;
    pfi_vm |= uint16_t(1u << i);
  }
  inline void clr_pfi(int i) {
    pfi[i].v = false;
    pfi_vm &= uint16_t(~(1u << i));
  }
  inline int find_infl(uint32_t pline, int excl = -1) const {
    uint32_t vm = infl_vm;
    if (excl >= 0) vm &= ~(1u << excl);
    if (!vm) return -1;
    const uint32_t m = vm & simd::eq_u32_16(infl_pline, pline);
    return m ? __builtin_ctz(m) : -1;
  }
  inline void set_infl(int i, uint32_t pline, uint32_t vline, uint32_t pc, uint32_t t) {
    infl[i] = {true, pline, vline, pc, t};
    infl_pline[i] = pline;
    infl_vm |= uint16_t(1u << i);
  }
  inline void clr_infl(int i) {
    infl[i].v = false;
    infl_vm &= uint16_t(~(1u << i));
  }
  inline int find_pfl(uint32_t pline) const {
    if (!pfl_vm) return -1;
    for (int c = 0; c < PFL_N / 8; ++c) {
      const uint32_t vm = uint32_t(pfl_vm >> (c * 8)) & 0xFFu;
      if (!vm) continue;
      const uint32_t m = vm & simd::eq_u32_8(pfl_pline + c * 8, pline);
      if (m) return c * 8 + __builtin_ctz(m);
    }
    return -1;
  }
  inline void set_pfl(int i, uint32_t pline, uint16_t lat) {
    pfl[i] = {true, pline, lat};
    pfl_pline[i] = pline;
    pfl_vm |= (1ULL << i);
  }
  inline void clr_pfl(int i) {
    pfl[i].v = false;
    pfl_vm &= ~(1ULL << i);
  }
  inline int find_tab(uint32_t pc) const {
    if (!tab_vm) return -1;
    const uint32_t m = uint32_t(tab_vm) & simd::eq_u32_16(tab_pc, pc);
    return m ? __builtin_ctz(m) : -1;
  }

  void pf_issued(uint32_t pline) {
    const int hit = find_pfi(pline);
    if (hit >= 0) { pfi[hit].t = cyc; return; }
    const uint32_t free_m = (~uint32_t(pfi_vm)) & ((1u << PFI_N) - 1u);
    if (free_m) { set_pfi(__builtin_ctz(free_m), pline, cyc); return; }
    set_pfi(pfi_ptr, pline, cyc);
    pfi_ptr = (pfi_ptr + 1) & (PFI_N - 1);
  }

  void push_srch(const SrchEv &e) {
    if (srchq_n < SRCHQ_N) srchq[srchq_n++] = e;
  }

  void on_fill(uint32_t pline, bool is_pf) {
    if (is_pf) {
      const int i = find_pfi(pline);
      if (i >= 0) {
        uint32_t diff = (cyc - pfi[i].t) & CYC_MASK;
        uint16_t lat12 = uint16_t(diff > 4095u ? 4095u : diff);
        clr_pfi(i);
        const int k = find_pfl(pline);
        if (k >= 0) { pfl[k].lat = lat12; return; }
        set_pfl(pfl_ptr, pline, lat12);
        pfl_ptr = (pfl_ptr + 1) & (PFL_N - 1);
        return;
      }
      return;
    }
    const int i = find_infl(pline);
    if (i >= 0) {
      uint32_t diff = (cyc - infl[i].t) & CYC_MASK;
      uint16_t lat12 = uint16_t(diff > 4095u ? 4095u : diff);
      push_srch({infl[i].pc, infl[i].vline, infl[i].t, lat12});
      clr_infl(i);
      return;
    }
  }

  void record(uint32_t pc, uint32_t line) {
    const int s = hset(pc);
    if (uint32_t m = uint32_t(hist_vm[s]) & simd::eq_u32_16(hist_pc[s], pc)) {
      do {
        const int w = __builtin_ctz(m);
        m &= m - 1;
        if (hist[s][w].line == line) return;
      } while (m);
    }
    const int w = hptr[s];
    hist[s][w] = {true, pc, line, cyc};
    hist_pc[s][w] = pc;
    hist_vm[s] |= uint16_t(1u << w);
    hptr[s] = (w + 1) & (HWAYS - 1);
  }

  HistStage1 eval_hist_s1(const SrchEv &ev) const {
    HistStage1 h1;
    h1.v = true;
    h1.pc = ev.pc;
    const int s = hset(ev.pc);
    uint32_t m = uint32_t(hist_vm[s]) & simd::eq_u32_16(hist_pc[s], ev.pc);
    while (m) {
      const int w = __builtin_ctz(m);
      m &= m - 1;
      const H &h = hist[s][w];
      uint32_t age = (ev.t_dem - h.t) & CYC_MASK;
      if (age >= (1u << 19) || age < ev.lat) continue;
      int32_t d = int32_t(ev.line - h.line);
      if (d == 0 || d >= 64 || d <= -64) continue;
      h1.ok |= uint16_t(1u << w);
      h1.d[w] = int8_t(d);
    }
    return h1;
  }

  SrchRes eval_hist_dedup(const HistStage1 &h1) const {
    SrchRes res;
    if (!h1.v) return res;
    res.v = true;
    res.pc = h1.pc;
    for (int w = 0; w < HWAYS; w++) {
      res.d[w] = h1.d[w];
      if (!((h1.ok >> w) & 1u)) continue;
      bool dup = false;
      for (int j = 0; j < w; j++) if (((h1.ok >> j) & 1u) && h1.d[j] == h1.d[w]) dup = true;
      if (!dup) res.uniq |= uint16_t(1u << w);
    }
    return res;
  }

  TabStage1a eval_tab_s1a(const SrchRes &res) const {
    TabStage1a s1a;
    if (!res.v) return s1a;
    const bool any_u = (res.uniq != 0);
    int e = find_tab(res.pc);
    if (e < 0 && !any_u) return s1a;
    bool hit_pc = (e >= 0);
    if (e < 0) {
      const uint32_t free_m = (~uint32_t(tab_vm)) & ((1u << DPCS) - 1u);
      if (free_m) {
        e = __builtin_ctz(free_m);
      } else {
        e = 0;
        for (int i = 0; i < DPCS; i++) if (tab[i].lru == DPCS - 1) { e = i; break; }
      }
    }
    s1a.v = true;
    s1a.pc = res.pc;
    s1a.upd_idx = e;
    s1a.old_lru = hit_pc ? tab[e].lru : uint8_t(DPCS - 1);
    s1a.cnt = hit_pc ? tab[e].cnt : uint8_t(0);
    s1a.uniq = res.uniq;
    for (int m = 0; m < DDELTAS; m++) s1a.cur_dl[m] = hit_pc ? tab[e].dl[m] : Dl{};
    for (int w = 0; w < HWAYS; w++) s1a.d[w] = res.d[w];
    return s1a;
  }

  TabStage1 eval_tab_s1b(const TabStage1a &s1a) const {
    TabStage1 s1;
    if (!s1a.v) return s1;
    s1.v = true;
    s1.pc = s1a.pc;
    s1.upd_idx = s1a.upd_idx;
    s1.old_lru = s1a.old_lru;
    s1.cnt = s1a.cnt;
    uint32_t matched_mask = 0;
    const uint8_t *d_u8 = reinterpret_cast<const uint8_t *>(s1a.d);
    for (int m = 0; m < DDELTAS; m++) {
      s1.hit_dl[m] = s1a.cur_dl[m];
      if (!s1.hit_dl[m].v) continue;
      const uint32_t hm = uint32_t(s1a.uniq) & simd::eq_u8_16(d_u8, static_cast<uint8_t>(s1.hit_dl[m].d));
      if (hm) {
        matched_mask |= hm;
        s1.hit_dl[m].cov++;
      }
    }
    uint32_t unm = uint32_t(s1a.uniq) & ~matched_mask;
    if (unm && alloc_per_srch >= 1) {
      const int w0 = __builtin_ctz(unm);
      unm &= unm - 1;
      s1.unm0_any = true;
      s1.unm0_d = s1a.d[w0];
      if (unm && alloc_per_srch >= 2) {
        const int w1 = __builtin_ctz(unm);
        s1.unm1_any = true;
        s1.unm1_d = s1a.d[w1];
      }
    }
    return s1;
  }

  void commit_tab_s2(const TabStage1 &s1) {
    if (!s1.v) return;
    int e = s1.upd_idx;
    for (int i = 0; i < DPCS; i++) {
      if (tab[i].v && i != e && tab[i].lru < s1.old_lru) tab[i].lru++;
    }
    tab[e].v = true;
    tab[e].pc = s1.pc;
    tab[e].lru = 0;
    tab_pc[e] = s1.pc;
    tab_vm |= uint16_t(1u << e);
    P &p = tab[e];
    for (int m = 0; m < DDELTAS; m++) p.dl[m] = s1.hit_dl[m];

    auto ins_one = [&](int8_t dv) -> bool {
      int slot = -1;
      for (int m = 0; m < DDELTAS; m++) if (!p.dl[m].v) { slot = m; break; }
      if (slot < 0) {
        for (int m = 0; m < DDELTAS; m++)
          if (p.dl[m].st == 0 && (slot < 0 || p.dl[m].cov < p.dl[slot].cov)) slot = m;
      }
      if (slot < 0) return false;
      p.dl[slot] = Dl{true, dv, 1, 0, 0};
      return true;
    };
    if (s1.unm0_any) {
      if (ins_one(s1.unm0_d) && s1.unm1_any) ins_one(s1.unm1_d);
    }
    uint8_t next_cnt = uint8_t(s1.cnt + 1);
    if (next_cnt >= ROUND) {
      for (int m = 0; m < DDELTAS; m++) {
        if (!p.dl[m].v) continue;
        p.dl[m].st = p.dl[m].cov >= HI_COV ? 1 : p.dl[m].cov >= LO_COV ? 2 : 0;
        p.dl[m].last_cov = p.dl[m].cov;
        p.dl[m].cov = 0;
      }
      p.cnt = 0;
    } else {
      p.cnt = next_cnt;
    }
  }

  // Peek current tournament winner without mutating gen state (matches dcache_pf_berti_gen.sv tournament)
  struct GenPeek {
    bool v = false;
    bool same_page = false;
    bool llc = false;
    int best_m = 0;
    uint32_t sp_line = 0;
    uint8_t vcolor = 0;
    uint64_t xp_va = 0;
  };
  GenPeek gen_best;   // W4-4: 1-cycle registered output buffer between u_gen tournament and dcache_pf arb/xq

  bool start_gen(const TrnEv &a) {
    const int e = find_tab(a.pc);
    if (e < 0) return false;
    uint16_t mask = 0;
    for (int m = 0; m < DDELTAS; m++) if (tab[e].dl[m].v && tab[e].dl[m].st != 0) mask |= uint16_t(1u << m);
    if (!mask) return false;
    gen.mask = mask;
    for (int m = 0; m < DDELTAS; m++) {
      gen.d[m] = tab[e].dl[m].d;
      gen.st[m] = tab[e].dl[m].st;
      gen.cov[m] = tab[e].dl[m].last_cov;
    }
    gen.vline = a.vline;
    gen.pline = a.pline;
    gen.vaneg = a.vaneg;
    gen.left = DEG;
    gen_best = GenPeek{};
    return true;
  }

  GenPeek peek_gen() const {
    GenPeek r;
    if (gen.left == 0 || gen.mask == 0) return r;
    int best = -1;
    uint8_t best_key = 0;
    for (int m = 0; m < DDELTAS; m++) {
      if (!(gen.mask & (1u << m))) continue;
      uint8_t key = uint8_t(((gen.st[m] == 1 ? 1u : 0u) << 5) | (gen.cov[m] & 31u));
      if (best < 0 || key > best_key) { best = m; best_key = key; }
    }
    const uint32_t t = gen.vline + uint32_t(int32_t(gen.d[best]));
    r.v = true;
    r.best_m = best;
    r.same_page = (t >> 6) == (gen.vline >> 6);
    r.llc = (gen.st[best] == 2);
    r.sp_line = ((gen.pline >> 6) << 6) | (t & 63u);
    r.vcolor = static_cast<uint8_t>((gen.vline >> 6) & 3u);
    const uint64_t hi = gen.vaneg ? ~uint64_t(0x3fffffffffull) : 0ull;
    r.xp_va = hi | (uint64_t(t) << 6);
    return r;
  }
  void ack_gen(int best_m) {
    gen.mask &= uint16_t(~(1u << best_m));
    gen.left--;
  }
  void step_gen_reg(bool trig_go, bool gen_ack) {
    if (trig_go) return;
    if (!gen_best.v || gen_ack) {
      GenPeek nxt = peek_gen();
      if (nxt.v) {
        gen_best = nxt;
        ack_gen(nxt.best_m);
      } else {
        gen_best = GenPeek{};
      }
    }
  }
};

