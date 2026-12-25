#pragma once
#include "PfStats.h"
#include "Prefetch.h"
#include <algorithm>
#include <unordered_map>

// Berti (Navarro-Torres et al., MICRO'22), ported from EXP-043 (trace-model exp/pf-l1l2 c1cef63 / 04fcbc0) for EXP-048 (PF_KIND=2), physical-address form: deltas in lines, targets kept in the page.
//   history: 8 sets x 16 ways (PC hash -> {pc tag, line, time}), FIFO per set; written on every training event;
//   delta table: 16 PCs x 16 deltas {delta, coverage}, a search counter per PC;
//   training: when a demand miss is filled (latency L = fill - request) or a prefetched line is used for the first time
//   (L = its prefetch latency), the history of the same PC is searched for accesses at least L earlier than the demand:
//   their deltas would have been timely; each found delta gains one coverage. Every BERTI_ROUND searches the coverage
//   decides the status: >= 65 % -> fill the L1D, >= 35 % -> LLC only, else none; coverage restarts.
//   trigger: every training event issues the PC's deltas with a status (L1 first, by coverage), at most PF_BERTI_DEG.
// Model-level structures (latency per prefetched line in a map, a 16-entry in-flight table); no circuit-rule checks.
// ---------------------------------------------------------------------------------------------------------------
class BertiPf {
 public:
  static constexpr int HSETS = 8, HWAYS = 64, DPCS = 16, DDELTAS = 16, ROUND = 16, INFL = 16;
  int hw = 16;   // history ways in use (PF_BERTI_HW, <= HWAYS)
  int hdedup = 0;   // PF_BERTI_HDEDUP: 0=off, 1=set-wide (pc,line) dedup (keep oldest), 2=last-entry dedup
  int deg = 12, hi = 65, lo = 35;
  bool alloc_found = false;
  bool late_fix = true;
  bool far_first = false;
  bool cross_page = false;   // EXP-048 PF_BERTI_VA=1: virtual lines, targets may leave the page (the prefetcher translates them)
  uint64_t st_latefix = 0, st_hrec = 0, st_hdedup = 0;
  struct Cand { uint32_t line; bool llc; };
  // diagnostics (PF_STATS=1)
  uint64_t st_trig = 0, st_trig_c = 0, st_cand = 0, st_xpage = 0, st_replaced = 0, st_search = 0, st_found = 0, st_search_none = 0,
           st_nopc = 0, st_pushed = 0;
  // structure diagnostics: history reach at each search (time from this PC's oldest entry in its set to the demand, vs the
  // latency it must cover), why a search found nothing, how the set is shared, delta-table pressure and slot use, warm-up
  uint64_t r_none = 0, r_lt_half = 0, r_lt_1 = 0, r_ge_1 = 0, nf_short = 0, nf_other = 0;
  double share_sum = 0, npc_sum = 0, same_sum = 0;
  uint64_t t_alloc = 0, t_evict_live = 0, u_n = 0; double u_pcs = 0, u_live = 0, u_slots = 0, u_stslots = 0;
  std::unordered_map<uint32_t, uint32_t> warm;   // PC -> searches so far (until its first delta with a status)
  uint64_t warm_n = 0; double warm_sum = 0; std::unordered_map<uint32_t, bool> seen_pc;
  ~BertiPf() {
    if (!std::getenv("PF_STATS") || !st_trig) return;
    const double sr = st_search ? double(st_search) : 1.0, un = u_n ? double(u_n) : 1.0;
    std::fprintf(stderr, "[BERTI-HIST] ways=%d hdedup=%d rec=%llu dedup=%llu searches=%llu reach(no own entry / <0.5 lat / 0.5-1 lat / >=1 lat)=%.1f%%/%.1f%%/%.1f%%/%.1f%% "
                 "found_nothing=%.1f%% (window shorter than the latency %.1f%%, other %.1f%%) own_entries=%.1f own_share=%.1f%% pcs_per_set=%.1f\n",
                 hw, hdedup, (unsigned long long)st_hrec, (unsigned long long)st_hdedup,
                 (unsigned long long)st_search, 100 * r_none / sr, 100 * r_lt_half / sr, 100 * r_lt_1 / sr, 100 * r_ge_1 / sr,
                 100.0 * st_search_none / sr, 100 * nf_short / sr, 100 * nf_other / sr, same_sum / sr, 100 * share_sum / sr, npc_sum / sr);
    std::fprintf(stderr, "[BERTI-TAB] distinct_pcs_searched=%zu table=%d allocs=%llu evictions_with_status=%llu avg_valid_pcs=%.1f "
                 "avg_pcs_with_status=%.1f delta_slots_used=%.1f%% delta_slots_with_status=%.1f%% warm_pcs=%llu avg_searches_to_first_status=%.1f\n",
                 seen_pc.size(), DPCS, (unsigned long long)t_alloc, (unsigned long long)t_evict_live, u_pcs / un, u_live / un,
                 100 * u_slots / un / (DPCS * DDELTAS), 100 * u_stslots / un / (DPCS * DDELTAS), (unsigned long long)warm_n,
                 warm_n ? warm_sum / warm_n : 0.0);
    std::fprintf(stderr, "[BERTI-LATE] demand fills timed from the prefetch issue: %llu\n", (unsigned long long)st_latefix);
    std::fprintf(stderr, "[BERTI] trig=%llu with_cand=%llu cand=%llu xpage=%llu replaced=%llu pushed=%llu search=%llu found_deltas=%llu "
                 "search_none=%llu no_pc_entry=%llu\n", (unsigned long long)st_trig, (unsigned long long)st_trig_c,
                 (unsigned long long)st_cand, (unsigned long long)st_xpage, (unsigned long long)st_replaced, (unsigned long long)st_pushed,
                 (unsigned long long)st_search, (unsigned long long)st_found, (unsigned long long)st_search_none, (unsigned long long)st_nopc);
    for (auto &p : tab) {
      if (!p.v) continue;
      std::fprintf(stderr, "[BERTI-PC] pc=%#x cnt=%d deltas:", p.pc, p.cnt);
      for (auto &x : p.dl) if (x.v) std::fprintf(stderr, " %d(c%d,s%d)", x.d, x.last_cov, x.st);
      std::fprintf(stderr, "\n");
    }
  }

  // line: the training line (virtual with PF_BERTI_VA=1, else physical); pline: its physical line (fills and prefetch issue
  // times are physical), defaults to line
  void miss(uint32_t pc, uint32_t line, long long now, uint32_t pline = UINT32_MAX) {
    if (pline == UINT32_MAX) pline = line;
    bool have = false;
    for (auto &f : infl) if (f.v && f.pline == pline) have = true;
    if (!have) { infl[infl_ptr] = {true, line, pc, now, pline}; infl_ptr = (infl_ptr + 1) % INFL; }
    record(pc, line, now);
  }
  void pf_hit(uint32_t pc, uint32_t line, long long now, uint32_t pline = UINT32_MAX) {
    if (pline == UINT32_MAX) pline = line;
    auto it = pf_lat.find(pline);
    if (it != pf_lat.end()) { search(pc, line, now, it->second); pf_lat.erase(it); }
    record(pc, line, now);
  }
  void pf_issued(uint32_t line, long long now) {
    if (pf_issue.size() > 8192) pf_issue.clear();
    pf_issue[line] = now;
  }
  void fill(uint32_t line, bool is_prefetch, long long now) {
    if (is_prefetch) {
      auto it = pf_issue.find(line);
      if (it != pf_issue.end()) {
        if (pf_lat.size() > 8192) pf_lat.clear();
        pf_lat[line] = now - it->second; pf_issue.erase(it);
      }
      return;
    }
    // EXP-048 late fix (PF_BERTI_LATEFIX, default 1): a demand that caught up with an in-flight prefetch fills as a demand
    // line; its latency is the prefetch's full latency (issue -> fill), not the rest after the demand arrived, which made
    // short deltas look timely
    long long lat_full = -1;
    if (late_fix) {
      auto it = pf_issue.find(line);
      if (it != pf_issue.end()) {
        if (now - it->second <= 4000) { lat_full = now - it->second; st_latefix++; }
        pf_issue.erase(it);
      }
    }
    for (auto &f : infl)
      if (f.v && f.pline == line) { search(f.pc, f.line, f.t, lat_full >= 0 ? lat_full : now - f.t); f.v = false; }
  }
  // the PC's deltas with a status, L1 ones first, most covered first
  int trigger(uint32_t pc, uint32_t line, Cand *out) {
    st_trig++;
    if ((st_trig & 63) == 0) {   // table use, sampled
      u_n++;
      for (auto &p : tab) {
        if (!p.v) continue;
        u_pcs++; bool live = false;
        for (auto &x : p.dl) { if (x.v) u_slots++; if (x.v && x.st) { u_stslots++; live = true; } }
        if (live) u_live++;
      }
    }
    const int e = find_pc(pc);
    if (e < 0) { st_nopc++; return 0; }
    struct D { int d; int cov; bool l1; } v[DDELTAS]; int n = 0;
    for (auto &x : tab[e].dl) if (x.v && x.st) v[n++] = {x.d, x.last_cov, x.st == 1};
    if (far_first)   // EXP-048 PF_BERTI_FAR=1: within a status the farthest delta first (the line least likely already fetched)
      std::sort(v, v + n, [](const D &a, const D &b) { return a.l1 != b.l1 ? a.l1 : std::abs(a.d) > std::abs(b.d); });
    else
      std::sort(v, v + n, [](const D &a, const D &b) { return a.l1 != b.l1 ? a.l1 : a.cov > b.cov; });
    int k = 0;
    for (int i = 0; i < n && k < deg; i++) {
      const uint32_t t = line + uint32_t(v[i].d);
      if (!cross_page && (t >> 6) != (line >> 6)) { st_xpage++; continue; }   // same 4 KiB page (virtual mode: translated later)
      out[k++] = {t, !v[i].l1};
    }
    if (k) { st_trig_c++; st_cand += k; }
    return k;
  }

 private:
  struct H { bool v = false; uint32_t pc = 0, line = 0; long long t = 0; };
  struct Dl { bool v = false; int d = 0, cov = 0, last_cov = 0, st = 0; };   // st: 0 none, 1 L1, 2 LLC
  struct P { bool v = false; uint32_t pc = 0; int cnt = 0; long long lru = 0; Dl dl[DDELTAS]; };
  struct F { bool v = false; uint32_t line = 0, pc = 0; long long t = 0; uint32_t pline = 0; };
  H hist[HSETS][HWAYS]; int hptr[HSETS] = {};
  P tab[DPCS]; long long tick_ = 0; bool search_short_ = false;
  F infl[INFL]; int infl_ptr = 0;
  std::unordered_map<uint32_t, long long> pf_issue, pf_lat;

  static int hset(uint32_t pc) { return int((pc >> 1) ^ (pc >> 4) ^ (pc >> 7)) & (HSETS - 1); }
  void record(uint32_t pc, uint32_t line, long long now) {
    const int s = hset(pc);
    st_hrec++;
    if (hdedup == 1) {
      for (int w = 0; w < hw; w++) {
        const H &h = hist[s][w];
        if (h.v && h.pc == pc && h.line == line) { st_hdedup++; return; }
      }
    } else if (hdedup == 2) {
      const H &h = hist[s][(hptr[s] + hw - 1) % hw];
      if (h.v && h.pc == pc && h.line == line) { st_hdedup++; return; }
    }
    hist[s][hptr[s]] = {true, pc, line, now};
    hptr[s] = (hptr[s] + 1) % hw;
  }
  int find_pc(uint32_t pc) const {
    for (int i = 0; i < DPCS; i++) if (tab[i].v && tab[i].pc == pc) return i;
    return -1;
  }
  void search(uint32_t pc, uint32_t line, long long t_demand, long long lat) {
    int found[HWAYS]; int nf = 0;
    const int s = hset(pc);
    {   // structure diagnostics
      int same = 0, valid = 0, npc = 0; long long oldest = -1; uint32_t pcs[HWAYS];
      bool any = false;
      for (int w = 0; w < hw; w++) {
        const H &h = hist[s][w];
        if (!h.v) continue;
        valid++;
        bool dupc = false;
        for (int i = 0; i < npc; i++) dupc |= pcs[i] == h.pc;
        if (!dupc) pcs[npc++] = h.pc;
        if (h.pc == pc) { same++; if (oldest < 0 || h.t < oldest) oldest = h.t; if (h.t + lat <= t_demand) any = true; }
      }
      same_sum += same; npc_sum += npc; share_sum += valid ? double(same) / valid : 0.0;
      const double reach = oldest < 0 ? -1.0 : double(t_demand - oldest);
      if (reach < 0) r_none++; else if (reach < 0.5 * double(lat)) r_lt_half++; else if (reach < double(lat)) r_lt_1++; else r_ge_1++;
      search_short_ = !any;
      seen_pc[pc] = true;
    }
    for (int w = 0; w < hw; w++) {
      const H &h = hist[s][w];
      if (!h.v || h.pc != pc || h.t + lat > t_demand) continue;
      const int d = int(line) - int(h.line);
      if (d == 0 || d >= 64 || d <= -64) continue;
      bool dup = false;
      for (int i = 0; i < nf; i++) dup |= found[i] == d;
      if (!dup) found[nf++] = d;
    }
    st_search++; st_found += uint64_t(nf); if (!nf) { st_search_none++; (search_short_ ? nf_short : nf_other)++; }
    { uint32_t &wc = warm[pc]; if (wc != 0xffffffffu) wc++; }
    int e = find_pc(pc);
    if (e < 0 && nf == 0 && alloc_found) return;   // PF_BERTI_ALLOC=1: a PC gets an entry only when a timely delta was found
    if (e < 0) {   // allocate the least recently trained PC
      e = 0;
      for (int i = 0; i < DPCS; i++) { if (!tab[i].v) { e = i; break; } if (tab[i].lru < tab[e].lru) e = i; }
      if (tab[e].v) { bool live = false; for (auto &x : tab[e].dl) live |= x.v && x.st; if (live) t_evict_live++; }
      t_alloc++;
      tab[e] = P{}; tab[e].v = true; tab[e].pc = pc;
    }
    P &p = tab[e];
    p.lru = ++tick_;
    p.cnt++;
    for (int i = 0; i < nf; i++) {
      Dl *slot = nullptr;
      for (auto &x : p.dl) if (x.v && x.d == found[i]) slot = &x;
      if (!slot) {   // a free slot, else the least covered one without a status
        for (auto &x : p.dl) if (!x.v) { slot = &x; break; }
        if (!slot) for (auto &x : p.dl) if (!x.st && (!slot || x.cov < slot->cov)) slot = &x;
        if (!slot) continue;
        *slot = Dl{}; slot->v = true; slot->d = found[i];
      }
      slot->cov++;
    }
    if (p.cnt >= ROUND) {
      for (auto &x : p.dl) {
        if (!x.v) continue;
        const int pct = x.cov * 100 / p.cnt;
        x.st = pct >= hi ? 1 : pct >= lo ? 2 : 0;
        if (x.st) { uint32_t &w = warm[pc]; if (w != 0xffffffffu) { warm_sum += w; warm_n++; w = 0xffffffffu; } }
        x.last_cov = x.cov;
        x.cov = 0;
      }
      p.cnt = 0;
    }
  }
};


// ---------------------------------------------------------------------------------------------------------------
