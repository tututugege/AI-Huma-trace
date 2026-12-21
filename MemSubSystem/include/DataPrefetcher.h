#pragma once
// L1D data prefetcher, frozen design "h1" (EXP-009). This is the specification for the RTL (rtl/rtl/memsys/dcache/dcache_pf.sv).
//
// What it is: a single-entry global stride detector (one stream, no PC) trained on L1D load misses and on the first use of
// a prefetched line, a one-line next-line engine whose lines only go to the LLC (they are not filled into the L1D), a
// request FIFO, and nothing else. No accuracy throttle (it was worth 0.1 points with the LLC engine), no PC from the LSU.
//
// Cycle behaviour (all registers update at the end of the cycle, comb reads only registers and this cycle's inputs):
//   - stage 2 of the L1D produces up to LSU_LDU_COUNT access events (miss / first use of a prefetched line);
//   - seq(): (1) the FIFO head is popped if the L1D took it for a tag probe, (2) the stride generator pushes one candidate,
//     (3) otherwise the LLC engine pushes one candidate, (4) the events registered last cycle train the detector,
//     (5) up to PF_TRAIN_PORTS new events are selected into the input registers (extra events are dropped).
// On by default (EXP-009); the environment variable PF_ENABLE=0 turns it off.
// Circuit rules (pf::Table / pf::Fifo): fixed port counts per cycle, widths truncate on write; violations abort.
#include "Prefetch.h"
#include "Bop.h"
#include <algorithm>
#include <deque>
#include <unordered_map>
extern long long sim_time;

constexpr int PF_QUEUE = 8;         // request FIFO depth
constexpr int PF_TRAIN_PORTS = 2;   // training events taken per cycle
constexpr int PF_DEGREE = 8;        // candidates of one stride burst
constexpr int PF_DIST = 2;          // the burst starts DIST strides ahead of the trigger line
constexpr int PF_CONF_THR = 2;      // confidence needed to start a burst
constexpr int PF_STRIDE_BITS = 8;   // signed stride in lines
constexpr int PF_LLC_LINES = 1;     // next-line engine: lines after every load miss that only go to the LLC
constexpr int PF_MSHR_RESERVE = 0;  // a probe allocates an MSHR whenever one is free
constexpr int PF_LINE_BITS = 32 - 6;  // physical line number (64 B lines, 32-bit physical address)

#include <map>
inline void extern_reset_xq();
// EXP-048: the L1D prefetcher's translation of a virtual address (a side-effect-free DTLB lookup, set by the LSU); false when
// the DTLB does not hold the page
inline bool (*g_pf_translate)(uint32_t &pa, uint64_t va) = nullptr;
// Timely-Berti: registered 1-line/cycle direct-to-L2 prefetch sideband (dcache_pf ext_pf_r_q -> l2_cache ext_pf_q)
inline void (*g_l2_ext_pf_in)(bool valid, uint32_t line_addr) = nullptr;
// EXP-048 PF_BERTI_WALK=1: pages whose translation a cross-page candidate missed; the LSU sends one to the DTLB on a free
// load port while no walk is in flight (a miss there starts the walk: the translation is prefetched)
struct PfWalkQ {
  uint64_t va[4] = {};
  int n = 0;
  uint64_t pushed = 0, sent = 0, hit = 0, walk = 0, fault = 0;
  void push(uint64_t v) {
    const uint64_t page = v >> 12;
    for (int i = 0; i < n; i++) if ((va[i] >> 12) == page) return;
    if (n == 4) { for (int i = 1; i < 4; i++) va[i - 1] = va[i]; n--; }
    va[n++] = v;
    pushed++;
  }
  uint64_t pop() { const uint64_t v = va[0]; for (int i = 1; i < n; i++) va[i - 1] = va[i]; n--; return v; }
};
inline PfWalkQ g_pf_walk;
// EXP-048 PF_BERTI_XPORT=1: cross-page candidates are translated on real DTLB ports. The prefetcher queues virtual lines
// (g_pf_xq); the LSU sends one per load port nobody uses that cycle; a hit returns the physical line (g_pf_xans, taken by the
// prefetcher the next cycle), a miss starts the walk when the walker is idle (the candidate is dropped), a fault is dropped.
struct PfXReq { uint64_t va = 0; bool llc = false; };
struct PfXQ {
  static constexpr int N = 8;
  PfXReq q[N];
  int n = 0;
  uint64_t pushed = 0, dropped = 0, sent = 0, hit = 0, miss = 0, fault = 0;
  void push(const PfXReq &r) {
    for (int i = 0; i < n; i++) if ((q[i].va >> 6) == (r.va >> 6)) return;
    if (n == N) { for (int i = 1; i < N; i++) q[i - 1] = q[i]; n--; dropped++; }
    q[n++] = r;
    pushed++;
  }
  PfXReq pop() { const PfXReq r = q[0]; for (int i = 1; i < n; i++) q[i - 1] = q[i]; n--; return r; }
};
inline PfXQ g_pf_xq;
struct PfXAns { uint32_t line = 0; bool llc = false; uint8_t vcolor = 0; };
inline PfXAns g_pf_xans[8];
inline int g_pf_xans_n = 0;
inline void extern_reset_xq() { g_pf_xq.pushed = g_pf_xq.dropped = g_pf_xq.sent = g_pf_xq.hit = g_pf_xq.miss = g_pf_xq.fault = 0; g_pf_walk.pushed = g_pf_walk.sent = g_pf_walk.hit = g_pf_walk.walk = g_pf_walk.fault = 0; }
struct PfStats {  // model-only counters, not hardware
  uint64_t issued = 0, useful = 0, late = 0, demand_miss = 0, demand_hit = 0;   // read by the PMU
  // EXP-048 diagnostics: what became of each candidate / tag probe (model-only)
  uint64_t q_push = 0, q_dup = 0, q_full = 0;                          // request FIFO: pushed / already queued / FIFO full
  uint64_t pr_alloc = 0, pr_present = 0, pr_inflight = 0, pr_nomshr = 0;   // probe: MSHR allocated / line in cache or WB /
                                                                        // in an MSHR / no MSHR left (dropped)
  std::map<uint32_t, std::pair<uint64_t, uint64_t>> pc_miss;   // PF_STATS: load PC -> {L1D demand misses, first uses of prefetched lines}
  uint64_t x_ok = 0, x_miss = 0, x_port = 0;   // virtual-mode cross-page candidates: translated / DTLB miss / no lookup left
  uint64_t off_miss[8] = {}, off_pfu[8] = {};   // PF_STATS: misses / first uses of prefetched lines by position in the 4 KiB page (8-line bins)
  void diag_reset() {
    q_push = q_dup = q_full = pr_alloc = pr_present = pr_inflight = pr_nomshr = 0; pc_miss.clear();
    x_ok = x_miss = x_port = 0;
    extern_reset_xq();
    for (auto &x : off_miss) x = 0;
    for (auto &x : off_pfu) x = 0;
  }
};
inline PfStats g_pf_stats;

// one load access seen at stage 2 of the L1D pipeline
struct PfAccess {
  bool valid = false;
  uint32_t paddr = 0;
  bool miss = false;     // L1D miss (new, or merged into an in-flight line)
  bool pf_hit = false;   // hit on a line that was brought in by a prefetch and not used before
  uint32_t pc = 0;       // EXP-048: the load's PC (Berti)
  uint64_t va = 0;       // EXP-048: the load's virtual address (Berti in virtual mode)
};
// one line written into the L1D (EXP-048 BOP: the recent-requests table is written at fill time)
struct PfFill {
  bool valid = false;
  uint32_t paddr = 0;
  bool is_prefetch = false;
};

#define PF_REQ_FIELDS(X) X(line, PF_LINE_BITS) X(llc, 1) X(vcolor, 2)
PF_ENTRY(PfReqE, PF_REQ_FIELDS)
#undef PF_REQ_FIELDS
#define PF_STRIDE_FIELDS(X) X(valid, 1) X(last, PF_LINE_BITS) X(stride, PF_STRIDE_BITS) X(conf, 2)
PF_ENTRY(PfStrideE, PF_STRIDE_FIELDS)
#undef PF_STRIDE_FIELDS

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
  uint8_t hptr[HSETS] = {};
  P tab[DPCS];
  F infl[INFL];
  uint8_t infl_ptr = 0;
  PfI pfi[PFI_N];
  uint8_t pfi_ptr = 0;
  PfL pfl[PFL_N];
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

  void pf_issued(uint32_t pline) {
    for (int i = 0; i < PFI_N; i++) {
      if (pfi[i].v && pfi[i].pline == pline) { pfi[i].t = cyc; return; }
    }
    for (int i = 0; i < PFI_N; i++) {
      if (!pfi[i].v) { pfi[i] = {true, pline, cyc}; return; }
    }
    pfi[pfi_ptr] = {true, pline, cyc};
    pfi_ptr = (pfi_ptr + 1) & (PFI_N - 1);
  }

  void push_srch(const SrchEv &e) {
    if (srchq_n < SRCHQ_N) srchq[srchq_n++] = e;
  }

  void on_fill(uint32_t pline, bool is_pf) {
    if (is_pf) {
      for (int i = 0; i < PFI_N; i++) {
        if (pfi[i].v && pfi[i].pline == pline) {
          uint32_t diff = (cyc - pfi[i].t) & CYC_MASK;
          uint16_t lat12 = uint16_t(diff > 4095u ? 4095u : diff);
          pfi[i].v = false;
          for (int k = 0; k < PFL_N; k++) {
            if (pfl[k].v && pfl[k].pline == pline) { pfl[k].lat = lat12; return; }
          }
          pfl[pfl_ptr] = {true, pline, lat12};
          pfl_ptr = (pfl_ptr + 1) & (PFL_N - 1);
          return;
        }
      }
      return;
    }
    for (int i = 0; i < INFL; i++) {
      if (infl[i].v && infl[i].pline == pline) {
        uint32_t diff = (cyc - infl[i].t) & CYC_MASK;
        uint16_t lat12 = uint16_t(diff > 4095u ? 4095u : diff);
        push_srch({infl[i].pc, infl[i].vline, infl[i].t, lat12});
        infl[i].v = false;
        return;
      }
    }
  }

  void record(uint32_t pc, uint32_t line) {
    const int s = hset(pc);
    for (int w = 0; w < HWAYS; w++) {
      if (hist[s][w].v && hist[s][w].pc == pc && hist[s][w].line == line) return;
    }
    hist[s][hptr[s]] = {true, pc, line, cyc};
    hptr[s] = (hptr[s] + 1) & (HWAYS - 1);
  }

  HistStage1 eval_hist_s1(const SrchEv &ev) const {
    HistStage1 h1;
    h1.v = true;
    h1.pc = ev.pc;
    const int s = hset(ev.pc);
    for (int w = 0; w < HWAYS; w++) {
      const H &h = hist[s][w];
      if (!h.v || h.pc != ev.pc) continue;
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
    int e = -1;
    for (int i = 0; i < DPCS; i++) if (tab[i].v && tab[i].pc == res.pc) { e = i; break; }
    if (e < 0 && !any_u) return s1a;
    bool hit_pc = (e >= 0);
    if (e < 0) {
      for (int i = 0; i < DPCS; i++) if (!tab[i].v) { e = i; break; }
      if (e < 0) {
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
    bool matched_w[HWAYS] = {};
    for (int m = 0; m < DDELTAS; m++) {
      s1.hit_dl[m] = s1a.cur_dl[m];
      if (!s1.hit_dl[m].v) continue;
      bool hit_m = false;
      for (int w = 0; w < HWAYS; w++) {
        if (((s1a.uniq >> w) & 1u) && s1a.d[w] == s1.hit_dl[m].d) { hit_m = true; matched_w[w] = true; }
      }
      if (hit_m) s1.hit_dl[m].cov++;
    }
    int found = 0;
    for (int w = 0; w < HWAYS && found < alloc_per_srch; w++) {
      if (!((s1a.uniq >> w) & 1u) || matched_w[w]) continue;
      if (found == 0) { s1.unm0_any = true; s1.unm0_d = s1a.d[w]; }
      else            { s1.unm1_any = true; s1.unm1_d = s1a.d[w]; }
      found++;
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
    int e = -1;
    for (int i = 0; i < DPCS; i++) if (tab[i].v && tab[i].pc == a.pc) { e = i; break; }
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

// ---------------------------------------------------------------------------------------------------------------
// Timely-Berti: Unified Hardware Timely-Stride Engine (dcache_pf_tstride.sv)
//   * Shares BertiHw's latency infrastructure (infl/pfi+LATEFIX/pfl -> registered lat_fb_q), trnq, reqq, xq/xans
//   * 3-stage hazard-free pipeline (S1: UniTab[32] CAM+stride+EWMA, S2: zero-divider tSteps+offsets, S3: HWM+launch)
//   * Zero hardware divider: leading-one exponent + 3-bit mantissa 8-entry reciprocal LUT (11b x 5b -> shift)
//   * Streaming 2-slot L1 Near + 2-slot L2 Far burst generators (no 32-entry candq CAM, 1 candidate/cycle/channel)
// ---------------------------------------------------------------------------------------------------------------
class TimelyStrideHw {
 public:
  static constexpr int UNIS = 32;
  static constexpr int DEG_L1 = 4;
  static constexpr int MAX_LA = 32;
  static constexpr int STRM_N = 2;
  static constexpr uint32_t CYC_MASK = (1u << 20) - 1u;

  struct UniE {
    bool v = false;
    uint32_t pc = 0;
    uint8_t lru = 0;
    uint32_t last_vline = 0;
    int8_t stride = 0;        // signed 8b [-64..+64]
    uint8_t conf = 0;         // 3b [0..7]
    uint32_t last_t = 0;      // 20b
    uint16_t per_q4 = 0;      // 12b [0, 4..4095]
    uint16_t lat_ewma = 0;    // 11b [0, 4..1024]
    bool l1_hwm_v = false;
    uint32_t last_l1 = 0;
    bool l2_hwm_v = false;
    uint32_t last_l2 = 0;
  };

  struct Pipe1a {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    uint32_t cyc = 0;
  };

  struct Pipe1 {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    int8_t stride = 0;
    uint16_t lat = 64;   // 11b [8..1024]
    uint16_t per = 64;   // 12b [4..4095]
  };

  struct Pipe2 {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    int8_t stride = 0;
    uint8_t tsteps = 2;       // 6b [2..32]
    int16_t ts_off = 0;       // 13b signed: tsteps * stride
    uint8_t pre = 1;          // 3b [1..4]
    int16_t pre_off = 0;      // 10b signed: pre * stride
    uint8_t l2_cap_j = 2;     // 4b [2..8]
    int16_t l2_cold_off = 0;  // 11b signed: l2_cap_j * stride
  };

  struct StreamE {
    uint32_t cur = 0;
    uint32_t end = 0;
    int8_t stride = 0;
    uint32_t trig_vpage = 0;  // 26b: trig_vline[31:6]
    uint32_t trig_ppn = 0;    // 20b: trig_pline[25:6]
    bool vaneg = false;
    uint8_t left = 0;         // 6b [1..32]
  };

  struct StreamPeek {
    bool v = false;
    bool same_page = false;
    uint32_t sp_line = 0;
    uint8_t vcolor = 0;
    uint64_t xp_va = 0;
  };

  struct LatFb {
    bool v = false;
    uint32_t pc = 0;
    uint16_t lat = 0;
  };

  UniE uni[UNIS];
  uint16_t lat_avg = 64;
  Pipe1a p1a;
  Pipe1 p1;
  Pipe2 p2;
  StreamE l1_q[STRM_N];
  int l1_head = 0, l1_cnt = 0;
  StreamE l2_q[STRM_N];
  int l2_head = 0, l2_cnt = 0;

  // Diagnostics (PF_STATS=1)
  uint64_t st_trig = 0, st_l1_gen = 0, st_l2_gen = 0, st_tsteps_sum = 0;

  static uint8_t approx_tsteps(uint16_t lat, uint16_t per) {
    // Zero-divider leading-one exponent + 3-bit mantissa 8-entry reciprocal LUT
    static constexpr uint8_t kRecip[8] = {16, 14, 13, 12, 11, 10, 9, 9};
    uint32_t per_ext = (uint32_t(per) << 1);
    int e = 2;
    int m = 0;
    for (int b = 2; b <= 11; b++) {
      if ((per >> b) & 1u) {
        e = b;
        m = int((per_ext >> (b - 2)) & 7u);
      }
    }
    uint32_t prod = uint32_t(lat) * uint32_t(kRecip[m]);
    uint32_t round_mask = (1u << e) - 1u;
    uint32_t t = (prod + round_mask) >> e;
    if (t < 2u) t = 2u;
    if (t > uint32_t(MAX_LA)) t = uint32_t(MAX_LA);
    return uint8_t(t);
  }

  static StreamPeek peek_stream(const StreamE *q, int head, int cnt) {
    StreamPeek r;
    if (cnt == 0) return r;
    const StreamE &s = q[head];
    r.v = true;
    r.same_page = ((s.cur >> 6) == s.trig_vpage);
    r.sp_line = (s.trig_ppn << 6) | (s.cur & 63u);
    r.vcolor = static_cast<uint8_t>(s.trig_vpage & 3u);
    const uint64_t hi = s.vaneg ? ~uint64_t(0x3fffffffffull) : 0ull;
    r.xp_va = hi | (uint64_t(s.cur) << 6);
    return r;
  }

  StreamPeek peek_l1() const { return peek_stream(l1_q, l1_head, l1_cnt); }
  StreamPeek peek_l2() const { return peek_stream(l2_q, l2_head, l2_cnt); }

  // Advance all 4 pipeline stages (S1a->S1b->S2->S3) + latency EWMA + stream queues on clock edge
  // (matches dcache_pf_tstride.sv W5-D 1-cycle S1a->S1b cut)
  void step(uint32_t cyc, bool trn_v, uint32_t trn_pc, uint32_t trn_vline, uint32_t trn_pline, bool trn_vaneg,
            const LatFb &lat_fb, bool l1_ack, bool l2_ack) {
    // --- Stage 1a combinational: UniTab[32] PC CAM + alloc/LRU ---
    int s1a_hit_idx = -1;
    for (int i = 0; i < UNIS; i++) {
      if (uni[i].v && uni[i].pc == trn_pc) { s1a_hit_idx = i; break; }
    }
    int s1a_vic_idx = -1;
    for (int i = 0; i < UNIS; i++) if (!uni[i].v) { s1a_vic_idx = i; break; }
    if (s1a_vic_idx < 0) {
      s1a_vic_idx = 0;
      for (int i = 0; i < UNIS; i++) if (uni[i].lru == UNIS - 1) { s1a_vic_idx = i; break; }
    }
    const bool s1a_hit_any = (s1a_hit_idx >= 0);
    const int s1a_e = s1a_hit_any ? s1a_hit_idx : s1a_vic_idx;
    const uint8_t s1a_old_lru = s1a_hit_any ? uni[s1a_e].lru : uint8_t(UNIS - 1);
    const bool s1a_alloc_new = trn_v && !s1a_hit_any;
    Pipe1a next_p1a;
    if (trn_v && s1a_hit_any) {
      next_p1a = {true, uint8_t(s1a_hit_idx), trn_vline, trn_pline, trn_vaneg, cyc};
    }

    // --- Stage 1b combinational: stride match + Q4 period EWMA (from registered p1a) ---
    bool s1b_reset_hwm = false;
    bool s1b_step_hit = false;
    bool s1b_per_we = false;
    bool s1b_ignore = false;
    bool s1b_mismatch = false;
    int8_t s1b_new_stride = 0;
    uint8_t s1b_new_conf = 0;
    uint16_t s1b_np = 0;
    Pipe1 next_p1;

    if (p1a.v) {
      const UniE &u = uni[p1a.idx];
      const int32_t d32 = int32_t(p1a.vline - u.last_vline);
      const int32_t s32 = int32_t(u.stride);
      const bool is_k1 = (u.stride != 0) && (d32 == s32);
      const bool is_k2 = (u.stride != 0) && (u.conf >= 2) && (d32 == (s32 << 1));
      const bool is_k3 = (u.stride != 0) && (u.conf >= 2) && (d32 == ((s32 << 1) + s32));
      const bool is_k4 = (u.stride != 0) && (u.conf >= 2) && (d32 == (s32 << 2));
      const bool is_strag = (u.stride != 0) && (u.conf >= 3) && (d32 == -s32 || d32 == -(s32 << 1));
      if (is_k1 || is_k2 || is_k3 || is_k4) {
        s1b_step_hit = true;
        s1b_new_conf = (u.conf < 7) ? uint8_t(u.conf + 1) : uint8_t(7);
        const uint32_t dt = (p1a.cyc - u.last_t) & CYC_MASK;
        uint16_t new_per = u.per_q4;
        if (dt <= 255u) {
          s1b_per_we = true;
          uint32_t sq4 = 0;
          if (is_k1)      sq4 = (dt << 4);
          else if (is_k2) sq4 = (dt << 3);
          else if (is_k3) sq4 = ((dt << 4) + (dt << 2) + dt) >> 2;
          else            sq4 = (dt << 2);
          if (sq4 < 4u) sq4 = 4u;
          if (sq4 > 4095u) sq4 = 4095u;
          uint32_t np = (u.per_q4 == 0) ? sq4 : (uint32_t(u.per_q4) - (uint32_t(u.per_q4) >> 3) + (sq4 >> 3));
          if (np < 4u) np = 4u;
          if (np > 4095u) np = 4095u;
          s1b_np = uint16_t(np);
          new_per = s1b_np;
        }
        if (s1b_new_conf >= 3) {
          uint16_t lat_use = u.lat_ewma ? u.lat_ewma : lat_avg;
          if (lat_use < 8u) lat_use = 8u;
          if (lat_use > 1024u) lat_use = 1024u;
          uint16_t per_use = new_per ? new_per : uint16_t(64);
          if (per_use < 4u) per_use = 4u;
          if (per_use > 4095u) per_use = 4095u;
          next_p1 = {true, p1a.idx, p1a.vline, p1a.pline, p1a.vaneg, u.stride, lat_use, per_use};
        }
      } else if (d32 == 0 || is_strag) {
        s1b_ignore = true;
      } else {
        s1b_mismatch = true;
        s1b_new_conf = (u.conf > 0) ? uint8_t(u.conf - 1) : uint8_t(0);
        if (s1b_new_conf == 0) {
          s1b_reset_hwm = true;
          s1b_new_stride = (d32 >= -64 && d32 <= 64) ? int8_t(d32) : int8_t(0);
        } else {
          s1b_new_stride = u.stride;
        }
      }
    }

    // --- Stage 2 combinational: zero-divider tSteps + stride offsets (from registered p1) ---
    Pipe2 next_p2;
    if (p1.v && !(s1b_reset_hwm && p1.idx == p1a.idx) && !(s1a_alloc_new && p1.idx == uint8_t(s1a_e))) {
      const uint8_t ts = approx_tsteps(p1.lat, p1.per);
      const uint8_t pre = uint8_t((ts - 1u < 4u) ? (ts - 1u) : 4u);
      const uint8_t l2cap = uint8_t((ts < 8u) ? ts : 8u);
      next_p2.v = true;
      next_p2.idx = p1.idx;
      next_p2.vline = p1.vline;
      next_p2.pline = p1.pline;
      next_p2.vaneg = p1.vaneg;
      next_p2.stride = p1.stride;
      next_p2.tsteps = ts;
      next_p2.ts_off = int16_t(int32_t(ts) * int32_t(p1.stride));
      next_p2.pre = pre;
      next_p2.pre_off = int16_t(int32_t(pre) * int32_t(p1.stride));
      next_p2.l2_cap_j = l2cap;
      next_p2.l2_cold_off = int16_t(int32_t(l2cap) * int32_t(p1.stride));
    }

    // --- Stage 3 combinational: HWM check + L1 Near / L2 Far burst launch (from registered p2) ---
    bool l1_launch = false, l2_launch = false;
    StreamE l1_new{}, l2_new{};
    bool s3_upd_l1_hwm = false, s3_upd_l2_hwm = false;
    uint32_t s3_new_l1_hwm = 0, s3_new_l2_hwm = 0;
    const bool s3_act = p2.v && !(s1b_reset_hwm && p2.idx == p1a.idx) && !(s1a_alloc_new && p2.idx == uint8_t(s1a_e));

    if (s3_act) {
      st_trig++;
      st_tsteps_sum += p2.tsteps;
      const int32_t s32 = int32_t(p2.stride);
      const bool s_neg = (p2.stride < 0);
      const uint32_t abs_s = uint32_t(s_neg ? -s32 : s32);
      const int32_t win_lim = int32_t(abs_s << 5); // 32 * |s|
      const uint32_t base1 = p2.vline + uint32_t(int32_t(p2.ts_off));
      const uint32_t end1 = base1 + uint32_t((s32 << 1) + s32); // base1 + 3*s
      const uint32_t hi2 = end1 + uint32_t(int32_t(p2.ts_off)); // end1 + tSteps*s (l2_mult=2)

      // L1 Near HWM
      const UniE &u3 = uni[p2.idx];
      const uint32_t lo1 = base1 - uint32_t(s32);
      const int32_t d_lo = s_neg ? int32_t(lo1 - u3.last_l1) : int32_t(u3.last_l1 - lo1);
      const int32_t d_hi = s_neg ? int32_t(end1 - u3.last_l1) : int32_t(u3.last_l1 - end1);
      const bool inWin = u3.l1_hwm_v && (d_lo >= 0) && (d_hi <= win_lim);
      if (inWin) {
        if (d_hi < 0) {
          l1_launch = true;
          l1_new = {u3.last_l1 + uint32_t(s32), end1, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, 8};
          s3_upd_l1_hwm = true;
          s3_new_l1_hwm = end1;
        }
      } else {
        l1_launch = true;
        l1_new = {base1 - uint32_t(int32_t(p2.pre_off)), end1, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg,
                  uint8_t(p2.pre + DEG_L1)};
        s3_upd_l1_hwm = true;
        s3_new_l1_hwm = end1;
      }

      // L2 Far HWM
      const int32_t f_lo = s_neg ? int32_t(end1 - u3.last_l2) : int32_t(u3.last_l2 - end1);
      const int32_t f_hi = s_neg ? int32_t(hi2 - u3.last_l2) : int32_t(u3.last_l2 - hi2);
      const bool fIn = u3.l2_hwm_v && (f_lo >= 0) && (f_hi <= win_lim);
      if (fIn) {
        if (f_hi < 0) {
          l2_launch = true;
          l2_new = {u3.last_l2 + uint32_t(s32), hi2, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, 32};
          s3_upd_l2_hwm = true;
          s3_new_l2_hwm = hi2;
        }
      } else {
        const uint32_t hi2_cold = end1 + uint32_t(int32_t(p2.l2_cold_off));
        l2_launch = true;
        l2_new = {end1 + uint32_t(s32), hi2_cold, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, p2.l2_cap_j};
        s3_upd_l2_hwm = true;
        s3_new_l2_hwm = hi2_cold;
      }
    }

    // --- Commit registers (non-blocking order) ---
    // 1. Latency feedback EWMA (from registered lat_fb)
    if (lat_fb.v) {
      uint16_t lc = lat_fb.lat;
      if (lc < 4u) lc = 4u;
      if (lc > 1024u) lc = 1024u;
      uint16_t na = uint16_t(lat_avg - (lat_avg >> 3) + (lc >> 3));
      if (na < 8u) na = 8u;
      lat_avg = na;
      for (int i = 0; i < UNIS; i++) {
        if (uni[i].v && uni[i].pc == lat_fb.pc) {
          if (uni[i].lat_ewma == 0) uni[i].lat_ewma = lc;
          else uni[i].lat_ewma = uint16_t(uni[i].lat_ewma - (uni[i].lat_ewma >> 2) + (lc >> 2));
        }
      }
    }

    // 2. Stage 3 HWM writeback
    if (s3_upd_l1_hwm) { uni[p2.idx].l1_hwm_v = true; uni[p2.idx].last_l1 = s3_new_l1_hwm; }
    if (s3_upd_l2_hwm) { uni[p2.idx].l2_hwm_v = true; uni[p2.idx].last_l2 = s3_new_l2_hwm; }

    // 3. Stage 1b UniTab commit (overrides S3 HWM on s1b_reset_hwm)
    if (s1b_step_hit) {
      uni[p1a.idx].conf = s1b_new_conf;
      if (s1b_per_we) uni[p1a.idx].per_q4 = s1b_np;
      uni[p1a.idx].last_vline = p1a.vline;
      uni[p1a.idx].last_t = p1a.cyc;
    } else if (s1b_mismatch) {
      uni[p1a.idx].conf = s1b_new_conf;
      uni[p1a.idx].stride = s1b_new_stride;
      if (s1b_reset_hwm) {
        uni[p1a.idx].per_q4 = 0;
        uni[p1a.idx].l1_hwm_v = false;
        uni[p1a.idx].l2_hwm_v = false;
      }
      uni[p1a.idx].last_vline = p1a.vline;
      uni[p1a.idx].last_t = p1a.cyc;
    }
    (void)s1b_ignore;

    // 4. Stage 1a LRU & alloc commit (overrides lat_ewma/hwm/S1b on s1a_alloc_new)
    if (trn_v) {
      for (int i = 0; i < UNIS; i++) {
        if (uni[i].v && i != s1a_e && uni[i].lru < s1a_old_lru) uni[i].lru++;
      }
      uni[s1a_e].lru = 0;
      if (s1a_alloc_new) {
        uni[s1a_e] = UniE{};
        uni[s1a_e].v = true;
        uni[s1a_e].pc = trn_pc;
        uni[s1a_e].lru = 0;
        uni[s1a_e].last_vline = trn_vline;
        uni[s1a_e].last_t = cyc;
      }
    }

    // 5. Advance pipeline regs
    p1a = next_p1a;
    p1 = next_p1;
    p2 = next_p2;

    // 5. Update streaming burst queues (step head on ack, then push new launch)
    auto upd_strm = [](StreamE *q, int &head, int &cnt, bool ack, bool launch, const StreamE &ns, uint64_t &stat_gen) {
      if (ack && cnt > 0) {
        stat_gen++;
        StreamE &h = q[head];
        const int32_t s32 = int32_t(h.stride);
        const bool s_neg = (h.stride < 0);
        const uint32_t next_cur = h.cur + uint32_t(s32);
        const bool past_end = s_neg ? (int32_t(next_cur - h.end) < 0) : (int32_t(h.end - next_cur) < 0);
        if (h.left <= 1 || past_end) {
          head = (head + 1) & (STRM_N - 1);
          cnt--;
        } else {
          h.cur = next_cur;
          h.left--;
        }
      }
      if (launch) {
        if (cnt == STRM_N) {
          head = (head + 1) & (STRM_N - 1);
          cnt--;
        }
        q[(head + cnt) & (STRM_N - 1)] = ns;
        cnt++;
      }
    };
    upd_strm(l1_q, l1_head, l1_cnt, l1_ack, l1_launch, l1_new, st_l1_gen);
    upd_strm(l2_q, l2_head, l2_cnt, l2_ack, l2_launch, l2_new, st_l2_gen);
  }
};

// ---------------------------------------------------------------------------------------------------------------
class DataPrefetcher {
 public:
  // ---- combinational inputs (set by the L1D in stage 2 of the current cycle) ----
  PfAccess acc[LSU_LDU_COUNT];
  PfFill fill_in;   // EXP-048: the line the L1D fills this cycle
  bool s2_pf_alloc_v = false;     // S2 actually allocated an L1 prefetch MSHR (!no_fill)
  uint32_t s2_pf_alloc_line = 0;  // physical line of S2-allocated L1 prefetch MSHR
  // ---- combinational output (stage 1 of the L1D): head of the request FIFO ----
  bool head_valid() const { return enabled_ && !reqq.empty(); }
  uint32_t head_addr() const { return reqq.front().line << 6; }
  bool head_llc_only() const { return reqq.front().llc; }
  uint8_t head_vcolor() const { return static_cast<uint8_t>(reqq.front().vcolor & 3u); }
  // set by the L1D in stage 1: the head was sent to the tag probe this cycle
  bool head_taken = false;
  bool enabled() const { return enabled_; }

  DataPrefetcher()
      : reqq("pf_reqq", 1), stride("pf_stride", PF_TRAIN_PORTS, PF_TRAIN_PORTS) {
    enabled_ = pf::param("ENABLE", 1) != 0;   // default on; PF_ENABLE=0 turns the prefetcher off
    pc_stats_ = std::getenv("PF_STATS") != nullptr;
    const char *k = std::getenv("PF_KIND");   // EXP-048: 0 = h1 (default), 1 = Best-Offset (Bop.h, parameters PF_BOP_*)
    kind_ = k ? std::atoi(k) : 4;
    if (kind_ == 1) { bop_ = new Bop("PF_BOP"); g_bop_l1 = bop_; }
    if (kind_ == 4) {
      const char *a = std::getenv("PF_BERTI_HWALLOC");
      if (a) bertihw_.alloc_per_srch = std::max(1, std::atoi(a));
    }
    if (kind_ == 2 || kind_ == 3) {   // EXP-048 Berti (3: together with h1): defaults = the best EXP-043 variant (ALLOC + 64 history ways)
      auto g = [](const char *n, int d) { const char *v = std::getenv(n); return v ? std::atoi(v) : d; };
      berti_.deg = g("PF_BERTI_DEG", 12);
      berti_.hi = g("PF_BERTI_HI", 65);
      berti_.lo = g("PF_BERTI_LO", 35);
      berti_.alloc_found = g("PF_BERTI_ALLOC", 1) != 0;
      berti_.hw = std::max(1, std::min(BertiPf::HWAYS, g("PF_BERTI_HW", 64)));
      berti_.hdedup = g("PF_BERTI_HDEDUP", 0);
      berti_.late_fix = g("PF_BERTI_LATEFIX", 1) != 0;
      berti_.far_first = g("PF_BERTI_FAR", 0) != 0;
      bappend_ = g("PF_BERTI_APPEND", 0) != 0;
      bramp_ = g("PF_BERTI_RAMP", 0);
      bva_ = g("PF_BERTI_VA", 0) != 0;
      berti_.cross_page = bva_;
      bxlate_ = g("PF_BERTI_XLATE", 1);
      bwalk_ = g("PF_BERTI_WALK", 0) != 0;
      bxport_ = g("PF_BERTI_XPORT", 0) != 0;   // cross-page translations per cycle (a DTLB lookup each; the rest dropped)
      brf_n_ = std::max(0, std::min(256, g("PF_BERTI_RFILT", 64)));   // recently pushed lines not queued again (0 = off)
    }
  }

  // end of cycle: consume the inputs, update the state
  void seq() {
    bxlate_used_ = 0;
    if (head_taken) {
      if ((kind_ == 2 || kind_ == 3) && !reqq.front().llc) berti_.pf_issued(reqq.front().line, sim_time);
      reqq.pop();
    }
    head_taken = false;
    if (!enabled_) {
      if (g_l2_ext_pf_in) g_l2_ext_pf_in(false, 0);
      clear_in();
      return;
    }
    if (pc_stats_)
      for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const PfAccess &a = acc[i];
        if (a.valid && a.miss) { g_pf_stats.pc_miss[a.pc].first++; g_pf_stats.off_miss[(a.paddr >> 9) & 7]++; }
        if (a.valid && a.pf_hit) { g_pf_stats.pc_miss[a.pc].second++; g_pf_stats.off_pfu[(a.paddr >> 9) & 7]++; }
      }
    if (kind_ == 1) { seq_bop(); return; }
    if (kind_ == 2) { seq_berti(); return; }
    if (kind_ == 4) { seq_berti_hw(); return; }

    // EXP-048 PF_KIND=3: h1 and Berti together (one FIFO push per cycle: h1 stride burst > Berti > h1 LLC next-line)
    if (kind_ == 3 && fill_in.valid) berti_.fill((fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS), fill_in.is_prefetch, sim_time);
    // 1. the stride generator pushes one candidate per cycle (page-limited, de-duplicated against the FIFO)
    bool port_used = false;
    if (gen.valid) {
      port_used = true;
      const uint32_t line = gen.next;
      if ((line >> 6) != (gen.base >> 6)) {          // stay inside the 4 KiB page: no translation is needed
        gen.valid = false;
      } else {
        push_candidate(line, /*llc=*/false);
        gen.pushed++;
        gen.next = (gen.next + uint32_t(gen.stride)) & pf::wmask(PF_LINE_BITS);
        if (--gen.left == 0) gen.valid = false;
      }
    }
    if (kind_ == 3 && !port_used && g_pf_xans_n > 0) {
      port_used = true;
      push_candidate(g_pf_xans[0].line, g_pf_xans[0].llc);
      for (int i = 1; i < g_pf_xans_n; i++) g_pf_xans[i - 1] = g_pf_xans[i];
      g_pf_xans_n--;
    }
    if (kind_ == 3 && !port_used && bn_head < bn_cnt) {
      port_used = true;
      push_candidate(bcand[bn_head].line, bcand[bn_head].llc);
      berti_.st_pushed++;
      bn_head++;
    }
    // 2. the LLC next-line engine uses the FIFO write port only when the stride generator did not
    if (!port_used && gen2.valid) {
      const uint32_t line = gen2.next;
      if ((line >> 6) != (gen2.base >> 6)) {
        gen2.valid = false;
      } else {
        push_candidate(line, /*llc=*/true);
        gen2.next = (gen2.next + 1) & pf::wmask(PF_LINE_BITS);
        if (--gen2.left == 0) gen2.valid = false;
      }
    }
    // 3. training on the events registered in the previous cycle (keeps the prefetcher off the L1D stage-2 path)
    for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) train(q_acc[k]);
    if (kind_ == 3) for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) berti_train(q_acc[k]);

    // 4. input registers: the first PF_TRAIN_PORTS events (in load-port order) that are misses or first uses of prefetched lines
    {
      PfAccess nq[PF_TRAIN_PORTS];
      int taken = 0;
      for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const PfAccess &a = acc[i];
        if (!a.valid || !(a.miss || a.pf_hit)) continue;
        if (taken >= PF_TRAIN_PORTS) continue;
        nq[taken++] = a;
      }
      for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
    }
    clear_in();
    reqq.tick(); stride.tick();
  }

 private:
  void clear_in() {
    for (auto &a : acc) a = PfAccess{};
    fill_in = PfFill{};
    s2_pf_alloc_v = false;
    s2_pf_alloc_line = 0;
  }

  // EXP-048 Best-Offset in place of h1: the fill writes RR, every registered trigger asks for X + D; the candidates wait in a
  // small buffer and go into the request FIFO one per cycle (its one write port)
  void seq_bop() {
    if (fill_in.valid) bop_->fill(fill_in.paddr >> 6, fill_in.is_prefetch);
    if (!bop_pend_.empty()) { push_candidate(bop_pend_.front(), /*llc=*/false); bop_pend_.pop_front(); bop_->stats_sent++; }
    for (int k = 0; k < PF_TRAIN_PORTS; k++) {
      if (!q_acc[k].valid) continue;
      bop_->stats_useful += q_acc[k].pf_hit;
      uint32_t out[8];
      const int n = bop_->trigger((q_acc[k].paddr >> 6) & pf::wmask(PF_LINE_BITS), out, 8);
      for (int i = 0; i < n; i++) {
        if (bop_pend_.size() >= 8) bop_pend_.pop_front();
        bop_pend_.push_back(out[i]);
      }
    }
    PfAccess nq[PF_TRAIN_PORTS];
    int taken = 0;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      const PfAccess &a = acc[i];
      if (!a.valid || !(a.miss || a.pf_hit) || taken >= PF_TRAIN_PORTS) continue;
      nq[taken++] = a;
    }
    for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
    clear_in();
    reqq.tick(); stride.tick();
  }

  // Timely-Berti (Unified Far-Berti Prefetcher, PF_KIND=4): exact RTL spec for dcache_pf.sv + dcache_pf_tstride.sv.
  void seq_berti_hw() {
    // 0. Forward previous cycle's registered ext_pf output to AXI_L2 (matches posedge clk sampling in l2_cache)
    if (g_l2_ext_pf_in) g_l2_ext_pf_in(ext_pf_r_v_, ext_pf_r_line_ << 6);

    // 1. Stage 1: pop srchq -> next_hist1 (must read hist before step 4 bertihw_.record() modifies hist)
    bool has_next_hist1 = false;
    BertiHw::HistStage1 next_hist1;
    // Shared single hist_q read port: training dedup (tset) takes priority over search H1 (sset)
    const bool trn_v_cur = (bertihw_.trnq_n > 0);
    const bool hist_rd_ok =
        !trn_v_cur || (BertiHw::hset(bertihw_.srchq[0].pc) == BertiHw::hset(bertihw_.trnq[0].pc));
    if (!bertihw_.srch_pipe.v && !bertihw_.hist1_pipe.v && !bertihw_.tab1a_pipe.v &&
        bertihw_.srchq_n > 0 && hist_rd_ok) {
      BertiHw::SrchEv ev = bertihw_.srchq[0];
      for (int i = 1; i < bertihw_.srchq_n; i++) bertihw_.srchq[i - 1] = bertihw_.srchq[i];
      bertihw_.srchq_n--;
      next_hist1 = bertihw_.eval_hist_s1(ev);
      has_next_hist1 = true;
    }

    // 2. Push previous cycle's registered L1 candidate to reqq; arbitrate 3 channels (L1 reqq, L2 ext_pf, xq)
    if (push_r_v_) push_candidate(push_r_line_, /*llc=*/false, push_r_vcolor_);

    // W4-4: 1-cycle registered pf_xans input buffer (xans_r_) -> xa_q_ (matches dcache_pf xans_r_*_q)
    for (int q = 0; q < xans_r_n_; q++) {
      if (xa_cnt_ < 8) xa_q_[xa_cnt_++] = xans_r_[q];
    }
    const bool xa_pop = (xa_cnt_ > 0);
    const PfXAns xa_head = xa_pop ? xa_q_[0] : PfXAns{};
    if (xa_pop) {
      for (int i = 1; i < xa_cnt_; i++) xa_q_[i - 1] = xa_q_[i];
      xa_cnt_--;
    }
    xans_r_n_ = 0;
    for (int q = 0; q < g_pf_xans_n && xans_r_n_ < 4; q++) xans_r_[xans_r_n_++] = g_pf_xans[q];
    g_pf_xans_n = 0;

    const TimelyStrideHw::StreamPeek ts_l1 = tstride_.peek_l1();
    const TimelyStrideHw::StreamPeek ts_l2 = tstride_.peek_l2();
    const BertiHw::GenPeek gp = bertihw_.gen_best;

    // Channel A: L1 reqq (priority: xans[!llc] > ts_l1[sp] > gen[sp & !llc])
    bool next_push_v = false;
    uint32_t next_push_line = 0;
    uint8_t next_push_vcolor = 0;
    bool ts_l1_sp_win = false, gen_l1_sp_win = false;
    if (xa_pop && !xa_head.llc) {
      next_push_v = true; next_push_line = xa_head.line; next_push_vcolor = xa_head.vcolor;
    } else if (ts_l1.v && ts_l1.same_page) {
      next_push_v = true; next_push_line = ts_l1.sp_line; next_push_vcolor = ts_l1.vcolor;
      ts_l1_sp_win = true;
    } else if (gp.v && gp.same_page && !gp.llc) {
      next_push_v = true; next_push_line = gp.sp_line; next_push_vcolor = gp.vcolor;
      gen_l1_sp_win = true;
    }

    // Channel B: L2 direct ext_pf (priority: xans[llc] > ts_l2[sp] > gen[sp & llc])
    bool next_ext_v = false;
    uint32_t next_ext_line = 0;
    bool ts_l2_sp_win = false, gen_l2_sp_win = false;
    if (xa_pop && xa_head.llc) {
      next_ext_v = true; next_ext_line = xa_head.line;
    } else if (ts_l2.v && ts_l2.same_page) {
      next_ext_v = true; next_ext_line = ts_l2.sp_line;
      ts_l2_sp_win = true;
    } else if (gp.v && gp.same_page && gp.llc) {
      next_ext_v = true; next_ext_line = gp.sp_line;
      gen_l2_sp_win = true;
    }

    // Channel C: Cross-page xq (priority: ts_l1[xp] > gen[xp] > ts_l2[xp, drop if xq_n >= 6])
    bool ts_l1_xp_win = false, gen_xp_win = false, ts_l2_xp_win = false, ts_l2_xp_drop = false;
    if (ts_l1.v && !ts_l1.same_page) {
      g_pf_xq.push({ts_l1.xp_va, false});
      ts_l1_xp_win = true;
    } else if (gp.v && !gp.same_page) {
      g_pf_xq.push({gp.xp_va, gp.llc});
      gen_xp_win = true;
    } else if (ts_l2.v && !ts_l2.same_page) {
      if (g_pf_xq.n < 6) {
        g_pf_xq.push({ts_l2.xp_va, true});
        ts_l2_xp_win = true;
      } else {
        ts_l2_xp_drop = true;
      }
    }

    const bool ts_l1_ack = ts_l1_sp_win || ts_l1_xp_win;
    const bool ts_l2_ack = ts_l2_sp_win || ts_l2_xp_win || ts_l2_xp_drop;
    const bool gen_ack   = gen_l1_sp_win || gen_l2_sp_win || gen_xp_win;

    push_r_v_ = next_push_v; push_r_line_ = next_push_line; push_r_llc_ = false; push_r_vcolor_ = next_push_vcolor;
    ext_pf_r_v_ = next_ext_v; ext_pf_r_line_ = next_ext_line;

    // 3. Stage F1: pfi/infl fill CAM match (from 1-cycle registered fill_r_q_); W5-D F1->F2 pipeline cut
    const uint32_t fill_pline = fill_r_line_;
    int pfi_fill_idx = -1;
    uint32_t pfi_fill_t = 0;
    if (fill_r_v_) {
      for (int i = 0; i < BertiHw::PFI_N; i++) {
        if (bertihw_.pfi[i].v && bertihw_.pfi[i].pline == fill_pline) {
          pfi_fill_idx = i;
          pfi_fill_t = bertihw_.pfi[i].t;
          break;
        }
      }
    }
    int infl_fill_idx = -1;
    uint32_t infl_fill_pc = 0, infl_fill_vline = 0, infl_fill_t = 0;
    if (fill_r_v_ && !fill_r_is_pf_) {
      for (int i = 0; i < BertiHw::INFL; i++) {
        if (bertihw_.infl[i].v && bertihw_.infl[i].pline == fill_pline) {
          infl_fill_idx = i;
          infl_fill_pc = bertihw_.infl[i].pc;
          infl_fill_vline = bertihw_.infl[i].vline;
          infl_fill_t = bertihw_.infl[i].t;
          break;
        }
      }
    }

    const bool infl_fl_any = (infl_fill_idx >= 0);
    // 3b. Stage F2: latency arithmetic, LATEFIX compare, pfl CAM write, srchq push & lat_fb (from f1_*_q_)
    const uint32_t f2_pfi_diff = (f1_cyc_q_ - f1_pfi_t_q_) & BertiHw::CYC_MASK;
    const uint16_t f2_pf_fill_lat = uint16_t(f2_pfi_diff > 4095u ? 4095u : f2_pfi_diff);
    const uint32_t f2_dem_diff = (f1_cyc_q_ - f1_infl_t_q_) & BertiHw::CYC_MASK;
    const uint16_t f2_dem_lat = uint16_t(f2_dem_diff > 4095u ? 4095u : f2_dem_diff);
    const uint16_t f2_fl_lat =
        (f1_pfi_v_q_ && f2_pfi_diff <= 4000u && f2_pf_fill_lat > f2_dem_lat) ? f2_pf_fill_lat : f2_dem_lat;

    int pfl_wr_idx = -1;
    if (f1_pfi_is_pf_q_ && f1_pfi_v_q_) {
      for (int k = 0; k < BertiHw::PFL_N; k++) {
        if (bertihw_.pfl[k].v && bertihw_.pfl[k].pline == f1_pfi_pline_q_) { pfl_wr_idx = k; break; }
      }
    }

    TimelyStrideHw::LatFb next_lat_fb{};
    if (f1_infl_v_q_) {
      bertihw_.push_srch({f1_infl_pc_q_, f1_infl_vline_q_, f1_infl_t_q_, f2_fl_lat});
      next_lat_fb = {true, f1_infl_pc_q_, f2_fl_lat};
    }

    // 4. Pop 1 training event from trnq -> hist + tab trigger + tstride 4-stage step
    int pfl_rd_idx = -1;
    BertiHw::TrnEv trn_ev{};
    bool trig_go = false;
    const bool trn_pop = (bertihw_.trnq_n > 0);
    if (trn_pop) {
      trn_ev = bertihw_.trnq[0];
      for (int i = 1; i < bertihw_.trnq_n; i++) bertihw_.trnq[i - 1] = bertihw_.trnq[i];
      bertihw_.trnq_n--;
      if (trn_ev.miss) {
        bool have = false;
        for (int i = 0; i < BertiHw::INFL; i++) {
          if (i != infl_fill_idx && bertihw_.infl[i].v && bertihw_.infl[i].pline == trn_ev.pline) have = true;
        }
        if (!have) {
          if (infl_fill_idx >= 0) { bertihw_.infl[infl_fill_idx].v = false; infl_fill_idx = -1; }
          bertihw_.infl[bertihw_.infl_ptr] = {true, trn_ev.pline, trn_ev.vline, trn_ev.pc, bertihw_.cyc};
          bertihw_.infl_ptr = (bertihw_.infl_ptr + 1) & (BertiHw::INFL - 1);
        }
      } else {
        for (int i = 0; i < BertiHw::PFL_N; i++) {
          if (bertihw_.pfl[i].v && bertihw_.pfl[i].pline == trn_ev.pline) {
            bertihw_.push_srch({trn_ev.pc, trn_ev.vline, bertihw_.cyc, bertihw_.pfl[i].lat});
            if (!next_lat_fb.v) next_lat_fb = {true, trn_ev.pc, bertihw_.pfl[i].lat};
            pfl_rd_idx = i;
            break;
          }
        }
      }
      bertihw_.record(trn_ev.pc, trn_ev.vline);
      trig_go = bertihw_.start_gen(trn_ev);
    }
    if (infl_fill_idx >= 0) bertihw_.infl[infl_fill_idx].v = false;
    bertihw_.step_gen_reg(trig_go, gen_ack);

    // Step TimelyStrideHw (uses registered lat_fb_q_ from previous cycle); skip completely when idle.
    if (trn_pop || tstride_.p1a.v || tstride_.p1.v || tstride_.p2.v || lat_fb_q_.v || ts_l1_ack || ts_l2_ack) {
      tstride_.step(bertihw_.cyc, trn_pop, trn_ev.pc, trn_ev.vline, trn_ev.pline, trn_ev.vaneg,
                    lat_fb_q_, ts_l1_ack, ts_l2_ack);
    }
    lat_fb_q_ = next_lat_fb;

    // Commit pfi (F1) and pfl (F2) updates
    if (pfi_r_v_) bertihw_.pf_issued(pfi_r_line_);
    if (pfi_fill_idx >= 0) bertihw_.pfi[pfi_fill_idx].v = false;
    if (f1_pfi_is_pf_q_ && f1_pfi_v_q_) {
      if (pfl_wr_idx >= 0) {
        bertihw_.pfl[pfl_wr_idx].lat = f2_pf_fill_lat;
      } else {
        bertihw_.pfl[bertihw_.pfl_ptr] = {true, f1_pfi_pline_q_, f2_pf_fill_lat};
        bertihw_.pfl_ptr = (bertihw_.pfl_ptr + 1) & (BertiHw::PFL_N - 1);
      }
    }
    if (pfl_rd_idx >= 0) bertihw_.pfl[pfl_rd_idx].v = false;
    f1_infl_v_q_ = infl_fl_any;
    f1_infl_pc_q_ = infl_fill_pc;
    f1_infl_vline_q_ = infl_fill_vline;
    f1_infl_t_q_ = infl_fill_t;
    f1_pfi_v_q_ = (pfi_fill_idx >= 0);
    f1_pfi_is_pf_q_ = fill_r_is_pf_;
    f1_pfi_pline_q_ = fill_pline;
    f1_pfi_t_q_ = pfi_fill_t;
    f1_cyc_q_ = bertihw_.cyc;
    pfi_r_v_ = s2_pf_alloc_v;
    pfi_r_line_ = s2_pf_alloc_line;
    fill_r_v_ = fill_in.valid;
    fill_r_line_ = (fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS);
    fill_r_is_pf_ = fill_in.is_prefetch;

    // 4b. Evaluate active pipeline stages lazily (eval_tab_s1a reads tab before commit_tab_s2 writes it), then advance.
    const bool has_srch_pipe = bertihw_.srch_pipe.v;
    BertiHw::TabStage1a next_tab1a;
    if (has_srch_pipe) next_tab1a = bertihw_.eval_tab_s1a(bertihw_.srch_pipe);
    if (bertihw_.tab_pipe.v) bertihw_.commit_tab_s2(bertihw_.tab_pipe);
    if (bertihw_.tab1a_pipe.v) bertihw_.tab_pipe = bertihw_.eval_tab_s1b(bertihw_.tab1a_pipe);
    else bertihw_.tab_pipe.v = false;
    if (has_srch_pipe) bertihw_.tab1a_pipe = next_tab1a;
    else bertihw_.tab1a_pipe.v = false;
    if (bertihw_.hist1_pipe.v) bertihw_.srch_pipe = bertihw_.eval_hist_dedup(bertihw_.hist1_pipe);
    else bertihw_.srch_pipe.v = false;
    if (has_next_hist1) bertihw_.hist1_pipe = next_hist1;
    else bertihw_.hist1_pipe.v = false;

    // 5. Enqueue up to PF_TRAIN_PORTS new load miss/pf_hit events into trnq
    int taken = 0;
    for (int i = 0; i < LSU_LDU_COUNT && taken < PF_TRAIN_PORTS; i++) {
      const PfAccess &a = acc[i];
      if (!a.valid || !(a.miss || a.pf_hit)) continue;
      if (bertihw_.trnq_n < BertiHw::TRNQ_N) {
        bertihw_.trnq[bertihw_.trnq_n++] = {
          a.pc, uint32_t(a.va >> 6), (a.paddr >> 6) & pf::wmask(PF_LINE_BITS), ((a.va >> 38) & 1ull) != 0, a.miss
        };
      }
      taken++;
    }
    bertihw_.cyc = (bertihw_.cyc + 1u) & BertiHw::CYC_MASK;
    clear_in();
    reqq.tick();
  }

  void seq_berti() {
    if (fill_in.valid) berti_.fill((fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS), fill_in.is_prefetch, sim_time);
    if (g_pf_xans_n > 0) {   // EXP-048 XPORT: a translated cross-page candidate takes this cycle's FIFO push
      push_candidate(g_pf_xans[0].line, g_pf_xans[0].llc);
      for (int i = 1; i < g_pf_xans_n; i++) g_pf_xans[i - 1] = g_pf_xans[i];
      g_pf_xans_n--;
    } else if (bn_head < bn_cnt) {
      push_candidate(bcand[bn_head].line, bcand[bn_head].llc);
      berti_.st_pushed++;
      if (brf_n_ > 0) { brf_[brf_ptr_] = bcand[bn_head].line + 1; brf_ptr_ = (brf_ptr_ + 1) % brf_n_; }
      bn_head++;
    }
    for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) berti_train(q_acc[k]);
    PfAccess nq[PF_TRAIN_PORTS];
    int taken = 0;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      const PfAccess &a = acc[i];
      if (!a.valid || !(a.miss || a.pf_hit) || taken >= PF_TRAIN_PORTS) continue;
      nq[taken++] = a;
    }
    for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
    clear_in();
    reqq.tick(); stride.tick();
  }

  // one registered training event: Berti learns, its candidates (with the page-start ramp) go to the pending buffer
  void berti_train(const PfAccess &a) {
    {
      const uint32_t pline = (a.paddr >> 6) & pf::wmask(PF_LINE_BITS);
      const uint32_t line = bva_ ? uint32_t(a.va >> 6) : pline;   // virtual mode: the training / target lines are virtual
      if (a.miss) berti_.miss(a.pc, line, sim_time, pline); else berti_.pf_hit(a.pc, line, sim_time, pline);
      BertiPf::Cand c[64];
      int n = berti_.trigger(a.pc, line, c);
      if (bva_) {   // EXP-048: virtual targets -> physical lines: same page from the trigger's frame, another page by a DTLB lookup
        int m = 0;
        for (int i = 0; i < n; i++) {
          const uint32_t t = c[i].line;
          if ((t >> 6) == (line >> 6)) {
            c[m++] = {((pline >> 6) << 6) | (t & 63u), c[i].llc};
            continue;
          }
          if (bxport_) {   // translated on a real DTLB port by the LSU (next cycles)
            g_pf_xq.push({(a.va & ~uint64_t(0x3fffffffffull)) | (uint64_t(t) << 6), c[i].llc});
            continue;
          }
          if (bxlate_used_ >= bxlate_) { g_pf_stats.x_port++; continue; }
          bxlate_used_++;
          uint32_t pa = 0;
          const uint64_t tva = (a.va & ~uint64_t(0x3fffffffffull)) | (uint64_t(t) << 6);   // (the line keeps 32 bits of the vaddr)
          if (g_pf_translate && g_pf_translate(pa, tva)) { g_pf_stats.x_ok++; c[m++] = {(pa >> 6) & pf::wmask(PF_LINE_BITS), c[i].llc}; }
          else { g_pf_stats.x_miss++; if (bwalk_) g_pf_walk.push(tva); }
        }
        n = m;
      }
      if (bramp_ > 0 && a.miss && n > 0) {   // EXP-048 PF_BERTI_RAMP=n: a demand miss also asks for the lines below the nearest timely
        int dmin = 64;                         // L1 delta (X+1 .. X+dmin-1, at most n, same page), first: a page start is not covered
        for (int i = 0; i < n; i++) if (!c[i].llc) { const int d = int(c[i].line - line); if (d > 0 && d < dmin) dmin = d; }
        BertiPf::Cand r[64];
        int m = 0;
        for (int d = 1; d < dmin && d <= bramp_ && m < 64; d++) {
          const uint32_t t = line + uint32_t(d);
          if ((t >> 6) != (line >> 6)) break;
          r[m++] = {t, false};
        }
        for (int i = 0; i < n && m < 64; i++) r[m++] = c[i];
        for (int i = 0; i < m; i++) c[i] = r[i];
        n = m;
      }
      if (brf_n_ > 0) {   // EXP-048: drop candidates pushed recently (in steady state only the farthest delta is a new line)
        int m = 0;
        for (int i = 0; i < n; i++) {
          bool recent = false;
          for (int j = 0; j < brf_n_ && !recent; j++) recent = brf_[j] == c[i].line + 1;
          if (!recent) c[m++] = c[i]; else st_rfilt_++;
        }
        n = m;
      }
      if (n > 0 && bappend_) {   // EXP-048 PF_BERTI_APPEND=1: queue behind the pending candidates (oldest dropped when full)
        const int cap = int(sizeof(bcand) / sizeof(bcand[0]));
        int m = 0;
        BertiPf::Cand t[sizeof(bcand) / sizeof(bcand[0]) + 64];
        for (int i = bn_head; i < bn_cnt; i++) t[m++] = bcand[i];
        for (int i = 0; i < n; i++) {
          bool dup = false;
          for (int j = 0; j < m && !dup; j++) dup = t[j].line == c[i].line;
          if (dup) continue;
          if (m == cap) { for (int j = 1; j < m; j++) t[j - 1] = t[j]; m--; berti_.st_replaced++; }
          t[m++] = c[i];
        }
        for (int i = 0; i < m; i++) bcand[i] = t[i];
        bn_head = 0;
        bn_cnt = m;
      } else if (n > 0) {
        berti_.st_replaced += uint64_t(bn_cnt - bn_head);
        bn_cnt = std::min(n, int(sizeof(bcand) / sizeof(bcand[0])));
        for (int i = 0; i < bn_cnt; i++) bcand[i] = c[i];
        bn_head = 0;
      }
    }
  }

  void push_candidate(uint32_t line, bool llc, uint8_t vcolor = 0) {
    const bool dup = reqq.contains([&](const PfReqE &x) { return x.line == line; }, PF_LINE_BITS);
    if (dup) { g_pf_stats.q_dup++; return; }
    if (reqq.count() == PF_QUEUE) g_pf_stats.q_full++; else g_pf_stats.q_push++;
    PfReqE e; e.line = line; e.llc = llc; e.vcolor = vcolor & 3u;
    reqq.push(e);   // a full queue drops the candidate
  }

  // A stride burst: the first candidate is DIST strides after the trigger line, then one every stride (a new trigger replaces it).
  void start_gen(uint32_t base_line, int32_t stride_lines) {
    gen.valid = true;
    gen.base = base_line;
    gen.stride = stride_lines;
    gen.next = (base_line + uint32_t(stride_lines * PF_DIST)) & pf::wmask(PF_LINE_BITS);
    gen.left = PF_DEGREE;
    gen.pushed = 0;
  }

  void train(const PfAccess &a) {
    const uint32_t line = (a.paddr >> 6) & pf::wmask(PF_LINE_BITS);
    if (a.miss) {  // LLC engine: the next PF_LLC_LINES lines of every load miss
      gen2.valid = true; gen2.base = line; gen2.next = (line + 1) & pf::wmask(PF_LINE_BITS); gen2.left = PF_LLC_LINES;
    }
    // single global stride entry: allocate on the first event, then compare the line distance with the stored stride
    PfStrideE e = stride.rd(0);
    if (!e.valid) {
      PfStrideE n; n.valid = 1; n.last = line; n.stride = 0; n.conf = 0;
      stride.wr(0, n);
      return;
    }
    const int64_t d = pf::sext((line - e.last) & pf::wmask(PF_LINE_BITS), PF_LINE_BITS);
    if (d == 0) return;                                   // same line again: no update
    const bool in_range = d >= -(int64_t(1) << (PF_STRIDE_BITS - 1)) && d < (int64_t(1) << (PF_STRIDE_BITS - 1));
    const int64_t cur = pf::sext(e.stride, PF_STRIDE_BITS);
    if (in_range && d == cur) {
      if (e.conf < 3) e.conf++;
    } else if (e.conf > 0) {
      e.conf--;
      if (e.conf == 0 && in_range) e.stride = uint32_t(d) & pf::wmask(PF_STRIDE_BITS);
    } else {
      e.stride = in_range ? (uint32_t(d) & pf::wmask(PF_STRIDE_BITS)) : 0;
    }
    e.last = line;
    stride.wr(0, e);
    const int32_t sv = int32_t(pf::sext(e.stride, PF_STRIDE_BITS));
    if (e.conf >= uint32_t(PF_CONF_THR) && sv != 0) start_gen(line, sv);
  }

  PfAccess q_acc[PF_TRAIN_PORTS];   // registered training events (selected in the previous cycle)
  struct Gen { bool valid = false; uint32_t next = 0, base = 0, pushed = 0; int32_t stride = 0; int left = 0; } gen;
  struct Gen2 { bool valid = false; uint32_t next = 0, base = 0; int left = 0; } gen2;
  pf::Fifo<PfReqE, PF_QUEUE> reqq;
  pf::Table<PfStrideE, 1> stride;
  bool enabled_ = false;
  int kind_ = 0;
  bool pc_stats_ = false;
  Bop *bop_ = nullptr;
  std::deque<uint32_t> bop_pend_;
  BertiPf berti_;
  BertiHw bertihw_;
  TimelyStrideHw tstride_;
  bool f1_infl_v_q_ = false;
  uint32_t f1_infl_pc_q_ = 0;
  uint32_t f1_infl_vline_q_ = 0;
  uint32_t f1_infl_t_q_ = 0;
  bool f1_pfi_v_q_ = false;
  bool f1_pfi_is_pf_q_ = false;
  uint32_t f1_pfi_pline_q_ = 0;
  uint32_t f1_pfi_t_q_ = 0;
  uint32_t f1_cyc_q_ = 0;
  TimelyStrideHw::LatFb lat_fb_q_;
  bool pfi_r_v_ = false;
  uint32_t pfi_r_line_ = 0;
  bool fill_r_v_ = false;
  uint32_t fill_r_line_ = 0;
  bool fill_r_is_pf_ = false;
  bool ext_pf_r_v_ = false;
  uint32_t ext_pf_r_line_ = 0;
  bool push_r_v_ = false;
  uint32_t push_r_line_ = 0;
  bool push_r_llc_ = false;
  uint8_t push_r_vcolor_ = 0;
  PfXAns xa_q_[8] = {};
  int xa_cnt_ = 0;
  PfXAns xans_r_[4] = {};
  int xans_r_n_ = 0;
  uint32_t brf_[256] = {};   // recently pushed lines + 1 (0 = empty)
  int brf_n_ = 0, brf_ptr_ = 0;
  uint64_t st_rfilt_ = 0;
  bool bappend_ = false;
  int bramp_ = 0;
  bool bva_ = false;
  bool bwalk_ = false;
  bool bxport_ = false;
  int bxlate_ = 1, bxlate_used_ = 0;
  BertiPf::Cand bcand[24];
  int bn_head = 0, bn_cnt = 0;
};
