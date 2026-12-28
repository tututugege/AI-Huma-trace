#pragma once
// Shared L1D prefetcher sideband hooks, cross-page translation queues, access/fill event
// structs, and model-only diagnostic statistics. Kept lightweight so LSU / PMU / MSHR /
// AxiSubsystem do not need to include the full prefetcher implementations.
#include "config.h"
#include <cstdint>
#include <map>
#include <utility>

constexpr int PF_LINE_BITS = PA_LINE_BITS;  // physical line number (64 B lines, PA_BITS-bit physical address)

inline void extern_reset_xq();

// EXP-048: the L1D prefetcher's translation of a virtual address (a side-effect-free DTLB lookup, set by the LSU);
// false when the DTLB does not hold the page.
inline bool (*g_pf_translate)(uint64_t &pa, uint64_t va) = nullptr;

// Timely-Berti: registered 1-line/cycle direct-to-L2 prefetch sideband (dcache_pf ext_pf_r_q -> l2_cache ext_pf_q).
inline void (*g_l2_ext_pf_in)(bool valid, uint64_t line_addr) = nullptr;
inline bool (*g_l2_ext_pf_full)() = nullptr;

// Optional model-only report callback for alternate DSE prefetchers (e.g. PF_KIND=1 BOP).
inline void (*g_pf_extra_report)() = nullptr;

// EXP-048 PF_BERTI_WALK=1: pages whose translation a cross-page candidate missed; the LSU sends one to the DTLB on a
// free load port while no walk is in flight (a miss there starts the walk: the translation is prefetched).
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

// EXP-048 PF_BERTI_XPORT=1 / Timely-Berti: cross-page candidates are translated on real DTLB ports.
struct PfXReq { uint64_t va = 0; bool llc = false; };
struct PfXQ {
  static constexpr int N = PF_XQ_N;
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

struct PfXAns { uint32_t line = 0; bool llc = false; uint8_t vcolor = 0; uint16_t utag = 0; bool utag_valid = false; };
inline PfXAns g_pf_xans[8];
inline int g_pf_xans_n = 0;

inline void extern_reset_xq() {
  g_pf_xq.pushed = g_pf_xq.dropped = g_pf_xq.sent = g_pf_xq.hit = g_pf_xq.miss = g_pf_xq.fault = 0;
  g_pf_walk.pushed = g_pf_walk.sent = g_pf_walk.hit = g_pf_walk.walk = g_pf_walk.fault = 0;
}

struct PfStats {  // model-only counters, not hardware
  uint64_t issued = 0, useful = 0, late = 0, demand_miss = 0, demand_hit = 0;   // read by the PMU
  // EXP-048 diagnostics: what became of each candidate / tag probe (model-only)
  uint64_t q_push = 0, q_dup = 0, q_full = 0;                          // request FIFO: pushed / already queued / FIFO full
  uint64_t pr_alloc = 0, pr_present = 0, pr_inflight = 0, pr_nomshr = 0;   // probe outcomes
  std::map<uint32_t, std::pair<uint64_t, uint64_t>> pc_miss;   // PF_STATS: load PC -> {demand misses, pf first uses}
  uint64_t x_ok = 0, x_miss = 0, x_port = 0;   // virtual-mode cross-page candidates: translated / DTLB miss / no port
  uint64_t off_miss[8] = {}, off_pfu[8] = {};   // PF_STATS: misses / pf first uses by 8-line bin in 4 KiB page
  void diag_reset() {
    q_push = q_dup = q_full = pr_alloc = pr_present = pr_inflight = pr_nomshr = 0;
    pc_miss.clear();
    x_ok = x_miss = x_port = 0;
    extern_reset_xq();
    for (auto &x : off_miss) x = 0;
    for (auto &x : off_pfu) x = 0;
  }
};
inline PfStats g_pf_stats;

// A1-v2: 15-bit ASID-mixed linear-address micro-tag (utag) hash: folds Sv39 VA[38:14] (25b) + 16b eff_asid
// Exact 16b/way ({uvalid, utag[14:0]}) = 64b/set in existing 4 x 256x64 1RW HS RF SRAM macros (0 extra area, 32x lower collision!)
inline uint16_t dcache_utag_hash(uint64_t va, uint16_t eff_asid) {
  const uint32_t v0 = static_cast<uint32_t>((va >> 14) & 0x7FFFu);  // VA[28:14]
  const uint32_t v1 = static_cast<uint32_t>((va >> 29) & 0x3FFu);   // VA[38:29]
  const uint32_t a0 = static_cast<uint32_t>(eff_asid & 0x7FFFu);
  const uint32_t a1 = static_cast<uint32_t>((eff_asid >> 15) & 1u) << 14;
  constexpr uint32_t kMask = (1u << DCACHE_UTAG_BITS) - 1u;
  return static_cast<uint16_t>((v0 ^ v1 ^ a0 ^ a1) & kMask);
}
// Keep alias for any callers during transition
inline uint16_t dcache_utag_hash10(uint64_t va, uint16_t eff_asid) {
  return dcache_utag_hash(va, eff_asid);
}

// One load access seen at stage 2 of the L1D pipeline.
struct PfAccess {
  bool valid = false;
  uint64_t paddr = 0;
  bool miss = false;     // L1D miss (new, or merged into an in-flight line)
  bool pf_hit = false;   // hit on a line brought in by a prefetch and not used before
  uint32_t pc = 0;       // load PC
  uint64_t va = 0;       // load virtual address
  uint16_t asid = 0;     // effective Sv39 ASID (0 in bare/M-mode)
};

// One line written into the L1D.
struct PfFill {
  bool valid = false;
  uint64_t paddr = 0;
  bool is_prefetch = false;
};
