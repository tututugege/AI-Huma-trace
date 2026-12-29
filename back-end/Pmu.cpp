#include "DseCap.h"
#include "IntWbankExp.h"
#include "PfStats.h"
#include <vector>
#include "Pmu.h"
#include "env.h"
#include "config.h"
#include <algorithm>
#include <cstring>

namespace {
const char *const kName[] = {
#define PMU_EV(NAME, GROUP, WIDTH, DESC) #NAME,
#include "pmu_events.def"
#undef PMU_EV
};
const char *const kGroup[] = {
#define PMU_EV(NAME, GROUP, WIDTH, DESC) #GROUP,
#include "pmu_events.def"
#undef PMU_EV
};
const char *const kDesc[] = {
#define PMU_EV(NAME, GROUP, WIDTH, DESC) DESC,
#include "pmu_events.def"
#undef PMU_EV
};
constexpr int kMaxCommit = COMMIT_WIDTH;
constexpr int kOccBins = 17;  // histogram bins: occupancy in sixteenths of capacity (+ full)

}  // namespace


void Pmu::init_from_env() {
  const SimEnv &e = sim_env();
  enabled = e.pmu;
  if (!enabled) return;
  out_prefix = e.pmu_out;
  interval = e.pmu_interval;
  pcprof = e.pmu_pcprof;
  reset();
}

void Pmu::reset() {
  std::memset(total, 0, sizeof(total));
  g_pf_stats.diag_reset();   // EXP-048: the prefetch diagnostics cover the measurement window only
  g_int_wbank_stats.reset();
  if (g_measure_reset_hook) g_measure_reset_hook();
  cur = PmuVec{};
  recovering = false;
  pc_stat.clear();
  h_commit.assign(kMaxCommit + 1, 0);
  h_rob.assign(kOccBins, 0);
  h_ldq.assign(kOccBins, 0);
  h_stq.assign(kOccBins, 0);
  h_mlp.assign(LDQ_SIZE + 1, 0);
  identity_violations = 0;
  ncycles = 0;
  std::memset(series_last, 0, sizeof(series_last));
  series_next = interval;
  if (series) { std::fclose(series); series = nullptr; }
}

void Pmu::finish_cycle() {
  ncycles++;
  if (interval && ncycles >= series_next) {
    if (!series) {
      series = std::fopen((out_prefix + "_series.csv").c_str(), "w");
      if (series) {
        std::fprintf(series, "cycle");
        for (int e = 0; e < PMU_NUM; e++) std::fprintf(series, ",%s", kName[e]);
        std::fprintf(series, "\n");
      }
    }
    if (series) {
      std::fprintf(series, "%llu", (unsigned long long)ncycles);
      for (int e = 0; e < PMU_NUM; e++) {
        std::fprintf(series, ",%llu", (unsigned long long)(total[e] - series_last[e]));
        series_last[e] = total[e];
      }
      std::fprintf(series, "\n");
    }
    series_next += interval;
  }
}

void Pmu::accumulate() {
  for (int e = 0; e < PMU_NUM; e++) total[e] += cur.v[e];
  // slot identity: every slot of the cycle is in exactly one bucket
  const uint64_t slots = cur.v[PMU_SLOT_FIRE] + cur.v[PMU_SLOT_KILLED] + cur.v[PMU_SLOT_FE_EMPTY] +
                         cur.v[PMU_SLOT_BE_ROB_FULL] + cur.v[PMU_SLOT_BE_FLUSH_WAIT] + cur.v[PMU_SLOT_BE_SERIAL] +
                         cur.v[PMU_SLOT_BE_LDQ_FULL] + cur.v[PMU_SLOT_BE_STQ_FULL] + cur.v[PMU_SLOT_BE_IQ_FULL];
  if (slots != DECODE_WIDTH) identity_violations++;
  uint64_t iq_sub = 0;  // the IQ stall split must add up to SLOT_BE_IQ_FULL
  for (int q = 0; q < IQ_PMU_NUM; q++) iq_sub += cur.v[PMU_SLOT_BE_IQ_SPACE_INT + q] + cur.v[PMU_SLOT_BE_IQ_WIDTH_INT + q];
  if (iq_sub != cur.v[PMU_SLOT_BE_IQ_FULL]) identity_violations++;
  // the empty slots: recovery, rename / IDU stall, ICache, ITLB, other, each in exactly one
  if (cur.v[PMU_SLOT_FE_EMPTY] != cur.v[PMU_SLOT_FE_RECOV_MISPRED] + cur.v[PMU_SLOT_FE_RECOV_FLUSH] + cur.v[PMU_SLOT_REN_NOPREG] +
                                  cur.v[PMU_SLOT_REN_ROBFULL] + cur.v[PMU_SLOT_IDU_NOBRTAG] + cur.v[PMU_SLOT_FE_ICACHE] +
                                  cur.v[PMU_SLOT_FE_ITLB] + cur.v[PMU_SLOT_FE_OTHER])
    identity_violations++;
  finish_cycle();
}

void Pmu::close() {
  if (series) { std::fclose(series); series = nullptr; }
}

void Pmu::report(uint64_t instructions) {
  if (!enabled) return;
  const double cyc = total[PMU_CYCLES] ? (double)total[PMU_CYCLES] : 1.0;
  const double slots = cyc * DECODE_WIDTH;
  auto T = [&](PmuEvent e) { return (double)total[e]; };
  auto pct = [&](double x) { return 100.0 * x / slots; };
  const char *G = "\033[38;5;33m", *Z = "\033[0m";

  std::printf("%s========================= PMU (EXP-013) =========================%s\n", G, Z);
  std::printf("%-24s %16s %10s  %s\n", "event", "count", "per-cycle", "meaning");
  const char *last_group = "";
  for (int e = 0; e < PMU_NUM; e++) {
    if (std::strcmp(last_group, kGroup[e]) != 0) { std::printf("-- %s\n", kGroup[e]); last_group = kGroup[e]; }
    std::printf("%-24s %16llu %10.4f  %s\n", kName[e], (unsigned long long)total[e], total[e] / cyc, kDesc[e]);
  }
  std::printf("slot identity violations: %llu (must be 0)\n", (unsigned long long)identity_violations);
  std::printf("INSTRET %llu vs committed %llu (equal; a checkpoint run stops mid-cycle, up to %d more may be counted here)\n",
              (unsigned long long)total[PMU_INSTRET], (unsigned long long)instructions, COMMIT_WIDTH - 1);

  // ---- top-down tree ----
  const double fire = T(PMU_SLOT_FIRE), retired = T(PMU_INSTRET);
  const double wrong_path = std::max(0.0, fire - retired);  // dispatched, never committed: flushed later
  const double recov = T(PMU_SLOT_FE_RECOV_MISPRED) + T(PMU_SLOT_FE_RECOV_FLUSH);
  const double killed = T(PMU_SLOT_KILLED);
  const double bad_spec = wrong_path + recov + killed;
  // empty slots while rename / the IDU wait for a backend resource (physical register, RenLog/ROB, branch tag) are Backend Bound
  const double ren_stall = T(PMU_SLOT_REN_NOPREG) + T(PMU_SLOT_REN_ROBFULL) + T(PMU_SLOT_IDU_NOBRTAG);
  const double fe = T(PMU_SLOT_FE_EMPTY) - recov - ren_stall;
  const double be = T(PMU_SLOT_BE_ROB_FULL) + T(PMU_SLOT_BE_FLUSH_WAIT) + T(PMU_SLOT_BE_SERIAL) + T(PMU_SLOT_BE_LDQ_FULL) +
                    T(PMU_SLOT_BE_STQ_FULL) + T(PMU_SLOT_BE_IQ_FULL) + ren_stall;
  std::printf("%s*********Top-Down Analysis (PMU counters only; %d slots per cycle)*********%s\n", G, DECODE_WIDTH, Z);
  std::printf("Total Slots      : %.0f\n", slots);
  std::printf("Retiring         : %6.2f%%\n", pct(retired));
  std::printf("Bad Speculation  : %6.2f%%\n", pct(bad_spec));
  std::printf("  - Wrong-path work (dispatched, flushed): %6.2f%%\n", pct(wrong_path));
  std::printf("  - Mispredict recovery bubbles          : %6.2f%%\n", pct(T(PMU_SLOT_FE_RECOV_MISPRED)));
  std::printf("  - Flush recovery bubbles               : %6.2f%%\n", pct(T(PMU_SLOT_FE_RECOV_FLUSH)));
  std::printf("  - Killed in the dispatch stage         : %6.2f%%\n", pct(killed));
  std::printf("Frontend Bound   : %6.2f%%\n", pct(fe));
  std::printf("  - Fetch latency  (ICache %.2f%% + ITLB %.2f%%)\n", pct(T(PMU_SLOT_FE_ICACHE)), pct(T(PMU_SLOT_FE_ITLB)));
  std::printf("  - Fetch bandwidth: %6.2f%%\n", pct(T(PMU_SLOT_FE_OTHER)));
  std::printf("Backend Bound    : %6.2f%%\n", pct(be));
  std::printf("  - Rename / IDU stall (empty dispatch slots): no free physical register %.2f%%, ROB/RenLog full %.2f%%, no branch tag %.2f%%\n",
              pct(T(PMU_SLOT_REN_NOPREG)), pct(T(PMU_SLOT_REN_ROBFULL)), pct(T(PMU_SLOT_IDU_NOBRTAG)));
  std::printf("  - Dispatch blocked (SLOT_BE): %6.2f%%\n", pct(be - ren_stall));
  const double mem = T(PMU_SLOT_BE_HEAD_MISS) + T(PMU_SLOT_BE_HEAD_MEM);
  std::printf("  by ROB head  : Memory %.2f%% (L1D miss %.2f%%, L1D hit/other %.2f%%)  Core %.2f%% (exec %.2f%%, head done %.2f%%)\n",
              pct(mem), pct(T(PMU_SLOT_BE_HEAD_MISS)), pct(T(PMU_SLOT_BE_HEAD_MEM)),
              pct(T(PMU_SLOT_BE_HEAD_CORE) + T(PMU_SLOT_BE_HEAD_DONE)), pct(T(PMU_SLOT_BE_HEAD_CORE)), pct(T(PMU_SLOT_BE_HEAD_DONE)));
  std::printf("  by resource  : ROB %.2f%%  IQ %.2f%%  LDQ %.2f%%  STQ %.2f%%  flush-wait %.2f%%  serial %.2f%%\n",
              pct(T(PMU_SLOT_BE_ROB_FULL)), pct(T(PMU_SLOT_BE_IQ_FULL)), pct(T(PMU_SLOT_BE_LDQ_FULL)), pct(T(PMU_SLOT_BE_STQ_FULL)),
              pct(T(PMU_SLOT_BE_FLUSH_WAIT)), pct(T(PMU_SLOT_BE_SERIAL)));

  {
    static const char *const nm[IQ_PMU_NUM] = {"INT", "MEM", "STD", "BR", "FP"};
    static constexpr int cap[IQ_PMU_NUM] = {IQ_INT_SIZE * 2, IQ_MEM_SIZE, CFG_STD_IQ_SIZE, 0, CFG_FP_IQ_SIZE};
    std::printf("  IQ stall (%% of slots, no-room/width): ");
    for (int q = 0; q < IQ_PMU_NUM; q++)
      std::printf(" %s %.2f/%.2f", nm[q], pct(T(static_cast<PmuEvent>(PMU_SLOT_BE_IQ_SPACE_INT + q))),
                  pct(T(static_cast<PmuEvent>(PMU_SLOT_BE_IQ_WIDTH_INT + q))));
    std::printf("\n  IQ avg occupancy:");
    for (int q = 0; q < IQ_PMU_NUM; q++)
      std::printf(" %s %.1f/%d", nm[q], T(static_cast<PmuEvent>(PMU_OCC_IQ_INT + q)) / cyc, cap[q]);
    std::printf("\n");
  }

  // ---- derived metrics ----
  const double ki = std::max(1.0, T(PMU_INSTRET)) / 1000.0;
  std::printf("%s*********Derived*********%s\n", G, Z);
  std::printf("IPC %.4f | commit/cycle histogram:", T(PMU_INSTRET) / cyc);
  for (int i = 0; i <= kMaxCommit; i++) std::printf(" %d:%.1f%%", i, 100.0 * h_commit[i] / cyc);
  std::printf("\n");
  std::printf("MPKI  branch %.3f  jalr %.3f  ret %.3f | branch mispredict rate %.2f%% (of %llu)\n", T(PMU_COMMIT_MISPRED_BR) / ki,
              T(PMU_COMMIT_MISPRED_JALR) / ki, T(PMU_COMMIT_MISPRED_RET) / ki,
              T(PMU_COMMIT_BRANCH) ? 100.0 * T(PMU_COMMIT_MISPRED_BR) / T(PMU_COMMIT_BRANCH) : 0.0, (unsigned long long)total[PMU_COMMIT_BRANCH]);
  std::printf("MPKI  ICache %.3f  ITLB %.3f  L1D-load %.3f | L1D load miss rate %.2f%%\n", T(PMU_ICACHE_MISS) / ki, T(PMU_ITLB_MISS) / ki,
              T(PMU_DC_LD_MISS) / ki, (T(PMU_DC_LD_HIT) + T(PMU_DC_LD_MISS)) ? 100.0 * T(PMU_DC_LD_MISS) / (T(PMU_DC_LD_HIT) + T(PMU_DC_LD_MISS)) : 0.0);
  std::printf("MLP (avg outstanding L1D load misses while >= 1): %.2f | cycles with a miss outstanding %.1f%%\n",
              T(PMU_CYC_LD_MISS_OUT) ? T(PMU_DC_LD_MISS_OUT) / T(PMU_CYC_LD_MISS_OUT) : 0.0, 100.0 * T(PMU_CYC_LD_MISS_OUT) / cyc);
  std::printf("avg occupancy: ROB %.1f/%d  LDQ %.1f/%d  STQ %.1f/%d\n", T(PMU_OCC_ROB) / cyc, ROB_NUM, T(PMU_OCC_LDQ) / cyc, LDQ_SIZE,
              T(PMU_OCC_STQ) / cyc, STQ_SIZE);
  std::printf("prefetch: issued %llu useful %llu late %llu (accuracy %.1f%%)\n", (unsigned long long)total[PMU_PF_ISSUED],
              (unsigned long long)total[PMU_PF_USEFUL], (unsigned long long)total[PMU_PF_LATE],
              T(PMU_PF_ISSUED) ? 100.0 * T(PMU_PF_USEFUL) / T(PMU_PF_ISSUED) : 0.0);
  std::printf("MDP: violations %llu (%.3f MPKI)  wait_cycles %llu (%.3f ld/cyc)  false_waits %llu (%.3f MPKI)\n",
              (unsigned long long)total[PMU_MDP_VIOLATION], T(PMU_MDP_VIOLATION) / ki,
              (unsigned long long)total[PMU_MDP_WAIT_CYCLES], T(PMU_MDP_WAIT_CYCLES) / cyc,
              (unsigned long long)total[PMU_MDP_FALSE_WAIT], T(PMU_MDP_FALSE_WAIT) / ki);
  std::printf("[PF-PROBE] queue: pushed %llu dup %llu full %llu | probe: alloc %llu present %llu in-mshr %llu no-mshr %llu\n",
              (unsigned long long)g_pf_stats.q_push, (unsigned long long)g_pf_stats.q_dup, (unsigned long long)g_pf_stats.q_full,
              (unsigned long long)g_pf_stats.pr_alloc, (unsigned long long)g_pf_stats.pr_present, (unsigned long long)g_pf_stats.pr_inflight,
              (unsigned long long)g_pf_stats.pr_nomshr);
  if (!g_pf_stats.pc_miss.empty()) {   // EXP-048: where in the 4 KiB page the misses / first uses of prefetched lines fall
    std::printf("[PF-PAGEPOS] line-in-page bins 0-7 8-15 ... 56-63 | miss:");
    for (auto x : g_pf_stats.off_miss) std::printf(" %llu", (unsigned long long)x);
    std::printf(" | pf_first_use:");
    for (auto x : g_pf_stats.off_pfu) std::printf(" %llu", (unsigned long long)x);
    std::printf("\n");
  }
  if (!g_pf_stats.pc_miss.empty()) {   // EXP-048: PCs with the most L1D demand misses (PF_STATS)
    std::vector<std::pair<uint64_t, uint32_t>> v;
    for (auto &kv : g_pf_stats.pc_miss) v.push_back({kv.second.first, kv.first});
    std::sort(v.rbegin(), v.rend());
    for (size_t i = 0; i < v.size() && i < 12; i++)
      std::printf("[PF-PCMISS] pc=%#x miss %llu pf_first_use %llu\n", v[i].second, (unsigned long long)v[i].first,
                  (unsigned long long)g_pf_stats.pc_miss[v[i].second].second);
  }
  if (g_pf_stats.x_ok + g_pf_stats.x_miss + g_pf_stats.x_port)
    std::printf("[PF-XPAGE] cross-page candidates: translated %llu dtlb-miss %llu no-lookup-left %llu\n", (unsigned long long)g_pf_stats.x_ok,
                (unsigned long long)g_pf_stats.x_miss, (unsigned long long)g_pf_stats.x_port);
  if (g_pf_xq.pushed)
    std::printf("[PF-XPORT] cross-page translations on DTLB ports: queued %llu dropped %llu sent %llu hit %llu miss %llu fault %llu\n",
                (unsigned long long)g_pf_xq.pushed, (unsigned long long)g_pf_xq.dropped, (unsigned long long)g_pf_xq.sent,
                (unsigned long long)g_pf_xq.hit, (unsigned long long)g_pf_xq.miss, (unsigned long long)g_pf_xq.fault);
  if (g_pf_walk.pushed)
    std::printf("[PF-WALK] prefetch translations: queued %llu sent %llu dtlb-hit %llu walk %llu fault %llu\n",
                (unsigned long long)g_pf_walk.pushed, (unsigned long long)g_pf_walk.sent, (unsigned long long)g_pf_walk.hit,
                (unsigned long long)g_pf_walk.walk, (unsigned long long)g_pf_walk.fault);
  if (g_pf_extra_report) g_pf_extra_report();   // EXP-048
  g_int_wbank_stats.report();

  // ---- CSV ----
  if (FILE *f = std::fopen((out_prefix + "_events.csv").c_str(), "w")) {
    std::fprintf(f, "event,group,count\n");
    for (int e = 0; e < PMU_NUM; e++) std::fprintf(f, "%s,%s,%llu\n", kName[e], kGroup[e], (unsigned long long)total[e]);
    std::fclose(f);
  }
  if (FILE *f = std::fopen((out_prefix + "_hist.csv").c_str(), "w")) {
    std::fprintf(f, "hist,bin,cycles\n");
    for (size_t i = 0; i < h_commit.size(); i++) std::fprintf(f, "commit_per_cycle,%zu,%llu\n", i, (unsigned long long)h_commit[i]);
    for (size_t i = 0; i < h_rob.size(); i++) std::fprintf(f, "rob_occ_16ths,%zu,%llu\n", i, (unsigned long long)h_rob[i]);
    for (size_t i = 0; i < h_ldq.size(); i++) std::fprintf(f, "ldq_occ_16ths,%zu,%llu\n", i, (unsigned long long)h_ldq[i]);
    for (size_t i = 0; i < h_stq.size(); i++) std::fprintf(f, "stq_occ_16ths,%zu,%llu\n", i, (unsigned long long)h_stq[i]);
    for (size_t i = 0; i < h_mlp.size(); i++) std::fprintf(f, "outstanding_ld_miss,%zu,%llu\n", i, (unsigned long long)h_mlp[i]);
    std::fclose(f);
  }
  if (pcprof)
    if (FILE *f = std::fopen((out_prefix + "_pc.csv").c_str(), "w")) {
      std::vector<std::pair<uint32_t, PmuPcStat>> v(pc_stat.begin(), pc_stat.end());
      std::sort(v.begin(), v.end(), [](const auto &a, const auto &b) { return a.second.stall_slots > b.second.stall_slots; });
      std::fprintf(f, "pc,type,commits,head_cycles,head_miss_cycles,stall_slots,mispreds\n");
      for (const auto &kv : v)
        std::fprintf(f, "0x%08x,%d,%llu,%llu,%llu,%llu,%llu\n", kv.first, kv.second.type, (unsigned long long)kv.second.commits,
                     (unsigned long long)kv.second.head_cycles, (unsigned long long)kv.second.head_miss_cycles,
                     (unsigned long long)kv.second.stall_slots, (unsigned long long)kv.second.mispreds);
      std::fclose(f);
    }
  close();
  std::printf("PMU CSV: %s_{events,hist,pc%s}.csv\n", out_prefix.c_str(), interval ? ",series" : "");
}
