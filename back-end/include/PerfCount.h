#pragma once
#include "Pmu.h"
#include "config.h"
#include <cstdint>
#include <cstdio>

// Only the counters the simulation needs: the cycle and commit counters used by the main loop, the exit
// conditions and the checkpoint measurement window. The statistics suite (TMA, cache/LLC/PTW/branch counters,
// periodic snapshots) is gone; the gate reads the `sim-time(cycle)` line printed below.
class PerfCount {
public:
  bool perf_start = false;
  uint64_t cycle = 0;
  uint64_t cycle_base = 0;  // front-door restore: cycles before the measurement window (cycle itself is an absolute clock)
  uint64_t commit_num = 0;
  uint64_t commit_load_num = 0;
  uint64_t commit_store_num = 0;
  struct BpuS3Stats {
    uint64_t eval_blks = 0, s3_ovr = 0, s2_ovr = 0;
    uint64_t bt_flip = 0, sc_flip = 0, loop_flip = 0;
    uint64_t rmw_enq = 0, rmw_drop = 0, rmw_rd = 0, rmw_wr = 0;
    uint64_t bt_wb_enq = 0, bt_wb_drop = 0, bt_wb_wr = 0;
    uint64_t s0_idle = 0, s0_busy = 0;
    uint64_t pd_hold = 0, ic_hold = 0;
    uint64_t s0_issued = 0, s0_ah_v = 0, s0_ah_cold = 0;
    uint64_t s0_uftb_hit = 0, s0_aftb_hit = 0, s0_aftb_only = 0, s0_both_miss = 0;
    uint64_t s0_aftb_false_hit = 0;
    uint64_t s1_ovr = 0, s2_ovr_miss = 0, s2_ovr_hit = 0;
    uint64_t aftb_wr_enq = 0, aftb_wr_done = 0, aftb_wr_conflict = 0, aftb_wr_drop = 0;
    uint64_t aftb_ff_enq = 0, aftb_cm_enq = 0;
    bool any() const {
      return eval_blks || s3_ovr || rmw_enq || bt_wb_enq || s0_idle || s0_busy || s0_issued;
    }
  } bpu_s3_stats;
  struct LsuS3Stats {
    uint64_t cam_lookups = 0;
    uint64_t cam_true_hits = 0;
    uint64_t cam_s1_hits = 0;
    uint64_t cam_false_alias = 0;
    uint64_t cam_false_single = 0;
    uint64_t cam_false_multi = 0;
    uint64_t cam_false_hidden_true = 0;
    uint64_t l2b_replays = 0;
    uint64_t l2b_ppn_hold = 0;
    uint64_t rawq_checks = 0;
    uint64_t rawq_true_vios = 0;
    uint64_t rawq_false_vios = 0;
    uint64_t rawq_false_vios_byte = 0;
    uint64_t rawq_false_vios_ppn = 0;
    bool any() const { return cam_lookups || rawq_checks || l2b_replays; }
  } lsu_s3_stats;
  Pmu pmu;  // event counters + analysis (PMU=1)
  PerfCount() { pmu.init_from_env(); }

  void perf_reset() {
    cycle = 0;
    cycle_base = 0;
    commit_num = 0;
    commit_load_num = 0;
    commit_store_num = 0;
    bpu_s3_stats = {};
    lsu_s3_stats = {};
    pmu.reset();
  }

  void perf_print() {
    const uint64_t cyc = cycle - cycle_base;
    printf("\033[38;5;34msim-time(cycle)= %ld, committed(total/load/store)= %ld / %ld / %ld\033[0m\n",
           (long)cyc, (long)commit_num, (long)commit_load_num, (long)commit_store_num);
    printf("\033[38;5;34minstruction num: %ld\033[0m\n", (long)commit_num);
    printf("\033[38;5;34mcycle       num: %ld\033[0m\n", (long)cyc);
    printf("\033[38;5;34mipc            : %f\033[0m\n", cyc ? (double)commit_num / cyc : 0.0);
    if (bpu_s3_stats.any()) {
      const auto &s = bpu_s3_stats;
      printf("BPU_S3_STATS eval_blks=%llu s3_ovr=%llu s2_ovr=%llu bt_flip=%llu sc_flip=%llu loop_flip=%llu "
             "rmw_enq=%llu rmw_drop=%llu rmw_rd=%llu rmw_wr=%llu "
             "bt_wb_enq=%llu bt_wb_drop=%llu bt_wb_wr=%llu "
             "s0_idle=%llu s0_busy=%llu pd_hold=%llu ic_hold=%llu\n",
             (unsigned long long)s.eval_blks, (unsigned long long)s.s3_ovr, (unsigned long long)s.s2_ovr,
             (unsigned long long)s.bt_flip, (unsigned long long)s.sc_flip, (unsigned long long)s.loop_flip,
             (unsigned long long)s.rmw_enq, (unsigned long long)s.rmw_drop,
             (unsigned long long)s.rmw_rd, (unsigned long long)s.rmw_wr,
             (unsigned long long)s.bt_wb_enq, (unsigned long long)s.bt_wb_drop, (unsigned long long)s.bt_wb_wr,
             (unsigned long long)s.s0_idle, (unsigned long long)s.s0_busy,
             (unsigned long long)s.pd_hold, (unsigned long long)s.ic_hold);
      if (s.s0_issued) {
        printf("BPU_AFTB_STATS s0_issued=%llu s0_ah_v=%llu s0_ah_cold=%llu "
               "s0_uftb_hit=%llu s0_aftb_hit=%llu s0_aftb_only=%llu s0_both_miss=%llu "
               "s0_aftb_false_hit=%llu s1_ovr=%llu s2_ovr_miss=%llu s2_ovr_hit=%llu s3_ovr=%llu "
               "aftb_wr_enq=%llu aftb_wr_done=%llu aftb_wr_conflict=%llu aftb_wr_drop=%llu "
               "aftb_ff_enq=%llu aftb_cm_enq=%llu\n",
               (unsigned long long)s.s0_issued, (unsigned long long)s.s0_ah_v, (unsigned long long)s.s0_ah_cold,
               (unsigned long long)s.s0_uftb_hit, (unsigned long long)s.s0_aftb_hit,
               (unsigned long long)s.s0_aftb_only, (unsigned long long)s.s0_both_miss,
               (unsigned long long)s.s0_aftb_false_hit,
               (unsigned long long)s.s1_ovr, (unsigned long long)s.s2_ovr_miss,
               (unsigned long long)s.s2_ovr_hit, (unsigned long long)s.s3_ovr,
               (unsigned long long)s.aftb_wr_enq, (unsigned long long)s.aftb_wr_done,
               (unsigned long long)s.aftb_wr_conflict, (unsigned long long)s.aftb_wr_drop,
               (unsigned long long)s.aftb_ff_enq, (unsigned long long)s.aftb_cm_enq);
      }
    }
    if (lsu_s3_stats.any()) {
      const auto &s = lsu_s3_stats;
      printf("LSU_S3_STATS cam_lookups=%llu cam_true_hits=%llu cam_s1_hits=%llu "
             "cam_false_alias=%llu cam_false_single=%llu cam_false_multi=%llu cam_false_hidden_true=%llu "
             "l2b_replays=%llu l2b_ppn_hold=%llu "
             "rawq_checks=%llu rawq_true_vios=%llu rawq_false_vios=%llu "
             "rawq_false_vios_byte=%llu rawq_false_vios_ppn=%llu\n",
             (unsigned long long)s.cam_lookups, (unsigned long long)s.cam_true_hits,
             (unsigned long long)s.cam_s1_hits, (unsigned long long)s.cam_false_alias,
             (unsigned long long)s.cam_false_single, (unsigned long long)s.cam_false_multi,
             (unsigned long long)s.cam_false_hidden_true, (unsigned long long)s.l2b_replays,
             (unsigned long long)s.l2b_ppn_hold, (unsigned long long)s.rawq_checks,
             (unsigned long long)s.rawq_true_vios, (unsigned long long)s.rawq_false_vios,
             (unsigned long long)s.rawq_false_vios_byte, (unsigned long long)s.rawq_false_vios_ppn);
    }
    pmu.report(commit_num);
  }

  void perf_maybe_capture_simtime_snapshot() {}
};
