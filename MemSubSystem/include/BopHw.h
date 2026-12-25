#pragma once
// Wave 3B: Hardware-faithful 2-stage pipelined L2 Best-Offset Prefetcher (1:1 mirror of rtl/memsys/l2_cache/l2_bop.sv)
//
// Zero getenv switches, fixed hardware geometry:
//   - 26 offsets (OFF_ROM), 256-entry 27-bit RR table, 8-entry deduplicated FIFO (drops oldest on full).
//   - Stage 1: RR write + RR probe (same-cycle fill-to-probe forwarding) using pre-registered s1_off_q,
//              and parallel 6-bit intra-page candidate pre-compute (using registered best_q / on_q).
//   - Stage 2: 26-entry score_q update / phase-end selection (step_q / round_q / best_q / on_q)
//              in parallel with NCAND=1 deduplicated FIFO push (p1_cand_ok_q / p1_cand_ln_q).

#include "config.h"
#include <array>
#include <cstdint>
#include <cstdio>

class BopHw {
 public:
  static constexpr uint32_t OFFS     = 26;
  static constexpr uint32_t ROUNDS   = 100;
  static constexpr uint32_t SCORE_MX = 31;
  static constexpr uint32_t BAD      = 1;
  static constexpr uint32_t RR_SZ    = 256;
  static constexpr uint32_t Q_N      = 8;
  static constexpr uint32_t RR_MASK  = (PA_LINE_BITS >= 31) ? 0xFFFFFFFFu : ((1u << (PA_LINE_BITS + 1)) - 1u);

  static constexpr std::array<uint8_t, OFFS> OFF_ROM = {
      1,  2,  3,  4,  5,  6,  8,  9,  10, 12,
      15, 16, 18, 20, 24, 25, 27, 30, 32, 36,
      40, 45, 48, 50, 54, 60};

  static bool is_ram_line_ok(uint32_t ln) {
    const bool above_2g = (ln >> 25) != 0u;
    const uint32_t hi_sdram = (ln >> 22);
    return above_2g || (hi_sdram == 4u);
  }

  BopHw() { reset(); }

  void reset() {
    rr_tag_q_.fill(0);
    rr_v_q_.fill(false);
    s1_test_q_ = 0;
    s1_off_q_ = OFF_ROM[0];
    p1_v_q_ = false;
    p1_rr_hit_q_ = false;
    p1_test_q_ = 0;
    p1_cand_ok_q_ = false;
    p1_cand_ln_q_ = 0;
    score_q_.fill(0);
    step_q_ = 0;
    round_q_ = 0;
    best_q_ = 1;
    on_q_ = true;
    q_line_.fill(0);
    q_cnt_ = 0;
  }

  bool q_empty() const { return q_cnt_ == 0; }
  uint32_t q_head_line() const { return q_line_[0]; }
  bool on() const { return on_q_; }
  uint8_t best() const { return best_q_; }
  bool is_idle() const { return !p1_v_q_ && !p1_cand_ok_q_ && q_cnt_ == 0; }

  // Advance one clock cycle (exact 1:1 mirror of rtl/memsys/l2_cache/l2_bop.sv)
  void tick(bool pop_head,
            bool fill_v, bool fill_pf, uint32_t fill_line_in,
            bool trig_v, uint32_t trig_line_in) {
    if (!pop_head && !fill_v && !trig_v && !p1_v_q_ && !p1_cand_ok_q_) return;
    const uint32_t fill_line = fill_line_in & PA_LINE_MASK;
    const uint32_t trig_line = trig_line_in & PA_LINE_MASK;

    // -----------------------------------------------------------------------
    // Stage 1 (reads start-of-cycle *_q + inputs)
    // -----------------------------------------------------------------------
    const bool rr_we = fill_v && (fill_pf || !on_q_);
    const uint32_t rr_wval = (fill_pf ? (fill_line - uint32_t(best_q_)) : fill_line) & RR_MASK;
    const uint32_t rr_widx = (rr_wval ^ (rr_wval >> 8)) & 0xFFu;

    const uint32_t probe_val = (trig_line - uint32_t(s1_off_q_)) & RR_MASK;
    const uint32_t probe_idx = (probe_val ^ (probe_val >> 8)) & 0xFFu;
    const bool rr_hit_arr = rr_v_q_[probe_idx] && (rr_tag_q_[probe_idx] == probe_val);
    const bool rr_hit = (rr_we && (rr_widx == probe_idx)) ? (rr_wval == probe_val) : rr_hit_arr;

    const uint32_t off_sum = (trig_line & 63u) + uint32_t(best_q_);
    const uint32_t cand_ln_s1 = (trig_line & ~63u) | (off_sum & 63u);
    const bool cand_ok_s1 = trig_v && on_q_ && (off_sum < 64u) && is_ram_line_ok(cand_ln_s1);
    if (cand_ok_s1) stats_issued++;

    const uint8_t s1_test_d = trig_v ? uint8_t((s1_test_q_ == OFFS - 1u) ? 0u : (s1_test_q_ + 1u)) : s1_test_q_;
    const uint8_t s1_off_d = OFF_ROM[s1_test_d];

    // -----------------------------------------------------------------------
    // Stage 2A (score_q max tree + phase FSM, reads p1_*_q and *_q)
    // -----------------------------------------------------------------------
    uint8_t base_best_sc = score_q_[0];
    uint8_t base_best_idx = 0;
    for (uint32_t i = 1; i < OFFS; ++i) {
      if (score_q_[i] > base_best_sc) {
        base_best_sc = score_q_[i];
        base_best_idx = uint8_t(i);
      }
    }

    const uint8_t score_inc = uint8_t((score_q_[p1_test_q_] + 1u) & 31u);
    const bool hit_max = p1_rr_hit_q_ && (score_inc >= SCORE_MX);
    const bool last_step = (step_q_ == OFFS - 1u);
    const bool end_round = !hit_max && last_step && (uint32_t(round_q_) + 1u >= ROUNDS);
    const bool do_end_phase = p1_v_q_ && (hit_max || end_round);

    const bool test_wins =
        p1_rr_hit_q_ && ((score_inc > base_best_sc) || ((score_inc == base_best_sc) && (p1_test_q_ < base_best_idx)));
    const uint8_t best_sc = test_wins ? score_inc : base_best_sc;
    const uint8_t best_idx = test_wins ? p1_test_q_ : base_best_idx;

    bool on_d = on_q_;
    uint8_t best_d = best_q_;
    uint8_t step_d = step_q_;
    uint8_t round_d = round_q_;
    auto score_d = score_q_;

    if (do_end_phase) {
      on_d = (best_sc > BAD);
      if (on_d) best_d = OFF_ROM[best_idx];
      step_d = 0;
      round_d = 0;
      score_d.fill(0);
      stats_phases++;
      stats_off_phases += !on_d;
    } else if (p1_v_q_) {
      if (p1_rr_hit_q_) score_d[p1_test_q_] = score_inc;
      if (last_step) {
        step_d = 0;
        round_d = uint8_t(round_q_ + 1u);
      } else {
        step_d = uint8_t(step_q_ + 1u);
      }
    }

    // -----------------------------------------------------------------------
    // Stage 2B (l2_pfq #(.N(8), .NCAND(1), .W(26)): pop before push, dedup, drop oldest)
    // -----------------------------------------------------------------------
    uint32_t cnt_p = q_cnt_;
    std::array<uint32_t, Q_N> q_p = q_line_;
    if (pop_head && cnt_p > 0) {
      for (uint32_t i = 0; i + 1 < Q_N; ++i) q_p[i] = q_p[i + 1];
      cnt_p--;
    }
    if (p1_cand_ok_q_) {
      bool dup = false;
      for (uint32_t i = 0; i < cnt_p; ++i) {
        if (q_p[i] == p1_cand_ln_q_) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        if (cnt_p == Q_N) {
          for (uint32_t i = 0; i + 1 < Q_N; ++i) q_p[i] = q_p[i + 1];
          q_p[Q_N - 1] = p1_cand_ln_q_;
        } else {
          q_p[cnt_p++] = p1_cand_ln_q_;
        }
      }
    }

    // -----------------------------------------------------------------------
    // Sequential commit
    // -----------------------------------------------------------------------
    if (rr_we) {
      rr_v_q_[rr_widx] = true;
      rr_tag_q_[rr_widx] = rr_wval;
    }
    p1_v_q_ = trig_v;
    p1_rr_hit_q_ = trig_v && rr_hit;
    p1_test_q_ = s1_test_q_;
    p1_cand_ok_q_ = cand_ok_s1;
    p1_cand_ln_q_ = cand_ln_s1;
    s1_test_q_ = s1_test_d;
    s1_off_q_ = s1_off_d;

    score_q_ = score_d;
    step_q_ = step_d;
    round_q_ = round_d;
    best_q_ = best_d;
    on_q_ = on_d;
    q_line_ = q_p;
    q_cnt_ = cnt_p;
  }

  uint64_t stats_issued = 0, stats_phases = 0, stats_off_phases = 0, stats_sent = 0, stats_useful = 0;

  void print(const char *name) const {
    std::printf("[BOP] %s: best offset %u (%s), phases %llu (off %llu), candidates %llu, sent %llu, useful %llu, offsets %u\n",
                name, unsigned(best_q_), on_q_ ? "on" : "off", (unsigned long long)stats_phases,
                (unsigned long long)stats_off_phases, (unsigned long long)stats_issued, (unsigned long long)stats_sent,
                (unsigned long long)stats_useful, OFFS);
  }

 private:
  std::array<uint32_t, RR_SZ> rr_tag_q_{};
  std::array<bool, RR_SZ> rr_v_q_{};
  uint8_t s1_test_q_ = 0;
  uint8_t s1_off_q_ = OFF_ROM[0];

  bool p1_v_q_ = false;
  bool p1_rr_hit_q_ = false;
  uint8_t p1_test_q_ = 0;
  bool p1_cand_ok_q_ = false;
  uint32_t p1_cand_ln_q_ = 0;

  std::array<uint8_t, OFFS> score_q_{};
  uint8_t step_q_ = 0;
  uint8_t round_q_ = 0;
  uint8_t best_q_ = 1;
  bool on_q_ = true;

  std::array<uint32_t, Q_N> q_line_{};
  uint32_t q_cnt_ = 0;
};
