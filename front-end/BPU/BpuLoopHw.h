#pragma once
// Hardware-clean bounded 64-entry (16x4 FF) Loop Predictor with direct-indexed 64-entry speculative overlay.
// Runs pure-FF in S2 (with 1-cycle S3->S2 bypass from R_s3) -> pure-FF apply_s3 at S3 graduation!
//   - Base table (64 entries x 50b = 400 B FF): architectural state updated 1 branch/cycle from BRQ T1
//     {valid(1), tag(14), past_iter(14), arch_iter(14), conf(3), age(3), dir(1)}
//   - Direct-indexed overlay (64 entries x 21b = 168 B FF): {ovl_v(1), spec_iter(14), inflight_cnt(6)}
//     -> ZERO CAM, ZERO LRU, ZERO eviction; O(1) 1-cycle ovl_v=0 clear on refetch!
//   - 0 SRAM macros, 0 bits in u_rec, 0 bits in u_rf_rec!
#include "BPU.h"
#include "config.h"
#include <algorithm>
#include <cstdint>

namespace bpuf {

struct LoopPredHw {
  static constexpr int SETS = BPU_LOOP_SETS;                     // 16
  static constexpr int WAYS = BPU_LOOP_WAYS;                     // 4
  static constexpr int N = SETS * WAYS;                          // 64 entries
  static constexpr uint16_t TAG_MASK = (1u << BPU_LOOP_TAGB) - 1u;   // 14-bit tag (0x3fff)
  static constexpr uint16_t MAX_ITER = (1u << BPU_LOOP_ITERB) - 1u;  // 14-bit counter (16383)
  static constexpr uint8_t CONF_MAX = 7u;                        // 3-bit confidence (override at >= 7)
  static constexpr uint8_t AGE_MAX = 7u;                         // 3-bit replacement age
  static constexpr int OVL_N = BPU_LOOP_OVL_N;                   // 16 unique-loop CAM overlay

  struct Ent {
    bool valid = false;
    uint16_t tag = 0;
    uint16_t past_iter = 0;
    uint16_t arch_iter = 0;
    uint8_t conf = 0;
    uint8_t age = 0;
    bool dir = false;  // loop body direction; exit flips to !dir
  };

  struct S2Touch {
    bool valid = false;
    uint8_t idx = 0;
    uint16_t post_iter = 0;
  };

  struct S2Update {
    uint8_t n = 0;
    uint8_t n_ovr = 0;
    S2Touch t[4]{};
  };

  Ent e[N]{};
  bool ovl_v[N]{};
  uint16_t spec_iter[N]{};
  uint8_t inflight_cnt[N]{};

  void reset() {
    for (int i = 0; i < N; i++) {
      e[i] = Ent{};
      ovl_v[i] = false;
      spec_iter[i] = 0;
      inflight_cnt[i] = 0;
    }
  }

  static uint32_t set_of(pc_t bpc) {
    return static_cast<uint32_t>(bpc >> SLOT_SHIFT) & static_cast<uint32_t>(SETS - 1);
  }
  static uint16_t tag_of(pc_t bpc) {
    const uint32_t w = static_cast<uint32_t>(bpc >> SLOT_SHIFT);
    return static_cast<uint16_t>(((w >> 4) ^ (w >> 18)) & TAG_MASK);
  }

  int find_entry(pc_t bpc) const {
    const uint32_t s = set_of(bpc);
    const uint16_t tg = tag_of(bpc);
    for (int w = 0; w < WAYS; w++) {
      const int idx = static_cast<int>(s * WAYS + w);
      if (e[idx].valid && e[idx].tag == tg) return idx;
    }
    return -1;
  }

  uint16_t read_spec_iter(int idx, const S2Update &s3_bypass) const {
    for (int i = 0; i < 4; i++) {
      if (s3_bypass.t[i].valid && s3_bypass.t[i].idx == idx) return s3_bypass.t[i].post_iter;
    }
    return ovl_v[idx] ? spec_iter[idx] : e[idx].arch_iter;
  }

  // Pure const S2 lookup for one conditional branch slot (with 1-cycle S3->S2 bypass + same-block forwarding)
  bool predict_slot(pc_t bpc, bool base_dir, const S2Update &s3_bypass, const S2Update &prior_in_blk,
                    bool &dir_out, bool &ovr_out, int &idx_out, uint16_t &pre_iter_out) const {
    dir_out = base_dir;
    ovr_out = false;
    idx_out = -1;
    pre_iter_out = 0;
    const int idx = find_entry(bpc);
    if (idx < 0) return false;
    const Ent &en = e[idx];
    idx_out = idx;
    uint16_t cur = read_spec_iter(idx, s3_bypass);
    for (int i = 0; i < 4; i++) {
      if (prior_in_blk.t[i].valid && prior_in_blk.t[i].idx == idx) cur = prior_in_blk.t[i].post_iter;
    }
    pre_iter_out = cur;
    if (en.conf >= CONF_MAX && en.past_iter >= 3 && cur == en.past_iter) {
      dir_out = !en.dir;
      ovr_out = (dir_out != base_dir);
    }
    return true;
  }

  // Pure-FF S3 graduation update (0 CAM, 0 LRU, 0 eviction; all 4 slots direct-indexed in parallel!)
  void apply_s3(const S2Update &u) {
    for (int i = 0; i < 4; i++) {
      const S2Touch &tc = u.t[i];
      if (!tc.valid || tc.idx >= N) continue;
      const uint8_t idx = tc.idx;
      if (!ovl_v[idx]) {
        ovl_v[idx] = true;
        spec_iter[idx] = tc.post_iter;
        inflight_cnt[idx] = 1;
      } else {
        spec_iter[idx] = tc.post_iter;
        if (inflight_cnt[idx] < 63) inflight_cnt[idx]++;
      }
    }
  }

  // O(1) single-cycle clear of all 64 overlay valid bits on refetch -> falls back to arch_iter
  void on_refetch() {
    for (int i = 0; i < N; i++) {
      ovl_v[i] = false;
      inflight_cnt[i] = 0;
    }
  }

  void clear_spec_for_entry(uint8_t idx) {
    ovl_v[idx] = false;
    inflight_cnt[idx] = 0;
  }

  void commit_branch(pc_t pc, uint8_t ty, bool actual_dir, bool pred_dir) {
    if (ty != BR_DIRECT) return;
    const int idx = find_entry(pc);
    if (idx >= 0) {
      Ent &en = e[idx];
      if (actual_dir == en.dir) {
        if (en.arch_iter < MAX_ITER) {
          en.arch_iter++;
          if (en.past_iter != 0 && en.arch_iter > en.past_iter) {
            en.conf = 0;
            if (en.age > 0) en.age--;
          }
        } else {
          en = Ent{};
          clear_spec_for_entry(static_cast<uint8_t>(idx));
          return;
        }
      } else {
        if (en.past_iter == 0) {
          if (en.arch_iter >= 3) {
            en.past_iter = en.arch_iter;
            en.conf = 1;
          } else {
            en = Ent{};
            clear_spec_for_entry(static_cast<uint8_t>(idx));
            return;
          }
        } else if (en.arch_iter == en.past_iter) {
          if (en.conf < CONF_MAX) en.conf++;
          if (en.age < AGE_MAX) en.age++;
        } else {
          if (en.arch_iter >= 3) {
            en.past_iter = en.arch_iter;
            en.conf = 0;
            if (en.age > 0) en.age--;
          } else {
            en = Ent{};
            clear_spec_for_entry(static_cast<uint8_t>(idx));
            return;
          }
        }
        en.arch_iter = 0;
      }
      if (ovl_v[idx]) {
        if (inflight_cnt[idx] > 0) inflight_cnt[idx]--;
        if (inflight_cnt[idx] == 0) ovl_v[idx] = false;
      }
    } else if (pred_dir != actual_dir) {
      const uint32_t s = set_of(pc);
      int vic = -1;
      for (int w = 0; w < WAYS; w++) {
        const int ci = static_cast<int>(s * WAYS + w);
        if (!e[ci].valid) { vic = ci; break; }
      }
      if (vic < 0) {
        for (int w = 0; w < WAYS; w++) {
          const int ci = static_cast<int>(s * WAYS + w);
          if (e[ci].age == 0) { vic = ci; break; }
        }
      }
      if (vic >= 0) {
        clear_spec_for_entry(static_cast<uint8_t>(vic));
        Ent &en = e[vic];
        en = Ent{};
        en.valid = true;
        en.tag = tag_of(pc);
        en.dir = !actual_dir;
        en.age = AGE_MAX;
      } else {
        for (int w = 0; w < WAYS; w++) {
          const int ci = static_cast<int>(s * WAYS + w);
          if (e[ci].age > 0) e[ci].age--;
        }
      }
    }
  }
};

}  // namespace bpuf
