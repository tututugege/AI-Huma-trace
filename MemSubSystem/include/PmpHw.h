#pragma once
// S4c: Hardware-faithful MICRO 2022 Pattern Merging Prefetcher (PMP-6.75K-Tagged)
// 1:1 cycle-exact mirror of rtl/memsys/l2_cache/l2_bingo{,_agt,_pht}.sv.
// Reference: Jiang, Yang, Ci, "Merging Similar Patterns for Hardware Prefetching", MICRO 2022.
//
// All tables are bounded, fixed-size, synthesizable, with zero multipliers and 100% 1RW SRAMs:
//   - FT    (32 entries, FIFO ptr 5b): first access (reg, pch, trig_off) to a 4KB region.
//   - AGT   (32 entries, 31b tree-PLRU): 64-bit spatial bitmask per active region; commits on AGT or L2 eviction.
//   - OPT   (64 x 64 x 5b = 2.5 KiB, 1RW RF: 5 x 64x64_wm): indexed by 6-bit trig_off; cnt[0] == merged count.
//   - PPT   (128 sets x 2 ways x (8b tag + 32 x 4b) = 4.25 KiB, 1RW RF: 2 x 128x136):
//           idx = pch[6:0] ^ pch[11:7], tag = pch[11:4], 2-line coarsened relative counters, 1b LRU/set.
//   - 1RW SRAM 5-state FSM (ST_IDLE -> ST_PRED_RD/ST_PRED | ST_CMT_RD/ST_CMT): zero 1RW read/write conflicts.
//   - 1-candidate/cycle burst emitter -> 16-entry deduplicated FIFO launched at lower priority than BOP.
//   - Dense-stream filter (popcount >= 48) + accuracy throttler (win=256, min=26 => 10.16%, 1/8 probe with deg=2).

#include "config.h"
#include <array>
#include <cstdint>
#include <cstdio>

class PmpHw {
 public:
  static constexpr int FT_N       = 32;
  static constexpr int AGT_N      = 32;
  static constexpr int OPT_N      = L2_PMP_OPT_N;
  static constexpr int OPT_CBITS  = L2_PMP_OPT_CBITS;
  static constexpr uint8_t OPT_MAX = static_cast<uint8_t>((1u << OPT_CBITS) - 1u);
  static constexpr int PPT_SETS   = L2_PMP_PPT_SETS;
  static constexpr int PPT_WAYS   = L2_PMP_PPT_WAYS;
  static constexpr int PPT_BLKS   = L2_PMP_PPT_BLKS;
  static constexpr int PPT_SHIFT  = 1;  // 64 lines / 32 coarse blocks = 2 lines per block
  static constexpr int PPT_CBITS  = L2_PMP_PPT_CBITS;
  static constexpr uint8_t PPT_MAX = static_cast<uint8_t>((1u << PPT_CBITS) - 1u);
  static constexpr int CMTQ_N     = 4;
  static constexpr int PMP_Q      = 16;
  static constexpr int DEG        = 16;
  static constexpr int THR_DEG    = 2;
  static constexpr int MAX_DENSE  = 48;
  static constexpr int THR_WIN    = 256;
  static constexpr int THR_MIN    = 26;  // 26 / 256 = 10.16% (zero multiplier)

  static_assert(OPT_N == 64 && OPT_CBITS == 5, "PMP-6.75K-Tagged OPT geometry");
  static_assert(PPT_SETS == 128 && PPT_WAYS == 2 && PPT_BLKS == 32 && PPT_CBITS == 4,
                "PMP-6.75K-Tagged PPT geometry");

  static uint16_t hash_pc(uint32_t pc) {
    const uint32_t h = (pc >> 1) ^ (pc >> 13) ^ (pc >> 21);
    return static_cast<uint16_t>(h & 0xFFFu);
  }

  PmpHw() { reset(); }

  void reset() {
    for (auto &e : ft_) e = {};
    ft_ptr_ = 0;
    for (auto &e : agt_) e = {};
    agt_plru_ = 0;
    for (auto &e : opt_) e.cnt.fill(0);
    for (auto &s : ppt_) for (auto &e : s) e = {};
    ppt_lru_.fill(0);
    fsm_ = Fsm::IDLE;
    pred_pend_ = {};
    pred_cur_ = {};
    cmt_cur_ = {};
    for (auto &e : cmt_q_) e = {};
    cmt_cnt_ = 0;
    rd_opt_ = {};
    for (auto &e : rd_ppt_) e = {};
    emit_v_ = false;
    emit_reg_ = 0;
    emit_base_ = 0;
    emit_mask_ = 0;
    emit_left_ = 0;
    pout_v_q_ = false;
    pout_reg_q_ = 0;
    pout_off_q_ = 0;
    pout_raw_mask_q_ = 0;
    push_cand_q_ = false;
    cand_line_q_ = 0;
    for (auto &l : q_line_) l = 0;
    q_cnt_ = 0;
    win_sent_ = 0;
    win_useful_ = 0;
    throttled_ = false;
    probe_cnt_ = 0;
    evict_v_q_ = false;
    evict_reg_q_ = 0;
  }

  // Combinational queue head inspection (before tick)
  bool q_empty() const { return q_cnt_ == 0; }
  uint32_t q_head_line() const { return q_line_[0]; }
  bool is_idle() const {
    return q_cnt_ == 0 && !push_cand_q_ && !emit_v_ && !pout_v_q_ &&
           fsm_ == Fsm::IDLE && !pred_pend_.v && cmt_cnt_ == 0 && !evict_v_q_;
  }

  // Advance one cycle (exact 1:1 mirror of l2_bingo.sv / l2_bingo_pht.sv / l2_bingo_agt.sv)
  void tick(bool pop_head, bool pf_sent,
            bool trig_v, bool trig_pf, uint32_t trig_line, uint16_t trig_pch,
            bool evict_v, uint32_t evict_line) {
    if (!pop_head && !pf_sent && !trig_v && !evict_v && !evict_v_q_ &&
        !push_cand_q_ && !emit_v_ && !pout_v_q_ &&
        fsm_ == Fsm::IDLE && !pred_pend_.v && cmt_cnt_ == 0) {
      return;
    }

    // 1. Accuracy throttler (Stage 2 emitter load reads registered prev_throttled)
    const bool prev_throttled = throttled_;
    const uint32_t ns = win_sent_ + (pf_sent ? 1u : 0u);
    const uint32_t nu = win_useful_ + ((trig_v && trig_pf) ? 1u : 0u);
    if (ns >= uint32_t(THR_WIN)) {
      throttled_ = (nu < uint32_t(THR_MIN));
      win_sent_ = 0;
      win_useful_ = 0;
    } else {
      win_sent_ = ns;
      win_useful_ = nu;
    }
    stats_sent += pf_sent ? 1u : 0u;
    stats_useful += (trig_v && trig_pf) ? 1u : 0u;

    // 2. Pop head of pmp_q + push registered push_cand_q_ / cand_line_q_ (l2_pfq #(.N(16)))
    int cnt_p = q_cnt_;
    uint32_t q_p[PMP_Q];
    for (int i = 0; i < PMP_Q; i++) {
      q_p[i] = (pop_head && (i + 1 < PMP_Q)) ? q_line_[i + 1] : q_line_[i];
    }
    if (pop_head && cnt_p > 0) cnt_p--;

    if (push_cand_q_) {
      bool dup = false;
      for (int i = 0; i < cnt_p; i++) if (q_p[i] == cand_line_q_) dup = true;
      if (!dup) {
        if (cnt_p == PMP_Q) {
          for (int i = 0; i < PMP_Q - 1; i++) q_p[i] = q_p[i + 1];
          q_p[PMP_Q - 1] = cand_line_q_;
        } else {
          q_p[cnt_p++] = cand_line_q_;
        }
      }
    }
    for (int i = 0; i < PMP_Q; i++) q_line_[i] = q_p[i];
    q_cnt_ = cnt_p;

    // 2b. Step 1-candidate/cycle burst emitter on pre-rotated emit_mask_ -> push_cand_d / cand_line_d
    bool emit_v_d = emit_v_;
    uint32_t emit_reg_d = emit_reg_;
    uint8_t emit_base_d = emit_base_;
    uint64_t emit_mask_d = emit_mask_;
    uint8_t emit_left_d = emit_left_;

    bool push_cand_d = false;
    uint32_t cand_line_d = 0;
    if (emit_v_ && emit_left_ > 0 && emit_mask_ != 0) {
      const int d = __builtin_ctzll(emit_mask_);
      const uint32_t idx = (uint32_t(emit_base_) + uint32_t(d)) & 63u;
      cand_line_d = (emit_reg_ << 6) | idx;
      push_cand_d = true;
      emit_mask_d = emit_mask_ & ~(1ull << d);
      emit_left_d = uint8_t(emit_left_ - 1u);
      if (emit_left_d == 0 || emit_mask_d == 0) emit_v_d = false;
      stats_issued++;
    }

    // 2c. Prediction output Stage 2 (reads registered pout_*_q_: popcount + pre-rotate -> emit_*_d)
    if (pout_v_q_) {
      const int dense = __builtin_popcountll(pout_raw_mask_q_);
      const uint64_t hit_mask = pout_raw_mask_q_ & ~(1ull << pout_off_q_);
      if (dense >= MAX_DENSE) {
        stats_dense_skip++;
      } else if (hit_mask != 0) {
        const uint8_t base = uint8_t((uint32_t(pout_off_q_) + 1u) & 63u);
        const uint64_t rot_mask =
            (base == 0u) ? hit_mask : ((hit_mask >> base) | (hit_mask << (64u - uint32_t(base))));
        bool allow = true;
        uint8_t deg = uint8_t(DEG);
        if (prev_throttled) {
          const uint8_t pc_old = probe_cnt_;
          probe_cnt_ = uint8_t((probe_cnt_ + 1u) & 7u);
          if (pc_old != 0) { allow = false; stats_thr_skip++; }
          else deg = uint8_t(THR_DEG);
        }
        if (allow) {
          emit_v_d = true;
          emit_reg_d = pout_reg_q_;
          emit_base_d = base;
          emit_mask_d = rot_mask;
          emit_left_d = deg;
        }
      }
    }

    // 3. 1RW SRAM OPT+PPT FSM Stage 1 (operates on registered state from previous cycle -> pout_*_d)
    Fsm fsm_d = fsm_;
    PredReq pred_pend_d = pred_pend_;
    PredReq pred_cur_d = pred_cur_;
    CmtReq cmt_cur_d = cmt_cur_;
    bool cmt_pop = false;
    bool pout_v_d = false;
    uint32_t pout_reg_d = pout_reg_q_;
    uint8_t pout_off_d = pout_off_q_;
    uint64_t pout_raw_mask_d = pout_raw_mask_q_;

    if (fsm_ == Fsm::PRED_RD) {
      fsm_d = Fsm::PRED;
    } else if (fsm_ == Fsm::CMT_RD) {
      fsm_d = Fsm::CMT;
    } else if (fsm_ == Fsm::PRED) {
      const uint8_t idx_p = ppt_idx(pred_cur_.pch);
      const uint8_t tag_p = ppt_tag(pred_cur_.pch);
      int hit_w = -1;
      for (int w = 0; w < PPT_WAYS; w++) {
        if (rd_ppt_[w].v && rd_ppt_[w].tag == tag_p) { hit_w = w; break; }
      }
      if (hit_w >= 0) ppt_lru_[idx_p] = uint8_t(1 - hit_w);

      const uint32_t o0 = rd_opt_.cnt[0];
      const uint32_t p0 = (hit_w >= 0 && rd_ppt_[hit_w].v) ? rd_ppt_[hit_w].cnt[0] : 0u;
      const bool opt_v = (o0 >= 2u);
      const bool ppt_v = (p0 >= 2u);

      if (ppt_v) stats_ppt_hit++;
      else if (opt_v) stats_opt_only++;

      uint64_t raw_mask = 0;
      if (opt_v || ppt_v) {
        const PptE *pe = (hit_w >= 0) ? &rd_ppt_[hit_w] : nullptr;
        for (uint32_t d = 1; d < 64u; d++) {
          const uint32_t oc = rd_opt_.cnt[d];
          const uint32_t g = d >> PPT_SHIFT;
          const uint32_t pc = pe ? pe->cnt[g] : 0u;
          bool pred = false;
          if (ppt_v && opt_v) {
            pred = (pc * 4u >= p0 * 3u) ||
                   (pc * 4u >= p0 && oc * 4u >= o0) ||
                   (pc * 2u >= p0 && oc * 8u >= o0);
          } else if (ppt_v) {
            pred = (pc * 2u >= p0);
          } else {
            pred = (oc * 2u >= o0);
          }
          if (pred) {
            const uint32_t abs_off = (uint32_t(pred_cur_.off) + d) & 63u;
            raw_mask |= (1ull << abs_off);
          }
        }
        if (raw_mask != 0) {
          raw_mask |= (1ull << pred_cur_.off);
          pout_v_d = true;
          pout_reg_d = pred_cur_.reg;
          pout_off_d = pred_cur_.off;
          pout_raw_mask_d = raw_mask;
        }
      }
      fsm_d = Fsm::IDLE;
    } else if (fsm_ == Fsm::CMT) {
      // Relative bitmask (bit 0 == trigger offset, always 1)
      uint64_t rel_mask = 0;
      for (uint32_t d = 0; d < 64u; d++) {
        const uint32_t abs_off = (uint32_t(cmt_cur_.trig_off) + d) & 63u;
        if ((cmt_cur_.mask >> abs_off) & 1ull) rel_mask |= (1ull << d);
      }
      rel_mask |= 1ull;

      // 1) Merge into OPT[trig_off] (halve all counters when cnt[0] saturates)
      OptE no = rd_opt_;
      if (no.cnt[0] >= OPT_MAX) {
        for (int d = 0; d < 64; d++) no.cnt[d] >>= 1;
      }
      for (int d = 0; d < 64; d++) {
        if ((rel_mask >> d) & 1ull) {
          if (no.cnt[d] < OPT_MAX) no.cnt[d]++;
        }
      }
      opt_[cmt_cur_.trig_off & 63u] = no;

      // 2) Merge 2-line coarsened pattern into PPT[ppt_idx(pch)][w_sel]
      const uint8_t idx_p = ppt_idx(cmt_cur_.pch);
      const uint8_t tag_p = ppt_tag(cmt_cur_.pch);
      uint32_t coarse_mask = 0;
      for (uint32_t d = 0; d < 64u; d++) {
        if ((rel_mask >> d) & 1ull) coarse_mask |= (1u << (d >> PPT_SHIFT));
      }
      coarse_mask |= 1u;

      int w_sel = -1;
      bool hit_p = false;
      for (int w = 0; w < PPT_WAYS; w++) {
        if (rd_ppt_[w].v && rd_ppt_[w].tag == tag_p) { w_sel = w; hit_p = true; break; }
      }
      if (!hit_p) {
        for (int w = 0; w < PPT_WAYS; w++) if (!rd_ppt_[w].v) { w_sel = w; break; }
        if (w_sel < 0) w_sel = ppt_lru_[idx_p] & 1u;
      }
      PptE np = hit_p ? rd_ppt_[w_sel] : PptE{};
      np.v = true;
      np.tag = tag_p;
      if (np.cnt[0] >= PPT_MAX) {
        for (int g = 0; g < PPT_BLKS; g++) np.cnt[g] >>= 1;
      }
      for (int g = 0; g < PPT_BLKS; g++) {
        if ((coarse_mask >> g) & 1u) {
          if (np.cnt[g] < PPT_MAX) np.cnt[g]++;
        }
      }
      ppt_[idx_p][w_sel] = np;
      ppt_lru_[idx_p] = uint8_t(1 - w_sel);

      stats_commit++;
      fsm_d = Fsm::IDLE;
    } else {
      // ST_IDLE: launch 1RW SRAM read (prediction has priority over commit)
      if (pred_pend_.v) {
        const uint8_t idx_p = ppt_idx(pred_pend_.pch);
        rd_opt_ = opt_[pred_pend_.off & 63u];
        for (int w = 0; w < PPT_WAYS; w++) rd_ppt_[w] = ppt_[idx_p][w];
        pred_cur_d = pred_pend_;
        pred_pend_d.v = false;
        fsm_d = Fsm::PRED_RD;
      } else if (cmt_cnt_ > 0) {
        const CmtReq &cr = cmt_q_[0];
        const uint8_t idx_p = ppt_idx(cr.pch);
        rd_opt_ = opt_[cr.trig_off & 63u];
        for (int w = 0; w < PPT_WAYS; w++) rd_ppt_[w] = ppt_[idx_p][w];
        cmt_cur_d = cr;
        cmt_pop = true;
        fsm_d = Fsm::CMT_RD;
      }
    }

    // Commit queue post-pop state
    int cmt_cnt_d = cmt_cnt_;
    CmtReq cmt_q_d[CMTQ_N];
    for (int i = 0; i < CMTQ_N; i++) {
      cmt_q_d[i] = (cmt_pop && (i + 1 < CMTQ_N)) ? cmt_q_[i + 1] : cmt_q_[i];
    }
    if (cmt_pop && cmt_cnt_d > 0) cmt_cnt_d--;
    auto push_cmt = [&](uint16_t pch, uint8_t trig_off, uint64_t mask) {
      if ((mask & ~(1ull << trig_off)) == 0) return;
      if (cmt_cnt_d < CMTQ_N) {
        cmt_q_d[cmt_cnt_d++] = {pch, trig_off, mask};
      }
    };

    // 4. FT & AGT updates on registered evict_v_q_ (P0-2: 1-cycle eviction FF) and trig_v.
    bool agt_v_pre[AGT_N];
    for (int i = 0; i < AGT_N; i++) agt_v_pre[i] = agt_[i].v;

    if (evict_v_q_) {
      const uint32_t ereg = evict_reg_q_;
      for (int i = 0; i < AGT_N; i++) {
        if (agt_[i].v && agt_[i].reg == ereg) {
          push_cmt(agt_[i].pch, agt_[i].trig_off, agt_[i].mask);
          agt_[i].v = false;
          stats_evict_commit++;
          break;
        }
      }
    }

    if (trig_v) {
      const uint32_t reg = (trig_line >> 6) & PPN_MASK;
      const uint8_t  off = uint8_t(trig_line & 63u);
      const uint16_t pch = uint16_t(trig_pch & 0xFFFu);

      int ai = -1;
      for (int i = 0; i < AGT_N; i++) if (agt_[i].v && agt_[i].reg == reg) { ai = i; break; }
      if (ai >= 0) {
        agt_[ai].mask |= (1ull << off);
        agt_plru_ = plru32_update(agt_plru_, uint8_t(ai));
        stats_agt_hit++;
      } else {
        int fi = -1;
        for (int i = 0; i < FT_N; i++) if (ft_[i].v && ft_[i].reg == reg) { fi = i; break; }
        if (fi >= 0) {
          if (ft_[fi].trig_off != off) {
            int vict = -1;
            for (int i = 0; i < AGT_N; i++) if (!agt_v_pre[i]) { vict = i; break; }
            if (vict < 0) vict = int(plru32_victim(agt_plru_));
            if (agt_[vict].v) push_cmt(agt_[vict].pch, agt_[vict].trig_off, agt_[vict].mask);
            agt_[vict] = {true, reg, ft_[fi].pch, ft_[fi].trig_off,
                          (1ull << ft_[fi].trig_off) | (1ull << off)};
            agt_plru_ = plru32_update(agt_plru_, uint8_t(vict));
            ft_[fi].v = false;
            stats_promote++;
          }
        } else {
          ft_[ft_ptr_] = {true, reg, pch, off};
          ft_ptr_ = uint8_t((ft_ptr_ + 1u) & uint8_t(FT_N - 1));
          pred_pend_d = {true, reg, pch, off};
        }
      }
    }

    // Commit next state
    emit_v_ = emit_v_d;
    emit_reg_ = emit_reg_d;
    emit_base_ = emit_base_d;
    emit_mask_ = emit_mask_d;
    emit_left_ = emit_left_d;
    pout_v_q_ = pout_v_d;
    pout_reg_q_ = pout_reg_d;
    pout_off_q_ = pout_off_d;
    pout_raw_mask_q_ = pout_raw_mask_d;
    push_cand_q_ = push_cand_d;
    cand_line_q_ = cand_line_d;
    fsm_ = fsm_d;
    pred_pend_ = pred_pend_d;
    pred_cur_ = pred_cur_d;
    cmt_cur_ = cmt_cur_d;
    for (int i = 0; i < CMTQ_N; i++) cmt_q_[i] = cmt_q_d[i];
    cmt_cnt_ = cmt_cnt_d;
    evict_v_q_ = evict_v;
    evict_reg_q_ = (evict_line >> 6) & PPN_MASK;
  }

  uint64_t stats_issued = 0, stats_sent = 0, stats_useful = 0;
  uint64_t stats_agt_hit = 0, stats_promote = 0, stats_ppt_hit = 0, stats_opt_only = 0;
  uint64_t stats_commit = 0, stats_evict_commit = 0, stats_dense_skip = 0, stats_thr_skip = 0;

  void print() const {
    std::printf("[PMP] L2: opt=%dx64x%db ppt=%dx%dx%dx%db issued=%llu sent=%llu useful=%llu "
                "ppt_hit=%llu opt_only=%llu dskip=%llu tskip=%llu commits=%llu(evict=%llu)\n",
                OPT_N, OPT_CBITS, PPT_SETS, PPT_WAYS, PPT_BLKS, PPT_CBITS,
                (unsigned long long)stats_issued, (unsigned long long)stats_sent, (unsigned long long)stats_useful,
                (unsigned long long)stats_ppt_hit, (unsigned long long)stats_opt_only,
                (unsigned long long)stats_dense_skip, (unsigned long long)stats_thr_skip,
                (unsigned long long)stats_commit, (unsigned long long)stats_evict_commit);
  }

 private:
  enum class Fsm : uint8_t { IDLE = 0, PRED_RD = 1, PRED = 2, CMT_RD = 3, CMT = 4 };
  struct FtE     { bool v = false; uint32_t reg = 0; uint16_t pch = 0; uint8_t trig_off = 0; };
  struct AgtE    { bool v = false; uint32_t reg = 0; uint16_t pch = 0; uint8_t trig_off = 0; uint64_t mask = 0; };
  struct OptE    { std::array<uint8_t, 64> cnt{}; };
  struct PptE    { bool v = false; uint8_t tag = 0; std::array<uint8_t, PPT_BLKS> cnt{}; };
  struct PredReq { bool v = false; uint32_t reg = 0; uint16_t pch = 0; uint8_t off = 0; };
  struct CmtReq  { uint16_t pch = 0; uint8_t trig_off = 0; uint64_t mask = 0; };

  static uint8_t ppt_idx(uint16_t pch) { return uint8_t((pch ^ (pch >> 7)) & 0x7Fu); }
  static uint8_t ppt_tag(uint16_t pch) { return uint8_t((pch >> 4) & 0xFFu); }

  // 31-bit binary tree-PLRU for 32-entry AGT (node 0 = root; children 2*n+1, 2*n+2)
  static uint32_t plru32_update(uint32_t p, uint8_t slot) {
    int node = 0;
    for (int lvl = 4; lvl >= 0; lvl--) {
      const uint32_t bit = (slot >> lvl) & 1u;
      if (bit) p &= ~(1u << node);
      else     p |=  (1u << node);
      node = 2 * node + (bit ? 2 : 1);
    }
    return p & 0x7FFFFFFFu;
  }
  static uint8_t plru32_victim(uint32_t p) {
    int node = 0;
    uint8_t slot = 0;
    for (int lvl = 4; lvl >= 0; lvl--) {
      const uint8_t go_r = uint8_t((p >> node) & 1u);
      slot = uint8_t((slot << 1) | go_r);
      node = 2 * node + (go_r ? 2 : 1);
    }
    return slot;
  }

  std::array<FtE, FT_N> ft_{};
  uint8_t ft_ptr_ = 0;
  std::array<AgtE, AGT_N> agt_{};
  uint32_t agt_plru_ = 0;

  std::array<OptE, OPT_N> opt_{};
  std::array<std::array<PptE, PPT_WAYS>, PPT_SETS> ppt_{};
  std::array<uint8_t, PPT_SETS> ppt_lru_{};

  Fsm fsm_ = Fsm::IDLE;
  PredReq pred_pend_{};
  PredReq pred_cur_{};
  CmtReq cmt_cur_{};
  std::array<CmtReq, CMTQ_N> cmt_q_{};
  int cmt_cnt_ = 0;
  OptE rd_opt_{};
  std::array<PptE, PPT_WAYS> rd_ppt_{};

  bool emit_v_ = false;
  uint32_t emit_reg_ = 0;
  uint8_t emit_base_ = 0;
  uint64_t emit_mask_ = 0;
  uint8_t emit_left_ = 0;

  // Wave 3B: 1-cycle PHT/PMP output pipeline reg (pout_*_q_) & emitter->PFQ pipeline reg (push_cand_q_)
  bool pout_v_q_ = false;
  uint32_t pout_reg_q_ = 0;
  uint8_t pout_off_q_ = 0;
  uint64_t pout_raw_mask_q_ = 0;
  bool push_cand_q_ = false;
  uint32_t cand_line_q_ = 0;

  std::array<uint32_t, PMP_Q> q_line_{};
  int q_cnt_ = 0;

  uint32_t win_sent_ = 0;
  uint32_t win_useful_ = 0;
  bool throttled_ = false;
  uint8_t probe_cnt_ = 0;
  // P0-2: 1-cycle eviction input FF (severs l2_bank -> l2_bingo_agt cross-boundary path)
  bool evict_v_q_ = false;
  uint32_t evict_reg_q_ = 0;
};
