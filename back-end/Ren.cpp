#include "BackPorts.h"
#include "Ren.h"
#include "Pmu.h"
#include "MsData.h"
#include "config.h"
#include "DseCap.h"
#include "IntWbankExp.h"
#include <algorithm>
#include <cstring>

#include "util.h"

// FP free list invariant: free slots + tags held by in-flight instructions + 1-cycle pipelined reclaims == managed pool
static void fp_freelist_sanity(const Ren::Regs &r) {
  int pend = 0;
  for (int i = 0; i < COMMIT_WIDTH; i++) pend += r.fp_reclaim_q_valid[i] ? 1 : 0;
  Assert(r.f.dist(r.f.head, r.f.tail) + r.f.dist(r.f.head_commit, r.f.head) + pend == FPRF_NUM - FP_ARF_NUM &&
         "Ren: FP free slots + pending spec + pipelined reclaim must equal the managed pool (FP register leak)");
}

void Ren::init() {
  Regs &r = q_;
  r = Regs{};
  r.x.reset(0);
  r.f.reset(FP_TAG_BASE);
  for (int b = 0; b < PRF_BANK_NUM; b++) r.xb[b].reset(b, ARF_NUM, PRF_NUM);
  r.rr_all = r.rr_alu = r.rr_ld = 0;
  for (int i = 0; i < PRF_NUM; i++) r.arch_cnt[i] = i < ARF_NUM ? 1 : 0;
  fp_freelist_sanity(r);
}

// Destination tags from the free lists, in order (each domain from its own; the first instruction that finds its list
// or local RenLog empty stalls itself and everything behind it: ren2dis.valid = 0), then the source / old-destination
// lookup in the speculative RAT, where an older instruction of the same group that writes the same architectural
// register (x0 excluded) takes precedence, the youngest such writer winning.
void Ren::comb_rename() {
  const Regs &q = q_;
  fp_freelist_sanity(q);
  out.ren2rob.walking = q.walk_active;
  const auto &wb_cfg = int_wbank_exp();
  const bool use_bank_fl = (wb_cfg.ren_bal > 0);
  const bool use_prelist = (wb_cfg.ren_bal == 11);
  int left[2] = {dse_free(q.x.free_count() - (PRF_NUM - g_dse.prf), 0), dse_free(q.f.free_count() - (FPRF_NUM - g_dse.fprf), 0)};
  int next[2] = {q.x.head, q.f.head};
  int b_left[PRF_BANK_NUM] = {};
  int b_next[PRF_BANK_NUM] = {};
  uint8_t rr_all = q.rr_all, rr_alu = q.rr_alu, rr_ld = q.rr_ld;
  wire<PRF_IDX_WIDTH> pre_list[DECODE_WIDTH] = {};
  bool pre_free_ge[DECODE_WIDTH + 1] = {};
  pre_free_ge[0] = true;
  if (use_bank_fl) {
    for (int b = 0; b < PRF_BANK_NUM; b++) {
      b_left[b] = q.xb[b].free_count();
      b_next[b] = q.xb[b].head;
    }
    if (use_prelist) {
      constexpr int kBMask = (PRF_NUM / PRF_BANK_NUM) - 1;
      bool ok = true;
      for (int m = 0; m < DECODE_WIDTH; m++) {
        const int b = (rr_all + m) & (PRF_BANK_NUM - 1);
        const int off = m >> 2;  // 0 for m=0..3, 1 for m=4..7
        pre_list[m] = q.xb[b].free_list[(b_next[b] + off) & kBMask];
        ok = ok && (b_left[b] >= (off + 1));
        pre_free_ge[m + 1] = ok;
      }
    }
  }
  csr_rr_flip_ = false;
  int pre_rank = 0;
  int log_left = ROB_NUM - q.ren_log_used;
  bool stall = q.walk_active;
  bool stall_rob = false, stall_preg = false;
  bool any_valid = false;
  bool any_fp = false;
  uint32_t elim_areg_mask = 0;  // bit a set iff youngest prior int writer to areg a was an eliminated move
  for (int i = 0; i < DECODE_WIDTH; i++) {
    alloc_reg_[i] = 0;
    elim_[i] = false;
    out.ren2dis.valid[i] = false;
    if (!q.inst_valid[i]) continue;
    any_valid = true;
    if (!stall) {
      if (log_left > 0) {
        log_left--;
      } else {
        stall = true;
        stall_rob = true;
      }
    }
    const Uop &u = q.inst_r[i];
    const UopS &us = *u.operator->();
    if (us.dest_fp || us.src1_fp || us.src2_fp || us.src3_en) any_fp = true;
    const bool is_elim = is_move_shape(u) && (((elim_areg_mask >> us.src1_areg) & 1u) == 0u);
    if (is_elim) {
      elim_[i] = true;
      out.ren2dis.valid[i] = !stall;
    } else if (!u.dest_en) {
      out.ren2dis.valid[i] = !stall;
    } else {
      const int fp = us.dest_fp ? 1 : 0;
      if (fp == 0 && use_prelist) {
        const InstType it = decode_inst_type(us.type);
        const bool is_csr_div = (wb_cfg.iq_mode == 1) && (it == CSR || it == DIV);
        const int rank = pre_rank++;
        const int pick_b = (rr_all + rank) & (PRF_BANK_NUM - 1);
        if (rank == 0 && is_csr_div && (pick_b & 2)) csr_rr_flip_ = true;
        if (!stall && pre_free_ge[rank + 1] && !(is_csr_div && (pick_b & 2))) {
          alloc_reg_[i] = pre_list[rank];
          Assert((int(alloc_reg_[i]) & (PRF_BANK_NUM - 1)) == pick_b && "RenBankFl(prelist): tag bank mismatch");
          out.ren2dis.valid[i] = true;
        } else if (!stall) {
          stall = true;
          stall_preg = true;
          if (!pre_free_ge[rank + 1] && (b_left[0] + b_left[1] + b_left[2] + b_left[3] > 0)) {
            g_int_wbank_stats.ren_bank_stall++;
          }
        }
      } else if (!stall) {
        if (fp == 0 && use_bank_fl) {
          const InstType it = decode_inst_type(us.type);
          uint8_t amask = 0xFu;
          if (wb_cfg.iq_mode == 1) {
            if (it == CSR || it == DIV) amask = 0x3u;
          } else if (wb_cfg.iq_mode >= 2) {
            if (it == CSR) amask = 0x1u;
            else if (it == DIV) amask = 0x2u;
            else if (it == MUL) amask = 0x5u;
          }
          const bool is_ld = is_load(u) || (it == AMO);
          const uint8_t start = (wb_cfg.ren_bal == 1) ? rr_all : (is_ld ? rr_ld : rr_alu);
          int pick_b = -1;
          if (wb_cfg.ren_bal == 3) {
            int best_cnt = 0;
            for (int k = 0; k < PRF_BANK_NUM; k++) {
              const int cand = (start + k) & (PRF_BANK_NUM - 1);
              if (((amask >> cand) & 1u) && b_left[cand] > best_cnt) {
                best_cnt = b_left[cand];
                pick_b = cand;
              }
            }
          } else {
            for (int k = 0; k < PRF_BANK_NUM; k++) {
              const int cand = (start + k) & (PRF_BANK_NUM - 1);
              if (((amask >> cand) & 1u) && b_left[cand] > 0) {
                pick_b = cand;
                break;
              }
            }
          }
          if (pick_b >= 0) {
            constexpr int kBMask = (PRF_NUM / PRF_BANK_NUM) - 1;
            constexpr int kBModMask = 2 * (PRF_NUM / PRF_BANK_NUM) - 1;
            alloc_reg_[i] = q.xb[pick_b].free_list[b_next[pick_b] & kBMask];
            Assert((int(alloc_reg_[i]) & (PRF_BANK_NUM - 1)) == pick_b && "RenBankFl: allocated tag bank mismatch");
            b_next[pick_b] = (b_next[pick_b] + 1) & kBModMask;
            b_left[pick_b]--;
            rr_all = static_cast<uint8_t>((pick_b + 1) & (PRF_BANK_NUM - 1));
            if (is_ld) rr_ld = static_cast<uint8_t>((pick_b + 1) & (PRF_BANK_NUM - 1));
            else rr_alu = static_cast<uint8_t>((pick_b + 1) & (PRF_BANK_NUM - 1));
            out.ren2dis.valid[i] = true;
          } else {
            stall = true;
            stall_preg = true;
            if (b_left[0] + b_left[1] + b_left[2] + b_left[3] > 0) g_int_wbank_stats.ren_bank_stall++;
          }
        } else if (left[fp] > 0) {
          alloc_reg_[i] = fp ? q.f.free_list[next[1]] : q.x.free_list[next[0]];
          next[fp] = (next[fp] + 1) % (fp ? FPRF_NUM : PRF_NUM);
          left[fp]--;
          out.ren2dis.valid[i] = true;
        } else {
          stall = true;
          stall_preg = true;
        }
      }
    }
    if (u.dest_en && !us.dest_fp && us.dest_areg != 0) {
      const uint32_t bit = 1u << us.dest_areg;
      if (is_elim) elim_areg_mask |= bit;
      else elim_areg_mask &= ~bit;
    }
  }
  g_pmu_back.ren_rob_full = stall_rob;
  g_pmu_back.ren_no_preg = stall_preg;
  if (!any_valid) return;

  wire<PRF_IDX_WIDTH> cur_x[ARF_NUM];
  std::memcpy(cur_x, q.x.spec, sizeof(cur_x));
  wire<PRF_IDX_WIDTH> cur_f[FP_ARF_NUM];
  if (any_fp) std::memcpy(cur_f, q.f.spec, sizeof(cur_f));

  for (int i = 0; i < DECODE_WIDTH; i++) {
    // static fields live in the uop pool: an invalid slot holds the handle of an instruction that has left the stage
    if (!q.inst_valid[i]) continue;
    Uop &r = out.ren2dis.uop[i];
    r = q.inst_r[i];
    UopS &rs = *r.operator->();
    rs.dest_preg = alloc_reg_[i];
    // EXP-020: a newly allocated physical register holds no stale value; the taint of a squashed wrong-path producer (a mispredict does not clear the table) must not leak to its next owner
    if (msd::active_cnt && r.dest_en && !elim_[i]) msd::clear_one(alloc_reg_[i]);
    rs.src1_preg = rs.src1_fp ? cur_f[rs.src1_areg] : cur_x[rs.src1_areg];
    rs.src2_preg = rs.src2_fp ? cur_f[rs.src2_areg] : cur_x[rs.src2_areg];
    if (rs.src3_en) rs.src3_preg = rs.src3_fp ? cur_f[rs.src3_areg] : cur_x[rs.src3_areg];
    rs.old_dest_preg = rs.dest_fp ? cur_f[rs.dest_areg] : cur_x[rs.dest_areg];
    wire<PRF_IDX_WIDTH> final_dest = alloc_reg_[i];
    if (elim_[i]) final_dest = rs.dest_preg = rs.src1_preg;
    if (r.dest_en) {
      if (rs.dest_fp) cur_f[rs.dest_areg] = final_dest;
      else if (rs.dest_areg != 0) cur_x[rs.dest_areg] = final_dest;
    }
  }
}

// The dispatch handshake: the fired slots, S2 advance, and ren2dec.ready (2-stage Ren: IDU -> S1 -> S2 -> DIS).
void Ren::comb_fire() {
  const Regs &q = q_;
  const bool flush = in.rob_bcast->flush, mispred = in.dec_bcast->mispred;
  const bool walking = q.walk_active;
  bool s2_ready = !flush && !mispred && !walking;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    fire_[i] = !walking && out.ren2dis.valid[i] && in.dis2ren->ready;
    s2_ready &= fire_[i] || !q.inst_valid[i];
  }
  s2_ready_ = s2_ready;
  bool s1_empty = true;
  for (int i = 0; i < DECODE_WIDTH; i++) if (q.s1_valid[i]) s1_empty = false;
  out.ren2dec.ready = !flush && !mispred && (s1_empty || s2_ready);
}

// The clock edge. Sparse REN_CKPT_NUM-entry FIFO checkpoints (branch spacing >= REN_CKPT_INTERVAL) +
// local ROB-indexed RenLog (1R1W: commit paused during walk) + 8-wide forward walk on mispredict.
void Ren::seq() {
  Regs &d = q_;   // updated in place
  const bool flush = in.rob_bcast->flush, mispred = in.dec_bcast->mispred;
  constexpr int K = REN_CKPT_NUM;
  const int old_rob_head = d.ren_rob_head;
  const int old_ckpt_count = d.ckpt_count;
  const int old_last_ckpt_idx = old_ckpt_count > 0 ? d.ckpt[(d.ckpt_tail + K - 1) % K].rob_idx : old_rob_head;
  auto age_of = [&](int idx) { return (idx - old_rob_head + ROB_NUM) % ROB_NUM; };

  // 0. Drain 1-cycle pipelined INT & FP free-list reclaims from previous cycle
  const bool use_bank_fl = (int_wbank_exp().ren_bal > 0);
  const bool use_prelist = (int_wbank_exp().ren_bal == 11);
  for (int i = 0; i < COMMIT_WIDTH; i++) {
    if (d.reclaim_q_valid[i]) {
      if (use_bank_fl) d.xb[d.reclaim_q_preg[i] & (PRF_BANK_NUM - 1)].reclaim(d.reclaim_q_preg[i]);
      else d.x.reclaim(d.reclaim_q_preg[i]);
      d.reclaim_q_valid[i] = 0;
    }
    if (d.fp_reclaim_q_valid[i]) {
      d.f.reclaim(d.fp_reclaim_q_preg[i]);
      d.fp_reclaim_q_valid[i] = 0;
    }
  }
  // 0b. Step 1-cycle pipelined commit -> ren_arch_cnt -> reclaim_q (p0 is permanently bound to x0 and never tracked/reclaimed)
  for (int i = 0; i < COMMIT_WIDTH; i++) {
    if (d.cnt_pipe_valid[i]) {
      if (d.cnt_pipe_dest[i] != 0) {
        d.arch_cnt[d.cnt_pipe_dest[i]]++;
        Assert(d.arch_cnt[d.cnt_pipe_dest[i]] < ARF_NUM && "Ren: arch_cnt[p>=1] must fit in 5 bits (<= 31)");
      }
      if (d.cnt_pipe_old[i] != 0) {
        Assert(d.arch_cnt[d.cnt_pipe_old[i]] > 0 && "Ren: arch_cnt underflow");
        if (--d.arch_cnt[d.cnt_pipe_old[i]] == 0) {
          d.reclaim_q_valid[i] = 1;
          d.reclaim_q_preg[i] = d.cnt_pipe_old[i];
        }
      }
      d.cnt_pipe_valid[i] = 0;
    }
  }
  Assert(d.arch_cnt[0] >= 1 && "Ren: arch_cnt[0] must stay >= 1");

  // 1. Commit: read from local RenLog (assert lockstep with ROB), advance ren_rob_head, retire old checkpoints
  const bool interrupt = in.rob_bcast->interrupt || in.rob_bcast->flush_self;
  int commit_cnt = 0;
  for (int i = 0; i < COMMIT_WIDTH; i++) {
    const auto &c = in.rob_commit->commit_entry[i];
    if (!c.valid) break;
    const int ridx = (old_rob_head + commit_cnt) % ROB_NUM;
    const RenLogEntry &e = d.ren_log[ridx];
    commit_cnt++;
    if (interrupt || is_exception(c.uop)) continue;
    Assert(bool(e.dest_en) == bool(c.uop.dest_en) && "RenLog: dest_en mismatch at commit");
    if (!e.dest_en) continue;
    Assert(bool(e.dest_fp) == bool(c.uop->dest_fp) && "RenLog: dest_fp mismatch at commit");
    Assert(int(e.dest_areg) == int(c.uop->dest_areg) && "RenLog: dest_areg mismatch at commit");
    Assert(int(e.dest_preg) == int(c.uop->dest_preg) && "RenLog: dest_preg mismatch at commit");
    Assert(int(e.old_dest_preg) == int(c.uop->old_dest_preg) && "RenLog: old_dest_preg mismatch at commit");
    Assert(bool(e.me_elim) == is_eliminated_move(c.uop) && "RenLog: me_elim mismatch at commit");
    if (e.dest_fp) {
      d.f.commit_alloc();
      d.fp_reclaim_q_valid[i] = 1;
      d.fp_reclaim_q_preg[i] = e.old_dest_preg;
      d.f.arch[e.dest_areg] = e.dest_preg;
    } else {
      Assert(!mispred && "Ren(ME): commit together with mispredict");
      if (!e.me_elim) {
        if (use_bank_fl) {
          const int b = e.dest_preg & (PRF_BANK_NUM - 1);
          Assert(int(d.xb[b].free_list[d.xb[b].head_commit & ((PRF_NUM / PRF_BANK_NUM) - 1)]) == int(e.dest_preg) &&
                 "RenBankFl: commit_alloc order mismatch");
          d.xb[b].commit_alloc();
        } else {
          d.x.commit_alloc();
        }
      }
      d.cnt_pipe_valid[i] = 1;
      d.cnt_pipe_dest[i] = e.dest_preg;
      d.cnt_pipe_old[i] = e.old_dest_preg;
      d.x.arch[e.dest_areg] = e.dest_preg;
    }
  }
  if (commit_cnt > 0) {
    d.ren_rob_head = (old_rob_head + commit_cnt) % ROB_NUM;
    d.ren_log_used -= commit_cnt;
    Assert(d.ren_log_used >= 0 && "RenLog: underflow at commit");
    while (d.ckpt_count > 0 && age_of(d.ckpt[d.ckpt_head].rob_idx) < commit_cnt) {
      d.ckpt[d.ckpt_head].valid = false;
      d.ckpt_head = (d.ckpt_head + 1) % K;
      d.ckpt_count--;
    }
  }
  // 2. Speculative state transition: flush > mispred > walk > normal rename fire
  if (flush) {
    d.x.restore_arch();
    if (use_bank_fl) for (int b = 0; b < PRF_BANK_NUM; b++) d.xb[b].restore_arch();
    d.f.restore_arch();
    d.ren_rob_head = 0;
    d.ren_rob_tail = 0;
    d.ren_log_used = 0;
    for (int i = 0; i < K; i++) d.ckpt[i].valid = false;
    d.ckpt_head = d.ckpt_tail = d.ckpt_count = 0;
    d.walk_active = false;
    d.walk_ptr = 0;
    d.walk_rem = 0;
  } else if (mispred) {
    Assert(commit_cnt == 0 && "Ren: commit during mispredict");
    const int br_idx = static_cast<int>(in.dec_bcast->redirect_rob_idx);
    const int br_age = age_of(br_idx);
    Assert(br_age < d.ren_log_used && "RenLog: mispredicted branch outside valid range");

    int best_k = -1;
    for (int k = 0; k < d.ckpt_count; k++) {
      const int slot = (d.ckpt_head + k) % K;
      if (d.ckpt[slot].valid && age_of(d.ckpt[slot].rob_idx) <= br_age) best_k = k;
    }
    if (best_k >= 0) {
      const int best_slot = (d.ckpt_head + best_k) % K;
      const RenCkptEntry &ck = d.ckpt[best_slot];
      std::memcpy(d.x.spec, ck.x_spec, sizeof(d.x.spec));
      std::memcpy(d.f.spec, ck.f_spec, sizeof(d.f.spec));
      d.x.head = ck.x_head;
      d.f.head = ck.f_head;
      if (use_bank_fl) for (int b = 0; b < PRF_BANK_NUM; b++) d.xb[b].head = ck.x_b_head[b];
      for (int k = best_k + 1; k < d.ckpt_count; k++) d.ckpt[(d.ckpt_head + k) % K].valid = false;
      d.ckpt_count = best_k + 1;
      d.ckpt_tail = (d.ckpt_head + d.ckpt_count) % K;
      const int best_age = age_of(ck.rob_idx);
      if (best_age == br_age) {
        d.walk_active = false;
        d.walk_rem = 0;
      } else {
        d.walk_active = true;
        d.walk_ptr = (ck.rob_idx + 1) % ROB_NUM;
        d.walk_rem = br_age - best_age;
      }
    } else {
      d.x.restore_arch();
      if (use_bank_fl) for (int b = 0; b < PRF_BANK_NUM; b++) d.xb[b].restore_arch();
      d.f.restore_arch();
      for (int i = 0; i < K; i++) d.ckpt[i].valid = false;
      d.ckpt_head = d.ckpt_tail = d.ckpt_count = 0;
      d.walk_active = true;
      d.walk_ptr = d.ren_rob_head;
      d.walk_rem = br_age + 1;
    }
    d.ren_rob_tail = (br_idx + 1) % ROB_NUM;
    d.ren_log_used = br_age + 1;
  } else if (d.walk_active) {
    const int step = std::min(d.walk_rem, DECODE_WIDTH);
    for (int k = 0; k < step; k++) {
      const RenLogEntry &e = d.ren_log[(d.walk_ptr + k) % ROB_NUM];
      if (!e.dest_en) continue;
      if (e.dest_fp) {
        d.f.spec[e.dest_areg] = e.dest_preg;
        d.f.take();
      } else {
        d.x.spec[e.dest_areg] = e.dest_preg;
        if (!e.me_elim) {
          if (use_bank_fl) {
            const int b = e.dest_preg & (PRF_BANK_NUM - 1);
            Assert(int(d.xb[b].free_list[d.xb[b].head & ((PRF_NUM / PRF_BANK_NUM) - 1)]) == int(e.dest_preg) &&
                   "RenBankFl: walk take mismatch");
            d.xb[b].take();
          } else {
            d.x.take();
          }
        }
      }
    }
    d.walk_ptr = (d.walk_ptr + step) % ROB_NUM;
    d.walk_rem -= step;
    if (d.walk_rem == 0) d.walk_active = false;
  } else {
    const bool can_alloc = (old_ckpt_count < K);
    const int anchor = old_last_ckpt_idx;
    bool ckpt_done = false;
    int fired_n = 0;
    int fired_int_n = 0;
    for (int i = 0; i < DECODE_WIDTH; i++) {
      if (!fire_[i]) continue;
      const Uop &r = out.ren2dis.uop[i];
      const int ridx = (d.ren_rob_tail + fired_n) % ROB_NUM;
      RenLogEntry &e = d.ren_log[ridx];
      e.dest_en = r.dest_en;
      e.dest_fp = r->dest_fp;
      e.dest_areg = r->dest_areg;
      e.dest_preg = r->dest_preg;
      e.old_dest_preg = r->old_dest_preg;
      e.me_elim = elim_[i];

      if (r.dest_en) {
        if (r->dest_fp) {
          d.f.spec[r->dest_areg] = r->dest_preg;
          d.f.take();
        } else {
          d.x.spec[r->dest_areg] = r->dest_preg;
          if (!elim_[i]) {
            if (use_bank_fl) {
              const int b = r->dest_preg & (PRF_BANK_NUM - 1);
              Assert(int(d.xb[b].free_list[d.xb[b].head & ((PRF_NUM / PRF_BANK_NUM) - 1)]) == int(r->dest_preg) &&
                     "RenBankFl: fire take mismatch");
              d.xb[b].take();
              fired_int_n++;
              if (!use_prelist) {
                const InstType ft = decode_inst_type(r->type);
                const bool is_ld = is_load(r) || (ft == AMO);
                d.rr_all = static_cast<uint8_t>((b + 1) & (PRF_BANK_NUM - 1));
                if (is_ld) d.rr_ld = static_cast<uint8_t>((b + 1) & (PRF_BANK_NUM - 1));
                else d.rr_alu = static_cast<uint8_t>((b + 1) & (PRF_BANK_NUM - 1));
              }
            } else {
              d.x.take();
            }
          }
        }
      }

      if (can_alloc && !ckpt_done) {
        const int dist = (ridx - anchor + ROB_NUM) % ROB_NUM;
        if (is_branch(r->type) && (dist >= REN_CKPT_INTERVAL)) {
          RenCkptEntry &ck = d.ckpt[d.ckpt_tail];
          ck.valid = true;
          ck.rob_idx = ridx;
          std::memcpy(ck.x_spec, d.x.spec, sizeof(d.x.spec));
          std::memcpy(ck.f_spec, d.f.spec, sizeof(d.f.spec));
          ck.x_head = d.x.head;
          ck.f_head = d.f.head;
          if (use_bank_fl) for (int b = 0; b < PRF_BANK_NUM; b++) ck.x_b_head[b] = d.xb[b].head;
          d.ckpt_tail = (d.ckpt_tail + 1) % K;
          d.ckpt_count++;
          ckpt_done = true;
        }
      }
      fired_n++;
    }
    d.ren_rob_tail = (d.ren_rob_tail + fired_n) % ROB_NUM;
    d.ren_log_used += fired_n;
    Assert(d.ren_log_used <= ROB_NUM && "RenLog: overflow at fire");
    if (use_prelist) {
      if (fired_int_n > 0) d.rr_all = static_cast<uint8_t>((d.rr_all + fired_int_n) & (PRF_BANK_NUM - 1));
      else if (csr_rr_flip_ && (d.rr_all & 2)) d.rr_all = static_cast<uint8_t>(d.rr_all & 1);
    }
  }
  fp_freelist_sanity(d);

  const bool s2_take = s2_ready_;
  const bool s1_take = out.ren2dec.ready;
  // Advance S2 from S1 before overwriting S1
  for (int i = 0; i < DECODE_WIDTH; i++) {
    if (flush || mispred) {
      d.inst_valid[i] = false;
    } else if (s2_take) {
      d.inst_valid[i] = d.s1_valid[i];
      d.inst_r[i] = d.s1_inst[i];
    } else {
      d.inst_valid[i] = d.inst_valid[i] && !fire_[i];
    }
  }
  // Advance S1 from IDU
  for (int i = 0; i < DECODE_WIDTH; i++) {
    if (flush || mispred) {
      d.s1_valid[i] = false;
    } else if (s1_take) {
      d.s1_valid[i] = in.dec2ren->valid[i];
      d.s1_inst[i] = in.dec2ren->uop[i];
    } else if (s2_take) {
      d.s1_valid[i] = false;
    }
  }
}
