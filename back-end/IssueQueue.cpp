#include "IssueQueue.h"
#include "IntWbankExp.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

IssueQueue::IssueQueue(const IssueQueueConfig &cfg)
    : id_(cfg.id), size(cfg.size), dispatch_width(cfg.dispatch_width),
      has_src1_(cfg.id != IQ_STD), has_src2_(cfg.id != IQ_MEM), has_src3_(cfg.id == IQ_FP) {
  num_ports_ = static_cast<int>(cfg.ports.size());
  Assert(num_ports_ <= ISSUE_WIDTH);
  for (int i = 0; i < num_ports_; i++) ports_[i] = cfg.ports[i];
  if (num_ports_ > 0) {
    port_lo = port_hi = ports_[0].port_idx;
    for (int i = 0; i < num_ports_; i++) {
      port_lo = std::min(port_lo, ports_[i].port_idx);
      port_hi = std::max(port_hi, ports_[i].port_idx + 1);
    }
  }
  q_.count = 0;
  q_.ld0_count = 0;
  q_.ld1_count = 0;
  q_.sta_count = 0;
  q4_mod4_en_ = (num_ports_ == 3) && (id_ == IQ_INT || id_ == IQ_INT1 || id_ == IQ_FP);
}

bool IssueQueue::slot_need_rf_park(int idx) const {
  const auto &u = q_.entry[idx].uop;
  const uint8_t byp = q_.src_byp[idx];
  if (id_ == IQ_FP) {
    const bool s1_fp = u->src1_en && u->src1_fp && ((byp & 0x4u) == 0);
    const bool s2_fp = u->src2_en && u->src2_fp && ((byp & 0x8u) == 0);
    const bool s3_fp = u->src3_en && ((byp & 0x10u) == 0);
    return s1_fp || s2_fp || s3_fp;
  }
  const bool s1_rf = has_src1_ && u->src1_en && (u->src1_preg != 0) && (u->src1_preg < PRF_NUM) && ((byp & 0x5u) == 0);
  const bool s2_rf = (id_ != IQ_MEM) && u->src2_en && (u->src2_preg != 0) && (u->src2_preg < PRF_NUM) &&
                     ((byp & 0xAu) == 0);
  const bool s2_fp_rf = (id_ == IQ_STD) && u->src2_en && u->src2_fp && ((byp & 0x8u) == 0);
  return s1_rf || s2_rf || s2_fp_rf;
}

void IssueQueue::comb_begin() {
  const Regs &q = q_;
  if (id_ == IQ_MEM) {
    Assert(g_dse.iq_mem == IQ_MEM_SIZE && "runtime iq_mem DSE cap unsupported on split IQ_MEM");
    Assert(q.ld0_count >= 0 && q.ld0_count <= kSplitLd0Size && "IQ_LD0 count out of range");
    Assert(q.ld1_count >= 0 && q.ld1_count <= kSplitLd1Size && "IQ_LD1 count out of range");
    Assert(q.sta_count >= 0 && q.sta_count <= kSplitStaSize && "IQ_STA count out of range");
    Assert(q.ld0_count + q.ld1_count + q.sta_count == q.count && "IQ_MEM split count mismatch");
    const int eff_ld0 = std::min(kSplitLd0Size, q.ld0_count + ld0_grant_free_prev_);
    const int eff_ld1 = std::min(kSplitLd1Size, q.ld1_count + ld1_grant_free_prev_);
    const int eff_sta = std::min(kSplitStaSize, q.sta_count + sta_grant_free_prev_);
    out.ld0_free_slots = dse_free(kSplitLd0Size, eff_ld0);
    out.ld1_free_slots = dse_free(kSplitLd1Size, eff_ld1);
    out.sta_free_slots = dse_free(kSplitStaSize, eff_sta);
    out.free_slots = out.ld0_free_slots + out.ld1_free_slots + out.sta_free_slots;
  } else {
    const int eff_cnt = std::min(size, q.count + grant_free_prev_);
    out.free_slots = dse_free(dse_iq_cap(id_, size), eff_cnt);
    out.ld0_free_slots = 0;
    out.ld1_free_slots = 0;
    out.sta_free_slots = 0;
  }
  in.issue_block = 0;
  in.flush_all = 0;
  in.flush_br = 0;
  in.flush_rob_idx = 0;
  in.flush_rob_flag = 0;
}

void IssueQueue::set_wakeup(const uint32_t *pregs, int n, const uint8_t *spec_masks, const uint8_t *exu_byp) {
  Assert(n <= kMaxWakeCh);
  wake_n_ = n;
  if (n <= 0) return;
  std::memcpy(wake_pregs_, pregs, static_cast<size_t>(n) * sizeof(uint32_t));
  if (spec_masks) std::memcpy(wake_spec_masks_, spec_masks, static_cast<size_t>(n));
  else std::memset(wake_spec_masks_, 0, static_cast<size_t>(n));
  if (exu_byp) std::memcpy(wake_exu_byp_, exu_byp, static_cast<size_t>(n));
  else std::memset(wake_exu_byp_, 0, static_cast<size_t>(n));
}

void IssueQueue::set_cancel(const uint32_t *pregs, int n, uint8_t port_mask, uint32_t rf_cancel_mask) {
  Assert(n <= LSU_LOAD_WB_WIDTH + ALU_NUM);
  cancel_n_ = n;
  if (n > 0) std::memcpy(cancel_pregs_, pregs, static_cast<size_t>(n) * sizeof(uint32_t));
  cancel_port_mask_ = port_mask;
  rf_cancel_mask_ = rf_cancel_mask;
}

bool IssueQueue::in_cancel(uint32_t preg) const {
  for (int i = 0; i < cancel_n_; i++) if (cancel_pregs_[i] == preg) return true;
  return false;
}

bool IssueQueue::is_cancelled(const Uop &u) const {
  if (cancel_n_ == 0) return false;
  return (has_src1_ && u->src1_en && in_cancel(u->src1_preg)) ||
         (has_src2_ && u->src2_en && in_cancel(u->src2_preg)) ||
         (has_src3_ && u->src3_en && in_cancel(u->src3_preg));
}

void IssueQueue::apply_cancel(uint64_t must_restore_mask) {
  for (uint64_t m = d_vmask_; m; m &= m - 1) {
    const int idx = __builtin_ctzll(m);
    if (q_.spec_rr[idx] != 0 || q_.rf_rr[idx] != 0) continue;
    auto &ent = q_.entry[idx];
    bool chg = false;
    if (has_src1_ && ent.uop->src1_en && !ent.uop.src1_busy && in_cancel(ent.uop->src1_preg)) { ent.uop.src1_busy = true; chg = true; }
    if (has_src2_ && ent.uop->src2_en && !ent.uop.src2_busy && in_cancel(ent.uop->src2_preg)) { ent.uop.src2_busy = true; chg = true; }
    if (has_src3_ && ent.uop->src3_en && !ent.uop.src3_busy && in_cancel(ent.uop->src3_preg)) { ent.uop.src3_busy = true; chg = true; }
    if (must_restore_mask & (1ull << idx)) {
      Assert(chg && "cancelled spec_rr IQ slot missing src_busy restore");
    }
    if (chg) {
      set_dep_bits_for_slot(ent, idx);
      mark_slot(idx);
    }
  }
}

void IssueQueue::wakeup(const uint32_t *pregs, int n) {
  for (int i = 0; i < n; i++) {
    const uint32_t preg = pregs[i];
    if (preg >= TAG_NUM) continue;
    const uint8_t spec_m = wake_spec_masks_[i];
    const bool exu_b = (wake_exu_byp_[i] != 0) && (preg != 0) && (preg < PRF_NUM);

    if (has_src1_) {
      if (uint64_t mask1 = q_.wake_matrix_src1[preg]) {
        q_.wake_matrix_src1[preg] = 0;
        do {
          const int idx = __builtin_ctzll(mask1);
          mask1 &= (mask1 - 1);
          auto &ent = q_.entry[idx];
          if (ent.valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
              ent.uop->src1_en && ent.uop.src1_busy && ent.uop->src1_preg == preg) {
            ent.uop.src1_busy = false;
            const uint64_t bit = 1ull << idx;
            if (spec_m) { q_.spec_t1[idx] |= spec_m; spec_t1_mask_ |= bit; q_.src_byp[idx] |= 4u; src_byp_mask_ |= bit; }
            if (exu_b) { q_.src_byp[idx] |= 1u; src_byp_mask_ |= bit; }
            mark_slot(idx);
          }
        } while (mask1);
      }
    }

    if (has_src2_) {
      if (uint64_t mask2 = q_.wake_matrix_src2[preg]) {
        q_.wake_matrix_src2[preg] = 0;
        do {
          const int idx = __builtin_ctzll(mask2);
          mask2 &= (mask2 - 1);
          auto &ent = q_.entry[idx];
          if (ent.valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
              ent.uop->src2_en && ent.uop.src2_busy && ent.uop->src2_preg == preg) {
            ent.uop.src2_busy = false;
            const uint64_t bit = 1ull << idx;
            if (spec_m) { q_.spec_t1[idx] |= spec_m; spec_t1_mask_ |= bit; q_.src_byp[idx] |= 8u; src_byp_mask_ |= bit; }
            if (exu_b) { q_.src_byp[idx] |= 2u; src_byp_mask_ |= bit; }
            mark_slot(idx);
          }
        } while (mask2);
      }
    }

    if (has_src3_) {
      if (uint64_t mask3 = q_.wake_matrix_src3[preg]) {
        q_.wake_matrix_src3[preg] = 0;
        do {
          const int idx = __builtin_ctzll(mask3);
          mask3 &= (mask3 - 1);
          auto &ent = q_.entry[idx];
          if (ent.valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
              ent.uop->src3_en && ent.uop.src3_busy && ent.uop->src3_preg == preg) {
            ent.uop.src3_busy = false;
            if (spec_m) {
              const uint64_t bit = 1ull << idx;
              q_.spec_t1[idx] |= spec_m;
              spec_t1_mask_ |= bit;
              q_.src_byp[idx] |= 16u;
              src_byp_mask_ |= bit;
            }
            mark_slot(idx);
          }
        } while (mask3);
      }
    }
  }
}

void IssueQueue::comb_issue() {
  const Regs &q = q_;
  if (grants_live) {
    for (int p = port_lo; p < port_hi; p++) out.issue_grants[p].valid = false;
    grants_live = false;
  }
  if (ready_bits_ == 0) return;
  schedule();

  for (int k = 0; k < sched_result_n_; k++) {
    const int entry_idx = sched_result_[k].first;
    const int phys_port = sched_result_[k].second;
    if (in.issue_block || is_cancelled(q.entry[entry_idx].uop)) continue;
    const int why = in.grant_gate ? in.grant_gate(in.cb_ctx, q.entry[entry_idx].uop, phys_port) : 0;
    if (!why) {
      const bool rf_park = slot_need_rf_park(entry_idx);
      out.issue_grants[phys_port].valid = true;
      out.issue_grants[phys_port].uop = q.entry[entry_idx].uop;
      out.issue_grants[phys_port].spec_t1 = q.spec_t1[entry_idx];
      out.issue_grants[phys_port].src_byp = q.src_byp[entry_idx];
      out.issue_grants[phys_port].rf_park = rf_park;
      grants_live = true;
      committed_picks_[committed_picks_n_++] = {entry_idx, phys_port, rf_park};
    } else if (in.on_refuse) {
      in.on_refuse(why, alt_exists(phys_port));
    }
  }
}

void IssueQueue::dec_split_count(int idx, bool grant_free) {
  if (id_ != IQ_MEM) return;
  if (idx < kSplitLd1Base) {
    q_.ld0_count--;
    Assert(q_.ld0_count >= 0 && "IQ_LD0 count underflow");
    if (grant_free) ld0_grant_free_prev_++;
  } else if (idx < kSplitStaBase) {
    q_.ld1_count--;
    Assert(q_.ld1_count >= 0 && "IQ_LD1 count underflow");
    if (grant_free) ld1_grant_free_prev_++;
  } else {
    q_.sta_count--;
    Assert(q_.sta_count >= 0 && "IQ_STA count underflow");
    if (grant_free) sta_grant_free_prev_++;
  }
}

uint8_t IssueQueue::compute_cap3(const Uop &u) const {
  uint8_t cap = 0;
  const uint64_t op_bit = 1ULL << static_cast<uint32_t>(u.op);
  for (int p = 0; p < 3; p++) {
    const int pp = ports_[p].port_idx;
    const bool port_has_br = (ports_[p].capability_mask & OP_MASK_BR) != 0;
    const bool port_no_pc =
        (pp >= IQ_ALU_PORT_BASE && pp < IQ_ALU_PORT_BASE + ALU_NUM && !port_has_br);
    if ((ports_[p].capability_mask & op_bit) &&
        !(port_no_pc && u->src1_is_pc) &&
        port_uop_allowed(pp, u)) {
      cap |= static_cast<uint8_t>(1u << p);
    }
  }
  Assert(cap != 0 && "Q4_MOD4 uop has zero legal ports");
  return cap;
}

int IssueQueue::enqueue(const IqStoredEntry &inst) {
  if (id_ == IQ_MEM) {
    uint64_t sub_mask = 0;
    if (inst.sub_iq == 0) {
      Assert(inst.uop.op == UOP_LOAD && "non-LOAD routed to IQ_LD0");
      if (q_.ld0_count >= kSplitLd0Size) return 0;
      sub_mask = kSplitLd0Mask;
    } else if (inst.sub_iq == 1) {
      Assert(inst.uop.op == UOP_LOAD && "non-LOAD routed to IQ_LD1");
      if (q_.ld1_count >= kSplitLd1Size) return 0;
      sub_mask = kSplitLd1Mask;
    } else {
      Assert(inst.sub_iq == 2 && inst.uop.op == UOP_STA && "non-STA routed to IQ_STA");
      if (q_.sta_count >= kSplitStaSize) return 0;
      sub_mask = kSplitStaMask;
    }
    const uint64_t freebits = sub_mask & ~(alloc_mask_ | d_vmask_);
    if (!freebits) return 0;
    const int i = __builtin_ctzll(freebits);
    const uint64_t bit = 1ull << i;
#ifndef IQ_NEG_CONTROL
    mark_slot(i);
#endif
    q_.entry[i] = inst;
    q_.entry[i].valid = true;
    q_.spec_t1[i] = inst.spec_t1;
    q_.spec_rr[i] = 0;
    q_.src_byp[i] = inst.src_byp;
    q_.rf_rr[i] = 0;
    if (inst.spec_t1) spec_t1_mask_ |= bit;
    if (inst.src_byp) src_byp_mask_ |= bit;
    d_vmask_ |= bit;
    set_dep_bits_for_slot(q_.entry[i], i);
    q_.count++;
    if (inst.sub_iq == 0) q_.ld0_count++;
    else if (inst.sub_iq == 1) q_.ld1_count++;
    else q_.sta_count++;
    return 1;
  }
  const int cap = dse_iq_cap(id_, size);
  if (q_.count >= cap) return 0;
  const uint64_t freebits = ~(alloc_mask_ | d_vmask_);
  if (!freebits) return 0;
  const int i = __builtin_ctzll(freebits);
  if (i >= cap) return 0;
  const uint64_t bit = 1ull << i;
#ifndef IQ_NEG_CONTROL
  mark_slot(i);
#endif
  q_.entry[i] = inst;
  q_.entry[i].valid = true;
  q_.spec_t1[i] = inst.spec_t1;
  q_.spec_rr[i] = 0;
  q_.src_byp[i] = inst.src_byp;
  q_.rf_rr[i] = 0;
  if (q4_mod4_en_) q_.slot_cap[i] = compute_cap3(inst.uop);
  if (inst.spec_t1) spec_t1_mask_ |= bit;
  if (inst.src_byp) src_byp_mask_ |= bit;
  d_vmask_ |= bit;
  set_dep_bits_for_slot(q_.entry[i], i);
  q_.count++;
  return 1;
}

void IssueQueue::flush_br() {
  for (uint64_t m = d_vmask_; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    if (!is_younger_rob(q_.entry[i].uop->rob_idx, q_.entry[i].uop->rob_flag, in.flush_rob_idx, in.flush_rob_flag)) continue;
    clear_dep_bits_for_slot(q_.entry[i], i);
    q_.entry[i].valid = false;
    q_.spec_t1[i] = 0;
    q_.spec_rr[i] = 0;
    q_.src_byp[i] = 0;
    q_.rf_rr[i] = 0;
    const uint64_t nbit = ~(1ull << i);
    d_vmask_ &= nbit;
    spec_t1_mask_ &= nbit;
    spec_rr_mask_ &= nbit;
    src_byp_mask_ &= nbit;
    rf_rr_mask_ &= nbit;
    mark_slot(i);
    q_.count--;
    dec_split_count(i, false);
  }
}

void IssueQueue::flush_all() {
  if (d_vmask_ == 0 && spec_t1_mask_ == 0 && spec_rr_mask_ == 0 && src_byp_mask_ == 0 && rf_rr_mask_ == 0 &&
      ready_bits_ == 0 && slot_dirty_ == 0) {
    q_.count = q_.ld0_count = q_.ld1_count = q_.sta_count = 0;
    return;
  }
  for (uint64_t m = d_vmask_; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    clear_dep_bits_for_slot(q_.entry[i], i);
    q_.entry[i].valid = false;
  }
  for (uint64_t m = spec_t1_mask_; m; m &= m - 1) q_.spec_t1[__builtin_ctzll(m)] = 0;
  for (uint64_t m = spec_rr_mask_; m; m &= m - 1) q_.spec_rr[__builtin_ctzll(m)] = 0;
  for (uint64_t m = src_byp_mask_; m; m &= m - 1) q_.src_byp[__builtin_ctzll(m)] = 0;
  for (uint64_t m = rf_rr_mask_; m; m &= m - 1) q_.rf_rr[__builtin_ctzll(m)] = 0;
  spec_t1_mask_ = spec_rr_mask_ = src_byp_mask_ = rf_rr_mask_ = 0;
  d_vmask_ = 0;
  ready_bits_ = 0;
  slot_dirty_ = 0;
  q_.count = 0;
  q_.ld0_count = 0;
  q_.ld1_count = 0;
  q_.sta_count = 0;
}

void IssueQueue::commit_issue() {
  grant_free_prev_ = 0;
  ld0_grant_free_prev_ = 0;
  ld1_grant_free_prev_ = 0;
  sta_grant_free_prev_ = 0;
  for (int k = 0; k < committed_picks_n_; k++) {
    const auto &pk = committed_picks_[k];
    const int idx = pk.idx;
    if (!q_.entry[idx].valid) continue;
#ifndef NDEBUG
    {
      const auto &u = q_.entry[idx].uop;
      const uint64_t b = 1ull << idx;
      if (has_src1_ && u->src1_en && u->src1_preg < TAG_NUM) Assert((q_.wake_matrix_src1[u->src1_preg] & b) == 0);
      if (has_src2_ && u->src2_en && u->src2_preg < TAG_NUM) Assert((q_.wake_matrix_src2[u->src2_preg] & b) == 0);
      if (has_src3_ && u->src3_en && u->src3_preg < TAG_NUM) Assert((q_.wake_matrix_src3[u->src3_preg] & b) == 0);
    }
#endif
    const uint64_t bit = 1ull << idx;
    const bool park_spec = (q_.spec_t1[idx] != 0);
    if (park_spec || pk.rf_park) {
      if (park_spec) {
        q_.spec_rr[idx] = q_.spec_t1[idx];
        q_.spec_t1[idx] = 0;
        spec_t1_mask_ &= ~bit;
        spec_rr_mask_ |= bit;
      }
      if (pk.rf_park) {
        q_.rf_rr[idx] = static_cast<uint8_t>(pk.phys_port + 1);
        rf_rr_mask_ |= bit;
      }
      mark_slot(idx);
    } else {
      q_.entry[idx].valid = false;
      d_vmask_ &= ~bit;
      mark_slot(idx);
      q_.count--;
      grant_free_prev_++;
      dec_split_count(idx, true);
    }
  }
  committed_picks_n_ = 0;
}

void IssueQueue::seq() {
  alloc_mask_ = d_vmask_;
  if (d_vmask_ == 0 && in.enq_n == 0 && committed_picks_n_ == 0 &&
      spec_rr_mask_ == 0 && rf_rr_mask_ == 0 && spec_t1_mask_ == 0 &&
      src_byp_mask_ == 0 && slot_dirty_ == 0) {
    grant_free_prev_ = ld0_grant_free_prev_ = ld1_grant_free_prev_ = sta_grant_free_prev_ = 0;
    return;
  }
  uint64_t restored_rr_mask = 0;
  if (uint64_t rr_m = (spec_rr_mask_ | rf_rr_mask_) & d_vmask_) {
    do {
      const int idx = __builtin_ctzll(rr_m);
      rr_m &= rr_m - 1;
      const uint8_t sm = q_.spec_rr[idx];
      const uint8_t rp = q_.rf_rr[idx];
      const bool lsu_cn = (sm & cancel_port_mask_) != 0;
      const bool rf_cn = (rp != 0) && ((rf_cancel_mask_ & (1u << (rp - 1))) != 0);
      const uint64_t bit = 1ull << idx;
      q_.spec_rr[idx] = 0;
      q_.rf_rr[idx] = 0;
      if (!lsu_cn && !rf_cn) {
        q_.entry[idx].valid = false;
        d_vmask_ &= ~bit;
        mark_slot(idx);
        q_.count--;
        dec_split_count(idx, false);
      } else {
        if (lsu_cn) restored_rr_mask |= bit;
        mark_slot(idx);
      }
    } while (rr_m);
    spec_rr_mask_ = 0;
    rf_rr_mask_ = 0;
  }
  commit_issue();
  if (spec_t1_mask_) {
    for (uint64_t m = spec_t1_mask_; m; m &= m - 1) q_.spec_t1[__builtin_ctzll(m)] = 0;
    spec_t1_mask_ = 0;
  }
  if (src_byp_mask_) {
    for (uint64_t m = src_byp_mask_; m; m &= m - 1) q_.src_byp[__builtin_ctzll(m)] = 0;
    src_byp_mask_ = 0;
  }
  if (cancel_n_ > 0) apply_cancel(restored_rr_mask);
  else Assert(restored_rr_mask == 0 && "restored spec_rr without cancel_pregs");
  if (wake_n_ > 0 && q_.count > 0 && ((d_vmask_ & ~ready_bits_) != 0 || cancel_n_ > 0)) wakeup(wake_pregs_, wake_n_);
  for (int w = 0; w < in.enq_n; w++) {
    const auto &req = in.enq_reqs[w];
    if (!req.valid) continue;
    const int success = enqueue(req);
    Assert(success && "issue queue overflow: dispatch logic error");
  }
  if (in.flush_all) {
    flush_all();
    grant_free_prev_ = ld0_grant_free_prev_ = ld1_grant_free_prev_ = sta_grant_free_prev_ = 0;
  } else if (in.flush_br) {
    flush_br();
    grant_free_prev_ = ld0_grant_free_prev_ = ld1_grant_free_prev_ = sta_grant_free_prev_ = 0;
  }
  if (id_ == IQ_MEM) {
    Assert(q_.ld0_count >= 0 && q_.ld0_count <= kSplitLd0Size && "IQ_LD0 count out of range");
    Assert(q_.ld1_count >= 0 && q_.ld1_count <= kSplitLd1Size && "IQ_LD1 count out of range");
    Assert(q_.sta_count >= 0 && q_.sta_count <= kSplitStaSize && "IQ_STA count out of range");
    Assert(q_.ld0_count + q_.ld1_count + q_.sta_count == q_.count && "IQ_MEM split count mismatch");
  }
  if (slot_dirty_) {
    for (uint64_t m = slot_dirty_; m; m &= m - 1) refresh_ready(__builtin_ctzll(m));
    slot_dirty_ = 0;
  }
}

bool IssueQueue::port_uop_allowed(int phys_port, const Uop &u) {
  if (phys_port >= IQ_FP_PORT_BASE && phys_port < ISSUE_WIDTH - 1 && u.dest_en && !u->dest_fp)
    return false;
  const auto &cfg = int_wbank_exp();
  if (cfg.iq_mode >= 2 && phys_port >= IQ_ALU_PORT_BASE && phys_port < IQ_ALU_PORT_BASE + 4) {
    if (u.dest_en && !u->dest_fp && u->dest_preg != 0 && u->dest_preg < PRF_NUM) {
      const bool exempt = (cfg.ren_bal == 0) &&
                          (u.op == UOP_CSR || u.op == UOP_DIV || u.op == UOP_MUL);
      if (!exempt && (static_cast<int>(u->dest_preg) & (PRF_BANK_NUM - 1)) != (phys_port - IQ_ALU_PORT_BASE))
        return false;
    }
  }
  return true;
}

bool IssueQueue::alt_exists(int phys_port) const {
  int local = -1;
  for (int k = 0; k < num_ports_; k++) if (ports_[k].port_idx == phys_port) local = k;
  if (local < 0) return false;
  for (int r = 0; r < ready_n_; r++) {
    const int idx = ready_indices_[r];
    if (inst_issued_mask_ & (1ull << idx)) continue;
    const uint64_t bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
    if (!(ports_[local].capability_mask & bit)) continue;
    if (!port_uop_allowed(phys_port, q_.entry[idx].uop)) continue;
    if (!in.gate_probe || in.gate_probe(in.cb_ctx, q_.entry[idx].uop, phys_port) == 0) return true;
  }
  return false;
}

void IssueQueue::schedule() {
  sched_result_n_ = 0;
  ready_n_ = 0;
  inst_issued_mask_ = 0;
  if (id_ == IQ_MEM) {
    if (in.ld_budget == 0 && in.ld_head_bypass) {
      for (uint64_t m = ready_bits_; m; m &= m - 1) ready_indices_[ready_n_++] = __builtin_ctzll(m);
    }
    auto is_older_slot = [&](int lhs, int rhs) -> bool {
      const auto &a = q_.entry[lhs].uop;
      const auto &b = q_.entry[rhs].uop;
      if (a->rob_flag == b->rob_flag) {
        if (a->rob_idx != b->rob_idx) return a->rob_idx < b->rob_idx;
      } else {
        if (a->rob_idx != b->rob_idx) return a->rob_idx > b->rob_idx;
      }
      return lhs < rhs;
    };
    auto pick_2p = [&](uint64_t sub_m, UopType kind, int &p0, int &p1) {
      uint64_t m = ready_bits_ & sub_m;
      if (!m) { p0 = p1 = -1; return; }
      int l = __builtin_ctzll(m);
      int h = 63 - __builtin_clzll(m);
      int o = l;
      Assert(q_.entry[l].uop.op == kind && "unexpected uop kind in split IQ_MEM sub-queue");
      for (uint64_t rem = m & (m - 1); rem; rem &= rem - 1) {
        const int idx = __builtin_ctzll(rem);
        Assert(q_.entry[idx].uop.op == kind && "unexpected uop kind in split IQ_MEM sub-queue");
        if (is_older_slot(idx, o)) o = idx;
      }
      p0 = o;
      p1 = (o == l) ? ((h != o) ? h : -1) : l;
      Assert(!(p0 >= 0 && p1 >= 0 && p0 == p1) && "split IQ_MEM p0/p1 collision");
    };
    int ld0_a = -1, ld0_b = -1, ld1_a = -1, ld1_b = -1, sta0 = -1, sta1 = -1;
    pick_2p(kSplitLd0Mask, UOP_LOAD, ld0_a, ld0_b);
    pick_2p(kSplitLd1Mask, UOP_LOAD, ld1_a, ld1_b);
    pick_2p(kSplitStaMask, UOP_STA, sta0, sta1);

    uint32_t agu_used = 0;
    int ld_issued_n = 0;
    auto emit_agu = [&](int idx, int ap) -> bool {
      if (idx < 0) return false;
      Assert(ap >= 0 && ap < LSU_AGU_COUNT && "AGU port out of range");
      Assert(!(agu_used & (1u << ap)) && "AGU physical port collision");
      Assert(!(inst_issued_mask_ & (1ull << idx)) && "duplicate IQ_MEM slot issue");
      const int phys = IQ_AGU_PORT_BASE + ap;
      if (in.presel_ok && !in.presel_ok(in.cb_ctx, q_.entry[idx].uop, phys)) return false;
      sched_result_[sched_result_n_++] = {idx, phys};
      inst_issued_mask_ |= (1ull << idx);
      agu_used |= 1u << ap;
      return true;
    };

    Assert(in.ld0_budget + in.ld1_budget == in.ld_budget && "ld0_budget + ld1_budget != ld_budget");
    if (in.ld_budget > 0) {
      if (in.ld0_budget >= 1 && emit_agu(ld0_a, agu::ld_port(0))) ld_issued_n++;
      if (in.ld1_budget >= 1 && emit_agu(ld1_a, agu::ld_port(1))) ld_issued_n++;
      if (in.ld0_budget >= 2 && emit_agu(ld0_b, agu::ld_port(2))) ld_issued_n++;
      if (in.ld1_budget >= 2 && emit_agu(ld1_b, agu::ld_port(3))) ld_issued_n++;
      Assert(ld_issued_n <= in.ld_budget && "IQ_MEM load budget exceeded");
    } else if (in.ld_head_bypass) {
      int bp0 = -1, bp1 = -1;
      for (int r = 0; r < ready_n_; r++) {
        const int idx = ready_indices_[r];
        if (idx >= kSplitStaBase) break;
        if (q_.entry[idx].uop->rob_idx != in.ld_head_rob_idx) continue;
        if (idx < kSplitLd1Base) { if (bp0 < 0) bp0 = idx; }
        else { if (bp1 < 0) bp1 = idx; }
      }
      Assert(!(bp0 >= 0 && bp1 >= 0) && "duplicate head_incomplete load across IQ_LD0 and IQ_LD1");
      if (bp0 >= 0 && emit_agu(bp0, agu::ld_port(0))) ld_issued_n++;
      if (bp1 >= 0 && emit_agu(bp1, agu::ld_port(1))) ld_issued_n++;
      Assert(ld_issued_n <= 1 && "ld_head_bypass issued >1 load");
    }

    emit_agu(sta0, agu::st_port(0));
    if (sta1 >= 0) {
      const int sh3 = agu::st_port(1);
      const int sh2 = agu::st_port(2);
      if (!(agu_used & (1u << sh3))) emit_agu(sta1, sh3);
      else if (!(agu_used & (1u << sh2))) emit_agu(sta1, sh2);
    }
    return;
  }

  for (uint64_t m = ready_bits_; m; m &= m - 1) {
    ready_indices_[ready_n_++] = __builtin_ctzll(m);
  }
  if (id_ == IQ_STD) {
    int p0 = -1, p1 = -1;
    if (num_ports_ >= 1) {
      for (int r = 0; r < ready_n_; r++) {
        const int idx = ready_indices_[r];
        const uint64_t op_bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
        if (!(ports_[0].capability_mask & op_bit)) continue;
        if (!port_uop_allowed(ports_[0].port_idx, q_.entry[idx].uop)) continue;
        if (in.presel_ok && !in.presel_ok(in.cb_ctx, q_.entry[idx].uop, ports_[0].port_idx)) continue;
        p0 = idx;
        break;
      }
    }
    if (num_ports_ >= 2) {
      for (int r = ready_n_ - 1; r >= 0; r--) {
        const int idx = ready_indices_[r];
        const uint64_t op_bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
        if (!(ports_[1].capability_mask & op_bit)) continue;
        if (!port_uop_allowed(ports_[1].port_idx, q_.entry[idx].uop)) continue;
        if (in.presel_ok && !in.presel_ok(in.cb_ctx, q_.entry[idx].uop, ports_[1].port_idx)) continue;
        p1 = idx;
        break;
      }
    }
    if (p1 >= 0 && p1 == p0) p1 = -1;
    Assert(!(p0 >= 0 && p1 >= 0 && p0 == p1) && "IQ_STD dual-ended collision");
    if (p0 >= 0) {
      sched_result_[sched_result_n_++] = {p0, ports_[0].port_idx};
      inst_issued_mask_ |= (1ull << p0);
    }
    if (p1 >= 0) {
      sched_result_[sched_result_n_++] = {p1, ports_[1].port_idx};
      inst_issued_mask_ |= (1ull << p1);
    }
    return;
  }

  if (q4_mod4_en_) {
    // Q4_MOD4: Stateless 4-group mod-4 interleaved dual-ended parallel 3-port select (IQ_INT, IQ_INT1, IQ_FP).
    // Groups 32 slots into 4 mod-4 8-bit groups G_k = {4b+k : b=0..7}:
    //   p0 = lowest k in 0..3 with cand0 in G_k, lowest b in 0..7
    //   p1 = highest k in 3..0 with cand1 in G_k, highest b in 7..0 (killed if p1 == p0)
    //   p2 = oldest ready BR (if port_has_br) else first free in {lo(G_0..3), hi(G_0..3)} of cand2 != p0, p1
    uint64_t cand[3] = {0, 0, 0};
    for (uint64_t m = ready_bits_; m; m &= m - 1) {
      const int idx = __builtin_ctzll(m);
      const uint8_t cap = q_.slot_cap[idx];
      for (int p = 0; p < 3; p++) {
        if (!((cap >> p) & 1u)) continue;
        if (in.presel_ok && !in.presel_ok(in.cb_ctx, q_.entry[idx].uop, ports_[p].port_idx)) continue;
        cand[p] |= (1ull << idx);
      }
    }
    int p0 = -1, p1 = -1;
    for (int k = 0; k < 4 && p0 < 0; k++) {
      uint8_t gm = 0;
      for (int b = 0; b < 8; b++) if ((cand[0] >> (4 * b + k)) & 1ull) gm |= static_cast<uint8_t>(1u << b);
      if (gm) p0 = 4 * __builtin_ctz(gm) + k;
    }
    for (int k = 3; k >= 0 && p1 < 0; k--) {
      uint8_t gm = 0;
      for (int b = 0; b < 8; b++) if ((cand[1] >> (4 * b + k)) & 1ull) gm |= static_cast<uint8_t>(1u << b);
      if (gm) p1 = 4 * (31 - __builtin_clz(gm)) + k;
    }
    if (p1 >= 0 && p1 == p0) p1 = -1;

    int p2 = -1;
    const bool port_has_br = (ports_[2].capability_mask & OP_MASK_BR) != 0;
    const bool mode3_1w = (int_wbank_exp().iq_mode == 3) && (id_ == IQ_INT || id_ == IQ_INT1);
    auto is_1c_int_wb = [&](int idx) -> bool {
      const auto &u = q_.entry[idx].uop;
      return u.dest_en && !u->dest_fp && u->dest_preg != 0 && u->dest_preg < PRF_NUM &&
             u.op != UOP_MUL && u.op != UOP_DIV && u.op != UOP_I2F;
    };
    if (port_has_br) {
      int best_br = -1;
      for (uint64_t m = cand[2]; m; m &= m - 1) {
        const int idx = __builtin_ctzll(m);
        if (!((1ULL << q_.entry[idx].uop.op) & OP_MASK_BR)) continue;
        if (mode3_1w && is_1c_int_wb(idx)) {
          const int bloc = static_cast<int>(q_.entry[idx].uop->dest_preg) & 1;
          if (in.exu_bank_busy_t1[bloc]) continue;
        }
        if (best_br < 0) {
          best_br = idx;
        } else {
          const auto &a = q_.entry[idx].uop;
          const auto &b = q_.entry[best_br].uop;
          const bool older = (a->rob_flag == b->rob_flag) ? (a->rob_idx < b->rob_idx)
                                                          : (a->rob_idx > b->rob_idx);
          if (older) best_br = idx;
        }
      }
      p2 = best_br;
      if (mode3_1w && p2 >= 0 && is_1c_int_wb(p2)) {
        const int bloc = static_cast<int>(q_.entry[p2].uop->dest_preg) & 1;
        if (bloc == 0 && p0 >= 0 && is_1c_int_wb(p0)) {
          p0 = -1;
          g_int_wbank_stats.isu_p45_wbank_blk++;
        } else if (bloc == 1 && p1 >= 0 && is_1c_int_wb(p1)) {
          p1 = -1;
          g_int_wbank_stats.isu_p45_wbank_blk++;
        }
      }
    }
    if (p2 < 0 && cand[2]) {
      uint64_t cand2_eff = cand[2];
      if (mode3_1w) {
        const bool b0_taken = in.exu_bank_busy_t1[0] || (p0 >= 0 && is_1c_int_wb(p0));
        const bool b1_taken = in.exu_bank_busy_t1[1] || (p1 >= 0 && is_1c_int_wb(p1));
        if (b0_taken || b1_taken) {
          for (uint64_t m = cand2_eff; m; m &= m - 1) {
            const int idx = __builtin_ctzll(m);
            if (!is_1c_int_wb(idx)) continue;
            const int bloc = static_cast<int>(q_.entry[idx].uop->dest_preg) & 1;
            if ((bloc == 0 && b0_taken) || (bloc == 1 && b1_taken)) {
              cand2_eff &= ~(1ull << idx);
            }
          }
        }
      }
      int cands[8];
      for (int k = 0; k < 4; k++) {
        uint8_t gm = 0;
        for (int b = 0; b < 8; b++) {
          if ((cand2_eff >> (4 * b + k)) & 1ull) gm |= static_cast<uint8_t>(1u << b);
        }
        cands[k]     = gm ? (4 * __builtin_ctz(gm) + k) : -1;
        cands[4 + k] = gm ? (4 * (31 - __builtin_clz(gm)) + k) : -1;
      }
      for (int j = 0; j < 8; j++) {
        if (cands[j] >= 0 && cands[j] != p0 && cands[j] != p1) {
          p2 = cands[j];
          break;
        }
      }
      if (mode3_1w && p2 < 0) {
        uint64_t rem = cand[2];
        if (p0 >= 0) rem &= ~(1ull << p0);
        if (p1 >= 0) rem &= ~(1ull << p1);
        if (rem) g_int_wbank_stats.isu_p45_wbank_blk++;
      }
    }
    const int picks[3] = {p0, p1, p2};
    for (int p = 0; p < 3; p++) {
      if (picks[p] >= 0) {
        Assert(!(inst_issued_mask_ & (1ull << picks[p])) && "Q4_MOD4 port collision");
        Assert(((q_.slot_cap[picks[p]] >> p) & 1u) && "Q4_MOD4 capability violation");
        sched_result_[sched_result_n_++] = {picks[p], ports_[p].port_idx};
        inst_issued_mask_ |= (1ull << picks[p]);
      }
    }
    return;
  }

  for (int p = 0; p < num_ports_; p++) {
    const bool port_has_br = (ports_[p].capability_mask & OP_MASK_BR) != 0;
    if (port_has_br) {
      int best_br = -1;
      for (int r = 0; r < ready_n_; r++) {
        const int idx = ready_indices_[r];
        if (inst_issued_mask_ & (1ull << idx)) continue;
        const uint64_t op_bit = 1ULL << q_.entry[idx].uop.op;
        if (!(op_bit & OP_MASK_BR)) continue;
        if (!port_uop_allowed(ports_[p].port_idx, q_.entry[idx].uop)) continue;
        if (in.presel_ok && !in.presel_ok(in.cb_ctx, q_.entry[idx].uop, ports_[p].port_idx)) continue;
        if (best_br < 0) {
          best_br = idx;
        } else {
          const auto &a = q_.entry[idx].uop;
          const auto &b = q_.entry[best_br].uop;
          const bool older = (a->rob_flag == b->rob_flag) ? (a->rob_idx < b->rob_idx)
                                                          : (a->rob_idx > b->rob_idx);
          if (older) best_br = idx;
        }
      }
      if (best_br >= 0) {
        sched_result_[sched_result_n_++] = {best_br, ports_[p].port_idx};
        inst_issued_mask_ |= (1ull << best_br);
        continue;
      }
    }

    const bool port_no_pc =
        (ports_[p].port_idx >= IQ_ALU_PORT_BASE &&
         ports_[p].port_idx < IQ_ALU_PORT_BASE + ALU_NUM &&
         !port_has_br);

    for (int r = 0; r < ready_n_; r++) {
      const int idx = ready_indices_[r];
      if (inst_issued_mask_ & (1ull << idx)) continue;
      const uint32_t op_type = q_.entry[idx].uop.op;
      const uint64_t op_bit = (1ULL << op_type);
      if ((ports_[p].capability_mask & op_bit) &&
          !(port_no_pc && q_.entry[idx].uop->src1_is_pc) &&
          port_uop_allowed(ports_[p].port_idx, q_.entry[idx].uop) &&
          (!in.presel_ok || in.presel_ok(in.cb_ctx, q_.entry[idx].uop, ports_[p].port_idx))) {
        sched_result_[sched_result_n_++] = {idx, ports_[p].port_idx};
        inst_issued_mask_ |= (1ull << idx);
        break;
      }
    }
  }
}

void IssueQueue::set_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
  const uint64_t bit = 1ull << idx;
  if (has_src1_) {
    if (ent.uop->src1_en && ent.uop.src1_busy) {
      const uint32_t preg = ent.uop->src1_preg;
      if (preg < TAG_NUM) q_.wake_matrix_src1[preg] |= bit;
    }
  } else {
    Assert(!ent.uop->src1_en && "IQ_STD uop unexpectedly has src1_en");
  }
  if (has_src2_) {
    if (ent.uop->src2_en && ent.uop.src2_busy) {
      const uint32_t preg = ent.uop->src2_preg;
      if (preg < TAG_NUM) q_.wake_matrix_src2[preg] |= bit;
    }
  } else {
    Assert(!ent.uop->src2_en && "IQ_MEM uop unexpectedly has src2_en");
  }
  if (has_src3_) {
    if (ent.uop->src3_en && ent.uop.src3_busy) {
      const uint32_t preg = ent.uop->src3_preg;
      if (preg < TAG_NUM) q_.wake_matrix_src3[preg] |= bit;
    }
  } else {
    Assert(!ent.uop->src3_en && "non-FP IQ uop unexpectedly has src3_en");
  }
}

void IssueQueue::clear_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
  const uint64_t clear_mask = ~(1ull << idx);
  if (has_src1_ && ent.uop->src1_en && ent.uop.src1_busy) {
    const uint32_t preg = ent.uop->src1_preg;
    if (preg < TAG_NUM) q_.wake_matrix_src1[preg] &= clear_mask;
  }
  if (has_src2_ && ent.uop->src2_en && ent.uop.src2_busy) {
    const uint32_t preg = ent.uop->src2_preg;
    if (preg < TAG_NUM) q_.wake_matrix_src2[preg] &= clear_mask;
  }
  if (has_src3_ && ent.uop->src3_en && ent.uop.src3_busy) {
    const uint32_t preg = ent.uop->src3_preg;
    if (preg < TAG_NUM) q_.wake_matrix_src3[preg] &= clear_mask;
  }
}
