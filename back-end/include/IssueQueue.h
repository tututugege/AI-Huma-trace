#pragma once

#include "config.h"
#include "AguPorts.h"
#include "DseCap.h"
#include "IO.h"
#include "util.h"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

// Why a selected grant was refused (0: granted). The order is the index + 1 of PmuBackSignals::iss_ref.
enum GateRefuse : int { GATE_OK = 0, GATE_REF_FU = 1, GATE_REF_WB = 2, GATE_REF_FPWB = 3, GATE_REF_AGU = 4 };

// ==========================================
// 1. configuration
// ==========================================

struct PortBinding {
  int port_idx;             // physical port number (index of out.iss2prf)
  uint64_t capability_mask; // operations the port supports
};

struct IssueQueueConfig {
  int id;                         // IQ id (IQ_INT, IQ_MEM, ...)
  int size;                       // depth
  int dispatch_width;             // max enqueues per cycle (write ports)
  uint64_t supported_ops;         // operations the IQ accepts
  std::vector<PortBinding> ports; // its issue ports
};

struct IqStoredEntry {
  wire<1> valid;
  Uop uop;
  uint8_t spec_t1 = 0;  // 4-bit L1-spec load port mask for uops woken this cycle / eligible to enter RR next cycle
  uint8_t src_byp = 0;  // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu (1-cycle auto-clear, matches RTL)
  bool rf_park = false; // set on grant: true if uop may perform an INT PRF bank read in RR
  uint8_t sub_iq = 0;   // IQ_MEM target sub-queue: 0 = LD0, 1 = LD1, 2 = STA
};

struct IssueQueueIn {
  IqStoredEntry enq_reqs[MAX_IQ_DISPATCH_WIDTH] = {};
  int enq_n = 0;
  uint32_t wake_pregs[WAKE_CH_ALL] = {};
  wire<1> wake_valid[WAKE_CH_ALL] = {};
  wire<1> issue_block = 0;
  wire<1> flush_all = 0;
  wire<1> flush_br = 0;
  wire<ROB_IDX_WIDTH> flush_rob_idx = 0;
  wire<1> flush_rob_flag = 0;
  // Direct function-pointer callbacks (avoid std::function indirect overhead in schedule()/comb_issue()).
  void *cb_ctx = nullptr;
  int (*grant_gate)(void *, const Uop &, int) = nullptr;
  int (*gate_probe)(void *, const Uop &, int) = nullptr;
  bool (*presel_ok)(void *, const Uop &, int) = nullptr;
  void (*on_refuse)(int why, bool lost) = nullptr;
  int ld_budget = LSU_LDU_COUNT;       // max normal loads IQ_MEM may issue this cycle (ReplayQueue credit)
  int ld0_budget = 2;                  // pre-select ReplayQueue credit slice for IQ_LD0 (0..2)
  int ld1_budget = 2;                  // pre-select ReplayQueue credit slice for IQ_LD1 (0..2)
  bool ld_head_bypass = false;         // allow 1 emergency load matching head_incomplete_rob_idx
  uint32_t ld_head_rob_idx = 0;
};

struct IssueQueueOut {
  wire<IQ_READY_NUM_WIDTH> free_slots = 0;
  wire<IQ_LD_READY_NUM_WIDTH> ld0_free_slots = 0;
  wire<IQ_LD_READY_NUM_WIDTH> ld1_free_slots = 0;
  wire<IQ_STA_READY_NUM_WIDTH> sta_free_slots = 0;
  IqStoredEntry issue_grants[ISSUE_WIDTH];
};

// ==========================================
// 2. IssueQueue (logic only, no IO)
// ==========================================
class IssueQueue {
  static_assert(MAX_IQ_SIZE <= 64, "IssueQueue single-word bitmask requires MAX_IQ_SIZE <= 64");

public:
  friend struct IsuDigestAccess;  // lockstep test hook
  IssueQueueIn in;
  IssueQueueOut out;

private:
  int id_ = 0;   // IQ id (IQ_INT, IQ_MEM, ...)
  int size = 0;
  int dispatch_width = 0;
  bool has_src2_ = true;   // IQ_MEM (LOAD / STA) never uses src2
  bool has_src3_ = false;  // only IQ_FP uses src3 (FMA)
  PortBinding ports_[ISSUE_WIDTH] = {};
  int num_ports_ = 0;
public:
  int port_lo = 0, port_hi = 0;   // the queue's physical issue ports are [port_lo, port_hi)
private:

  // Registers: read by comb_issue (the select), updated only by seq: the picks leave, this cycle's wake-ups clear busy
  // bits, the enqueue requests enter, then the flush / branch-clear.
  struct Regs {
    IqStoredEntry entry[MAX_IQ_SIZE] = {};
    uint8_t spec_t1[MAX_IQ_SIZE] = {};  // valid for 1 cycle after L1-spec wakeup until grant or end-of-cycle clear
    uint8_t spec_rr[MAX_IQ_SIZE] = {};  // non-zero while an issued L1-spec uop awaits cancel verdict in RR
    uint8_t src_byp[MAX_IQ_SIZE] = {};  // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu
    uint8_t rf_rr[MAX_IQ_SIZE] = {};    // 0 = none, (phys_port + 1) = parked awaiting RR-stage PRF bank arb verdict
    int count = 0;
    int ld0_count = 0;             // IQ_MEM physical sub-queue IQ_LD0 [0..IQ_LD_SIZE-1] occupancy
    int ld1_count = 0;             // IQ_MEM physical sub-queue IQ_LD1 [IQ_LD_SIZE..2*IQ_LD_SIZE-1] occupancy
    int sta_count = 0;             // IQ_MEM physical sub-queue IQ_STA [2*IQ_LD_SIZE..IQ_MEM_SIZE-1] occupancy
    // Wakeup Matrix: [Physical Register] -> 64-bit mask of waiting IQ slots
    uint64_t wake_matrix_src1[TAG_NUM] = {};
    uint64_t wake_matrix_src2[TAG_NUM] = {};
    uint64_t wake_matrix_src3[TAG_NUM] = {};
  };
  Regs q_;

  // Single-word slot bitmasks (zero heap allocation, O(popcount) iteration)
  uint64_t slot_dirty_ = 0;
  uint64_t d_vmask_ = 0;      // bit i = entry[i].valid
  uint64_t alloc_mask_ = 0;   // valid bits at start of edge (no same-cycle slot reuse)
  uint64_t ready_bits_ = 0;   // valid && is_ready && spec_rr == 0 && rf_rr == 0
  uint64_t spec_t1_mask_ = 0; // slots with non-zero q_.spec_t1[i]
  uint64_t spec_rr_mask_ = 0; // slots with non-zero q_.spec_rr[i]
  uint64_t src_byp_mask_ = 0; // slots with non-zero q_.src_byp[i]
  uint64_t rf_rr_mask_ = 0;   // slots with non-zero q_.rf_rr[i]

  void refresh_ready(int i) {
    const Regs &q = q_;
    const uint64_t bit = 1ull << i;
    if (q.entry[i].valid && is_ready(q.entry[i]) && q.spec_rr[i] == 0 && q.rf_rr[i] == 0) ready_bits_ |= bit;
    else ready_bits_ &= ~bit;
  }
  void mark_slot(int i) {
    slot_dirty_ |= 1ull << i;
  }
  bool slot_need_rf_park(int idx) const {
    if (id_ == IQ_FP) return false;
    const auto &u = q_.entry[idx].uop;
    const uint8_t byp = q_.src_byp[idx];
    const bool s1_rf = u->src1_en && (u->src1_preg != 0) && (u->src1_preg < PRF_NUM) && ((byp & 0x5u) == 0);
    const bool s2_rf = (id_ != IQ_MEM) && u->src2_en && (u->src2_preg != 0) && (u->src2_preg < PRF_NUM) &&
                       ((byp & 0xAu) == 0);
    return s1_rf || s2_rf;
  }

  uint32_t wake_pregs_[WAKE_CH_ALL] = {};
  uint8_t wake_spec_masks_[WAKE_CH_ALL] = {};
  uint8_t wake_exu_byp_[WAKE_CH_ALL] = {};
  int wake_n_ = 0;

public:
  IssueQueue(const IssueQueueConfig &cfg)
      : id_(cfg.id), size(cfg.size), dispatch_width(cfg.dispatch_width),
        has_src2_(cfg.id != IQ_MEM), has_src3_(cfg.id == IQ_FP) {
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
  }

  static constexpr int kSplitLd0Base = 0;
  static constexpr int kSplitLd0Size = IQ_LD_SIZE;
  static constexpr int kSplitLd1Base = IQ_LD_SIZE;
  static constexpr int kSplitLd1Size = IQ_LD_SIZE;
  static constexpr int kSplitStaBase = IQ_LD_BANKS * IQ_LD_SIZE;
  static constexpr int kSplitStaSize = IQ_STA_SIZE;
  static_assert(kSplitStaBase + kSplitStaSize == IQ_MEM_SIZE, "IQ_MEM split sub-queue layout mismatch");

  static constexpr uint64_t kSplitLd0Mask = ((1ull << kSplitLd0Size) - 1ull) << kSplitLd0Base;
  static constexpr uint64_t kSplitLd1Mask = ((1ull << kSplitLd1Size) - 1ull) << kSplitLd1Base;
  static constexpr uint64_t kSplitStaMask = ((1ull << kSplitStaSize) - 1ull) << kSplitStaBase;

  void comb_begin() {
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

  // The registers woken this cycle (the valid channels of the wake-up bus, in channel order); applied at seq.
  void set_wakeup(const uint32_t *pregs, int n, const uint8_t *spec_masks = nullptr, const uint8_t *exu_byp = nullptr) {
    Assert(n <= WAKE_CH_ALL);
    wake_n_ = n;
    if (n <= 0) return;
    std::memcpy(wake_pregs_, pregs, static_cast<size_t>(n) * sizeof(uint32_t));
    if (spec_masks) std::memcpy(wake_spec_masks_, spec_masks, static_cast<size_t>(n));
    else std::memset(wake_spec_masks_, 0, static_cast<size_t>(n));
    if (exu_byp) std::memcpy(wake_exu_byp_, exu_byp, static_cast<size_t>(n));
    else std::memset(wake_exu_byp_, 0, static_cast<size_t>(n));
  }
  void set_cancel(const uint32_t *pregs, int n, uint8_t port_mask = 0, uint32_t rf_cancel_mask = 0) {
    Assert(n <= LSU_LOAD_WB_WIDTH + ALU_NUM);
    cancel_n_ = n;
    if (n > 0) std::memcpy(cancel_pregs_, pregs, static_cast<size_t>(n) * sizeof(uint32_t));
    cancel_port_mask_ = port_mask;
    rf_cancel_mask_ = rf_cancel_mask;
  }

private:
  uint32_t cancel_pregs_[LSU_LOAD_WB_WIDTH + ALU_NUM] = {};
  int cancel_n_ = 0;
  uint8_t cancel_port_mask_ = 0;
  uint32_t rf_cancel_mask_ = 0;
  bool in_cancel(uint32_t preg) const {
    for (int i = 0; i < cancel_n_; i++) if (cancel_pregs_[i] == preg) return true;
    return false;
  }
  bool is_cancelled(const Uop &u) const {
    if (cancel_n_ == 0) return false;
    return (u->src1_en && in_cancel(u->src1_preg)) ||
           (has_src2_ && u->src2_en && in_cancel(u->src2_preg)) ||
           (has_src3_ && u->src3_en && in_cancel(u->src3_preg));
  }
  void apply_cancel(uint64_t must_restore_mask = 0) {
    for (uint64_t m = d_vmask_; m; m &= m - 1) {
      const int idx = __builtin_ctzll(m);
      if (q_.spec_rr[idx] != 0 || q_.rf_rr[idx] != 0) continue;
      auto &ent = q_.entry[idx];
      bool chg = false;
      if (ent.uop->src1_en && !ent.uop.src1_busy && in_cancel(ent.uop->src1_preg)) { ent.uop.src1_busy = true; chg = true; }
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
  void wakeup(const uint32_t *pregs, int n) {
    for (int i = 0; i < n; i++) {
      const uint32_t preg = pregs[i];
      if (preg >= TAG_NUM) continue;
      const uint8_t spec_m = wake_spec_masks_[i];
      const bool exu_b = (wake_exu_byp_[i] != 0) && (preg != 0) && (preg < PRF_NUM);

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
              if (spec_m) { q_.spec_t1[idx] |= spec_m; spec_t1_mask_ |= (1ull << idx); }
              mark_slot(idx);
            }
          } while (mask3);
        }
      }
    }
  }

public:
  void comb_issue() {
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

private:
  void dec_split_count(int idx, bool grant_free) {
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

  // enqueue (returns the number enqueued)
  int enqueue(const IqStoredEntry &inst) {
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
    if (inst.spec_t1) spec_t1_mask_ |= bit;
    if (inst.src_byp) src_byp_mask_ |= bit;
    d_vmask_ |= bit;
    set_dep_bits_for_slot(q_.entry[i], i);
    q_.count++;
    return 1;
  }

  // Flush
  void flush_br() {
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

  void flush_all() {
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

  struct CommittedPick {
    int idx;
    int phys_port;
    bool rf_park;
  };
  int grant_free_prev_ = 0;
  int ld0_grant_free_prev_ = 0;
  int ld1_grant_free_prev_ = 0;
  int sta_grant_free_prev_ = 0;

  // apply the issue selection (remove non-parked picks; park L1-spec and/or RF-bank-read picks in RR for 1-cycle cancel confirmation)
  void commit_issue() {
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
        if (u->src1_en && u->src1_preg < TAG_NUM) Assert((q_.wake_matrix_src1[u->src1_preg] & b) == 0);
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

public:
  // The clock edge: resolve RR-parked spec/RF picks, park/remove this cycle's picks, restore cancelled busy bits,
  // apply wake-ups, enqueue, flush/branch-clear, then refresh ready bits.
  void seq() {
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

private:
  // Fixed scratch buffers (zero heap traffic)
  std::pair<int, int> sched_result_[ISSUE_WIDTH];
  int sched_result_n_ = 0;
  int ready_indices_[MAX_IQ_SIZE];
  int ready_n_ = 0;
  uint64_t inst_issued_mask_ = 0;
  CommittedPick committed_picks_[ISSUE_WIDTH];
  int committed_picks_n_ = 0;
  bool grants_live = true;  // out.issue_grants may hold a payload (conservative until the first comb_issue)

  static bool port_uop_allowed(int phys_port, const Uop &u) {
    if (phys_port > IQ_STD_PORT_BASE && phys_port < IQ_STD_PORT_BASE + LSU_SDU_COUNT && u->is_atomic)
      return false;
    if (phys_port >= IQ_FP_PORT_BASE && phys_port < ISSUE_WIDTH - 1 && u.dest_en && !u->dest_fp)
      return false;
    return true;
  }

  // Statistics (EXP-046): a ready uop that the select did not pick could have been granted on this port.
  bool alt_exists(int phys_port) const {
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

  void schedule() {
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
      if (p1 >= 0 && (p1 == p0 || (p0 >= 0 && q_.entry[p0].uop->src1_en))) p1 = -1;
      Assert(!(p0 >= 0 && p1 >= 0 && p0 == p1) && "IQ_STD dual-ended collision");
      Assert(!(p0 >= 0 && p1 >= 0 && q_.entry[p0].uop->src1_en) && "IQ_STD AMO src1 port violation");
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

  void set_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
    const uint64_t bit = 1ull << idx;
    if (ent.uop->src1_en && ent.uop.src1_busy) {
      const uint32_t preg = ent.uop->src1_preg;
      if (preg < TAG_NUM) q_.wake_matrix_src1[preg] |= bit;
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

  void clear_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
    const uint64_t clear_mask = ~(1ull << idx);
    if (ent.uop->src1_en && ent.uop.src1_busy) {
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

  bool is_ready(const IqStoredEntry &ent) const {
    const auto &op = ent.uop;
    return (!op->src1_en || !op.src1_busy) &&
           (!has_src2_ || !op->src2_en || !op.src2_busy) &&
           (!has_src3_ || !op->src3_en || !op.src3_busy);
  }
};
