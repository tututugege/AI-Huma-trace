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
#include <functional>
#include <vector>

// Why a selected grant was refused (0: granted). The order is the index + 1 of PmuBackSignals::iss_ref.
enum GateRefuse : int { GATE_OK = 0, GATE_REF_FU = 1, GATE_REF_WB = 2, GATE_REF_FPWB = 3, GATE_REF_AGU = 4 };

// operation-type bit masks of the issue ports

// ==========================================
// 1. configuration
// ==========================================
//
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
  std::vector<IqStoredEntry> enq_reqs;
  uint32_t wake_pregs[WAKE_CH_ALL] = {};
  wire<1> wake_valid[WAKE_CH_ALL] = {};
  wire<1> issue_block = 0;
  wire<1> flush_all = 0;
  wire<1> flush_br = 0;
  wire<ROB_IDX_WIDTH> flush_rob_idx = 0;
  wire<1> flush_rob_flag = 0;
  // extra grant condition (completion-cycle reservation of the port, FP write-port reservation): 0 = granted (the reservations
  // are made), otherwise the GateRefuse reason; called only for a grant about to be made
  std::function<int(const Uop &, int)> grant_gate;
  std::function<int(const Uop &, int)> gate_probe;     // the same check without reserving (statistics only)
  // EXP-046: the select skips a ready uop whose completion cycle on the port is already reserved (EXP-035), so the next ready uop
  // gets the port instead of the port idling (the check reads only registered per-port state; grant_gate keeps its own check)
  std::function<bool(const Uop &, int)> presel_ok;
  std::function<void(int why, bool lost)> on_refuse;   // statistics: a selected grant was refused (why: GateRefuse)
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
public:
  friend struct IsuDigestAccess;  // lockstep test hook
  IssueQueueIn in;
  IssueQueueOut out;

private:
  int id_ = 0;   // IQ id (IQ_INT, IQ_MEM, ...)
  int size;
  int dispatch_width;
  std::vector<PortBinding> ports;
  int wake_words_per_row;
public:
  int port_lo = 0, port_hi = 0;   // the queue's physical issue ports are [port_lo, port_hi)
private:

  // Registers: read by comb_issue (the select), updated only by seq: the picks leave, this cycle's wake-ups clear busy
  // bits, the enqueue requests enter, then the flush / branch-clear.
  struct Regs {
    std::vector<IqStoredEntry> entry;
    std::vector<uint8_t> spec_t1;  // valid for 1 cycle after L1-spec wakeup until grant or end-of-cycle clear
    std::vector<uint8_t> spec_rr;  // non-zero while an issued L1-spec uop awaits cancel verdict in RR
    std::vector<uint8_t> src_byp;  // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu
    std::vector<uint8_t> rf_rr;    // 0 = none, (phys_port + 1) = parked awaiting RR-stage PRF bank arb verdict
    int count = 0;
    int ld0_count = 0;             // IQ_MEM physical sub-queue IQ_LD0 [0..IQ_LD_SIZE-1] occupancy
    int ld1_count = 0;             // IQ_MEM physical sub-queue IQ_LD1 [IQ_LD_SIZE..2*IQ_LD_SIZE-1] occupancy
    int sta_count = 0;             // IQ_MEM physical sub-queue IQ_STA [2*IQ_LD_SIZE..IQ_MEM_SIZE-1] occupancy
    // Wakeup Matrix: [Physical Register] -> Bitmask of IQ slots
    std::vector<uint64_t> wake_matrix_src1;
    std::vector<uint64_t> wake_matrix_src2;
    std::vector<uint64_t> wake_matrix_src3;   // F/D: the third source of the fused multiply-add (empty without FP)
  };
  Regs q_;

  // Slots changed at this edge: seq() refreshes only their ready bits.
  bool entry_dirty = false;
  bool entry_all_dirty = false;
  bool has_spec_t1_ = false;
  bool has_spec_rr_ = false;
  bool has_src_byp_ = false;
  bool has_rf_rr_ = false;
  std::vector<uint64_t> slot_dirty;
  std::vector<uint64_t> d_vmask;     // bit i = entry[i].valid, so scans visit only the live slots
  std::vector<uint64_t> alloc_mask_; // CFG_IQ_SAME_CYCLE_REUSE = 0: the valid bits at the start of the edge (the slots an enqueue may take)
  std::vector<uint64_t> ready_bits;  // valid && is_ready(q_.entry[i]) && spec_rr[i] == 0 && rf_rr[i] == 0, refreshed in seq()
  void refresh_ready(int i) {
    const Regs &q = q_;
    const uint64_t bit = 1ull << (i & 63);
    if (q.entry[i].valid && is_ready(q.entry[i]) && q.spec_rr[i] == 0 && q.rf_rr[i] == 0) ready_bits[i >> 6] |= bit;
    else ready_bits[i >> 6] &= ~bit;
  }
  void mark_slot(int i) {
    slot_dirty[i >> 6] |= 1ull << (i & 63);
    entry_dirty = true;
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
  std::vector<uint32_t> wake_pregs_;   // this cycle's wake-ups (the valid channels of the bus), applied at seq
  std::vector<uint8_t> wake_spec_masks_;
  std::vector<uint8_t> wake_exu_byp_;

public:
  IssueQueue(const IssueQueueConfig &cfg)
      : id_(cfg.id), size(cfg.size), dispatch_width(cfg.dispatch_width),
        ports(cfg.ports) {
    if (!ports.empty()) {
      port_lo = port_hi = ports[0].port_idx;
      for (const auto &pb : ports) { port_lo = std::min(port_lo, pb.port_idx); port_hi = std::max(port_hi, pb.port_idx + 1); }
    }
    q_.entry.resize(size);
    q_.spec_t1.assign(size, 0);
    q_.spec_rr.assign(size, 0);
    q_.src_byp.assign(size, 0);
    q_.rf_rr.assign(size, 0);
    slot_dirty.assign((size + 63) / 64, 0);
    ready_bits.assign((size + 63) / 64, 0);
    d_vmask.assign((size + 63) / 64, 0);
    q_.count = 0;
    q_.ld0_count = 0;
    q_.ld1_count = 0;
    q_.sta_count = 0;
    wake_words_per_row = (size + 63) / 64;

    // Initialize segmented wakeup matrices:
    // [preg][word_idx], where each word tracks 64 IQ slots.
    q_.wake_matrix_src1.resize(TAG_NUM * wake_words_per_row, 0);
    q_.wake_matrix_src2.resize(TAG_NUM * wake_words_per_row, 0);
    {
      q_.wake_matrix_src3.resize(TAG_NUM * wake_words_per_row, 0);
    }

    in.enq_reqs.resize(std::max(dispatch_width, MAX_IQ_DISPATCH_WIDTH));
  }

  static constexpr int kSplitLd0Base = 0;
  static constexpr int kSplitLd0Size = IQ_LD_SIZE;
  static constexpr int kSplitLd1Base = IQ_LD_SIZE;
  static constexpr int kSplitLd1Size = IQ_LD_SIZE;
  static constexpr int kSplitStaBase = IQ_LD_BANKS * IQ_LD_SIZE;
  static constexpr int kSplitStaSize = IQ_STA_SIZE;
  static_assert(kSplitStaBase + kSplitStaSize == IQ_MEM_SIZE, "IQ_MEM split sub-queue layout mismatch");

  void comb_begin() {
    const Regs &q = q_;
    if (id_ == IQ_MEM) {
      const int cap_ld = std::min(kSplitLd0Size, g_dse.iq_ld);
      const int cap_sta = std::min(kSplitStaSize, g_dse.iq_sta);
      Assert(q.ld0_count >= 0 && q.ld0_count <= cap_ld && "IQ_LD0 count out of range");
      Assert(q.ld1_count >= 0 && q.ld1_count <= cap_ld && "IQ_LD1 count out of range");
      Assert(q.sta_count >= 0 && q.sta_count <= cap_sta && "IQ_STA count out of range");
      Assert(q.ld0_count + q.ld1_count + q.sta_count == q.count && "IQ_MEM split count mismatch");
      const int eff_ld0 = std::min(cap_ld, q.ld0_count + ld0_grant_free_prev_);
      const int eff_ld1 = std::min(cap_ld, q.ld1_count + ld1_grant_free_prev_);
      const int eff_sta = std::min(cap_sta, q.sta_count + sta_grant_free_prev_);
      out.ld0_free_slots = dse_free(cap_ld, eff_ld0);
      out.ld1_free_slots = dse_free(cap_ld, eff_ld1);
      out.sta_free_slots = dse_free(cap_sta, eff_sta);
      out.free_slots = out.ld0_free_slots + out.ld1_free_slots + out.sta_free_slots;
    } else {
      const int eff_cnt = std::min(size, q.count + grant_free_prev_);
      out.free_slots = dse_free(dse_iq_cap(id_, size), eff_cnt);
      out.ld0_free_slots = 0;
      out.ld1_free_slots = 0;
      out.sta_free_slots = 0;
    }
    // (the wake-up inputs, the enqueue requests and the FU ready masks are written by the Isu phases every cycle before they are read)
    in.issue_block = 0;
    in.flush_all = 0;
    in.flush_br = 0;
    in.flush_rob_idx = 0;
    in.flush_rob_flag = 0;
  }

  // The registers woken this cycle (the valid channels of the wake-up bus, in channel order); applied at seq.
  void set_wakeup(const uint32_t *pregs, int n, const uint8_t *spec_masks = nullptr, const uint8_t *exu_byp = nullptr) {
    wake_pregs_.assign(pregs, pregs + n);
    if (spec_masks) wake_spec_masks_.assign(spec_masks, spec_masks + n);
    else wake_spec_masks_.assign(n, 0);
    if (exu_byp) wake_exu_byp_.assign(exu_byp, exu_byp + n);
    else wake_exu_byp_.assign(n, 0);
  }
  void set_cancel(const uint32_t *pregs, int n, uint8_t port_mask = 0, uint32_t rf_cancel_mask = 0) {
    cancel_pregs_.assign(pregs, pregs + n);
    cancel_port_mask_ = port_mask;
    rf_cancel_mask_ = rf_cancel_mask;
  }

private:
  std::vector<uint32_t> cancel_pregs_;
  uint8_t cancel_port_mask_ = 0;
  uint32_t rf_cancel_mask_ = 0;
  bool in_cancel(uint32_t preg) const {
    for (uint32_t p : cancel_pregs_) if (p == preg) return true;
    return false;
  }
  bool is_cancelled(const Uop &u) const {
    if (cancel_pregs_.empty()) return false;
    return (u->src1_en && in_cancel(u->src1_preg)) ||
           (u->src2_en && in_cancel(u->src2_preg)) ||
           (u->src3_en && in_cancel(u->src3_preg));
  }
  void apply_cancel(const std::vector<uint64_t> *must_restore = nullptr) {
    for (size_t w = 0; w < d_vmask.size(); w++)
      for (uint64_t m = d_vmask[w]; m; m &= m - 1) {
        const int idx = int(w * 64) + __builtin_ctzll(m);
        if (q_.spec_rr[idx] != 0 || q_.rf_rr[idx] != 0) continue;
        auto &ent = q_.entry[idx];
        bool chg = false;
        if (ent.uop->src1_en && !ent.uop.src1_busy && in_cancel(ent.uop->src1_preg)) { ent.uop.src1_busy = true; chg = true; }
        if (ent.uop->src2_en && !ent.uop.src2_busy && in_cancel(ent.uop->src2_preg)) { ent.uop.src2_busy = true; chg = true; }
        if (ent.uop->src3_en && !ent.uop.src3_busy && in_cancel(ent.uop->src3_preg)) { ent.uop.src3_busy = true; chg = true; }
        if (must_restore && ((*must_restore)[w] & (1ull << (idx & 63)))) {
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
      uint32_t preg = pregs[i];
      if (preg >= TAG_NUM) {
        continue;
      }
      const uint8_t spec_m = (i < int(wake_spec_masks_.size())) ? wake_spec_masks_[i] : 0;
      const bool exu_b = (i < int(wake_exu_byp_.size())) && (wake_exu_byp_[i] != 0) && (preg != 0) && (preg < PRF_NUM);
      size_t row_base = matrix_row_base(preg);

      for (int w = 0; w < wake_words_per_row; w++) {
        uint64_t mask1 = q_.wake_matrix_src1[row_base + w];
        while (mask1) {
          int bit = __builtin_ctzll(mask1);
          int idx = (w << 6) + bit;
          if (idx < size && q_.entry[idx].valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
              q_.entry[idx].uop->src1_en && q_.entry[idx].uop.src1_busy && q_.entry[idx].uop->src1_preg == preg) {
            q_.entry[idx].uop.src1_busy = false;
            if (spec_m) { q_.spec_t1[idx] |= spec_m; has_spec_t1_ = true; q_.src_byp[idx] |= 4u; has_src_byp_ = true; }
            if (exu_b) { q_.src_byp[idx] |= 1u; has_src_byp_ = true; }
            mark_slot(idx);
          }
          mask1 &= (mask1 - 1);
        }
        q_.wake_matrix_src1[row_base + w] = 0;

        uint64_t mask2 = q_.wake_matrix_src2[row_base + w];
        while (mask2) {
          int bit = __builtin_ctzll(mask2);
          int idx = (w << 6) + bit;
          if (idx < size && q_.entry[idx].valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
              q_.entry[idx].uop->src2_en && q_.entry[idx].uop.src2_busy && q_.entry[idx].uop->src2_preg == preg) {
            q_.entry[idx].uop.src2_busy = false;
            if (spec_m) { q_.spec_t1[idx] |= spec_m; has_spec_t1_ = true; q_.src_byp[idx] |= 8u; has_src_byp_ = true; }
            if (exu_b) { q_.src_byp[idx] |= 2u; has_src_byp_ = true; }
            mark_slot(idx);
          }
          mask2 &= (mask2 - 1);
        }
        q_.wake_matrix_src2[row_base + w] = 0;

        {
          uint64_t mask3 = q_.wake_matrix_src3[row_base + w];
          while (mask3) {
            int bit = __builtin_ctzll(mask3);
            int idx = (w << 6) + bit;
            if (idx < size && q_.entry[idx].valid && q_.spec_rr[idx] == 0 && q_.rf_rr[idx] == 0 &&
                q_.entry[idx].uop->src3_en && q_.entry[idx].uop.src3_busy && q_.entry[idx].uop->src3_preg == preg) {
              q_.entry[idx].uop.src3_busy = false;
              if (spec_m) { q_.spec_t1[idx] |= spec_m; has_spec_t1_ = true; }
              mark_slot(idx);
            }
            mask3 &= (mask3 - 1);
          }
          q_.wake_matrix_src3[row_base + w] = 0;
        }
      }
    }
  }

public:
  void comb_issue() {
    const Regs &q = q_;
    // Grants are all-zero unless the previous call filled one, and most cycles have nothing ready.
    if (grants_live) {   // only the valid bits: a payload is read only under its valid bit, and only the queue's own ports
      for (int p = port_lo; p < port_hi; p++) out.issue_grants[p].valid = false;
      grants_live = false;
    }
    bool any_ready = false;
    for (uint64_t w : ready_bits) any_ready |= (w != 0);
    if (!any_ready) return;
    const std::vector<std::pair<int, int>> &scheduled_pairs = schedule();

    for (const auto &pair : scheduled_pairs) {
      int entry_idx = pair.first;
      int phys_port = pair.second;
      if (in.issue_block || is_cancelled(q.entry[entry_idx].uop)) continue;
      const int why = in.grant_gate ? in.grant_gate(q.entry[entry_idx].uop, phys_port) : 0;
      if (!why) {
        const bool rf_park = slot_need_rf_park(entry_idx);
        out.issue_grants[phys_port].valid = true;
        out.issue_grants[phys_port].uop = q.entry[entry_idx].uop;
        out.issue_grants[phys_port].spec_t1 = q.spec_t1[entry_idx];
        out.issue_grants[phys_port].src_byp = q.src_byp[entry_idx];
        out.issue_grants[phys_port].rf_park = rf_park;
        grants_live = true;
        committed_picks_.push_back({entry_idx, phys_port, rf_park});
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
      const int cap_ld = std::min(kSplitLd0Size, g_dse.iq_ld);
      const int cap_sta = std::min(kSplitStaSize, g_dse.iq_sta);
      int lo = 0, hi = 0;
      if (inst.sub_iq == 0) {
        Assert(inst.uop.op == UOP_LOAD && "non-LOAD routed to IQ_LD0");
        lo = kSplitLd0Base;
        hi = kSplitLd0Base + cap_ld;
        if (q_.ld0_count >= cap_ld) return 0;
      } else if (inst.sub_iq == 1) {
        Assert(inst.uop.op == UOP_LOAD && "non-LOAD routed to IQ_LD1");
        lo = kSplitLd1Base;
        hi = kSplitLd1Base + cap_ld;
        if (q_.ld1_count >= cap_ld) return 0;
      } else {
        Assert(inst.sub_iq == 2 && inst.uop.op == UOP_STA && "non-STA routed to IQ_STA");
        lo = kSplitStaBase;
        hi = kSplitStaBase + cap_sta;
        if (q_.sta_count >= cap_sta) return 0;
      }
      for (int i = lo; i < hi; i++) {
        const size_t w = static_cast<size_t>(i >> 6);
        const uint64_t bit = 1ull << (i & 63);
        if ((alloc_mask_[w] | d_vmask[w]) & bit) continue;
#ifndef IQ_NEG_CONTROL
        mark_slot(i);
#endif
        q_.entry[i] = inst;
        q_.entry[i].valid = true;
        q_.spec_t1[i] = inst.spec_t1;
        q_.spec_rr[i] = 0;
        q_.src_byp[i] = inst.src_byp;
        q_.rf_rr[i] = 0;
        if (inst.spec_t1) has_spec_t1_ = true;
        if (inst.src_byp) has_src_byp_ = true;
        d_vmask[w] |= bit;
        set_dep_bits_for_slot(q_.entry[i], i);
        q_.count++;
        if (inst.sub_iq == 0) q_.ld0_count++;
        else if (inst.sub_iq == 1) q_.ld1_count++;
        else q_.sta_count++;
        return 1;
      }
      return 0;
    }
    const int cap = dse_iq_cap(id_, size);
    if (q_.count >= cap)
      return 0;
    for (size_t w = 0; w < d_vmask.size(); w++) {   // lowest free slot (does not reuse slots freed this cycle)
      const uint64_t freebits = ~(alloc_mask_[w] | d_vmask[w]);
      if (!freebits) continue;
      const int i = int(w * 64) + __builtin_ctzll(freebits);
      if (i >= cap) break;
#ifndef IQ_NEG_CONTROL
      mark_slot(i);
#endif
      q_.entry[i] = inst;
      q_.entry[i].valid = true;
      q_.spec_t1[i] = inst.spec_t1;
      q_.spec_rr[i] = 0;
      q_.src_byp[i] = inst.src_byp;
      q_.rf_rr[i] = 0;
      if (inst.spec_t1) has_spec_t1_ = true;
      if (inst.src_byp) has_src_byp_ = true;
      d_vmask[w] |= 1ull << (i & 63);
      set_dep_bits_for_slot(q_.entry[i], i);

      q_.count++;
      return 1;
    }
    return 0;
  }

  // Flush
  void flush_br() {
    for (size_t w = 0; w < d_vmask.size(); w++)
      for (uint64_t m = d_vmask[w]; m; m &= m - 1) {
        const int i = int(w * 64) + __builtin_ctzll(m);
        if (!is_younger_rob(q_.entry[i].uop->rob_idx, q_.entry[i].uop->rob_flag, in.flush_rob_idx, in.flush_rob_flag)) continue;
        clear_dep_bits_for_slot(q_.entry[i], i);
        q_.entry[i].valid = false;
        q_.spec_t1[i] = 0;
        q_.spec_rr[i] = 0;
        q_.src_byp[i] = 0;
        q_.rf_rr[i] = 0;
        d_vmask[w] &= ~(1ull << (i & 63));
        mark_slot(i);
        q_.count--;
        dec_split_count(i, false);
      }
  }

  void flush_all() {
    for (auto &e : q_.entry)
      e.valid = false;
    std::fill(q_.spec_t1.begin(), q_.spec_t1.end(), 0);
    std::fill(q_.spec_rr.begin(), q_.spec_rr.end(), 0);
    std::fill(q_.src_byp.begin(), q_.src_byp.end(), 0);
    std::fill(q_.rf_rr.begin(), q_.rf_rr.end(), 0);
    has_spec_t1_ = false;
    has_spec_rr_ = false;
    has_src_byp_ = false;
    has_rf_rr_ = false;
    std::fill(d_vmask.begin(), d_vmask.end(), 0);
    entry_dirty = true;
    entry_all_dirty = true;
    q_.count = 0;
    q_.ld0_count = 0;
    q_.ld1_count = 0;
    q_.sta_count = 0;
    
    // Clear Wakeup Matrices
    std::fill(q_.wake_matrix_src1.begin(), q_.wake_matrix_src1.end(), 0);
    std::fill(q_.wake_matrix_src2.begin(), q_.wake_matrix_src2.end(), 0);
    std::fill(q_.wake_matrix_src3.begin(), q_.wake_matrix_src3.end(), 0);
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
  void commit_issue(const std::vector<CommittedPick> &picks) {
    grant_free_prev_ = 0;
    ld0_grant_free_prev_ = 0;
    ld1_grant_free_prev_ = 0;
    sta_grant_free_prev_ = 0;
    for (const auto &pk : picks) {
      const int idx = pk.idx;
      if (!q_.entry[idx].valid) continue;
      clear_dep_bits_for_slot(q_.entry[idx], idx);
      const bool park_spec = (q_.spec_t1[idx] != 0);
      if (park_spec || pk.rf_park) {
        if (park_spec) {
          q_.spec_rr[idx] = q_.spec_t1[idx];
          q_.spec_t1[idx] = 0;
          has_spec_rr_ = true;
        }
        if (pk.rf_park) {
          q_.rf_rr[idx] = static_cast<uint8_t>(pk.phys_port + 1);
          has_rf_rr_ = true;
        }
        mark_slot(idx);
      } else {
        q_.entry[idx].valid = false;
        d_vmask[idx >> 6] &= ~(1ull << (idx & 63));
        mark_slot(idx);
        q_.count--;
        grant_free_prev_++;
        dec_split_count(idx, true);
      }
    }
  }

public:
  // The clock edge: resolve RR-parked spec/RF picks, park/remove this cycle's picks, restore cancelled busy bits,
  // apply wake-ups, enqueue, flush/branch-clear, then refresh ready bits.
  void seq() {
    alloc_mask_ = d_vmask;
    std::vector<uint64_t> restored_rr_mask;
    bool has_restored_rr = false;
    if (has_spec_rr_ || has_rf_rr_) {
      restored_rr_mask.assign(d_vmask.size(), 0);
      for (size_t w = 0; w < d_vmask.size(); w++)
        for (uint64_t m = d_vmask[w]; m; m &= m - 1) {
          const int idx = int(w * 64) + __builtin_ctzll(m);
          const uint8_t sm = q_.spec_rr[idx];
          const uint8_t rp = q_.rf_rr[idx];
          if (sm == 0 && rp == 0) continue;
          const bool lsu_cn = (sm & cancel_port_mask_) != 0;
          const bool rf_cn = (rp != 0) && ((rf_cancel_mask_ & (1u << (rp - 1))) != 0);
          if (!lsu_cn && !rf_cn) {
            q_.entry[idx].valid = false;
            q_.spec_rr[idx] = 0;
            q_.rf_rr[idx] = 0;
            d_vmask[w] &= ~(1ull << (idx & 63));
            mark_slot(idx);
            q_.count--;
            dec_split_count(idx, false);
          } else {
            q_.spec_rr[idx] = 0;
            q_.rf_rr[idx] = 0;
            if (lsu_cn) {
              restored_rr_mask[w] |= (1ull << (idx & 63));
              has_restored_rr = true;
            }
            mark_slot(idx);
          }
        }
      has_spec_rr_ = false;
      has_rf_rr_ = false;
    }
    commit_issue(committed_picks_);
    committed_picks_.clear();
    if (has_spec_t1_) {
      std::fill(q_.spec_t1.begin(), q_.spec_t1.end(), 0);
      has_spec_t1_ = false;
    }
    if (has_src_byp_) {
      std::fill(q_.src_byp.begin(), q_.src_byp.end(), 0);
      has_src_byp_ = false;
    }
    if (!cancel_pregs_.empty()) apply_cancel(has_restored_rr ? &restored_rr_mask : nullptr);
    else Assert(!has_restored_rr && "restored spec_rr without cancel_pregs");
    if (!wake_pregs_.empty()) wakeup(wake_pregs_.data(), int(wake_pregs_.size()));
    for (const auto &req : in.enq_reqs) {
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
    if (entry_dirty) {
      if (entry_all_dirty) {
        for (int i = 0; i < size; i++) refresh_ready(i);
        entry_all_dirty = false;
      } else {
        for (size_t k = 0; k < slot_dirty.size(); ++k)
          for (uint64_t m = slot_dirty[k]; m; m &= m - 1) refresh_ready(int(k * 64 + __builtin_ctzll(m)));
      }
      std::fill(slot_dirty.begin(), slot_dirty.end(), 0);
      entry_dirty = false;
    }
  }

private:
  // Scratch buffers reused every cycle (no per-cycle heap traffic).
  std::vector<std::pair<int, int>> sched_result;
  std::vector<int> ready_indices;
  std::vector<uint8_t> inst_issued;
  std::vector<CommittedPick> committed_picks_;
  bool grants_live = true;  // out.issue_grants may hold a payload (conservative until the first comb_issue)

  static bool port_uop_allowed(int phys_port, const Uop &u) {
    // Only STD0 handles AMOs (cutting INT src1 read port from STD1); only the last FP port writes INT PRF.
    if (phys_port > IQ_STD_PORT_BASE && phys_port < IQ_STD_PORT_BASE + LSU_SDU_COUNT && u->is_atomic)
      return false;
    if (phys_port >= IQ_FP_PORT_BASE && phys_port < ISSUE_WIDTH - 1 && u.dest_en && !u->dest_fp)
      return false;
    return true;
  }

  // Statistics (EXP-046): a ready uop that the select did not pick could have been granted on this port.
  bool alt_exists(int phys_port) const {
    int local = -1;
    for (size_t k = 0; k < ports.size(); k++) if (ports[k].port_idx == phys_port) local = static_cast<int>(k);
    if (local < 0) return false;
    for (int idx : ready_indices) {
      if (inst_issued[idx]) continue;
      const uint64_t bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
      if (!(ports[local].capability_mask & bit)) continue;
      if (!port_uop_allowed(phys_port, q_.entry[idx].uop)) continue;
      if (!in.gate_probe || in.gate_probe(q_.entry[idx].uop, phys_port) == 0) return true;
    }
    return false;
  }

  const std::vector<std::pair<int, int>> &schedule() {
    std::vector<std::pair<int, int>> &result = sched_result;
    result.clear();
    int num_ports = ports.size();

    // 1. Gather all ready instructions
    ready_indices.clear();
    for (size_t w = 0; w < ready_bits.size(); w++)
      for (uint64_t m = ready_bits[w]; m; m &= m - 1) {
        const int idx = int(w * 64) + __builtin_ctzll(m);
        ready_indices.push_back(idx);
      }

    // 2. Port-centric scheduling: ready_indices is already sorted by slot index (lowest first).
    inst_issued.assign(size, 0);
    if (id_ == IQ_MEM) {
      // Physical split: IQ_LD0(20) [0..19] + IQ_LD1(20) [20..39] + IQ_STA(24) [40..63].
      // Each sub-IQ runs 100% parallel O = oldest, L = first_low, H = first_high, p1 = (O == L) ? H : L (0% collision for >=2 ready).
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
      auto pick_2p = [&](int lo, int hi, UopType kind, int &p0, int &p1) {
        int o = -1, l = -1, h = -1;
        for (int idx : ready_indices) {
          if (idx < lo || idx >= hi) continue;
          Assert(q_.entry[idx].uop.op == kind && "unexpected uop kind in split IQ_MEM sub-queue");
          if (l < 0) l = idx;
          h = idx;
          if (o < 0 || is_older_slot(idx, o)) o = idx;
        }
        p0 = o;
        p1 = (o >= 0 && o == l) ? ((h >= 0 && h != o) ? h : -1) : l;
        Assert(!(p0 >= 0 && p1 >= 0 && p0 == p1) && "split IQ_MEM p0/p1 collision");
      };
      int ld0_a = -1, ld0_b = -1, ld1_a = -1, ld1_b = -1, sta0 = -1, sta1 = -1;
      pick_2p(kSplitLd0Base, kSplitLd0Base + kSplitLd0Size, UOP_LOAD, ld0_a, ld0_b);
      pick_2p(kSplitLd1Base, kSplitLd1Base + kSplitLd1Size, UOP_LOAD, ld1_a, ld1_b);
      pick_2p(kSplitStaBase, kSplitStaBase + kSplitStaSize, UOP_STA, sta0, sta1);

      uint32_t agu_used = 0;
      int ld_issued_n = 0;
      auto emit_agu = [&](int idx, int ap) -> bool {
        if (idx < 0) return false;
        Assert(ap >= 0 && ap < LSU_AGU_COUNT && "AGU port out of range");
        Assert(!(agu_used & (1u << ap)) && "AGU physical port collision");
        Assert(!inst_issued[idx] && "duplicate IQ_MEM slot issue");
        const int phys = IQ_AGU_PORT_BASE + ap;
        if (in.presel_ok && !in.presel_ok(q_.entry[idx].uop, phys)) return false;
        result.push_back({idx, phys});
        inst_issued[idx] = 1;
        agu_used |= 1u << ap;
        return true;
      };

      // ReplayQueue admission control: purely pre-select per-bank budgets (ld0_budget + ld1_budget == ld_budget),
      // ZERO cross-bank combinational serial dependency!
      // Direct fixed port wiring: LD0 -> AGU 0 (LD-only) & AGU 2 (shared); LD1 -> AGU 1 (LD-only) & AGU 3 (shared).
      Assert(in.ld0_budget + in.ld1_budget == in.ld_budget && "ld0_budget + ld1_budget != ld_budget");
      if (in.ld_budget > 0) {
        if (in.ld0_budget >= 1 && emit_agu(ld0_a, agu::ld_port(0))) ld_issued_n++;
        if (in.ld1_budget >= 1 && emit_agu(ld1_a, agu::ld_port(1))) ld_issued_n++;
        if (in.ld0_budget >= 2 && emit_agu(ld0_b, agu::ld_port(2))) ld_issued_n++;
        if (in.ld1_budget >= 2 && emit_agu(ld1_b, agu::ld_port(3))) ld_issued_n++;
        Assert(ld_issued_n <= in.ld_budget && "IQ_MEM load budget exceeded");
      } else if (in.ld_head_bypass) {
        // Emergency bypass when ReplayQueue has 1 reserved slot left: each bank checks its own 20 entries locally
        // and issues directly on its own dedicated LD-only AGU (LD0 -> AGU 0, LD1 -> AGU 1; zero cross-bank payload mux).
        int bp0 = -1, bp1 = -1;
        for (int idx : ready_indices) {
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

      // IQ_STA -> AGU 4 (STA-only) for sta0, and free shared AGU (AGU 3 preferred, else AGU 2) for sta1.
      emit_agu(sta0, agu::st_port(0));
      if (sta1 >= 0) {
        const int sh3 = agu::st_port(1);  // AGU 3 (shared with LD1.p1)
        const int sh2 = agu::st_port(2);  // AGU 2 (shared with LD0.p1)
        if (!(agu_used & (1u << sh3))) emit_agu(sta1, sh3);
        else if (!(agu_used & (1u << sh2))) emit_agu(sta1, sh2);
      }
      return result;
    }

    if (id_ == IQ_STD) {
      // IQ_STD(24): pure parallel dual-ended select (p0 = low->high, p1 = high->low, 1-gate collision/AMO-src1 kill).
      // Preserves PORT_NO_AMO on STD1 (via port_uop_allowed) and 19R PRF budget (STD0 AMO src1 borrows STD1's INT read port).
      int p0 = -1, p1 = -1;
      if (num_ports >= 1) {
        for (int idx : ready_indices) {
          const uint64_t op_bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
          if (!(ports[0].capability_mask & op_bit)) continue;
          if (!port_uop_allowed(ports[0].port_idx, q_.entry[idx].uop)) continue;
          if (in.presel_ok && !in.presel_ok(q_.entry[idx].uop, ports[0].port_idx)) continue;
          p0 = idx;
          break;
        }
      }
      if (num_ports >= 2) {
        for (auto it = ready_indices.rbegin(); it != ready_indices.rend(); ++it) {
          const int idx = *it;
          const uint64_t op_bit = 1ULL << static_cast<uint32_t>(q_.entry[idx].uop.op);
          if (!(ports[1].capability_mask & op_bit)) continue;
          if (!port_uop_allowed(ports[1].port_idx, q_.entry[idx].uop)) continue;
          if (in.presel_ok && !in.presel_ok(q_.entry[idx].uop, ports[1].port_idx)) continue;
          p1 = idx;
          break;
        }
      }
      if (p1 >= 0 && (p1 == p0 || (p0 >= 0 && q_.entry[p0].uop->src1_en))) p1 = -1;
      Assert(!(p0 >= 0 && p1 >= 0 && p0 == p1) && "IQ_STD dual-ended collision");
      Assert(!(p0 >= 0 && p1 >= 0 && q_.entry[p0].uop->src1_en) && "IQ_STD AMO src1 port violation");
      if (p0 >= 0) {
        result.push_back({p0, ports[0].port_idx});
        inst_issued[p0] = 1;
      }
      if (p1 >= 0) {
        result.push_back({p1, ports[1].port_idx});
        inst_issued[p1] = 1;
      }
      return result;
    }

    for (int p = 0; p < num_ports; p++) {
      const bool port_has_br = (ports[p].capability_mask & OP_MASK_BR) != 0;
      if (port_has_br) {
        // BR-capable INT ports (Port 4/5): oldest ready branch/jump first (matches 32-entry age matrix), fallback to lowest-slot ALU.
        int best_br = -1;
        for (int idx : ready_indices) {
          if (inst_issued[idx]) continue;
          const uint64_t op_bit = 1ULL << q_.entry[idx].uop.op;
          if (!(op_bit & OP_MASK_BR)) continue;
          if (!port_uop_allowed(ports[p].port_idx, q_.entry[idx].uop)) continue;
          if (in.presel_ok && !in.presel_ok(q_.entry[idx].uop, ports[p].port_idx)) continue;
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
          result.push_back({best_br, ports[p].port_idx});
          inst_issued[best_br] = 1;
          continue;
        }
      }

      const bool port_no_pc =
          (ports[p].port_idx >= IQ_ALU_PORT_BASE &&
           ports[p].port_idx < IQ_ALU_PORT_BASE + ALU_NUM &&
           !port_has_br);

      for (int idx : ready_indices) {
        if (inst_issued[idx]) {
          continue;
        }

        uint32_t op_type = q_.entry[idx].uop.op;
        uint64_t op_bit = (1ULL << op_type);

        if ((ports[p].capability_mask & op_bit) &&
            !(port_no_pc && q_.entry[idx].uop->src1_is_pc) &&
            port_uop_allowed(ports[p].port_idx, q_.entry[idx].uop) &&
            (!in.presel_ok || in.presel_ok(q_.entry[idx].uop, ports[p].port_idx))) {
          result.push_back({idx, ports[p].port_idx});
          inst_issued[idx] = 1;
          break; // Move to the next port
        }
      }
    }

    return result;
  }
  size_t matrix_row_base(uint32_t preg) const {
    return static_cast<size_t>(preg) * static_cast<size_t>(wake_words_per_row);
  }

  uint64_t slot_bit(int idx) const {
    return 1ULL << (idx & 63);
  }

  int slot_word(int idx) const {
    return idx >> 6;
  }

  void set_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
    int word = slot_word(idx);
    uint64_t bit = slot_bit(idx);

    if (ent.uop->src1_en && ent.uop.src1_busy) {
      uint32_t preg = ent.uop->src1_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src1[matrix_row_base(preg) + word] |= bit;
      }
    }
    if (ent.uop->src2_en && ent.uop.src2_busy) {
      uint32_t preg = ent.uop->src2_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src2[matrix_row_base(preg) + word] |= bit;
      }
    }
    if (ent.uop->src3_en && ent.uop.src3_busy) {
      uint32_t preg = ent.uop->src3_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src3[matrix_row_base(preg) + word] |= bit;
      }
    }
  }

  void clear_dep_bits_for_slot(const IqStoredEntry &ent, int idx) {
    int word = slot_word(idx);
    uint64_t bit = slot_bit(idx);
    uint64_t clear_mask = ~bit;

    if (ent.uop->src1_en) {
      uint32_t preg = ent.uop->src1_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src1[matrix_row_base(preg) + word] &= clear_mask;
      }
    }
    if (ent.uop->src2_en) {
      uint32_t preg = ent.uop->src2_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src2[matrix_row_base(preg) + word] &= clear_mask;
      }
    }
    if (ent.uop->src3_en) {
      uint32_t preg = ent.uop->src3_preg;
      if (preg < TAG_NUM) {
        q_.wake_matrix_src3[matrix_row_base(preg) + word] &= clear_mask;
      }
    }
  }

  bool is_ready(const IqStoredEntry &ent) {
    const auto &op = ent.uop;
    bool ops_ok =
        (!op->src1_en || !op.src1_busy) && (!op->src2_en || !op.src2_busy) && (!op->src3_en || !op.src3_busy);
    return ops_ok ;
  }
};
