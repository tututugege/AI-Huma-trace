#pragma once

#include "config.h"
#include "AguPorts.h"
#include "DseCap.h"
#include "IO.h"
#include "util.h"
#include <cstdint>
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
  uint8_t src_byp = 0;  // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu, bit4: s3_lsu (1-cycle auto-clear, matches RTL)
  bool rf_park = false; // set on grant: true if uop may perform an INT or FP PRF bank read in RR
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
  bool exu_bank_busy_t1[2] = {false, false}; // INT_WB_IQ_MODE=3: local bank 0/1 already occupied by completing MUL/DIV at t+2
};

struct IssueQueueOut {
  wire<IQ_READY_NUM_WIDTH> free_slots = 0;
  wire<IQ_LD_READY_NUM_WIDTH> ld0_free_slots = 0;
  wire<IQ_LD_READY_NUM_WIDTH> ld1_free_slots = 0;
  wire<IQ_STA_READY_NUM_WIDTH> sta_free_slots = 0;
  IqStoredEntry issue_grants[ISSUE_WIDTH];
};

// ==========================================
// 2. IssueQueue (logic only, no IO; implementation in back-end/IssueQueue.cpp)
// ==========================================
class IssueQueue {
  static_assert(MAX_IQ_SIZE <= 64, "IssueQueue single-word bitmask requires MAX_IQ_SIZE <= 64");

public:
  friend struct IsuDigestAccess;  // lockstep test hook
  IssueQueueIn in;
  IssueQueueOut out;
  int port_lo = 0, port_hi = 0;   // the queue's physical issue ports are [port_lo, port_hi)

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

  explicit IssueQueue(const IssueQueueConfig &cfg);

  void comb_begin();
  void set_wakeup(const uint32_t *pregs, int n, const uint8_t *spec_masks = nullptr, const uint8_t *exu_byp = nullptr);
  void set_cancel(const uint32_t *pregs, int n, uint8_t port_mask = 0, uint32_t rf_cancel_mask = 0);
  void comb_issue();
  void seq();

private:
  int id_ = 0;
  int size = 0;
  int dispatch_width = 0;
  bool has_src1_ = true;   // IQ_STD (store data) never uses src1
  bool has_src2_ = true;   // IQ_MEM (LOAD / STA) never uses src2
  bool has_src3_ = false;  // only IQ_FP uses src3 (FMA)
  PortBinding ports_[ISSUE_WIDTH] = {};
  int num_ports_ = 0;

  // Registers: read by comb_issue (the select), updated only by seq.
  struct Regs {
    IqStoredEntry entry[MAX_IQ_SIZE] = {};
    uint8_t spec_t1[MAX_IQ_SIZE] = {};  // valid for 1 cycle after L1-spec wakeup until grant or end-of-cycle clear
    uint8_t spec_rr[MAX_IQ_SIZE] = {};  // non-zero while an issued L1-spec uop awaits cancel verdict in RR
    uint8_t src_byp[MAX_IQ_SIZE] = {};  // bit0: s1_exu, bit1: s2_exu, bit2: s1_lsu, bit3: s2_lsu, bit4: s3_lsu
    uint8_t rf_rr[MAX_IQ_SIZE] = {};    // 0 = none, (phys_port + 1) = parked awaiting RR-stage PRF bank arb verdict
    uint8_t slot_cap[MAX_IQ_SIZE] = {}; // 3-bit legal local-port capability mask (Q4_MOD4 parallel 3-port IQs)
    int count = 0;
    int ld0_count = 0;
    int ld1_count = 0;
    int sta_count = 0;
    uint64_t wake_matrix_src1[TAG_NUM] = {};
    uint64_t wake_matrix_src2[TAG_NUM] = {};
    uint64_t wake_matrix_src3[TAG_NUM] = {};
  };
  Regs q_;

  // Stateless Q4_MOD4 mod-4 interleaved dual-ended parallel 3-port select (IQ_INT, IQ_INT1, IQ_FP)
  bool q4_mod4_en_ = false;

  // Single-word slot bitmasks (zero heap allocation, O(popcount) iteration)
  uint64_t slot_dirty_ = 0;
  uint64_t d_vmask_ = 0;
  uint64_t alloc_mask_ = 0;
  uint64_t ready_bits_ = 0;
  uint64_t spec_t1_mask_ = 0;
  uint64_t spec_rr_mask_ = 0;
  uint64_t src_byp_mask_ = 0;
  uint64_t rf_rr_mask_ = 0;

  static constexpr int kMaxWakeCh = WAKE_CH_ALL + ALU_NUM;
  uint32_t wake_pregs_[kMaxWakeCh] = {};
  uint8_t wake_spec_masks_[kMaxWakeCh] = {};
  uint8_t wake_exu_byp_[kMaxWakeCh] = {};
  int wake_n_ = 0;

  uint32_t cancel_pregs_[LSU_LOAD_WB_WIDTH + ALU_NUM] = {};
  int cancel_n_ = 0;
  uint8_t cancel_port_mask_ = 0;
  uint32_t rf_cancel_mask_ = 0;

  struct CommittedPick {
    int idx;
    int phys_port;
    bool rf_park;
  };
  int grant_free_prev_ = 0;
  int ld0_grant_free_prev_ = 0;
  int ld1_grant_free_prev_ = 0;
  int sta_grant_free_prev_ = 0;

  // Fixed scratch buffers (zero heap traffic)
  std::pair<int, int> sched_result_[ISSUE_WIDTH];
  int sched_result_n_ = 0;
  int ready_indices_[MAX_IQ_SIZE];
  int ready_n_ = 0;
  uint64_t inst_issued_mask_ = 0;
  CommittedPick committed_picks_[ISSUE_WIDTH];
  int committed_picks_n_ = 0;
  bool grants_live = true;

  void refresh_ready(int i) {
    const Regs &q = q_;
    const uint64_t bit = 1ull << i;
    if (q.entry[i].valid && is_ready(q.entry[i]) && q.spec_rr[i] == 0 && q.rf_rr[i] == 0) ready_bits_ |= bit;
    else ready_bits_ &= ~bit;
  }
  void mark_slot(int i) { slot_dirty_ |= 1ull << i; }
  bool is_ready(const IqStoredEntry &ent) const {
    const auto &op = ent.uop;
    return (!has_src1_ || !op->src1_en || !op.src1_busy) &&
           (!has_src2_ || !op->src2_en || !op.src2_busy) &&
           (!has_src3_ || !op->src3_en || !op.src3_busy);
  }
  bool slot_need_rf_park(int idx) const;
  bool in_cancel(uint32_t preg) const;
  bool is_cancelled(const Uop &u) const;
  void apply_cancel(uint64_t must_restore_mask = 0);
  void wakeup(const uint32_t *pregs, int n);
  void dec_split_count(int idx, bool grant_free);
  uint8_t compute_cap3(const Uop &u) const;
  int enqueue(const IqStoredEntry &inst);
  void flush_br();
  void flush_all();
  void commit_issue();
  static bool port_uop_allowed(int phys_port, const Uop &u);
  bool alt_exists(int phys_port) const;
  void schedule();
  void set_dep_bits_for_slot(const IqStoredEntry &ent, int idx);
  void clear_dep_bits_for_slot(const IqStoredEntry &ent, int idx);
};
