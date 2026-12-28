#pragma once
#include "IssueQueue.h"
#include "config.h"
#include "IO.h"
#include "util.h"
#include <cstring>
#include <cstdint>

// MUL fixed-latency wakeup entry (shift register)
struct MulWakeEntry {
  wire<1> valid = 0;
  uint8_t spec_mask = 0;
  uint8_t rf_port = 0;  // 0 = none, (phys_port + 1) = parked awaiting RR-stage PRF bank arb verdict
  wire<PRF_IDX_WIDTH> dest_preg = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
};

// DIV / FP iterative wakeup entry (countdown slot)
struct IterWakeEntry {
  wire<1> valid = 0;
  uint8_t spec_mask = 0;
  uint8_t rf_port = 0;  // 0 = none, (phys_port + 1) = parked awaiting RR-stage PRF bank arb verdict
  int countdown = 0;
  wire<PRF_IDX_WIDTH> dest_preg = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
};

// Tracked 1-cycle ALU fast-wakeup destination from an unverified L1-spec load or RF-bank-parked grant (1-level grandchild cancel)
struct FastSpecEntry {
  wire<1> valid = 0;
  uint8_t spec_mask = 0;
  bool rf_park = false;
  wire<PRF_IDX_WIDTH> dest_preg = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
};

struct FastPrevEntry {
  wire<1> valid = 0;
  wire<PRF_IDX_WIDTH> preg = 0;
};

// Tracked WB / FP-WB reservation (both L1-spec and FP RF-bank-parked release sequentially at T+1 seq
// to keep isu_wb_gate/isu_fp_gate pure-FF at t=0 and decouple cancel_valid/rf_cancel from IQ select).
struct SpecWbRes {
  wire<1> valid = 0;
  uint8_t spec_mask = 0;
  uint8_t wb_slot = 0;
  bool has_wb = false;
  bool has_fpwb = false;
};

constexpr int ISU_MUL_WAKE_UNIT_NUM = count_ports_with_mask(OP_MASK_MUL);
constexpr int ISU_DIV_WAKE_UNIT_NUM = count_ports_with_mask(OP_MASK_DIV);
constexpr int ISU_MUL_WAKE_DEPTH = (MUL_MAX_LATENCY > 1) ? (MUL_MAX_LATENCY - 1) : 1;
constexpr int ISU_MUL_WAKE_SLOT_NUM =
    (ISU_MUL_WAKE_UNIT_NUM > 0) ? ISU_MUL_WAKE_UNIT_NUM : 1;
constexpr int ISU_DIV_WAKE_SLOT_NUM =
    (ISU_DIV_WAKE_UNIT_NUM > 0) ? ISU_DIV_WAKE_UNIT_NUM : 1;
// F/D: the delayed wake-ups of every FP unit and the integer -> FP conversions share one slot array (a slot lives from the issue of
// the uop to its wake-up; at most FPW_CH of them fire in one cycle, each on its own channel)
constexpr int ISU_FP_WAKE_SLOT_NUM = 24;

// Issue unit (the issue queues and the wake-up network). Contract (checked by scripts/comb/comb_graph.py against the
// code): the signals each phase reads (in) and writes (out), and the outputs only this module drives.
//   CONTRACT comb_issue  in: in.dec_bcast in.exe2iss in.lsu_awake in.prf_awake in.rob_bcast  out: out.iss2dis out.iss2prf out.iss_awake
class Isu {
public:
  // Registers (the delayed wake-up slots): read by comb_issue, updated only by seq.
  struct Regs {
    MulWakeEntry mul_wake_pipe[ISU_MUL_WAKE_DEPTH][ISU_MUL_WAKE_SLOT_NUM];
    IterWakeEntry fp_wake_slots[ISU_FP_WAKE_SLOT_NUM];
    FastSpecEntry fast_spec_q[ALU_NUM];                  // unverified L1-spec ALU destinations for 1-level grandchild cancel
    FastPrevEntry fast_prev_q[ALU_NUM];                  // 1-cycle registered ALU fast-wakeups (for EnqEntry delayed wakeup)
    SpecWbRes wb_spec_q[ISSUE_WIDTH];                    // unverified L1-spec WB/FP-WB reservations
    SpecWbRes wb_rf_q[ISSUE_WIDTH];                      // RF-bank-parked FP WB/FP-WB reservations (released at T+1 seq on FP rf_cancel)
    wire<1> div_busy = 0;
    wire<ROB_IDX_WIDTH> div_rob_idx = 0;
    wire<1> div_rob_flag = 0;
    uint8_t div_spec_mask = 0;
    bool div_rf_park = false;
    int fdiv_cnt = 0;
    wire<ROB_IDX_WIDTH> fdiv_rob_idx = 0;
    wire<1> fdiv_rob_flag = 0;
    uint8_t fdiv_spec_mask = 0;
    bool fdiv_rf_park = false;
    reg<1> ld_bgt_tog = 0;  // 1-bit free-running toggle for odd ReplayQueue ld_budget (1 or 3) across IQ_LD0 / IQ_LD1
  };
  const Regs &q() const { return q_; }
  Regs &q_mut() { return q_; }   // checkpoint restore only
  void comb_issue();  // free slots, select and issue, the wakeup bus
  friend struct IsuDigestAccess;  // lockstep test hook
private:
  // phases of one cycle, run in the order of the methods above
  void ready();
  void issue();
  void awake();
  void calc_latency_next();
  void enq();
  void flush();
  void begin_cycle();   // called by ready(), the first phase of the cycle
  SimContext *ctx;

  // 1. issue queues (fixed order: INT, LD, STA, STD, BR, ...)
  // a vector; init() keeps the index equal to the IQ id
  std::vector<IssueQueue> iqs;
  std::vector<IssueQueueConfig> configs;

  // 2. delayed wakeups
  // MUL: fixed latency, a shift register (depth MUL_MAX_LATENCY - 1)
  // DIV / FP: iterative units, countdown slots (one per FU)

public:
  uint32_t port_attributes[ISSUE_WIDTH];
  // Outputs: the signals this module drives (it alone).
  struct Out {
    IssDisIO iss2dis;
    IssPrfIO iss2prf;
    IssAwakeIO iss_awake;
  } out;
  // Inputs: the signals this module reads (const: it cannot write them), bound by BackTop::init.
  struct In {
    const DecBroadcastIO *dec_bcast = nullptr;
    const DisIssIO *dis2iss = nullptr;
    const ExeIssIO *exe2iss = nullptr;
    const LsuAwakeIO *lsu_awake = nullptr;
    const PrfAwakeIO *prf_awake = nullptr;
    const RobBroadcastIO *rob_bcast = nullptr;
  } in;
  Isu(SimContext *ctx);
  void init();

  // comb

  // helpers

  // seq
  void seq();

private:
  void add_iq(const IssueQueueConfig &cfg);
  int get_latency(UopType uop_type, wire<7> func7, bool word = false) const;
  int grant_gate(const Uop &u, int port, bool reserve);   // extra grant conditions (port completion cycle, FP write port): GateRefuse
  bool presel_ok(const Uop &u, int port) const;
  static int grant_gate_cb(void *ctx, const Uop &u, int port) { return static_cast<Isu *>(ctx)->grant_gate(u, port, true); }
  static int gate_probe_cb(void *ctx, const Uop &u, int port) { return static_cast<Isu *>(ctx)->grant_gate(u, port, false); }
  static bool presel_ok_cb(void *ctx, const Uop &u, int port) { return static_cast<const Isu *>(ctx)->presel_ok(u, port); }
  static void on_refuse_cb(int why, bool lost);
  void apply_wakeup_to_uop(Uop &uop) const;
  void clear_wake_state();
  uint64_t exu_byp_enq_at_[PRF_NUM] = {};
  uint64_t exu_byp_epoch_ = 0;
  uint8_t fast_cancel_raw_mask_ = 0;
  uint32_t fp_wake_mask_ = 0;
  uint32_t fast_spec_mask_ = 0;
  uint32_t wb_spec_mask_ = 0;
  uint32_t wb_rf_mask_ = 0;
  bool mul_wake_active_ = false;
  // Apply f to every delayed-wakeup slot of the working copy (MUL pipeline stages, DIV and FP slots, fast-spec entries).
  template <class F> void for_each_wake_slot(F f) {   // the wake slots (registers)
    for (auto &stage : q_.mul_wake_pipe) for (auto &e : stage) f(e);
    for (auto &e : q_.fp_wake_slots) f(e);
    for (auto &e : q_.fast_spec_q) f(e);
  }

private:
  // Completion-cycle table of the issue ports (EXP-034): a port completes one uop per cycle (one ROB / write-back entry), so the
  // issue stage reserves the cycle in which a granted uop completes and a uop that would collide with an earlier one on the same
  // port stays in the queue (like XiangShan's WbFuBusyTable).
  struct WbBusy {
    static constexpr int kRing = 64;
    uint8_t busy[ISSUE_WIDTH][kRing] = {};
    long long last_cycle = -1;
    void new_cycle(bool flush) {
      if (sim_time == last_cycle) return;
      last_cycle = sim_time;
      for (int p = 0; p < ISSUE_WIDTH; p++) busy[p][(sim_time - 1) & (kRing - 1)] = 0;
      if (flush) std::memset(busy, 0, sizeof busy);
    }
    bool free(int port, int off) const {
      Assert(off >= 1 && off < kRing);
      return !busy[port][(sim_time + off) & (kRing - 1)];
    }
    void reserve(int port, int off) { busy[port][(sim_time + off) & (kRing - 1)] = 1; }
  };
  // FP register-file write ports (EXP-032 / EXP-121 4B x 2W_sh_2fpu): at most FPRF_FPU_WR_PORTS (= 2) writes of the
  // pipelined / iterative FP units (FMA, MISC with an FP destination, FDIV, I2F) per cycle; since FPRF_FPU_WR_PORTS ==
  // FPRF_WR_BANK_PORTS (2), the global 2-port cap implies the per-bank FPU limit <= 2 automatically. LSU FP loads use
  // the remaining per-bank write capacity in RealLsu (LsuPipeWriteback.cpp).
  struct FpWbBusy {
    static constexpr int kRing = 64, FP_WB_PORTS = FPRF_FPU_WR_PORTS;
    uint8_t busy[kRing] = {};
    long long last_cycle = -1;
    void new_cycle(bool flush) {
      if (sim_time == last_cycle) return;
      last_cycle = sim_time;
      busy[(sim_time - 1) & (kRing - 1)] = 0;
      if (flush) std::memset(busy, 0, sizeof busy);
    }
    bool full(int lat) const { return busy[(sim_time + lat) & (kRing - 1)] >= FP_WB_PORTS; }
    bool try_reserve(int lat) {
      uint8_t &b = busy[(sim_time + lat) & (kRing - 1)];
      if (b >= FP_WB_PORTS) return false;
      b++;
      return true;
    }
    void release(int sl) {
      Assert(busy[sl] > 0);
      busy[sl]--;
    }
  };
  WbBusy wb_busy_;
  FpWbBusy fp_wb_busy_;
  Regs q_;
};
