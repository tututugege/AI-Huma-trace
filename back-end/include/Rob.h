#pragma once
#include "BackPorts.h"
#include "IO.h"
#include "config.h"
#include "DseCap.h"
#include <cstdlib>


// Compact ROB (EXP-028): entries are allocated one after another (rob_idx = ring position, stored at bank = rob_idx % 8,
// line = rob_idx / 8), commit takes the longest completed prefix from the head (max COMMIT_WIDTH, cut by the BPU commit
// credits), a mispredict pulls the tail back to the entry after the branch.

struct RobStoredEntry {
  wire<1> valid;
  Uop uop;
};

struct BackIn;

// Reorder buffer (compact, line-organized). Contract (checked by scripts/comb/comb_graph.py against the code): the signals
// each phase reads (in) and writes (out), and the outputs only this module drives.
//   CONTRACT comb_commit  in: in.dec_bcast in.lsu2rob in.prf2rob in.ren2rob  out: out.rob2csr out.rob2dis out.rob_bcast out.rob_bcast_d out.rob_commit
//   CONTRACT comb_redirect  in: in.dec_bcast in.idu_br_latch in.pre2front out.top_out.flush out.top_out.mispred out.top_out.redirect_pc out.top_out.rf_slot out.top_out.rf_valid  out: out.rob2csr out.top_out
class Rob {
public:
  void comb_commit();  // the head: commit and its broadcasts
  void comb_redirect();
  Rob(SimContext *ctx) { this->ctx = ctx; }
  SimContext *ctx;
  void init();
  void seq();
  // PMU (EXP-013): the oldest incomplete instruction of the head line (the one that blocks commit), if any
  bool pmu_head_incomplete(Uop &out, int &occupied_entries) const;
  const Uop *pmu_head_incomplete_ptr(int &occupied_entries) const;

  RobBroadcastIO bc_prev_;   // the broadcast of the previous cycle (CFG_FLUSH_REG)
  struct PendFlush { bool v = false, fence_i = false, itlb = false, interrupt = false; uint64_t pc = 0; int64_t committing = -1; } pend_, pend_nxt_;   // the front-end redirect, delivered one cycle later
  // Outputs: the signals this module drives (it alone).
  struct Out {
    RobCsrIO rob2csr;
    RobDisIO rob2dis;
    RobBroadcastIO rob_bcast;
    RobBroadcastIO rob_bcast_d;   // what the other back-end modules read: CFG_FLUSH_REG = 1 delays the flush / trap fields by a cycle (the head fields stay)
    RobCommitIO rob_commit;
    BackOut *top_out = nullptr;    // the back end's outputs (BackTop's interface), bound by BackTop::init
  } out;
  // Inputs: the signals this module reads (const: it cannot write them), bound by BackTop::init.
  struct In {
    const DecBroadcastIO *dec_bcast = nullptr;
    const DisRobIO *dis2rob = nullptr;
    const ExuRobIO *exu2rob = nullptr;
    const BackIn *top_in = nullptr;   // the back end's inputs (SimCpu)
    const LsuRobIO *lsu2rob = nullptr;
    const PrfRobIO *prf2rob = nullptr;
    const PreFrontIO *pre2front = nullptr;
    const ExuIdIO *idu_br_latch = nullptr;   // the IDU's branch latch (its register): the mispredict target
    const RenRobIO *ren2rob = nullptr;       // Ren walking state (stalls commit in 1R1W RenLog mode)
  } in;
  const class FtqIbuf *ftq = nullptr;

  // Registers (q): read by the comb phases, updated only by seq (the RTL's rob_entry always_ff: enqueue, write-back,
  // branch clear, commit clear, flush).
  struct Regs {
    RobStoredEntry entry[ROB_BANK_NUM][ROB_LINE_NUM];
    // head entry, number of valid entries, wrap flag of the head
    int c_head = 0, c_count = 0; bool c_hflag = false;
    bool head_inst_valid = false;  // ROB_INST_WORD SRAM read valid for current c_head (registered head_q read)
    bool head_incomplete_valid_q = false;  // W4-8B: 1-cycle registered head_incomplete broadcast (clears on flush/mispred)
    int head_incomplete_rob_idx_q = 0;
    bool hi_ovf_seen_q = false;   // S6a: sticky flag set on prf2rob->hi_ovf_vio.valid, cleared on live rob_bcast.flush
    bool hi_ovf_flush_q = false;  // S6a: FLUSH_REG mirror of flush && flush_self && hi_ovf_seen_q -> Ren 1-uop replay
    int stall_cycle = 0;   // cycles without a commit (deadlock watchdog)
    RobStoredEntry &cent(int idx) { return entry[idx % ROB_BANK_NUM][idx / ROB_BANK_NUM]; }
    const RobStoredEntry &cent(int idx) const { return entry[idx % ROB_BANK_NUM][idx / ROB_BANK_NUM]; }
  };
  const Regs &q() const { return q_; }
  void single_actions(const Uop &u, bool priv_illegal = false);  // what a single-retired instruction triggers (flush, trap, CSR, fence, ...)

private:
  void ready();
  void commit();
  void redirect();
  void report_commit();
  int head_incomplete_ = -1;   // the oldest incomplete entry of the head line (comb_commit's scan; -1: none)
  // the clock edge (seq), in this order: write-back completion bits, mispredict recovery, enqueue, flush
  void complete();
  void branch(int head, int count, int &c_count);
  void fire(int &c_count);
  void flush(int &c_head, int &c_count, bool &c_hflag);
  FtqPc head_pc_{};   // the FTQ read of the head (comb_commit)
  struct CommitWires {   // what comb_commit decided, applied by seq
    int n = 0;                         // entries retiring from the head
    int stall_cycle = 0;               // cycles without a commit, this one included
  } cw_;
  Regs q_;
  bool is_empty() const { return q_.c_count == 0; }
  bool is_full() const { return q_.c_count >= g_dse.rob; }
};
