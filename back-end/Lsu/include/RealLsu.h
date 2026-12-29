#pragma once
#include <vector>

#include "IO.h"
#include "MemUtils.h"
#include "util.h"
#include "RealLsuPipe.h"
#include "TlbMmu.h"
#include "config.h"
#include <cstdint>

constexpr int MAX_IDX_WIDTH = clog2(std::max(LDQ_SIZE, STQ_SIZE));
class SimContext;

struct UncachedUnit {
  wire<1> valid;
  wire<1> is_load;
  wire<1> is_amo;
  wire<PA_BITS> addr;
  wire<32> wdata;
  wire<3> func3;
  wire<MAX_IDX_WIDTH> idx;
};

struct LrScUnit {
  wire<1> reserve_valid;
  wire<PA_BITS> reserve_addr;
  wire<ROB_IDX_WIDTH> reserve_rob_idx;
  wire<1> reserve_rob_flag;
  wire<1> reserve_spec;
};

// Units the LSU shares with the checkpoint restore; the queues live in the staged LSU state (lp::LsuPipeState, RealLsuPipe.h).
struct LsuState {
  UncachedUnit uncached_unit;
  LrScUnit lrsc_unit;
};

struct BackIn;

// Load / store unit (staged pipeline, docs/LSU_PIPE.md). Contract (checked by scripts/comb/comb_graph.py against the
// code): the signals each phase reads (in) and writes (out), and the outputs only this module drives (in / out: parts
// of BackTop's shared input / output structs).
//   CONTRACT comb_outputs  in: -  out: out.lsu2dis out.lsu2rob out.lsu_awake
//   CONTRACT comb_dtlb  in: in.dec_bcast in.dtlb_walk in.rob_bcast  out: out.dtlb_s2 out.dtlb_walk
//   CONTRACT comb_writeback  in: in.dec_bcast in.rob_bcast in.rob_commit in.top_in.dcache2lsu  out: out.lsu2exe out.lsu_awake
//   CONTRACT comb_translate  in: in.dec_bcast in.exe2lsu in.rob_bcast in.top_in.dcache2lsu  out: out.lsu_awake
//   CONTRACT comb_requests  in: in.dec_bcast in.dis2lsu in.exe2lsu in.rob_bcast in.rob_commit in.top_in.dcache2lsu out.lsu2dcache  out: out.lsu2dcache out.peripheral_req
//   CONTRACT comb_commit_store  in: in.rob_bcast in.rob_commit  out: out.commit_store
class RealLsu {
public:
  void comb_outputs();  // outputs from the registers: wakeups, free counts to dispatch, completion to the ROB
  void comb_dtlb();     // Scheme A: pure-FF Cycle-2 DTLB lookup (pl12_q + ps12_q + pf_xq -> dtlb_s2 + tlb_resp_)
  void comb_writeback();  // committed stores, MMIO and DCache responses, load write-back to the EXU
  void comb_translate();  // AGU / STD results in, L1 slot formation & spec wake, MMIO load issue (ZERO DTLB!)
  void comb_requests();  // allocation from dispatch, flush, the DCache / MMIO requests, ordering checks
  void comb_commit_store();  // the committed stores to a modeled device (from the ROB's commit and the registered STQ)
  explicit RealLsu(SimContext *ctx) : nxt{}, ctx(ctx), cur_{} {}

  // Registers: cur_ / pcur_ (q: read in comb through const references, written only by seq) and nxt / pnxt (d: written
  // by comb; d == q at the start of every cycle); pw holds the wires between the LSU's phases of one cycle.
  LsuState nxt;

  LsuState &cur_mut() { return cur_; }   // checkpoint restore only
  // Outputs: the signals this module drives (it alone).
  struct Out {
    LsuDisIO lsu2dis;
    LsuRobIO lsu2rob;
    LsuAwakeIO lsu_awake;
    LsuExeIO lsu2exe;
    LsuDtlbS2IO dtlb_s2;                 // Scheme A: Cycle-2 DTLB sideband to DCache / WB / MSHR
    LsuDcacheIO *lsu2dcache = nullptr;   // in BackTop (the back end's interface), bound by BackTop::init
    PeripheralReqIO *peripheral_req = nullptr;   // in BackTop (the back end's interface), bound by BackTop::init
    CommitStoreIO *commit_store = nullptr;       // in BackTop (the back end's interface), bound by BackTop::init
    PtwWalkPortCombIn *dtlb_walk = nullptr;   // the DTLB's requests to the page-table walker (its TLB, dtlb, writes them)
  } out;
  PeripheralRespIO mmio_resp_d{};   // the MMIO response (the memory subsystem drives it after the LSU's phases); q: mmio_resp_q_
  // Inputs: the signals this module reads (const: it cannot write them), bound by BackTop::init.
  struct In {
    const PtwWalkPortCombOut *dtlb_walk = nullptr;   // the page-table walker's outputs to the DTLB (registered)
    const DecBroadcastIO *dec_bcast = nullptr;
    const DisLsuIO *dis2lsu = nullptr;
    const ExeLsuIO *exe2lsu = nullptr;
    const BackIn *top_in = nullptr;   // the back end's inputs (SimCpu)
    const RobBroadcastIO *rob_bcast = nullptr;
    const RobCommitIO *rob_commit = nullptr;
  } in;
  SimContext *ctx = nullptr;
  TlbMmu dtlb{DTLB_ENTRIES, TlbMmu::Kind::DTLB};   // the DTLB (looked up in comb_translate, its edge in seq)

  void init();
  void seq() {
    dtlb.seq();
    cur_ = nxt;
    seq_pipe();
    mmio_resp_q_ = mmio_resp_d;
    ev_q_ = ev_d_;
  }

  // Staged LSU: the comb phases above are in RealLsuPipe.cpp, design in docs/LSU_PIPE.md.
  lp::LsuPipeState pnxt;

  lp::PCycle pw;
  lp::MsLdq ms_ldq_[LSU_RQ_SIZE];   // LSU_MS_DATA beside the queues (RealLsuPipe.h)
  lp::MsStq ms_stq_[STQ_SIZE];
  uint8_t wcb_dbg_cur_[LSU_WCB_ENTRIES][64] = {};  // VIPT_DATA_CHECK=1 sideband only (kept out of hot PWcbE)
  uint8_t wcb_dbg_nxt_[LSU_WCB_ENTRIES][64] = {};

  StqEntry get_stq_entry(int idx, bool flag);
  void seq_pipe();  // pcur = pnxt, copying only the live LDQ / STQ entries (see RealLsuPipe.cpp)
  // Pure-FF snapshot of FPU/I2F FP writes (and optional FP2 F2I INT writes) completing in current & next cycle per write bank
  void set_fpu_wb_due(const uint8_t bank_now[FPRF_WR_BANK_NUM], const uint8_t bank_next[FPRF_WR_BANK_NUM],
                      const uint8_t f2i_now[PRF_BANK_NUM] = nullptr, const uint8_t f2i_next[PRF_BANK_NUM] = nullptr) {
    for (int b = 0; b < FPRF_WR_BANK_NUM; b++) {
      fpu_due_now_bank_[b] = bank_now[b];
      fpu_due_next_bank_[b] = bank_next[b];
    }
    for (int b = 0; b < PRF_BANK_NUM; b++) {
      f2i_due_now_bank_[b] = f2i_now ? f2i_now[b] : 0;
      f2i_due_next_bank_[b] = f2i_next ? f2i_next[b] : 0;
    }
  }

private:
  PeripheralRespIO mmio_resp_q_{};   // the MMIO response of the previous cycle (loaded by seq)
  // phases of one cycle, run in the order of the methods above
  void cal();
  void lsu2dis();
  void lsu2rob();
  void stq_commit();
  void mmio_in();
  void dcache2lsu();
  void lsu2exe();
  void exe2lsu();
  void tlb();
  void stlf();
  void dis2lsu();
  void amo_step();
  void flush();
  void lsu2dcache();
  void mmio_out();
  void check();
  void ms_capture_stores();   // LSU_MS_DATA: the trace's store data, the cycle after allocation
  void ms_load_written_back(int ldq_idx, bool defer);   // LSU_MS_DATA: the destination's (stale?) value at a load write-back
  void lp_emit_load_wb(int port, int idx, bool from_l3 = false, bool spec_woken = false, int wbp_slot = -1);
  void l1_slot_select();
  void tlb_in_ldq();
  void tlb_in_stq();
  void lsu2dcache_ldq();
  void lsu2dcache_stq();
  void dcache2lsu_ldq();
  void dcache2lsu_stq();
  // steps of the phases above (named by what they do)
  void l2_decide();
  void dcache_load_responses();
  void l3_register();
  void mmio_store_issue(uint32_t n);
  void wcb_drain(bool drain_issued[LSU_WCB_ENTRIES]);
  void wcb_enq_from_stq(uint32_t n, const bool drain_issued[LSU_WCB_ENTRIES]);
  void stq_retire();
  void print_events();
  void wake_loads();
  void fill_replay_registers();
  // this cycle's DTLB requests and responses, the load ports then the STA ports (also printed by LSU_PIPE_EVT)
  TlbMmu::Req tlb_req_[LSU_LDU_COUNT + LSU_STA_COUNT]{};
  TlbMmu::Resp tlb_resp_[LSU_LDU_COUNT + LSU_STA_COUNT]{};
  int pf_walk_port_ = -1;   // EXP-048: the DTLB port of this cycle's prefetch translation (-1: none)
  struct PfX { bool valid = false; uint64_t va = 0; bool llc = false; };
  PfX pf_x_[LSU_LDU_COUNT + LSU_STA_COUNT];   // EXP-048 XPORT: the prefetch translation on each DTLB port this cycle
  // LSU Store Sets predictor (EXP-077, RTL: lp_mdp):
  //   - ssit_ld: 2^LSU_MDP_BITS entries {v, ssid(5b), conf(4b)}, active iff v && conf >= 8 (conf[3])
  //   - ssit_st: 2^LSU_MDP_BITS entries {v, ssid(5b)}
  //   - Single registered write port per cycle (priority: violation train > confidence feedback):
  //     cycle T sets trn / fb_v+fb_hit flags; cycle T+1 selects lowest live LDQ entry into pend_wr;
  //     posedge T+1->T+2 (applied at start of cal() in cycle T+2) writes ssit_ld / ssit_st.
  struct MemDepPred {
    static constexpr unsigned kBits = LSU_MDP_BITS;
    static constexpr unsigned kN = 1u << kBits;
    static constexpr unsigned kSsidBits = LSU_MDP_SSID_BITS;
    static constexpr uint8_t kSsidMask = static_cast<uint8_t>((1u << kSsidBits) - 1u);
    static constexpr uint8_t kConfMax = static_cast<uint8_t>((1u << LSU_MDP_CONF_BITS) - 1u);  // 15
    static constexpr uint8_t kConfTh = static_cast<uint8_t>(1u << (LSU_MDP_CONF_BITS - 1));    // 8
    static constexpr uint8_t kConfInc = 8, kConfHit = 3, kConfDec = 1;

    enum class PendKind : uint8_t { NONE = 0, TRAIN = 1, FB = 2 };
    struct PendWr {
      PendKind kind = PendKind::NONE;
      uint16_t l_ix = 0;
      uint16_t s_ix = 0;
      bool hit = false;
    };

    bool ssit_ld_v[kN] = {};
    uint8_t ssit_ld_id[kN] = {};
    uint8_t ssit_ld_conf[kN] = {};
    bool ssit_st_v[kN] = {};
    uint8_t ssit_st_id[kN] = {};
    uint8_t next_ssid = 0;
    uint64_t trn = 0;       // flagged violators (LDQ bit mask)
    uint64_t rawq_trn = 0;  // LSU_RAWQ: flagged violators (RawQueue bit mask)
    uint64_t fb_v = 0;      // flagged confidence feedbacks (LDQ bit mask)
    uint64_t fb_hit = 0;    // 1 = true overlap (+3), 0 = false wait (-1)
    PendWr pend_wr{};       // stage-1 picked update (selected in cal)
    PendWr pend_wr2{};      // stage-2 registered update written to ssit_ld/st (matches lp_mdp.sv upd_*_q)

    void reset() {
      *this = {};
    }
    static uint16_t idx(uint32_t pc) {
      return static_cast<uint16_t>(((pc >> SLOT_SHIFT) ^ (pc >> (SLOT_SHIFT + kBits))) & (kN - 1u));
    }
    void apply_pending() {
      if (pend_wr2.kind == PendKind::TRAIN) {
        const uint16_t lx = pend_wr2.l_ix, sx = pend_wr2.s_ix;
        const bool lv = ssit_ld_v[lx], sv = ssit_st_v[sx];
        const uint8_t old_conf = lv ? ssit_ld_conf[lx] : uint8_t(0);
        uint8_t id = 0;
        if (!lv && !sv) {
          id = next_ssid & kSsidMask;
          next_ssid = static_cast<uint8_t>((next_ssid + 1u) & kSsidMask);
        } else if (sv) {
          id = ssit_st_id[sx];
        } else {
          id = ssit_ld_id[lx];
        }
        ssit_ld_v[lx] = true;
        ssit_ld_id[lx] = id;
        ssit_ld_conf[lx] = static_cast<uint8_t>(std::min<unsigned>(kConfMax, unsigned(old_conf) + kConfInc));
        ssit_st_v[sx] = true;
        ssit_st_id[sx] = id;
      } else if (pend_wr2.kind == PendKind::FB) {
        const uint16_t lx = pend_wr2.l_ix;
        if (ssit_ld_v[lx]) {
          uint8_t &c = ssit_ld_conf[lx];
          if (pend_wr2.hit) c = static_cast<uint8_t>(std::min<unsigned>(kConfMax, unsigned(c) + kConfHit));
          else c = static_cast<uint8_t>(c > kConfDec ? c - kConfDec : 0u);
        }
      }
      pend_wr2 = pend_wr;
      pend_wr = {};
    }
    void set_fb(int ldq_idx, bool hit) {
      const uint64_t bit = 1ULL << ldq_idx;
      fb_v |= bit;
      if (hit) fb_hit |= bit;
      else fb_hit &= ~bit;
    }
  };
  uint32_t agu_raw_ = 0, raw_ld_ = 0, raw_st_ = 0;   // valid AGU requests of this cycle: DTLB ports, load slots, STA slots
  struct EvReg { lp::stq_mask_t sta = 0, data = 0; } ev_q_, ev_d_;   // registered wake events (STAEV_REG)
  uint8_t fpu_due_now_bank_[FPRF_WR_BANK_NUM] = {};
  uint8_t fpu_due_next_bank_[FPRF_WR_BANK_NUM] = {};
  uint8_t f2i_due_now_bank_[PRF_BANK_NUM] = {};
  uint8_t f2i_due_next_bank_[PRF_BANK_NUM] = {};
  MemDepPred mdp_;
  LsuState cur_;
  lp::LsuPipeState pcur_;
  lp::LsuQueues pq_;
  lp::StqCamSoa stq_soa_;
};
