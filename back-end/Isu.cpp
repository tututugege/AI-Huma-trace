#include "Isu.h"
#include "AguPorts.h"
#include "BackPorts.h"
#include "config.h"
#include "debug_config.h"
#include "trace_win.h"
#include "Pmu.h"
#include <cstdio>
#include <cstdlib>
#include <array>
#include <cstdint>
#include <cstring>
#include <vector>


Isu::Isu(SimContext *context) : ctx(context) {}

void Isu::add_iq(const IssueQueueConfig &cfg) {
  iqs.emplace_back(cfg);
  configs.push_back(cfg);
}

// A register woken by this cycle's broadcast is no longer busy for an entering uop.
void Isu::apply_wakeup_to_uop(Uop &uop) const {
  if (uop->src1_en && out.iss_awake.woken_enq(uop->src1_preg)) uop.src1_busy = false;
  if (uop->src2_en && out.iss_awake.woken_enq(uop->src2_preg)) uop.src2_busy = false;
}

// Empties the wake slots (a global flush at the edge; init).
void Isu::clear_wake_state() {
  for_each_wake_slot([](auto &e) { e = {}; });
  for (auto &e : q_.fast_prev_q) e = {};
  for (auto &e : q_.wb_spec_q) e = {};
  for (auto &e : q_.wb_rf_q) e = {};
  fp_wake_mask_ = 0;
  fast_spec_mask_ = 0;
  wb_spec_mask_ = 0;
  wb_rf_mask_ = 0;
  mul_wake_active_ = false;
  q_.div_busy = 0;
  q_.div_rob_idx = 0;
  q_.div_rob_flag = 0;
  q_.div_spec_mask = 0;
  q_.div_rf_park = false;
  q_.fdiv_cnt = 0;
  q_.fdiv_rob_idx = 0;
  q_.fdiv_rob_flag = 0;
  q_.fdiv_spec_mask = 0;
  q_.fdiv_rf_park = false;
  q_.ld_bgt_tog = 0;
}

// One issue queue per GLOBAL_IQ_CONFIG entry (the order matches the IQ enum); each claims its range of physical issue ports.
void Isu::init() {
  iqs.clear();
  configs.clear();
  clear_wake_state();
  for (int i = 0; i < IQ_NUM; i++) {
    const auto &iq = GLOBAL_IQ_CONFIG[i];
    IssueQueueConfig cfg;
    cfg.id = iq.id;
    cfg.size = iq.size;
    cfg.dispatch_width = iq.dispatch_width;
    cfg.supported_ops = iq.supported_ops;  // coarse mask Dispatch routes with
    // GLOBAL_ISSUE_PORT_CONFIG's index is the canonical physical issue-port id (the same one Exu uses)
    if (iq.port_mask) {
      for (int port = 0; port < ISSUE_WIDTH; port++)
        if (iq.port_mask >> port & 1) cfg.ports.push_back({port, GLOBAL_ISSUE_PORT_CONFIG[port].support_mask});
    } else {
      for (int p = 0; p < iq.port_num; p++) {
        const int port = iq.port_start_idx + p;
        cfg.ports.push_back({port, GLOBAL_ISSUE_PORT_CONFIG[port].support_mask});
      }
    }
    add_iq(cfg);
  }
  for (auto &q : iqs) {
    q.in.cb_ctx = this;
    q.in.grant_gate = &Isu::grant_gate_cb;
    q.in.gate_probe = &Isu::gate_probe_cb;
    q.in.presel_ok = &Isu::presel_ok_cb;
    q.in.on_refuse = &Isu::on_refuse_cb;
  }
}

bool Isu::presel_ok(const Uop &u, int port) const {
  const UopType t = decode_uop_type(u.op);
  if (port == 1) {
    if (t == UOP_DIV) return !q_.div_busy;
    return !in.exe2iss->div_wb_in2;
  }
  if (t == UOP_FDIV && q_.fdiv_cnt > 0) return false;
  const int lat = get_latency(t, u->func7, u->is_word);
  return wb_busy_.free(port, (t == UOP_FDIV) ? lat + 1 : lat);
}

void Isu::on_refuse_cb(int why, bool lost) {
  g_pmu_back.iss_ref[why - 1]++;
  if (lost) g_pmu_back.iss_lost[why - 1]++;
}

// Each IQ resets its default IO.
void Isu::begin_cycle() {
  for (auto &q : iqs) q.comb_begin();
}

// Cycles until the result of a uop is available; 1 means fast wakeup (the consumer can issue next cycle).
int Isu::get_latency(UopType uop, wire<7> func7, bool word) const {
  if (uop == UOP_MUL) return MUL_MAX_LATENCY;
  if (uop == UOP_DIV) return div_latency(word);
  if (uop == UOP_FMA) return FP_FMA_LAT;
  if (uop == UOP_FMISC) return FP_MISC_LAT;
  if (uop == UOP_I2F) return FP_I2F_LAT;
  if (uop == UOP_FDIV) {   // funct7[1:0] = fmt (1 = D), funct5 0x0b = fsqrt
    const bool d = func7 & 1, sq = (func7 >> 2) == 0x0b;
    return sq ? (d ? FP_FSQRT_D_LAT : FP_FSQRT_S_LAT) : (d ? FP_FDIV_D_LAT : FP_FDIV_S_LAT);
  }
  return 1;
}

// Free slots of each queue go to Dispatch.
void Isu::ready() {
  begin_cycle();   // the first phase of the cycle: default outputs
  for (int i = 0; i < IQ_NUM; i++) out.iss2dis.ready_num[i] = iqs[i].out.free_slots;
  out.iss2dis.ready_num_ld0 = iqs[IQ_MEM].out.ld0_free_slots;
  out.iss2dis.ready_num_ld1 = iqs[IQ_MEM].out.ld1_free_slots;
  out.iss2dis.ready_num_sta = iqs[IQ_MEM].out.sta_free_slots;
}

// Dispatch requests enter their queue, with this cycle's wakeups applied first (a readable source must not enter busy).
void Isu::enq() {
  const uint8_t l1_spec_m = in.lsu_awake->spec_l1_mask;
  const uint64_t eb_ep = exu_byp_epoch_;
  for (int i = 0; i < IQ_NUM; i++) {
    auto &q = iqs[i];
    const int width = (i == IQ_MEM) ? MAX_IQ_DISPATCH_WIDTH : configs[i].dispatch_width;
    int mem_sub_cnt[3] = {0, 0, 0};
    int enq_n = 0;
    for (int w = 0; w < width; w++) {
      if (!in.dis2iss->req[i][w].valid) continue;
      auto &slot = q.in.enq_reqs[enq_n++];
      slot.uop = in.dis2iss->req[i][w].uop;
      slot.sub_iq = in.dis2iss->req[i][w].sub_iq;
      if (i == IQ_MEM) {
        Assert(slot.sub_iq < 3 && "invalid IQ_MEM sub_iq");
        mem_sub_cnt[slot.sub_iq]++;
      }
      apply_wakeup_to_uop(slot.uop);
      slot.spec_t1 = 0;
      slot.src_byp = 0;
      const auto &u = slot.uop;
      if (l1_spec_m) {
        for (int k = 0; k < LSU_LOAD_WB_WIDTH; k++) {
          if (!(l1_spec_m & (1u << k))) continue;
          const uint32_t wp = in.lsu_awake->wake[k].preg;
          const bool h1 = (i != IQ_STD) && u->src1_en && u->src1_preg == wp;
          const bool h2 = (i != IQ_MEM) && u->src2_en && u->src2_preg == wp;
          const bool h3 = (i == IQ_FP) && u->src3_en && u->src3_preg == wp;
          if (h1 || h2 || h3) slot.spec_t1 |= static_cast<uint8_t>(1u << k);
          if (h1) slot.src_byp |= 4u;
          if (h2) slot.src_byp |= 8u;
          if (h3) slot.src_byp |= 16u;
        }
      }
      if (i != IQ_FP) {
        if (i != IQ_STD && u->src1_en && u->src1_preg != 0 && u->src1_preg < PRF_NUM && exu_byp_enq_at_[u->src1_preg] == eb_ep)
          slot.src_byp |= 1u;
        if (i != IQ_MEM && u->src2_en && u->src2_preg != 0 && u->src2_preg < PRF_NUM && exu_byp_enq_at_[u->src2_preg] == eb_ep)
          slot.src_byp |= 2u;
      }
      slot.valid = true;
    }
    q.in.enq_n = enq_n;
    if (i == IQ_MEM) {
      Assert(mem_sub_cnt[0] <= IQ_LD_ENQ_WIDTH && mem_sub_cnt[1] <= IQ_LD_ENQ_WIDTH &&
             mem_sub_cnt[2] <= IQ_STA_ENQ_WIDTH && "IQ_MEM sub-queue enqueue width exceeded");
    }
  }
}

// Extra grant conditions of a pick: its completion cycle on the port is free (EXP-035), and the FP register-file write cycle of an
// FP-writing unit (EXP-032). The reservations are made here, only for a grant that is about to be made.
int Isu::grant_gate(const Uop &u, int port, bool reserve) {
  const UopType t = decode_uop_type(u.op);
  const int lat = get_latency(t, u->func7, u->is_word);
  const int off = (t == UOP_FDIV) ? lat + 1 : lat;   // iterative FP units finish one cycle later than their wake-up latency
  if (t != UOP_DIV && !wb_busy_.free(port, off)) return GATE_REF_WB;   // another uop of the port completes in that cycle
  const bool fpw = u.dest_en && u->dest_fp && (t == UOP_FMA || t == UOP_FMISC || t == UOP_FDIV || t == UOP_I2F);
  if (!reserve) return fpw && fp_wb_busy_.full(off) ? GATE_REF_FPWB : GATE_OK;
  if (fpw && !fp_wb_busy_.try_reserve(off)) return GATE_REF_FPWB;
  if (t != UOP_DIV) wb_busy_.reserve(port, off);
  return GATE_OK;
}

// Every queue schedules; a grant needs the port's FU capability. No issue during a flush or mispredict.
void Isu::issue() {
  for (int i = 0; i < ISSUE_WIDTH; i++) {
    out.iss2prf.iss_entry[i].valid = false;
    out.iss2prf.iss_entry[i].spec_mask = 0;
    out.iss2prf.iss_entry[i].src_byp = 0;
    out.iss2prf.iss_entry[i].rf_park = false;
  }
  for (int a = 0; a < ALU_NUM; a++) {
    out.iss_awake.cancel[a].valid = false;
    out.iss_awake.cancel[a].preg = 0;
  }
  wb_busy_.new_cycle(in.rob_bcast->flush);
  fp_wb_busy_.new_cycle(in.rob_bcast->flush);
  for (int k = 0; k < 4; k++) g_pmu_back.iss_ref[k] = g_pmu_back.iss_lost[k] = 0;
  // The queues schedule in this order: the two INT queues first (the FP write-port reservation sees the I2F grants before the FP queue's)
  static constexpr int ORDER[IQ_NUM] = {IQ_INT, IQ_INT1, IQ_MEM, IQ_STD, IQ_FP};
  uint32_t cn_pregs[LSU_LOAD_WB_WIDTH + ALU_NUM];
  int n_cn = 0;
  uint8_t cn_port_mask = 0;
  for (int p = 0; p < LSU_LOAD_WB_WIDTH; p++)
    if (in.lsu_awake->cancel[p].valid) {
      cn_pregs[n_cn++] = in.lsu_awake->cancel[p].preg;
      cn_port_mask |= static_cast<uint8_t>(1u << p);
    }
  const uint32_t rf_cn = in.exe2iss->rf_cancel_mask;
  // Pure-FF div_busy / fdiv_cnt / wb_busy_ / fp_wb_busy_ in issue(): both L1-spec cancel_valid and
  // RR-stage rf_cancel release multi-cycle reservations sequentially at T+1 in calc_latency_next().
  fast_cancel_raw_mask_ = 0;
  if (cn_port_mask != 0 || rf_cn != 0) {
    if (uint32_t fsm = fast_spec_mask_) {
      do {
        const int a = __builtin_ctz(fsm);
        fsm &= fsm - 1;
        const auto &fs = q_.fast_spec_q[a];
        const bool hit = ((fs.spec_mask & cn_port_mask) != 0) ||
                         (fs.rf_park && ((rf_cn & (1u << (IQ_ALU_PORT_BASE + a))) != 0));
        if (!fs.valid || !hit) continue;
        fast_cancel_raw_mask_ |= static_cast<uint8_t>(1u << a);
        if (in.rob_bcast->flush ||
            (in.dec_bcast->mispred && is_younger_rob(fs.rob_idx, fs.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag)))
          continue;
        cn_pregs[n_cn++] = fs.dest_preg;
        out.iss_awake.cancel[a].valid = true;
        out.iss_awake.cancel[a].preg = fs.dest_preg;
      } while (fsm);
    }
  }
  for (int qi : ORDER) {
    auto &q = iqs[qi];
    q.set_cancel(cn_pregs, n_cn, cn_port_mask, rf_cn);
    if (qi == IQ_INT) {
      q.in.exu_bank_busy_t1[0] = !wb_busy_.free(0, 1);
      q.in.exu_bank_busy_t1[1] = static_cast<bool>(in.exe2iss->div_wb_in2);
    } else if (qi == IQ_INT1) {
      q.in.exu_bank_busy_t1[0] = !wb_busy_.free(2, 1);
      q.in.exu_bank_busy_t1[1] = false;
    }
    if (qi == IQ_MEM) {
      const int demand = in.lsu_awake->rq_active + in.exe2iss->inflight_loads;
      const int ld_bgt = std::max(0, std::min(LSU_LDU_COUNT, (LSU_RQ_SIZE - 1) - demand));
      // Pre-select static per-bank split purely from registered ld_budget + 1-bit registered toggle
      // (ZERO cross-bank combinational dependency after select):
      //   4 -> (2,2), 3 -> (2,1)/(1,2), 2 -> (1,1), 1 -> (1,0)/(0,1), 0 -> (0,0) + ld_head_bypass.
      const int hi_bgt = (ld_bgt + 1) >> 1;
      const int lo_bgt = ld_bgt >> 1;
      q.in.ld_budget = ld_bgt;
      q.in.ld0_budget = q_.ld_bgt_tog ? lo_bgt : hi_bgt;
      q.in.ld1_budget = q_.ld_bgt_tog ? hi_bgt : lo_bgt;
      q.in.ld_head_bypass = (ld_bgt == 0) && (demand < LSU_RQ_SIZE) && static_cast<bool>(in.rob_bcast->head_incomplete_valid);
      q.in.ld_head_rob_idx = in.rob_bcast->head_incomplete_rob_idx;
    }
    q.in.issue_block = in.rob_bcast->flush || in.dec_bcast->mispred;
    q.comb_issue();
    for (int p = q.port_lo; p < q.port_hi; p++) {
      const auto &grant = q.out.issue_grants[p];
      if (!grant.valid) continue;
      { static const bool tr = std::getenv("ISSUE_TRACE") != nullptr;   // ISSUE_TRACE=1 (+ FPR_DUMP window): every grant (queue, port, rob, pc, op) and every woken physical register
        if (tr && trace_win::ok()) std::fprintf(stderr, "[GR] cyc=%lld q=%d port=%d rob=%d pc=%llx op=%d dest=p%d src1=p%d/%d src2=p%d/%d\n", (long long)sim_time, qi, p, (int)grant.uop->rob_idx, (unsigned long long)grant.uop->pc, (int)grant.uop.op,
                                             (int)grant.uop->dest_preg, (int)grant.uop->src1_preg, (int)grant.uop.src1_busy, (int)grant.uop->src2_preg, (int)grant.uop.src2_busy); }
      Assert(!out.iss2prf.iss_entry[p].valid);
      out.iss2prf.iss_entry[p].valid = true;
      out.iss2prf.iss_entry[p].uop = grant.uop;
      out.iss2prf.iss_entry[p].spec_mask = grant.spec_t1;
      out.iss2prf.iss_entry[p].src_byp = grant.src_byp;
      out.iss2prf.iss_entry[p].rf_park = grant.rf_park;
    }
  }
}

// Next state of the delayed wakeups (the edge): DIV/FP count down (cancelled/fired entries are dropped), the MUL pipeline shifts,
// and uops issued this cycle with a multi-cycle latency or unverified L1-spec wakeup enter tracking (updated in place on q_).
void Isu::calc_latency_next() {
  Regs &d = q_;   // updated in place
  d.ld_bgt_tog = !static_cast<bool>(d.ld_bgt_tog);
  uint8_t cn_port_mask = 0;
  for (int p = 0; p < LSU_LOAD_WB_WIDTH; p++)
    if (in.lsu_awake->cancel[p].valid) cn_port_mask |= static_cast<uint8_t>(1u << p);
  const uint32_t rf_cn = in.exe2iss->rf_cancel_mask;

  const auto &g1 = out.iss2prf.iss_entry[1];
  const bool div_iss = g1.valid && decode_uop_type(g1.uop.op) == UOP_DIV;
  const bool div_spec_cn = (d.div_spec_mask & cn_port_mask) != 0;
  const bool div_rf_cn = d.div_rf_park && ((rf_cn & (1u << 1)) != 0);
  Assert(!(d.div_busy && div_iss));
  if (div_iss) {
    d.div_busy = 1;
    d.div_rob_idx = g1.uop->rob_idx;
    d.div_rob_flag = g1.uop->rob_flag;
    d.div_spec_mask = g1.spec_mask;
    d.div_rf_park = g1.rf_park;
  } else if (d.div_busy && !div_spec_cn && !div_rf_cn && !in.exe2iss->div_wb_in2) {
    d.div_busy = 1;
    d.div_spec_mask = 0;
    d.div_rf_park = false;
  } else {
    d.div_busy = 0;
    d.div_rob_idx = 0;
    d.div_rob_flag = 0;
    d.div_spec_mask = 0;
    d.div_rf_park = false;
  }
  const int fp_last = ISSUE_WIDTH - 1;
  const auto &gf = out.iss2prf.iss_entry[fp_last];
  const bool fdiv_iss = gf.valid && decode_uop_type(gf.uop.op) == UOP_FDIV;
  const bool fdiv_spec_cn = (d.fdiv_spec_mask & cn_port_mask) != 0;
  const bool fdiv_rf_cn = d.fdiv_rf_park && ((rf_cn & (1u << fp_last)) != 0);
  Assert(!(d.fdiv_cnt > 0 && fdiv_iss));
  if (fdiv_iss) {
    d.fdiv_cnt = get_latency(UOP_FDIV, gf.uop->func7, gf.uop->is_word);
    d.fdiv_rob_idx = gf.uop->rob_idx;
    d.fdiv_rob_flag = gf.uop->rob_flag;
    d.fdiv_spec_mask = gf.spec_mask;
    d.fdiv_rf_park = gf.rf_park;
  } else if (d.fdiv_cnt > 1 && !fdiv_spec_cn && !fdiv_rf_cn) {
    d.fdiv_cnt = d.fdiv_cnt - 1;
    d.fdiv_spec_mask = 0;
    d.fdiv_rf_park = false;
  } else {
    d.fdiv_cnt = 0;
    d.fdiv_rob_idx = 0;
    d.fdiv_rob_flag = 0;
    d.fdiv_spec_mask = 0;
    d.fdiv_rf_park = false;
  }

  auto entry_cancelled = [&](uint8_t sm, uint8_t rp) -> bool {
    return ((sm & cn_port_mask) != 0) || (rp != 0 && ((rf_cn & (1u << (rp - 1))) != 0));
  };

  uint32_t next_fp_mask = 0;
  if (uint32_t fm = fp_wake_mask_) {
    do {
      const int i = __builtin_ctz(fm);
      fm &= fm - 1;
      auto &slot = d.fp_wake_slots[i];
      if (slot.valid && slot.countdown > 0 && !entry_cancelled(slot.spec_mask, slot.rf_port)) {
        slot.countdown--;
        slot.spec_mask = 0;
        slot.rf_port = 0;
        next_fp_mask |= (1u << i);
      } else {
        slot = {};
      }
    } while (fm);
  }
  fp_wake_mask_ = next_fp_mask;

  if (uint32_t fsm = fast_spec_mask_) {
    do {
      const int a = __builtin_ctz(fsm);
      fsm &= fsm - 1;
      d.fast_spec_q[a] = {};
    } while (fsm);
    fast_spec_mask_ = 0;
  }
  if (uint32_t wbm = wb_spec_mask_) {
    do {
      const int p = __builtin_ctz(wbm);
      wbm &= wbm - 1;
      const auto &w = d.wb_spec_q[p];
      if (!in.rob_bcast->flush && w.valid && ((w.spec_mask & cn_port_mask) != 0)) {
        if (w.has_wb) wb_busy_.busy[p][w.wb_slot] = 0;
        if (w.has_fpwb) fp_wb_busy_.release(w.wb_slot);
      }
      d.wb_spec_q[p] = {};
    } while (wbm);
    wb_spec_mask_ = 0;
  }
  if (uint32_t wrm = wb_rf_mask_) {
    do {
      const int p = __builtin_ctz(wrm);
      wrm &= wrm - 1;
      const auto &w = d.wb_rf_q[p];
      if (!in.rob_bcast->flush && w.valid && ((rf_cn & (1u << p)) != 0) && ((w.spec_mask & cn_port_mask) == 0)) {
        if (w.has_wb) wb_busy_.busy[p][w.wb_slot] = 0;
        if (w.has_fpwb) fp_wb_busy_.release(w.wb_slot);
      }
      d.wb_rf_q[p] = {};
    } while (wrm);
    wb_rf_mask_ = 0;
  }

  if (mul_wake_active_) {
    bool any_mul = false;
    if (MUL_MAX_LATENCY > 1) {
      for (int stage = ISU_MUL_WAKE_DEPTH - 1; stage >= 1; stage--)
        for (int s = 0; s < ISU_MUL_WAKE_SLOT_NUM; s++) {
          const auto &src = d.mul_wake_pipe[stage - 1][s];
          if (src.valid && !entry_cancelled(src.spec_mask, src.rf_port)) {
            d.mul_wake_pipe[stage][s] = src;
            d.mul_wake_pipe[stage][s].spec_mask = 0;
            d.mul_wake_pipe[stage][s].rf_port = 0;
            any_mul = true;
          } else {
            d.mul_wake_pipe[stage][s] = {};
          }
        }
      for (int s = 0; s < ISU_MUL_WAKE_SLOT_NUM; s++) d.mul_wake_pipe[0][s] = {};
    } else {
      for (auto &stage : d.mul_wake_pipe) for (auto &e : stage) e = {};
    }
    mul_wake_active_ = any_mul;
  }

  static const auto alu_k_of_port = []() {
    std::array<int, ISSUE_WIDTH> m{};
    int k = 0;
    for (int i = 0; i < ISSUE_WIDTH; i++) m[i] = ((get_port_capability(i) & OP_MASK_ALU) != 0) ? k++ : -1;
    return m;
  }();
  const int fast_base_n = LSU_LOAD_WB_WIDTH + count_ports_with_mask(OP_MASK_MUL) + count_ports_with_mask(OP_MASK_DIV);
  for (int a = 0; a < ALU_NUM; a++) {
    const auto &fw = out.iss_awake.wake[fast_base_n + a];
    d.fast_prev_q[a].valid = (!in.rob_bcast->flush) && fw.valid;
    d.fast_prev_q[a].preg = (!in.rob_bcast->flush) ? fw.preg : 0;
  }

  for (int i = 0; i < ISSUE_WIDTH; i++) {
    const auto &inst = out.iss2prf.iss_entry[i];
    if (!inst.valid) continue;
    const int my_alu_k = alu_k_of_port[i];
    const UopType op = decode_uop_type(inst.uop.op);
    const int lat = get_latency(op, inst.uop->func7, inst.uop->is_word);
    if (inst.spec_mask != 0) {
      const int off = (op == UOP_FDIV) ? lat + 1 : lat;
      auto &w = d.wb_spec_q[i];
      w.valid = true;
      w.spec_mask = inst.spec_mask;
      w.wb_slot = static_cast<uint8_t>((sim_time + off) & (WbBusy::kRing - 1));
      w.has_wb = (op != UOP_DIV);
      w.has_fpwb = inst.uop.dest_en && inst.uop->dest_fp &&
                   (op == UOP_FMA || op == UOP_FMISC || op == UOP_FDIV || op == UOP_I2F);
      wb_spec_mask_ |= (1u << i);
    }
    if (inst.rf_park && i >= IQ_FP_PORT_BASE) {
      const int off = (op == UOP_FDIV) ? lat + 1 : lat;
      auto &w = d.wb_rf_q[i];
      w.valid = true;
      w.spec_mask = inst.spec_mask;
      w.wb_slot = static_cast<uint8_t>((sim_time + off) & (WbBusy::kRing - 1));
      w.has_wb = true;
      w.has_fpwb = inst.uop.dest_en && inst.uop->dest_fp &&
                   (op == UOP_FMA || op == UOP_FMISC || op == UOP_FDIV || op == UOP_I2F);
      wb_rf_mask_ |= (1u << i);
    }
    if (!inst.uop.dest_en) continue;
    auto put = [&](auto &e, int countdown) {
      e.valid = true;
      e.spec_mask = inst.spec_mask;
      e.dest_preg = inst.uop->dest_preg;
      e.rob_idx = inst.uop->rob_idx;
      e.rob_flag = inst.uop->rob_flag;
      if constexpr (requires { e.countdown; }) e.countdown = countdown;
      if constexpr (requires { e.rf_port; }) e.rf_port = inst.rf_park ? static_cast<uint8_t>(i + 1) : 0;
      if constexpr (requires { e.rf_park; }) e.rf_park = inst.rf_park;
    };
    if (lat <= 1) {
      if ((inst.spec_mask != 0 || inst.rf_park) && op != UOP_LOAD && op != UOP_STA && my_alu_k >= 0) {
        put(d.fast_spec_q[my_alu_k], 0);
        fast_spec_mask_ |= (1u << my_alu_k);
      }
      continue;
    }
    auto free_slot = [&](auto &slots, int countdown) {
      for (auto &e : slots)
        if (!e.valid) { put(e, countdown); return true; }
      return false;
    };
    bool ok = true;  // the placement must not sit inside Assert (it has to run in every build)
    if (op == UOP_MUL) {
      ok = MUL_MAX_LATENCY > 1 && free_slot(d.mul_wake_pipe[0], 0);
      if (ok) mul_wake_active_ = true;
    } else if (op == UOP_DIV) ok = true;   // woken dynamically by Exu::ready() one cycle before completion
    else if (op == UOP_FMA || op == UOP_FMISC || op == UOP_FDIV || op == UOP_I2F) {
      ok = false;
      for (int s = 0; s < ISU_FP_WAKE_SLOT_NUM; s++) {
        if (!d.fp_wake_slots[s].valid) { put(d.fp_wake_slots[s], lat - 1); fp_wake_mask_ |= (1u << s); ok = true; break; }
      }
    }
    Assert(ok && "delayed-wakeup slots full");
  }
}

// Gather every wakeup source onto its own broadcast channel (so write-backs never collide) and wake the queues:
// load write-backs (slow), DIV/FP countdown reaching zero and the last MUL stage (delayed), and uops issued this
// cycle with single-cycle latency (fast, ALU ports only).
void Isu::awake() {
  const Regs &q = q_;
  auto &bus = out.iss_awake.wake;
  for (int i = 0; i < WAKE_CH_ALL; i++) {
    bus[i].valid = false;
    bus[i].preg = 0;
  }
  const int lsu_base = 0;
  const int mul_base = lsu_base + LSU_LOAD_WB_WIDTH;
  const int div_base = mul_base + count_ports_with_mask(OP_MASK_MUL);
  const int fast_base = div_base + count_ports_with_mask(OP_MASK_DIV);
  auto drive = [&](int ch, uint32_t preg, const char *collision) {
    Assert(!bus[ch].valid && collision);
    bus[ch].valid = true;
    bus[ch].preg = preg;
  };

  static const auto fast_ch = [](int next_fast) {   // the fast channel of each ALU port (a constant of the configuration)
    std::array<int, ISSUE_WIDTH> f{};
    for (int i = 0; i < ISSUE_WIDTH; i++) f[i] = (get_port_capability(i) & OP_MASK_ALU) ? next_fast++ : -1;
    return f;
  }(fast_base);

  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++)
    if (in.prf_awake->wake[i].valid) {
      bus[lsu_base + i].valid = true;
      bus[lsu_base + i].preg = in.prf_awake->wake[i].preg;
    }
  if (in.exe2iss->div_wake_valid) drive(div_base, in.exe2iss->div_wake_preg, "Delayed writeback collision");
  uint8_t cn_port_mask = 0;
  for (int p = 0; p < LSU_LOAD_WB_WIDTH; p++)
    if (in.lsu_awake->cancel[p].valid) cn_port_mask |= static_cast<uint8_t>(1u << p);
  const uint32_t rf_cn = in.exe2iss->rf_cancel_mask;
  auto entry_cancelled = [&](uint8_t sm, uint8_t rp) -> bool {
    return ((sm & cn_port_mask) != 0) || (rp != 0 && ((rf_cn & (1u << (rp - 1))) != 0));
  };
  if (uint32_t fm = fp_wake_mask_) {  // the FP slots fire on the FPW_CH channels after the fast ones, in slot order
    int ch = fast_base + ALU_NUM;
    do {
      const int i = __builtin_ctz(fm);
      fm &= fm - 1;
      if (q.fp_wake_slots[i].valid && q.fp_wake_slots[i].countdown == 0 &&
          !entry_cancelled(q.fp_wake_slots[i].spec_mask, q.fp_wake_slots[i].rf_port)) {
        Assert(ch < fast_base + ALU_NUM + FPW_CH && "more FP wake-ups in one cycle than channels");
        drive(ch++, q.fp_wake_slots[i].dest_preg, "Delayed writeback collision");
      }
    } while (fm);
  }
  if (MUL_MAX_LATENCY > 1 && mul_wake_active_)
    for (int i = 0; i < ISU_MUL_WAKE_SLOT_NUM; i++) {
      const auto &me = q.mul_wake_pipe[ISU_MUL_WAKE_DEPTH - 1][i];
      if (me.valid && !entry_cancelled(me.spec_mask, me.rf_port))
        drive(mul_base + i, me.dest_preg, "Delayed writeback collision");
    }
  for (int i = 0; i < ISSUE_WIDTH; i++) {
    const auto &e = out.iss2prf.iss_entry[i];
    if (!(e.valid && e.uop.dest_en)) continue;
    const UopType op = decode_uop_type(e.uop.op);
    if (get_latency(op, e.uop->func7, e.uop->is_word) <= 1 && op != UOP_LOAD && op != UOP_STA && fast_ch[i] != -1)
      drive(fast_ch[i], e.uop->dest_preg, "Fast writeback collision");
  }

  {  // LSU channels after the fast ones ([p] L1 spec, [LD+p] L3, [2*LD+p] L2b STLF / L2a fallback, [3*LD..+1] V2 WBP)
    const int early_base = MAX_WAKEUP_PORTS;  // config.h channels first
    for (int i = 0; i < LSU_EARLY_WAKE_PORTS; i++)
      if (in.lsu_awake->wake[i].valid) {
        bus[early_base + i].valid = true;
        bus[early_base + i].preg = in.lsu_awake->wake[i].preg;
      }
  }
  uint32_t woken[WAKE_CH_ALL + ALU_NUM];
  uint8_t woken_spec[WAKE_CH_ALL + ALU_NUM];
  uint8_t woken_exu_byp[WAKE_CH_ALL + ALU_NUM];
  int n_woken = 0;
  const uint64_t ep = ++out.iss_awake.epoch;
  const uint64_t eb_ep = ++exu_byp_epoch_;
  const int mul_end = mul_base + count_ports_with_mask(OP_MASK_MUL);
  const int fast_end = fast_base + ALU_NUM;
  for (int i = 0; i < WAKE_CH_ALL; i++)
    if (bus[i].valid) {
      uint8_t sm = 0;
      if (i >= MAX_WAKEUP_PORTS && i < MAX_WAKEUP_PORTS + LSU_LOAD_WB_WIDTH) {
        const int lp = i - MAX_WAKEUP_PORTS;
        if (in.lsu_awake->spec_l1_mask & (1u << lp)) sm = static_cast<uint8_t>(1u << lp);
      }
      const bool is_fast = (i >= fast_base && i < fast_end);
      const bool is_mul = (i >= mul_base && i < mul_end);
      const uint8_t eb = (is_mul || is_fast) ? 1u : 0u;
      woken[n_woken] = bus[i].preg;
      woken_spec[n_woken] = sm;
      woken_exu_byp[n_woken++] = eb;
      if (bus[i].preg < TAG_NUM) {
        out.iss_awake.woke_at[bus[i].preg] = ep;
        if (!is_fast) out.iss_awake.woke_enq_at[bus[i].preg] = ep;
      }
      if (is_mul && bus[i].preg != 0 && bus[i].preg < PRF_NUM) {
        exu_byp_enq_at_[bus[i].preg] = eb_ep;
      }
    }
  // 1-cycle registered ALU fast wakeups (cancelled if fast_cancel_raw) wake stored slots
  // that skipped same-cycle fast wakeup on enqueue (Kunminghu EnqEntry delayed wakeup).
  for (int a = 0; a < ALU_NUM; a++) {
    if (!q.fast_prev_q[a].valid || (fast_cancel_raw_mask_ & (1u << a))) continue;
    const uint32_t preg = q.fast_prev_q[a].preg;
    woken[n_woken] = preg;
    woken_spec[n_woken] = 0;
    woken_exu_byp[n_woken++] = 0;
    if (preg < TAG_NUM) out.iss_awake.woke_enq_at[preg] = ep;
  }
  { static const bool tr = std::getenv("ISSUE_TRACE") != nullptr;
    if (tr && trace_win::ok() && n_woken) { std::fprintf(stderr, "[WK] cyc=%lld p:", (long long)sim_time); for (int i = 0; i < n_woken; i++) std::fprintf(stderr, " %u", woken[i]); std::fprintf(stderr, "\n"); } }
  for (auto &q : iqs) q.set_wakeup(woken, n_woken, woken_spec, woken_exu_byp);   // (applied at the edge)
}

// Flush / mispredict / branch-resolve handling for the queues (their inputs; applied by their seq) and the delayed wakeups. A flush empties everything,
// a mispredict kills the wakeups of squashed uops, and resolved branches free their mask bit in the survivors.
void Isu::flush() {
  const bool flush_all = in.rob_bcast->flush;
  const bool flush_br = !flush_all && in.dec_bcast->mispred;
  const auto r_idx = in.dec_bcast->redirect_rob_idx;
  const auto r_flag = in.dec_bcast->redirect_rob_flag;

  for (auto &q : iqs) {
    q.in.flush_all = flush_all;
    q.in.flush_br = flush_br;
    q.in.flush_rob_idx = r_idx;
    q.in.flush_rob_flag = r_flag;
  }
  if (flush_all) {
    clear_wake_state();
  } else if (in.dec_bcast->mispred) {
    if (mul_wake_active_) {
      bool any_mul = false;
      for (auto &stage : q_.mul_wake_pipe) for (auto &e : stage) {
        if (e.valid && is_younger_rob(e.rob_idx, e.rob_flag, r_idx, r_flag)) e = {};
        if (e.valid) any_mul = true;
      }
      mul_wake_active_ = any_mul;
    }
    if (uint32_t fm = fp_wake_mask_) {
      do {
        const int s = __builtin_ctz(fm);
        fm &= fm - 1;
        auto &e = q_.fp_wake_slots[s];
        if (e.valid && is_younger_rob(e.rob_idx, e.rob_flag, r_idx, r_flag)) {
          e = {};
          fp_wake_mask_ &= ~(1u << s);
        }
      } while (fm);
    }
    if (uint32_t fsm = fast_spec_mask_) {
      do {
        const int a = __builtin_ctz(fsm);
        fsm &= fsm - 1;
        auto &e = q_.fast_spec_q[a];
        if (e.valid && is_younger_rob(e.rob_idx, e.rob_flag, r_idx, r_flag)) {
          e = {};
          fast_spec_mask_ &= ~(1u << a);
        }
      } while (fsm);
    }
    if (q_.div_busy && is_younger_rob(q_.div_rob_idx, q_.div_rob_flag, r_idx, r_flag)) {
      q_.div_busy = 0;
      q_.div_rob_idx = 0;
      q_.div_rob_flag = 0;
      q_.div_spec_mask = 0;
      q_.div_rf_park = false;
    }
    if (q_.fdiv_cnt > 0 && is_younger_rob(q_.fdiv_rob_idx, q_.fdiv_rob_flag, r_idx, r_flag)) {
      q_.fdiv_cnt = 0;
      q_.fdiv_rob_idx = 0;
      q_.fdiv_rob_flag = 0;
      q_.fdiv_spec_mask = 0;
      q_.fdiv_rf_park = false;
    }
  }
}

// The clock edge: the delayed wakeups, the dispatch requests into the queues (with this cycle's wake-ups applied), the
// flush / branch clear; then each queue's own edge.
void Isu::seq() {
  calc_latency_next();
  enq();
  flush();
  for (auto &iq : iqs) iq.seq();
}

// free slots, select and issue, the wakeup bus
void Isu::comb_issue() {
  ready();
  issue();
  awake();
}
