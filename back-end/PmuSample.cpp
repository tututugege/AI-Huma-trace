// PMU (EXP-013): builds one cycle of the event bus from the signals the modules already drive. Everything here only
// reads; it runs after comb_stage_fire_and_recover(), when the handshakes of the cycle are final.
#include <cstdlib>
#include <cstdio>
#include "BackTop.h"
#include "PfStats.h"
#include "Pmu.h"
#include "BackPorts.h"
#include "config.h"
#include "util.h"
#include "DseCap.h"

// The DECODE_WIDTH dispatch slots, each in exactly one bucket (the identity checked in Pmu::accumulate):
//   fired -> FIRE;  killed by a flush/mispredict -> KILLED;  blocked by the backend -> BE_<cause>;  empty -> FE_*.
// As in Intel's top-down method, once a valid slot is blocked all slots from it on are backend-bound (even the empty
// ones: the frontend could not have been used), and the cause is the first resource that stopped it.
void Dispatch::pmu_slots(Pmu &p, bool recovering, bool recovering_by_flush, int &be_slots) const {
  const Regs &q = q_;
  // Map IQType (INT=0, MEM=1, STD=2, FP=3, INT1=4) to PMU IQ slot (INT=0, MEM=1, STD=2, BR=3[unused], FP=4)
  static constexpr int kIqPmuSlot[IQ_NUM] = {0, 1, 2, 4, 0};
  for (int iq = 0; iq < IQ_NUM; iq++)  // entries in use = size - free (free_slots is what the IQ reports to dispatch); IQ_INT1 counts with IQ_INT
    p.add(static_cast<PmuEvent>(PMU_OCC_IQ_INT + kIqPmuSlot[iq]), dse_iq_cap(iq, GLOBAL_IQ_CONFIG[iq].size) - in.iss2dis->ready_num[iq]);
  const bool kill = in.rob_bcast->flush || in.dec_bcast->mispred;
  const bool recov = recovering || kill;
  const bool by_flush = kill ? static_cast<bool>(in.rob_bcast->flush) : recovering_by_flush;
  bool blocked = false, fired_before = false;
  PmuEvent cause = PMU_SLOT_BE_SERIAL;
  int iq_sub = -1;  // sub-event of an IQ stall
  be_slots = 0;
  uint32_t c_slots = 0, c_iq_full = 0, c_iq_sub = 0, c_fe_empty = 0, c_fe_sub = 0;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    if (out.dis2rob.dis_fire[i]) {
      p.add(PMU_SLOT_FIRE);
      c_slots++;
      fired_before = true;
      if (is_eliminated_move(q.inst_r[i])) {
        p.add(PMU_MOVE_ELIMINATED);
        if (q.inst_r[i]->src1_areg == 0) p.add(PMU_ZERO_IDIOM_ELIM);
      }
      continue;
    }
    if (!blocked && q.inst_valid[i] && kill) { p.add(PMU_SLOT_KILLED); c_slots++; continue; }
    if (!blocked && q.inst_valid[i]) {  // first slot the backend did not take: find out why
      blocked = true;
      const InstType type = decode_inst_type(q.inst_r[i]->type);
      const bool serial = (is_CSR(type) || type == AMO) && (!in.rob2dis->empty || fired_before);
      if (in.rob2dis->stall) cause = PMU_SLOT_BE_FLUSH_WAIT;
      else if (!in.rob2dis->ready) cause = PMU_SLOT_BE_ROB_FULL;
      else if (serial) cause = PMU_SLOT_BE_SERIAL;
      else if (!out.dis2rob.valid[i] && is_load(q.inst_r[i]) && !iq_blk_width[i]) cause = PMU_SLOT_BE_LDQ_FULL;
      else if (!out.dis2rob.valid[i] && is_store(q.inst_r[i])) cause = PMU_SLOT_BE_STQ_FULL;
      else if (!fit_[i] || iq_blk_width[i]) cause = PMU_SLOT_BE_IQ_FULL;
      else cause = PMU_SLOT_BE_SERIAL;  // behind an exclusive instruction (AMO/WFI) that fired this cycle
      if (cause == PMU_SLOT_BE_IQ_FULL && iq_blk[i] >= 0)
        iq_sub = (iq_blk_width[i] ? PMU_SLOT_BE_IQ_WIDTH_INT : PMU_SLOT_BE_IQ_SPACE_INT) + kIqPmuSlot[iq_blk[i]];
    }
    if (blocked) {
      p.add(cause);
      c_slots++;
      if (cause == PMU_SLOT_BE_IQ_FULL) {
        c_iq_full++;
        if (iq_sub >= 0) { p.add(static_cast<PmuEvent>(iq_sub)); c_iq_sub++; }
      }
      be_slots++;
      continue;
    }
    // an empty slot (no valid instruction, nothing blocked): recovery bubble, else a rename / IDU stall on a backend resource
    // (top-down: Backend Bound), else a frontend cause
    p.add(PMU_SLOT_FE_EMPTY);
    c_slots++;
    c_fe_empty++;
    c_fe_sub++;
    if (recov) p.add(by_flush ? PMU_SLOT_FE_RECOV_FLUSH : PMU_SLOT_FE_RECOV_MISPRED);
    else if (g_pmu_back.ren_rob_full) p.add(PMU_SLOT_REN_ROBFULL);
    else if (g_pmu_back.ren_no_preg) p.add(PMU_SLOT_REN_NOPREG);
    else if (g_pmu_back.idu_no_brtag) p.add(PMU_SLOT_IDU_NOBRTAG);
    else if (g_pmu_front.icache_miss_busy) p.add(PMU_SLOT_FE_ICACHE);
    else if (g_pmu_front.itlb_miss) p.add(PMU_SLOT_FE_ITLB);
    else p.add(PMU_SLOT_FE_OTHER);
  }
  if (c_slots != DECODE_WIDTH) p.identity_violations++;
  if (c_iq_sub != c_iq_full) p.identity_violations++;
  if (c_fe_empty != c_fe_sub) p.identity_violations++;
}

// Issue grants refused after select (EXP-046).
static void pmu_issue_refusals(Pmu &p) {
  static const PmuEvent REF[4] = {PMU_ISS_REF_FU, PMU_ISS_REF_WB, PMU_ISS_REF_FPWB, PMU_ISS_REF_AGU};
  static const PmuEvent LOST[4] = {PMU_ISS_LOST_FU, PMU_ISS_LOST_WB, PMU_ISS_LOST_FPWB, PMU_ISS_LOST_AGU};
  for (int k = 0; k < 4; k++) {
    if (g_pmu_back.iss_ref[k]) p.add(REF[k], g_pmu_back.iss_ref[k]);
    if (g_pmu_back.iss_lost[k]) p.add(LOST[k], g_pmu_back.iss_lost[k]);
  }
}

void BackTop::pmu_sample() {
  Pmu &p = ctx->perf.pmu;
  if (!p.enabled || (ctx->is_ckpt && !ctx->perf.perf_start)) return;  // checkpoints: only the measurement window
  p.add(PMU_CYCLES);
  if (exu->out.exe2iss.rf_cancel_mask)
    p.add(PMU_PRF_BANK_CANCEL, static_cast<unsigned>(__builtin_popcount(exu->out.exe2iss.rf_cancel_mask)));
  pmu_issue_refusals(p);

  // ---- slots ----
  int be_slots = 0;
  dis->pmu_slots(p, p.recovering, p.recov_by_flush, be_slots);
  p.add(PMU_SLOT_BE, be_slots);
  int rob_occ = 0;
  const Uop *head_ptr = rob->pmu_head_incomplete_ptr(rob_occ);
  const bool head_found = (head_ptr != nullptr);

  // ---- commit ----
  int committed = 0;
  const bool no_commit = rob->out.rob_bcast.interrupt || rob->out.rob_bcast.flush_self;
  if (!no_commit) {
    for (int i = 0; i < COMMIT_WIDTH; i++) {
      const auto &ce = rob->out.rob_commit.commit_entry[i];
      if (!ce.valid) continue;
      committed++;
      const Uop &u = ce.uop;
      const InstType t = decode_inst_type(u->type);
      const bool is_ret = u->tma.is_ret;
      if (t == LOAD || t == AMO) p.add(PMU_COMMIT_LOAD);
      if (t == STORE || t == AMO) p.add(PMU_COMMIT_STORE);
      if (t == BR) p.add(PMU_COMMIT_BRANCH);
      if (t == JAL || t == JALR) p.add(PMU_COMMIT_JUMP);
      if (is_ret) p.add(PMU_COMMIT_RET);
      if (u.mispred) p.add(t == BR ? PMU_COMMIT_MISPRED_BR : is_ret ? PMU_COMMIT_MISPRED_RET : PMU_COMMIT_MISPRED_JALR);
      if (p.pcprof) {
        PmuPcStat &s = p.pc_stat[u->dbg.pc];
        s.commits++;
        s.type = static_cast<uint8_t>(t);
        s.mispreds += u.mispred ? 1 : 0;
      }
    }
  }
  p.add(PMU_INSTRET, committed);
  if (committed == 0) p.add(PMU_CYC_COMMIT_ZERO);
  if (committed == COMMIT_WIDTH) p.add(PMU_CYC_COMMIT_FULL);

  // ---- head-of-ROB view of the backend-stalled slots (and the per-PC blame) ----
  if (be_slots > 0) {
    const bool mem = head_found && rob->out.rob2dis.tma.head_is_memory, miss = head_found && rob->out.rob2dis.tma.head_is_miss;
    p.add(miss ? PMU_SLOT_BE_HEAD_MISS : mem ? PMU_SLOT_BE_HEAD_MEM : head_found ? PMU_SLOT_BE_HEAD_CORE : PMU_SLOT_BE_HEAD_DONE, be_slots);
  }
  if (p.pcprof && head_found && committed < COMMIT_WIDTH) {
    PmuPcStat &s = p.pc_stat[(*head_ptr)->dbg.pc];
    s.head_cycles++;
    s.head_miss_cycles += rob->out.rob2dis.tma.head_is_miss ? 1 : 0;
    s.stall_slots += be_slots;
    s.type = static_cast<uint8_t>(decode_inst_type((*head_ptr)->type));
  }

  // ---- control flow / recovery ----
  if (idu->out.dec_bcast.mispred) p.add(PMU_BR_MISPRED);
  if (rob->out.rob_bcast.flush)
    p.add((rob->out.rob_bcast.exception || ctx->exit_reason == ExitReason::EBREAK) ? PMU_FLUSH_EXCEPTION : PMU_FLUSH_OTHER);
  if (p.recovering) p.add(PMU_CYC_RECOVERING);
  // recovery state for the next cycle: a redirect starts it, the first valid instruction in the dispatch stage ends it
  bool any_valid = false;
  for (int i = 0; i < DECODE_WIDTH; i++) any_valid |= static_cast<bool>(dis->q().inst_valid[i]);
  if (rob->out.rob_bcast.flush || idu->out.dec_bcast.mispred) {
    p.recovering = true;
    p.recov_by_flush = rob->out.rob_bcast.flush;
  } else if (any_valid) {
    p.recovering = false;
  }

  // ---- frontend ----
  if (g_pmu_front.feo_ready) {
    p.add(PMU_FEO_CYC);
    if (g_pmu_front.feo_n > 0) { p.add(PMU_FEO_GROUPS); p.add(PMU_FEO_INSTS, g_pmu_front.feo_n); }
    if (g_pmu_front.feo_cause) p.add(static_cast<PmuEvent>(g_pmu_front.feo_cause), FETCH_WIDTH - g_pmu_front.feo_n);
  }
  if (g_pmu_front.icache_req_fire) p.add(PMU_ICACHE_ACCESS);
  if (g_pmu_front.icache_miss_issue) p.add(PMU_ICACHE_MISS);
  if (g_pmu_front.icache_miss_busy) p.add(PMU_CYC_ICACHE_MISS_BUSY);
  if (g_pmu_front.itlb_access) p.add(PMU_ITLB_ACCESS);
  if (g_pmu_front.itlb_miss) p.add(PMU_ITLB_MISS);

  // ---- memory ----
  static uint64_t prev_hit = 0, prev_miss = 0, prev_issued = 0, prev_useful = 0, prev_late = 0;
  const PfStats &pf = g_pf_stats;
  p.add(PMU_DC_LD_HIT, pf.demand_hit - prev_hit);
  p.add(PMU_DC_LD_MISS, pf.demand_miss - prev_miss);
  p.add(PMU_PF_ISSUED, pf.issued - prev_issued);
  p.add(PMU_PF_USEFUL, pf.useful - prev_useful);
  p.add(PMU_PF_LATE, pf.late - prev_late);
  prev_hit = pf.demand_hit; prev_miss = pf.demand_miss; prev_issued = pf.issued; prev_useful = pf.useful; prev_late = pf.late;
  const unsigned outstanding = static_cast<unsigned>(lsu->out.lsu2rob.tma.miss_mask.count());
  p.add(PMU_DC_LD_MISS_OUT, outstanding);
  if (outstanding) p.add(PMU_CYC_LD_MISS_OUT);
  if (rob->out.rob_bcast.flush && rob->out.rob_bcast.flush_self) p.add(PMU_MDP_VIOLATION);
  if (g_pmu_back.mdp_wait_cycles) p.add(PMU_MDP_WAIT_CYCLES, g_pmu_back.mdp_wait_cycles);
  if (g_pmu_back.mdp_false_wait) p.add(PMU_MDP_FALSE_WAIT, g_pmu_back.mdp_false_wait);

  // ---- occupancy ----
  const int ldq_occ = g_dse.ldq - static_cast<int>(lsu->out.lsu2dis.ldq_free), stq_occ = g_dse.stq - static_cast<int>(lsu->out.lsu2dis.stq_free);
  p.add(PMU_OCC_ROB, rob_occ);
  p.add(PMU_OCC_LDQ, ldq_occ);
  p.add(PMU_OCC_STQ, stq_occ);

  // ---- histograms (model-only) ----
  p.h_commit[committed]++;
  p.h_rob[std::min(16, rob_occ * 16 / ROB_NUM)]++;
  p.h_ldq[std::min(16, ldq_occ * 16 / LDQ_SIZE)]++;
  p.h_stq[std::min(16, stq_occ * 16 / STQ_SIZE)]++;
  p.h_mlp[std::min<unsigned>(LDQ_SIZE, outstanding)]++;

  p.finish_cycle();
}

// Unconditional 20-event HPM bus for Zihpm + Sscofpmf (mirrors RTL pmu_ev_core.sv + registered dcache_s2_ld).
// Runs every cycle regardless of PMU=1 so architectural mhpmcounter3..10 always see real hardware events.
void BackTop::hpm_sample(uint8_t dc_ld_hit_q, uint8_t dc_ld_miss_q) {
  hpm_bus = {};
  const bool no_commit = rob->out.rob_bcast.interrupt || rob->out.rob_bcast.flush_self || rob->out.rob_bcast.exception;
  uint8_t n_ret = 0, n_ld = 0, n_st = 0, n_br = 0, n_jmp = 0;
  if (!no_commit) {
    for (int i = 0; i < COMMIT_WIDTH; i++) {
      const auto &ce = rob->out.rob_commit.commit_entry[i];
      if (!ce.valid) continue;
      n_ret++;
      const InstType t = decode_inst_type(ce.uop->type);
      if (t == LOAD || t == AMO) n_ld++;
      if (t == STORE || t == AMO) n_st++;
      if (t == BR) n_br++;
      if (t == JAL || t == JALR) n_jmp++;
    }
  }
  const bool disp_flush = static_cast<bool>(rob->out.rob_bcast_d.flush);
  const bool br_misp = static_cast<bool>(idu->out.dec_bcast.mispred);
  const bool kill = disp_flush || br_misp;
  uint8_t n_fire = 0, n_killed = 0, n_blocked = 0, n_empty = 0;
  bool blk = false;
  bool any_slot_valid = false;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    const bool sv = static_cast<bool>(dis->q().inst_valid[i]);
    const bool sf = static_cast<bool>(dis->out.dis2rob.dis_fire[i]);
    any_slot_valid |= sv;
    if (sf) {
      n_fire++;
    } else if (!kill && (blk || sv)) {
      blk = true;
      n_blocked++;
    } else if (kill && sv) {
      n_killed++;
    } else {
      n_empty++;
    }
  }
  const bool recov_now = hpm_recov_q || kill;
  const bool recov_by_flush = kill ? disp_flush : hpm_recov_flush_q;

  hpm_bus.ev[PMU_CYCLES] = 1;
  hpm_bus.ev[PMU_INSTRET] = n_ret;
  hpm_bus.ev[PMU_COMMIT_LOAD] = n_ld;
  hpm_bus.ev[PMU_COMMIT_STORE] = n_st;
  hpm_bus.ev[PMU_COMMIT_BRANCH] = n_br;
  hpm_bus.ev[PMU_COMMIT_JUMP] = n_jmp;
  hpm_bus.ev[PMU_CYC_COMMIT_ZERO] = (n_ret == 0) ? 1 : 0;
  hpm_bus.ev[PMU_CYC_COMMIT_FULL] = (n_ret == COMMIT_WIDTH) ? 1 : 0;
  hpm_bus.ev[PMU_SLOT_FIRE] = n_fire;
  hpm_bus.ev[PMU_SLOT_KILLED] = n_killed;
  hpm_bus.ev[PMU_SLOT_FE_EMPTY] = n_empty;
  if (recov_now) {
    hpm_bus.ev[PMU_SLOT_FE_RECOV_FLUSH] = recov_by_flush ? n_empty : 0;
    hpm_bus.ev[PMU_SLOT_FE_RECOV_MISPRED] = recov_by_flush ? 0 : n_empty;
  }
  hpm_bus.ev[PMU_SLOT_BE] = n_blocked;
  hpm_bus.ev[PMU_BR_MISPRED] = br_misp ? 1 : 0;
  hpm_bus.ev[PMU_FLUSH_EXCEPTION] = (rob->out.rob_bcast.flush && rob->out.rob_bcast.exception) ? 1 : 0;
  hpm_bus.ev[PMU_FLUSH_OTHER] = (rob->out.rob_bcast.flush && !rob->out.rob_bcast.exception) ? 1 : 0;
  hpm_bus.ev[PMU_CYC_RECOVERING] = hpm_recov_q ? 1 : 0;
  hpm_bus.ev[PMU_DC_LD_HIT] = dc_ld_hit_q;
  hpm_bus.ev[PMU_DC_LD_MISS] = dc_ld_miss_q;

  // Update recovery state FF (exact mirror of RTL pmu_ev_core.sv)
  if (rob->out.rob_bcast.flush || br_misp) {
    hpm_recov_q = true;
    hpm_recov_flush_q = static_cast<bool>(rob->out.rob_bcast.flush);
  } else if (any_slot_valid) {
    hpm_recov_q = false;
  }
}
