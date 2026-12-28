// The staged LSU: translate phase functions (see RealLsuPipe.cpp, docs/archive/LSU_PIPE.md).
#include "PfStats.h"
#include "LsuPipeInternal.h"
#include "AguPorts.h"
#include "trace_win.h"

// ---------------------------------------------------------------------------------------------------------------
// AGU arrivals: STD write, STA (va), load (L1 input)
// ---------------------------------------------------------------------------------------------------------------
extern uint64_t g_dbg_cycle;
static bool lsutr_on() { return trace_win::robtr_ok(g_dbg_cycle); }
void RealLsu::exe2lsu() {
  const ExeLsuIO &x = (*in.exe2lsu);
  const bool amo_active = (pcur_.amo_st != AMO_IDLE);
  for (int i = 0; i < LSU_SDU_COUNT; i++) {
    if (!x.sdu_req[i].valid) continue;
    const MicroOp &inst = x.sdu_req[i].uop;
    if (inst->stq_idx >= STQ_SIZE) continue;
    if (amo_active && inst->stq_idx == pcur_.amo_stq) {
      if (pcur_.amo_st == AMO_WAIT && inst->rob_idx == pcur_.amo_rob && inst->rob_flag == pcur_.amo_rob_flag) {
        pnxt.amo_rs2 = inst.result;
        pnxt.amo_rs2_v = 1;
      }
      continue;  // lp_amo captures raw rs2; keep sq[amo_stq].data_v == 0 until AMO_COMP writes post-ALU new_val
    }
    const PStq &er = pq_.stq.d(inst->stq_idx);
    if (lsutr_on()) std::fprintf(stderr, "LSUTR %llu STD stq=%d rob=%d/%d entry_rob=%d/%d %s\n", (unsigned long long)g_dbg_cycle, (int)inst->stq_idx, (int)inst->rob_idx, (int)inst->rob_flag, (int)er.rob_idx, (int)er.rob_flag, (er.rob_flag != inst->rob_flag || er.rob_idx != inst->rob_idx) ? "REJECT" : "ok");
    if (er.rob_flag != inst->rob_flag || er.rob_idx != inst->rob_idx) continue;
    PStq &e = pq_.stq.w(inst->stq_idx);
    e.data = inst.result;
    e.data_v = 1;
    pw.ev_data |= (stq_mask_t)1 << inst->stq_idx;
    if (e.pa_v && !e.wbp && !e.wbd) e.wbp = 1;
  }
  agu_raw_ = raw_ld_ = raw_st_ = 0;
  for (int p = 0; p < LSU_AGU_COUNT; p++) {
    if (!x.agu_req[p].raw) continue;   // raw: occupied, dead or not (fixed-slot L1)
    agu_raw_ |= 1u << p;
    if (x.agu_req[p].uop.op == UOP_LOAD) {
      Assert(agu::ld_can(p));
      raw_ld_ |= 1u << p;
    } else if (x.agu_req[p].uop.op == UOP_STA) {
      Assert(agu::st_can(p));
      raw_st_ |= 1u << agu::st_slot(p);
    }
  }
  int ns = 0;
  for (int p = 0; p < LSU_AGU_COUNT; p++) {
    if (!(x.agu_req[p].valid && x.agu_req[p].uop.op == UOP_STA)) continue;
    const MicroOp &inst = x.agu_req[p].uop;
    if (inst->stq_idx >= STQ_SIZE) continue;
    const PStq &er = pq_.stq.d(inst->stq_idx);
    if (lsutr_on()) std::fprintf(stderr, "LSUTR %llu STA stq=%d rob=%d/%d entry_rob=%d/%d %s\n", (unsigned long long)g_dbg_cycle, (int)inst->stq_idx, (int)inst->rob_idx, (int)inst->rob_flag, (int)er.rob_idx, (int)er.rob_flag, (er.rob_flag != inst->rob_flag || er.rob_idx != inst->rob_idx) ? "REJECT" : "ok");
    if (er.rob_flag != inst->rob_flag || er.rob_idx != inst->rob_idx) continue;
    PStq &e = pq_.stq.w(inst->stq_idx);
    e.va_v = 1;
    e.vaddr = inst.result;
    {  // a store whose base register was stale: its data goes to the stale address (never to the true one)
      const tb::Fact *f = tbhook::fact_by_rob(inst->rob_idx);
      ms_stq_[inst->stq_idx].atnt = f && f->is_store && f->vaddr != static_cast<xlen_t>(inst.result);
    }
    e.pa_v = 0;
    e.paddr = 0;
    e.func3 = inst->func3;
    e.ma = is_addr_misaligned(e.vaddr, e.func3) ? 1 : 0;
    e.dest_preg = inst->dest_preg;
    e.id = inst.id;
    e.lrsc = inst->is_atomic && ((inst->func7 >> 2) == AmoOp::SC);
    e.trp = 0;
    LP_PORT_CHECK(ns + 1, LSU_STA_COUNT, "sta_agu");
    Assert(agu::st_can(p));
    const int ss = agu::st_slot(p);
    pw.s1[ss].v = true;
    pw.s1[ss].stq = inst->stq_idx;
    pw.s1[ss].phys = p;
    ns++;
    pw.ev_sta |= (stq_mask_t)1 << inst->stq_idx;  // the partial address is known from now on
  }
  // Allocate ReplayQueue[LSU_RQ_SIZE] slots from registered pcur.ldq empty mask (guaranteed by IQ_MEM credit flow)
  int rq_free_idx[LD] = {};
  int rq_free_n = 0;
  for (uint32_t fm = (~pcur_.ldq_mask) & ((1u << LSU_RQ_SIZE) - 1u); fm && rq_free_n < LD; fm &= fm - 1)
    rq_free_idx[rq_free_n++] = __builtin_ctz(fm);
  int nl = 0;
  for (int p = 0; p < LSU_AGU_COUNT; p++) {
    if (!(x.agu_req[p].valid && x.agu_req[p].uop.op == UOP_LOAD)) continue;
    const MicroOp &inst = x.agu_req[p].uop;
    if (inst->ldq_idx >= LDQ_SIZE) continue;
    const PLdMeta &lmr = pq_.ldmeta.d(inst->ldq_idx);
    if (!lmr.v || lmr.rob_flag != inst->rob_flag || lmr.rob_idx != inst->rob_idx) continue;
    PLdMeta &lm = pq_.ldmeta.w(inst->ldq_idx);
    Assert(nl < rq_free_n && "ReplayQueue overflow: IQ_MEM credit invariant violated");
    const int ridx = rq_free_idx[nl];
    PLdq &e = pq_.ldq.w(ridx);
    const uint8_t ep = e.epoch;
    e = {};
    e.epoch = ep;
    e.id = inst.id;
    e.mdp = lm.mdp;
    e.ss_v = lm.ss_v;
    e.ssid = lm.ssid;
    ms_ldq_[ridx] = {};
    lm.v = 0;  // free Dispatch-to-AGU metadata slot on AGU acceptance
    e.vaddr = inst.result;
    {  // a load whose base register was stale reads the stale address
      const tb::Fact *f = tbhook::fact_by_rob(inst->rob_idx);
      ms_ldq_[ridx].atnt = f && f->is_load && f->vaddr != static_cast<xlen_t>(inst.result);
    }
    e.pa_v = 0;
    e.paddr = 0;
    e.ma = is_addr_misaligned(e.vaddr, inst->func3) ? 1 : 0;
    e.illegal = inst.illegal_inst;
    e.st = L_PIPE;
    e.snap_idx = inst->stq_idx;
    e.snap_flag = inst->stq_flag;
    e.lrsc = is_amo_lr_uop(inst);
    LP_PORT_CHECK(nl + 1, LD, "load_agu");
    Assert(agu::ld_can(p));
    const int ls = p;
    pw.l1[ls].v = true;
    pw.l1[ls].need_tlb = true;
    pw.l1[ls].ldq = ridx;
    pw.l1[ls].phys = p;
    nl++;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// L1 slot selection (Cycle 1, ZERO DTLB!): replay slots + physical DTLB port pre-assignment + L1 spec wakeup
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::l1_slot_select() {
  const lp::LsuPipeState &pcur = pcur_;
  // Reserve physical DTLB ports [0..4] for new AGU loads/STAs; replays that need DTLB take a free compatible port.
  // Pre-assigned `phys` is latched into pl12_q / ps12_q so Cycle-2 DTLB ports are 100% collision-free by construction!
  uint32_t used = agu_raw_;
  for (int k = 0; k < LD; k++) if (pw.l1[k].v) used |= 1u << pw.l1[k].phys;
  for (int k = 0; k < STA; k++) if (pw.s1[k].v) used |= 1u << pw.s1[k].phys;
  auto free_port = [&](bool ld) {
    for (int q = 0; q < agu::PORTS; q++)
      if (!(used >> q & 1) && (ld ? agu::ld_can(q) : agu::st_can(q))) return q;
    return -1;
  };
  const bool amo_want_dcl0 = (pcur.amo_st == AMO_RD) && !pcur.amo_mmio && (pcur.amo_rwait == 0);
  uint32_t lslot = raw_ld_ | (amo_want_dcl0 ? 1u : 0u);
  for (int r = 0; r < lp_rp_ports; r++) {
    int n = 0;
    while (n < LD && (lslot >> n & 1)) n++;
    if (n >= LD) continue;
    int src = -1, ph = -1;
    if (pcur.rp[r].v) {
      src = pcur.rp[r].ldq;
      if (pq_.ldq.d(src).st == L_PIPE && !pq_.ldq.d(src).pa_v) {
        ph = free_port(true);
        if (ph < 0) continue;   // no free DTLB port this cycle
        used |= 1u << ph;
      }
      pnxt.rp[r].v = 0;
    }
    if (src < 0) continue;
    const PLdq &e = pq_.ldq.d(src);
    if (e.st != L_PIPE) continue;
    pw.l1[n].v = true;
    pw.l1[n].phys = ph;
    pw.l1[n].replay = true;
    pw.l1[n].need_tlb = !e.pa_v;
    pw.l1[n].ldq = src;
    lslot |= 1u << n;
    n++;
  }
  // L1 speculative load wakeup: driven purely from FF-registered/AGU pw.l1 + 256x2b L1D hit confidence predictor
  for (int k = 0; k < LD; k++) {
    if (!pw.l1[k].v) continue;
    const PLdq &e = pq_.ldq.d(pw.l1[k].ldq);
    if (e.no_l1_spec || in.top_in->dcache2lsu.load_retry_busy[k]) continue;
    if (!pw.l1[k].replay && pcur.l1_hit_pred[(e.pc() >> 1) & 0xFFu] < 2) continue;
    if (!e.second && e.uop().dest_preg != 0 && !in.rob_bcast->flush &&
        !(in.dec_bcast->mispred && is_younger_rob(e.uop().rob_idx, e.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
      out.lsu_awake.wake[k].valid = true;
      out.lsu_awake.wake[k].preg = e.uop().dest_preg;
      out.lsu_awake.spec_l1_mask |= uint8_t(1u << k);
      pw.l1[k].spec_w = true;
      pw.l1[k].spec_preg = e.uop().dest_preg;
    }
  }

  int ns = 0;
  while (ns < STA && (raw_st_ >> ns & 1)) ns++;
  int sph = -1;
  bool take_srp = ns < STA && pcur.srp.v;
  if (take_srp) {
    sph = free_port(false);
    if (sph < 0) take_srp = false;
  }
  if (take_srp) {
    const uint32_t j = pcur.srp.ldq;
    pnxt.srp.v = 0;
    if (stq_rank(j, pnxt.stq_head) < pnxt.stq_count && pq_.stq.d(j).va_v && !pq_.stq.d(j).pa_v && !pq_.stq.d(j).pf && !pq_.stq.d(j).ma) {
      pw.s1[ns].v = true;
      pw.s1[ns].phys = sph;
      pw.s1[ns].replay = true;
      pw.s1[ns].stq = j;
      ns++;
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------
// Cycle 2 pure-FF DTLB lookup (Scheme A): driven strictly from registered pcur_.l12 + pcur_.s12 + pf_xq/pf_walk
// Runs in parallel with u_utag_sram / u_data_sram / u_tag_sram in Cycle 2; exports dtlb_s2 to DCache/WB/MSHR!
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::tlb() {
  const lp::LsuPipeState &pcur = pcur_;
  const uint16_t eff_asid = lsu_eff_asid();
  out.dtlb_s2 = {};
  out.dtlb_s2.eff_asid = eff_asid;
  for (auto &r : tlb_req_) r = {};

  uint32_t used_c2 = 0;
  for (int k = 0; k < LD; k++) {
    const PL12 &sl = pcur.l12[k];
    if (!sl.v || !sl.need_tlb || sl.ma) continue;
    const int ph = static_cast<int>(sl.phys);
    Assert(ph >= 0 && ph < agu::PORTS && !(used_c2 & (1u << ph)) && "Scheme A C2 DTLB load port collision!");
    used_c2 |= 1u << ph;
    tlb_req_[ph] = {true, sl.vaddr, 1};
  }
  for (int k = 0; k < STA; k++) {
    const PS12 &ss = pcur.s12[k];
    if (!ss.v || ss.ma) continue;
    const int ph = static_cast<int>(ss.phys);
    Assert(ph >= 0 && ph < agu::PORTS && !(used_c2 & (1u << ph)) && "Scheme A C2 DTLB STA port collision!");
    used_c2 |= 1u << ph;
    tlb_req_[ph] = {true, ss.vaddr, 2};
  }

  pf_walk_port_ = -1;
  for (auto &x : pf_x_) x.valid = false;
  for (int q = 0; q < agu::PORTS && g_pf_xq.n > 0; q++) {
    if ((used_c2 >> q & 1) || tlb_req_[q].valid || !agu::ld_can(q)) continue;
    const PfXReq r = g_pf_xq.pop();
    tlb_req_[q] = {true, r.va, 1};
    pf_x_[q] = {true, r.va, r.llc};
    g_pf_xq.sent++;
  }
  if (g_pf_walk.n > 0 && !dtlb.walk_busy()) {
    for (int q = 0; q < agu::PORTS; q++) {
      if ((used_c2 >> q & 1) || tlb_req_[q].valid || !agu::ld_can(q)) continue;
      tlb_req_[q] = {true, g_pf_walk.pop(), 1};
      dtlb.set_pf_page(tlb_req_[q].vaddr);
      g_pf_walk.sent++;
      pf_walk_port_ = q;
      break;
    }
  }

  const bool fence = in.rob_bcast->fence, cancel = !fence && (in.rob_bcast->flush || in.dec_bcast->mispred);
  dtlb.comb(fence, cancel, tlb_req_, tlb_resp_, fence || cancel ? 0 : agu::PORTS);
  if (fence || cancel) for (auto &r : tlb_resp_) r = {};

  for (int q = 0; q < agu::PORTS; q++) {
    if (!pf_x_[q].valid || !tlb_resp_[q].valid) continue;
    const auto r = tlb_resp_[q].result;
    if (r == TlbMmu::Result::OK) {
      g_pf_xq.hit++;
      if (g_pf_xans_n < 8) {
        g_pf_xans[g_pf_xans_n++] = {
          static_cast<uint32_t>(tlb_resp_[q].paddr >> 6),
          pf_x_[q].llc,
          static_cast<uint8_t>((pf_x_[q].va >> 12) & 3u),
          dcache_utag_hash10(pf_x_[q].va, eff_asid),
          true
        };
      }
    } else if (r == TlbMmu::Result::RETRY) {
      g_pf_xq.miss++;
      if (dtlb.walk_page_next() == (pf_x_[q].va >> 12)) dtlb.set_pf_page(pf_x_[q].va);
    } else {
      g_pf_xq.fault++;
    }
  }
  if (pf_walk_port_ >= 0 && tlb_resp_[pf_walk_port_].valid) {
    const auto r = tlb_resp_[pf_walk_port_].result;
    if (r == TlbMmu::Result::OK) g_pf_walk.hit++; else if (r == TlbMmu::Result::RETRY) g_pf_walk.walk++; else g_pf_walk.fault++;
  }

  // Resolve Cycle-2 load translation outputs into pw.l2_* and out.dtlb_s2 (for DCache/WB/MSHR Stage 2)
  for (int k = 0; k < LD; k++) {
    const PL12 &sl = pcur.l12[k];
    pw.l2_tlb[k] = 0;
    pw.l2_hit[k] = false;
    pw.l2_mmio[k] = false;
    pw.l2_paddr[k] = 0;
    out.dtlb_s2.tlb_ok[k] = false;
    out.dtlb_s2.paddr[k] = 0;
    if (!sl.v) continue;
    if (sl.ma) {
      pw.l2_tlb[k] = 2;
      continue;
    }
    if (!sl.need_tlb) {
      pw.l2_tlb[k] = 0;
      pw.l2_hit[k] = true;
      pw.l2_mmio[k] = sl.mmio_reg;
      pw.l2_paddr[k] = sl.paddr_reg;
      out.dtlb_s2.tlb_ok[k] = !sl.mmio_reg;
      out.dtlb_s2.paddr[k] = sl.paddr_reg;
      continue;
    }
    const TlbMmu::Resp &resp = tlb_resp_[sl.phys];
    if (!resp.valid) {
      pw.l2_tlb[k] = 1;
    } else if (resp.result == TlbMmu::Result::OK) {
      const bool mm = lsu_is_mmio_addr(resp.paddr);
      pw.l2_tlb[k] = 0;
      pw.l2_hit[k] = true;
      pw.l2_mmio[k] = mm;
      pw.l2_paddr[k] = resp.paddr;
      out.dtlb_s2.tlb_ok[k] = !mm;
      out.dtlb_s2.paddr[k] = resp.paddr;
    } else if (resp.result == TlbMmu::Result::FAULT) {
      pw.l2_tlb[k] = 2;
    } else {
      pw.l2_tlb[k] = 1;
    }
  }
}

void RealLsu::tlb_in_ldq() {
  const lp::LsuPipeState &pcur = pcur_;
  for (int k = 0; k < LD; k++) {
    const PL12 &sl = pcur.l12[k];
    if (!sl.v) continue;
    const PLdq &er = pq_.ldq.d(sl.ldq);
    if (!(er.st == L_PIPE && er.epoch == sl.epoch)) continue;
    if (sl.ma) {
      PLdq &e = pq_.ldq.w(sl.ldq);
      e.result = e.vaddr;
      nxt.lrsc_unit.reserve_valid = false;
      continue;
    }
    if (!sl.need_tlb) continue;
    if (pw.l2_tlb[k] == 0 && pw.l2_hit[k]) {
      PLdq &e = pq_.ldq.w(sl.ldq);
      e.pa_v = 1;
      e.paddr = pw.l2_paddr[k];
      e.mmio = pw.l2_mmio[k] ? 1 : 0;
    } else if (pw.l2_tlb[k] == 2) {
      PLdq &e = pq_.ldq.w(sl.ldq);
      e.pf = 1;
      e.result = e.vaddr;
      nxt.lrsc_unit.reserve_valid = false;
    }
  }
}

void RealLsu::tlb_in_stq() {
  const lp::LsuPipeState &pcur = pcur_;
  for (int k = 0; k < STA; k++) {
    const PS12 &s12 = pcur.s12[k];
    if (!s12.v) continue;
    if (stq_rank(s12.stq, pnxt.stq_head) >= pnxt.stq_count) continue;
    const PStq &sr = pq_.stq.d(s12.stq);
    if (sr.rob_idx != s12.rob_idx || sr.rob_flag != s12.rob_flag) continue;
    PStq &s = pq_.stq.w(s12.stq);
    const bool is_amo_ent = (pcur_.amo_st != AMO_IDLE) && (s12.stq == pcur_.amo_stq);
    if (s12.ma) {  // misaligned store / SC / AMO: traps cause=6 before DTLB translation
      nxt.lrsc_unit.reserve_valid = false;
      if (!is_amo_ent && !s.wbp && !s.wbd) s.wbp = 1;
      pw.ev_sta |= (stq_mask_t)1 << s12.stq;
      continue;
    }
    const TlbMmu::Resp &resp = tlb_resp_[s12.phys];
    if (!resp.valid || resp.result == TlbMmu::Result::RETRY) {
      s.trp = 1;  // retry through the STA replay register
      continue;
    }
    if (resp.result == TlbMmu::Result::OK) {
      s.pa_v = 1;
      s.paddr = resp.paddr;
      s.mmio = lsu_is_mmio_addr(resp.paddr);
      if (!is_amo_ent && s.data_v && !s.wbp && !s.wbd) s.wbp = 1;
      if (!s.mmio) {
        pnxt.sta_chk[k].v = 1;
        pnxt.sta_chk[k].stq = s12.stq;
        pnxt.sta_chk[k].rob_idx = s.rob_idx;
        pnxt.sta_chk[k].rob_flag = s.rob_flag;
        pnxt.sta_chk[k].paddr = resp.paddr;
        pnxt.sta_chk[k].func3 = s.func3;
        pnxt.sta_chk[k].mdp = s.mdp;
      }
    } else {  // page fault: completes without data, raised at commit
      s.pf = 1;
      nxt.lrsc_unit.reserve_valid = false;
      if (!is_amo_ent && !s.wbp && !s.wbd) s.wbp = 1;
    }
    pw.ev_sta |= (stq_mask_t)1 << s12.stq;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// L1: MMIO load issue (STQ CAM runs in L2 in parallel with DCache response)
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::stlf() {
  const lp::LsuPipeState &pcur = pcur_;
  // MMIO loads: only the oldest instruction, with no older store left in the STQ, one on the bus at a time
  if (!nxt.uncached_unit.valid && pcur.ldq_mask) {
    for (uint32_t m = pcur.ldq_mask; m; m &= m - 1) {
      const int i = __builtin_ctz(m);
      if (pq_.ldq.q(i).st != L_MMW) continue;  // M: only entries that were already MMW at the start of the cycle
      if (pq_.ldq.d(i).st != L_MMW || nxt.uncached_unit.valid) continue;
      const PLdq &er = pq_.ldq.d(i);
      if (!lsu_mmio_is_oldest_unfinished(in.rob_bcast, er.uop().rob_idx)) continue;
      const uint32_t h = (pcur.stq_head_flag ? STQ_SIZE : 0) + pcur.stq_head;
      const uint32_t b = (er.snap_flag ? STQ_SIZE : 0) + er.snap_idx;
      if ((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE) != 0) continue;
      PLdq &e = pq_.ldq.w(i);
      e.st = L_MMR;
      UncachedUnit &u = nxt.uncached_unit;
      u.valid = true;
      u.is_load = true;
      u.is_amo = false;
      u.addr = e.paddr;
      u.func3 = e.uop().func3;
      u.idx = i;
    }
  }
  // Post-STQ lp_amo MMIO read issue (mutually exclusive with normal MMIO load & MMIO store)
  if (pcur.amo_st == AMO_RD && pcur.amo_mmio && !nxt.uncached_unit.valid &&
      in.rob_bcast->head_valid && (in.rob_bcast->head_rob_idx == pcur.amo_rob) && !in.rob_bcast->flush) {
    UncachedUnit &u = nxt.uncached_unit;
    u.valid = true;
    u.is_load = true;
    u.is_amo = true;
    u.addr = pcur.amo_paddr;
    u.func3 = pcur.amo_is_w ? 2u : 3u;
    u.idx = pcur.amo_stq;
    pnxt.amo_st = AMO_RD_WAIT;
  }
}
