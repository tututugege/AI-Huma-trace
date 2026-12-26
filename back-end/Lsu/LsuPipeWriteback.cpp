// The staged LSU: writeback phase functions (see RealLsuPipe.cpp, docs/LSU_PIPE.md).
#include "LsuPipeInternal.h"
#include "trace_win.h"

// ---------------------------------------------------------------------------------------------------------------
// ROB commit: STQ entries become committed in order
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::stq_commit() {
  for (int i = 0; i < COMMIT_WIDTH; i++) {
    if (!in.rob_commit->commit_entry[i].valid) continue;
    const auto &u = in.rob_commit->commit_entry[i].uop;
    if (!is_store(u)) continue;
    const int idx = u->stq_idx;
    if (idx != pnxt.stq_commit || !pq_.stq.d(idx).wbd) continue;
    PStq &s = pq_.stq.w(idx);
    s.cmt = 1;
    if (static_cast<bool>(in.rob_bcast->flush_now) || (s.lrsc && !s.sc_pass)) {   // (the flush of this cycle's commit)
      s.suppress = 1;  // flushed or failed SC: retire without writing
      s.done = 1;
    }
    pnxt.stq_commit = (pnxt.stq_commit + 1) % STQ_SIZE;
    if (pnxt.stq_ccount < STQ_SIZE) pnxt.stq_ccount++;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// MMIO
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::mmio_in() {
  const LsuState &cur = cur_;
  if (!(mmio_resp_q_.is_mmio && cur.uncached_unit.valid)) return;
  const uint32_t idx = cur.uncached_unit.idx;
  if (cur.uncached_unit.is_load) {
    if (cur.uncached_unit.is_amo) {
      if (pcur_.amo_st == AMO_RD_WAIT && pcur_.amo_mmio) {
        const uint64_t rdata = static_cast<uint64_t>(mmio_resp_q_.mmio_rdata);
        pnxt.amo_old = pcur_.amo_is_w ? static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(rdata))) : rdata;
        pnxt.amo_st = AMO_COMP;
      }
    } else if (pq_.ldq.d(idx).st == L_MMR) {
      PLdq &e = pq_.ldq.w(idx);
      e.result = mmio_resp_q_.mmio_rdata;
      e.st = L_WBP;
      pw.mmio_ld = idx;
    }
  } else if (pq_.stq.d(idx).mmw) {
    PStq &s = pq_.stq.w(idx);
    s.mmw = 0;
    s.done = 1;
  }
  nxt.uncached_unit.valid = false;
  nxt.uncached_unit.is_amo = false;
}

// ---------------------------------------------------------------------------------------------------------------
// L2: DCache response + STLF confirm + hit/forward select. Reads the L1/L2 registers and the registered STQ state.
// A load that cannot complete is parked in the LDQ entry (cause + wake condition), nothing is queued anywhere.
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::dcache2lsu() {
  dcache2lsu_ldq();
  dcache2lsu_stq();
}

// a load waits for a replay: its cause, the STQ entry it waits for, the countdown
static void park(PLdq &e, uint8_t cause, uint32_t blk, uint32_t wait) {
  { static const bool tr = std::getenv("PARK_TRACE") != nullptr;
    if (tr) std::fprintf(stderr, "[PARK] cyc=%lld rob=%d paddr=%x cause=%d blk=%u wait=%u rtype=%d\n", (long long)sim_time, (int)e.uop().rob_idx, (unsigned)e.paddr, (int)cause, blk, wait, (int)e.rtype); }
  e.st = L_RPW;
  e.rcause = cause;
  e.blk_idx = blk;
  e.rwait = wait;
}

void RealLsu::dcache2lsu_ldq() {
  const DcacheLsuIO &dc = in.top_in->dcache2lsu;
  pw.fill = dc.mshr_fill && LSU_WAIT_MSHR_FILL;
  pw.fill_addr = dc.mshr_fill_addr;
  l2_decide();
  dcache_load_responses();
  l3_register();
}

// L2 of each load port, split into L2a (fast path + STQ CAM) and L2b (registered STLF confirm + forward):
//   - L2b runs first on registered pcur.l2b[i] (STLF candidate from previous cycle's L2a CAM).
//   - L2a runs on pcur.l12[i]: 93% non-STLF loads complete in 0 extra cycles (L_DCW -> same-cycle DCache hit);
//     7% STLF hits latch into pnxt.l2b[i] for next cycle's L2b confirm (decoupling lp_cam from stlf_confirm + lp_wk).
void RealLsu::l2_decide() {
  const lp::LsuPipeState &pcur = pcur_;
  // W4-6A: precompute pure-FF L2a fallback speculative wakeup eligibility so L2a has priority over L2b on
  // wake port [2*LD + i], decoupling wk_preg[2*LD + i] from late wbd_l2b_ep (matches RTL lp_wake.sv).
  bool l2a_sw_base[LD] = {};
  for (int i = 0; i < LD; i++) {
    const PL12 &sl = pcur.l12[i];
    if (!sl.v || sl.spec_w) continue;
    const PLdq &el = pq_.ldq.q(sl.ldq);
    if (el.st == L_PIPE && el.epoch == sl.epoch &&
        sl.tlb == 0 && !sl.mmio && !sl.dcblk && !sl.bloom && el.uop().dest_preg != 0) {
      l2a_sw_base[i] = true;
    }
  }
  // 1. L2b: registered STLF confirm (zero CAM on this path)
  auto fp_l3_try_admit = [&](const PLdq &e) -> bool {
    if (e.pf || e.ma || e.uop().dest_preg < FP_TAG_BASE) return true;
    const int b = (e.uop().dest_preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1);
    const int bcap = std::max(0, FPRF_WR_BANK_PORTS - int(fpu_due_next_bank_[b]));
    if (int(pw.fp_l3_bank_used[b]) >= bcap) return false;
    pw.fp_l3_bank_used[b]++;
    return true;
  };
  for (int i = 0; i < LD; i++) {
    const PL2B &sb = pcur.l2b[i];
    if (!sb.v) continue;
    const PLdq &er = pq_.ldq.d(sb.ldq);
    if (!(er.st == L_PIPE && er.epoch == sb.epoch)) continue;  // killed after L2a
    if (sb.wcb_fwd) {
      if (!fp_l3_try_admit(er)) {
        pq_.ldq.w(sb.ldq).st = L_WBP;
        continue;
      }
      pw.fp_l2b_admitted[i] = true;
      pw.wbd_v[i] = true;
      pw.wbd_ldq[i] = sb.ldq;
      if (!l2a_sw_base[i] && !er.second && er.uop().dest_preg != 0 && !in.rob_bcast->flush &&
          !(in.dec_bcast->mispred && is_younger_rob(er.uop().rob_idx, er.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
        out.lsu_awake.wake[2 * LD + i].valid = true;
        out.lsu_awake.wake[2 * LD + i].preg = er.uop().dest_preg;
        pw.l2b_w[i] = true;
      }
      continue;
    }
    const uint32_t j = sb.cand;
    const PStq &s = pq_.stq.q(j);
    const uint32_t rank = stq_rank(j, pcur.stq_head);
    const bool alive_j = rank < pcur.stq_count;
    const Conf cf = stlf_confirm(er, s, alive_j);
    if (pq_.ldq.q(sb.ldq).mdp_blk && cf != CF_NOADDR) {
      if (cf == CF_REPLAY) g_pmu_back.mdp_false_wait++;
      mdp_.set_fb(sb.ldq, cf != CF_REPLAY);
      pq_.ldq.w(sb.ldq).mdp_blk = 0;
    }
    bool ppn_hold = false;
    if ((cf == CF_REPLAY) && alive_j && !s.suppress && s.va_v && s.pa_v) {
      // S3a Stage-2 alias guard: park in RC_HOLD iff this store would re-collide in Stage 1 (VA[11:3] + byte-mask + 6b PPN hash)
      const uint64_t lpa = static_cast<uint64_t>(er.paddr) & ((1ULL << PA_BITS) - 1ULL);
      const uint64_t spa = static_cast<uint64_t>(s.paddr) & ((1ULL << PA_BITS) - 1ULL);
      const uint32_t l_off9 = static_cast<uint32_t>((lpa >> 3) & 0x1FFu);
      const uint32_t s_off9 = static_cast<uint32_t>((spa >> 3) & 0x1FFu);
      const uint8_t l_bm8 = s3_byte_mask8(static_cast<uint32_t>(lpa & 7u), er.uop().func3);
      const uint16_t s_bm15 = s3_byte_mask15(static_cast<uint32_t>(spa & 7u), s.func3);
      const bool eq0_c0 = (s_off9 == l_off9) && ((l_bm8 & (s_bm15 & 0xFFu)) != 0);
      const bool ls1_cm = (l_off9 != 0) && (s_off9 == ((l_off9 - 1u) & 0x1FFu)) &&
                          (((l_bm8 & 0x7Fu) & ((s_bm15 >> 8) & 0x7Fu)) != 0);
      const uint32_t lppn = static_cast<uint32_t>((lpa >> 12) & ((1ULL << PPN_BITS) - 1ULL));
      const uint32_t sppn = static_cast<uint32_t>((spa >> 12) & ((1ULL << PPN_BITS) - 1ULL));
      ppn_hold = (eq0_c0 && (s3a_ppn_h6(lppn) == s3a_ppn_h6(sppn))) || ls1_cm;
    }
#ifdef S3_STATS_PRINT
    if (cf == CF_REPLAY) {
      ctx->perf.lsu_s3_stats.l2b_replays++;
      if (ppn_hold) ctx->perf.lsu_s3_stats.l2b_ppn_hold++;
    }
#endif
    switch (cf) {
    case CF_REPLAY:
      if (ppn_hold) park(pq_.ldq.w(sb.ldq), RC_HOLD, j, 0);
      else pq_.ldq.w(sb.ldq).st = L_RDY;
      break;
    case CF_NOADDR: park(pq_.ldq.w(sb.ldq), RC_ADDR, j, 0); break;
    case CF_HOLD: park(pq_.ldq.w(sb.ldq), RC_HOLD, j, 0); break;
    case CF_DATA: park(pq_.ldq.w(sb.ldq), RC_DATA, j, 0); break;
    case CF_FWD:
      ms_capture_forward(ms_ldq_[sb.ldq], er, s, ms_stq_[j]);
      if (!fp_l3_try_admit(er)) {
        pq_.ldq.w(sb.ldq).st = L_WBP;
        break;
      }
      pw.fp_l2b_admitted[i] = true;
      pw.wbd_v[i] = true;
      pw.wbd_ldq[i] = sb.ldq;
      if (!l2a_sw_base[i] && !er.second && er.uop().dest_preg != 0 && !in.rob_bcast->flush &&
          !(in.dec_bcast->mispred && is_younger_rob(er.uop().rob_idx, er.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
        out.lsu_awake.wake[2 * LD + i].valid = true;
        out.lsu_awake.wake[2 * LD + i].preg = er.uop().dest_preg;
        pw.l2b_w[i] = true;
      }
      break;
    }
  }
  // 2. L2a: page fault, DTLB miss, MMIO, STQ CAM -> fast-path DCache or latch into L2b
  // Precompute 64->4 lowest free RawQueue indices from registered state (matches RTL lp_pickn)
  bool rawq_free_v[LD] = {};
  int rawq_free_idx[LD] = {};
  {
    constexpr uint64_t kAllRawq = (LSU_RAWQ_SIZE == 64) ? ~0ULL : ((1ULL << LSU_RAWQ_SIZE) - 1ULL);
    uint64_t free_r = (~pcur.rawq_mask) & kAllRawq;
    int fn = 0;
    while (free_r && fn < LD) {
      const int r = __builtin_ctzll(free_r);
      free_r &= free_r - 1;
      rawq_free_v[fn] = true;
      rawq_free_idx[fn++] = r;
    }
  }
  for (int i = 0; i < LD; i++) {
    const PL12 &sl = pcur.l12[i];
    if (!sl.v) continue;
    const PLdq &er = pq_.ldq.d(sl.ldq);
    if (sl.spec_w && !in.rob_bcast->flush &&
        !(in.dec_bcast->mispred && is_younger_rob(er.uop().rob_idx, er.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
      pw.spec_w[i] = true;
      pw.spec_ldq[i] = sl.ldq;
      pw.spec_preg[i] = sl.spec_preg;
    }
    if (!(er.st == L_PIPE && er.epoch == sl.epoch)) continue;  // killed after L1
    if (l2a_sw_base[i]) {  // L2a fallback speculative wake-up when L1 spec was filtered out (priority over L2b)
      const bool spec_w = !in.rob_bcast->flush &&
          !(in.dec_bcast->mispred && is_younger_rob(er.uop().rob_idx, er.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag));
      if (spec_w) {
        out.lsu_awake.wake[2 * LD + i].valid = true;
        out.lsu_awake.wake[2 * LD + i].preg = er.uop().dest_preg;
        pw.spec_w[i] = true;
        pw.spec_ldq[i] = sl.ldq;
        pw.spec_preg[i] = er.uop().dest_preg;
      }
    }
    if (sl.tlb == 2) {  // page fault: reported through the load write-back
      if (pw.wbd_v[i]) {
        pq_.ldq.w(sl.ldq).st = L_WBP;
      } else {
        pw.wbd_v[i] = true;
        pw.wbd_ldq[i] = sl.ldq;
      }
      continue;
    }
    if (sl.tlb == 1) {
      PLdq &e = pq_.ldq.w(sl.ldq);
      e.no_l1_spec = 1;
      e.st = L_RDY;
      continue;
    }
    if (sl.mmio) {
      pq_.ldq.w(sl.ldq).st = L_MMW;
      continue;
    }
    // L2a STQ CAM (registered STQ + registered paddr, parallel with DCache response)
    PLdq &e = pq_.ldq.w(sl.ldq);
    const bool owns_rawq = e.rawq_v && pq_.rawq.q(e.rawq_idx).v &&
                           pq_.rawq.q(e.rawq_idx).rob_idx == e.uop().rob_idx &&
                           pq_.rawq.q(e.rawq_idx).rob_flag == e.uop().rob_flag;
    if (!owns_rawq) e.rawq_v = 0;
    if (owns_rawq) pw.rawq_l2a_reuse |= 1ULL << e.rawq_idx;
    const int rawq_slot = owns_rawq ? int(e.rawq_idx) : (rawq_free_v[i] ? rawq_free_idx[i] : -1);
    const bool can_spec = !e.lrsc && (rawq_slot >= 0);
#ifdef S3_STATS_PRINT
    const CamRes c = stq_cam_s3(pcur, pq_.stq, stq_soa_, e, /*spec_ok=*/can_spec, &ctx->perf.lsu_s3_stats);
#else
    const CamRes c = stq_cam_s3(pcur, pq_.stq, stq_soa_, e, /*spec_ok=*/can_spec, nullptr);
#endif
    e.spec = c.unk;
    e.spec_lo_tag = c.lo_tag;
    e.mdp_blk = c.mdp_blk;
    if (c.unk) {
      Assert(rawq_slot >= 0);
      if (!(owns_rawq && pq_.rawq.q(rawq_slot).vio)) {
        PRawEnt &re = pq_.rawq.w(rawq_slot);
        re = {};
        re.v = 1;
        re.rob_idx = e.uop().rob_idx;
        re.rob_flag = e.uop().rob_flag;
        re.paddr = e.paddr;
        re.func3 = e.uop().func3;
        re.snap_idx = e.snap_idx;
        re.snap_flag = e.snap_flag;
        re.spec_lo_tag = c.lo_tag;
        re.mdp = e.mdp;
        pnxt.rawq_mask |= 1ULL << rawq_slot;
        e.rawq_v = 1;
        e.rawq_idx = static_cast<uint8_t>(rawq_slot);
      }
    } else if (owns_rawq) {
      if (!pq_.rawq.q(e.rawq_idx).vio) pq_.rawq.w(e.rawq_idx).v = 0;
      e.rawq_v = 0;
    }
    ms_ldq_[sl.ldq].forwarded = false;
    ms_ldq_[sl.ldq].skip = c.skip;
    {
      xlen_t sv = 0;
      ms_ldq_[sl.ldq].cam_ok = !c.v && ms_load_value(pcur, pq_.stq.q_data(), ms_stq_, e, ms_ldq_[sl.ldq], /*apply_skip=*/true, sv);
      ms_ldq_[sl.ldq].cam_val = sv;
    }
    if (!c.v) {
      int wcb_slot = -1;
      const WcbHit wh = wcb_lookup(pq_.wcb, e.paddr, ld_width(e.uop().func3), wcb_slot);
      if (wh == WCB_PARTIAL) {
        const uint32_t blk_slot = (wcb_slot >= 0) ? static_cast<uint32_t>(wcb_slot) : static_cast<uint32_t>(LSU_WCB_ENTRIES);
        park(e, RC_SBUF, blk_slot, 0);
        continue;
      }
      if (wh == WCB_COVER) {
        pnxt.l2b[i].v = 1;
        pnxt.l2b[i].ldq = sl.ldq;
        pnxt.l2b[i].epoch = sl.epoch;
        pnxt.l2b[i].cand = 0;
        pnxt.l2b[i].wcb_fwd = 1;
        pnxt.l2b[i].wcb_slot = static_cast<uint8_t>(wcb_slot);
        continue;
      }
    }
    if (!c.v && sl.dcblk) {  // not launched (hidden retry owns the port): replay like a bank conflict
      park(e, RC_DC, 0, replay_wait(ReplayType::CONFLICT));
      continue;
    }
    if (!c.v && sl.bloom) {  // rare bloom false positive: immediate replay (next pass has replay=1 and launches DCache)
      e.st = L_RDY;
      continue;
    }
    if (!c.v) {  // no conflicting older store: the DCache read of L1 decides in this same cycle (0 extra cycles)
      e.st = L_DCW;
      continue;
    }
    // STLF candidate found: latch into L2b register for next cycle's confirm (leaves e.st == L_PIPE)
    pnxt.l2b[i].v = 1;
    pnxt.l2b[i].ldq = sl.ldq;
    pnxt.l2b[i].epoch = sl.epoch;
    pnxt.l2b[i].cand = c.idx;
  }
}

// the DCache's load responses (same port as the request, also late bank-conflict retries): a hit completes, a replay parks the load
void RealLsu::dcache_load_responses() {
  const DcacheLsuIO &dc = in.top_in->dcache2lsu;
  for (int i = 0; i < LD; i++) {  // DCache responses (same port as the request, also late bank-conflict retries)
    const auto &r = dc.resp_ports.load_resps[i];
    if (!r.valid || (r.req_id & (1u << 31))) continue;
    const uint32_t idx = r.req_id & kLsuReqIdIdxMask;
    if (idx >= LSU_RQ_SIZE) continue;
    const uint32_t ep = (r.req_id >> LDQ_IDX_WIDTH) & ((1u << EPOCH_W) - 1);
    const PLdq &er = pq_.ldq.d(idx);
    if (!(er.st == L_DCW && er.epoch == ep)) continue;   // request of a load that forwarded / replayed / was killed
    PLdq &e = pq_.ldq.w(idx);
    e.rtype = (uint8_t)r.replay;
    if (r.replay == ReplayType::HIT) {
      if (pq_.ldq.q(idx).st == L_DCW && e.spec) {
        xlen_t sv = 0;
        ms_ldq_[idx].cam_ok = ms_load_value(pcur_, pq_.stq.q_data(), ms_stq_, e, ms_ldq_[idx], /*apply_skip=*/true, sv);
        ms_ldq_[idx].cam_val = sv;
      }
      if (pw.wbd_v[i]) {
        e.st = L_WBP;
      } else {
        pw.wbd_v[i] = true;
        pw.wbd_ldq[i] = idx;
      }
    } else {
      e.miss = 1;
      if (r.replay != ReplayType::CONFLICT) e.no_l1_spec = 1;
      park(e, RC_DC, 0, replay_wait(r.replay));
    }
  }
  // Post-STQ lp_amo DCache load response on port 0 (req_id idx == 63 >= LSU_RQ_SIZE)
  if (pcur_.amo_st == AMO_RD_WAIT && !pcur_.amo_mmio) {
    const auto &r = dc.resp_ports.load_resps[0];
    if (r.valid && !(r.req_id & (1u << 31)) &&
        ((r.req_id & kLsuReqIdIdxMask) == 63u) &&
        (((r.req_id >> LDQ_IDX_WIDTH) & ((1u << EPOCH_W) - 1)) == pcur_.amo_ep)) {
      if (r.replay == ReplayType::HIT) {
        uint64_t amo_old = 0;
        const MsStq &ms = ms_stq_[pcur_.amo_stq];
        if (ms.v && ms.amo) {
          amo_old = ms.old_ >> (8u * ms.off);
        } else {
          const uint64_t pa_w = pcur_.amo_paddr & ~7ULL;
          const uint64_t dw = uint64_t(tbhook::mem_read(pa_w)) | (uint64_t(tbhook::mem_read(pa_w + 4)) << 32);
          amo_old = dw >> (8u * (pcur_.amo_paddr & 7u));
        }
        if (pcur_.amo_is_w) amo_old = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(amo_old)));
        pnxt.amo_old = amo_old;
        pnxt.amo_st = AMO_COMP;
      } else {
        pnxt.amo_rtype = static_cast<uint8_t>(r.replay);
        pnxt.amo_rwait = replay_wait(r.replay);
        pnxt.amo_st = AMO_RD;
      }
    }
  }
}

// a: the direct completions go through the L3 register (written back in the next cycle)
void RealLsu::l3_register() {
  // Apply previous cycle's registered L1D hit confidence predictor training (+1 / -1) in port order
  for (int i = 0; i < LD; i++) {
    if (!pcur_.l1_train[i].v) continue;
    uint8_t &cnt = pnxt.l1_hit_pred[pcur_.l1_train[i].pc8];
    if (pcur_.l1_train[i].hit) {
      if (cnt < 3) cnt++;
    } else {
      if (cnt > 0) cnt--;
    }
  }
  // EXP-121 4B x 2W_sh_2fpu FP write-bank throttling on L3 admission (defer excess FP loads to L_WBP; cancels L1/L2a spec cleanly)
  for (int i = 0; i < LD; i++) {
    if (!pw.wbd_v[i] || pw.fp_l2b_admitted[i]) continue;
    const PLdq &er = pq_.ldq.d(pw.wbd_ldq[i]);
    if (er.pf || er.ma || er.uop().dest_preg < FP_TAG_BASE) continue;
    const int b = (er.uop().dest_preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1);
    const int bcap = std::max(0, FPRF_WR_BANK_PORTS - int(fpu_due_next_bank_[b]));
    if (int(pw.fp_l3_bank_used[b]) < bcap) {
      pw.fp_l3_bank_used[b]++;
    } else {
      pq_.ldq.w(pw.wbd_ldq[i]).st = L_WBP;
      pw.wbd_v[i] = false;
    }
  }
  // a: the direct completions go through the L3 register (written back in the next cycle)
  for (int i = 0; i < LD; i++) {
    pnxt.l1_train[i] = {};
    const bool hit_direct = pw.wbd_v[i] && pw.wbd_ldq[i] == pw.spec_ldq[i] && pcur_.l12[i].tlb == 0;
    if (pw.spec_w[i] && !hit_direct) {
      pnxt.cn[i].v = 1;
      pnxt.cn[i].preg = pw.spec_preg[i];
    }
    {  // Capture L1D hit confidence predictor training for next cycle (+1 / -1) on non-replay, non-dcblk L1 passes
      const PL12 &sl = pcur_.l12[i];
      if (sl.v && !sl.replay && !sl.dcblk) {
        const PLdq &e = pq_.ldq.d(sl.ldq);
        if (e.st != L_EMPTY && e.epoch == sl.epoch && !e.second && e.uop().dest_preg != 0 &&
            !in.rob_bcast->flush &&
            !(in.dec_bcast->mispred && is_younger_rob(e.uop().rob_idx, e.uop().rob_flag,
                                                      in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
          const bool direct_ok = pw.wbd_v[i] && pw.wbd_ldq[i] == sl.ldq && sl.tlb == 0;
          pnxt.l1_train[i].v = 1;
          pnxt.l1_train[i].hit = direct_ok ? 1 : 0;
          pnxt.l1_train[i].pc8 = (e.pc() >> 1) & 0xFFu;
        }
      }
    }
    if (!pw.wbd_v[i]) continue;
    pnxt.l3[i].v = 1;
    pnxt.l3[i].ldq = pw.wbd_ldq[i];
    pnxt.l3[i].sw = (pw.spec_w[i] && hit_direct) || pw.l2b_w[i];
    pq_.ldq.w(pw.wbd_ldq[i]).st = L_WB3;
    pw.wbd_v[i] = false;
  }
}


void RealLsu::dcache2lsu_stq() {
  const DcacheLsuIO &dc = in.top_in->dcache2lsu;
  // MSHR fill wake of waiting Micro-WCB entries uses registered cycle-start WCB state only.
  if (pw.fill || (dc.mshr_fill && LSU_WAIT_MSHR_FILL)) {
    uint32_t full = 0;
    for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
      const PWcbE &ec = pq_.wcb.q(k);
      if (ec.st != WCB_VALID || ec.rwait == 0) continue;
      if (ec.rtype == (uint8_t)ReplayType::MSHR_HIT && ec.line == (dc.mshr_fill_addr >> 6)) {
        pq_.wcb.w(k).rwait = 0;
      } else if (ec.rtype == (uint8_t)ReplayType::MSHR_FULL && full < (uint32_t)DCACHE_STORE_PORTS) {
        pq_.wcb.w(k).rwait = 0;
        full++;
      }
    }
  }
  for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
    const auto &r = dc.resp_ports.store_resps[i];
    if (!r.valid || r.req_id >= (uint32_t)LSU_WCB_ENTRIES) continue;
    if (pq_.wcb.q(r.req_id).st != WCB_INFLIGHT) continue;
    PWcbE &e = pq_.wcb.w(r.req_id);
    if (r.replay == ReplayType::HIT) {
      pw.wcb_drain_hit = true;
      pw.wcb_drain_hit_mask |= static_cast<uint8_t>(1u << r.req_id);
      e.st = WCB_INVALID;
      e.rtype = 0;
      e.rwait = 0;
      e.byte_mask = 0;
    } else {
      e.st = WCB_VALID;
      e.rtype = (uint8_t)r.replay;
      e.rwait = replay_wait(r.replay);
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------
// Write-back ports
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::lp_emit_load_wb(int port, int idx, bool from_l3, bool spec_woken, int wbp_slot) {
  PLdq &l = pq_.ldq.w(idx);
  MicroOp wb;
  wb.id = l.id;
  wb.op = UOP_LOAD;
  wb.diag_val = l.vaddr;
  const bool fault = l.pf || l.ma;
  wb.result = fault ? l.vaddr : l.result;
  wb.page_fault_load = l.pf;
  wb.misalign_load = l.ma;
  wb.illegal_inst = l.illegal;
  wb.dest_en = !fault && l.uop().dest_preg != 0;  // loads to x0 still complete without a destination
  wb.is_mmio = l.mmio;
  const bool ms_spec = l.spec && !fault && !l.mmio && !l.lrsc;
  bool early = spec_woken;
  if (!early && !fault && l.uop().dest_preg != 0 && !in.rob_bcast->flush &&
      !(in.dec_bcast->mispred && is_younger_rob(l.uop().rob_idx, l.uop().rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {  // a2 + WBP V2: wake at write-back request
    const int wk_ch = from_l3 ? (LD + port) : (3 * LD + wbp_slot);
    out.lsu_awake.wake[wk_ch].valid = true;
    out.lsu_awake.wake[wk_ch].preg = l.uop().dest_preg;
    early = true;
  }
  wb.early_woken = early;
  out.lsu2exe.wb_req[port].valid = true;
  out.lsu2exe.wb_req[port].uop = wb;
  if (l.lrsc && !fault) {
    LrScUnit &r = nxt.lrsc_unit;
    r.reserve_valid = true;
    r.reserve_addr = l.paddr;
    r.reserve_rob_idx = l.uop().rob_idx;
    r.reserve_rob_flag = l.uop().rob_flag;
    r.reserve_spec = true;
  }
  ms_load_written_back(idx, ms_spec);
  l.st = L_EMPTY;
}

void RealLsu::lsu2exe() {
  const lp::LsuPipeState &pcur = pcur_;
  const LsuState &cur = cur_;
  out.lsu2exe = {};
  {  // Decoupled RawQueue[64] 1-cycle registered post-DTLB 32-bit PA violation check (pure FF->FF, Sv39 synonym-safe)
    const uint32_t h = (pcur.stq_head_flag ? STQ_SIZE : 0) + pcur.stq_head;
    bool sc_v[STA] = {};
    uint32_t sc_rank[STA] = {};
    for (int k = 0; k < STA; k++) {
      const PStaChk &sc = pcur.sta_chk[k];
      if (!sc.v) continue;
      const uint32_t j = sc.stq;
      const uint32_t r = stq_rank(j, pcur.stq_head);
      if (r >= pcur.stq_count) continue;
      const PStq &s = pq_.stq.q(j);
      if (s.rob_idx != sc.rob_idx || s.rob_flag != sc.rob_flag || !s.pa_v || s.suppress || s.pf || s.ma) continue;
      sc_v[k] = true;
      sc_rank[k] = r;
    }
    bool any_sc_v = false;
    for (int k = 0; k < STA; k++) if (sc_v[k]) { any_sc_v = true; break; }
    bool has_oldest[STA] = {};
    uint32_t old_age[STA] = {};
    uint32_t old_rob_idx[STA] = {};
    uint32_t old_rob_flag[STA] = {};
    const uint32_t rob_head = in.rob_bcast->head_rob_idx;
    if (any_sc_v && pcur.rawq_mask) {
      for (uint64_t rm = pcur.rawq_mask & ~pw.rawq_l2a_reuse; rm; rm &= rm - 1) {
        const int r = __builtin_ctzll(rm);
        const PRawEnt &rc = pq_.rawq.q(r);
        if (!rc.v || rc.vio) continue;
        const uint32_t b = (rc.snap_flag ? STQ_SIZE : 0) + rc.snap_idx;
        const uint32_t older = std::min<uint32_t>((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE), pcur.stq_count);
        const uint32_t lo_diff = (uint32_t(rc.spec_lo_tag) + 2 * STQ_SIZE - h) % (2 * STQ_SIZE);
        const uint32_t spec_lo = (lo_diff >= STQ_SIZE) ? 0u : lo_diff;
        const uint32_t l_h18 = s3b_rawq_hash18(rc.paddr);
        const uint8_t l_bm8 = s3_byte_mask8(static_cast<uint32_t>(uint64_t(rc.paddr) & 7u), rc.func3);
        for (int k = 0; k < STA; k++) {
          if (!sc_v[k] || sc_rank[k] < spec_lo || sc_rank[k] >= older) continue;
          const PStaChk &sc = pcur.sta_chk[k];
          const uint32_t s_h18 = s3b_rawq_hash18(sc.paddr);
          const uint8_t s_bm8 = s3_byte_mask8(static_cast<uint32_t>(uint64_t(sc.paddr) & 7u), sc.func3);
          const bool eff_ovl = (l_h18 == s_h18) && ((l_bm8 & s_bm8) != 0);
#ifdef S3_STATS_PRINT
          const bool true_ovl = (range_rel(rc.paddr, ld_width(rc.func3), sc.paddr, ld_width(sc.func3), PA_BITS) != DISJOINT);
          if (__builtin_expect(true_ovl && !eff_ovl, 0)) {
            std::fprintf(stderr, "FATAL: S3b false negative! lpa=%llx lf=%u spa=%llx sf=%u\n",
                         (unsigned long long)rc.paddr, (unsigned)rc.func3, (unsigned long long)sc.paddr, (unsigned)sc.func3);
            std::abort();
          }
          ctx->perf.lsu_s3_stats.rawq_checks++;
          if (true_ovl) {
            ctx->perf.lsu_s3_stats.rawq_true_vios++;
          } else if (eff_ovl) {
            ctx->perf.lsu_s3_stats.rawq_false_vios++;
            if ((uint64_t(rc.paddr) >> 3) == (uint64_t(sc.paddr) >> 3))
              ctx->perf.lsu_s3_stats.rawq_false_vios_byte++;
            else
              ctx->perf.lsu_s3_stats.rawq_false_vios_ppn++;
          }
#endif
          if (!eff_ovl) continue;
          PRawEnt &rn = pq_.rawq.w(r);
          rn.vio = 1;
          rn.vio_smdp = sc.mdp;
          mdp_.rawq_trn |= 1ULL << r;
          const bool killed_r = in.rob_bcast->flush ||
              (in.dec_bcast->mispred && is_younger_rob(rc.rob_idx, rc.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag));
          if (!killed_r) {
            const uint32_t age = (uint32_t(rc.rob_idx) - rob_head) & (ROB_NUM - 1);
            if (!has_oldest[k] || age < old_age[k]) {
              has_oldest[k] = true;
              old_age[k] = age;
              old_rob_idx[k] = rc.rob_idx;
              old_rob_flag[k] = rc.rob_flag;
            }
          }
          break;
        }
      }
    }
    // W10A: 2-stage registered violation delivery (s3_q -> vio_req_q) matching lp_rawq pure-FF vio_req_q output
    bool vpend = false;
    for (int k = 0; k < STA; k++) {
      const auto &pv = pcur.vio_s1[k];
      out.lsu2exe.vio_req[k] = pv;
      if (pv.valid && !in.rob_bcast->flush &&
          !(in.dec_bcast->mispred && is_younger_rob(pv.rob_idx, pv.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
        vpend = true;
      }
      if (has_oldest[k]) {
        pnxt.vio_s1[k].valid = 1;
        pnxt.vio_s1[k].rob_idx = old_rob_idx[k];
        pnxt.vio_s1[k].rob_flag = old_rob_flag[k];
      }
    }
    pnxt.vio_pending = vpend ? 1 : 0;
  }
  bool busy[LD] = {};
  int fp_now_bank[FPRF_WR_BANK_NUM] = {};
  for (int p = 0; p < LD; p++) {  // 1. the completions registered in L3 own their load port
    if (pcur.l3[p].v && pq_.ldq.d(pcur.l3[p].ldq).st == L_WB3) {
      const PLdq &el = pq_.ldq.d(pcur.l3[p].ldq);
      if (!el.pf && !el.ma && el.uop().dest_preg >= FP_TAG_BASE) {
        fp_now_bank[(el.uop().dest_preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1)]++;
      }
      busy[p] = true;
      lp_emit_load_wb(p, pcur.l3[p].ldq, true, pcur.l3[p].sw, -1);
    }
  }

  auto find_free_ld_port = [&]() -> int {
    for (int q = 0; q < LD; q++)
      if (!busy[q]) return q;
    return -1;
  };
  auto emit_sc_wb = [&](uint32_t j, int p) {
    PStq &s = pq_.stq.w(j);
    MicroOp wb;
    wb.id = s.id;
    wb.op = UOP_LOAD;
    wb.diag_val = s.vaddr;
    const bool fault = s.pf || s.ma;
    wb.page_fault_store = s.pf;
    wb.misalign_store = s.ma;
    wb.dest_en = false;
    wb.is_mmio = s.mmio;
    if (fault) {
      wb.result = s.vaddr;
    } else {
      const bool pass = cur.lrsc_unit.reserve_valid && cur.lrsc_unit.reserve_addr == s.paddr;
      s.sc_pass = pass;
      s.suppress = !pass;
      nxt.lrsc_unit.reserve_valid = false;
      wb.result = pass ? 0 : 1;
      wb.dest_en = s.dest_preg != 0;
      pw.ev_sc |= (stq_mask_t)1 << j;
    }
    busy[p] = true;
    out.lsu2exe.wb_req[p].valid = true;
    out.lsu2exe.wb_req[p].uop = wb;
    s.wbp = 0;
    s.wbd = 1;
  };

  // 2. STA completions (age order from the head, first STA_COUNT; SC deferred to 1-cycle pre-reg in V2)
  int sta_n = 0;
  bool sc_pv0 = false;
  uint32_t sc_pick_idx = 0;
  for (uint32_t rank = 0; rank < pnxt.stq_count; rank++) {
    const uint32_t j = (pnxt.stq_head + rank) % STQ_SIZE;
    const PStq &sr = pq_.stq.d(j);
    if (!sr.wbp) continue;
    if (sr.lrsc) {
      if (!sc_pv0) {
        sc_pv0 = true;
        sc_pick_idx = j;
      }
      continue;
    }
    if (sta_n >= LSU_STA_COUNT) continue;
    PStq &s = pq_.stq.w(j);
    MicroOp wb;
    wb.id = s.id;
    wb.op = UOP_STA;
    wb.diag_val = s.vaddr;
    wb.page_fault_store = s.pf;
    wb.misalign_store = s.ma;
    wb.dest_en = false;
    wb.is_mmio = s.mmio;
    wb.result = s.vaddr;
    out.lsu2exe.sta_wb_req[sta_n].valid = true;
    out.lsu2exe.sta_wb_req[sta_n++].uop = wb;
    s.wbp = 0;
    s.wbd = 1;
  }
  LP_PORT_CHECK(sta_n, LSU_STA_COUNT, "sta_wb");

  // 2b. RawQueue[64]: release entries whose older stores are all translated (registered pcur.stq)
  if (uint64_t rm = pcur.rawq_mask | pnxt.rawq_mask) {
    const uint32_t h = (pcur.stq_head_flag ? STQ_SIZE : 0) + pcur.stq_head;
    uint32_t first_unk = UINT32_MAX;
    do {
      const int r = __builtin_ctzll(rm);
      rm &= rm - 1;
      const PRawEnt &rnr = pq_.rawq.d(r);
      if (!rnr.v) continue;
      if (rnr.vio) {
        if (!(mdp_.rawq_trn >> r & 1)) pq_.rawq.w(r).v = 0;
        continue;
      }
      if (first_unk == UINT32_MAX) {
        first_unk = pcur.stq_count;
        for (uint32_t k = 0; k < pcur.stq_count; k++) {
          const PStq &s = pq_.stq.q((pcur.stq_head + k) % STQ_SIZE);
          if (!s.pa_v && !s.pf && !s.ma && !s.suppress) {
            first_unk = k;
            break;
          }
        }
      }
      const uint32_t b = (rnr.snap_flag ? STQ_SIZE : 0) + rnr.snap_idx;
      const uint32_t older = std::min<uint32_t>((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE), pcur.stq_count);
      if (older <= first_unk) pq_.rawq.w(r).v = 0;
    } while (rm);
  }

  // 3. V2 WBP loads waiting for a port (priority over SC, up to NWBP picks): lowest ReplayQueue index first
  int wp_n = 0;
  int wp_port[lp::NWBP] = {};
  int wp_idx[lp::NWBP] = {};
  for (uint32_t wm = pcur.ldq_wbp_mask; wm && wp_n < lp::NWBP; wm &= wm - 1) {
    const int i = __builtin_ctz(wm);
    if (pq_.ldq.d(i).st != L_WBP) continue;
    const PLdq &ew = pq_.ldq.d(i);
    const bool is_fp_wr = !ew.pf && !ew.ma && ew.uop().dest_preg >= FP_TAG_BASE;
    int b = 0;
    if (is_fp_wr) {
      b = (ew.uop().dest_preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1);
      const int bcap = std::max(0, FPRF_WR_BANK_PORTS - int(fpu_due_now_bank_[b]));
      if (fp_now_bank[b] >= bcap) continue;
    }
    const int p = find_free_ld_port();
    if (p < 0) break;
    busy[p] = true;
    if (is_fp_wr) fp_now_bank[b]++;
    wp_port[wp_n] = p;
    wp_idx[wp_n] = i;
    wp_n++;
  }

  // 4. V2 lowest-priority 1-cycle pre-registered SC OR post-STQ lp_amo WB through remaining free load port
  const bool sc_req_live = pcur.sc_req_v &&
      stq_rank(pcur.sc_req_idx, pcur.stq_head) < pcur.stq_count &&
      pq_.stq.q(pcur.sc_req_idx).wbp && pq_.stq.q(pcur.sc_req_idx).lrsc;
  const bool amo_wb_live = (pcur.amo_st == AMO_WB);
  Assert(!(sc_req_live && amo_wb_live) && "SC and AMO_WB must be mutually exclusive");
  bool sc_fire = false;
  if (sc_req_live) {
    const int p = find_free_ld_port();
    if (p >= 0) {
      emit_sc_wb(pcur.sc_req_idx, p);
      sc_fire = true;
    }
  } else if (amo_wb_live) {
    const int p = find_free_ld_port();
    if (p >= 0) {
      MicroOp wb;
      wb.id = pcur.amo_id;
      wb.op = UOP_LOAD;
      wb.diag_val = pcur.amo_vaddr;
      const bool fault = pcur.amo_pf || pcur.amo_ma;
      wb.page_fault_store = pcur.amo_pf;
      wb.misalign_store = pcur.amo_ma;
      wb.is_mmio = pcur.amo_mmio;
      wb.result = fault ? pcur.amo_vaddr : pcur.amo_old;
      wb.dest_en = !fault && (pcur.amo_dest != 0);
      wb.early_woken = false;
      busy[p] = true;
      out.lsu2exe.wb_req[p].valid = true;
      out.lsu2exe.wb_req[p].uop = wb;
      pq_.stq.w(pcur.amo_stq).wbd = 1;
      if (pcur.amo_dest != 0) msd::clear_one(pcur.amo_dest);
      pnxt.amo_st = AMO_IDLE;
      pnxt.amo_rs2_v = 0;
    }
  }

  // 5. Emit picked WBP loads
  for (int m = 0; m < wp_n; m++) {
    lp_emit_load_wb(wp_port[m], wp_idx[m], /*from_l3=*/false, /*spec_woken=*/false, /*wbp_slot=*/m);
  }

  // 6. Update pre-registered SC flip-flop (matches lp_wb.sv always_ff)
  if (in.rob_bcast->flush || in.dec_bcast->mispred) {
    pnxt.sc_req_v = 0;
    pnxt.sc_req_idx = 0;
  } else if (sc_req_live) {
    pnxt.sc_req_v = sc_fire ? 0 : 1;
    pnxt.sc_req_idx = pcur.sc_req_idx;
  } else {
    pnxt.sc_req_v = sc_pv0 ? 1 : 0;
    pnxt.sc_req_idx = sc_pick_idx;
  }
}

// LSU_MS_DATA: the value a load's write-back puts into its destination as the RTL would compute it. Every load write-back
// leaves its register without a stale value unless one of the cases below sets one (MMIO / LR-SC loads and the faulting ones
// do not go there): a stale base register (the load read the stale address, its value stays stale: it is never re-executed
// with a good address); the first write-back of a speculative load (the value without the stores it passed); a normal or
// second write-back (the true value from the next cycle on, unless it was forwarded from a store whose data is stale).
void RealLsu::ms_load_written_back(int idx, bool defer) {
  const PLdq &l = pq_.ldq.d(idx);
  const MsLdq &ml = ms_ldq_[idx];
  const auto dst = l.uop().dest_preg;
  if (l.pf || l.ma || l.mmio || l.lrsc) {
    if (dst != 0) msd::clear_one(dst);
    return;
  }
  const tb::Fact *f = tbhook::fact_by_rob(l.uop().rob_idx);
  const bool plain = f && f->is_load && f->rd_valid && (f->inst & 0x7f) == 0x03;
  xlen_t v = 0;
  { static const char *dbg = std::getenv("MSD_DBG_PC");   // MSD_DBG_PC=<hex pc>: dump the STQ view of the stale-value computation of this pc's loads
    if (dbg && f && f->pc == (xlen_t)std::strtoull(dbg, nullptr, 16)) {
      constexpr uint64_t XB = XLEN / 8; const uint64_t W = l.paddr & ~(XB - 1);
      std::fprintf(stderr, "[MSDBG] cyc=%lld load rob=%d pc=%llx W=%llx paddr=%llx defer=%d skip=%llx stq_head=%u count=%u snap=%u/%u\n", (long long)sim_time, (int)l.uop().rob_idx, (unsigned long long)f->pc, (unsigned long long)W, (unsigned long long)l.paddr, (int)defer,
                   (unsigned long long)ml.skip, (unsigned)pnxt.stq_head, (unsigned)pnxt.stq_count, (unsigned)l.snap_flag, (unsigned)l.snap_idx);
      for (uint32_t rank = 0; rank < pnxt.stq_count; rank++) {
        const uint32_t j = (pnxt.stq_head + rank) % STQ_SIZE; const PStq &t = pq_.stq.d(j); const MsStq &m = ms_stq_[j];
        std::fprintf(stderr, "[MSDBG]   (any) rank=%u stq=%u pc=%x va_v=%d pa_v=%d paddr=%llx m.init=%d m.v=%d m.w=%llx m.atnt=%d\n", rank, j, (unsigned)t.pc, (int)t.va_v, (int)t.pa_v, (unsigned long long)t.paddr, (int)m.init, (int)m.v, (unsigned long long)m.w, (int)m.atnt);
        if (!m.v || m.w != W) continue;
        std::fprintf(stderr, "[MSDBG]   rank=%u stq=%u pc=%x cmt=%d done=%d suppress=%d data_v=%d old=%llx new=%llx rs2=%llx skipbit=%d\n", rank, j, (unsigned)t.pc, (int)t.cmt, (int)t.done, (int)t.suppress, (int)t.data_v,
                     (unsigned long long)m.old_, (unsigned long long)m.new_, (unsigned long long)m.rs2, (int)(ml.skip >> j & 1));
      } } }
  if (msd::trace_on() && trace_win::ok() && plain) {
    xlen_t sv = 0; const bool got = ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, defer, sv);
    std::fprintf(stderr, "[MSL] cyc=%lld rob=%d p%u pc=%llx defer=%d atnt=%d stale_calc=%d v=%llx true=%llx\n", (long long)sim_time, (int)l.uop().rob_idx, (unsigned)dst,
                 (unsigned long long)f->pc, (int)defer, (int)ml.atnt, (int)got, (unsigned long long)sv, (unsigned long long)f->rd_value);
  }
  // A load the function model did not execute (its true address faults or is blocked: wrong path) but that still executes in the RTL
  // (either because its stale base register gave it a valid address, or because a speculative store overwrote its PC in refcpu RAM so
  // TraceBridge blocked it as StaleIcache) writes the memory value there into its destination: the register is stale (its true value is "unchanged").
  const bool ghost_base = f && f->is_load && !f->rd_valid && (f->inst & 0x7f) == 0x03 && ((f->inst >> 7) & 31) != 0;
  const bool ghost = ghost_base && ml.atnt;
  const bool ghost_ic = ghost_base && f->blocked == tb::Blocked::StaleIcache;
  // STLF extracts from the store data at the load/store relative offset. Rebuilding
  // an aligned memory word loses bytes for a misaligned store/load spanning two words.
  if (ml.forwarded && !defer && !l.second && plain && f->blocked == tb::Blocked::MemMisalign) {
    msd::release(dst);
    if (ml.cam_val != f->rd_value) msd::set_taint(dst, true, ml.cam_val, 1);
    return;
  }
  if (ml.atnt) {
    msd::clear_one(dst);
    if (ghost) { if (ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, defer, v)) msd::set_taint(dst, true, v, 1); }
    else if (plain && ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, defer, v) && v != f->rd_value) msd::set_taint(dst, true, v, 1);
  } else if (defer) {
    msd::clear_one(dst);
    // (the value of the DCache read: the one the L1 CAM pass recorded; the memory image of the write-back cycle may already hold stores the read did not see)
    const bool have = ml.cam_ok ? (v = (xlen_t)ml.cam_val, true) : ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, true, v);
    if (ghost_ic && have) { msd::set_taint(dst, true, v, 0); ms_ldq_[idx].early_clean = false; }
    else {
      if (plain && have && v != f->rd_value) msd::set_taint(dst, true, v, 0);
      ms_ldq_[idx].early_clean = !(plain && have && v != f->rd_value);
    }
  } else {
    const bool keep = ml.early_clean && (!msd::active_cnt || !msd::taint[dst].t);   // (before release: the register holds the clean value of this load's early write-back)
    msd::release(dst);
    if (ghost_ic && ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, false, v)) msd::set_taint(dst, true, v, 1, keep);
    else if (plain && ms_load_value(pnxt, pq_.stq.d_data(), ms_stq_, l, ml, false, v) && v != f->rd_value) msd::set_taint(dst, true, v, 1, keep);
  }
}
