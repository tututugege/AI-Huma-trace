// The staged LSU: requests phase functions (see RealLsuPipe.cpp, docs/LSU_PIPE.md).
#include "LsuPipeInternal.h"
#include "AguPorts.h"
#include "DseCap.h"
#include "ViptDataChecker.h"

void RealLsu::mmio_out() {
  out.peripheral_req->is_mmio = false;
  if (!mmio_resp_q_.ready) return;
  const UncachedUnit &u = cur_.uncached_unit;
  const bool valid_post_resp = u.valid && !mmio_resp_q_.is_mmio;
  const bool kill_ld = u.is_load && (in.rob_bcast->flush || (in.dec_bcast->mispred && !u.is_amo));
  const bool send = valid_post_resp && !kill_ld;
  out.peripheral_req->is_mmio = send;
  if (send) {
    out.peripheral_req->wen = !u.is_load;
    out.peripheral_req->mmio_addr = u.addr;
    out.peripheral_req->mmio_wdata = u.wdata;
    out.peripheral_req->mmio_fun3 = u.func3;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// Allocation
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::dis2lsu() {
  const DisLsuIO &d = (*in.dis2lsu);
  for (int i = 0; i < MAX_LDQ_DISPATCH_WIDTH; i++) {
    if (!d.ldq_alloc_req[i]) continue;
    const UopS &u = uop_pool[d.ldq_id[i]];
    PLdMeta &m = pq_.ldmeta.w(u.ldq_idx);
    m = {};
    m.v = 1;
    pnxt.ldmeta_mask |= 1ULL << u.ldq_idx;
    m.id = d.ldq_id[i];
    m.rob_idx = u.rob_idx;
    m.rob_flag = u.rob_flag;
    m.pc = static_cast<uint32_t>(u.dbg.pc);
    const uint16_t lx = MemDepPred::idx(m.pc);
    m.mdp = lx;
    const bool active = mdp_.ssit_ld_v[lx] && (mdp_.ssit_ld_conf[lx] >= MemDepPred::kConfTh);
    m.ss_v = active ? 1 : 0;
    m.ssid = active ? mdp_.ssit_ld_id[lx] : 0;
  }
  for (int i = 0; i < MAX_STQ_DISPATCH_WIDTH; i++) {
    if (!d.alloc_req[i]) continue;
    const UopS &u = uop_pool[d.id[i]];
    if (pnxt.stq_count >= (uint32_t)g_dse.stq) continue;
    if (u.stq_flag != stq_tail_flag(pnxt.stq_head, pnxt.stq_count, pnxt.stq_head_flag)) continue;
    const uint32_t stq_slot = (pnxt.stq_head + pnxt.stq_count) % STQ_SIZE;
    PStq &e = pq_.stq.w(stq_slot);
    e = {};
    ms_stq_[stq_slot] = {};
    e.rob_idx = u.rob_idx;
    e.rob_flag = u.rob_flag;
    e.pc = u.dbg.pc;
    e.func3 = u.func3;
    {
      const uint16_t sx = MemDepPred::idx(e.pc);
      e.mdp = sx;
      e.ss_v = mdp_.ssit_st_v[sx] ? 1 : 0;
      e.ssid = e.ss_v ? mdp_.ssit_st_id[sx] : 0;
    }
    if (i == 0 && d.amo_rmw) {
      Assert(pcur_.amo_st == AMO_IDLE && "lp_amo busy on AMO.RMW dispatch");
      pnxt.amo_st = AMO_WAIT;
      pnxt.amo_stq = stq_slot;
      pnxt.amo_rob = u.rob_idx;
      pnxt.amo_rob_flag = u.rob_flag;
      pnxt.amo_op = d.amo_op;
      pnxt.amo_id = d.id[0];
      pnxt.amo_rs2_v = 0;
      pnxt.amo_rs2 = 0;
      pnxt.amo_rwait = 0;
      pnxt.amo_rtype = 0;
    }
    pnxt.stq_count++;
  }
}

// 1-entry Post-STQ AMO.RMW engine transitions reading registered pcur_ state (matches RTL lp_amo.sv 1:1)
void RealLsu::amo_step() {
  const lp::LsuPipeState &pcur = pcur_;
  if (pcur.amo_st == AMO_WAIT) {
    const PStq &sq_a = pq_.stq.q(pcur.amo_stq);
    if (sq_a.pf || sq_a.ma) {
      pnxt.amo_st = AMO_WB;
      pnxt.amo_pf = sq_a.pf;
      pnxt.amo_ma = sq_a.ma;
      pnxt.amo_vaddr = sq_a.vaddr;
      pnxt.amo_dest = 0;
      pnxt.amo_is_w = ((sq_a.func3 & 3u) == 2u) ? 1 : 0;
      pnxt.amo_mmio = 0;
      pnxt.amo_old = 0;
      pnxt.amo_id = sq_a.id;
    } else if (sq_a.pa_v && pcur.amo_rs2_v && (pcur.stq_head == pcur.amo_stq) && !wcb_any_valid(pq_.wcb)) {
      pnxt.amo_st = AMO_RD;
      pnxt.amo_pf = 0;
      pnxt.amo_ma = 0;
      pnxt.amo_paddr = sq_a.paddr;
      pnxt.amo_vaddr = sq_a.vaddr;
      pnxt.amo_mmio = sq_a.mmio;
      pnxt.amo_is_w = ((sq_a.func3 & 3u) == 2u) ? 1 : 0;
      pnxt.amo_dest = sq_a.dest_preg;
      pnxt.amo_id = sq_a.id;
      pnxt.amo_rwait = 0;
      pnxt.amo_rtype = 0;
    }
  } else if (pcur.amo_st == AMO_RD && !pcur.amo_mmio) {
    if (pcur.amo_rwait > 0) {
      const bool hit_w = pw.fill && (pcur.amo_rtype == (uint8_t)ReplayType::MSHR_HIT) &&
                         cache_line_match(pcur.amo_paddr, pw.fill_addr);
      const bool full_w = pw.fill && (pcur.amo_rtype == (uint8_t)ReplayType::MSHR_FULL);
      pnxt.amo_rwait = (hit_w || full_w) ? 0 : (pcur.amo_rwait - 1);
    }
  } else if (pcur.amo_st == AMO_COMP && !in.rob_bcast->flush) {
    const uint64_t new_val = amo_alu(pcur.amo_op, static_cast<bool>(pcur.amo_is_w), pcur.amo_old, pcur.amo_rs2);
    PStq &s = pq_.stq.w(pcur.amo_stq);
    s.data = new_val;
    s.data_v = 1;
    pnxt.amo_st = AMO_WB;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// flush / mispredict / clear_mask
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::flush() {
  if (in.rob_bcast->flush) {
    msd::clear_all();  // every stale value dies with the flush
    for (uint64_t m = pcur_.ldmeta_mask | pnxt.ldmeta_mask; m; m &= m - 1) {
      const int i = __builtin_ctzll(m);
      if (pq_.ldmeta.d(i).v) pq_.ldmeta.w(i).v = 0;
    }
    for (uint64_t m = uint64_t(pcur_.ldq_mask) | pq_.ldq.dirty_mask(); m; m &= m - 1) {
      const int i = __builtin_ctzll(m);
      if (pq_.ldq.d(i).st != L_EMPTY) pq_.ldq.w(i).st = L_EMPTY;
    }
    for (uint64_t m = pcur_.rawq_mask | pnxt.rawq_mask; m; m &= m - 1) {
      const int r = __builtin_ctzll(m);
      if (pq_.rawq.d(r).v) pq_.rawq.w(r).v = 0;
    }
    mdp_.rawq_trn = 0;
    const uint32_t keep = std::min<uint32_t>(pnxt.stq_ccount, pnxt.stq_count);
    pnxt.stq_count = pnxt.stq_ccount = keep;
    pnxt.stq_commit = stq_idx_after(pnxt.stq_head, keep);
    const bool keep_store = nxt.uncached_unit.valid && !nxt.uncached_unit.is_load &&
                            stq_idx_alive_after_flush(nxt.uncached_unit.idx, pnxt.stq_head, keep) &&
                            pq_.stq.d(nxt.uncached_unit.idx).mmw;
    if (!keep_store) {
      nxt.uncached_unit.valid = false;
      nxt.uncached_unit.is_amo = false;
    }
    pnxt.amo_st = AMO_IDLE;
    pnxt.amo_rs2_v = 0;
  }

  if (nxt.lrsc_unit.reserve_valid && nxt.lrsc_unit.reserve_spec) {
    for (int i = 0; i < COMMIT_WIDTH; i++) {
      const auto &ce = in.rob_commit->commit_entry[i];
      if (ce.valid && ce.uop->rob_idx == nxt.lrsc_unit.reserve_rob_idx &&
          ce.uop->rob_flag == nxt.lrsc_unit.reserve_rob_flag) {
        nxt.lrsc_unit.reserve_spec = false;
      }
    }
  }
  if (in.rob_bcast->flush) {
    // Clear speculative LR on any ROB flush; clear any reservation on trap/interrupt (R-7 alignment).
    if (in.rob_bcast->exception || nxt.lrsc_unit.reserve_spec)
      nxt.lrsc_unit.reserve_valid = false;
  }

  const DecBroadcastIO &dec = (*in.dec_bcast);
  if (dec.mispred) {
    for (uint64_t m = pcur_.ldmeta_mask | pnxt.ldmeta_mask; m; m &= m - 1) {
      const int i = __builtin_ctzll(m);
      const PLdMeta &lm = pq_.ldmeta.d(i);
      if (lm.v && is_younger_rob(lm.rob_idx, lm.rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag))
        pq_.ldmeta.w(i).v = 0;
    }
    for (uint64_t m = uint64_t(pcur_.ldq_mask) | pq_.ldq.dirty_mask(); m; m &= m - 1) {
      const int i = __builtin_ctzll(m);
      const PLdq &l = pq_.ldq.d(i);
      if (l.st != L_EMPTY && is_younger_rob(l.uop().rob_idx, l.uop().rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag))
        pq_.ldq.w(i).st = L_EMPTY;
    }
    for (uint64_t m = pcur_.rawq_mask | pnxt.rawq_mask; m; m &= m - 1) {
      const int r = __builtin_ctzll(m);
      const PRawEnt &rr = pq_.rawq.d(r);
      if (rr.v && is_younger_rob(rr.rob_idx, rr.rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag)) {
        pq_.rawq.w(r).v = 0;
        mdp_.rawq_trn &= ~(1ULL << r);
      }
    }
    uint32_t keep = pnxt.stq_count;
    for (uint32_t i = pnxt.stq_ccount; i < pnxt.stq_count; i++) {
      const PStq &st = pq_.stq.d((pnxt.stq_head + i) % STQ_SIZE);
      if (is_younger_rob(st.rob_idx, st.rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag)) {
        keep = i;
        break;
      }
    }
    pnxt.stq_count = keep;
    UncachedUnit &u = nxt.uncached_unit;
    if (u.valid && (u.is_load ? (!u.is_amo && pq_.ldq.d(u.idx).st == L_EMPTY)
                              : !stq_idx_alive_after_flush(u.idx, pnxt.stq_head, pnxt.stq_count))) {
      u.valid = false;
      u.is_amo = false;
    }
    Assert(pcur_.amo_st == AMO_IDLE ||
           !is_younger_rob(pcur_.amo_rob, pcur_.amo_rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag));
    if (nxt.lrsc_unit.reserve_valid && nxt.lrsc_unit.reserve_spec &&
        is_younger_rob(nxt.lrsc_unit.reserve_rob_idx, nxt.lrsc_unit.reserve_rob_flag, dec.redirect_rob_idx, dec.redirect_rob_flag))
      nxt.lrsc_unit.reserve_valid = false;
    pnxt.stq_ccount = std::min<uint32_t>(pnxt.stq_ccount, pnxt.stq_count);
    pnxt.stq_commit = stq_idx_after(pnxt.stq_head, pnxt.stq_ccount);
  }
  if (in.rob_bcast->flush || dec.mispred) {  // replay registers & post-DTLB violation check of dead entries
    for (int r = 0; r < RP_MAX; r++)
      if (pnxt.rp[r].v && pq_.ldq.d(pnxt.rp[r].ldq).st == L_EMPTY) pnxt.rp[r].v = 0;
    if (pnxt.srp.v && stq_rank(pnxt.srp.ldq, pnxt.stq_head) >= pnxt.stq_count) pnxt.srp.v = 0;
    for (int k = 0; k < STA; k++)
      if (pnxt.sta_chk[k].v &&
          (in.rob_bcast->flush || stq_rank(pnxt.sta_chk[k].stq, pnxt.stq_head) >= pnxt.stq_count))
        pnxt.sta_chk[k].v = 0;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// L1 -> DCache request and the L1/L2 pipeline register
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::lsu2dcache() {
  lsu2dcache_ldq();
  lsu2dcache_stq();
}

void RealLsu::lsu2dcache_ldq() {
  const uint16_t eff_asid = lsu_eff_asid();
  auto &ports = out.lsu2dcache->req_ports.load_ports;
  for (int i = 0; i < LSU_LDU_COUNT; i++) {
    ports[i].valid = ports[i].replay = false;
    ports[i].pa_known = true;
    ports[i].utag = 0;
    ports[i].utag_valid = false;
    ports[i].utag_bypass = false;
  }
  for (int k = 0; k < LD; k++) {
    const PL1 &l = pw.l1[k];
    if (!l.v) continue;
    const PLdq &er = pq_.ldq.d(l.ldq);
    Assert(!(l.spec_w && er.st != L_PIPE));
    if (er.st != L_PIPE) continue;  // killed in this cycle
    PL12 &sl = pnxt.l12[k];
    sl.v = 1;
    sl.ldq = l.ldq;
    sl.need_tlb = l.need_tlb ? 1 : 0;
    sl.phys = l.phys >= 0 ? static_cast<uint8_t>(l.phys) : 0;
    sl.vaddr = er.vaddr;
    sl.pa_v = er.pa_v;
    sl.paddr_reg = er.paddr;
    sl.mmio_reg = er.mmio;
    sl.ma = er.ma;
    sl.dcblk = 0;
    sl.replay = l.replay ? 1 : 0;
    sl.spec_w = l.spec_w ? 1 : 0;
    sl.spec_preg = l.spec_preg;
    uint8_t ep = er.epoch;
    // A1-v2 Lever 2: allow DTLB-miss replays to launch VIPT DCache in parallel with C2 DTLB hit!
    if (in.top_in->dcache2lsu.load_retry_busy[k]) {
      sl.dcblk = 1;
    } else if (!er.ma) {
      ep = (ep + 1) & ((1u << EPOCH_W) - 1);
      pq_.ldq.w(l.ldq).epoch = ep;
      ports[k].valid = true;
      ports[k].pa_known = er.pa_v;
      ports[k].addr = er.pa_v ? uint64_t(er.paddr) : 0ULL;
      ports[k].req_id = (uint32_t(ep) << LDQ_IDX_WIDTH) | l.ldq;
      ports[k].pc = er.pc();
      ports[k].vaddr = er.vaddr;
      ports[k].replay = er.rtype != (uint8_t)ReplayType::HIT;
      ports[k].utag = dcache_utag_hash10(er.vaddr, eff_asid);
      ports[k].utag_valid = true;
      ports[k].utag_bypass = er.utag_replayed;
    }
    sl.epoch = ep;
  }
  // Scheme A: latch alive STA slots into ps12_q[0..STA-1] for Cycle-2 pure-FF 5-port DTLB translation
  for (int k = 0; k < STA; k++) {
    const PSta &s1 = pw.s1[k];
    if (!s1.v) continue;
    if (stq_rank(s1.stq, pnxt.stq_head) >= pnxt.stq_count) continue;  // killed in this cycle
    const PStq &sr = pq_.stq.d(s1.stq);
    PS12 &ss = pnxt.s12[k];
    ss.v = 1;
    ss.stq = s1.stq;
    ss.phys = s1.phys >= 0 ? static_cast<uint8_t>(s1.phys) : 0;
    ss.replay = s1.replay ? 1 : 0;
    ss.vaddr = sr.vaddr;
    ss.ma = sr.ma;
    ss.rob_idx = sr.rob_idx;
    ss.rob_flag = sr.rob_flag;
  }
  // Post-STQ lp_amo DCache load launch on idle port 0 (req_id idx == 63 >= LSU_RQ_SIZE; VIPT va preserved)
  if (pcur_.amo_st == AMO_RD && !pcur_.amo_mmio && pcur_.amo_rwait == 0 &&
      !(raw_ld_ & 1u) && !in.top_in->dcache2lsu.load_retry_busy[0] && !in.rob_bcast->flush) {
    Assert(!ports[0].valid && "lp_amo collided with lsu2dcache_ldq port 0");
    const uint8_t ep_next = (pcur_.amo_ep + 1u) & ((1u << EPOCH_W) - 1u);
    pnxt.amo_ep = ep_next;
    pnxt.amo_st = AMO_RD_WAIT;
    ports[0].valid = true;
    ports[0].pa_known = true;
    ports[0].addr = pcur_.amo_paddr;
    ports[0].req_id = (uint32_t(ep_next) << LDQ_IDX_WIDTH) | 63u;
    ports[0].pc = 0;
    ports[0].vaddr = pcur_.amo_vaddr;
    ports[0].replay = true;
    ports[0].utag = 0;
    ports[0].utag_valid = false;
    ports[0].utag_bypass = true;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// committed-store drain (Opt-4B: 4x64B VIPT-safe post-commit Micro-WCB + MMIO store head)
//   1. head store, when MMIO and uncommitted-to-bus, takes the uncached unit;
//   2. Micro-WCB drains oldest ready entry (THRESH=0, DRAIN=1 -> DCache store port 0);
//   3. up to LSU_WCB_ENQ_W=4 committed non-MMIO stores from cycle-start STQ head enqueue/coalesce into Micro-WCB
//      (strict NO_DUP_LINE, MAX_ALLOC=1, 2-bit vcolor isolation, 100% pure-FF decoupled from dcache store_resps)
//      and retire atomically from STQ in the same cycle.
// ---------------------------------------------------------------------------------------------------------------
void RealLsu::lsu2dcache_stq() {
  auto &ports = out.lsu2dcache->req_ports.store_ports;
  for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
    ports[i].valid = ports[i].replay = false;
    ports[i].wmask = 0;
    ports[i].dbg_bmask = 0;
  }
  const uint32_t n = std::min<uint32_t>(pcur_.stq_ccount, pnxt.stq_count);  // H: stores committed at the cycle start
  mmio_store_issue(n);
  bool drain_issued[LSU_WCB_ENTRIES] = {};
  wcb_drain(drain_issued);
  wcb_enq_from_stq(n, drain_issued);
}

// 1. the head store, when MMIO, takes the uncached unit
void RealLsu::mmio_store_issue(uint32_t n) {
  const uint32_t h = pnxt.stq_head;
  const PStq &sq = pq_.stq.q(h);
  if (n > 0 && sq.cmt && !sq.done && !sq.mmw && sq.mmio && !cur_.uncached_unit.valid) {
    PStq &s = pq_.stq.w(h);
    UncachedUnit &u = nxt.uncached_unit;
    u.valid = true;
    u.is_load = false;
    u.is_amo = false;
    u.addr = s.paddr;
    u.wdata = s.data;
    u.func3 = s.func3;
    u.idx = h;
    s.mmw = 1;
  }
}

// 2. Micro-WCB drain: THRESH=0, DRAIN=1 -> pick oldest ready (pure FF rwait <= 1) WCB entry on store port 0
void RealLsu::wcb_drain(bool drain_issued[LSU_WCB_ENTRIES]) {
  const lp::LsuPipeState &pcur = pcur_;
  auto &ports = out.lsu2dcache->req_ports.store_ports;
  bool rdy[LSU_WCB_ENTRIES] = {};
  for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
    if (pq_.wcb.q(k).st != WCB_VALID) continue;
    if (pq_.wcb.d(k).rwait > 0) pq_.wcb.w(k).rwait--;
    rdy[k] = pq_.wcb.q(k).rwait <= 1;
  }
  if (in.top_in->dcache2lsu.store_retry_busy[0]) return;
  int pick = -1;
  for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
    if (!rdy[k]) continue;
    bool older_rdy = false;
    for (int m = 0; m < LSU_WCB_ENTRIES; m++) {
      if (m != k && rdy[m] && pcur.wcb_age_lt[m][k]) {
        older_rdy = true;
        break;
      }
    }
    if (!older_rdy) {
      pick = k;
      break;
    }
  }
  if (pick < 0) return;
  const PWcbE &e = pq_.wcb.q(pick);
  const uint8_t wm = wcb_word_mask(e.byte_mask);
  Assert(wm != 0 && "Micro-WCB entry has empty word mask");
  auto &p = ports[0];
  p.valid = true;
  p.addr = static_cast<uint64_t>(e.line) << 6;
  p.req_id = static_cast<uint32_t>(pick);
  p.replay = e.rtype != static_cast<uint8_t>(ReplayType::HIT);
  p.vcolor = e.vcolor;
  p.wmask = wm;
  p.utag = e.utag;
  p.utag_valid = e.utag_valid;
  if (g_vipt_dc.enabled) {
    p.dbg_bmask = e.byte_mask;
    p.dbg_data = wcb_dbg_cur_[pick];
  }
  pq_.wcb.w(pick).st = WCB_INFLIGHT;
  drain_issued[pick] = true;
}

// 3. Micro-WCB enqueue from STQ head (100% pure-FF pcur.wcb + pcur.stq + drain_issued, zero dcs_replay dep!)
void RealLsu::wcb_enq_from_stq(uint32_t n, const bool drain_issued[LSU_WCB_ENTRIES]) {
  const lp::LsuPipeState &pcur = pcur_;
  int free_slot = -1;
  for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
    if (pq_.wcb.q(k).st == WCB_INVALID) {
      free_slot = k;
      break;
    }
  }
  int alloc_slot = -1;
  uint32_t alloc_line = 0;
  uint8_t alloc_vcolor = 0;
  auto overlay_dbg_store = [&](int slot, const PStq &st, uint32_t stq_idx) {
    if (!g_vipt_dc.enabled) return;
    const MsStq &m = ms_stq_[stq_idx];
    const uint64_t raw = (m.v && m.amo) ? (m.new_ >> (8 * m.off)) : uint64_t(st.data);
    const uint64_t dw = raw << (8u * (st.paddr & 7u));
    const uint8_t strb = get_store_strb(st.paddr, st.func3);
    const uint32_t widx = (st.paddr >> 3) & 7u;
    for (uint32_t b = 0; b < 8u; b++) {
      if ((strb >> b) & 1u) {
        wcb_dbg_nxt_[slot][widx * 8u + b] = static_cast<uint8_t>((dw >> (8u * b)) & 0xFFu);
      }
    }
  };
  const uint32_t lim = std::min<uint32_t>(n, LSU_WCB_ENQ_W);
  for (uint32_t rank = 0; rank < lim; rank++) {
    const uint32_t j = (pcur.stq_head + rank) % STQ_SIZE;
    const PStq &sc = pq_.stq.q(j);
    if (sc.done) continue;   // suppressed / failed SC / completed MMIO: retires directly
    if (sc.mmio) break;      // pending MMIO store must complete at STQ head first
    const uint32_t line = static_cast<uint32_t>(sc.paddr >> 6);
    const uint8_t vcolor = static_cast<uint8_t>((sc.vaddr >> 12) & 3u);
    const uint64_t smask = wcb_byte_mask(sc.paddr, ld_width(sc.func3));
    Assert(smask != 0 && "committed store has empty byte mask");
    int hit_pcur = -1;
    for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
      if (pq_.wcb.q(k).st != WCB_INVALID && pq_.wcb.q(k).line == line) {
        hit_pcur = k;
        break;
      }
    }
    if (hit_pcur >= 0) {
      const PWcbE &wq = pq_.wcb.q(hit_pcur);
      const bool can_merge = (wq.st == WCB_VALID) && !drain_issued[hit_pcur] &&
                             (wq.vcolor == vcolor) && !sc.lrsc;
      if (!can_merge) break;
      pq_.wcb.w(hit_pcur).byte_mask |= smask;
      overlay_dbg_store(hit_pcur, sc, j);
      pw.wcb_enq_pop |= static_cast<uint8_t>(1u << rank);
    } else if (alloc_slot >= 0 && alloc_line == line) {
      if (alloc_vcolor != vcolor || sc.lrsc) break;
      pq_.wcb.w(alloc_slot).byte_mask |= smask;
      overlay_dbg_store(alloc_slot, sc, j);
      pw.wcb_enq_pop |= static_cast<uint8_t>(1u << rank);
    } else {
      if (alloc_slot >= 0 || free_slot < 0) break;  // MAX_ALLOC=1 or WCB full
      alloc_slot = free_slot;
      alloc_line = line;
      alloc_vcolor = vcolor;
      PWcbE &w = pq_.wcb.w(alloc_slot);
      w = PWcbE{};
      w.st = WCB_VALID;
      w.line = line;
      w.vcolor = vcolor;
      w.utag = dcache_utag_hash10(sc.vaddr, lsu_eff_asid());
      w.utag_valid = true;
      w.byte_mask = smask;
      if (g_vipt_dc.enabled) std::memset(wcb_dbg_nxt_[alloc_slot], 0, 64);
      overlay_dbg_store(alloc_slot, sc, j);
      for (int m = 0; m < LSU_WCB_ENTRIES; m++) {
        if (m != alloc_slot) {
          pnxt.wcb_age_lt[m][alloc_slot] = true;
          pnxt.wcb_age_lt[alloc_slot][m] = false;
        }
      }
      pw.wcb_enq_pop |= static_cast<uint8_t>(1u << rank);
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------
// STQ retire, wake-up pass (events of this cycle -> LDQ entries), replay-register fill
// ---------------------------------------------------------------------------------------------------------------
// the RTL's code of a DTLB result in the LSU_PIPE_EVT print: miss 0, hit 1, page fault 2
static int tlb_code(TlbMmu::Result r) { return r == TlbMmu::Result::OK ? 1 : r == TlbMmu::Result::FAULT ? 2 : 0; }

// the end of the request phase: retire, events, wake-ups, replay picks (in this order)
void RealLsu::check() {
  stq_retire();
  print_events();
  wake_loads();
  fill_replay_registers();
}

// STQ retire: up to RETIRE_PORTS done or Micro-WCB-enqueued stores leave the head (pure FF + wcb_enq_pop)
void RealLsu::stq_retire() {
  const lp::LsuPipeState &pcur = pcur_;
  int ret = 0;
  while (ret < RETIRE_PORTS && pnxt.stq_ccount > 0 && pnxt.stq_count > 0 &&
         (uint32_t)ret < pcur.stq_ccount && (uint32_t)ret < pcur.stq_count &&
         (pq_.stq.q(pnxt.stq_head).done || ((pw.wcb_enq_pop >> ret) & 1u))) {
    pw.ev_ret |= (stq_mask_t)1 << pnxt.stq_head;
    pnxt.stq_count--;
    pnxt.stq_ccount--;
    pnxt.stq_head = (pnxt.stq_head + 1) % STQ_SIZE;
    if (pnxt.stq_head == 0) pnxt.stq_head_flag = !pnxt.stq_head_flag;
    ret++;
  }
  LP_PORT_CHECK(ret, RETIRE_PORTS, "stq_retire");
}


// LSU_PIPE_EVT=1: the per-cycle LSU boundary events (the RTL test bench prints the same)
void RealLsu::print_events() {
  if (sim_env().lsu_pipe_evt) {  // debug aid: per-cycle LSU boundary events (matches the RTL tb print)
    std::fprintf(stderr, "E t=%lld wb:", (long long)sim_time);
    for (int p = 0; p < LD; p++)
      if (out.lsu2exe.wb_req[p].valid) std::fprintf(stderr, " %d=r%d/p%d/e%d", p, (int)out.lsu2exe.wb_req[p].uop->rob_idx, (int)out.lsu2exe.wb_req[p].uop->dest_preg,
                                                       (int)out.lsu2exe.wb_req[p].uop.dest_en),
        std::fprintf(stderr, "/v%x/d%x/f%d%d", (unsigned)out.lsu2exe.wb_req[p].uop.result, (unsigned)out.lsu2exe.wb_req[p].uop.diag_val,
                     (int)out.lsu2exe.wb_req[p].uop.page_fault_load, (int)out.lsu2exe.wb_req[p].uop.page_fault_store);
    std::fprintf(stderr, " sta:");
    for (int p = 0; p < STA; p++)
      if (out.lsu2exe.sta_wb_req[p].valid) std::fprintf(stderr, " %d=r%d", p, (int)out.lsu2exe.sta_wb_req[p].uop->rob_idx),
        std::fprintf(stderr, "/v%x/d%x/f%d", (unsigned)out.lsu2exe.sta_wb_req[p].uop.result, (unsigned)out.lsu2exe.sta_wb_req[p].uop.diag_val,
                     (int)out.lsu2exe.sta_wb_req[p].uop.page_fault_store);
    std::fprintf(stderr, " dl:");
    for (int p = 0; p < LD; p++) {
      const auto &q = out.lsu2dcache->req_ports.load_ports[p];
      if (q.valid) std::fprintf(stderr, " %d=%x/%x", p, (unsigned)q.addr, (unsigned)(q.req_id & 0x7fffffffu));
    }
    std::fprintf(stderr, " ds:");
    for (int p = 0; p < DCACHE_STORE_PORTS; p++) {
      const auto &q = out.lsu2dcache->req_ports.store_ports[p];
      if (q.valid) std::fprintf(stderr, " %d=%x/%d", p, (unsigned)q.addr, (int)q.req_id);
    }
    std::fprintf(stderr, " mmu:");
    for (int p = 0; p < LD; p++)
      if (tlb_req_[p].valid) std::fprintf(stderr, " L%d=%d", p, (int)pw.l1[p].ldq);
    for (int p = 0; p < STA; p++)
      if (tlb_req_[LD + p].valid) std::fprintf(stderr, " S%d=%d", p, (int)pw.s1[p].stq);
    std::fprintf(stderr, " d: sf=%d lf=%d tl=%d/%d cp=%d", (int)out.lsu2dis.stq_free, (int)out.lsu2dis.ldq_free, (int)out.lsu2dis.stq_tail,
                 (int)out.lsu2dis.stq_tail_flag, (int)out.lsu2rob.committed_store_pending);
    {
      unsigned dsa = 0, dla = 0, cm = 0;
      for (int i = 0; i < MAX_STQ_DISPATCH_WIDTH; i++) dsa |= (unsigned)in.dis2lsu->alloc_req[i] << i;
      for (int i = 0; i < MAX_LDQ_DISPATCH_WIDTH; i++) dla |= (unsigned)in.dis2lsu->ldq_alloc_req[i] << i;
      for (int i = 0; i < COMMIT_WIDTH; i++) cm |= (unsigned)in.rob_commit->commit_entry[i].valid << i;
      std::fprintf(stderr, " b: mp=%d fl=%d dsa=%x dla=%x cm=%x", (int)in.dec_bcast->mispred, (int)in.rob_bcast->flush,
                   dsa, dla, cm);
    }
    std::fprintf(stderr, " in:");
    for (int p = 0; p < LD; p++)
      if (tlb_resp_[p].valid) std::fprintf(stderr, " ml%d=%d/%x", p, tlb_code(tlb_resp_[p].result), (unsigned)tlb_resp_[p].paddr);
    for (int p = 0; p < STA; p++)
      if (tlb_resp_[LD + p].valid) std::fprintf(stderr, " ms%d=%d/%x", p, tlb_code(tlb_resp_[LD + p].result), (unsigned)tlb_resp_[LD + p].paddr);
    for (int p = 0; p < LD; p++) {
      const auto &r = in.top_in->dcache2lsu.resp_ports.load_resps[p];
      if (r.valid) std::fprintf(stderr, " dr%d=%x/%d", p, (unsigned)(r.req_id & 0x7fffffffu), (int)r.replay);
    }
    for (int p = 0; p < DCACHE_STORE_PORTS; p++) {
      const auto &r = in.top_in->dcache2lsu.resp_ports.store_resps[p];
      if (r.valid) std::fprintf(stderr, " sr%d=%d/%d", p, (int)r.req_id, (int)r.replay);
    }
    if (in.top_in->dcache2lsu.mshr_fill) std::fprintf(stderr, " fill=%x", (unsigned)(in.top_in->dcache2lsu.mshr_fill_addr >> 6));
    for (int p = 0; p < LD; p++) if (in.top_in->dcache2lsu.load_retry_busy[p]) std::fprintf(stderr, " rb%d", p);
    for (int p = 0; p < DCACHE_STORE_PORTS; p++) if (in.top_in->dcache2lsu.store_retry_busy[p]) std::fprintf(stderr, " sb%d", p);
    std::fprintf(stderr, " ai:");
    for (int p = 0; p < MAX_LDQ_DISPATCH_WIDTH; p++)
      if (out.lsu2dis.ldq_alloc_valid[p]) std::fprintf(stderr, " %d", (int)out.lsu2dis.ldq_alloc_idx[p]);
    std::fprintf(stderr, " x:");
    for (int p = 0; p < LSU_SDU_COUNT; p++)
      if (in.exe2lsu->sdu_req[p].valid) std::fprintf(stderr, " D%d=%d", p, (int)in.exe2lsu->sdu_req[p].uop->stq_idx);
    for (int p = 0; p < LSU_AGU_COUNT; p++)
      if (in.exe2lsu->agu_req[p].valid && in.exe2lsu->agu_req[p].uop.op == UOP_STA)
        std::fprintf(stderr, " A%d=%d", agu::st_slot(p), (int)in.exe2lsu->agu_req[p].uop->stq_idx);
    for (int p = 0; p < LSU_AGU_COUNT; p++)
      if (in.exe2lsu->agu_req[p].valid && in.exe2lsu->agu_req[p].uop.op == UOP_LOAD)
        std::fprintf(stderr, " G%d=%d", p, (int)in.exe2lsu->agu_req[p].uop->ldq_idx);
    if (const char *si = sim_env().lsu_pipe_stq) {
      const PStq &q = pq_.stq.q(std::atoi(si));  // registers at the start of the cycle (RTL prints the registers)
      std::fprintf(stderr, " Q[%s]: va=%d pa=%d dv=%d pf=%d wbp=%d wbd=%d cmt=%d mmw=%d done=%d", si, (int)q.va_v, (int)q.pa_v, (int)q.data_v, (int)q.pf,
                   (int)q.wbp, (int)q.wbd, (int)q.cmt, (int)q.mmw, (int)q.done);
    }
    std::fprintf(stderr, "\n");
  }
}

// wake-up pass: this cycle's STQ events and the MSHR fill wake the parked loads
void RealLsu::wake_loads() {
  const lp::LsuPipeState &pcur = pcur_;
  // wake-up pass
  uint32_t full_wakes = 0;
  // Registered STA/STD wake events (STAEV_REG): address / data events reach parked loads one cycle later
  const stq_mask_t ev_sta = ev_q_.sta, ev_data = ev_q_.data;
  ev_d_.sta = pw.ev_sta;
  ev_d_.data = pw.ev_data;
  for (uint32_t rpw_m = pcur.ldq_rpw_mask; rpw_m; rpw_m &= rpw_m - 1) {
    const int i = __builtin_ctz(rpw_m);
    const PLdq &er = pq_.ldq.d(i);
    // Wake-up runs only on entries already registered as L_RPW (decouples P3 L2b from P13 wake_loads; level fallback below)
    if (er.st != L_RPW) continue;
    const stq_mask_t b = (stq_mask_t)1 << er.blk_idx;
    const uint32_t ld_tag = ((uint32_t)er.snap_flag << STQ_IDX_WIDTH) | er.snap_idx;
    const uint32_t head_tag = ((uint32_t)pcur.stq_head_flag << STQ_IDX_WIDTH) | pcur.stq_head;
    const uint32_t older_cnt = (ld_tag - head_tag) & (2u * STQ_SIZE - 1u);
    const bool alive_b = stq_rank(er.blk_idx, pcur.stq_head) < older_cnt;
    switch (er.rcause) {
    case RC_TLB: {
      PLdq &e = pq_.ldq.w(i);
      if (e.rwait > 0) e.rwait--;
      if (e.rwait == 0) e.st = L_RDY;
      break;
    }
    case RC_DC: {
      const bool mshr_hit_wake = pw.fill && er.rtype == (uint8_t)ReplayType::MSHR_HIT && cache_line_match(er.paddr, pw.fill_addr);
      const bool mshr_full_wake = !mshr_hit_wake && pw.fill && er.rtype == (uint8_t)ReplayType::MSHR_FULL &&
                                  full_wakes < (uint32_t)LD && pq_.ldq.q(i).st == L_RPW;
      if (mshr_hit_wake || mshr_full_wake || er.rwait > 0 || er.rwait == 0) {
        PLdq &e = pq_.ldq.w(i);
        if (mshr_hit_wake) {
          e.rwait = 0;
          e.no_l1_spec = 0;
        } else if (mshr_full_wake) {
          e.rwait = 0;
          full_wakes++;
        } else if (e.rwait > 0) {
          e.rwait--;
        }
        if (e.rwait == 0) e.st = L_RDY;
        { static const bool tr = std::getenv("PARK_TRACE") != nullptr;
          if (tr && e.rwait == 0) std::fprintf(stderr, "[WAKE] cyc=%lld rob=%d paddr=%x fill=%d rtype=%d\n", (long long)sim_time, (int)e.uop().rob_idx, (unsigned)e.paddr, (int)pw.fill, (int)e.rtype); }
      }
      break;
    }
    case RC_ADDR: {
      const stq_mask_t ev_ret_eff = sim_env().wcb_1c ? stq_mask_t(0) : pw.ev_ret;
      if ((ev_sta | ev_ret_eff) & b) {  // STA broadcast: confirm against the store now (same decision as L2)
        const PStq &s = pq_.stq.q(er.blk_idx);   // registered store (no same-cycle bypass)
        const Conf c = stlf_confirm(er, s, alive_b && !(ev_ret_eff & b));  // B
        PLdq &e = pq_.ldq.w(i);
        if (e.mdp_blk && c != CF_NOADDR) {
          if (c == CF_REPLAY) g_pmu_back.mdp_false_wait++;
          if (ev_sta & b) mdp_.set_fb(i, c != CF_REPLAY);
          e.mdp_blk = 0;
        }
        if (c == CF_REPLAY) e.st = L_RDY;
        else if (c == CF_HOLD) e.rcause = RC_HOLD;
        else if (c == CF_DATA) e.rcause = RC_DATA;
        else if (c == CF_FWD) {
          ms_capture_forward(ms_ldq_[i], e, s, ms_stq_[e.blk_idx]);
          e.st = L_WBP;
        }
      } else if (!alive_b || pq_.stq.q(er.blk_idx).pa_v) {
        PLdq &e = pq_.ldq.w(i);
        if (er.mdp_blk) {
          const Conf c = stlf_confirm(er, pq_.stq.q(er.blk_idx), alive_b);
          if (c == CF_REPLAY) g_pmu_back.mdp_false_wait++;
          e.mdp_blk = 0;
        }
        e.st = L_RDY;
      }
      break;
    }
    case RC_HOLD: {
      const PStq &s = pq_.stq.q(er.blk_idx);
      const bool sc_ok = s.lrsc && (s.sc_pass || s.suppress);
      const stq_mask_t ev_ret_eff = sim_env().wcb_1c ? stq_mask_t(0) : pw.ev_ret;
      if (((ev_ret_eff | pw.ev_sc) & b) || !alive_b || sc_ok) pq_.ldq.w(i).st = L_RDY;
      break;
    }
    case RC_DATA: {
      const stq_mask_t ev_ret_eff = sim_env().wcb_1c ? stq_mask_t(0) : pw.ev_ret;
      if (ev_data & b) {
        const PStq &s = pq_.stq.q(er.blk_idx);
        ms_capture_forward(ms_ldq_[i], er, s, ms_stq_[er.blk_idx]);
        pq_.ldq.w(i).st = L_WBP;  // the STD write is forwarded straight to the write-back (decision was already made at L2)
      } else if ((ev_ret_eff & b) || !alive_b || pq_.stq.q(er.blk_idx).data_v)
        pq_.ldq.w(i).st = L_RDY;
      break;
    }
    case RC_SBUF:
      if (er.blk_idx < LSU_WCB_ENTRIES) {
        if (((pw.wcb_drain_hit_mask >> er.blk_idx) & 1u) || pq_.wcb.q(er.blk_idx).st == WCB_INVALID) {
          pq_.ldq.w(i).st = L_RDY;
        }
      } else {
        if (pw.wcb_drain_hit || !wcb_any_valid(pq_.wcb)) pq_.ldq.w(i).st = L_RDY;
      }
      break;
    default: break;
    }
  }
}

// replay registers and the STA replay register: the next entries to re-enter L1
void RealLsu::fill_replay_registers() {
  const lp::LsuPipeState &pcur = pcur_;
  // replay registers: find-first over registered RDY mask (outside flush/mispred cycles so rdy9 decouples from mispred, W10C)
  if (!in.rob_bcast->flush && !in.dec_bcast->mispred) {
    uint32_t rem_rdy = pcur.ldq_rdy_mask;
    if (rem_rdy) {
      constexpr uint32_t kRqAll = (1u << LSU_RQ_SIZE) - 1u;
      for (int r = 0; r < lp_rp_ports && rem_rdy; r++) {
        if (pnxt.rp[r].v) continue;
        const uint32_t ptr = pnxt.rp_ptr;
        uint32_t rot = (rem_rdy >> ptr) | ((rem_rdy << (LSU_RQ_SIZE - ptr)) & kRqAll);
        while (rot) {
          const uint32_t k = static_cast<uint32_t>(__builtin_ctz(rot));
          rot &= rot - 1;
          uint32_t i = ptr + k;
          if (i >= LSU_RQ_SIZE) i -= LSU_RQ_SIZE;
          rem_rdy &= ~(1u << i);
          if (pq_.ldq.d(i).st != L_RDY) continue;
          pq_.ldq.w(i).st = L_PIPE;
          pnxt.rp[r].v = 1;
          pnxt.rp[r].ldq = i;
          pnxt.rp_ptr = (i + 1) % LSU_RQ_SIZE;
          break;
        }
      }
    }
  }
  if (!pnxt.srp.v && stq_soa_.trp_mask && !in.rob_bcast->flush && !in.dec_bcast->mispred) {  // STA replay register: store with a pending DTLB retry, round-robin over the STQ index (blocked on flush/mispred to decouple trp_vec from alive_post)
    // Liveness: the DTLB walk is shared, a store of another page only gets RETRY (OTHER_WALK_ACTIVE) until the owner of the walk
    // asks again. Always taking the oldest store starves a younger walk owner (Linux boot, ROB deadlock), so the pick rotates
    // (like rp_ptr for the loads).
    const uint32_t ptr = pnxt.srp_ptr;
    for (uint64_t rot = simd::rotr64(stq_soa_.trp_mask, ptr); rot; rot &= rot - 1) {
      const uint32_t k = static_cast<uint32_t>(__builtin_ctzll(rot));
      const uint32_t j = (ptr + k) & (STQ_SIZE - 1);
      if (stq_rank(j, pnxt.stq_head) >= pnxt.stq_count || !pq_.stq.d(j).trp) continue;
      pq_.stq.w(j).trp = 0;
      pnxt.srp.v = 1;
      pnxt.srp.ldq = j;
      pnxt.srp_ptr = (j + 1) & (STQ_SIZE - 1);
      break;
    }
  }
}

