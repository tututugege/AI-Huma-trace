#include "MemPtwBlock.h"
#include <cstdlib>

// The TLBs' walk requests in, the walker's memory read request to the route block.
void MemPtwBlock::comb_request() {
  PortIn ptw_port_in{};
  {
    const PtwWalkPortCombIn &dtlb_walk_in = *in.dtlb_walk;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::DTLB)].req_valid = dtlb_walk_in.req_valid;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::DTLB)].req = dtlb_walk_in.req;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::DTLB)].resp_consumed = dtlb_walk_in.resp_consumed;

    const PtwWalkPortCombIn &itlb_walk_in = *in.itlb_walk;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::ITLB)].req_valid = itlb_walk_in.req_valid;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::ITLB)].req = itlb_walk_in.req;
    ptw_port_in.walk_clients[static_cast<size_t>(Client::ITLB)].resp_consumed = itlb_walk_in.resp_consumed;
  }
  comb_begin(ptw_port_in);
  const auto &ptw_out = comb_outputs();

  out.ptw_walk_req->valid = ptw_out.issue_walk_read;
  out.ptw_walk_req->addr = ptw_out.walk_read_addr;
}

// The route block's grant / response back; the TLBs' request inputs of this cycle are consumed.
void MemPtwBlock::comb_feedback() {
  FeedbackIn ptw_feedback{};

  ptw_feedback.wakeup_walk = in.wakeup->walk;

  if (in.ptw_grant->valid) {
    ptw_feedback.grant_valid = true;
    ptw_feedback.grant_req_id = in.ptw_grant->req_id;
    if (in.ptw_grant->owner != Owner::PTW_WALK) ptw_feedback.grant_valid = false;
  }

  if (in.ptw_events->valid) {
    const PtwEvent &evt = *in.ptw_events;
    RoutedEvent mapped{};
    mapped.valid = true;
    mapped.data = evt.data;
    mapped.replay = evt.replay;
    mapped.req_addr = evt.req_addr;
    mapped.req_id = evt.req_id;
    if (evt.owner != Owner::PTW_WALK) mapped.valid = false;
    if (mapped.valid) {
      ptw_feedback.events[0] = mapped;
      ptw_feedback.event_count = 1;
    }
  }

  ptw_feedback.walk_client_flush[static_cast<size_t>(Client::DTLB)] = in.dtlb_walk->flush;
  ptw_feedback.walk_client_flush[static_cast<size_t>(Client::ITLB)] = in.itlb_walk->flush;
  ptw_feedback.sfence_flush = in.dtlb_walk->sfence_flush;
  comb_finish(ptw_feedback);
  *out.dtlb_walk = {};
  *out.itlb_walk = {};
}

void MemPtwBlock::init() {
  reset_state(q_);
  reset_state(d);
  reset_l2tlb();
  reset_outputs(comb_);
  refresh_outputs();
  latch_client_outputs();
}

void MemPtwBlock::comb_begin(const PortIn &in) {
  d = q_;
  d.l2_op = {};
  // 1RW STLB SRAM write-pending buffer (1-cycle registered refill, strictly mutually exclusive with STLB reads).
  if (q_.stlb_wr_pend.valid) {
    d.l2_op.wr_stlb   = true;
    d.l2_op.wr_global = q_.stlb_wr_pend.global;
    d.l2_op.wr_root   = q_.stlb_wr_pend.root;
    d.l2_op.wr_vpn    = q_.stlb_wr_pend.vpn;
    d.l2_op.wr_ppn    = q_.stlb_wr_pend.ppn;
    d.l2_op.wr_perm   = q_.stlb_wr_pend.perm;
    d.stlb_wr_pend.valid = false;
  }
  reset_outputs(comb_);
  apply_port_inputs(in);
  select_walk_owner();
  schedule_dtlb_stlb_rd();
  refresh_outputs();
}

void MemPtwBlock::comb_finish(const FeedbackIn &in) {
  apply_stlb_lookup();
  apply_grant(in);
  apply_events(in);
  apply_wakeups(in);
  apply_dtlb_stlb_and_resp();
  refresh_outputs();
  // (after the outputs: the flush shows only from the next cycle on)
  for (size_t i = 0; i < kClientCount; i++)
    if (in.walk_client_flush[i]) flush_walk_client_state(d, static_cast<Client>(i));
  if (in.sfence_flush) {
    d.l2_op.flush_all = true;
    d.stlb_wr_pend.valid = false;
  }
}

void MemPtwBlock::seq() {
  apply_l2tlb_seq(d.l2_op);
  d.l2_op = {};
  q_ = d;
  refresh_outputs();
  latch_client_outputs();
}

void MemPtwBlock::reset_state(State &state) {
  state = {};
  state.walk_state = WalkState::IDLE;
  state.walk_owner = Client::DTLB;
  state.walk_rr_next = Client::DTLB;
}

void MemPtwBlock::apply_port_inputs(const PortIn &in) {
  // DTLB: multi-slot queue (decoupled STLB lookup + PTW queue)
  const size_t di = client_idx(Client::DTLB);
  if (in.walk_clients[di].resp_consumed) {
    d.walk_clients[di].resp_valid = false;
  }
  if (in.walk_clients[di].req_valid) {
    for (int s = 0; s < DTLB_WALK_SLOTS; ++s) {
      if (!d.dtlb_q[s].valid) {
        d.dtlb_q[s] = {};
        d.dtlb_q[s].valid = true;
        d.dtlb_q[s].req = in.walk_clients[di].req;
        break;
      }
    }
  }
  // ITLB: standard 1-slot client
  const size_t ii = client_idx(Client::ITLB);
  if (in.walk_clients[ii].resp_consumed) {
    d.walk_clients[ii].resp_valid = false;
  }
  if (in.walk_clients[ii].req_valid) {
    send_walk_req(Client::ITLB, in.walk_clients[ii].req);
  }
}

void MemPtwBlock::select_walk_owner() {
  d.itlb_stlb_rd_this_cyc = false;
  if (d.walk_active || d.walk_state != WalkState::IDLE) {
    return;
  }

  auto start_dtlb_ptw = [&]() -> bool {
    for (int k = 0; k < DTLB_WALK_SLOTS; ++k) {
      const int s = (static_cast<int>(d.dtlb_ptw_rr) + k) % DTLB_WALK_SLOTS;
      if (d.dtlb_q[s].valid && d.dtlb_q[s].stlb_checked && !d.dtlb_q[s].in_ptw && !d.dtlb_q[s].resp_ready) {
        d.dtlb_ptw_rr = static_cast<uint8_t>((s + 1) % DTLB_WALK_SLOTS);
        d.dtlb_q[s].in_ptw = true;
        d.walk_dtlb_slot = s;
        d.walk_clients[client_idx(Client::DTLB)].req = d.dtlb_q[s].req;
        d.walk_owner = Client::DTLB;
        d.walk_active = true;
        // PWC lookup (already missed STLB/SP)
        const uint32_t own_vpn = static_cast<uint32_t>((d.dtlb_q[s].req.vaddr >> 12) & 0x7FFFFFFu);
        const uint32_t own_root = static_cast<uint32_t>(d.dtlb_q[s].req.satp & PPN_MASK);
        const uint16_t vpn2 = static_cast<uint16_t>((own_vpn >> 18) & 0x1FFu);
        const uint16_t vpn1 = static_cast<uint16_t>((own_vpn >> 9) & 0x1FFu);
        bool pwc_hit = false;
        for (size_t i = 0; i < kPwcEntries; ++i) {
          const auto &e = pwc_[i];
          if (e.valid && e.is_l1 && e.root == own_root && e.vpn2 == vpn2 && e.vpn1 == vpn1) {
            d.walk_l1_pte = static_cast<uint64_t>(e.ppn) << 10;
            d.walk_level = 0;
            d.walk_state = WalkState::L2_REQ;
            pwc_hit = true;
            break;
          }
        }
        if (!pwc_hit) {
          for (size_t i = 0; i < kPwcEntries; ++i) {
            const auto &e = pwc_[i];
            if (e.valid && !e.is_l1 && e.root == own_root && e.vpn2 == vpn2) {
              d.walk_l1_pte = static_cast<uint64_t>(e.ppn) << 10;
              d.walk_level = 1;
              d.walk_state = WalkState::L2_REQ;
              pwc_hit = true;
              break;
            }
          }
        }
        if (!pwc_hit) {
          d.walk_l1_pte = 0;
          d.walk_level = 2;
          d.walk_state = WalkState::L1_REQ;
        }
        d.walk_rr_next = Client::ITLB;
        return true;
      }
    }
    return false;
  };

  auto start_itlb_ptw = [&]() -> bool {
    // ITLB STLB read needs 1RW STLB SRAM port free (no pending STLB write this cycle).
    if (q_.stlb_wr_pend.valid) return false;
    auto &wc = d.walk_clients[client_idx(Client::ITLB)];
    if (!wc.req_pending) return false;
    wc.req_pending = false;
    wc.req_inflight = true;
    d.walk_dtlb_slot = -1;
    d.walk_owner = Client::ITLB;
    d.walk_active = true;
    d.walk_state = WalkState::STLB_LK;
    d.walk_l1_pte = 0;
    d.walk_level = 2;
    d.walk_rr_next = Client::DTLB;
    d.itlb_stlb_rd_this_cyc = true;
    return true;
  };

  if (d.walk_rr_next == Client::DTLB) {
    if (!start_dtlb_ptw()) start_itlb_ptw();
  } else {
    if (!start_itlb_ptw()) start_dtlb_ptw();
  }
}

void MemPtwBlock::schedule_dtlb_stlb_rd() {
  // 1RW STLB SRAM read port: mutually exclusive with q_.stlb_wr_pend write and ITLB STLB read.
  if (q_.stlb_wr_pend.valid || d.itlb_stlb_rd_this_cyc) return;
  // Wait if a previously issued STLB read has not been checked yet (single 1RW read pipeline stage).
  for (int s = 0; s < DTLB_WALK_SLOTS; ++s) {
    if (q_.dtlb_q[s].valid && q_.dtlb_q[s].stlb_rd_issued && !q_.dtlb_q[s].stlb_checked) return;
  }
  for (int s = 0; s < DTLB_WALK_SLOTS; ++s) {
    if (d.dtlb_q[s].valid && !d.dtlb_q[s].stlb_rd_issued && !d.dtlb_q[s].stlb_checked) {
      d.dtlb_q[s].stlb_rd_issued = true;
      break;
    }
  }
}

void MemPtwBlock::project_outputs_from_state(const State &client_state,
                                             const State &walk_req_state,
                                             CombOut &out) {
  reset_outputs(out);
  for (size_t i = 0; i < kClientCount; i++) {
    const auto &walk_state = client_state.walk_clients[i];
    if (i == client_idx(Client::DTLB)) {
      int used = 0;
      bool has_unrd = false;
      for (int s = 0; s < DTLB_WALK_SLOTS; ++s) {
        if (client_state.dtlb_q[s].valid) {
          used++;
          if (!client_state.dtlb_q[s].stlb_rd_issued) has_unrd = true;
        }
      }
      out.walk_clients[i].req_ready = (used < DTLB_WALK_SLOTS) && !has_unrd;
    } else {
      out.walk_clients[i].req_ready =
          !walk_state.req_pending && !walk_state.req_inflight;
    }
    out.walk_clients[i].resp_valid = walk_state.resp_valid;
    out.walk_clients[i].resp = walk_state.resp;
  }

  // W10-T5 (Wall 5 cut): project walk_read request purely from registered q_ state (0-gate pure-FF
  // issue_walk_read/walk_read_addr in RTL, severing u_ptw/u_l2tlb -> u_route -> u_dcache/u_swb).
  if (!walk_req_state.walk_active) {
    return;
  }

  const auto &req = walk_req_state.walk_clients[client_idx(walk_req_state.walk_owner)].req;
  // PTE address: table base + VPN[level] * PTE size (Sv39: 9-bit VPNs, 8-byte PTEs). The
  // physical address must fit this SoC's PA_BITS space (an Sv39 PPN is 44 bits).
  auto pte_addr = [&](uint64_t ppn, uint32_t level) -> uint64_t {
    const uint32_t vpn_bits = 9, pte_shift = 3;
    const uint64_t vpn = (static_cast<uint64_t>(req.vaddr) >> (12 + vpn_bits * level)) & ((1ull << vpn_bits) - 1);
    const uint64_t a = (ppn << 12) + (vpn << pte_shift);
    if ((a >> PA_BITS) != 0) {
      std::fprintf(stderr, "[ptw] page-table address 0x%llx is beyond the %d-bit physical space\n", static_cast<unsigned long long>(a), PA_BITS);
      std::exit(2);
    }
    return a;
  };
  if (walk_req_state.walk_state == WalkState::L1_REQ) {
    const uint64_t root_ppn = (static_cast<uint64_t>(req.satp) & PPN_MASK);
    out.issue_walk_read = true;
    out.walk_read_addr = pte_addr(root_ppn, walk_req_state.walk_level);
  } else if (walk_req_state.walk_state == WalkState::L2_REQ) {
    const uint64_t ppn = ((walk_req_state.walk_l1_pte >> 10) & PPN_MASK);
    out.issue_walk_read = true;
    out.walk_read_addr = pte_addr(ppn, walk_req_state.walk_level);
  }
}

void MemPtwBlock::apply_grant(const FeedbackIn &in) {
  if (in.grant_valid) on_walk_read_granted(in.grant_req_id);
}

void MemPtwBlock::apply_events(const FeedbackIn &in) {
  for (uint8_t i = 0; i < in.event_count; i++) {
    const auto &evt = in.events[i];
    if (!evt.valid) continue;
    if (evt.replay == 0) (void)on_walk_mem_resp(evt.req_id, evt.data);
    else (void)on_walk_mem_replay(evt.req_id, evt.replay);
  }
}

void MemPtwBlock::apply_wakeups(const FeedbackIn &in) {
  if (in.wakeup_walk) retry_active_walk();
}

void MemPtwBlock::send_walk_req(Client client, const PtwWalkReq &req) {
  auto &s = d.walk_clients[client_idx(client)];
  s.resp_valid = false;
  if (s.req_pending || s.req_inflight) return;
  s.req_pending = true;
  s.req = req;
}

void MemPtwBlock::on_walk_read_granted(size_t req_id) {
  if (d.walk_state == WalkState::L1_REQ) {
    d.walk_state = WalkState::L1_WAIT_RESP;
  } else if (d.walk_state == WalkState::L2_REQ) {
    d.walk_state = WalkState::L2_WAIT_RESP;
  }
  d.walk_req_id_valid = true;
  d.walk_req_id = req_id;
}

MemPtwBlock::WalkRespResult MemPtwBlock::on_walk_mem_resp(size_t req_id, uint64_t pte) {
  const bool is_active_req =
      d.walk_active && d.walk_req_id_valid && (d.walk_req_id == req_id);
  if (d.walk_drop_resp_credit > 0 && !is_active_req) {
    d.walk_drop_resp_credit--;
    return WalkRespResult::DROPPED;
  }
  if (!d.walk_active || !d.walk_req_id_valid || !is_active_req) {
    return WalkRespResult::IGNORED;
  }

  auto &wc = d.walk_clients[client_idx(d.walk_owner)];
  const bool v = (pte & PTE_V) != 0;
  const bool r = (pte & PTE_R) != 0;
  const bool w = (pte & PTE_W) != 0;
  const bool x = (pte & PTE_X) != 0;

  auto publish_fault = [&]() {
    if (d.walk_owner == Client::DTLB && d.walk_dtlb_slot >= 0) {
      auto &qe = d.dtlb_q[d.walk_dtlb_slot];
      qe.in_ptw = false;
      qe.resp_ready = true;
      qe.resp = {};
      qe.resp.fault = true;
      qe.resp.vaddr = qe.req.vaddr;
      d.walk_dtlb_slot = -1;
    } else {
      wc.req_inflight = false;
      wc.resp_valid = true;
      wc.resp = {};
      wc.resp.fault = true;
      wc.resp.vaddr = wc.req.vaddr;
    }
    d.walk_active = false;
    d.walk_state = WalkState::IDLE;
    d.walk_req_id_valid = false;
    d.walk_req_id = 0;
  };
  auto publish_leaf = [&](uint8_t leaf_level) {
    if (d.walk_owner == Client::DTLB && d.walk_dtlb_slot >= 0) {
      auto &qe = d.dtlb_q[d.walk_dtlb_slot];
      qe.in_ptw = false;
      qe.resp_ready = true;
      qe.resp = {};
      qe.resp.fault = false;
      qe.resp.vaddr = qe.req.vaddr;
      qe.resp.leaf_pte = pte;
      qe.resp.leaf_level = leaf_level;
      d.walk_dtlb_slot = -1;
    } else {
      wc.req_inflight = false;
      wc.resp_valid = true;
      wc.resp = {};
      wc.resp.fault = false;
      wc.resp.vaddr = wc.req.vaddr;
      wc.resp.leaf_pte = pte;
      wc.resp.leaf_level = leaf_level;
    }
    d.walk_active = false;
    d.walk_state = WalkState::IDLE;
    d.walk_req_id_valid = false;
    d.walk_req_id = 0;
  };

  if (d.walk_state == WalkState::L1_WAIT_RESP || d.walk_state == WalkState::L2_WAIT_RESP) {
    const uint8_t level = d.walk_level;
    // Sv39: PTE bits 63:54 are reserved (Svnapot / Svpbmt not implemented), and bits 53:(10+PPN_BITS) exceed
    // the PA_BITS physical address space (PA >= 2^PA_BITS) -> fault (aligned with function-model).
    const bool reserved_bits = (pte >> (10 + PPN_BITS)) != 0;
    const bool non_leaf_rsvd = (pte & (PTE_D | PTE_A | PTE_U)) != 0;
    const uint64_t ppn = (pte >> 10) & 0xFFFFFFFFFFFull;
    const uint32_t vpn_bits = 9;
    const bool misaligned = level > 0 && (ppn & ((1ull << (vpn_bits * level)) - 1)) != 0;
    if (!v || (!r && w) || reserved_bits) {
      publish_fault();
    } else if (r || x) {
      if (misaligned) {
        publish_fault();
      } else {
        const uint32_t own_vpn = static_cast<uint32_t>((wc.req.vaddr >> 12) & 0x7FFFFFFu);
        const uint32_t own_root = static_cast<uint32_t>(wc.req.satp & PPN_MASK);
        if (level == 0) {
          // Queue 4KB STLB SRAM write into 1-cycle wr_pend buffer (0-conflict 1RW SRAM arbitration).
          d.stlb_wr_pend.valid  = true;
          d.stlb_wr_pend.global = (pte & PTE_G) != 0;
          d.stlb_wr_pend.root   = own_root;
          d.stlb_wr_pend.vpn    = own_vpn;
          d.stlb_wr_pend.ppn    = static_cast<uint32_t>(ppn & PPN_MASK);
          d.stlb_wr_pend.perm   = static_cast<uint8_t>(pte & 0xFFu);
        } else {
          d.l2_op.wr_sp     = true;
          d.l2_op.wr_global = (pte & PTE_G) != 0;
          d.l2_op.wr_level  = level;
          d.l2_op.wr_root   = own_root;
          d.l2_op.wr_vpn    = own_vpn;
          d.l2_op.wr_ppn    = static_cast<uint32_t>(ppn & PPN_MASK);
          d.l2_op.wr_perm   = static_cast<uint8_t>(pte & 0xFFu);
        }
        publish_leaf(level);
      }
    } else if (level == 0 || non_leaf_rsvd) {
      publish_fault();
    } else {
      const uint32_t own_vpn = static_cast<uint32_t>((wc.req.vaddr >> 12) & 0x7FFFFFFu);
      const uint32_t own_root = static_cast<uint32_t>(wc.req.satp & PPN_MASK);
      d.l2_op.wr_pwc = true;
      d.l2_op.wr_level = level;
      d.l2_op.wr_root = own_root;
      d.l2_op.wr_vpn = own_vpn;
      d.l2_op.wr_ppn = static_cast<uint32_t>(ppn & PPN_MASK);
      d.walk_l1_pte = pte;
      d.walk_level = level - 1;
      d.walk_state = WalkState::L2_REQ;
      d.walk_req_id_valid = false;
      d.walk_req_id = 0;
    }
  } else {
    publish_fault();
  }

  return WalkRespResult::HANDLED;
}

MemPtwBlock::WalkRespResult MemPtwBlock::on_walk_mem_replay(size_t req_id, uint8_t replay_reason) {
  const bool is_active_req =
      d.walk_active && d.walk_req_id_valid && (d.walk_req_id == req_id);
  if (d.walk_drop_resp_credit > 0 && !is_active_req) {
    d.walk_drop_resp_credit--;
    return WalkRespResult::DROPPED;
  }
  if (!d.walk_active || !is_active_req) {
    return WalkRespResult::IGNORED;
  }

  auto &wc = d.walk_clients[client_idx(d.walk_owner)];
  wc.req_inflight = false;

  static constexpr uint8_t kReplayWaitFill = 2;
  if (replay_reason == kReplayWaitFill) {
    if (d.walk_state == WalkState::L1_WAIT_RESP) {
      d.walk_state = WalkState::L1_REQ;
    } else if (d.walk_state == WalkState::L2_WAIT_RESP) {
      d.walk_state = WalkState::L2_REQ;
    }
    d.walk_req_id_valid = false;
    d.walk_req_id = 0;
    return WalkRespResult::HANDLED;
  }

  d.walk_req_id_valid = false;
  d.walk_req_id = 0;
  return WalkRespResult::HANDLED;
}

void MemPtwBlock::retry_active_walk() {
  if (!d.walk_active) return;
  if (d.walk_state == WalkState::L1_WAIT_RESP) {
    d.walk_state = WalkState::L1_REQ;
  } else if (d.walk_state == WalkState::L2_WAIT_RESP) {
    d.walk_state = WalkState::L2_REQ;
  }
  d.walk_req_id_valid = false;
  d.walk_req_id = 0;
}

void MemPtwBlock::flush_walk_client_state(State &state, Client client) {
  auto &s = state.walk_clients[client_idx(client)];
  s.req_pending = false;
  s.req_inflight = false;
  s.resp_valid = false;
  if (client == Client::DTLB) {
    for (auto &qe : state.dtlb_q) qe = {};
    state.walk_dtlb_slot = -1;
  }

  if (state.walk_active && state.walk_owner == client) {
    if (state.walk_state == WalkState::L1_WAIT_RESP ||
        state.walk_state == WalkState::L2_WAIT_RESP) {
      state.walk_drop_resp_credit++;
    }
    state.walk_active = false;
    state.walk_state = WalkState::IDLE;
    state.walk_l1_pte = 0;
    state.walk_level = 0;
    state.walk_req_id_valid = false;
    state.walk_req_id = 0;
  }
}

uint8_t MemPtwBlock::plru_update(uint8_t p, uint8_t way) {
  uint8_t n = p & 0x7u;
  const uint8_t w1 = (way >> 1) & 1u;
  const uint8_t w0 = way & 1u;
  n = static_cast<uint8_t>((n & ~1u) | (w1 ^ 1u));
  if (w1 == 0) n = static_cast<uint8_t>((n & ~2u) | ((w0 ^ 1u) << 1));
  else         n = static_cast<uint8_t>((n & ~4u) | ((w0 ^ 1u) << 2));
  return n;
}

uint8_t MemPtwBlock::plru_victim(uint8_t p) {
  const uint8_t root = p & 1u;
  const uint8_t leaf = root ? ((p >> 2) & 1u) : ((p >> 1) & 1u);
  return static_cast<uint8_t>((root << 1) | leaf);
}

void MemPtwBlock::reset_l2tlb() {
  for (auto &set : stlb_) for (auto &e : set) e = {};
  stlb_plru_.fill(0);
  for (auto &e : sp_cam_) e = {};
  sp_rr_ = 0;
  for (auto &e : pwc_) e = {};
  pwc_rr_ = 0;
}

void MemPtwBlock::apply_stlb_lookup() {
  if (q_.walk_state != WalkState::STLB_LK) return;
  auto &wc = d.walk_clients[client_idx(q_.walk_owner)];
  const uint32_t own_vpn = static_cast<uint32_t>((wc.req.vaddr >> 12) & 0x7FFFFFFu);
  const uint32_t own_root = static_cast<uint32_t>(wc.req.satp & PPN_MASK);
  const uint16_t vpn2 = static_cast<uint16_t>((own_vpn >> 18) & 0x1FFu);
  const uint16_t vpn1 = static_cast<uint16_t>((own_vpn >> 9) & 0x1FFu);
  const uint16_t idx = stlb_index(own_vpn);

  // 1. 4KB STLB lookup (lowest matching way)
  for (size_t w = 0; w < kStlbWays; ++w) {
    const auto &e = stlb_[idx][w];
    if (e.valid && e.vpn == own_vpn && (e.global || e.root == own_root)) {
      d.l2_op.touch_plru = true;
      d.l2_op.touch_set = idx;
      d.l2_op.touch_way = static_cast<uint8_t>(w);
      wc.req_inflight = false;
      wc.resp_valid = true;
      wc.resp = {};
      wc.resp.fault = false;
      wc.resp.vaddr = wc.req.vaddr;
      wc.resp.leaf_pte = (static_cast<uint64_t>(e.ppn) << 10) | static_cast<uint64_t>(e.perm);
      wc.resp.leaf_level = 0;
      d.walk_active = false;
      d.walk_state = WalkState::IDLE;
      d.walk_req_id_valid = false;
      d.walk_req_id = 0;
      return;
    }
  }

  // 2. Superpage CAM lookup (lowest matching entry)
  for (size_t i = 0; i < kSpEntries; ++i) {
    const auto &e = sp_cam_[i];
    if (e.valid && (e.global || e.root == own_root) && e.vpn2 == vpn2 &&
        (e.level == 2 || e.vpn1 == vpn1)) {
      wc.req_inflight = false;
      wc.resp_valid = true;
      wc.resp = {};
      wc.resp.fault = false;
      wc.resp.vaddr = wc.req.vaddr;
      wc.resp.leaf_pte = (static_cast<uint64_t>(e.ppn) << 10) | static_cast<uint64_t>(e.perm);
      wc.resp.leaf_level = e.level;
      d.walk_active = false;
      d.walk_state = WalkState::IDLE;
      d.walk_req_id_valid = false;
      d.walk_req_id = 0;
      return;
    }
  }

  // 3. PWC lookup: L1 (level 1 -> next level 0) first, then L2 (level 2 -> next level 1)
  for (size_t i = 0; i < kPwcEntries; ++i) {
    const auto &e = pwc_[i];
    if (e.valid && e.is_l1 && e.root == own_root && e.vpn2 == vpn2 && e.vpn1 == vpn1) {
      d.walk_l1_pte = static_cast<uint64_t>(e.ppn) << 10;
      d.walk_level = 0;
      d.walk_state = WalkState::L2_REQ;
      return;
    }
  }
  for (size_t i = 0; i < kPwcEntries; ++i) {
    const auto &e = pwc_[i];
    if (e.valid && !e.is_l1 && e.root == own_root && e.vpn2 == vpn2) {
      d.walk_l1_pte = static_cast<uint64_t>(e.ppn) << 10;
      d.walk_level = 1;
      d.walk_state = WalkState::L2_REQ;
      return;
    }
  }

  // 4. Full miss: start 3-level walk from L2
  d.walk_level = 2;
  d.walk_state = WalkState::L1_REQ;
}

void MemPtwBlock::apply_dtlb_stlb_and_resp() {
  // 1. Check the single DTLB slot whose 1RW STLB SRAM read completed at posedge.
  for (int s = 0; s < DTLB_WALK_SLOTS; ++s) {
    if (q_.dtlb_q[s].valid && q_.dtlb_q[s].stlb_rd_issued && !q_.dtlb_q[s].stlb_checked &&
        d.dtlb_q[s].valid && !d.dtlb_q[s].stlb_checked) {
      auto &qe = d.dtlb_q[s];
      qe.stlb_checked = true;
      const uint32_t own_vpn = static_cast<uint32_t>((qe.req.vaddr >> 12) & 0x7FFFFFFu);
      const uint32_t own_root = static_cast<uint32_t>(qe.req.satp & PPN_MASK);
      const uint16_t vpn2 = static_cast<uint16_t>((own_vpn >> 18) & 0x1FFu);
      const uint16_t vpn1 = static_cast<uint16_t>((own_vpn >> 9) & 0x1FFu);
      const uint16_t idx = stlb_index(own_vpn);
      bool hit = false;
      for (size_t w = 0; w < kStlbWays; ++w) {
        const auto &e = stlb_[idx][w];
        if (e.valid && e.vpn == own_vpn && (e.global || e.root == own_root)) {
          d.l2_op.touch_plru = true;
          d.l2_op.touch_set = idx;
          d.l2_op.touch_way = static_cast<uint8_t>(w);
          qe.resp_ready = true;
          qe.resp = {};
          qe.resp.fault = false;
          qe.resp.vaddr = qe.req.vaddr;
          qe.resp.leaf_pte = (static_cast<uint64_t>(e.ppn) << 10) | static_cast<uint64_t>(e.perm);
          qe.resp.leaf_level = 0;
          hit = true;
          break;
        }
      }
      if (!hit) {
        for (size_t i = 0; i < kSpEntries; ++i) {
          const auto &e = sp_cam_[i];
          if (e.valid && (e.global || e.root == own_root) && e.vpn2 == vpn2 &&
              (e.level == 2 || e.vpn1 == vpn1)) {
            qe.resp_ready = true;
            qe.resp = {};
            qe.resp.fault = false;
            qe.resp.vaddr = qe.req.vaddr;
            qe.resp.leaf_pte = (static_cast<uint64_t>(e.ppn) << 10) | static_cast<uint64_t>(e.perm);
            qe.resp.leaf_level = e.level;
            hit = true;
            break;
          }
        }
      }
      break;
    }
  }
  // 2. Deliver one ready response to DTLB if output port is free (round-robin across slots).
  auto &wc = d.walk_clients[client_idx(Client::DTLB)];
  if (!wc.resp_valid) {
    for (int k = 0; k < DTLB_WALK_SLOTS; ++k) {
      const int s = (static_cast<int>(d.dtlb_resp_rr) + k) % DTLB_WALK_SLOTS;
      if (d.dtlb_q[s].valid && d.dtlb_q[s].resp_ready) {
        d.dtlb_resp_rr = static_cast<uint8_t>((s + 1) % DTLB_WALK_SLOTS);
        wc.resp_valid = true;
        wc.resp = d.dtlb_q[s].resp;
        d.dtlb_q[s] = {};
        break;
      }
    }
  }
}

void MemPtwBlock::apply_l2tlb_seq(const L2TlbOp &op) {
  if (op.flush_all) {
    reset_l2tlb();
    return;
  }
  if (op.touch_plru) {
    stlb_plru_[op.touch_set] = plru_update(stlb_plru_[op.touch_set], op.touch_way);
  }
  if (op.wr_stlb) {
    const uint16_t idx = stlb_index(op.wr_vpn);
    size_t way = kStlbWays;
    for (size_t w = 0; w < kStlbWays; ++w) {
      if (!stlb_[idx][w].valid) { way = w; break; }
    }
    if (way == kStlbWays) way = plru_victim(stlb_plru_[idx]);
    auto &dst = stlb_[idx][way];
    dst.valid = true;
    dst.global = op.wr_global;
    dst.root = op.wr_root;
    dst.vpn = op.wr_vpn;
    dst.ppn = op.wr_ppn;
    dst.perm = op.wr_perm;
    stlb_plru_[idx] = plru_update(stlb_plru_[idx], static_cast<uint8_t>(way));
  }
  if (op.wr_sp) {
    const uint16_t vpn2 = static_cast<uint16_t>((op.wr_vpn >> 18) & 0x1FFu);
    const uint16_t vpn1 = static_cast<uint16_t>((op.wr_vpn >> 9) & 0x1FFu);
    size_t slot = kSpEntries;
    for (size_t i = 0; i < kSpEntries; ++i) {
      const auto &e = sp_cam_[i];
      if (e.valid && e.level == op.wr_level && (e.global || e.root == op.wr_root) &&
          e.vpn2 == vpn2 && (op.wr_level == 2 || e.vpn1 == vpn1)) {
        slot = i;
        break;
      }
    }
    if (slot == kSpEntries) {
      for (size_t i = 0; i < kSpEntries; ++i) {
        if (!sp_cam_[i].valid) { slot = i; break; }
      }
    }
    if (slot == kSpEntries) {
      slot = sp_rr_;
      sp_rr_ = static_cast<uint8_t>((sp_rr_ + 1) & (kSpEntries - 1));
    }
    auto &dst = sp_cam_[slot];
    dst.valid = true;
    dst.global = op.wr_global;
    dst.level = op.wr_level;
    dst.root = op.wr_root;
    dst.vpn2 = vpn2;
    dst.vpn1 = vpn1;
    dst.ppn = op.wr_ppn;
    dst.perm = op.wr_perm;
  }
  if (op.wr_pwc) {
    const bool is_l1 = (op.wr_level == 1);
    const uint16_t vpn2 = static_cast<uint16_t>((op.wr_vpn >> 18) & 0x1FFu);
    const uint16_t vpn1 = is_l1 ? static_cast<uint16_t>((op.wr_vpn >> 9) & 0x1FFu) : 0u;
    size_t slot = kPwcEntries;
    for (size_t i = 0; i < kPwcEntries; ++i) {
      const auto &e = pwc_[i];
      if (e.valid && e.is_l1 == is_l1 && e.root == op.wr_root && e.vpn2 == vpn2 &&
          (!is_l1 || e.vpn1 == vpn1)) {
        slot = i;
        break;
      }
    }
    if (slot == kPwcEntries) {
      for (size_t i = 0; i < kPwcEntries; ++i) {
        if (!pwc_[i].valid) { slot = i; break; }
      }
    }
    if (slot == kPwcEntries) {
      slot = pwc_rr_;
      pwc_rr_ = static_cast<uint8_t>((pwc_rr_ + 1) & (kPwcEntries - 1));
    }
    auto &dst = pwc_[slot];
    dst.valid = true;
    dst.is_l1 = is_l1;
    dst.root = op.wr_root;
    dst.vpn2 = vpn2;
    dst.vpn1 = vpn1;
    dst.ppn = op.wr_ppn;
  }
}
