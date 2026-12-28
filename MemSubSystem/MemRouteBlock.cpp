#include "trace_hook.h"
#include "MemRouteBlock.h"
#include "types.h"
#include <cstdlib>

namespace {
struct RouteProbeStats {
  uint64_t ic_probes = 0;
  uint64_t ic_hits = 0;
  uint64_t ic_retries = 0;
  uint64_t ic_hit_step[4] = {};
  uint64_t ptw_probes = 0;
  uint64_t ptw_hits = 0;
  uint64_t ptw_retries = 0;
  uint64_t ptw_hit_step[4] = {};
  uint64_t p3_steps_issued = 0;
  uint64_t p3_lsu_displaced = 0;
  ~RouteProbeStats() {
    if (!std::getenv("VIPT_STATS")) return;
    std::fprintf(stderr,
                 "[VIPT-ROUTE] ic_probes=%llu ic_hits=%llu (s0=%llu s1=%llu s2=%llu s3=%llu) ic_retry=%llu | "
                 "ptw_probes=%llu ptw_hits=%llu (s0=%llu s1=%llu s2=%llu s3=%llu) ptw_retry=%llu | "
                 "p3_steps=%llu p3_lsu_displaced=%llu\n",
                 (unsigned long long)ic_probes, (unsigned long long)ic_hits,
                 (unsigned long long)ic_hit_step[0], (unsigned long long)ic_hit_step[1],
                 (unsigned long long)ic_hit_step[2], (unsigned long long)ic_hit_step[3],
                 (unsigned long long)ic_retries,
                 (unsigned long long)ptw_probes, (unsigned long long)ptw_hits,
                 (unsigned long long)ptw_hit_step[0], (unsigned long long)ptw_hit_step[1],
                 (unsigned long long)ptw_hit_step[2], (unsigned long long)ptw_hit_step[3],
                 (unsigned long long)ptw_retries,
                 (unsigned long long)p3_steps_issued, (unsigned long long)p3_lsu_displaced);
  }
};
RouteProbeStats g_route_probe_stats;
} // namespace

void MemRouteBlock::init() {
  q_ = {};
  q_.next_req_id = MemRouteBlockReqID;
  ptw_l2_enable_ = true; // EXP-076: silicon-coherent PTW -> L2 (MASTER_PTW_R)
  ptw_l2_acc_ = false;
  ptw_l2_done_ = false;
  ptw_l2_start_ = false;
  ptw_l2_start_addr_ = 0;
  ptw_l2_start_id_ = 0;
  probe_cont_ = false;
  probe_next_step_ = 0;
  ic_hint_next_ = 0;
  ic_hint_upd_ = false;
  req_is_cont_ = false;
  req_c0_ = 0;
  req_step_ = 0;
  req_id_used_ = 0;
  ic_pend_take_ = false;
  ic_pend_set_ = false;
  ic_pend_set_addr_ = 0;
  ptw_l2_mark_discard_ = false;
  ptw_l2_cancel_ = false;
  probe_resp_done_ = false;
  dirty_evict_v_ = false;
  dirty_evict_a_ = 0;
  ptw_dirty_snoop_ = false;
  ptw_l2_drop_stale_ = false;
  ptw_wb_drained_ = false;
  ic_dirty_snoop_ = false;
  ic_enter_wait_wb_ = false;
  ic_wb_done_ = false;
  ptw_event_valid_d_ = false;
  ptw_event_data_d_ = 0;
  ptw_event_addr_d_ = 0;
  ptw_event_req_id_d_ = 0;
  ptw_wakeup_walk_d_ = false;
}
void MemRouteBlock::comb_response() {
  const Regs &q = q_;

  out.icache_resp->resp_valid = out.icache_resp->resp_retry = out.icache_resp->resp_miss = false;
  out.icache_resp->resp_l2_stale = false;
  out.lsu_resp->clear_valid();
  // Pure-FF registered PTW event & wakeup outputs (1-cycle cut on dcache/l2 -> mem_route -> ptw)
  out.ptw_events->valid = q.ptw_event_valid_q;
  out.ptw_events->owner = Owner::PTW_WALK;
  out.ptw_events->data = q.ptw_event_data_q;
  out.ptw_events->replay = 0;
  out.ptw_events->req_addr = q.ptw_event_addr_q;
  out.ptw_events->req_id = q.ptw_event_req_id_q;
  out.wakeup->walk = q.ptw_wakeup_walk_q;
  ptw_event_valid_d_ = false;
  ptw_event_data_d_ = 0;
  ptw_event_addr_d_ = 0;
  ptw_event_req_id_d_ = 0;
  ptw_wakeup_walk_d_ = false;
  wait_walk_ = -1;
  ptw_l2_acc_ = false;
  ptw_l2_done_ = false;
  ptw_l2_start_ = false;
  ptw_l2_start_addr_ = 0;
  ptw_l2_start_id_ = 0;
  probe_cont_ = false;
  probe_next_step_ = 0;
  ic_hint_upd_ = false;
  ic_hint_next_ = q.ic_hint_color;
  ptw_l2_mark_discard_ = false;
  ptw_l2_cancel_ = false;
  probe_resp_done_ = false;
  dirty_evict_v_ = in.dcache_resp->dirty_evict_valid;
  dirty_evict_a_ = in.dcache_resp->dirty_evict_addr;
  ptw_dirty_snoop_ = false;
  ptw_l2_drop_stale_ = false;
  ptw_wb_drained_ = false;
  ic_dirty_snoop_ = false;
  ic_enter_wait_wb_ = false;
  ic_wb_done_ = false;

  auto route_wb_has_line = [&](uint64_t pa) -> bool {
    if (dirty_evict_v_ && cache_line_match(dirty_evict_a_, pa)) return true;
    for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
      if (((in.dcache_resp->wb_valid_mask >> k) & 1u) &&
          cache_line_match(in.dcache_resp->wb_line_addr[k], pa)) {
        return true;
      }
    }
    return false;
  };
  ic_dirty_snoop_ =
      ((q.probe_active && q.probe_owner == Owner::ICACHE) || q.ic_wait_wb) &&
      dirty_evict_v_ && cache_line_match(dirty_evict_a_, q.probe_addr);
  if (q.ic_wait_wb && !route_wb_has_line(q.probe_addr)) {
    ic_wb_done_ = true;
    out.icache_resp->resp_valid = true;
    out.icache_resp->resp_retry = true;
    out.icache_resp->resp_miss = false;
    out.icache_resp->resp_l2_stale = true;
  }

  memcpy(out.lsu_resp, in.dcache_resp, sizeof(DcacheLsuIO));

  for (int i = 0; i < LSU_LDU_COUNT; i++) {
    auto &resp = out.lsu_resp->resp_ports.load_resps[i];
    if (resp.valid && dcache_req_id_is_route(resp.req_id)) {
      resp.valid = false;
    }
    auto &s3r = out.lsu_resp->s3_resps[i];
    if (s3r.valid && dcache_req_id_is_route(s3r.req_id)) {
      s3r.valid = false;
    }
  }

  if (q.issued_tags.owner != Owner::NONE && in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].valid && in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].req_id == q.issued_tags.req_id) {
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].valid = q.lsu_replay_valid;
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].req_id = q.lsu_replay_req_id;
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].replay = ReplayType::CONFLICT; // Set replay type as needed

    Owner owner = q.issued_tags.owner;
    ReplayType replay = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].replay;
    if (replay == ReplayType::HIT) {
      probe_resp_done_ = true;
      if (owner == Owner::ICACHE) {
        ic_hint_upd_ = true;
        ic_hint_next_ = static_cast<uint8_t>((q.probe_c0 + q.probe_step) & 3u);
      } else if (owner == Owner::PTW_WALK && ptw_l2_enable_ && q.ptw_l2_busy) {
        // Fresh PTE hit in L1D: discard/cancel the speculative parallel MASTER_PTW_R L2 read
        ptw_l2_mark_discard_ = true;
      }
      if (owner == Owner::ICACHE) {
        out.icache_resp->resp_valid = true;
        out.icache_resp->resp_miss = false;
        // Instruction data is committed functional memory: uncommitted ROB stores have not reached DCache yet.
        out.icache_resp->resp_data = tbhook::mem_read_committed(q.issued_tags.req_addr);
      } else {
        ptw_event_valid_d_ = true;
        // Page table entries are architectural (committed) memory: uncommitted ROB stores have not reached DCache yet.
        ptw_event_data_d_ = tbhook::mem_read_committed(q.issued_tags.req_addr);
        // an Sv39 PTE is 8 bytes (aligned): the second word is in the same line
        ptw_event_data_d_ |= static_cast<uint64_t>(tbhook::mem_read_committed(q.issued_tags.req_addr + 4)) << 32;
        ptw_event_addr_d_ = q.issued_tags.req_addr;
        ptw_event_req_id_d_ = q.issued_tags.req_id;
      }
    } else if (replay == ReplayType::CONFLICT) {
      const bool resp_retry = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].retry;
      const bool resp_bconf = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].bank_conflict;
      if (resp_retry && resp_bconf && q.probe_active) {
        // 1-cycle bank conflict (e.g. L1D fill blocking banks): retry the SAME color step next cycle (zero step-0 restart)
        probe_cont_ = true;
        probe_next_step_ = q.probe_step;
      } else if (!resp_retry && q.probe_active && q.probe_step < 3u) {
        // Clean miss in current color: advance 4-color probe to next color without reporting miss yet
        probe_cont_ = true;
        probe_next_step_ = static_cast<uint8_t>(q.probe_step + 1u);
      } else {
        probe_resp_done_ = true;
        const bool icache_retry = (owner == Owner::ICACHE) && resp_retry;
        if (owner == Owner::ICACHE && !icache_retry &&
            (q.ic_dirty_evict_seen || ic_dirty_snoop_ || route_wb_has_line(q.probe_addr))) {
          // Dirty instruction line was evicted to WB during 4-color probe: wait for WB drain, then signal
          // ICache to cancel/discard its speculative parallel L2 read and re-fetch fresh post-WB data.
          if (route_wb_has_line(q.probe_addr)) {
            ic_enter_wait_wb_ = true;
          } else {
            out.icache_resp->resp_valid = true;
            out.icache_resp->resp_retry = true;
            out.icache_resp->resp_miss = false;
            out.icache_resp->resp_l2_stale = true;
          }
        } else {
          out.icache_resp->resp_valid = (owner == Owner::ICACHE);
          out.icache_resp->resp_retry = icache_retry;
          out.icache_resp->resp_miss = (owner == Owner::ICACHE) && !icache_retry;
        }
        if (owner == Owner::PTW_WALK) {
          if (ptw_l2_enable_ && !resp_retry) {
            // All 4 colors missed cleanly: parallel MASTER_PTW_R L2 read is already in flight (if !busy fallback start)
            if (!q.ptw_l2_busy) {
              ptw_l2_start_ = true;
              ptw_l2_start_addr_ = q.issued_tags.req_addr;
              ptw_l2_start_id_ = q.issued_tags.req_id;
            }
          } else {
            // MSHR/fill coherence collision: retry PTW after fill & discard speculative parallel L2 read
            ptw_wakeup_walk_d_ = true;
            if (ptw_l2_enable_ && q.ptw_l2_busy) {
              ptw_l2_mark_discard_ = true;
            }
          }
        }
      }
    } else {
      probe_resp_done_ = true;
      out.icache_resp->resp_valid = (owner == Owner::ICACHE);
      out.icache_resp->resp_miss = (owner == Owner::ICACHE);
      if (in.dcache_resp->mshr_fill) {
        ptw_wakeup_walk_d_ |= (owner == Owner::PTW_WALK);
      } else {
        wait_walk_ = (owner == Owner::PTW_WALK);   // the walker waits for the fill (seq)
      }
    }
  }

  // Direct PTW -> L2 response path (PTW_L2=1):
  // Under VIPT, MASTER_PTW_R is launched in parallel with the 4-color L1D coherence probe (exact mirror of ICache).
  // Gate R-beat delivery on pure FF `!q.probe_active` so stale L2 data never overtakes an L1D hit (zero combo loop).
  const bool ptw_axi_acc = in.ptw_axi->req.accepted;
  const bool ptw_axi_rv  = in.ptw_axi->resp.valid;
  if (ptw_l2_enable_ && q.ptw_l2_busy) {
    if (!q.ptw_l2_sent && ptw_axi_acc) {
      ptw_l2_acc_ = true;
    }
    const bool sent_now = q.ptw_l2_sent || ptw_l2_acc_;
    const bool discard_now = q.ptw_l2_discard || ptw_l2_mark_discard_;
    const bool ptw_dirty_hit =
        !discard_now && dirty_evict_v_ && cache_line_match(dirty_evict_a_, q.ptw_l2_addr);
    const bool ptw_in_wb = route_wb_has_line(q.ptw_l2_addr);
    ptw_dirty_snoop_ = ptw_dirty_hit;
    const bool need_reissue = q.ptw_l2_reissue || q.ptw_dirty_evict_seen || ptw_dirty_hit;
    if (discard_now && !sent_now) {
      // L2 has not accepted the speculative AR yet: cancel cleanly without issuing AXI read
      ptw_l2_cancel_ = true;
    } else if (sent_now && ptw_axi_rv) {
      if (discard_now) {
        // Silently consume & drop stale speculative L2 R-beat
        ptw_l2_done_ = true;
      } else if (need_reissue) {
        // Dirty PTE was evicted during 4-color probe: consume & discard stale speculative R, then re-issue after WB!
        ptw_l2_drop_stale_ = true;
      } else if (!q.probe_active && !q.ptw_wait_wb) {
        // 4-color L1D coherence probe finished with 4-color miss & no dirty-evict race: deliver fresh L2 PTE!
        ptw_l2_done_ = true;
        ptw_event_valid_d_ = true;
        ptw_event_data_d_ = tbhook::mem_read_committed(q.ptw_l2_addr);
        ptw_event_data_d_ |= static_cast<uint64_t>(tbhook::mem_read_committed(q.ptw_l2_addr + 4)) << 32;
        ptw_event_addr_d_ = q.ptw_l2_addr;
        ptw_event_req_id_d_ = q.ptw_l2_req_id;
      }
    }
    if (!discard_now && !ptw_l2_done_ && !ptw_l2_cancel_ && !ptw_l2_drop_stale_ &&
        (q.ptw_wait_wb || q.ptw_dirty_evict_seen) && !q.ptw_l2_reissue && !sent_now &&
        !ptw_dirty_hit && !ptw_in_wb) {
      // Stale R discarded (or never sent) and WB has finished draining dirty PTE to L2 -> release for clean AR!
      ptw_wb_drained_ = true;
    }
  }
  if (in.dcache_resp->mshr_fill) {
    ptw_wakeup_walk_d_ |= (q.ptw_wait.walk != 0);
  }
}

void MemRouteBlock::comb_request() {
  const Regs &q = q_;
  out.ptw_grant->valid = false;
  out.dcache_req->req_ports.clear();
  out.dcache_req->icache_req = LSU_LDU_COUNT;

  // Clear direct PTW AXI master port defaults
  out.ptw_axi->req.valid = false;
  out.ptw_axi->req.addr = 0;
  out.ptw_axi->req.total_size = 0;
  out.ptw_axi->req.id = 0;
  out.ptw_axi->req.bypass = false;
  out.ptw_axi->resp.ready = false;

  memcpy(&out.dcache_req->req_ports, in.lsu_req, sizeof(DCacheReqPorts));

  Owner ptw_owner = Owner::NONE;
  uint64_t ptw_addr = 0;
  req_is_cont_ = false;
  req_c0_ = 0;
  req_step_ = 0;
  req_id_used_ = q.next_req_id;
  ic_pend_take_ = false;
  ic_pend_set_ = false;
  ic_pend_set_addr_ = 0;

  // 100% pure-FF driven P3 request arbitration (ZERO combinational dependency on dcache_resp / comb_response!)
  if (q.probe_cont_q) {
    // Continue in-flight 4-color probe from registered next-step FF (step 1..3 or same-step bank-conflict retry)
    ptw_owner = q.probe_owner;
    ptw_addr = q.probe_addr;
    req_is_cont_ = true;
    req_c0_ = q.probe_c0;
    req_step_ = q.probe_next_step_q;
    req_id_used_ = q.probe_req_id;
    // Latch a 1-cycle ICache probe pulse if it arrives while PTW is scanning colors
    if (in.icache_req->req_valid && !q.ic_pend_valid && q.probe_owner != Owner::ICACHE) {
      ic_pend_set_ = true;
      ic_pend_set_addr_ = in.icache_req->req_addr;
    }
  } else if (q.probe_active) {
    // Current color step is in S2 this cycle (P3 is free for LSU loads!). Still latch arriving ICache pulse if PTW owns probe.
    if (in.icache_req->req_valid && !q.ic_pend_valid && q.probe_owner != Owner::ICACHE) {
      ic_pend_set_ = true;
      ic_pend_set_addr_ = in.icache_req->req_addr;
    }
  } else if (q.ic_wait_wb) {
    // Waiting for dirty evicted instruction line to drain from WB before signaling ICache resp_l2_stale
  } else if (q.ic_pend_valid) {
    ptw_owner = Owner::ICACHE;
    ptw_addr = q.ic_pend_addr;
    req_c0_ = q.ic_hint_color;
    req_step_ = 0;
    req_id_used_ = q.next_req_id;
    ic_pend_take_ = true;
  } else if (in.icache_req->req_valid && q.issued_tags.owner != Owner::ICACHE) {
    ptw_owner = Owner::ICACHE;
    ptw_addr = in.icache_req->req_addr;
    req_c0_ = q.ic_hint_color;
    req_step_ = 0;
    req_id_used_ = q.next_req_id;
  } else if (in.ptw_walk_req->valid && q.issued_tags.owner != Owner::PTW_WALK &&
             !(ptw_l2_enable_ && q.ptw_l2_busy) && !q.ptw_wakeup_walk_q && !q.ptw_event_valid_q) {
    ptw_owner = Owner::PTW_WALK;
    ptw_addr = in.ptw_walk_req->addr;
    req_c0_ = static_cast<uint8_t>((ptw_addr >> 12) & 3u);
    req_step_ = 0;
    req_id_used_ = q.next_req_id;
    // Launch speculative MASTER_PTW_R L2 read in parallel with step 0 of the 4-color L1D coherence probe!
    if (ptw_l2_enable_) {
      ptw_l2_start_ = true;
      ptw_l2_start_addr_ = ptw_addr;
      ptw_l2_start_id_ = req_id_used_;
    }
  }

  req_owner_ = ptw_owner;   // the injected request of this cycle (seq records it)
  req_addr_ = ptw_addr;
  if (ptw_owner != Owner::NONE) {
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].valid = true;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].addr = ptw_addr;
    const uint8_t cur_color = static_cast<uint8_t>((req_c0_ + req_step_) & 3u);
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].vaddr =
        (static_cast<uint64_t>(cur_color) << 12) | (ptw_addr & 0xFFFu);
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].pa_known = true;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].utag = 0;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].utag_valid = false;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].utag_bypass = true;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].req_id = req_id_used_;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].replay = false;
    // Under PTW_L2=1, PTW uses the same lookup-only L1D probe as ICache (zero L1D MSHR allocation / pollution)
    const bool lookup_only = (ptw_owner == Owner::ICACHE) || (ptw_l2_enable_ && ptw_owner == Owner::PTW_WALK);
    out.dcache_req->icache_req = lookup_only ? LSU_LDU_COUNT - 1 : LSU_LDU_COUNT;
  }

  if (ptw_l2_enable_) {
    const bool sent_now = q.ptw_l2_sent || ptw_l2_acc_;
    const bool l2_still_busy = q.ptw_l2_busy && !ptw_l2_done_ && !ptw_l2_cancel_;
    if (l2_still_busy) {
      if (!sent_now) {
        // Pure-FF AR gating (zero combinational path from RealDcache::stage2 dirty_evict!)
        if (!q.ptw_wait_wb && !q.ptw_l2_reissue && !q.ptw_dirty_evict_seen && !q.ptw_l2_discard) {
          out.ptw_axi->req.valid = true;
          out.ptw_axi->req.addr = q.ptw_l2_addr & ~63ULL;
          out.ptw_axi->req.total_size = 63u;
          out.ptw_axi->req.id = q.ptw_l2_axi_id;
          out.ptw_axi->req.bypass = false;
        }
      } else {
        out.ptw_axi->resp.ready =
            q.ptw_l2_discard || ptw_l2_mark_discard_ || q.ptw_l2_reissue ||
            q.ptw_dirty_evict_seen || ptw_dirty_snoop_ ||
            (!q.probe_active && !q.ptw_wait_wb);
      }
    } else if (ptw_l2_done_) {
      out.ptw_axi->resp.ready = true;
      if (ptw_l2_start_) {
        out.ptw_axi->req.valid = true;
        out.ptw_axi->req.addr = ptw_l2_start_addr_ & ~63ULL;
        out.ptw_axi->req.total_size = 63u;
        out.ptw_axi->req.id = uint8_t((q.ptw_l2_axi_id + 1u) & 0xfu);
        out.ptw_axi->req.bypass = false;
      }
    } else if (ptw_l2_start_) {
      // Launch speculative MASTER_PTW_R L2 read in parallel with step 0 of the 4-color L1D probe (zero bubble)
      out.ptw_axi->req.valid = true;
      out.ptw_axi->req.addr = ptw_l2_start_addr_ & ~63ULL;
      out.ptw_axi->req.total_size = 63u;
      out.ptw_axi->req.id = q.ptw_l2_axi_id;
      out.ptw_axi->req.bypass = false;
    }
  }
  // Only grant PTW once at step 0 (not on continuation steps 1..3)
  out.ptw_grant->valid = (ptw_owner != Owner::NONE) && (ptw_owner != Owner::ICACHE) && !req_is_cont_;
  out.ptw_grant->owner = ptw_owner;
  out.ptw_grant->req_id = req_id_used_;
}
// The clock edge: the walker's wait for a fill; the request injected on the last load port this cycle (its owner and the
// LSU request it displaced, replayed with its id).
void MemRouteBlock::seq() {
  // Record accurate per-probe completion stats on clock edge
  if (q_.issued_tags.owner != Owner::NONE &&
      in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].valid &&
      in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].req_id == q_.issued_tags.req_id) {
    const Owner own = q_.issued_tags.owner;
    const ReplayType rp = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].replay;
    const bool rty = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].retry;
    if (rp == ReplayType::HIT) {
      if (own == Owner::ICACHE) { g_route_probe_stats.ic_hits++; g_route_probe_stats.ic_hit_step[q_.probe_step & 3u]++; }
      else { g_route_probe_stats.ptw_hits++; g_route_probe_stats.ptw_hit_step[q_.probe_step & 3u]++; }
    } else if (rp == ReplayType::CONFLICT && rty) {
      if (own == Owner::ICACHE) g_route_probe_stats.ic_retries++;
      else g_route_probe_stats.ptw_retries++;
    }
  }
  if (req_owner_ != Owner::NONE) {
    g_route_probe_stats.p3_steps_issued++;
    if (in.lsu_req->load_ports[LSU_LDU_COUNT - 1].valid) g_route_probe_stats.p3_lsu_displaced++;
    if (!req_is_cont_) {
      if (req_owner_ == Owner::ICACHE) g_route_probe_stats.ic_probes++;
      else g_route_probe_stats.ptw_probes++;
    }
  }
  if (wait_walk_ >= 0) q_.ptw_wait.walk = wait_walk_;
  if (in.dcache_resp->mshr_fill) q_.ptw_wait = {};
  uint32_t req_id = q_.next_req_id;
  q_.issued_tags.owner = req_owner_;
  q_.issued_tags.req_addr = req_addr_;
  q_.issued_tags.req_id = req_id_used_;
  q_.probe_cont_q = probe_cont_;
  q_.probe_next_step_q = probe_next_step_;
  if (req_owner_ != Owner::NONE) {
    q_.lsu_replay_valid = in.lsu_req->load_ports[LSU_LDU_COUNT - 1].valid;
    q_.lsu_replay_req_id = in.lsu_req->load_ports[LSU_LDU_COUNT - 1].req_id;
    q_.probe_active = true;
    q_.probe_owner = req_owner_;
    q_.probe_addr = req_addr_;
    q_.probe_req_id = req_id_used_;
    q_.probe_step = req_step_;
    q_.probe_c0 = req_c0_;
    if (!req_is_cont_) {
      req_id = next_route_req_id(req_id);
      if (req_owner_ == Owner::ICACHE) {
        q_.ic_dirty_evict_seen = dirty_evict_v_ && cache_line_match(dirty_evict_a_, req_addr_);
      }
    }
  } else if (probe_resp_done_) {
    q_.probe_active = false;
    q_.probe_owner = Owner::NONE;
    q_.probe_step = 0;
    if (!ic_enter_wait_wb_) {
      q_.ic_dirty_evict_seen = false;
    }
  }
  if (ic_dirty_snoop_) q_.ic_dirty_evict_seen = true;
  if (ic_enter_wait_wb_) {
    q_.ic_wait_wb = true;
    q_.ic_dirty_evict_seen = true;
  } else if (ic_wb_done_) {
    q_.ic_wait_wb = false;
    q_.ic_dirty_evict_seen = false;
  }
  if (ic_hint_upd_) q_.ic_hint_color = ic_hint_next_;
  if (ic_pend_take_) q_.ic_pend_valid = false;
  if (ic_pend_set_) {
    q_.ic_pend_valid = true;
    q_.ic_pend_addr = ic_pend_set_addr_;
  }
  if (ptw_l2_enable_) {
    auto init_ptw_l2_start = [&]() {
      const bool start_dirty = dirty_evict_v_ && cache_line_match(dirty_evict_a_, ptw_l2_start_addr_);
      q_.ptw_l2_busy = true;
      q_.ptw_l2_sent = false;
      q_.ptw_l2_discard = false;
      q_.ptw_dirty_evict_seen = start_dirty;
      q_.ptw_wait_wb = start_dirty;
      q_.ptw_l2_reissue = false;
      q_.ptw_l2_addr = ptw_l2_start_addr_;
      q_.ptw_l2_req_id = ptw_l2_start_id_;
    };
    auto clear_ptw_l2 = [&]() {
      q_.ptw_l2_busy = false;
      q_.ptw_l2_sent = false;
      q_.ptw_l2_discard = false;
      q_.ptw_dirty_evict_seen = false;
      q_.ptw_wait_wb = false;
      q_.ptw_l2_reissue = false;
    };
    if (ptw_l2_done_) {
      q_.ptw_l2_axi_id = uint8_t((q_.ptw_l2_axi_id + 1u) & 0xfu);
      if (ptw_l2_start_) init_ptw_l2_start();
      else clear_ptw_l2();
    } else if (ptw_l2_cancel_) {
      if (ptw_l2_start_) init_ptw_l2_start();
      else clear_ptw_l2();
    } else if (ptw_l2_drop_stale_) {
      // Stale speculative R consumed & dropped: reset sent/reissue, bump axi_id, wait for WB drain then re-issue clean AR
      q_.ptw_l2_sent = false;
      q_.ptw_l2_reissue = false;
      q_.ptw_l2_axi_id = uint8_t((q_.ptw_l2_axi_id + 1u) & 0xfu);
      q_.ptw_wait_wb = true;
      q_.ptw_dirty_evict_seen = true;
    } else if (ptw_l2_start_) {
      init_ptw_l2_start();
    } else {
      if (ptw_l2_acc_) {
        q_.ptw_l2_sent = true;
        if (q_.ptw_dirty_evict_seen || q_.ptw_wait_wb || ptw_dirty_snoop_) {
          q_.ptw_l2_reissue = true;
        }
      }
      if (ptw_dirty_snoop_) {
        q_.ptw_dirty_evict_seen = true;
        q_.ptw_wait_wb = true;
        if (q_.ptw_l2_sent) q_.ptw_l2_reissue = true;
      }
      if (ptw_wb_drained_) {
        q_.ptw_wait_wb = false;
        q_.ptw_dirty_evict_seen = false;
      }
      if (ptw_l2_mark_discard_) q_.ptw_l2_discard = true;
    }
  }
  q_.ptw_event_valid_q = ptw_event_valid_d_;
  q_.ptw_event_data_q = ptw_event_data_d_;
  q_.ptw_event_addr_q = ptw_event_addr_d_;
  q_.ptw_event_req_id_q = ptw_event_req_id_d_;
  q_.ptw_wakeup_walk_q = ptw_wakeup_walk_d_;
  q_.next_req_id = req_id;
}
