#include "trace_hook.h"
#include "MemRouteBlock.h"
#include "types.h"
#include <cstdlib>


void MemRouteBlock::init() {
  q_ = {};
  q_.next_req_id = MemRouteBlockReqID;
  ptw_l2_enable_ = true; // EXP-076: silicon-coherent PTW -> L2 (MASTER_PTW_R)
  ptw_l2_acc_ = false;
  ptw_l2_done_ = false;
  ptw_l2_start_ = false;
  ptw_l2_start_addr_ = 0;
  ptw_l2_start_id_ = 0;
}
void MemRouteBlock::comb_response() {
  const Regs &q = q_;

  out.icache_resp->resp_valid = out.icache_resp->resp_retry = out.icache_resp->resp_miss = false;
  out.lsu_resp->clear_valid();
  out.ptw_events->valid = false;
  out.wakeup->walk = false;
  wait_walk_ = -1;
  ptw_l2_acc_ = false;
  ptw_l2_done_ = false;
  ptw_l2_start_ = false;
  ptw_l2_start_addr_ = 0;
  ptw_l2_start_id_ = 0;

  memcpy(out.lsu_resp, in.dcache_resp, sizeof(DcacheLsuIO));

  for (int i = 0; i < LSU_LDU_COUNT; i++) {
    auto &resp = out.lsu_resp->resp_ports.load_resps[i];
    if (resp.valid && dcache_req_id_is_route(resp.req_id)) {
      resp.valid = false;
    }
  }

  // Direct PTW -> L2 response path (PTW_L2=1): zero interference with L1D P3!
  const bool ptw_axi_acc = in.ptw_axi->req.accepted;
  const bool ptw_axi_rv  = in.ptw_axi->resp.valid;
  if (ptw_l2_enable_ && q.ptw_l2_busy) {
    if (!q.ptw_l2_sent && ptw_axi_acc) {
      ptw_l2_acc_ = true;
    }
    if ((q.ptw_l2_sent || ptw_l2_acc_) && ptw_axi_rv) {
      ptw_l2_done_ = true;
      out.ptw_events->valid = true;
      out.ptw_events->owner = Owner::PTW_WALK;
      out.ptw_events->data = tbhook::mem_read_committed(q.ptw_l2_addr);
      out.ptw_events->data |= static_cast<uint64_t>(tbhook::mem_read_committed(q.ptw_l2_addr + 4)) << 32;
      out.ptw_events->replay = 0;
      out.ptw_events->req_addr = q.ptw_l2_addr;
      out.ptw_events->req_id = q.ptw_l2_req_id;
    }
  }

  if (q.issued_tags.owner != Owner::NONE && in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].valid && in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].req_id == q.issued_tags.req_id) {
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].valid = q.lsu_replay_valid;
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].req_id = q.lsu_replay_req_id;
    out.lsu_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].replay = ReplayType::CONFLICT; // Set replay type as needed

    Owner owner = q.issued_tags.owner;
    ReplayType replay = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].replay;
    if (replay == ReplayType::HIT) {
      if (owner == Owner::ICACHE) {
        out.icache_resp->resp_valid = true;
        out.icache_resp->resp_miss = false;
        // Instruction data is committed functional memory: uncommitted ROB stores have not reached DCache yet.
        out.icache_resp->resp_data = tbhook::mem_read_committed(q.issued_tags.req_addr);
      } else {
        out.ptw_events->valid = true;
        out.ptw_events->owner = owner;
        // Page table entries are architectural (committed) memory: uncommitted ROB stores have not reached DCache yet.
        out.ptw_events->data = tbhook::mem_read_committed(q.issued_tags.req_addr);
        // an Sv39 PTE is 8 bytes (aligned): the second word is in the same line
        out.ptw_events->data |= static_cast<uint64_t>(tbhook::mem_read_committed(q.issued_tags.req_addr + 4)) << 32;
        out.ptw_events->replay = 0;
        out.ptw_events->req_addr = q.issued_tags.req_addr;
        out.ptw_events->req_id = q.issued_tags.req_id;
      }
    } else if (replay == ReplayType::CONFLICT) {
      const bool resp_retry = in.dcache_resp->resp_ports.load_resps[LSU_LDU_COUNT - 1].retry;
      const bool icache_retry = (owner == Owner::ICACHE) && resp_retry;
      out.icache_resp->resp_valid = (owner == Owner::ICACHE);
      out.icache_resp->resp_retry = icache_retry;
      out.icache_resp->resp_miss = (owner == Owner::ICACHE) && !icache_retry;
      if (owner == Owner::PTW_WALK) {
        if (ptw_l2_enable_ && !resp_retry) {
          // Lookup-only L1D coherence probe missed (not in L1D/SWB/WB/MSHR): launch directly to L2 (MASTER_PTW_R)
          ptw_l2_start_ = true;
          ptw_l2_start_addr_ = q.issued_tags.req_addr;
          ptw_l2_start_id_ = q.issued_tags.req_id;
        } else {
          out.wakeup->walk = true;
        }
      }
    } else {
      out.icache_resp->resp_valid = (owner == Owner::ICACHE);
      out.icache_resp->resp_miss = (owner == Owner::ICACHE);
      if (in.dcache_resp->mshr_fill) {
        out.wakeup->walk = (owner == Owner::PTW_WALK);
      } else {
        wait_walk_ = (owner == Owner::PTW_WALK);   // the walker waits for the fill (seq)
      }
    }
  }
  if (in.dcache_resp->mshr_fill) {
    out.wakeup->walk |= q.ptw_wait.walk;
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
  uint32_t ptw_addr = 0;
  if (in.icache_req->req_valid && q.issued_tags.owner != Owner::ICACHE) {
    ptw_owner = Owner::ICACHE;
    ptw_addr = in.icache_req->req_addr;
  } else if (in.ptw_walk_req->valid && q.issued_tags.owner != Owner::PTW_WALK &&
             !(ptw_l2_enable_ && (q.ptw_l2_busy || ptw_l2_start_))) {
    ptw_owner = Owner::PTW_WALK;
    ptw_addr = in.ptw_walk_req->addr;
  }

  req_owner_ = ptw_owner;   // the injected request of this cycle (seq records it)
  req_addr_ = ptw_addr;
  if (ptw_owner != Owner::NONE) {
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].valid = true;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].addr = ptw_addr;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].req_id = q.next_req_id;
    out.dcache_req->req_ports.load_ports[LSU_LDU_COUNT - 1].replay = false;
    // Under PTW_L2=1, PTW uses the same lookup-only L1D probe as ICache (zero L1D MSHR allocation / pollution)
    const bool lookup_only = (ptw_owner == Owner::ICACHE) || (ptw_l2_enable_ && ptw_owner == Owner::PTW_WALK);
    out.dcache_req->icache_req = lookup_only ? LSU_LDU_COUNT - 1 : LSU_LDU_COUNT;
  }

  if (ptw_l2_enable_) {
    const bool sent_now = q.ptw_l2_sent || ptw_l2_acc_;
    if (q.ptw_l2_busy && !ptw_l2_done_) {
      if (!sent_now) {
        out.ptw_axi->req.valid = true;
        out.ptw_axi->req.addr = q.ptw_l2_addr & ~63u;
        out.ptw_axi->req.total_size = 63u;
        out.ptw_axi->req.id = q.ptw_l2_axi_id;
        out.ptw_axi->req.bypass = false;
      } else {
        out.ptw_axi->resp.ready = true;
      }
    } else if (ptw_l2_done_) {
      out.ptw_axi->resp.ready = true;
    } else if (ptw_l2_start_) {
      // Launch directly to L2 on the exact cycle the L1D coherence probe reports a miss (zero bubble)
      out.ptw_axi->req.valid = true;
      out.ptw_axi->req.addr = ptw_l2_start_addr_ & ~63u;
      out.ptw_axi->req.total_size = 63u;
      out.ptw_axi->req.id = q.ptw_l2_axi_id;
      out.ptw_axi->req.bypass = false;
    }
  }
  out.ptw_grant->valid = (ptw_owner != Owner::NONE) && (ptw_owner != Owner::ICACHE);
  out.ptw_grant->owner = ptw_owner;
  out.ptw_grant->req_id = q.next_req_id;
}
// The clock edge: the walker's wait for a fill; the request injected on the last load port this cycle (its owner and the
// LSU request it displaced, replayed with its id).
void MemRouteBlock::seq() {
  if (wait_walk_ >= 0) q_.ptw_wait.walk = wait_walk_;
  if (in.dcache_resp->mshr_fill) q_.ptw_wait = {};
  uint32_t req_id = q_.next_req_id;
  q_.issued_tags.owner = req_owner_;
  q_.issued_tags.req_addr = req_addr_;
  q_.issued_tags.req_id = req_id;
  if (req_owner_ != Owner::NONE) {
    q_.lsu_replay_valid = in.lsu_req->load_ports[LSU_LDU_COUNT - 1].valid;
    q_.lsu_replay_req_id = in.lsu_req->load_ports[LSU_LDU_COUNT - 1].req_id;
    req_id = next_route_req_id(req_id);
  }
  if (ptw_l2_enable_) {
    if (ptw_l2_done_) {
      q_.ptw_l2_busy = false;
      q_.ptw_l2_sent = false;
      q_.ptw_l2_axi_id = uint8_t((q_.ptw_l2_axi_id + 1u) & 0xfu);
    } else if (ptw_l2_start_) {
      q_.ptw_l2_busy = true;
      q_.ptw_l2_sent = false;
      q_.ptw_l2_addr = ptw_l2_start_addr_;
      q_.ptw_l2_req_id = ptw_l2_start_id_;
    } else if (ptw_l2_acc_) {
      q_.ptw_l2_sent = true;
    }
  }
  q_.next_req_id = req_id;
}
