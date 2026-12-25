#pragma once

#include "AXI_Interconnect_IO.h"
#include "DcacheConfig.h"
#include "FrontTop.h"
#include "IO.h"
#include <cstdint>
#include <cstdio>
class SimContext;
constexpr uint32_t DcacheReqIdRouteBit = 1u << 31;
constexpr uint32_t MemRouteBlockReqID = DcacheReqIdRouteBit;

static inline bool dcache_req_id_is_route(uint32_t req_id) {
  return (req_id & DcacheReqIdRouteBit) != 0;
}

static inline uint32_t next_route_req_id(uint32_t req_id) {
  uint32_t next = req_id + 1;
  return dcache_req_id_is_route(next) ? next : MemRouteBlockReqID;
}

enum class Owner : uint8_t {
  NONE = 0,
  LSU,
  ICACHE,
  PTW_WALK,
};
struct PtwReq {
  wire<1> valid;
  wire<PA_BITS> addr;
};
struct PtwGrant {
  wire<1> valid;
  Owner owner;
  uint32_t req_id;
};
struct PtwEvent {
  wire<1> valid;
  Owner owner;
  uint64_t data;   // the PTE for page-walk reads (rv64: 8 bytes)
  uint8_t replay;
  uint64_t req_addr;
  uint32_t req_id;
};
struct ReplayWakeup {
  wire<1> walk;   // the page-table walker's read must be re-issued
};
struct MemRouteIn {
  DcacheLsuIO *dcache_resp;

  DCacheReqPorts *lsu_req;
  ICacheMemPortReq *icache_req;

  PtwReq *ptw_walk_req;
  const axi_interconnect::ReadMasterPort_t *ptw_axi = nullptr;
};

struct MemRouteOut {
  LsuDcacheIO *dcache_req;

  DcacheLsuIO *lsu_resp;
  ICacheMemPortResp *icache_resp;

  PtwGrant *ptw_grant;
  PtwEvent *ptw_events;

  ReplayWakeup *wakeup;
  axi_interconnect::ReadMasterPort_t *ptw_axi = nullptr;
};
struct IssueTag {
  Owner owner = Owner::NONE;
  uint64_t req_addr = 0;
  uint32_t req_id = 0;
};
struct MemRouteBlockState {
  IssueTag issued_tags;
  ReplayWakeup ptw_wait;

  wire<1> lsu_replay_valid;
  uint32_t lsu_replay_req_id;

  uint32_t next_req_id;

  // Direct PTW -> L2 (MASTER_PTW_R) channel state when PTW_L2=1
  bool ptw_l2_busy = false;
  bool ptw_l2_sent = false;
  bool ptw_l2_discard = false;
  uint64_t ptw_l2_addr = 0;
  uint32_t ptw_l2_req_id = 0;
  uint8_t ptw_l2_axi_id = 0;
  // 4-color physical-address probe FSM on Load port P3 (ICache / PTW) — 100% pure-FF driven into dcache_s1
  bool probe_active = false;
  bool probe_cont_q = false;
  uint8_t probe_next_step_q = 0;
  Owner probe_owner = Owner::NONE;
  uint64_t probe_addr = 0;
  uint32_t probe_req_id = 0;
  uint8_t probe_step = 0;
  uint8_t probe_c0 = 0;
  uint8_t ic_hint_color = 0;
  bool ic_pend_valid = false;
  uint64_t ic_pend_addr = 0;
  // Dirty-eviction snoop state for speculative parallel MASTER_PTW_R & ICache L2 reads (BLOCKER 1)
  bool ptw_dirty_evict_seen = false;
  bool ptw_wait_wb = false;
  bool ptw_l2_reissue = false;
  bool ic_dirty_evict_seen = false;
  bool ic_wait_wb = false;
  // 1-cycle registered PTW response & wakeup outputs (severs dcache/l2 -> mem_route -> ptw)
  bool ptw_event_valid_q = false;
  uint64_t ptw_event_data_q = 0;
  uint64_t ptw_event_addr_q = 0;
  uint32_t ptw_event_req_id_q = 0;
  bool ptw_wakeup_walk_q = false;
};

// Comb phases in this block's own ports (MemSubsystem::init binds them; scripts/comb/modules.py checks them):
//   CONTRACT comb_response  in: in.dcache_resp in.ptw_axi.req.accepted in.ptw_axi.resp.valid out.lsu_resp  out: out.icache_resp out.lsu_resp out.ptw_events out.wakeup
//   CONTRACT comb_request  in: in.icache_req in.lsu_req in.ptw_walk_req  out: out.dcache_req out.ptw_axi.req.addr out.ptw_axi.req.bypass out.ptw_axi.req.id out.ptw_axi.req.total_size out.ptw_axi.req.valid out.ptw_axi.resp.ready out.ptw_grant
class MemRouteBlock {
public:
  using Regs = MemRouteBlockState;   // registers: q (read in comb through a const reference, written only by seq / init) and d (comb writes it; d == q at the start of every cycle)
  // wires of the cycle (seq records them): the walker's wait for a fill (-1: unchanged), the injected request
  int wait_walk_ = -1;
  Owner req_owner_ = Owner::NONE;
  uint64_t req_addr_ = 0;
  bool ptw_l2_enable_ = false;
  bool ptw_l2_acc_ = false;
  bool ptw_l2_done_ = false;
  bool ptw_l2_start_ = false;
  uint64_t ptw_l2_start_addr_ = 0;
  uint32_t ptw_l2_start_id_ = 0;
  bool probe_cont_ = false;
  uint8_t probe_next_step_ = 0;
  uint8_t ic_hint_next_ = 0;
  bool ic_hint_upd_ = false;
  bool req_is_cont_ = false;
  uint8_t req_c0_ = 0;
  uint8_t req_step_ = 0;
  uint32_t req_id_used_ = 0;
  bool ic_pend_take_ = false;
  bool ic_pend_set_ = false;
  uint64_t ic_pend_set_addr_ = 0;
  bool ptw_l2_mark_discard_ = false;
  bool ptw_l2_cancel_ = false;
  bool probe_resp_done_ = false;
  bool dirty_evict_v_ = false;
  uint64_t dirty_evict_a_ = 0;
  bool ptw_dirty_snoop_ = false;
  bool ptw_l2_drop_stale_ = false;
  bool ptw_wb_drained_ = false;
  bool ic_dirty_snoop_ = false;
  bool ic_enter_wait_wb_ = false;
  bool ic_wb_done_ = false;
  bool ptw_event_valid_d_ = false;
  uint64_t ptw_event_data_d_ = 0;
  uint64_t ptw_event_addr_d_ = 0;
  uint32_t ptw_event_req_id_d_ = 0;
  bool ptw_wakeup_walk_d_ = false;
  const Regs &q() const { return q_; }
  MemRouteIn in;
  MemRouteOut out;

  void init();
  void comb_response();
  void comb_request();
  void seq();


private:
  Regs q_;
};
