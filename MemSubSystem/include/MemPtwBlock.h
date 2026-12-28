#pragma once

#include "MemRouteBlock.h"
#include "PtwWalkPort.h"
#include "ref.h"
#include "types.h"
#include <array>
#include <cstddef>
#include <cstdio>

class SimContext;

// Shared PTW submodule. Port-side requests are latched in comb_begin(), memory
// feedback is applied in comb_finish(), and seq() is the only state commit.
//   CONTRACT comb_request  in: in.dtlb_walk in.itlb_walk  out: out.ptw_walk_req
//   CONTRACT comb_feedback  in: in.dtlb_walk in.itlb_walk in.ptw_events in.ptw_grant in.wakeup  out: out.dtlb_walk out.itlb_walk
class MemPtwBlock {
public:
  struct In {
    const PtwWalkPortCombIn *dtlb_walk = nullptr, *itlb_walk = nullptr;   // the TLBs' walk requests / flushes of the cycle
    const PtwGrant *ptw_grant = nullptr;     // the route block's grant / response / wake-up
    const PtwEvent *ptw_events = nullptr;
    const ReplayWakeup *wakeup = nullptr;
  } in;
  struct Out {
    PtwReq *ptw_walk_req = nullptr;                                       // the walker's memory read request
    PtwWalkPortCombIn *dtlb_walk = nullptr, *itlb_walk = nullptr;          // consumed at the end of the cycle
  } out;
  void comb_request();    // the TLBs' walk requests in, the walker's memory read request out
  void comb_feedback();   // the route block's grant / response back; the TLBs' requests of this cycle consumed

  enum class Client : uint8_t {
    DTLB = 0,
    ITLB = 1,
    NUM_CLIENTS = 2,
  };

  enum class WalkRespResult : uint8_t {
    HANDLED,
    DROPPED,
    IGNORED,
  };

  using WalkClientIn = PtwWalkPortCombIn;    // a TLB's requests (PtwWalkPort.h)
  using WalkClientOut = PtwWalkPortCombOut;  // the walker's outputs to a TLB

  struct PortIn {
    std::array<WalkClientIn, static_cast<size_t>(Client::NUM_CLIENTS)>
        walk_clients{};
  };

  struct RoutedEvent {
    bool valid = false;   // a read of the page-table walker
    uint64_t data = 0;    // a PTE: one word (Sv32) or two (Sv39)
    uint8_t replay = 0;
    uint64_t req_addr = 0;
    size_t req_id = 0;
  };

  struct FeedbackIn {
    bool grant_valid = false;   // the walker's read was sent to the D-cache
    size_t grant_req_id = 0;
    std::array<RoutedEvent, LSU_LDU_COUNT> events{};
    uint8_t event_count = 0;
    bool wakeup_walk = false;
    // a TLB dropped its walk this cycle (flush / cancel): the client's walk state is cleared at the edge
    std::array<bool, static_cast<size_t>(Client::NUM_CLIENTS)> walk_client_flush{};
    bool sfence_flush = false;
  };

  struct CombOut {
    std::array<WalkClientOut, static_cast<size_t>(Client::NUM_CLIENTS)>
        walk_clients{};
    bool issue_walk_read = false;
    uint64_t walk_read_addr = 0;
  };

  MemPtwBlock() { init(); }

  void init();
  void comb_begin(const PortIn &in);
  void comb_finish(const FeedbackIn &in);
  void seq();

  // the outputs to the TLBs as of the last clock edge (each TLB's walk port reads its own)
  PtwWalkPortCombOut dtlb_q{}, itlb_q{};
  void latch_client_outputs() {
    dtlb_q = comb_.walk_clients[static_cast<size_t>(Client::DTLB)];
    itlb_q = comb_.walk_clients[static_cast<size_t>(Client::ITLB)];
  }

  const CombOut &comb_outputs() const { return comb_; }

private:
  struct WalkClientState {
    bool req_pending = false;
    bool req_inflight = false;
    PtwWalkReq req = {};
    bool resp_valid = false;
    PtwWalkResp resp = {};
  };

  enum class WalkState : uint8_t {
    IDLE,
    L1_REQ,
    L1_WAIT_RESP,
    L2_REQ,
    L2_WAIT_RESP,
    STLB_LK,
  };

  static constexpr size_t kClientCount = static_cast<size_t>(Client::NUM_CLIENTS);
  static constexpr size_t kStlbWays    = L2TLB_WAYS;
  static constexpr size_t kStlbSets    = L2TLB_ENTRIES / L2TLB_WAYS;
  static constexpr size_t kSpEntries   = L2TLB_SP_ENTRIES;
  static constexpr size_t kPwcEntries  = L2TLB_PWC_ENTRIES;

  struct StlbEntry {
    bool valid = false;
    bool global = false;
    uint32_t root = 0;   // satp.ppn[PPN_BITS-1:0]
    uint32_t vpn = 0;    // vaddr[38:12] (27b)
    uint32_t ppn = 0;    // pte[10+PPN_BITS-1:10]
    uint8_t perm = 0;    // pte[7:0]
  };

  struct SpEntry {
    bool valid = false;
    bool global = false;
    uint8_t level = 0;   // 1 (2MB) or 2 (1GB)
    uint32_t root = 0;   // PPN_BITS
    uint16_t vpn2 = 0;   // 9b
    uint16_t vpn1 = 0;   // 9b
    uint32_t ppn = 0;    // PPN_BITS
    uint8_t perm = 0;    // 8b
  };

  struct PwcEntry {
    bool valid = false;
    bool is_l1 = false;  // false = L2 (top level), true = L1 (mid level)
    uint32_t root = 0;   // PPN_BITS
    uint16_t vpn2 = 0;   // 9b
    uint16_t vpn1 = 0;   // 9b (0 for L2)
    uint32_t ppn = 0;    // PPN_BITS
  };

  struct L2TlbOp {
    bool flush_all = false;
    bool touch_plru = false;
    uint16_t touch_set = 0;
    uint8_t touch_way = 0;
    bool wr_stlb = false;
    bool wr_sp = false;
    bool wr_pwc = false;
    bool wr_global = false;
    uint8_t wr_level = 0;
    uint32_t wr_root = 0;
    uint32_t wr_vpn = 0;
    uint32_t wr_ppn = 0;
    uint8_t wr_perm = 0;
  };

  struct DtlbQEntry {
    bool valid = false;
    bool stlb_rd_issued = false;
    bool stlb_checked = false;
    bool in_ptw = false;
    bool resp_ready = false;
    PtwWalkReq req = {};
    PtwWalkResp resp = {};
  };

  struct StlbWrPend {
    bool valid = false;
    bool global = false;
    uint32_t root = 0;
    uint32_t vpn = 0;
    uint32_t ppn = 0;
    uint8_t perm = 0;
  };

  struct State {
    std::array<WalkClientState, kClientCount> walk_clients{};
    WalkState walk_state = WalkState::IDLE;
    bool walk_active = false;
    Client walk_owner = Client::DTLB;
    Client walk_rr_next = Client::DTLB;
    uint64_t walk_l1_pte = 0;   // the non-leaf PTE the next level is read from
    uint8_t walk_level = 0;     // level of the PTE read in flight (Sv39: 2, 1, 0)
    uint32_t walk_drop_resp_credit = 0;
    bool walk_req_id_valid = false;
    size_t walk_req_id = 0;
    L2TlbOp l2_op{};
    std::array<DtlbQEntry, DTLB_WALK_SLOTS> dtlb_q{};
    int walk_dtlb_slot = -1;
    uint8_t dtlb_ptw_rr = 0;
    uint8_t dtlb_resp_rr = 0;
    StlbWrPend stlb_wr_pend{};
    bool itlb_stlb_rd_this_cyc = false;
  };

  static size_t client_idx(Client c) { return static_cast<size_t>(c); }
  static void reset_state(State &state);
  static void reset_outputs(CombOut &out) { out = {}; }
  static void project_outputs_from_state(const State &client_state,
                                         const State &walk_req_state,
                                         CombOut &out);
  static void flush_walk_client_state(State &state, Client client);
  static uint16_t stlb_index(uint32_t vpn) {
    return static_cast<uint16_t>(((vpn & 0x1FFu) ^ ((vpn >> 9) & 0x1FFu)) & (kStlbSets - 1));
  }
  static uint8_t plru_update(uint8_t p, uint8_t way);
  static uint8_t plru_victim(uint8_t p);

  void apply_port_inputs(const PortIn &in);
  void select_walk_owner();
  void schedule_dtlb_stlb_rd();
  void refresh_outputs() { project_outputs_from_state(d, q_, comb_); }
  void apply_grant(const FeedbackIn &in);
  void apply_events(const FeedbackIn &in);
  void apply_wakeups(const FeedbackIn &in);
  void send_walk_req(Client client, const PtwWalkReq &req);
  void on_walk_read_granted(size_t req_id);
  WalkRespResult on_walk_mem_resp(size_t req_id, uint64_t pte);
  WalkRespResult on_walk_mem_replay(size_t req_id, uint8_t replay_reason);
  void retry_active_walk();
  void reset_l2tlb();
  void apply_stlb_lookup();
  void apply_dtlb_stlb_and_resp();
  void apply_l2tlb_seq(const L2TlbOp &op);

  // registers: q (read in comb only by comb_begin, written only by seq / init) and d (comb writes it; comb_begin starts it from q)
  using Regs = State;
  Regs q_{};
  Regs d{};
  CombOut comb_{};
  std::array<std::array<StlbEntry, kStlbWays>, kStlbSets> stlb_{};
  std::array<uint8_t, kStlbSets> stlb_plru_{};
  std::array<SpEntry, kSpEntries> sp_cam_{};
  uint8_t sp_rr_ = 0;
  std::array<PwcEntry, kPwcEntries> pwc_{};
  uint8_t pwc_rr_ = 0;
};
