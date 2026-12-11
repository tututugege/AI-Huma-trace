#include "MemSubsystem.h"
#include "config.h"
#include <assert.h>
#include <cinttypes>
#include <cstdio>
#include <cstring>

MemSubsystem::MemSubsystem(SimContext *) {}

MemSubsystem::~MemSubsystem() = default;

void MemSubsystem::init() {
  Assert(peripheral_req != nullptr && "MemSubsystem: peripheral_req is not connected");
  Assert(peripheral_resp != nullptr && "MemSubsystem: peripheral_resp is not connected");
  Assert(csr_interrupt_inject != nullptr &&
         "MemSubsystem: csr interrupt inject IO is not connected");

  // Route LSU/PTW/ICache requests through MemRouteBlock and capture raw
  // DCache responses before routing them back to their owners.
  dcache_.in.lsu2dcache = &dcache_req_mux_;
  dcache_.out.dcache2route = &dcache_resp_route_;

  // Internal MSHR ↔ DCache wires: RealDcache reads/writes MSHR IO structs
  // directly via pointers, keeping the connection zero-copy.
  dcache_.in.mshr2dcache = &mshr_dcache_io_;  // MSHR output → DCache input
  dcache_.out.dcache2mshr = &dcache_mshr_io_; // DCache output → MSHR input
  mshr_.in.dcache2mshr = &dcache_mshr_io_;    // DCache output → MSHR comb input
  mshr_.in.s1_q = &dcache_.s1_q();
  mshr_.out.mshr2dcache = &mshr_dcache_io_;   // MSHR output → DCache input

  Assert(dcache_axi_r && dcache_axi_w && ptw_axi_r && extra_axi_r && extra_axi_w && "MemSubsystem: AXI master ports not bound");
  mshr_.in.axi = dcache_axi_r;       // MSHR <-> the DCACHE_R master port
  mshr_.out.axi = dcache_axi_r;
  wb_.in.axi = dcache_axi_w;         // write buffer <-> the DCACHE_W master port
  wb_.out.axi = dcache_axi_w;
  mem_route_block.in.ptw_axi = ptw_axi_r;   // PTW direct L2 master port (MASTER_PTW_R)
  mem_route_block.out.ptw_axi = ptw_axi_r;

  // Internal WriteBuffer ↔ DCache wires.
  dcache_.in.wb2dcache = &wb_dcache_io_;  // WB output → DCache input
  dcache_.out.dcache2wb = &dcache_wb_io_; // DCache output → WB input
  wb_.in.dcache2wb = &dcache_wb_io_;      // DCache output → WB comb input
  wb_.in.s1_q = &dcache_.s1_q();
  wb_.out.wb2dcache = &wb_dcache_io_;     // WB output → DCache inputs


  mem_route_block.out.dcache_req = &dcache_req_mux_;  // MemRouteBlock output → DCache request multiplexer
  mem_route_block.in.dcache_resp = &dcache_resp_route_; // DCache response → MemRouteBlock input

  mem_route_block.in.lsu_req = &lsu2dcache->req_ports;
  mem_route_block.out.lsu_resp = dcache2lsu;

  mem_route_block.in.icache_req = icache_req;
  mem_route_block.out.icache_resp = icache_resp;

  mem_route_block.in.ptw_walk_req = &ptw_walk_req; // PTW walk request → MemRouteBlock input

  mem_route_block.out.ptw_events = &ptw_events; // MemRouteBlock output → PTW event signals
  mem_route_block.out.ptw_grant = &ptw_grant;   // MemRouteBlock output → PTW grant signals
  mem_route_block.out.wakeup = &wakeup;         // MemRouteBlock output → LSU wakeup signals

  // the shared page-table walker: the TLBs' walk ports, the route block's request / grant / response
  ptw_block.in.dtlb_walk = &dtlb_walk_req;
  ptw_block.in.itlb_walk = &itlb_walk_req;
  ptw_block.in.ptw_grant = &ptw_grant;
  ptw_block.in.ptw_events = &ptw_events;
  ptw_block.in.wakeup = &wakeup;
  ptw_block.out.ptw_walk_req = &ptw_walk_req;
  ptw_block.out.dtlb_walk = &dtlb_walk_req;
  ptw_block.out.itlb_walk = &itlb_walk_req;


  // ── Initialise sub-modules ─────────────────────────────────────────────────
  mshr_.init();
  wb_.init();
  dcache_.init();
  peripheral_axi_.in.commit_store = commit_store;
  peripheral_axi_.out.csr_interrupt_inject = csr_interrupt_inject;
  peripheral_model_.csr_interrupt_inject = peripheral_axi_.out.csr_interrupt_inject;
  peripheral_model_.reset_devices();
  peripheral_axi_.in.req = peripheral_req;
  peripheral_axi_.out.resp = peripheral_resp;
  peripheral_axi_.peripheral_model = &peripheral_model_;
  peripheral_axi_.in.read = extra_axi_r;   // MMIO <-> the EXTRA_R / EXTRA_W master ports
  peripheral_axi_.out.read = extra_axi_r;
  peripheral_axi_.in.write = extra_axi_w;
  peripheral_axi_.out.write = extra_axi_w;
  peripheral_axi_.init();

  ptw_block.init();
  mem_route_block.init();
  dtlb_walk_req = {};
  itlb_walk_req = {};

  dcache_req_mux_ = {};
  dcache_resp_route_ = {};
  dcache_empty_req_ = LsuDcacheIO{};

  mshr_dcache_io_ = {};
  dcache_mshr_io_ = {};
  wb_dcache_io_ = {};
  dcache_wb_io_ = {};
}


void MemSubsystem::configure_interrupt_latency(uint64_t seed,
                                               uint32_t min_cycles,
                                               uint32_t max_cycles) {
  peripheral_model_.configure_interrupt_latency(seed, min_cycles, max_cycles);
}


void MemSubsystem::sync_mmio_devices_from_backing() {
  peripheral_model_.sync_from_backing();
}
// DCache stage 2 of the request that stage 1 issued last cycle: the tag / fill array read, the stage-2 logic, the
// array writes, the response to the route block.
// DCache stage 1 of this cycle's requests (a port whose response is still held is blocked), and its metadata for the
// response next cycle.


void MemSubsystem::dcache_domain_seq(bool sample_mshr_perf) {
  dcache_.seq();   // (also its stage-1 request / response metadata registers)
  mshr_.seq(sample_mshr_perf);
  wb_.seq();
}

// The responses (before the back end: the AXI responses first, so a line that returns or a write-back that retires now is
// visible to the DCache this cycle) and the requests (after it: newly allocated MSHR / write-buffer entries start their
// AXI transaction in the same cycle); both from the contracts in MemSubsystem.h.
// The walk-port outputs (req_ready / resp of the shared PTW) are registers: set here, at the clock edge, from the PTW
// block's state and read by the TLBs during the next cycle.
void MemSubsystem::seq() {
  ptw_block.seq();
  dcache_domain_seq(true);
  peripheral_axi_.seq();   // (its MMIO load reads the devices before their tick)
  peripheral_model_.tick();
  mem_route_block.seq();
}

// ---- the shared page-table walker's comb phases (MemPtwBlock.h) ----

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

  // the grant
  if (in.ptw_grant->valid) {
    ptw_feedback.grant_valid = true;
    ptw_feedback.grant_req_id = in.ptw_grant->req_id;

    if (in.ptw_grant->owner != Owner::PTW_WALK) ptw_feedback.grant_valid = false;
  }

  // the walker read response (one event)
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
