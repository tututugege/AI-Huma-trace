#pragma once
// I-cache top: the tag / valid arrays, the ITLB (TlbMmu), the memory ports and the icache_module state machine, one cycle per
// comb_calc() call (comb and the I-cache's own clock edge: the I-cache steps inside the front end's comb). The module computes the request / miss / refill state; this file only connects it:
//   arrays (register file, read in the cycle of the lookup) -> module meta lookup -> ITLB translation -> module meta + data lookup
//   -> memory read / D-cache probe requests -> fetch-group output (instruction words from the functional memory) -> clock edge.
#include "../front_IO.h"
#include "../front_module.h"
#include "AXI_Interconnect_IO.h"
#include "GenericTable.h"
#include "TlbMmu.h"
#include "config.h"
#include "include/icache_module.h"
#include <functional>
#include <memory>

class SimContext;
struct ICacheMemPortReq;
struct ICacheMemPortResp;

// The front end's fetch step is a phase of the I-cache (ports named after the front end's wires):
//   CONTRACT comb_fetch  in: in.axi_q in.fetch_addr_head in.global_refetch in.global_reset in.in.ctrl in.probe_resp in.itlb_walk  out: out.axi.req.addr out.axi.req.bypass out.axi.req.id out.axi.req.total_size out.axi.req.valid out.axi.resp.ready out.ic_in out.ic_k out.ic_out out.itlb_walk out.probe_req
//   CONTRACT comb_invalidate  in: in.axi_q in.predecode_flush in.probe_resp in.itlb_walk  out: out.axi.req.addr out.axi.req.bypass out.axi.req.id out.axi.req.total_size out.axi.req.valid out.axi.resp.ready out.ic_k out.itlb_walk out.probe_req
class ICacheTop {
public:
  struct In {
    const bool *global_reset = nullptr;
    const bool *global_refetch = nullptr;
    const FrontTopIn *in = nullptr;                 // the front end's inputs (redirect / fence)
    const FetchAddrFifoOut *fetch_addr_head = nullptr;
    const bool *predecode_flush = nullptr;          // the checker's refetch (the invalidate step)
    const axi_interconnect::ReadMasterPort_t *axi_q = nullptr;   // the AXI read port's outputs of the last cycle (a register)
    const ICacheMemPortResp *probe_resp = nullptr;                 // the D-cache probe's response (a register)
    const PtwWalkPortCombOut *itlb_walk = nullptr;                 // the page-table walker's outputs to the ITLB (registered)
  } in;
  struct Out {
    ICacheIn ic_in{};
    ICacheOut ic_out{};
    ICacheOut ic_k{};      // the outputs of the invalidate step K (a predecode flush), which replace ic_out
    axi_interconnect::ReadMasterPort_t *axi = nullptr;   // the AXI read master: requests driven this cycle
    ICacheMemPortReq *probe_req = nullptr;               // the D-cache probe (I-cache miss -> D-cache lookup)
    PtwWalkPortCombIn *itlb_walk = nullptr;              // the ITLB's requests to the page-table walker (its TLB, itlb, writes them)
  } out;
  void comb_fetch();
  void comb_invalidate();   // a predecode flush: the invalidate step K   // the address popped from the fetch-address FIFO into the I-cache
  void set_context(SimContext *ctx) { bind_.ctx_set = ctx; }
  // the ITLB's walk port is buffered by a 1-cycle boundary register on PTW responses (icache_itlb.sv)
  void bind_walk() { itlb.walk_resp = &itlb_walk_resp_buf_; itlb.walk_req = &itlb_walk_req_buf_; }

  bool read_ready(bool hold_for_recovery, bool reset) const;   // from the registers (before the comb of the cycle)
  void comb_calc(ICacheIn *ci, ICacheOut *co);              // the fetch step R1 = N(R0)
  void invalidate_step(ICacheOut *co);   // a predecode flush: R2 = K(R1)
  void seq();                                                  // the clock edge
  bool peek_hit(uint32_t index, uint32_t ptag);
  int peek_way(uint32_t index, uint32_t ptag);
  bool fetch_second(pc_t a_vpc, pc_t a_paddr, pc_t b_vpc, int nwords, uint32_t *words, int &actual_n);
  bool peek_translate(pc_t v_addr, uint64_t &p_addr);
  void enqueue_fdip(const pc_t *cand, int n, bool clear_all);
  void warm_install(const uint32_t tag[ICACHE_SET_NUM][ICACHE_WAY_NUM], const bool valid[ICACHE_SET_NUM][ICACHE_WAY_NUM]);
  void warm_install_itlb(const void *entries, int count, int repl_ptr);

private:
  // Real-AXI/LLC/DRAM S2-confirmed FDIP (2 slots, txid 8..9 on MASTER_ICACHE, 8-entry VA queue, 1-pop/cycle)
  static constexpr int kFdipN = 2;
  static constexpr uint8_t kFdipTxBase = 8;
  static constexpr int kFdipQ = 8;
  struct FdipSlot {
    bool active = false, issued = false, canceled = false;
    uint64_t paddr = 0;
    uint32_t index = 0, ptag = 0;
    uint32_t line[ICACHE_WORD_NUM] = {};
  };
  enum class FbState : uint8_t { IDLE = 0, RD = 1, CMP = 2, WR = 3 };
  struct FdipState {
    FdipSlot slots[kFdipN]{};
    int sending = -1;
    pc_t q[kFdipQ]{};
    int qh = 0, qn = 0;
    bool probe_v = false, probe_retry = false, probe_cancel = false;
    uint64_t probe_pa = 0;
    uint32_t probe_idx = 0;
    // 1-cycle peek translation + 1RW Tag SRAM read stage (icache_fdip.sv pk_v_q/pk_checked_q/pk_pa_q/pk_idx_q)
    bool pk_v = false;
    bool pk_checked = false;
    uint64_t pk_pa = 0;
    uint32_t pk_idx = 0;
    // 1-cycle tag-array pre-filter stage (icache_fdip.sv pk_chk_v_q/pk_chk_pa_q/pk_chk_idx_q)
    bool pk_chk_v = false;
    uint64_t pk_chk_pa = 0;
    uint32_t pk_chk_idx = 0;
    // 3-stage 1RW FDIP fill buffer FSM (IDLE -> RD -> CMP -> WR)
    FbState fb_state = FbState::IDLE;
    uint32_t fb_idx = 0, fb_ptag = 0;
    uint32_t fb_line[ICACHE_WORD_NUM] = {};
  };
  FdipState fdip_q_{};
  FdipState fdip_d_{};
  bool fdip_d_valid_ = false;
  bool fdip_inst_en_ = false;
  uint32_t fdip_inst_idx_ = 0, fdip_inst_ptag_ = 0;
  uint32_t fdip_inst_line_[ICACHE_WORD_NUM] = {};
  // S4a: 2-bank (even/odd) synchronous 1RW Tag SRAM read output pipeline (matches icache_tag_bank.sv)
  bool tag_rd_v_q_[2] = {false, false};
  uint32_t tag_rd_row_q_[2] = {0, 0};
  uint32_t tag_rd_data_q_[2][ICACHE_WAY_NUM] = {};
  bool tag_rd_re_d_[2] = {false, false};
  bool tag_rd_we_d_[2] = {false, false};
  uint32_t tag_rd_row_d_[2] = {0, 0};
  bool tag_rd_inv_d_ = false;
  bool tag_rd_d_valid_ = false;
  bool dem_tag_rdy_ = false;
  bool fdip_pair_miss_en_ = false;
  pc_t fdip_pair_miss_va_ = 0;
  // 1-cycle register on Block-B miss enqueue into FDIP (icache.sv b_miss_en_q/b_miss_va_q)
  bool fdip_pair_miss_en_q_ = false;
  pc_t fdip_pair_miss_va_q_ = 0;
  bool fdip_dc_req_v_ = false;
  uint64_t fdip_dc_req_addr_ = 0;
  // 1-cycle registered icache -> mem_route DCache probe channel (icache.sv dc_req_v_q/dc_req_addr_q/dc_chan_busy_q)
  bool dc_req_v_q_ = false, dc_req_v_d_ = false;
  uint64_t dc_req_addr_q_ = 0, dc_req_addr_d_ = 0;
  bool dc_chan_busy_q_ = false, dc_chan_busy_d_ = false;
  // 1-cycle boundary register on ITLB PTW response (icache_itlb.sv ptw_r_v_q/ptw_r_q)
  PtwWalkPortCombOut itlb_walk_resp_buf_{};
  PtwWalkPortCombIn itlb_walk_req_buf_{};
  bool ptw_r_v_q_ = false, ptw_r_v_d_ = false, ptw_take_d_ = false;
  PtwWalkResp ptw_r_q_{}, ptw_r_d_{};

  // 8-entry PLRU L0 ITLB (matches icache_itlb.sv L0_ENTRIES=8: 0-cycle hit, 1-cycle miss to L1 ITLB)
  static constexpr int kL0ItlbEntries = 8;
  bool l0_v_q_[kL0ItlbEntries] = {};
  uint64_t l0_vtag_q_[kL0ItlbEntries] = {};
  uint32_t l0_ppn_q_[kL0ItlbEntries] = {};
  uint8_t l0_plru_q_[kL0ItlbEntries] = {};
  uint64_t l0_satp_q_ = 0;
  uint8_t l0_priv_q_ = 0;
  bool l0_fault_v_q_ = false;
  uint64_t l0_fault_vtag_q_ = 0;
  bool l0_d_valid_ = false;
  bool l0_clear_d_ = false;
  bool l0_install_d_ = false;
  uint64_t l0_install_vtag_d_ = 0;
  uint32_t l0_install_ppn_d_ = 0;
  int l0_hit_slot_d_ = -1;
  uint64_t l0_satp_d_ = 0;
  uint8_t l0_priv_d_ = 0;
  bool l0_fault_v_d_ = false;
  uint64_t l0_fault_vtag_d_ = 0;

  using TagTable = GenericTable<ICACHE_SET_NUM, ICACHE_WAY_NUM, ICACHE_TAG_BITS>;
  using ValidTable = GenericTable<ICACHE_SET_NUM, ICACHE_WAY_NUM, 1>;
  icache_module_n::ICache mod_;   // the I-cache module (rtl/frontend/icache/icache_ctl.sv)
  TagTable tags_;
  ValidTable valid_;
  uint32_t data_[ICACHE_SET_NUM][ICACHE_WAY_NUM][ICACHE_WORD_NUM] = {};
  uint8_t prefetch_rot_[ICACHE_SET_NUM] = {};
  uint16_t repl_[ICACHE_SET_NUM] = {};   // ICACHE_REPL=plru / srrip: replacement state per set (written at the edge)
  // The array read of this cycle, as the module sees it.
  struct LookupResp {
    bool meta_valid = false, data_valid = false;
    uint32_t index = 0;
    uint32_t tag[ICACHE_WAY_NUM] = {};
    bool valid[ICACHE_WAY_NUM] = {};
  } lookup_;

  // What the I-cache is bound to: the context (taken at the next step), the ITLB and its walk port.
  struct Binding {
    SimContext *ctx = nullptr, *ctx_set = nullptr;   // ctx_set: icache_set_context(); ctx: bound at the next cycle

    void bind() { ctx = ctx_set; }
  } bind_;
  TlbMmu itlb{ITLB_ENTRIES, TlbMmu::Kind::ITLB};   // the ITLB (looked up in the fetch step, its edge in seq)

  // One I-cache cycle as in the RTL (rtl/frontend/icache/icache_ctl.sv): the fetch step R1 = N(R0) (comb_calc), on a
  // predecode flush R2 = K(R1) on top of it (invalidate_step); the module registers, the ITLB and the tag / valid arrays
  // are updated once, at the clock edge (seq). The table writes of the steps wait for the edge; a read of the arrays in
  // the same cycle sees them (forwarded, as through a write-through bypass).
  struct Edge {
    bool reset = false;                 // reset this cycle: arrays and module back to the reset state at the edge
    bool refetch = false;               // refetch in step 0 (clears b_miss_en_q)
    bool had_invalidate = false;        // invalidate step K ran this cycle (suppresses b_miss_en_q)
    int n = 0;                          // steps of this cycle (1, or 2 with the invalidate)
    icache_module_n::ICacheTableWrite tw[2] = {};   // each step's table write, applied in order at the edge
    bool kill_step = false;             // inside invalidate_step (K must not use the ITLB)
  } edge_;

  template <class TagP, class ValidP> void forward_pending(uint32_t index, TagP &tag, ValidP &valid) const;
  static void clear_outputs(ICacheOut *co);
  void drive_fetch_group(ICacheOut *co);
  void drive_perf(ICacheOut *co, bool req_valid, bool itlb_invoked, TlbMmu::Result itlb_ret);
  void fill_lookup_meta();
  void fill_lookup_data();
  void comb(ICacheIn *ci, ICacheOut *co);
  void step(ICacheIn *ci, ICacheOut *co);
};
