// I-cache top: the tag / valid arrays, the ITLB (TlbMmu), the memory ports and the icache_module state machine, one cycle per
// comb_calc() call (comb and the I-cache's own clock edge: the I-cache steps inside the front end's comb). The module computes the request / miss / refill state; this file only connects it:
//   arrays (register file, read in the cycle of the lookup) -> module meta lookup -> ITLB translation -> module meta + data lookup
//   -> memory read / D-cache probe requests -> fetch-group output (instruction words from the functional memory) -> clock edge.
#include "trace_hook.h"
#include "fatal.h"
#include "../front_IO.h"
#include "../front_module.h"
#include "../frontend.h"
#include "AXI_Interconnect_IO.h"
#include "Csr.h"
#include "GenericTable.h"
#include "FrontTop.h"
#include "PtwWalkPort.h"
#include "RISCV.h"
#include "TlbMmu.h"
#include "config.h"
#include "include/icache_module.h"
#include "icache_top.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

static_assert(ICACHE_LINE_SIZE <= axi_interconnect::MAX_READ_TRANSACTION_BYTES, "ICACHE_LINE_SIZE exceeds the AXI read transaction limit");

namespace {
constexpr int kLineSlots = ICACHE_LINE_SIZE / SLOT_BYTES;
inline void l0_plru_touch(uint8_t *plru, int cap, int slot) {
  int node = 0, lo = 0, hi = cap;
  while (hi - lo > 1) {
    const int mid = (lo + hi) / 2;
    const bool right = slot >= mid;
    plru[node] = right ? 0 : 1;
    node = 2 * node + (right ? 2 : 1);
    if (right) lo = mid; else hi = mid;
  }
}
inline int l0_plru_victim(const bool *valid, const uint8_t *plru, int cap) {
  for (int i = 0; i < cap; ++i) if (!valid[i]) return i;
  int node = 0, lo = 0, hi = cap;
  while (hi - lo > 1) {
    const int mid = (lo + hi) / 2;
    const bool right = plru[node] != 0;
    node = 2 * node + (right ? 2 : 1);
    if (right) lo = mid; else hi = mid;
  }
  return lo;
}
inline void snapshot_icache_line(uint64_t paddr, uint32_t *dst) {
  const uint64_t base = paddr & ~uint64_t(ICACHE_LINE_SIZE - 1u);
  // Committed memory only: uncommitted speculative ROB stores never reach L1D/L2/L3/DDR (matching RTL icache_arr).
  for (uint32_t w = 0; w < ICACHE_WORD_NUM; ++w) dst[w] = tbhook::mem_read_committed(base + 4u * w);
}
inline uint32_t read_line_window(const uint32_t *line, uint32_t byte_off) {
  const uint32_t w = (byte_off & (ICACHE_LINE_SIZE - 1u)) >> 2;
  if ((byte_off & 2u) == 0u) return line[w];
  const uint32_t lo = line[w] >> 16;
  const uint32_t hi = (w + 1u < ICACHE_WORD_NUM) ? (line[w + 1u] & 0xFFFFu) : 0u;
  return lo | (hi << 16);
}
}  // namespace

template <class TagP, class ValidP>
void ICacheTop::forward_pending(uint32_t index, TagP &tag, ValidP &valid) const {
  if (edge_.reset) { tag = TagP{}; valid = ValidP{}; }
  for (int s = 0; s < edge_.n; ++s) {
    const auto &tw = edge_.tw[s];
    if (tw.invalidate_all) valid = ValidP{};
    if (tw.we && tw.index == index) { tag.chunks[tw.way][0] = tw.tag; valid.chunks[tw.way][0] = tw.valid; }
  }
}

void ICacheTop::clear_outputs(ICacheOut *co) {
  co->icache_read_complete = false;
  co->fetch_pc = 0;
  for (int i = 0; i < FETCH_WIDTH; ++i) { co->fetch_group[i] = INST_NOP; co->page_fault_inst[i] = false; co->inst_valid[i] = false; }
  co->perf_req_fire = co->perf_miss_event = co->perf_miss_busy = false;
  co->perf_itlb_hit = co->perf_itlb_miss = co->perf_itlb_fault = false;
}

// The front end may send a request: the module is idle and ready, no recovery (fence.i / sfence / invalidate) in progress.
bool ICacheTop::read_ready(bool hold_for_recovery, bool reset) const {
  if (reset) return true;
  const auto &r = mod_.io.regs;
  const bool busy = r.lookup_pending_r || r.req_valid_r || r.miss_txid_valid_r || r.state != icache_module_n::IDLE ||
                    r.mem_axi_state != icache_module_n::AXI_IDLE || fdip_q_.fb_v;
  return !hold_for_recovery && r.ifu_req_ready_r && !busy && mod_.io.out.ifu_req_ready;
}

// Fetch-group output of the module's response: words come from the L1I data array (matching RTL icache_arr).
void ICacheTop::drive_fetch_group(ICacheOut *co) {
  const auto &o = mod_.io.out;
  if (!o.ifu_resp_valid) return;
  co->icache_read_complete = true;
  co->fetch_pc = o.ifu_resp_pc;
  co->fetch_paddr = o.ifu_resp_paddr;
  co->fetch_single_word = o.ifu_resp_single_word;
  const bool pf = o.ifu_page_fault;
  if (o.ifu_resp_single_word) {   // an uncached single word
    co->fetch_group[0] = pf ? INST_NOP : tbhook::mem_read_committed(o.ifu_resp_paddr);
    co->page_fault_inst[0] = pf;
    co->inst_valid[0] = true;
    if (kRvc) {   // one 4-byte word = two 2-byte slots; the window of the second slot is the word's upper half plus the next word
      co->fetch_group[1] = pf ? INST_NOP : tbhook::fetch_window_at(o.ifu_resp_paddr + SLOT_BYTES);
      co->page_fault_inst[1] = pf;
      co->inst_valid[1] = true;
    }
    return;
  }
  const int base = static_cast<int>((o.ifu_resp_pc & (ICACHE_LINE_SIZE - 1u)) / SLOT_BYTES);
  uint32_t line_buf[ICACHE_WORD_NUM];
  const uint32_t *line_ptr = nullptr;
  if (!pf) {
    if (mod_.io.table_write.we) {
      snapshot_icache_line(o.ifu_resp_paddr, line_buf);
      line_ptr = line_buf;
    } else {
      const uint32_t idx = static_cast<uint32_t>((o.ifu_resp_pc >> ICACHE_OFFSET_BITS) & (ICACHE_SET_NUM - 1u));
      const uint32_t ptag = static_cast<uint32_t>((o.ifu_resp_paddr >> 12) & PPN_MASK);
      const int way = peek_way(idx, ptag);
      if (way >= 0) line_ptr = data_[idx][way];
    }
  }
  for (int i = 0; i < FETCH_WIDTH && base + i < kLineSlots; ++i) {
    if (pf) {
      co->fetch_group[i] = INST_NOP;
    } else if (line_ptr != nullptr) {
      co->fetch_group[i] = read_line_window(line_ptr, static_cast<uint32_t>((o.ifu_resp_paddr + SLOT_BYTES * i) & (ICACHE_LINE_SIZE - 1u)));
    } else {
      co->fetch_group[i] = tbhook::fetch_window_at(o.ifu_resp_paddr + SLOT_BYTES * i);
    }
    co->page_fault_inst[i] = pf;
    co->inst_valid[i] = true;
  }
}

void ICacheTop::drive_perf(ICacheOut *co, bool req_valid, bool itlb_invoked, TlbMmu::Result itlb_ret) {
  const auto &h = mod_;
  co->perf_req_fire = req_valid && co->icache_read_ready;
  co->perf_miss_event = h.perf.miss_issue_valid;
  const auto st = static_cast<icache_module_n::ICacheState>(h.io.regs.state);
  co->perf_miss_busy = st == icache_module_n::SWAP_IN || st == icache_module_n::WAIT_DCACHE_AFTER_MEM || st == icache_module_n::DRAIN;
  if (!itlb_invoked) return;
  if (itlb_ret == TlbMmu::Result::OK) co->perf_itlb_hit = true;
  else if (itlb_ret == TlbMmu::Result::FAULT) co->perf_itlb_fault = true;
  else co->perf_itlb_miss = true;
}

void ICacheTop::fill_lookup_meta() {
  auto &d = mod_.io.lookup_in;
  d = {};
  d.meta_resp_valid = lookup_.meta_valid;
  if (!lookup_.meta_valid) return;
  for (uint32_t w = 0; w < ICACHE_WAY_NUM; ++w) { d.lookup_set_tag[w] = lookup_.tag[w]; d.lookup_set_valid[w] = lookup_.valid[w]; }
  d.lookup_set_repl = repl_[lookup_.index & (ICACHE_SET_NUM - 1u)];
}
void ICacheTop::fill_lookup_data() {
  auto &d = mod_.io.lookup_in;
  const auto &o = mod_.io.out;
  const uint32_t index = static_cast<uint32_t>(o.lookup_data_req_index), way = static_cast<uint32_t>(o.lookup_data_req_way);
  d.data_resp_valid = false;
  d.data_resp_way = 0;
  if (!o.lookup_data_req_valid || !lookup_.data_valid || lookup_.index != index || way >= ICACHE_WAY_NUM) return;
  d.data_resp_valid = true;
  d.data_resp_way = static_cast<uint8_t>(way);
}

// Combinational part of the cycle (module + ITLB + ports).
void ICacheTop::comb(ICacheIn *ci, ICacheOut *co) {
  clear_outputs(co);
  co->fetch_paddr = 0;
  co->fetch_single_word = false;
  if (ci->reset) {   // (the module itself is reset at the edge: icache_seq)
    out.axi->req.valid = false; out.axi->req.addr = 0; out.axi->req.total_size = 0; out.axi->req.id = 0; out.axi->req.bypass = false; out.axi->resp.ready = false;
    out.probe_req->req_valid = false; out.probe_req->req_addr = 0;
    itlb_walk_resp_buf_ = {};
    itlb_walk_req_buf_ = {};
    itlb.comb(true, false, nullptr, nullptr, 0);
    out.itlb_walk->req_valid = false;
    out.itlb_walk->resp_consumed = false;
    out.itlb_walk->flush = false;
    out.itlb_walk->sfence_flush = false;
    ptw_r_v_d_ = false; ptw_take_d_ = false;
    co->icache_read_ready = true;
    fdip_dc_req_v_ = false; fdip_dc_req_addr_ = 0;
    dc_req_v_d_ = false; dc_req_addr_d_ = 0;
    dc_chan_busy_d_ = false;
    return;
  }
  // (a satp write does not flush the ITLB: the architectural shootdown is SFENCE.VMA -> itlb_flush)
  const bool hold_for_recovery = ci->itlb_flush || ci->fence_i || ci->invalidate_req;
  const bool req_valid = ci->icache_read_valid;

  const uint8_t axi_acc_id = static_cast<uint8_t>(in.axi_q->req.accepted_id & 0xF);
  const uint8_t axi_rsp_id = static_cast<uint8_t>(in.axi_q->resp.id & 0xF);
  const bool fdip_acc = in.axi_q->req.accepted && axi_acc_id >= kFdipTxBase && axi_acc_id < kFdipTxBase + kFdipN;
  const bool fdip_rsp_id = in.axi_q->resp.valid && axi_rsp_id >= kFdipTxBase && axi_rsp_id < kFdipTxBase + kFdipN;
  const bool fdip_rsp = fdip_rsp_id && fdip_q_.slots[axi_rsp_id - kFdipTxBase].active &&
                        fdip_q_.slots[axi_rsp_id - kFdipTxBase].issued && !fdip_q_.fb_v;
  const bool fdip_busy_req = fdip_q_.sending >= 0 && !fdip_acc;

  auto &hin = mod_.io.in;
  hin.refetch = ci->refetch || ci->invalidate_req || ci->fence_i;
  hin.flush = ci->fence_i;
  hin.pc = ci->fetch_address;
  hin.ifu_req_valid = req_valid;
  hin.ppn = 0;
  hin.ppn_valid = false;
  hin.page_fault = false;
  hin.mem_req_ready = fdip_busy_req ? false : in.axi_q->req.ready;
  hin.mem_req_accepted = fdip_acc ? false : in.axi_q->req.accepted;
  hin.mem_req_accepted_id = axi_acc_id;
  hin.mem_resp_valid = (edge_.kill_step || fdip_rsp_id) ? false : in.axi_q->resp.valid;
  hin.mem_resp_id = axi_rsp_id;
  hin.dcache_resp_valid = in.probe_resp->resp_valid;
  hin.dcache_resp_retry = in.probe_resp->resp_retry;
  hin.dcache_resp_miss = in.probe_resp->resp_miss;
  hin.dcache_resp_l2_stale = in.probe_resp->resp_l2_stale;
  const bool dc_orphan = dc_chan_busy_q_ && !mod_.io.regs.dcache_probe_inflight_r && !fdip_q_.probe_v;
  hin.dcache_probe_busy = fdip_q_.probe_v || dc_orphan;

  fill_lookup_meta();
  mod_.comb_lookup_meta();

  // ITLB (with 1-cycle boundary register on PTW responses matching icache_itlb.sv)
  bool itlb_invoked = false;
  TlbMmu::Result itlb_ret = TlbMmu::Result::OK;
  if (!edge_.kill_step) {
    itlb_walk_resp_buf_ = {};
    if (in.itlb_walk) {
      itlb_walk_resp_buf_.req_ready = in.itlb_walk->req_ready && !ptw_r_v_q_;
    }
    itlb_walk_resp_buf_.resp_valid = ptw_r_v_q_;
    itlb_walk_resp_buf_.resp = ptw_r_q_;
    itlb_walk_req_buf_ = {};
  }
  {   // 8-entry PLRU L0 ITLB (0-cycle hit, 1-cycle miss to 64-entry L1 ITLB; bare/M-mode bypassed)
    const bool translate = !ci->refetch && mod_.io.out.mmu_req_valid;
    if (translate && edge_.kill_step) { fatal("[icache_top] ERROR: the invalidate step (K) uses the ITLB\n"); }
    if (!edge_.kill_step) {
      const CsrStatusIO &cs = csr_state().status;
      const uint64_t cur_satp = static_cast<uint64_t>(cs.satp);
      const uint8_t cur_priv = static_cast<uint8_t>(cs.privilege & 0x3u);
      const bool sv_en = ((cur_satp >> 60) == 8u) && (cur_priv != 3u);
      const bool ctx_match = (cur_satp == l0_satp_q_) && (cur_priv == l0_priv_q_);
      l0_d_valid_ = true;
      l0_satp_d_ = cur_satp;
      l0_priv_d_ = cur_priv;
      l0_clear_d_ = ci->itlb_flush || !ctx_match;
      l0_install_d_ = false;
      l0_hit_slot_d_ = -1;
      l0_fault_v_d_ = (ci->itlb_flush || ci->refetch || !ctx_match) ? false : l0_fault_v_q_;
      l0_fault_vtag_d_ = l0_fault_vtag_q_;
      if (!sv_en) {
        if (ci->itlb_flush || ci->refetch || translate) {
          const TlbMmu::Req req{true, static_cast<pc_t>(mod_.io.out.mmu_req_vtag) << 12, 0};
          TlbMmu::Resp resp;
          itlb.comb(ci->itlb_flush, ci->refetch, &req, &resp, translate ? 1 : 0);
          if (translate) {
            itlb_invoked = true;
            itlb_ret = resp.result;
            if (itlb_ret == TlbMmu::Result::OK) { hin.ppn_valid = true; hin.ppn = static_cast<uint32_t>((resp.paddr >> 12) & PPN_MASK); }
            else if (itlb_ret == TlbMmu::Result::FAULT) { hin.ppn_valid = true; hin.page_fault = true; }
          }
        } else {
          itlb.comb(false, false, nullptr, nullptr, 0);
        }
      } else if (translate) {
        const uint64_t vtag = static_cast<uint64_t>(mod_.io.out.mmu_req_vtag);
        int hit_slot = -1;
        if (!l0_clear_d_) {
          for (int i = 0; i < kL0ItlbEntries; ++i) {
            if (l0_v_q_[i] && l0_vtag_q_[i] == vtag) { hit_slot = i; break; }
          }
        }
        if (hit_slot >= 0) {
          itlb.comb(ci->itlb_flush, ci->refetch, nullptr, nullptr, 0);
          l0_hit_slot_d_ = hit_slot;
          hin.ppn_valid = true;
          hin.ppn = l0_ppn_q_[hit_slot];
          itlb_invoked = true;
          itlb_ret = TlbMmu::Result::OK;
        } else if (!l0_clear_d_ && l0_fault_v_q_ && l0_fault_vtag_q_ == vtag) {
          itlb.comb(ci->itlb_flush, ci->refetch, nullptr, nullptr, 0);
          hin.ppn_valid = true;
          hin.page_fault = true;
          l0_fault_v_d_ = false;
          itlb_invoked = true;
          itlb_ret = TlbMmu::Result::FAULT;
        } else {
          // L0 miss: look up 64-entry L1 ITLB this cycle; stall fetch 1 cycle and refill L0 at posedge.
          const TlbMmu::Req req{true, static_cast<pc_t>(vtag) << 12, 0};
          TlbMmu::Resp resp;
          itlb.comb(ci->itlb_flush, ci->refetch, &req, &resp, 1);
          itlb_invoked = true;
          itlb_ret = TlbMmu::Result::RETRY;
          if (resp.result == TlbMmu::Result::OK) {
            l0_install_d_ = true;
            l0_install_vtag_d_ = vtag;
            l0_install_ppn_d_ = static_cast<uint32_t>((resp.paddr >> 12) & PPN_MASK);
          } else if (resp.result == TlbMmu::Result::FAULT) {
            l0_fault_v_d_ = true;
            l0_fault_vtag_d_ = vtag;
          }
        }
      } else {
        itlb.comb(ci->itlb_flush, ci->refetch, nullptr, nullptr, 0);
      }
    }
  }
  if (!edge_.kill_step) {
    const bool core_req_v = itlb_walk_req_buf_.req_valid;
    const bool core_cons = itlb_walk_req_buf_.resp_consumed;
    const bool in_resp_v = in.itlb_walk && in.itlb_walk->resp_valid;
    const bool ptw_take = in_resp_v && !ptw_r_v_q_ && !ci->refetch && !ci->itlb_flush && !core_req_v;
    out.itlb_walk->req_valid = itlb_walk_req_buf_.req_valid;
    out.itlb_walk->req = itlb_walk_req_buf_.req;
    out.itlb_walk->flush = itlb_walk_req_buf_.flush;
    out.itlb_walk->sfence_flush = itlb_walk_req_buf_.sfence_flush;
    out.itlb_walk->resp_consumed = ptw_take;
    ptw_take_d_ = ptw_take;
    if (ptw_take) ptw_r_d_ = in.itlb_walk->resp;
    ptw_r_v_d_ = (ci->refetch || ci->itlb_flush) ? false
                 : (ptw_take ? true : (ptw_r_v_q_ && !core_cons && !core_req_v));
  }

  fill_lookup_meta();
  mod_.comb_lookup_meta();
  fill_lookup_data();
  mod_.comb_lookup_data();

  const auto &ho = mod_.io.out;
  out.axi->req.valid = ho.mem_req_valid;
  out.axi->req.addr = ho.mem_req_addr;
  out.axi->req.total_size = static_cast<uint8_t>(ho.mem_req_total_size);
  out.axi->req.id = static_cast<uint8_t>(ho.mem_req_id & 0xF);
  out.axi->req.bypass = ho.mem_req_bypass;
  if (!edge_.kill_step) {
    const bool resp_ready = ho.mem_resp_ready || fdip_rsp;
    out.axi->resp.ready = resp_ready;
  }
  out.probe_req->req_valid = dc_req_v_q_;
  out.probe_req->req_addr = dc_req_addr_q_;

  // Real-AXI/LLC/DRAM S2-confirmed FDIP (2 slots, txid 8..9, 8-entry VA queue, 1-beat DCache probe + 1-entry fill buf)
  if (!edge_.kill_step) {
    const bool demand_idle_req =
        (static_cast<icache_module_n::ICacheState>(mod_.io.regs.state) == icache_module_n::IDLE) &&
        mod_.io.regs.req_valid_r;
    const bool demand_tw_we = mod_.io.table_write.we;
    const bool fb_drain = fdip_q_.fb_v && !ci->fence_i && !demand_tw_we && !demand_idle_req;
    fdip_d_ = fdip_q_;
    fdip_d_valid_ = true;
    fdip_inst_en_ = false;
    fdip_dc_req_v_ = false;
    fdip_dc_req_addr_ = 0;
    if (ci->fence_i) {
      fdip_d_.fb_v = false;
      fdip_d_.qh = fdip_d_.qn = 0;
      fdip_d_.probe_retry = false;
      if (fdip_d_.probe_v) fdip_d_.probe_cancel = true;
      for (int s = 0; s < kFdipN; s++) {
        if (fdip_d_.slots[s].active) {
          if (fdip_d_.slots[s].issued || fdip_d_.sending == s) fdip_d_.slots[s].canceled = true;
          else fdip_d_.slots[s].active = false;
        }
      }
    } else if (fb_drain) {
      fdip_inst_en_ = true;
      fdip_inst_idx_ = fdip_q_.fb_idx;
      fdip_inst_ptag_ = fdip_q_.fb_ptag;
      std::memcpy(fdip_inst_line_, fdip_q_.fb_line, sizeof(fdip_inst_line_));
      fdip_d_.fb_v = false;
    }
    if (fdip_acc) {
      const int s = axi_acc_id - kFdipTxBase;
      fdip_d_.slots[s].issued = true;
      if (fdip_d_.sending == s) fdip_d_.sending = -1;
    }
    if (fdip_rsp) {
      const int s = axi_rsp_id - kFdipTxBase;
      if (fdip_d_.slots[s].active && !fdip_d_.slots[s].canceled && !ci->fence_i) {
        fdip_d_.fb_v = true;
        fdip_d_.fb_idx = fdip_d_.slots[s].index;
        fdip_d_.fb_ptag = fdip_d_.slots[s].ptag;
        std::memcpy(fdip_d_.fb_line, fdip_d_.slots[s].line, sizeof(fdip_d_.fb_line));
      }
      fdip_d_.slots[s] = FdipSlot{};
      if (fdip_d_.sending == s) fdip_d_.sending = -1;
    }
    const bool demand_dc_busy =
        ((mod_.io.regs.state != icache_module_n::IDLE) && !mod_.io.regs.dcache_probe_done_r) ||
        mod_.io.regs.dcache_probe_inflight_r || dc_orphan;
    auto find_free_slot = [&]() {
      for (int s = 0; s < kFdipN; s++) if (!fdip_d_.slots[s].active) return s;
      return -1;
    };
    auto is_dup_pa = [&](uint64_t pa) {
      if (mod_.io.regs.miss_txid_valid_r &&
          ((static_cast<uint64_t>(mod_.io.regs.ppn_r & PPN_MASK) << 12) | ((mod_.io.regs.req_index_r & 0x3Fu) << ICACHE_OFFSET_BITS)) == pa)
        return true;
      for (int s = 0; s < kFdipN; s++) if (fdip_d_.slots[s].active && fdip_d_.slots[s].paddr == pa) return true;
      if (fdip_q_.fb_v &&
          (((static_cast<uint64_t>(fdip_q_.fb_ptag & PPN_MASK) << 12) | ((fdip_q_.fb_idx & 0x3Fu) << ICACHE_OFFSET_BITS)) == pa))
        return true;
      return false;
    };
    // Complete in-flight 1-beat DCache coherency probe (miss in L1D+WB -> safe to issue AXI read)
    if (fdip_d_.probe_v) {
      if (ci->refetch || ci->fence_i) fdip_d_.probe_cancel = true;
      if (in.probe_resp->resp_valid) {
        fdip_d_.probe_v = false;
        const bool canc = fdip_d_.probe_cancel || ci->refetch || ci->fence_i;
        fdip_d_.probe_cancel = false;
        if (!canc) {
          if (in.probe_resp->resp_retry) {
            if (!demand_dc_busy) fdip_d_.probe_retry = true;
          } else if (in.probe_resp->resp_miss) {
            const uint64_t pa = fdip_d_.probe_pa;
            const uint32_t idx = fdip_d_.probe_idx;
            const uint32_t ptag = static_cast<uint32_t>((pa >> 12) & PPN_MASK);
            const int free_s = find_free_slot();
            if (fdip_d_.sending < 0 && !ho.mem_req_valid && free_s >= 0 && !is_dup_pa(pa)) {
              FdipSlot sl{true, false, false, pa, idx, ptag, {}};
              snapshot_icache_line(pa, sl.line);
              fdip_d_.slots[free_s] = sl;
              fdip_d_.sending = free_s;
            }
          }
        }
      }
    }
    // Stage P2: Launch next 1-beat DCache probe from tag-filtered stage (icache_fdip.sv pk_chk_*_q)
    if (ci->refetch || ci->fence_i) {
      fdip_d_.pk_v = false;
      fdip_d_.pk_chk_v = false;
    }
    if (ci->refetch || ci->fence_i || demand_dc_busy) {
      fdip_d_.probe_retry = false;
    } else if (!fdip_q_.probe_v && fdip_d_.probe_retry) {
      fdip_d_.probe_retry = false;
      fdip_d_.probe_v = true;
      fdip_d_.probe_cancel = false;
      fdip_dc_req_v_ = true;
      fdip_dc_req_addr_ = fdip_q_.probe_pa;
    } else if (!fdip_q_.probe_v && fdip_d_.sending < 0 && !ho.mem_req_valid &&
               find_free_slot() >= 0 && fdip_q_.pk_chk_v) {
      fdip_d_.pk_chk_v = false;
      const uint64_t pa = fdip_q_.pk_chk_pa;
      const uint32_t idx = fdip_q_.pk_chk_idx;
      if (!is_dup_pa(pa)) {
        fdip_d_.probe_v = true;
        fdip_d_.probe_cancel = false;
        fdip_d_.probe_pa = pa;
        fdip_d_.probe_idx = idx;
        fdip_dc_req_v_ = true;
        fdip_dc_req_addr_ = pa;
      }
    }
    // Stage P1: 1-cycle ICache tag-array pre-filter (pk_v_q -> pk_chk_v_q)
    if (!ci->refetch && !ci->fence_i && !fdip_q_.pk_chk_v && fdip_q_.pk_v) {
      fdip_d_.pk_v = false;
      const uint64_t pa = fdip_q_.pk_pa;
      const uint32_t idx = fdip_q_.pk_idx;
      const uint32_t ptag = static_cast<uint32_t>((pa >> 12) & PPN_MASK);
      if (!peek_hit(idx, ptag)) {
        fdip_d_.pk_chk_v = true;
        fdip_d_.pk_chk_pa = pa;
        fdip_d_.pk_chk_idx = idx;
      }
    }
    // Stage P0: 1-pop/cycle VA queue + L0 ITLB translate (q -> pk_v_q; streams 1 line/cyc when !pk_chk_v)
    if (!ci->refetch && !ci->fence_i && (!fdip_q_.pk_v || !fdip_q_.pk_chk_v) && fdip_d_.qn > 0) {
      const pc_t va = fdip_d_.q[fdip_d_.qh];
      fdip_d_.qh = (fdip_d_.qh + 1) % kFdipQ;
      fdip_d_.qn--;
      uint64_t pa = 0;
      if (peek_translate(va, pa)) {
        pa &= ~uint64_t(ICACHE_LINE_SIZE - 1u);
        if (pa >= 0x80000000ULL && pa < PADDR_LIMIT) {
          fdip_d_.pk_v = true;
          fdip_d_.pk_pa = pa;
          fdip_d_.pk_idx = static_cast<uint32_t>((va >> ICACHE_OFFSET_BITS) & (ICACHE_SET_NUM - 1u));
        }
      }
    }
  }
  dc_req_v_d_ = fdip_dc_req_v_ || ho.dcache_req_valid;
  dc_req_addr_d_ = fdip_dc_req_v_ ? fdip_dc_req_addr_ : ho.dcache_req_addr;
  dc_chan_busy_d_ = dc_req_v_d_ ? true : (in.probe_resp->resp_valid ? false : dc_chan_busy_q_);
  if (fdip_d_.sending >= 0) {
    const FdipSlot &sl = fdip_d_.slots[fdip_d_.sending];
    out.axi->req.valid = true;
    out.axi->req.addr = sl.paddr;
    out.axi->req.total_size = ICACHE_LINE_SIZE - 1u;
    out.axi->req.id = static_cast<uint8_t>(kFdipTxBase + fdip_d_.sending);
    out.axi->req.bypass = false;
  }

  co->icache_read_ready = read_ready(hold_for_recovery, false);
  drive_fetch_group(co);
  drive_perf(co, req_valid, itlb_invoked, itlb_ret);
  if (ho.ifu_resp_valid && ho.miss) {
    fatal("[icache_top] ERROR: miss is true when ifu_resp is valid\n");
  }
}

// One step: the array read (the pending table writes of this cycle forwarded), the module comb, the step's table write.
void ICacheTop::step(ICacheIn *ci, ICacheOut *co) {
  bind_.bind();
  const auto &r = mod_.io.regs;
  const pc_t lookup_pc = r.req_valid_r ? r.req_pc_r : r.lookup_pending_r ? r.lookup_pc_r : ci->fetch_address;
  const uint32_t index = (lookup_pc >> ICACHE_OFFSET_BITS) & (ICACHE_SET_NUM - 1u);
  TagTable::ReadReq tag_read{};
  ValidTable::ReadReq valid_read{};
  tag_read.enable = !ci->reset && !ci->refetch &&
                    (ICACHE_LOOKUP_LATENCY == 0 ? (ci->icache_read_valid || r.req_valid_r || r.lookup_pending_r) : r.lookup_pending_r);
  valid_read.enable = tag_read.enable;
  tag_read.address = valid_read.address = index;
  TagTable::ReadResp tag_resp{};
  ValidTable::ReadResp valid_resp{};
  tags_.comb(tag_read, tag_resp);
  valid_.comb(valid_read, valid_resp);
  if (tag_resp.valid) forward_pending(index, tag_resp.payload, valid_resp.payload);
  lookup_ = {};
  lookup_.meta_valid = tag_resp.valid && valid_resp.valid;
  lookup_.data_valid = tag_resp.valid;
  lookup_.index = index;
  for (uint32_t w = 0; w < ICACHE_WAY_NUM; ++w) { lookup_.tag[w] = tag_resp.payload.chunks[w][0]; lookup_.valid[w] = valid_resp.payload.chunks[w][0]; }

  comb(ci, co);
  edge_.tw[edge_.n++] = mod_.io.table_write;   // (a reset cycle does not run the module: its last table write again)
}

// The fetch step of the cycle (R1 = N(R0)): outputs, memory-side requests, the ITLB lookup. Nothing is latched here.
void ICacheTop::comb_calc(ICacheIn *ci, ICacheOut *co) {
  edge_ = {};
  edge_.reset = ci->reset;
  edge_.refetch = ci->refetch;
  step(ci, co);
}

// A predecode flush invalidates the I-cache's request in flight: R2 = K(R1), the kill step evaluated on this cycle's
// fetch-step result (the module's comb reads io.regs, so R1 is presented there for the evaluation and the registers are
// restored after it; they change only at the edge). Its outputs replace this cycle's; its memory-side requests are the
// cycle's last (RTL: the memory-side outputs are those of the last step).
void ICacheTop::invalidate_step(ICacheOut *co) {
  if (edge_.reset || edge_.n != 1) { fatal("[icache_top] ERROR: invalidate step without a fetch step\n"); }
  edge_.had_invalidate = true;
  ICacheIn inv{};
  inv.invalidate_req = true;
  const icache_module_n::ICacheRegs q = mod_.io.regs;
  mod_.io.regs = mod_.io.reg_write;   // R1
  edge_.kill_step = true;
  step(&inv, co);
  edge_.kill_step = false;
  mod_.io.regs = q;
}

// The clock edge: module registers (R1 or R2, or the reset state), the ITLB, the table writes of the steps in order.
void ICacheTop::seq() {
  if (edge_.n == 0) return;   // (no I-cache step this cycle)
  if (edge_.reset) {
    tags_.reset(); valid_.reset(); mod_.reset(); for (auto &r : repl_) r = 0;
    fdip_q_ = FdipState{};
    fdip_d_ = FdipState{};
    fdip_d_valid_ = fdip_inst_en_ = fdip_pair_miss_en_ = false;
    fdip_pair_miss_en_q_ = false; fdip_pair_miss_va_q_ = 0;
    fdip_dc_req_v_ = false; fdip_dc_req_addr_ = 0;
    dc_req_v_q_ = false; dc_req_addr_q_ = 0;
    dc_req_v_d_ = false; dc_req_addr_d_ = 0;
    dc_chan_busy_q_ = false; dc_chan_busy_d_ = false;
    ptw_r_v_q_ = false; ptw_r_q_ = {};
    for (int i = 0; i < kL0ItlbEntries; ++i) { l0_v_q_[i] = false; l0_vtag_q_[i] = 0; l0_ppn_q_[i] = 0; l0_plru_q_[i] = 0; }
    l0_satp_q_ = 0; l0_priv_q_ = 0;
    l0_fault_v_q_ = false; l0_fault_vtag_q_ = 0;
    l0_d_valid_ = l0_clear_d_ = l0_install_d_ = false; l0_hit_slot_d_ = -1;
  } else {
    mod_.seq();
    ptw_r_v_q_ = ptw_r_v_d_;
    if (ptw_take_d_) ptw_r_q_ = ptw_r_d_;
    if (l0_d_valid_) {
      l0_satp_q_ = l0_satp_d_;
      l0_priv_q_ = l0_priv_d_;
      if (l0_clear_d_) {
        for (int i = 0; i < kL0ItlbEntries; ++i) { l0_v_q_[i] = false; l0_plru_q_[i] = 0; }
      }
      if (l0_hit_slot_d_ >= 0) {
        l0_plru_touch(l0_plru_q_, kL0ItlbEntries, l0_hit_slot_d_);
      }
      if (l0_install_d_) {
        int slot = -1;
        for (int i = 0; i < kL0ItlbEntries; ++i) {
          if (l0_v_q_[i] && l0_vtag_q_[i] == l0_install_vtag_d_) { slot = i; break; }
        }
        if (slot < 0) slot = l0_plru_victim(l0_v_q_, l0_plru_q_, kL0ItlbEntries);
        l0_v_q_[slot] = true;
        l0_vtag_q_[slot] = l0_install_vtag_d_;
        l0_ppn_q_[slot] = l0_install_ppn_d_;
        l0_plru_touch(l0_plru_q_, kL0ItlbEntries, slot);
      }
      l0_fault_v_q_ = l0_fault_v_d_;
      l0_fault_vtag_q_ = l0_fault_vtag_d_;
      l0_d_valid_ = false;
    }
  }
  itlb.seq();   // (the kill step does not use the ITLB: a second seq would be a no-op)
  bool demand_tw_we = false;
  for (int s = 0; s < edge_.n; ++s) {
    const auto &tw = edge_.tw[s];
    TagTable::WriteReq tag_write{};
    ValidTable::WriteReq valid_write{};
    if (tw.we) {
      demand_tw_we = true;
      tag_write.enable = valid_write.enable = true;
      tag_write.address = valid_write.address = tw.index;
      tag_write.payload.chunks[tw.way][0] = tw.tag;
      valid_write.payload.chunks[tw.way][0] = tw.valid;
      tag_write.chunk_enable[tw.way] = valid_write.chunk_enable[tw.way] = true;
      snapshot_icache_line(
          (static_cast<uint64_t>(tw.tag) << 12) | (static_cast<uint64_t>(tw.index & 0x3Fu) << ICACHE_OFFSET_BITS),
          data_[tw.index][tw.way]);
    }
    if (tw.invalidate_all) { demand_tw_we = true; valid_.reset(); }
    if (tw.touch_we) {
      uint16_t &st = repl_[static_cast<uint32_t>(tw.touch_index) & (ICACHE_SET_NUM - 1u)];
      st = icache_module_n::icache_repl_update(st, static_cast<uint32_t>(tw.touch_way), tw.touch_fill);
    }
    tags_.seq(TagTable::ReadReq{}, tag_write);
    valid_.seq(ValidTable::ReadReq{}, valid_write);
  }
  if (!edge_.reset) {
    dc_req_v_q_ = dc_req_v_d_;
    dc_req_addr_q_ = dc_req_addr_d_;
    dc_chan_busy_q_ = dc_chan_busy_d_;
    if (fdip_d_valid_) fdip_q_ = fdip_d_;
    if (fdip_inst_en_ && !demand_tw_we) {
      const uint32_t idx = fdip_inst_idx_ & (ICACHE_SET_NUM - 1u);
      if (!peek_hit(idx, fdip_inst_ptag_)) {
        const auto &vp = valid_.peek_row(idx);
        int way = -1;
        for (int w = 0; w < ICACHE_WAY_NUM; ++w) if (!vp.chunks[w][0]) { way = w; break; }
        if (way < 0) {
          way = (icache_module_n::icache_repl_mode() != 0)
                    ? static_cast<int>(icache_module_n::icache_repl_victim(repl_[idx]))
                    : static_cast<int>(prefetch_rot_[idx]++ % ICACHE_WAY_NUM);
        }
        TagTable::WriteReq tw{};
        ValidTable::WriteReq vw{};
        tw.enable = vw.enable = true;
        tw.address = vw.address = idx;
        tw.payload.chunks[way][0] = fdip_inst_ptag_;
        vw.payload.chunks[way][0] = 1;
        tw.chunk_enable[way] = vw.chunk_enable[way] = true;
        tags_.seq(TagTable::ReadReq{}, tw);
        valid_.seq(ValidTable::ReadReq{}, vw);
        std::memcpy(data_[idx][way], fdip_inst_line_, sizeof(fdip_inst_line_));
        if (icache_module_n::icache_repl_mode() != 0) {
          repl_[idx] = icache_module_n::icache_repl_update(repl_[idx], static_cast<uint32_t>(way), true);
        }
      }
    }
    if (fdip_pair_miss_en_q_) enqueue_fdip(&fdip_pair_miss_va_q_, 1, false);
    if (edge_.refetch) {
      fdip_pair_miss_en_q_ = false;
      fdip_pair_miss_va_q_ = 0;
    } else {
      fdip_pair_miss_en_q_ = !edge_.had_invalidate && fdip_pair_miss_en_;
      if (fdip_pair_miss_en_) fdip_pair_miss_va_q_ = fdip_pair_miss_va_;
    }
  }
  fdip_d_valid_ = fdip_inst_en_ = fdip_pair_miss_en_ = false;
  edge_ = {};
}

// Same-page line-straddle 2-fetch / FE_IPF: functional tag peek (no state change): is the line with this physical tag resident in set `index`?
int ICacheTop::peek_way(uint32_t index, uint32_t ptag) {
  auto tp = tags_.peek_row(index);
  auto vp = valid_.peek_row(index);
  forward_pending(index, tp, vp);   // (this cycle's table writes, before the edge)
  for (int w = 0; w < ICACHE_WAY_NUM; ++w)
    if (vp.chunks[w][0] && tp.chunks[w][0] == ptag) return w;
  return -1;
}
bool ICacheTop::peek_hit(uint32_t index, uint32_t ptag) { return peek_way(index, ptag) >= 0; }

// Same-page line-straddle 2-fetch: the next line of the same 4 KiB page, read in parallel with the block's line (4-bank ICache);
// its physical address is the block's page + the line offset (no second ITLB lookup).
bool ICacheTop::fetch_second(pc_t a_vpc, pc_t a_paddr, pc_t b_vpc, int nwords, uint32_t *words, int &actual_n) {
  actual_n = 0;
  if (mod_.io.table_write.we) return false;
  if ((a_vpc >> 12) != (b_vpc >> 12)) return false;   // (the caller only asks for a line of the same page)
  const uint64_t pb = (static_cast<uint64_t>(a_paddr) & ~0xFFFULL) | static_cast<uint64_t>(b_vpc & 0xFFFu);
  if (pb < 0x80000000ULL || pb >= PADDR_LIMIT) return false;
  const uint32_t idx0 = static_cast<uint32_t>((b_vpc >> ICACHE_OFFSET_BITS) & (ICACHE_SET_NUM - 1u));
  const uint32_t ptag0 = static_cast<uint32_t>((pb >> 12) & PPN_MASK);
  const int way0 = peek_way(idx0, ptag0);
  if (way0 < 0) {
    if (!edge_.kill_step) {
      fdip_pair_miss_en_ = true;
      const pc_t next_line = (a_vpc & ~pc_t(0xfff)) |
                            (((a_vpc & 0xfff) + ICACHE_LINE_SIZE) & (0xfff & ~(ICACHE_LINE_SIZE - 1u)));
      if (next_line != (b_vpc & ~pc_t(ICACHE_LINE_SIZE - 1u))) std::abort();
      fdip_pair_miss_va_ = next_line;
    }
    return false;
  }
  const int b_slot0 = static_cast<int>((b_vpc & (ICACHE_LINE_SIZE - 1u)) / SLOT_BYTES);
  int avail = kLineSlots - b_slot0;
  if (avail > nwords) avail = nwords;
  actual_n = avail;
  const bool same_line = (pb >> ICACHE_OFFSET_BITS) == (static_cast<uint64_t>(a_paddr) >> ICACHE_OFFSET_BITS);
  uint32_t line_buf[ICACHE_WORD_NUM];
  const uint32_t *line_ptr = data_[idx0][way0];
  if (same_line && mod_.io.table_write.we) {
    snapshot_icache_line(pb, line_buf);
    line_ptr = line_buf;
  }
  for (int i = 0; i < avail; ++i) words[i] = read_line_window(line_ptr, static_cast<uint32_t>((pb + SLOT_BYTES * i) & (ICACHE_LINE_SIZE - 1u)));
  return avail > 0;
}

void ICacheTop::enqueue_fdip(const pc_t *cand, int n, bool clear_all) {
  if (clear_all) { fdip_q_.qh = fdip_q_.qn = 0; }
  for (int i = 0; i < n; i++) {
    const pc_t lva = cand[i] & ~pc_t(ICACHE_LINE_SIZE - 1u);
    bool dup = false;
    for (int k = 0; k < kFdipQ; k++) {
      if ((k + kFdipQ - fdip_q_.qh) % kFdipQ < fdip_q_.qn && fdip_q_.q[k] == lva) { dup = true; break; }
    }
    if (dup) continue;
    if (fdip_q_.qn >= kFdipQ) {
      fdip_q_.qh = (fdip_q_.qh + 1) % kFdipQ;
      fdip_q_.qn--;
    }
    fdip_q_.q[(fdip_q_.qh + fdip_q_.qn) % kFdipQ] = lva;
    fdip_q_.qn++;
  }
}

// ITLB lookup without side effects (read-only 8-entry L0 ITLB peek under Sv39; bare/M-mode identity).
bool ICacheTop::peek_translate(pc_t v_addr, uint64_t &p_addr) {
  const CsrStatusIO &cs = csr_state().status;
  const uint64_t cur_satp = static_cast<uint64_t>(cs.satp);
  const uint8_t cur_priv = static_cast<uint8_t>(cs.privilege & 0x3u);
  const bool sv_en = ((cur_satp >> 60) == 8u) && (cur_priv != 3u);
  if (sv_en) {
    if (l0_clear_d_) return false;
    const uint64_t vtag = static_cast<uint64_t>(v_addr) >> 12;
    for (int i = 0; i < kL0ItlbEntries; ++i) {
      if (l0_v_q_[i] && l0_vtag_q_[i] == vtag) {
        p_addr = (static_cast<uint64_t>(l0_ppn_q_[i] & PPN_MASK) << 12) | static_cast<uint64_t>(v_addr & 0xfffu);
        return true;
      }
    }
    return false;
  }
  return itlb.peek_translate(p_addr, v_addr, 0);
}

// Fast-warmup replay (EXP-011): a ready-made L1I tag / valid state and ITLB state.
void ICacheTop::warm_install(const uint32_t tag[ICACHE_SET_NUM][ICACHE_WAY_NUM], const bool valid[ICACHE_SET_NUM][ICACHE_WAY_NUM]) {
  for (int set = 0; set < ICACHE_SET_NUM; ++set) {
    TagTable::WriteReq tw{};
    ValidTable::WriteReq vw{};
    tw.enable = vw.enable = true;
    tw.address = vw.address = set;
    for (int w = 0; w < ICACHE_WAY_NUM; ++w) {
      tw.payload.chunks[w][0] = tag[set][w];
      vw.payload.chunks[w][0] = valid[set][w];
      tw.chunk_enable[w] = vw.chunk_enable[w] = true;
      if (valid[set][w])
        snapshot_icache_line((static_cast<uint64_t>(tag[set][w]) << 12) | ((static_cast<uint64_t>(set) & 0x3Fu) << ICACHE_OFFSET_BITS),
                             data_[set][w]);
    }
    tags_.seq(TagTable::ReadReq{}, tw);
    valid_.seq(ValidTable::ReadReq{}, vw);
  }
}
void ICacheTop::warm_install_itlb(const void *entries, int count, int repl_ptr) {
  itlb.warm_install(static_cast<const TlbMmu::TlbEntry *>(entries), count, repl_ptr);
}
