// The staged LSU (the only LSU). Design and rules: docs/LSU_PIPE.md.
//
// Hardware reading: pcur = registers, pnxt = next register values (pnxt == pcur at the start of a cycle, seq() copies
// pnxt to pcur). Each comb phase reads registers (pcur) and writes next values (pnxt) or per-cycle wires (pw).
// One file per phase (BackTop order), this file has the clock edge and the phases' composition:
//   comb_outputs    LsuPipeOutputs.cpp     cal / lsu2dis / lsu2rob: cycle-start views
//   comb_writeback  LsuPipeWriteback.cpp   ROB commit marks stores committed, MMIO response, DCache responses (STLF
//                                          confirm, hit / forward select, park / replay), write-back ports, STA completions
//   comb_translate  LsuPipeTranslate.cpp   AGU arrivals (STD write, STA, load), DTLB lookup, partial-address STQ CAM
//   comb_requests   LsuPipeRequests.cpp    allocation, flush / mispredict, DCache / MMIO requests, committed-store drain,
//                                          STQ retire, wake-up pass, replay-register fill
#include "LsuPipeInternal.h"
#include "ViptDataChecker.h"

// pcur = pnxt, committing the 5 dirty-tracked LSU queue arrays (ldq, stq, wcb, ldmeta, rawq) in O(dirty).
void RealLsu::seq_pipe() {
  static_assert(std::is_trivially_copyable_v<lp::LsuPipeState>);
  static_assert(LSU_RQ_SIZE <= 32, "ldq bitmasks assume LSU_RQ_SIZE <= 32");
  static_assert(STQ_SIZE == 64, "StqCamSoa assumes STQ_SIZE == 64");
  using namespace lp;
  const LsuPipeState &n = pnxt;
  LsuPipeState &c = pcur_;

  uint32_t ldq_m = c.ldq_mask;
  uint32_t ldq_rpw_m = c.ldq_rpw_mask;
  uint32_t ldq_rdy_m = c.ldq_rdy_mask;
  uint32_t ldq_wbp_m = c.ldq_wbp_mask;
  uint32_t ldq_miss_m = c.ldq_miss_mask;
  pq_.ldq.seq_with([&](size_t i, const PLdq &, const PLdq &nd) {
    const uint32_t b = 1u << i;
    const uint32_t nb = ~b;
    ldq_m &= nb; ldq_rpw_m &= nb; ldq_rdy_m &= nb; ldq_wbp_m &= nb; ldq_miss_m &= nb;
    if (nd.st != L_EMPTY) {
      ldq_m |= b;
      if (nd.st == L_RPW) ldq_rpw_m |= b;
      else if (nd.st == L_RDY) ldq_rdy_m |= b;
      else if (nd.st == L_WBP) ldq_wbp_m |= b;
      if (nd.miss) ldq_miss_m |= b;
    }
  });
#ifdef LSU_SEQ_POISON
  for (int i = 0; i < LSU_RQ_SIZE; i++) {
    if (pq_.ldq.q(i).st == L_EMPTY) {
      const auto ep = pq_.ldq.q(i).epoch;
      std::memset(&pq_.ldq.q_raw_mut(i), 0xA5, sizeof(PLdq));
      std::memset(&pq_.ldq.d_raw_mut(i), 0xA5, sizeof(PLdq));
      pq_.ldq.q_raw_mut(i).st = pq_.ldq.d_raw_mut(i).st = L_EMPTY;
      pq_.ldq.q_raw_mut(i).epoch = pq_.ldq.d_raw_mut(i).epoch = ep;
    }
  }
#endif

  const uint64_t old_stq_live = stq_ring_mask(c.stq_head, c.stq_count);
  const uint64_t new_stq_live = stq_ring_mask(n.stq_head, n.stq_count);
  pq_.stq.seq_with([&](size_t i, const PStq &, const PStq &ns) {
    const uint64_t bit = 1ULL << i;
    const uint64_t nbit = ~bit;
    stq_soa_.raw_va_only &= nbit;
    stq_soa_.raw_pa &= nbit;
    stq_soa_.raw_pa_wrap &= nbit;
    stq_soa_.raw_unk &= nbit;
    stq_soa_.raw_ss_v &= nbit;
    stq_soa_.raw_trp &= nbit;
    stq_soa_.raw_all_va &= nbit;
    if (ns.trp) stq_soa_.raw_trp |= bit;
    if (!ns.suppress) {
      if (!ns.va_v) {
        stq_soa_.raw_unk |= bit;
        if (ns.ss_v) {
          stq_soa_.raw_ss_v |= bit;
          stq_soa_.ssid[i] = static_cast<uint8_t>(ns.ssid);
        }
      } else {
        stq_soa_.raw_all_va |= bit;
        stq_soa_.va_bidx[i] = static_cast<uint8_t>((uint32_t(ns.vaddr) >> 3) & 0xFFu);
        if (ns.pa_v) {
          const uint32_t sw = ld_width(ns.func3);
          if (ns.paddr <= 0xFFFFFFFFu - sw) {
            stq_soa_.raw_pa |= bit;
            stq_soa_.pa_lo_b[i] = ns.paddr ^ 0x80000000u;
            stq_soa_.pa_hi_b[i] = (ns.paddr + sw) ^ 0x80000000u;
          } else {
            stq_soa_.raw_pa_wrap |= bit;
          }
        } else {
          const uint32_t sw = ld_width(ns.func3);
          const uint16_t v0 = static_cast<uint16_t>(ns.vaddr & 0xFFFu);
          stq_soa_.raw_va_only |= bit;
          stq_soa_.va_lo[i] = v0;
          stq_soa_.va_hi[i] = static_cast<uint16_t>(v0 + sw);
        }
      }
    }
  });
#ifdef LSU_SEQ_POISON
  for (int i = 0; i < STQ_SIZE; i++) {
    if (!((new_stq_live >> i) & 1ULL)) {
      std::memset(&pq_.stq.q_raw_mut(i), 0xA5, sizeof(PStq));
      std::memset(&pq_.stq.d_raw_mut(i), 0xA5, sizeof(PStq));
    }
  }
#endif
  stq_soa_.live_mask = new_stq_live;
  stq_soa_.va_only_mask = stq_soa_.raw_va_only & new_stq_live;
  stq_soa_.pa_mask = stq_soa_.raw_pa & new_stq_live;
  stq_soa_.pa_wrap_mask = stq_soa_.raw_pa_wrap & new_stq_live;
  stq_soa_.unk_mask = stq_soa_.raw_unk & new_stq_live;
  stq_soa_.ss_v_mask = stq_soa_.raw_ss_v & new_stq_live;
  stq_soa_.trp_mask = stq_soa_.raw_trp & new_stq_live;

  // Update 256-bit registered STQ word bloom filter from cycle-start live STQ entries + accepted STAs (vaddr[10:3])
  pnxt.stq_bloom[0] = pnxt.stq_bloom[1] = pnxt.stq_bloom[2] = pnxt.stq_bloom[3] = 0;
  for (uint64_t m = old_stq_live & stq_soa_.raw_all_va; m; m &= m - 1) {
    const uint32_t b = stq_soa_.va_bidx[__builtin_ctzll(m)];
    pnxt.stq_bloom[b >> 6] |= 1ULL << (b & 63u);
  }
  for (int k = 0; k < STA; k++) {
    if (pw.s1[k].v && !pw.s1[k].replay) {
      const uint32_t b = (uint32_t(pq_.stq.d(pw.s1[k].stq).vaddr) >> 3) & 0xFFu;
      pnxt.stq_bloom[b >> 6] |= 1ULL << (b & 63u);
    }
  }

  pq_.wcb.seq_with([&](size_t i, const PWcbE &, const PWcbE &) {
    if (g_vipt_dc.enabled) std::memcpy(wcb_dbg_cur_[i], wcb_dbg_nxt_[i], 64);
  });
  uint64_t next_ldmeta_m = c.ldmeta_mask;
  pq_.ldmeta.seq_with([&](size_t i, const PLdMeta &, const PLdMeta &nd) {
    if (nd.v) next_ldmeta_m |= 1ULL << i;
    else next_ldmeta_m &= ~(1ULL << i);
  });
  uint64_t next_rawq_m = c.rawq_mask;
  pq_.rawq.seq_with([&](size_t i, const PRawEnt &, const PRawEnt &nd) {
    if (nd.v) next_rawq_m |= 1ULL << i;
    else next_rawq_m &= ~(1ULL << i);
  });

  c = n;
  c.ldq_mask = pnxt.ldq_mask = ldq_m;
  c.ldq_rpw_mask = pnxt.ldq_rpw_mask = ldq_rpw_m;
  c.ldq_rdy_mask = pnxt.ldq_rdy_mask = ldq_rdy_m;
  c.ldq_wbp_mask = pnxt.ldq_wbp_mask = ldq_wbp_m;
  c.ldq_miss_mask = pnxt.ldq_miss_mask = ldq_miss_m;
  c.ldmeta_mask = pnxt.ldmeta_mask = next_ldmeta_m;
  c.rawq_mask = pnxt.rawq_mask = next_rawq_m;
}

// outputs from the registers: wakeups, free counts to dispatch, completion to the ROB
void RealLsu::comb_outputs() {
  cal();
  lsu2dis();
  lsu2rob();
}

// committed stores, MMIO and DCache responses, load write-back to the EXU
void RealLsu::comb_writeback() {
  stq_commit();
  mmio_in();
  dcache2lsu();
  lsu2exe();
}

// AGU / STD results in, address translation, store-to-load forwarding
void RealLsu::comb_translate() {
  exe2lsu();
  tlb();
  stlf();
}

// allocation from dispatch, flush, the DCache / MMIO requests, ordering checks
void RealLsu::comb_requests() {
  dis2lsu();
  flush();
  lsu2dcache();
  mmio_out();
  check();
}
