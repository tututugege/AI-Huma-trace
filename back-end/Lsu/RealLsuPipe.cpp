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

// pcur = pnxt. The staged LSU's registers are 12 KB, nearly all of it the 64 LDQ and 64 STQ entries, of which only a few are live.
//  * LDQ: an entry that is L_EMPTY in both states is dead; the only field read from a dead entry is `epoch` (allocation bumps it), so
//    that one is copied and nothing else.
//  * STQ: only the entries inside the ring window [head, head + count) of either state are live (allocation rewrites an entry completely).
// LSU_SEQ_POISON fills the skipped entries of both states with garbage: a read of a stale field then changes the result.
void RealLsu::seq_pipe() {
  static_assert(std::is_trivially_copyable_v<lp::LsuPipeState>);
  using namespace lp;
  const LsuPipeState &n = pnxt;
  LsuPipeState &c = pcur_;
  uint32_t ldq_m = 0, ldq_rpw_m = 0, ldq_rdy_m = 0, ldq_wbp_m = 0, ldq_miss_m = 0;
  static_assert(LSU_RQ_SIZE <= 32, "ldq bitmasks assume LSU_RQ_SIZE <= 32");
  for (int i = 0; i < LSU_RQ_SIZE; i++) {
    if (c.ldq[i].st != L_EMPTY || n.ldq[i].st != L_EMPTY) {
      c.ldq[i] = n.ldq[i];
      if (c.ldq[i].st != L_EMPTY) {
        const uint32_t b = 1u << i;
        ldq_m |= b;
        if (c.ldq[i].st == L_RPW) ldq_rpw_m |= b;
        else if (c.ldq[i].st == L_RDY) ldq_rdy_m |= b;
        else if (c.ldq[i].st == L_WBP) ldq_wbp_m |= b;
        if (c.ldq[i].miss) ldq_miss_m |= b;
      }
    } else {
#ifdef LSU_SEQ_POISON
      const auto ep = n.ldq[i].epoch;
      std::memset(&c.ldq[i], 0xA5, sizeof(PLdq));
      std::memset(&pnxt.ldq[i], 0xA5, sizeof(PLdq));
      c.ldq[i].st = pnxt.ldq[i].st = L_EMPTY;
      c.ldq[i].epoch = pnxt.ldq[i].epoch = ep;
#else
      c.ldq[i].epoch = n.ldq[i].epoch;
#endif
    }
  }
  static_assert(STQ_SIZE == 64, "StqCamSoa assumes STQ_SIZE == 64");
  const uint64_t old_stq_live = stq_ring_mask(c.stq_head, c.stq_count);
  const uint64_t new_stq_live = stq_ring_mask(n.stq_head, n.stq_count);
#ifdef LSU_SEQ_POISON
  bool live[STQ_SIZE] = {};
  for (uint32_t k = 0; k < c.stq_count; k++) live[(c.stq_head + k) % STQ_SIZE] = true;
  for (uint32_t k = 0; k < n.stq_count; k++) live[(n.stq_head + k) % STQ_SIZE] = true;
  for (int i = 0; i < STQ_SIZE; i++) {
    if (live[i]) c.stq[i] = n.stq[i];
    else { std::memset(&c.stq[i], 0xA5, sizeof(PStq)); std::memset(&pnxt.stq[i], 0xA5, sizeof(PStq)); }
  }
  uint64_t va_only_m = 0, pa_m = 0, pa_wrap_m = 0, unk_m = 0, ssv_m = 0, trp_m = 0;
  for (uint64_t m = new_stq_live; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    const PStq &st = c.stq[i];
    const uint64_t bit = 1ULL << i;
    if (st.trp) trp_m |= bit;
    if (!st.suppress) {
      if (!st.va_v) {
        unk_m |= bit;
        if (st.ss_v) { ssv_m |= bit; stq_soa_.ssid[i] = static_cast<uint8_t>(st.ssid); }
      } else if (st.pa_v) {
        const uint32_t sw = ld_width(st.func3);
        if (st.paddr <= 0xFFFFFFFFu - sw) {
          pa_m |= bit;
          stq_soa_.pa_lo_b[i] = st.paddr ^ 0x80000000u;
          stq_soa_.pa_hi_b[i] = (st.paddr + sw) ^ 0x80000000u;
        } else {
          pa_wrap_m |= bit;
        }
      } else {
        const uint32_t sw = ld_width(st.func3);
        const uint16_t v0 = static_cast<uint16_t>(st.vaddr & 0xFFFu);
        va_only_m |= bit;
        stq_soa_.va_lo[i] = v0;
        stq_soa_.va_hi[i] = static_cast<uint16_t>(v0 + sw);
      }
    }
  }
  stq_soa_.live_mask = new_stq_live;
  stq_soa_.va_only_mask = va_only_m;
  stq_soa_.pa_mask = pa_m;
  stq_soa_.pa_wrap_mask = pa_wrap_m;
  stq_soa_.unk_mask = unk_m;
  stq_soa_.ss_v_mask = ssv_m;
  stq_soa_.trp_mask = trp_m;
#else
  // Incremental SoA update: clip masks to new_stq_live in O(1), and only refresh slots whose CAM state changed.
  uint64_t va_only_m = stq_soa_.va_only_mask & new_stq_live;
  uint64_t pa_m = stq_soa_.pa_mask & new_stq_live;
  uint64_t pa_wrap_m = stq_soa_.pa_wrap_mask & new_stq_live;
  uint64_t unk_m = stq_soa_.unk_mask & new_stq_live;
  uint64_t ssv_m = stq_soa_.ss_v_mask & new_stq_live;
  uint64_t trp_m = stq_soa_.trp_mask & new_stq_live;
  for (uint64_t m = old_stq_live | new_stq_live; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    const uint64_t bit = 1ULL << i;
    const PStq &ns = n.stq[i];
    if (new_stq_live & bit) {
      const PStq &cs = c.stq[i];
      const bool changed = !(old_stq_live & bit) || cs.id != ns.id ||
                           cs.va_v != ns.va_v || cs.pa_v != ns.pa_v ||
                           cs.suppress != ns.suppress || cs.trp != ns.trp;
      if (__builtin_expect(changed, 0)) {
        const uint64_t nbit = ~bit;
        va_only_m &= nbit; pa_m &= nbit; pa_wrap_m &= nbit;
        unk_m &= nbit; ssv_m &= nbit; trp_m &= nbit;
        if (ns.trp) trp_m |= bit;
        if (!ns.suppress) {
          if (!ns.va_v) {
            unk_m |= bit;
            if (ns.ss_v) { ssv_m |= bit; stq_soa_.ssid[i] = static_cast<uint8_t>(ns.ssid); }
          } else if (ns.pa_v) {
            const uint32_t sw = ld_width(ns.func3);
            if (ns.paddr <= 0xFFFFFFFFu - sw) {
              pa_m |= bit;
              stq_soa_.pa_lo_b[i] = ns.paddr ^ 0x80000000u;
              stq_soa_.pa_hi_b[i] = (ns.paddr + sw) ^ 0x80000000u;
            } else {
              pa_wrap_m |= bit;
            }
          } else {
            const uint32_t sw = ld_width(ns.func3);
            const uint16_t v0 = static_cast<uint16_t>(ns.vaddr & 0xFFFu);
            va_only_m |= bit;
            stq_soa_.va_lo[i] = v0;
            stq_soa_.va_hi[i] = static_cast<uint16_t>(v0 + sw);
          }
        }
      }
    }
    c.stq[i] = ns;
  }
  stq_soa_.live_mask = new_stq_live;
  stq_soa_.va_only_mask = va_only_m;
  stq_soa_.pa_mask = pa_m;
  stq_soa_.pa_wrap_mask = pa_wrap_m;
  stq_soa_.unk_mask = unk_m;
  stq_soa_.ss_v_mask = ssv_m;
  stq_soa_.trp_mask = trp_m;
#endif
  // Update 256-bit registered STQ word bloom filter from cycle-start live STQ entries + accepted STAs (vaddr[10:3])
  pnxt.stq_bloom[0] = pnxt.stq_bloom[1] = pnxt.stq_bloom[2] = pnxt.stq_bloom[3] = 0;
  for (uint32_t k = 0; k < c.stq_count; k++) {
    const PStq &st = c.stq[(c.stq_head + k) % STQ_SIZE];
    if (st.va_v && !st.suppress) {
      const uint32_t b = (uint32_t(st.vaddr) >> 3) & 0xFFu;
      pnxt.stq_bloom[b >> 6] |= 1ULL << (b & 63u);
    }
  }
  for (int k = 0; k < STA; k++) {
    if (pw.s1[k].v && !pw.s1[k].replay) {
      const uint32_t b = (uint32_t(n.stq[pw.s1[k].stq].vaddr) >> 3) & 0xFFu;
      pnxt.stq_bloom[b >> 6] |= 1ULL << (b & 63u);
    }
  }
  // Sparse copy for Micro-WCB[4], ldmeta[64], and rawq[64]; small contiguous memcpy for the remaining control/pipe regs.
  const uint64_t old_ldmeta_m = c.ldmeta_mask;
  const uint64_t old_rawq_m = c.rawq_mask;
  for (int i = 0; i < LSU_WCB_ENTRIES; i++) {
    if (c.wcb[i].st != WCB_INVALID || n.wcb[i].st != WCB_INVALID) {
      c.wcb[i] = n.wcb[i];
      if (g_vipt_dc.enabled) std::memcpy(wcb_dbg_cur_[i], wcb_dbg_nxt_[i], 64);
    }
  }
  {
    char *dp = reinterpret_cast<char *>(&c);
    const char *sp = reinterpret_cast<const char *>(&n);
    const size_t off_beg = reinterpret_cast<const char *>(&c.wcb_age_lt) - dp;
    const size_t off_end = reinterpret_cast<const char *>(&c.ldmeta) - dp;
    std::memcpy(dp + off_beg, sp + off_beg, off_end - off_beg);
  }
  uint64_t next_ldmeta_m = 0;
  for (uint64_t m = old_ldmeta_m | n.ldmeta_mask; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    if (c.ldmeta[i].v || n.ldmeta[i].v) {
      c.ldmeta[i] = n.ldmeta[i];
      if (c.ldmeta[i].v) next_ldmeta_m |= 1ULL << i;
    }
  }
  uint64_t next_rawq_m = 0;
  for (uint64_t m = old_rawq_m | n.rawq_mask; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    if (c.rawq[i].v || n.rawq[i].v) {
      c.rawq[i] = n.rawq[i];
      if (c.rawq[i].v) next_rawq_m |= 1ULL << i;
    }
  }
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
