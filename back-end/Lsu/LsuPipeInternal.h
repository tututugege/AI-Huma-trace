#pragma once
// The staged LSU's shared helpers (store-queue CAM, STLF confirmation, memory-speculation values, write-buffer helpers),
// included by the LSU's phase files (RealLsuPipe.cpp, LsuPipeOutputs.cpp, LsuPipeWriteback.cpp, LsuPipeTranslate.cpp,
// LsuPipeRequests.cpp).
#include <type_traits>
#include "env.h"
#include "BackPorts.h"
#include "Pmu.h"
#include "RealLsu.h"
#include "Csr.h"
#include "DcacheConfig.h"
#include "MemUtils.h"
#include "SimCpu.h"
#include "config.h"
#include "trace_hook.h"
#include "MsData.h"
#include "mmio_address_map.h"
#include "simd_ops.h"
#include "util.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace lp;



#define LP_PORT_CHECK(used, max, what)                                                                  \
  do {                                                                                                  \
    if ((int)(used) > (int)(max)) {                                                                     \
      std::fprintf(stderr, "[LSU_PIPE] port limit exceeded: %s used=%d max=%d\n", what, (int)(used), (int)(max)); \
      std::abort();                                                                                     \
    }                                                                                                   \
  } while (0)

namespace lsu_pipe_detail {


// Scheme A: effective Sv39 ASID for data accesses (0 in M-mode / bare satp, else satp[59:44]; matches tlb_mmu.sv)
inline uint16_t lsu_eff_asid() {
  const Csr &c = csr_state();
  const uint64_t satp = static_cast<uint64_t>(c.q().CSR_RegFile[csr_satp]);
  const uint64_t mstatus = static_cast<uint64_t>(c.q().CSR_RegFile[csr_mstatus]);
  const uint8_t priv = static_cast<uint8_t>(c.q().privilege);
  const bool mprv = ((mstatus >> 17) & 1ULL) != 0;
  const uint8_t mpp = static_cast<uint8_t>((mstatus >> 11) & 3ULL);
  const uint8_t eff_priv = (priv == 3 && mprv) ? mpp : priv;
  const bool bare = (eff_priv == 3) || ((satp >> 60) != 8ULL);
  return bare ? uint16_t(0) : static_cast<uint16_t>((satp >> 44) & 0xFFFFu);
}

inline uint32_t stq_rank(uint32_t idx, uint32_t head) { return (idx + STQ_SIZE - head) % STQ_SIZE; }
inline uint64_t stq_ring_mask(uint32_t head, uint32_t count) {
  static_assert(STQ_SIZE == 64, "stq_ring_mask assumes STQ_SIZE == 64");
  if (count == 0) return 0ULL;
  if (count >= STQ_SIZE) return ~0ULL;
  const uint64_t lo = (1ULL << count) - 1ULL;
  const uint32_t sh = head & (STQ_SIZE - 1);
  if (sh + count <= STQ_SIZE) return lo << sh;
  const uint32_t wrap = sh + count - STQ_SIZE;
  return (lo << sh) | ((1ULL << wrap) - 1ULL);
}
inline uint32_t ld_width(uint32_t func3) { return get_mem_width(func3); }
inline bool is_addr_misaligned(xlen_t va, uint32_t func3) {
  const uint32_t sz = func3 & 3u;
  return (sz == 1u && (va & 1u) != 0) ||
         (sz == 2u && (va & 3u) != 0) ||
         (sz == 3u && (va & 7u) != 0);
}

enum Rel { DISJOINT = 0, COVER = 1, PARTIAL = 2 };

// fixed-width range relation of load [lo, lo+lw) against store [so, so+sw) on `bits` address bits (12: partial / PA_BITS: full)
inline Rel range_rel(uint64_t lo, uint32_t lw, uint64_t so, uint32_t sw, int bits) {
  const uint64_t m = bits >= 64 ? ~0ull : ((1ull << bits) - 1ull);
  const uint64_t l0 = lo & m, l1 = (lo & m) + lw, s0 = so & m, s1 = (so & m) + sw;
  if (s0 <= l0 && s1 >= l1) return COVER;
  if (l1 <= s0 || l0 >= s1) return DISJOINT;
  return PARTIAL;
}

inline uint32_t replay_wait(ReplayType r) {
  return r == ReplayType::MSHR_HIT || r == ReplayType::MSHR_FULL ? LSU_REPLAY_WAIT_CYCLES : 0;
}

// 64-bit AMO read-modify-write ALU (matches RTL lp_amo.sv 1:1).
inline uint64_t amo_alu(uint32_t op, bool is_w, uint64_t old_val, uint64_t rs2) {
  const bool lt_s = is_w ? (static_cast<int32_t>(old_val) < static_cast<int32_t>(rs2))
                         : (static_cast<int64_t>(old_val) < static_cast<int64_t>(rs2));
  const bool lt_u = is_w ? (static_cast<uint32_t>(old_val) < static_cast<uint32_t>(rs2))
                         : (old_val < rs2);
  switch (op) {
  case AmoOp::ADD:  return old_val + rs2;
  case AmoOp::XOR:  return old_val ^ rs2;
  case AmoOp::AND:  return old_val & rs2;
  case AmoOp::OR:   return old_val | rs2;
  case AmoOp::MIN:  return lt_s ? old_val : rs2;
  case AmoOp::MAX:  return lt_s ? rs2 : old_val;
  case AmoOp::MINU: return lt_u ? old_val : rs2;
  case AmoOp::MAXU: return lt_u ? rs2 : old_val;
  default:          return rs2;  // SWAP and unlisted encodings
  }
}

// Store Sets + L2 STQ CAM (EXP-077): youngest older store that may conflict.
// Unknown-address stores are passed when spec_ok unless both load and store belong to the same Store Set (ss_v && ssid match).
struct CamRes {
  bool v = false;
  uint8_t idx = 0;
  bool unk = false;  // memory speculation: an older store younger than the candidate had no address (the load passes it)
  bool mdp_blk = false;  // candidate is an unknown-address store blocked by Store Set (tracks confidence feedback)
  uint8_t lo_tag = 0;    // 7-bit STQ tag lower bound for post-DTLB violation check (excludes candidate & older)
  stq_mask_t skip = 0; // LSU_MS_DATA: the unknown-address stores that were passed (bit = STQ index)
  bool syn_nopa = false; // A1-v2: older 4K-offset diff-va_h6 store had !pa_v -> C3 must replay
  uint32_t syn_ppnh5_mask = 0; // A1-v2: 32-bit PPN-hash5 mask of older 4K-offset diff-va_h6 stores
};
// `ov`: STQ entries whose STA arrives in this very cycle (AGU output): their vaddr/size bypass into the CAM (a 4x4
// comparator set against the STA ports in hardware), so a load issued together with an older STA is not stalled.
inline CamRes stq_cam(const LsuPipeState &s, const darr<PStq, STQ_SIZE> &stq, stq_mask_t ov, const PLdq &l, bool full, bool spec_ok = false) {
  CamRes r;
  int unk_rank = -1;
  const uint32_t head = s.stq_head;
  const uint32_t h = (s.stq_head_flag ? STQ_SIZE : 0) + head;
  uint32_t older = 0;
  {  // distance(head tag, snapshot tag) on the 2N tag ring, clipped to the allocated count
    const uint32_t b = (l.snap_flag ? STQ_SIZE : 0) + l.snap_idx;
    older = (b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE);
    older = std::min<uint32_t>(older, s.stq_count);
  }
  const uint32_t lw = ld_width(l.uop().func3);
  int best = -1;
  bool best_unk = false;
  for (uint32_t j = 0; j < STQ_SIZE; j++) {  // 64 parallel comparators in hardware
    const uint32_t rank = stq_rank(j, head);
    if (rank >= older) continue;
    const PStq &st = stq.q(j);
    if (st.suppress) continue;
    const PStq &sv = (ov >> j & 1) ? stq.d(j) : st;  // address view with the STA bypass
    bool c;
    bool is_unk = false;
    if (!sv.va_v) {
      is_unk = true;
      const bool ss_blk = l.ss_v && st.ss_v && l.ssid == st.ssid;
      if (spec_ok && !ss_blk) {  // pass the unknown-address store (checked post-DTLB when its PA arrives)
        unk_rank = std::max(unk_rank, (int)rank);
        r.skip |= (stq_mask_t)1 << j;
        continue;
      }
      c = true;
    } else if (full && st.pa_v) {
      c = range_rel(l.paddr, lw, st.paddr, ld_width(st.func3), PA_BITS) != DISJOINT;
    } else {
      c = range_rel(l.vaddr, lw, sv.vaddr, ld_width(sv.func3), 12) != DISJOINT;
    }
    if (c && (int)rank > best) {
      best = rank;
      best_unk = is_unk;
      r.v = true;
      r.idx = j;
    }
  }
  r.unk = unk_rank > best;
  r.mdp_blk = r.v && best_unk && spec_ok;
  r.lo_tag = static_cast<uint8_t>(r.v ? ((h + uint32_t(best) + 1u) % (2u * STQ_SIZE)) : h);
  return r;
}

// Update one slot's unclipped SoA shadow masks/arrays from its committed next PStq entry.
// Shared by RealLsu::seq() and tests/stq_cam_equiv_test.cpp so equivalence tests cover production SoA maintenance.
inline void stq_soa_update_slot(StqCamSoa &soa, size_t i, const PStq &ns) {
  const uint64_t bit = 1ULL << i;
  const uint64_t nbit = ~bit;
  soa.raw_va_only &= nbit;
  soa.raw_pa &= nbit;
  soa.raw_pa_wrap &= nbit;
  soa.raw_unk &= nbit;
  soa.raw_ss_v &= nbit;
  soa.raw_trp &= nbit;
  soa.raw_all_va &= nbit;
  if (ns.trp) soa.raw_trp |= bit;
  if (!ns.suppress) {
    if (!ns.va_v) {
      soa.raw_unk |= bit;
      if (ns.ss_v) {
        soa.raw_ss_v |= bit;
        soa.ssid[i] = static_cast<uint8_t>(ns.ssid);
      }
    } else {
      soa.raw_all_va |= bit;
      soa.va_bidx[i] = static_cast<uint8_t>((uint32_t(ns.vaddr) >> 3) & 0xFFu);
      const uint32_t svpn = static_cast<uint32_t>((uint64_t(ns.vaddr) >> 12) & ((1ULL << PPN_BITS) - 1ULL));
      soa.va_h6[i] = static_cast<uint8_t>((svpn ^ (svpn >> 6) ^ (svpn >> 12) ^ (svpn >> 18)) & 0x3Fu);
      const uint32_t sw = ld_width(ns.func3);
      const uint16_t off12 = static_cast<uint16_t>((ns.pa_v ? uint64_t(ns.paddr) : uint64_t(ns.vaddr)) & 0xFFFu);
      soa.all_va_lo[i] = off12;
      soa.all_va_hi[i] = static_cast<uint16_t>(off12 + sw);
      if (ns.pa_v) {
        const uint64_t sp = static_cast<uint64_t>(ns.paddr) & ((1ULL << PA_BITS) - 1ULL);
        const uint32_t sppn = static_cast<uint32_t>((sp >> 12) & ((1ULL << PPN_BITS) - 1ULL));
        soa.ppn24[i] = sppn;
        soa.ppn_h5[i] = static_cast<uint8_t>((sppn ^ (sppn >> 5) ^ (sppn >> 10) ^ (sppn >> 15) ^ (sppn >> 20)) & 0x1Fu);
        const uint32_t lo32 = static_cast<uint32_t>(sp);
        if (lo32 <= 0xFFFFFFFFu - sw) {
          soa.raw_pa |= bit;
          soa.pa_hi[i] = static_cast<uint32_t>(sp >> 32);
          soa.pa_lo_b[i] = lo32 ^ 0x80000000u;
          soa.pa_hi_b[i] = (lo32 + sw) ^ 0x80000000u;
        } else {
          soa.raw_pa_wrap |= bit;
        }
      } else {
        const uint16_t v0 = static_cast<uint16_t>(ns.vaddr & 0xFFFu);
        soa.raw_va_only |= bit;
        soa.va_lo[i] = v0;
        soa.va_hi[i] = static_cast<uint16_t>(v0 + sw);
        soa.ppn24[i] = 0u;
        soa.ppn_h5[i] = 0u;
      }
    }
  }
}

inline void stq_soa_refresh_masks(StqCamSoa &soa, uint64_t new_stq_live) {
  soa.live_mask = new_stq_live;
  soa.va_only_mask = soa.raw_va_only & new_stq_live;
  soa.pa_mask = soa.raw_pa & new_stq_live;
  soa.pa_wrap_mask = soa.raw_pa_wrap & new_stq_live;
  soa.unk_mask = soa.raw_unk & new_stq_live;
  soa.ss_v_mask = soa.raw_ss_v & new_stq_live;
  soa.trp_mask = soa.raw_trp & new_stq_live;
  soa.all_va_mask = soa.raw_all_va & new_stq_live;
}

// S3 Partial-Address CAM & Hashed RAWQ helpers (100% bit-exact with RTL lp_pkg.sv / lp_cam.sv / lp_rawq.sv)
//   S3a: Stage 1 compares VA[11:3] (9b) + 6b XOR-folded PPN (15b total) + byte mask; Stage 2 verifies full 24b PPN in L2b.
//   S3b: lp_rawq compresses PA[35:3] (33b) to 18b = PA[11:3] (9b) + 9b rotated XOR-folded PPN + 8b byte mask.
constexpr int S3A_PPN_HBITS = 6;
constexpr int S3B_PPN_HBITS = 9;

inline uint32_t s3a_ppn_h6(uint32_t ppn) {
  return (ppn ^ (ppn >> 6) ^ (ppn >> 12) ^ (ppn >> 18)) & 0x3Fu;
}

inline uint32_t s3a_ppn_h5(uint32_t ppn) {
  return (ppn ^ (ppn >> 5) ^ (ppn >> 10) ^ (ppn >> 15) ^ (ppn >> 20)) & 0x1Fu;
}

inline uint32_t s3b_ppn_h9_rot(uint32_t ppn) {
  const uint32_t c0 = ppn & 0x1FFu;
  const uint32_t c1_raw = (ppn >> 9) & 0x1FFu;
  const uint32_t c1 = ((c1_raw << 3) | (c1_raw >> 6)) & 0x1FFu;
  const uint32_t c2_raw = (ppn >> 18) & 0x3Fu;
  const uint32_t c2 = ((c2_raw << 6) | (c2_raw >> 3)) & 0x1FFu;
  return (c0 ^ c1 ^ c2) & 0x1FFu;
}

inline uint32_t s3b_rawq_hash18(uint64_t paddr) {
  const uint64_t pa = paddr & ((1ULL << PA_BITS) - 1ULL);
  const uint32_t off9 = static_cast<uint32_t>((pa >> 3) & 0x1FFu);
  const uint32_t ppn = static_cast<uint32_t>((pa >> 12) & ((1ULL << PPN_BITS) - 1ULL));
  return (s3b_ppn_h9_rot(ppn) << 9) | off9;
}

inline uint8_t s3_byte_mask8(uint32_t off3, uint32_t func3) {
  uint8_t wm = 0xFFu;
  switch (func3 & 3u) {
    case 0u: wm = 0x01u; break;
    case 1u: wm = 0x03u; break;
    case 2u: wm = 0x0Fu; break;
    default: wm = 0xFFu; break;
  }
  return static_cast<uint8_t>(wm << (off3 & 7u));
}

inline uint16_t s3_byte_mask15(uint32_t off3, uint32_t func3) {
  uint16_t wm = 0xFFu;
  switch (func3 & 3u) {
    case 0u: wm = 0x01u; break;
    case 1u: wm = 0x03u; break;
    case 2u: wm = 0x0Fu; break;
    default: wm = 0xFFu; break;
  }
  return static_cast<uint16_t>(wm << (off3 & 7u));
}

// Branchless AVX2/NEON SoA STQ CAM (exact equivalent of stq_cam(pcur, pq.stq, 0, l, true, spec_ok)).
inline CamRes stq_cam_simd(const LsuPipeState &s, const darr<PStq, STQ_SIZE> &stq, const StqCamSoa &soa, const PLdq &l, bool spec_ok) {
  CamRes r;
  const uint32_t head = s.stq_head;
  const uint32_t h = (s.stq_head_flag ? STQ_SIZE : 0) + head;
  const uint32_t b = (l.snap_flag ? STQ_SIZE : 0) + l.snap_idx;
  const uint32_t older = std::min<uint32_t>((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE), s.stq_count);
  if (older == 0) {
    r.lo_tag = static_cast<uint8_t>(h);
    return r;
  }
  const uint64_t older_m = stq_ring_mask(head, older);
  const uint32_t lw = ld_width(l.uop().func3);
  uint64_t conflict_pa = 0ULL;
  if (const uint64_t pa_m = older_m & soa.pa_mask) {
    const uint64_t lp = static_cast<uint64_t>(l.paddr) & ((1ULL << PA_BITS) - 1ULL);
    const uint32_t l_lo32 = static_cast<uint32_t>(lp);
    if (l_lo32 <= 0xFFFFFFFFu - lw) {
      const uint32_t l_hi32 = static_cast<uint32_t>(lp >> 32);
      const uint32_t l0_b = l_lo32 ^ 0x80000000u;
      const uint32_t l1_b = (l_lo32 + lw) ^ 0x80000000u;
      for (int c = 0; c < 8; ++c) {
        const uint32_t cm = static_cast<uint32_t>(pa_m >> (c * 8)) & 0xFFu;
        if (!cm) continue;
        const uint32_t hm = simd::eq_u32_8(soa.pa_hi + c * 8, l_hi32) &
                            simd::range_overlap_u32b_8(soa.pa_lo_b + c * 8, soa.pa_hi_b + c * 8, l0_b, l1_b) & cm;
        conflict_pa |= static_cast<uint64_t>(hm) << (c * 8);
      }
    } else {
      for (uint64_t m = pa_m; m; m &= m - 1) {
        const int j = __builtin_ctzll(m);
        if (range_rel(l.paddr, lw, stq.q(j).paddr, ld_width(stq.q(j).func3), PA_BITS) != DISJOINT)
          conflict_pa |= 1ULL << j;
      }
    }
  }
  if (uint64_t wm = older_m & soa.pa_wrap_mask) {
    for (; wm; wm &= wm - 1) {
      const int j = __builtin_ctzll(wm);
      if (range_rel(l.paddr, lw, stq.q(j).paddr, ld_width(stq.q(j).func3), PA_BITS) != DISJOINT)
        conflict_pa |= 1ULL << j;
    }
  }
  uint64_t conflict_va = 0ULL;
  if (const uint64_t va_m = older_m & soa.va_only_mask) {
    const uint16_t lv0 = static_cast<uint16_t>(l.vaddr & 0xFFFu);
    const uint16_t lv1 = static_cast<uint16_t>(lv0 + lw);
    for (int c = 0; c < 4; ++c) {
      const uint32_t cm = static_cast<uint32_t>(va_m >> (c * 16)) & 0xFFFFu;
      if (!cm) continue;
      const uint32_t hm = simd::range_overlap_i16_16(soa.va_lo + c * 16, soa.va_hi + c * 16, lv0, lv1) & cm;
      conflict_va |= static_cast<uint64_t>(hm) << (c * 16);
    }
  }
  uint64_t conflict_unk = 0ULL;
  if (const uint64_t unk_m = older_m & soa.unk_mask) {
    if (!spec_ok) {
      conflict_unk = unk_m;
    } else {
      uint64_t ss_blk = 0ULL;
      if (const uint64_t ss_m = l.ss_v ? (unk_m & soa.ss_v_mask) : 0ULL) {
        const uint8_t lssid = static_cast<uint8_t>(l.ssid);
        if (ss_m & 0xFFFFFFFFULL)
          ss_blk |= static_cast<uint64_t>(simd::eq_u8_32(soa.ssid, lssid)) & (ss_m & 0xFFFFFFFFULL);
        if (ss_m >> 32)
          ss_blk |= (static_cast<uint64_t>(simd::eq_u8_32(soa.ssid + 32, lssid)) << 32) & ss_m;
      }
      r.skip = unk_m & ~ss_blk;
      conflict_unk = ss_blk;
    }
  }
  const uint64_t conflict_m = conflict_pa | conflict_va | conflict_unk;
  int best = -1;
  bool best_unk = false;
  if (conflict_m) {
    const uint64_t rc = simd::rotr64(conflict_m, head);
    best = 63 - __builtin_clzll(rc);
    r.v = true;
    r.idx = static_cast<uint8_t>((head + static_cast<uint32_t>(best)) & (STQ_SIZE - 1));
    best_unk = ((conflict_unk >> r.idx) & 1ULL) != 0;
  }
  int unk_rank = -1;
  if (r.skip) {
    const uint64_t rs = simd::rotr64(static_cast<uint64_t>(r.skip), head);
    unk_rank = 63 - __builtin_clzll(rs);
  }
  r.unk = unk_rank > best;
  r.mdp_blk = r.v && best_unk && spec_ok;
  r.lo_tag = static_cast<uint8_t>(r.v ? ((h + uint32_t(best) + 1u) % (2u * STQ_SIZE)) : h);
  return r;
}

// S3a Two-Level Partial-Address STQ CAM (bit-exact with RTL lp_cam.sv):
//   Stage 1 (L2a): 64 parallel comparators over VA[11:3] (9b) + byte-mask overlap (+ 6b XOR-folded PPN when
//                  ld_pa_v==1 and store has pa_v==1; ZERO DTLB dependency on pass 1!).
//   Stage 2 (L2b): single-candidate 24-bit PPN full-PA verification in stlf_confirm (parks in RC_HOLD on Stage-1 collision).
inline CamRes stq_cam_s3(const LsuPipeState &s, const darr<PStq, STQ_SIZE> &stq, const StqCamSoa &soa,
                         const PLdq &l, bool spec_ok, PerfCount::LsuS3Stats *stats, bool ld_pa_v = true) {
  const uint32_t head = s.stq_head;
  const uint32_t h = (s.stq_head_flag ? STQ_SIZE : 0) + head;
  const uint32_t b = (l.snap_flag ? STQ_SIZE : 0) + l.snap_idx;
  const uint32_t older = std::min<uint32_t>((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE), s.stq_count);
  if (stats) stats->cam_lookups++;
  if (older == 0) {
    CamRes r;
    r.lo_tag = static_cast<uint8_t>(h);
    return r;
  }
  const uint64_t older_m = stq_ring_mask(head, older);
  const uint32_t lw = ld_width(l.uop().func3);
  const uint64_t lp = ld_pa_v ? (static_cast<uint64_t>(l.paddr) & ((1ULL << PA_BITS) - 1ULL))
                              : (static_cast<uint64_t>(l.vaddr) & 0xFFFULL);
  const uint32_t l_ppn = ld_pa_v ? static_cast<uint32_t>((lp >> 12) & ((1ULL << PPN_BITS) - 1ULL)) : 0u;
  const uint32_t l_h6 = s3a_ppn_h6(l_ppn);
  const uint32_t l_off9 = static_cast<uint32_t>((lp >> 3) & 0x1FFu);
  const uint8_t l_bm8 = s3_byte_mask8(static_cast<uint32_t>(lp & 7u), l.uop().func3);

  // Stage 1: 64-entry VA[11:3] + byte-mask overlap:
  //   - When ld_pa_v==1: 6b XOR-folded PPN filter on same-8B pa_v=1 stores (exact S3a).
  //   - When ld_pa_v==0 (A1-v2 Lever 1): 6b XOR-folded VA[35:12] filter + 32b PPN-hash5 synonym guard (verified in C3!).
  uint64_t stage1_va = 0ULL;
  bool syn_nopa = false;
  uint32_t syn_ppnh5_mask = 0u;
  if (const uint64_t va_m = older_m & soa.all_va_mask) {
    const uint16_t lv0 = static_cast<uint16_t>(lp & 0xFFFu);
    const uint16_t lv1 = static_cast<uint16_t>(lv0 + lw);
    for (int c = 0; c < 4; ++c) {
      const uint32_t cm = static_cast<uint32_t>(va_m >> (c * 16)) & 0xFFFFu;
      if (!cm) continue;
      const uint32_t hm = simd::range_overlap_i16_16(soa.all_va_lo + c * 16, soa.all_va_hi + c * 16, lv0, lv1) & cm;
      stage1_va |= static_cast<uint64_t>(hm) << (c * 16);
    }
    if (ld_pa_v) {
      for (uint64_t pm = stage1_va & (soa.pa_mask | soa.pa_wrap_mask); pm; pm &= pm - 1) {
        const int j = __builtin_ctzll(pm);
        const PStq &cs = stq.q(j);
        const uint32_t s_off9 = static_cast<uint32_t>((uint64_t(cs.paddr) >> 3) & 0x1FFu);
        const uint16_t s_bm15 = s3_byte_mask15(static_cast<uint32_t>(uint64_t(cs.paddr) & 7u), cs.func3);
        const bool eq0_c0 = (s_off9 == l_off9) && ((l_bm8 & (s_bm15 & 0xFFu)) != 0);
        const bool ls1_cm = (l_off9 != 0) && (s_off9 == ((l_off9 - 1u) & 0x1FFu)) &&
                            (((l_bm8 & 0x7Fu) & ((s_bm15 >> 8) & 0x7Fu)) != 0);
        const bool keep = (eq0_c0 && (s3a_ppn_h6(soa.ppn24[j]) == l_h6)) || ls1_cm;
        if (!keep) stage1_va &= ~(1ULL << j);
      }
    } else if (stage1_va != 0ULL) {
      const uint32_t l_vah6 = s3a_ppn_h6(static_cast<uint32_t>((uint64_t(l.vaddr) >> 12) & ((1ULL << PPN_BITS) - 1ULL)));
      for (uint64_t pm = stage1_va; pm; pm &= pm - 1) {
        const int j = __builtin_ctzll(pm);
        const PStq &cs = stq.q(j);
        const uint32_t s_off9 = static_cast<uint32_t>((uint64_t(cs.vaddr) >> 3) & 0x1FFu);
        const uint16_t s_bm15 = s3_byte_mask15(static_cast<uint32_t>(uint64_t(cs.vaddr) & 7u), cs.func3);
        const bool eq0_c0 = (s_off9 == l_off9) && ((l_bm8 & (s_bm15 & 0xFFu)) != 0);
        const bool ls1_cm = (l_off9 != 0) && (s_off9 == ((l_off9 - 1u) & 0x1FFu)) &&
                            (((l_bm8 & 0x7Fu) & ((s_bm15 >> 8) & 0x7Fu)) != 0);
        const bool keep = (eq0_c0 && (soa.va_h6[j] == l_vah6)) || ls1_cm;
        if (!keep) {
          stage1_va &= ~(1ULL << j);
          if (!cs.pa_v) syn_nopa = true;
          else syn_ppnh5_mask |= (1u << soa.ppn_h5[j]);
        }
      }
    }
  }

  // Unknown-address stores & Store Set selective blocking (exact W7-B factoring: spec_ok=1 tree + root merge)
  const uint64_t unk_m = older_m & soa.unk_mask;
  uint64_t ss_blk = 0ULL;
  if (const uint64_t ss_m = (l.ss_v && unk_m) ? (unk_m & soa.ss_v_mask) : 0ULL) {
    const uint8_t lssid = static_cast<uint8_t>(l.ssid);
    if (ss_m & 0xFFFFFFFFULL)
      ss_blk |= static_cast<uint64_t>(simd::eq_u8_32(soa.ssid, lssid)) & (ss_m & 0xFFFFFFFFULL);
    if (ss_m >> 32)
      ss_blk |= (static_cast<uint64_t>(simd::eq_u8_32(soa.ssid + 32, lssid)) << 32) & ss_m;
  }
  const uint64_t skip_m = unk_m & ~ss_blk;
  const uint64_t hit1_m = stage1_va | ss_blk;

  const bool root1_h = (hit1_m != 0ULL);
  int best1 = -1;
  uint8_t cand1 = 0;
  bool root1_m = false;
  if (root1_h) {
    const uint64_t rc = simd::rotr64(hit1_m, head);
    best1 = 63 - __builtin_clzll(rc);
    cand1 = static_cast<uint8_t>((head + static_cast<uint32_t>(best1)) & (STQ_SIZE - 1));
    root1_m = ((ss_blk >> cand1) & 1ULL) != 0ULL;
  }
  int unk_rank = -1;
  uint8_t unk_idx = 0;
  if (skip_m) {
    const uint64_t rs = simd::rotr64(skip_m, head);
    unk_rank = 63 - __builtin_clzll(rs);
    unk_idx = static_cast<uint8_t>((head + static_cast<uint32_t>(unk_rank)) & (STQ_SIZE - 1));
  }
  const bool root1_u = (unk_rank > best1);
  const bool use_unk = !spec_ok && root1_u;

  CamRes r;
  r.skip = spec_ok ? skip_m : 0ULL;
  r.v = root1_h || use_unk;
  r.idx = use_unk ? unk_idx : cand1;
  r.unk = spec_ok && root1_u;
  r.mdp_blk = spec_ok && root1_h && root1_m;
  r.syn_nopa = syn_nopa;
  r.syn_ppnh5_mask = syn_ppnh5_mask;
  const int final_rank = use_unk ? unk_rank : best1;
  r.lo_tag = static_cast<uint8_t>(r.v ? ((h + uint32_t(final_rank) + 1u) % (2u * STQ_SIZE)) : h);

#ifdef S3_STATS_PRINT
  if (stats) {
    const CamRes base_r = stq_cam_simd(s, stq, soa, l, spec_ok);
    if (base_r.v) stats->cam_true_hits++;
    if (root1_h) {
      stats->cam_s1_hits++;
      if (!root1_m) {
        const PStq &cs = stq.q(cand1);
        if (cs.va_v && cs.pa_v && range_rel(l.paddr, lw, cs.paddr, ld_width(cs.func3), PA_BITS) == DISJOINT) {
          stats->cam_false_alias++;
          if ((hit1_m & (hit1_m - 1ULL)) == 0ULL) stats->cam_false_single++;
          else {
            stats->cam_false_multi++;
            if (base_r.v) stats->cam_false_hidden_true++;
          }
        }
      }
    }
    if (__builtin_expect(base_r.v && !r.v, 0)) {
      std::fprintf(stderr, "FATAL: S3a false negative!\n");
      std::abort();
    }
  }
#endif
  return r;
}

// STLF confirm of load `e` against its blocking store `s` (registered / this-cycle values, full physical address)
enum Conf { CF_NOADDR, CF_REPLAY, CF_HOLD, CF_DATA, CF_FWD };
inline Conf stlf_confirm(const PLdq &e, const PStq &s, bool alive) {
  if (!alive || s.suppress) return CF_REPLAY;
  if (!s.va_v) return CF_NOADDR;
  if (!s.pa_v) {  // address known but not translated yet: the page offset can still prove independence
    if (range_rel(e.vaddr, ld_width(e.uop().func3), s.vaddr, ld_width(s.func3), 12) == DISJOINT) return CF_REPLAY;
    return CF_NOADDR;
  }
  const Rel r = range_rel(e.paddr, ld_width(e.uop().func3), s.paddr, ld_width(s.func3), PA_BITS);
  if (r == DISJOINT) return CF_REPLAY;
  if (r == PARTIAL) return CF_HOLD;
  if (!s.data_v) return CF_DATA;
  if (s.lrsc && !s.sc_pass) return CF_HOLD;
  return CF_FWD;
}

// An AMO forwards the updated memory value. The trace STD uop carries rs2,
// while the bridge records the aligned word after the read-modify-write.
inline void ms_capture_forward(MsLdq &ml, const PLdq &l, const PStq &s, const MsStq &m) {
  const uint32_t off = (l.paddr - s.paddr) & (XLEN / 8 - 1);
  const xlen_t data = m.v && m.amo ? xlen_t(m.new_) >> (8 * m.off) : xlen_t(s.data);
  ml.cam_val = msd::load_extend(data >> (8 * off), l.uop().func3);
  ml.cam_ok = true;
  ml.forwarded = true;
}

// LSU_MS_DATA: the value a load returns when the stores in `l.skip` are not visible (apply_skip) or when everything older is visible.
// Memory image = the word before the oldest STQ store that writes it (the cache content), or the core RAM when no STQ store writes it, with the
// visible older STQ stores applied in age order (the youngest wins, as STLF does).  Returns false when it cannot say (MMIO, no trace info).
inline bool ms_load_value(const LsuPipeState &S, const PStq *stq_arr, const MsStq *ms, const PLdq &l, const MsLdq &ml, bool apply_skip, xlen_t &val) {
  constexpr uint64_t XB = XLEN / 8;   // the unit of the model: one word (rv32) / one aligned dword (rv64)
  if (!l.pa_v || !is_ram_addr(l.paddr & ~(XB - 1), XB)) return false;
  const uint64_t W = l.paddr & ~(XB - 1);
  const uint32_t off = static_cast<uint32_t>(l.paddr & (XB - 1));
  // Match RTL extract_data (lsu_pkg.sv): unaligned loads shift the single aligned dword right by 8*off without crossing.
  const uint32_t head = S.stq_head;
  uint32_t older;
  {
    const uint32_t h = (S.stq_head_flag ? STQ_SIZE : 0) + head;
    const uint32_t b = (l.snap_flag ? STQ_SIZE : 0) + l.snap_idx;
    older = std::min<uint32_t>((b + 2 * STQ_SIZE - h) % (2 * STQ_SIZE), S.stq_count);
  }
  xlen_t word = 0;
  bool have = false;
  uint32_t base_rank = 0;
  for (uint32_t rank = 0; rank < S.stq_count && !have; rank++) {
    const uint32_t j = (head + rank) % STQ_SIZE;
    const PStq &t = stq_arr[j];
    const MsStq &m = ms[j];
    if (!m.v || m.w != W || t.done || t.suppress) continue;
    word = (xlen_t)m.old_;
    have = true;
    base_rank = rank;
  }
  if (!have) {
    word = tbhook::mem_read(W);
    word |= xlen_t(tbhook::mem_read(W + 4)) << 32;
  }
  for (uint32_t rank = 0; rank < older; rank++) {
    const uint32_t j = (head + rank) % STQ_SIZE;
    const PStq &t = stq_arr[j];
    const MsStq &m = ms[j];
    if (t.suppress) continue;
    const bool stale_st = m.atnt && t.pa_v && !t.pf && !t.mmio && ((t.paddr & ~(XB - 1)) == W);
    if (!stale_st && (!m.v || m.w != W || m.atnt)) continue;
    if (t.done && !(have && rank > base_rank)) continue;   // a done store younger than the base store is in the cache but not in its m_old snapshot
    if (apply_skip && (ml.skip >> j & 1)) continue;
    if (!stale_st && m.amo) {
      word = (xlen_t)m.new_;
    } else {
      const xlen_t data = t.data_v ? (xlen_t)t.data : (m.v ? (xlen_t)m.rs2 : 0);
      const uint32_t soff = stale_st ? (t.paddr & (XB - 1)) : m.off;
      const uint32_t ssz  = stale_st ? ld_width(t.func3) : m.sz;
      for (uint32_t k = soff; k < soff + ssz && k < XB; k++) word = (word & ~((xlen_t)0xff << (8 * k))) | (((data >> (8 * (k - soff))) & 0xff) << (8 * k));
    }
  }
  val = msd::load_extend(word >> (8 * off), l.uop().func3);
  return true;
}

}  // namespace lsu_pipe_detail
using namespace lsu_pipe_detail;

// ---- EXP-024 write buffer helpers ----
// ---------------------------------------------------------------------------------------------------------------
// cycle start
// ---------------------------------------------------------------------------------------------------------------
// Critical-path cuts (docs/LSU_PIPE.md sections 6 and 7; they were the bit masks LSU_PIPE_CUT = 127 and LSU_PIPE_L2 = 115, the
// variants were deleted 2026-11-15). The letters mark the places in the code.
//   B: wake-up confirm uses the registered STQ window minus ev_ret (no same-cycle count chain)
//   R: STQ retire reads registered state only (ccount / done of the cycle start)
//   D: replay registers pick only from RDY bits that were registered at the cycle start
//   F: write-back of waiting loads (WBP) picks only from WBP bits registered at the cycle start; FM: the load whose MMIO response
//      arrives in this cycle may still be picked in this cycle
//   G: a store woken by an MSHR-full fill can be drained from the next cycle on
//   H: the store drain only sees stores that were already committed at the cycle start
//   a: L3 register: the direct completion decided at L2 is written back one cycle later (LDQ state L_WB3); a2: the consumers are woken
//      from the L3 register in the cycle of the write-back request
//   S: at most one SC completion per cycle
//   M: an MMIO load that becomes MMW at L2 in this cycle is issued to the bus one cycle later
//   (L2) F: a load that gets MSHR_FULL in this very cycle is not woken by this cycle's MSHR fill
constexpr int lp_rp_ports = CFG_LSU_PIPE_RP;  // replay registers

// ---- Post-commit 4x64B VIPT-safe Micro-WCB helpers (Opt-4B: hardware-isomorphic to lp_wcb.sv) ----
enum WcbHit : uint8_t { WCB_MISS = 0, WCB_PARTIAL = 1, WCB_COVER = 2 };

inline bool wcb_any_valid(const darr<PWcbE, LSU_WCB_ENTRIES> &wcb) {
  for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
    if (wcb.q(k).st != WCB_INVALID) return true;
  }
  return false;
}

inline uint64_t wcb_byte_mask(uint64_t paddr, uint32_t width) {
  const uint32_t off = static_cast<uint32_t>(paddr & 63u);
  uint64_t m = 0;
  for (uint32_t b = 0; b < width && (off + b) < 64u; b++) {
    m |= (1ULL << (off + b));
  }
  return m;
}

inline uint8_t wcb_word_mask(uint64_t bmask) {
  uint8_t wm = 0;
  for (int w = 0; w < 8; w++) {
    if (((bmask >> (8 * w)) & 0xFFULL) != 0) wm |= static_cast<uint8_t>(1u << w);
  }
  return wm;
}

// Strict NO_DUP_LINE lookup: at most one entry holds a given 64B PA line.
inline WcbHit wcb_lookup(const darr<PWcbE, LSU_WCB_ENTRIES> &wcb, uint64_t paddr, uint32_t width, int &hit_slot) {
  hit_slot = -1;
  const uint32_t line = static_cast<uint32_t>(paddr >> 6);
  const uint32_t off = static_cast<uint32_t>(paddr & 63u);
  const uint64_t ld_mask = wcb_byte_mask(paddr, width);
  if (off + width > 64u) {
    const uint64_t ld_mask_hi = (1ULL << (off + width - 64u)) - 1ULL;
    for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
      const PWcbE &e = wcb.q(k);
      if (e.st == WCB_INVALID) continue;
      if (e.line == line && (e.byte_mask & ld_mask) != 0) return WCB_PARTIAL;
      if (e.line == line + 1 && (e.byte_mask & ld_mask_hi) != 0) return WCB_PARTIAL;
    }
    return WCB_MISS;
  }
  for (int k = 0; k < LSU_WCB_ENTRIES; k++) {
    const PWcbE &e = wcb.q(k);
    if (e.st != WCB_INVALID && e.line == line) {
      const uint64_t ov = e.byte_mask & ld_mask;
      if (ov == 0) return WCB_MISS;
      hit_slot = k;
      return (ov == ld_mask) ? WCB_COVER : WCB_PARTIAL;
    }
  }
  return WCB_MISS;
}
