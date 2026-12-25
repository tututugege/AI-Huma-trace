// Side-by-side randomized equivalence + fault-injection test for LSU STQ CAM:
//   Scalar reference: lsu_pipe_detail::stq_cam(s, stq, 0, l, true, spec_ok)
//   SIMD SoA DUT:     lsu_pipe_detail::stq_soa_update_slot + stq_soa_refresh_masks + stq_cam_simd
//
// Exercises full queue wrap-around (head/flag/count/snap_idx/snap_flag), 32-bit PA boundaries
// (including 0x0, 0x7FFFFFFF/0x80000000 signed/unsigned boundary, 0xFFFFFFFF wrap-around),
// 12-bit VA page-offset boundaries, 1/2/4/8B widths, unknown-address stores, Store Set SSID
// matching, suppress, and spec_ok=false/true across 200,000 random states + incremental dirty updates.
//
// Usage:
//   stq_cam_equiv_test                 # 200k randomized equivalence trials (must PASS rc=0)
//   stq_cam_equiv_test --fi=v|idx|unk|mdp|lotag|skip  # inject 1 deliberate bug (must FAIL rc!=0)
#include "LsuPipeInternal.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

// Satisfy extern declarations when linked standalone.
long long sim_time = 0;
UopS uop_pool[UOP_POOL_SIZE]{};

static int g_fi = 0;  // 0=none, 1=v, 2=idx, 3=unk, 4=mdp_blk, 5=lo_tag, 6=skip

static uint32_t rand_func3(std::mt19937_64 &rng) {
  // func3 low 2 bits encode width: 0->1B, 1->2B, 2->4B, 3->8B
  static constexpr uint32_t kF3[4] = {0u, 1u, 2u, 3u};
  return kF3[rng() & 3u];
}

static uint64_t rand_paddr(std::mt19937_64 &rng, uint64_t hotspot_base) {
  static constexpr uint64_t kPaMask = (1ULL << PA_BITS) - 1ULL;
  static constexpr uint64_t kEdge[] = {
      0x000000000ULL, 0x000000001ULL, 0x000000FFFULL, 0x07FFFFFF8ULL,
      0x07FFFFFFFULL, 0x080000000ULL, 0x0FFFFFFF8ULL, 0x0FFFFFFFCULL,
      0x0FFFFFFFFULL, 0x100000000ULL, 0x100000004ULL, 0x180000000ULL,
      0x180001000ULL, 0xFFFFFFFF8ULL, 0xFFFFFFFFCULL, 0xFFFFFFFFFULL,
  };
  const uint64_t r = rng() & 15u;
  if (r < 4) return kEdge[rng() & 15u] & kPaMask;
  if (r < 9) return (hotspot_base + (rng() & 0x1Fu)) & kPaMask;
  if (r < 13) {
    // Same low-32 as hotspot_base but toggled 4 GiB slab bit (exercises pa_hi inequality!)
    const uint64_t slab = (rng() & 3ULL) << 32;
    return ((hotspot_base ^ slab) + (rng() & 0x1Fu)) & kPaMask;
  }
  return rng() & kPaMask;
}

static uint64_t rand_vaddr(std::mt19937_64 &rng, uint32_t hotspot_va_off) {
  static constexpr uint32_t kVaEdge[] = {0x000u, 0x001u, 0x004u, 0x008u, 0xFF8u, 0xFFCu, 0xFFEu, 0xFFFu};
  const uint64_t hi = (rng() & 0xFFFFFFFFFFULL) << 12;
  const uint64_t r = rng() & 7u;
  if (r < 2) return hi | kVaEdge[rng() & 7u];
  if (r < 6) return hi | ((hotspot_va_off + static_cast<uint32_t>(rng() & 0x1Fu)) & 0xFFFu);
  return hi | (rng() & 0xFFFu);
}

static PStq make_rand_stq(std::mt19937_64 &rng, uint64_t hotspot_pa, uint32_t hotspot_va) {
  PStq e{};
  e.suppress = (rng() % 10u) == 0u;
  e.trp = (rng() & 7u) == 0u;
  e.func3 = rand_func3(rng);
  const uint64_t kind = rng() % 10u;
  if (kind < 3u) {
    // Unknown address store
    e.va_v = false;
    e.pa_v = false;
  } else if (kind < 6u) {
    // VA known, PA not yet translated
    e.va_v = true;
    e.pa_v = false;
    e.vaddr = rand_vaddr(rng, hotspot_va);
  } else {
    // Full PA known
    e.va_v = true;
    e.pa_v = true;
    e.vaddr = rand_vaddr(rng, hotspot_va);
    e.paddr = rand_paddr(rng, hotspot_pa);
  }
  e.ss_v = (rng() & 1u) != 0u;
  e.ssid = static_cast<uint16_t>(rng() & 7u);  // small SSID domain to force frequent collisions
  return e;
}

static bool cam_eq(const CamRes &a, const CamRes &b) {
  return a.v == b.v && a.idx == b.idx && a.unk == b.unk &&
         a.mdp_blk == b.mdp_blk && a.lo_tag == b.lo_tag && a.skip == b.skip;
}

int main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--fi=v") == 0) g_fi = 1;
    else if (std::strcmp(argv[i], "--fi=idx") == 0) g_fi = 2;
    else if (std::strcmp(argv[i], "--fi=unk") == 0) g_fi = 3;
    else if (std::strcmp(argv[i], "--fi=mdp") == 0) g_fi = 4;
    else if (std::strcmp(argv[i], "--fi=lotag") == 0) g_fi = 5;
    else if (std::strcmp(argv[i], "--fi=skip") == 0) g_fi = 6;
    else if (std::strcmp(argv[i], "--fi=stq_cam") == 0) g_fi = 2;
    else {
      std::fprintf(stderr, "Unknown arg: %s\n", argv[i]);
      return 2;
    }
  }

  std::mt19937_64 rng(0x570CA001ULL);
  darr<PStq, STQ_SIZE> stq;
  StqCamSoa soa{};
  LsuPipeState s{};

  constexpr uint64_t kIters = 200000;
  uint64_t cov_hit_pa = 0, cov_hit_va = 0, cov_hit_unk_mdp = 0, cov_skip_unk = 0, cov_wrap = 0, cov_pa_wrap = 0, cov_hi_pa = 0;

  for (uint64_t it = 0; it < kIters; ++it) {
    static constexpr uint64_t kHotspots[4] = {0x080001000ULL, 0x180001000ULL, 0x0FFFFFFF0ULL, 0xFFFFFFFF0ULL};
    const uint64_t hotspot_pa = kHotspots[rng() & 3u];
    const uint32_t hotspot_va = (rng() & 1u) ? 0x040u : 0xFF8u;

    // Periodically rebuild all 64 slots; otherwise apply incremental dirty updates via darr.w() + seq_with()
    // so both full reset and O(dirty) incremental SoA updates are exercised.
    if (it == 0 || (it & 0x1FFu) == 0) {
      stq.reset();
      soa = {};
      for (size_t j = 0; j < STQ_SIZE; ++j) {
        stq.w(j) = make_rand_stq(rng, hotspot_pa, hotspot_va);
      }
    } else {
      const int nupd = static_cast<int>(rng() % 6u);
      for (int u = 0; u < nupd; ++u) {
        const size_t j = static_cast<size_t>(rng() & (STQ_SIZE - 1));
        stq.w(j) = make_rand_stq(rng, hotspot_pa, hotspot_va);
      }
    }

    // Randomize STQ ring pointers including wrap-around, empty (count=0), and full (count=64)
    s.stq_head = static_cast<uint8_t>(rng() & (STQ_SIZE - 1));
    s.stq_head_flag = (rng() & 1u) != 0u;
    const uint64_t cmode = rng() % 20u;
    if (cmode == 0) s.stq_count = 0;
    else if (cmode == 1) s.stq_count = STQ_SIZE;
    else s.stq_count = static_cast<uint8_t>(rng() % (STQ_SIZE + 1));

    // Commit dirty STQ entries through the EXACT production SoA update path
    const uint64_t live = stq_ring_mask(s.stq_head, s.stq_count);
    stq.seq_with([&](size_t i, const PStq &, const PStq &ns) { stq_soa_update_slot(soa, i, ns); });
    stq_soa_refresh_masks(soa, live);
    if (s.stq_head + s.stq_count > STQ_SIZE) ++cov_wrap;
    if (soa.pa_wrap_mask != 0) ++cov_pa_wrap;

    // Build randomized load with arbitrary snapshot position on the 2N ring
    PLdq ld{};
    ld.id = 0;
    uop_pool[0].func3 = rand_func3(rng);
    ld.paddr = rand_paddr(rng, hotspot_pa);
    ld.vaddr = rand_vaddr(rng, hotspot_va);
    ld.ss_v = (rng() & 1u) != 0u;
    ld.ssid = static_cast<uint16_t>(rng() & 7u);
    if ((rng() & 3u) == 0u) {
      // Snap strictly within [0, stq_count] from head on 2N tag ring
      const uint32_t h = (s.stq_head_flag ? STQ_SIZE : 0u) + s.stq_head;
      const uint32_t dist = static_cast<uint32_t>(rng() % (s.stq_count + 1u));
      const uint32_t snap = (h + dist) % (2u * STQ_SIZE);
      ld.snap_idx = static_cast<uint8_t>(snap & (STQ_SIZE - 1));
      ld.snap_flag = snap >= STQ_SIZE;
    } else {
      // Fully arbitrary snapshot tag (including tags > stq_count that must clip to stq_count)
      ld.snap_idx = static_cast<uint8_t>(rng() & (STQ_SIZE - 1));
      ld.snap_flag = (rng() & 1u) != 0u;
    }

    const bool spec_ok = (rng() & 1u) != 0u;
    const CamRes ref = stq_cam(s, stq, 0, ld, /*full=*/true, spec_ok);
    CamRes dut = stq_cam_simd(s, stq, soa, ld, spec_ok);

    if (g_fi != 0 && it == 12345) {
      if (g_fi == 1) dut.v = !dut.v;
      else if (g_fi == 2) dut.idx ^= 1u;
      else if (g_fi == 3) dut.unk = !dut.unk;
      else if (g_fi == 4) dut.mdp_blk = !dut.mdp_blk;
      else if (g_fi == 5) dut.lo_tag ^= 1u;
      else if (g_fi == 6) dut.skip ^= 1ULL;
    }

    if (!cam_eq(ref, dut)) {
      std::fprintf(stderr,
                   "FAIL stq_cam_equiv iter=%llu fi=%d head=%u flag=%u cnt=%u snap=%u/%u spec_ok=%u\n"
                   "  REF: v=%u idx=%u unk=%u mdp_blk=%u lo_tag=%u skip=0x%016llx\n"
                   "  DUT: v=%u idx=%u unk=%u mdp_blk=%u lo_tag=%u skip=0x%016llx\n",
                   static_cast<unsigned long long>(it), g_fi, s.stq_head, s.stq_head_flag, s.stq_count,
                   ld.snap_idx, ld.snap_flag, spec_ok,
                   ref.v, ref.idx, ref.unk, ref.mdp_blk, ref.lo_tag, static_cast<unsigned long long>(ref.skip),
                   dut.v, dut.idx, dut.unk, dut.mdp_blk, dut.lo_tag, static_cast<unsigned long long>(dut.skip));
      return 1;
    }

    if (ref.v) {
      if (ref.mdp_blk) ++cov_hit_unk_mdp;
      else if (stq.q(ref.idx).pa_v) {
        ++cov_hit_pa;
        if ((stq.q(ref.idx).paddr >> 32) != 0) ++cov_hi_pa;
      }
      else if (stq.q(ref.idx).va_v) ++cov_hit_va;
    }
    if (ref.unk && ref.skip != 0) ++cov_skip_unk;
  }

  // Ensure every corner case was actually covered
  if (!cov_hit_pa || !cov_hi_pa || !cov_hit_va || !cov_hit_unk_mdp || !cov_skip_unk || !cov_wrap || !cov_pa_wrap) {
    std::fprintf(stderr, "FAIL coverage gap: pa=%llu hi_pa=%llu va=%llu mdp=%llu skip=%llu wrap=%llu pa_wrap=%llu\n",
                 static_cast<unsigned long long>(cov_hit_pa), static_cast<unsigned long long>(cov_hi_pa),
                 static_cast<unsigned long long>(cov_hit_va), static_cast<unsigned long long>(cov_hit_unk_mdp),
                 static_cast<unsigned long long>(cov_skip_unk), static_cast<unsigned long long>(cov_wrap),
                 static_cast<unsigned long long>(cov_pa_wrap));
    return 1;
  }

  std::printf("PASS stq_cam_equiv_test (200k trials, fi=%d; cov: pa=%llu hi_pa=%llu va=%llu mdp=%llu skip=%llu wrap=%llu pa_wrap=%llu)\n",
              g_fi, static_cast<unsigned long long>(cov_hit_pa), static_cast<unsigned long long>(cov_hi_pa),
              static_cast<unsigned long long>(cov_hit_va), static_cast<unsigned long long>(cov_hit_unk_mdp),
              static_cast<unsigned long long>(cov_skip_unk), static_cast<unsigned long long>(cov_wrap),
              static_cast<unsigned long long>(cov_pa_wrap));
  return 0;
}
