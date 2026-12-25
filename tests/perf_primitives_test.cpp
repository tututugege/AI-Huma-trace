// Randomized equivalence + fault-injection test for trace-model performance primitives:
//   - include/simd_ops.h   (AVX2 / NEON / scalar CAM & tag lookup primitives)
//   - include/DirtyArray.h (DirtyArray<T, N> single-word & multi-word dirty commit)
//   - include/ZeroCopy.h   (ShiftRing<T, D> & CowSliceRef<T, W>)
//
// Usage:
//   perf_primitives_test                  # run all 4 randomized equivalence suites (200k each)
//   perf_primitives_test --fi=simd|darr|sring|cowref  # inject 1 deliberate bug (must fail rc!=0)
#include "DirtyArray.h"
#include "ZeroCopy.h"
#include "simd_ops.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

static int g_fi = 0;  // 0=none, 1=simd, 2=darr, 3=sring, 4=cowref

static void fail_msg(const char *what, uint64_t iter, uint64_t got, uint64_t exp) {
  std::fprintf(stderr, "FAIL %s iter=%llu got=0x%llx exp=0x%llx\n", what,
               static_cast<unsigned long long>(iter), static_cast<unsigned long long>(got),
               static_cast<unsigned long long>(exp));
  std::exit(1);
}

static void check_eq(const char *what, uint64_t iter, uint64_t got, uint64_t exp) {
  if (got != exp) fail_msg(what, iter, got, exp);
}

// -----------------------------------------------------------------------------
// 1. simd_ops.h vs exact scalar reference (200k random + edge cases)
// -----------------------------------------------------------------------------
static void test_simd(uint64_t iters) {
  std::mt19937_64 rng(0x51A0D001ULL);

  // Edge values to stress signed/unsigned boundary handling
  const uint32_t edge_u32[] = {0u, 1u, 0x7FFFFFFEu, 0x7FFFFFFFu, 0x80000000u, 0x80000001u, 0xFFFFFFFEu, 0xFFFFFFFFu};
  const uint16_t edge_u16[] = {0u, 1u, 0x7FFFu, 0x8000u, 0xFFFEu, 0xFFFFu};

  for (uint64_t it = 0; it < iters; ++it) {
    // eq_u16_8 / find_u16_8 / find_u16_4
    uint16_t a16[8];
    for (int i = 0; i < 8; ++i) {
      a16[i] = (it < 1000 && (rng() & 3) == 0) ? edge_u16[rng() % 6] : static_cast<uint16_t>(rng() & 0x3Fu);
    }
    uint16_t k16 = (rng() & 1) ? a16[rng() & 7] : static_cast<uint16_t>(rng() & 0xFFFFu);
    uint32_t exp_m16 = 0;
    int exp_f8 = -1, exp_f4 = -1;
    for (int i = 0; i < 8; ++i) {
      if (a16[i] == k16) {
        exp_m16 |= (1u << i);
        if (exp_f8 < 0) exp_f8 = i;
        if (i < 4 && exp_f4 < 0) exp_f4 = i;
      }
    }
    uint32_t got_m16 = simd::eq_u16_8(a16, k16);
    if (g_fi == 1 && it == 12345) got_m16 ^= 1u;
    check_eq("eq_u16_8", it, got_m16, exp_m16);
    check_eq("find_u16_8", it, static_cast<uint64_t>(simd::find_u16_8(a16, k16)), static_cast<uint64_t>(exp_f8));
    check_eq("find_u16_4", it, static_cast<uint64_t>(simd::find_u16_4(a16, k16)), static_cast<uint64_t>(exp_f4));

    // eq_u32_8 / eq_u32_16 / eq_u32_valid_8 / eq_u32_valid_16
    uint32_t a32[16];
    uint8_t v32[16];
    for (int i = 0; i < 16; ++i) {
      a32[i] = (it < 1000 && (rng() & 3) == 0) ? edge_u32[rng() % 8] : static_cast<uint32_t>(rng() & 0x1Fu);
      uint64_t r = rng();
      v32[i] = (r & 1) ? static_cast<uint8_t>((r & 0xFEu) | 1u) : 0u;  // test non-1 truthy bytes (e.g. 0x80, 0xFF)
    }
    uint32_t k32 = (rng() & 1) ? a32[rng() & 15] : static_cast<uint32_t>(rng());
    uint32_t exp_m32_16 = 0, exp_mv_16 = 0;
    for (int i = 0; i < 16; ++i) {
      if (a32[i] == k32) {
        exp_m32_16 |= (1u << i);
        if (v32[i]) exp_mv_16 |= (1u << i);
      }
    }
    check_eq("eq_u32_8", it, simd::eq_u32_8(a32, k32), exp_m32_16 & 0xFFu);
    check_eq("eq_u32_16", it, simd::eq_u32_16(a32, k32), exp_m32_16);
    check_eq("eq_u32_valid_8", it, simd::eq_u32_valid_8(a32, v32, k32), exp_mv_16 & 0xFFu);
    check_eq("eq_u32_valid_16", it, simd::eq_u32_valid_16(a32, v32, k32), exp_mv_16);

    // eq_u8_16 / eq_u8_32
    uint8_t a8[32];
    for (int i = 0; i < 32; ++i) a8[i] = static_cast<uint8_t>(rng() & 0x0Fu);
    uint8_t k8 = (rng() & 1) ? a8[rng() & 31] : static_cast<uint8_t>(rng() & 0xFFu);
    uint32_t exp_m8 = 0;
    for (int i = 0; i < 32; ++i)
      if (a8[i] == k8) exp_m8 |= (1u << i);
    check_eq("eq_u8_16", it, simd::eq_u8_16(a8, k8), exp_m8 & 0xFFFFu);
    check_eq("eq_u8_32", it, simd::eq_u8_32(a8, k8), exp_m8);

    // range_overlap_u32b_8 (biased unsigned [s0, s1) vs [l0, l1))
    uint32_t s0[8], s1[8], s0b[8], s1b[8];
    for (int i = 0; i < 8; ++i) {
      uint32_t base = (it < 2000 && (rng() & 1)) ? edge_u32[rng() % 8] : static_cast<uint32_t>(rng() & 0xFFFFu);
      uint32_t len = static_cast<uint32_t>((rng() % 16) + 1);
      if (base > 0xFFFFFFFFu - len) base -= len;
      s0[i] = base;
      s1[i] = base + len;
      s0b[i] = s0[i] ^ 0x80000000u;
      s1b[i] = s1[i] ^ 0x80000000u;
    }
    uint32_t l0 = (it < 2000 && (rng() & 1)) ? edge_u32[rng() % 8] : static_cast<uint32_t>(rng() & 0xFFFFu);
    uint32_t llen = static_cast<uint32_t>((rng() % 16) + 1);
    if (l0 > 0xFFFFFFFFu - llen) l0 -= llen;
    uint32_t l1 = l0 + llen;
    uint32_t exp_ov32 = 0;
    for (int i = 0; i < 8; ++i) {
      if (l1 > s0[i] && s1[i] > l0) exp_ov32 |= (1u << i);
    }
    check_eq("range_overlap_u32b_8", it,
             simd::range_overlap_u32b_8(s0b, s1b, l0 ^ 0x80000000u, l1 ^ 0x80000000u), exp_ov32);

    // range_overlap_i16_16 (non-negative < 32768)
    uint16_t r0[16], r1[16];
    for (int i = 0; i < 16; ++i) {
      uint16_t b = static_cast<uint16_t>(rng() % 4096);
      uint16_t len = static_cast<uint16_t>((rng() % 16) + 1);
      r0[i] = b;
      r1[i] = static_cast<uint16_t>(b + len);
    }
    uint16_t q0 = static_cast<uint16_t>(rng() % 4096);
    uint16_t q1 = static_cast<uint16_t>(q0 + (rng() % 16) + 1);
    uint32_t exp_ov16 = 0;
    for (int i = 0; i < 16; ++i) {
      if (q1 > r0[i] && r1[i] > q0) exp_ov16 |= (1u << i);
    }
    check_eq("range_overlap_i16_16", it, simd::range_overlap_i16_16(r0, r1, q0, q1), exp_ov16);

    // tlb_match_8
    uint32_t vpn_v[8], vpn_m[8], asid_v[8], asid_m[8];
    const uint32_t page_masks[3] = {0x07FFFFFFu, 0x07FFFE00u, 0x07FC0000u};
    for (int i = 0; i < 8; ++i) {
      if ((rng() & 3) == 0) {
        // Invalid sentinel
        vpn_m[i] = 0;
        vpn_v[i] = 0xFFFFFFFFu;
        asid_m[i] = 0;
        asid_v[i] = 0;
      } else {
        vpn_m[i] = page_masks[rng() % 3];
        vpn_v[i] = static_cast<uint32_t>(rng() & 0x07FFFFFFu) & vpn_m[i];
        asid_m[i] = (rng() & 1) ? 0xFFFFu : 0u;  // global vs non-global
        asid_v[i] = static_cast<uint32_t>(rng() & 0xFFFFu) & asid_m[i];
      }
    }
    uint32_t page27 = (rng() & 1) ? (vpn_v[rng() & 7] & 0x07FFFFFFu) : static_cast<uint32_t>(rng() & 0x07FFFFFFu);
    uint32_t asid = (rng() & 1) ? asid_v[rng() & 7] : static_cast<uint32_t>(rng() & 0xFFFFu);
    uint32_t exp_tlb = 0;
    for (int i = 0; i < 8; ++i) {
      if (((page27 & vpn_m[i]) == vpn_v[i]) && ((asid & asid_m[i]) == asid_v[i])) exp_tlb |= (1u << i);
    }
    check_eq("tlb_match_8", it, simd::tlb_match_8(vpn_v, vpn_m, asid_v, asid_m, page27, asid), exp_tlb);

    // rotr64
    uint64_t x = rng();
    uint32_t r = static_cast<uint32_t>(rng() % 65);
    uint32_t rr = r & 63u;
    uint64_t exp_rot = rr ? ((x >> rr) | (x << (64u - rr))) : x;
    check_eq("rotr64", it, simd::rotr64(x, r), exp_rot);
  }
}

// -----------------------------------------------------------------------------
// 2. DirtyArray<T, N> vs full-copy q/d golden reference
// -----------------------------------------------------------------------------
struct MockEnt {
  uint64_t a = 0;
  uint32_t b = 0;
  uint8_t tag = 0;
  bool operator==(const MockEnt &o) const { return a == o.a && b == o.b && tag == o.tag; }
};

template <size_t N>
static void test_darr_n(uint64_t iters, uint64_t seed) {
  std::mt19937_64 rng(seed);
  DirtyArray<MockEnt, N> dut;
  std::array<MockEnt, N> ref_q{};
  std::array<MockEnt, N> ref_d{};
  std::array<bool, N> ref_dirty{};

  for (uint64_t it = 0; it < iters; ++it) {
    if ((rng() & 0x3FFu) == 0) {
      dut.reset();
      ref_q.fill(MockEnt{});
      ref_d.fill(MockEnt{});
      ref_dirty.fill(false);
    }

    int writes = static_cast<int>(rng() % 5);  // includes 0-write clean cycles
    if (g_fi == 2 && N == 128 && it == 12345) writes = 1;
    for (int w = 0; w < writes; ++w) {
      size_t idx = static_cast<size_t>(rng() % N);
      MockEnt val{rng(), static_cast<uint32_t>(rng()), static_cast<uint8_t>(rng())};
      if (g_fi == 2 && N == 128 && it == 12345 && w == 0) {
        // Deliberately write d_ without setting dirty bit (guarantee different value)
        val.a ^= 0xDEADBEEFULL;
        dut.d_raw_mut(idx) = val;
      } else {
        dut.w(idx) = val;
      }
      ref_d[idx] = val;
      ref_dirty[idx] = true;
    }

    // Verify q() and d() before seq()
    for (int k = 0; k < 4; ++k) {
      size_t idx = static_cast<size_t>(rng() % N);
      if (!(dut.q(idx) == ref_q[idx])) fail_msg("darr_pre_q", it, dut.q(idx).a, ref_q[idx].a);
      if (!(dut.d(idx) == ref_d[idx])) fail_msg("darr_pre_d", it, dut.d(idx).a, ref_d[idx].a);
    }

    bool any_ref = false;
    for (size_t i = 0; i < N; ++i) any_ref |= ref_dirty[i];
    if (g_fi != 2) check_eq("darr_any_dirty", it, dut.any_dirty(), any_ref);

    if (it & 1) {
      std::array<bool, N> seen{};
      dut.seq_with([&](size_t idx, const MockEnt &old_q, const MockEnt &new_d) {
        if (!ref_dirty[idx]) fail_msg("darr_unexpected_cb", it, idx, 0);
        if (!(old_q == ref_q[idx])) fail_msg("darr_cb_old_q", it, old_q.a, ref_q[idx].a);
        if (!(new_d == ref_d[idx])) fail_msg("darr_cb_new_d", it, new_d.a, ref_d[idx].a);
        seen[idx] = true;
      });
      for (size_t i = 0; i < N; ++i) {
        if (seen[i] != ref_dirty[i]) fail_msg("darr_cb_coverage", it, i, ref_dirty[i]);
      }
    } else {
      dut.seq();
    }

    ref_q = ref_d;
    ref_dirty.fill(false);

    // Periodic full sweep + every-cycle spot check
    if ((it & 63) == 0 || it == 12345) {
      for (size_t i = 0; i < N; ++i) {
        if (!(dut.q(i) == ref_q[i])) fail_msg("darr_post_q", it, dut.q(i).a, ref_q[i].a);
      }
    }
    check_eq("darr_clean_after_seq", it, dut.any_dirty(), 0);
  }
}

// -----------------------------------------------------------------------------
// 3. ShiftRing<T, D> vs naive shifting array
// -----------------------------------------------------------------------------
template <size_t D>
static void test_sring_d(uint64_t iters, uint64_t seed) {
  std::mt19937_64 rng(seed);
  ShiftRing<uint64_t, D> dut;
  std::array<uint64_t, D> ref{};

  for (uint64_t it = 0; it < iters; ++it) {
    if ((rng() & 0x3FFu) == 0) {
      dut.reset();
      ref.fill(0);
    }

    // Shift
    dut.shift();
    if (g_fi == 3 && D == 3 && it == 12345) dut.shift();  // double shift fault
    for (size_t k = D - 1; k > 0; --k) ref[k] = ref[k - 1];
    uint64_t v0 = rng();
    dut[0] = v0;
    ref[0] = v0;

    // Optional in-place mid-stage update
    if (rng() & 1) {
      size_t s = static_cast<size_t>(rng() % D);
      uint64_t v = rng();
      dut.stage(s) = v;
      ref[s] = v;
    }

    for (size_t k = 0; k < D; ++k) {
      check_eq("sring_stage", it, dut.stage(k), ref[k]);
    }
  }
}

// -----------------------------------------------------------------------------
// 4. CowSliceRef<T, W> vs eager full-slice snapshot reference
// -----------------------------------------------------------------------------
template <typename T, size_t W>
static void test_cowref_impl(uint64_t iters, uint64_t seed) {
  constexpr size_t kSets = 16;
  std::mt19937_64 rng(seed);

  std::vector<T> table(kSets * W);
  for (size_t i = 0; i < table.size(); ++i) table[i] = static_cast<T>(rng());

  CowSliceRef<T, W> dut;
  bool ref_valid = false;
  std::array<T, W> ref_snap{};

  bool fi4_injected = false;
  for (uint64_t it = 0; it < iters; ++it) {
    uint64_t op = rng() % 10;
    if (op == 0) {
      dut.reset();
      ref_valid = false;
    } else if (op <= 3) {
      uint32_t s = static_cast<uint32_t>(rng() % kSets);
      dut.bind(s);
      ref_valid = true;
      for (size_t w = 0; w < W; ++w) ref_snap[w] = table[s * W + w];
    } else if (op <= 7) {
      // Mutate a set (sometimes the bound set, sometimes another)
      uint32_t wr_s = (ref_valid && (rng() & 1)) ? dut.set() : static_cast<uint32_t>(rng() % kSets);
      if (g_fi == 4 && !fi4_injected && it >= 1000 && ref_valid && !dut.snapped() && wr_s == dut.set()) {
        fi4_injected = true;  // deliberately skip on_write before mutating bound unsnapped slice
      } else {
        dut.on_write(wr_s, table.data());
      }
      for (size_t w = 0; w < W; ++w) table[wr_s * W + w] = static_cast<T>(rng() | 1ULL);
      if (fi4_injected && wr_s == dut.set()) table[wr_s * W] ^= static_cast<T>(0x5A5Au);
    } else if (op == 8) {
      // Copy-construct & copy-assign roundtrip
      CowSliceRef<T, W> copy1(dut);
      CowSliceRef<T, W> copy2;
      copy2 = copy1;
      dut = copy2;
    } else {
      dut.materialize(table.data());
    }

    check_eq("cowref_valid", it, dut.valid(), ref_valid);
    if (ref_valid) {
      const T *got = dut.data(table.data());
      for (size_t w = 0; w < W; ++w) {
        check_eq("cowref_data", it, static_cast<uint64_t>(got[w]), static_cast<uint64_t>(ref_snap[w]));
      }
    }
  }
}

int main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--fi=simd") == 0) g_fi = 1;
    else if (std::strcmp(argv[i], "--fi=darr") == 0) g_fi = 2;
    else if (std::strcmp(argv[i], "--fi=sring") == 0) g_fi = 3;
    else if (std::strcmp(argv[i], "--fi=cowref") == 0) g_fi = 4;
    else {
      std::fprintf(stderr, "Unknown arg: %s\n", argv[i]);
      return 2;
    }
  }

  constexpr uint64_t kIters = 200000;
  test_simd(kIters);
  test_darr_n<16>(kIters / 2, 0xDA110010ULL);
  test_darr_n<64>(kIters / 2, 0xDA110040ULL);
  test_darr_n<128>(kIters / 2, 0xDA110080ULL);
  test_sring_d<2>(kIters / 2, 0x51200002ULL);
  test_sring_d<3>(kIters / 2, 0x51200003ULL);
  test_sring_d<4>(kIters / 2, 0x51200004ULL);
  test_sring_d<5>(kIters / 2, 0x51200005ULL);
  test_cowref_impl<uint32_t, 8>(kIters, 0xC0F00008ULL);
  test_cowref_impl<uint64_t, 4>(kIters, 0xC0F00004ULL);

  std::printf("PASS perf_primitives_test (simd/darr/sring/cowref 200k each, fi=%d)\n", g_fi);
  return 0;
}
