#pragma once
// Portable SIMD comparison primitives for trace-model hot CAM / tag-lookup loops.
// Backends: AVX2 (x86-64-v3 / native), ARM NEON (Apple Silicon), and exact scalar fallback.
#include <cstdint>

#if defined(__AVX2__)
#include <immintrin.h>
#elif defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace simd {

// 8 x uint16_t equality -> 8-bit lane mask (bit i set iff arr[i] == key)
inline uint32_t eq_u16_8(const uint16_t *arr, uint16_t key) {
#if defined(__AVX2__)
  const __m128i v = _mm_loadu_si128(reinterpret_cast<const __m128i *>(arr));
  const __m128i k = _mm_set1_epi16(static_cast<short>(key));
  const __m128i eq = _mm_cmpeq_epi16(v, k);
  const __m128i packed = _mm_packs_epi16(eq, _mm_setzero_si128());
  return static_cast<uint32_t>(_mm_movemask_epi8(packed)) & 0xFFu;
#elif defined(__ARM_NEON) || defined(__aarch64__)
  const uint16x8_t v = vld1q_u16(arr);
  const uint16x8_t eq = vceqq_u16(v, vdupq_n_u16(key));
  static constexpr uint16_t kBits[8] = {1, 2, 4, 8, 16, 32, 64, 128};
  return vaddvq_u16(vandq_u16(eq, vld1q_u16(kBits)));
#else
  uint32_t m = 0;
  for (int i = 0; i < 8; ++i)
    if (arr[i] == key) m |= (1u << i);
  return m;
#endif
}

// Fast first-match index in 8 x uint16_t (-1 if none) without packing movemask
inline int find_u16_8(const uint16_t *arr, uint16_t key) {
#if defined(__AVX2__)
  const __m128i v = _mm_loadu_si128(reinterpret_cast<const __m128i *>(arr));
  const __m128i k = _mm_set1_epi16(static_cast<short>(key));
  const uint32_t m16 = static_cast<uint32_t>(_mm_movemask_epi8(_mm_cmpeq_epi16(v, k)));
  return m16 ? (__builtin_ctz(m16) >> 1) : -1;
#else
  const uint32_t m = eq_u16_8(arr, key);
  return m ? __builtin_ctz(m) : -1;
#endif
}

// Fast first-match index in 4 x uint16_t (-1 if none)
inline int find_u16_4(const uint16_t *arr, uint16_t key) {
#if defined(__AVX2__)
  const __m128i v = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(arr));
  const __m128i k = _mm_set1_epi16(static_cast<short>(key));
  const uint32_t m8 = static_cast<uint32_t>(_mm_movemask_epi8(_mm_cmpeq_epi16(v, k))) & 0xFFu;
  return m8 ? (__builtin_ctz(m8) >> 1) : -1;
#elif defined(__ARM_NEON) || defined(__aarch64__)
  const uint16x4_t v = vld1_u16(arr);
  const uint16x4_t eq = vceq_u16(v, vdup_n_u16(key));
  static constexpr uint16_t kBits[4] = {1, 2, 4, 8};
  const uint32_t m = vaddv_u16(vand_u16(eq, vld1_u16(kBits)));
  return m ? __builtin_ctz(m) : -1;
#else
  for (int i = 0; i < 4; ++i)
    if (arr[i] == key) return i;
  return -1;
#endif
}

// 8 x uint32_t equality -> 8-bit lane mask
inline uint32_t eq_u32_8(const uint32_t *arr, uint32_t key) {
#if defined(__AVX2__)
  const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(arr));
  const __m256i k = _mm256_set1_epi32(static_cast<int>(key));
  return static_cast<uint32_t>(_mm256_movemask_ps(_mm256_castsi256_ps(_mm256_cmpeq_epi32(v, k))));
#elif defined(__ARM_NEON) || defined(__aarch64__)
  static constexpr uint32_t kBits0[4] = {1, 2, 4, 8};
  static constexpr uint32_t kBits1[4] = {16, 32, 64, 128};
  const uint32x4_t k = vdupq_n_u32(key);
  const uint32_t m0 = vaddvq_u32(vandq_u32(vceqq_u32(vld1q_u32(arr), k), vld1q_u32(kBits0)));
  const uint32_t m1 = vaddvq_u32(vandq_u32(vceqq_u32(vld1q_u32(arr + 4), k), vld1q_u32(kBits1)));
  return m0 | m1;
#else
  uint32_t m = 0;
  for (int i = 0; i < 8; ++i)
    if (arr[i] == key) m |= (1u << i);
  return m;
#endif
}

// 16 x uint32_t equality -> 16-bit lane mask
inline uint32_t eq_u32_16(const uint32_t *arr, uint32_t key) {
  return eq_u32_8(arr, key) | (eq_u32_8(arr + 8, key) << 8);
}

// 8 x (valid[i] != 0 && tag[i] == key) -> 8-bit lane mask
inline uint32_t eq_u32_valid_8(const uint32_t *tags, const uint8_t *valids, uint32_t key) {
#if defined(__AVX2__)
  const uint32_t tm = eq_u32_8(tags, key);
  const __m128i vv = _mm_loadl_epi64(reinterpret_cast<const __m128i *>(valids));
  const uint32_t vm = (~static_cast<uint32_t>(_mm_movemask_epi8(_mm_cmpeq_epi8(vv, _mm_setzero_si128())))) & 0xFFu;
  return tm & vm;
#else
  uint32_t m = 0;
  for (int i = 0; i < 8; ++i)
    if (valids[i] && tags[i] == key) m |= (1u << i);
  return m;
#endif
}

// 16 x (valid[i] != 0 && tag[i] == key) -> 16-bit lane mask
inline uint32_t eq_u32_valid_16(const uint32_t *tags, const uint8_t *valids, uint32_t key) {
#if defined(__AVX2__)
  const uint32_t tm = eq_u32_16(tags, key);
  const __m128i vv = _mm_loadu_si128(reinterpret_cast<const __m128i *>(valids));
  const uint32_t vm = (~static_cast<uint32_t>(_mm_movemask_epi8(_mm_cmpeq_epi8(vv, _mm_setzero_si128())))) & 0xFFFFu;
  return tm & vm;
#else
  uint32_t m = 0;
  for (int i = 0; i < 16; ++i)
    if (valids[i] && tags[i] == key) m |= (1u << i);
  return m;
#endif
}

// 16 x uint8_t equality -> 16-bit lane mask
inline uint32_t eq_u8_16(const uint8_t *arr, uint8_t key) {
#if defined(__AVX2__)
  const __m128i v = _mm_loadu_si128(reinterpret_cast<const __m128i *>(arr));
  const __m128i k = _mm_set1_epi8(static_cast<char>(key));
  return static_cast<uint32_t>(_mm_movemask_epi8(_mm_cmpeq_epi8(v, k))) & 0xFFFFu;
#else
  uint32_t m = 0;
  for (int i = 0; i < 16; ++i)
    if (arr[i] == key) m |= (1u << i);
  return m;
#endif
}

// 32 x uint8_t equality -> 32-bit lane mask
inline uint32_t eq_u8_32(const uint8_t *arr, uint8_t key) {
#if defined(__AVX2__)
  const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(arr));
  const __m256i k = _mm256_set1_epi8(static_cast<char>(key));
  return static_cast<uint32_t>(_mm256_movemask_epi8(_mm256_cmpeq_epi8(v, k)));
#else
  uint32_t m = 0;
  for (int i = 0; i < 32; ++i)
    if (arr[i] == key) m |= (1u << i);
  return m;
#endif
}

// 8 x 32-bit biased unsigned half-open range overlap: (l1_b > s0_b[i]) && (s1_b[i] > l0_b)
// Inputs are biased by XOR 0x80000000u so signed 32-bit cmpgt matches unsigned 32-bit comparison.
inline uint32_t range_overlap_u32b_8(const uint32_t *s0_b, const uint32_t *s1_b, uint32_t l0_b, uint32_t l1_b) {
#if defined(__AVX2__)
  const __m256i vs0 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(s0_b));
  const __m256i vs1 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(s1_b));
  const __m256i vl0 = _mm256_set1_epi32(static_cast<int>(l0_b));
  const __m256i vl1 = _mm256_set1_epi32(static_cast<int>(l1_b));
  const __m256i ov = _mm256_and_si256(_mm256_cmpgt_epi32(vl1, vs0), _mm256_cmpgt_epi32(vs1, vl0));
  return static_cast<uint32_t>(_mm256_movemask_ps(_mm256_castsi256_ps(ov)));
#elif defined(__ARM_NEON) || defined(__aarch64__)
  static constexpr uint32_t kBits0[4] = {1, 2, 4, 8};
  static constexpr uint32_t kBits1[4] = {16, 32, 64, 128};
  const int32x4_t vl0 = vdupq_n_s32(static_cast<int32_t>(l0_b));
  const int32x4_t vl1 = vdupq_n_s32(static_cast<int32_t>(l1_b));
  const uint32x4_t ov0 = vandq_u32(vcgtq_s32(vl1, vld1q_s32(reinterpret_cast<const int32_t *>(s0_b))),
                                   vcgtq_s32(vld1q_s32(reinterpret_cast<const int32_t *>(s1_b)), vl0));
  const uint32x4_t ov1 = vandq_u32(vcgtq_s32(vl1, vld1q_s32(reinterpret_cast<const int32_t *>(s0_b + 4))),
                                   vcgtq_s32(vld1q_s32(reinterpret_cast<const int32_t *>(s1_b + 4)), vl0));
  return vaddvq_u32(vandq_u32(ov0, vld1q_u32(kBits0))) | vaddvq_u32(vandq_u32(ov1, vld1q_u32(kBits1)));
#else
  uint32_t m = 0;
  const int32_t il0 = static_cast<int32_t>(l0_b), il1 = static_cast<int32_t>(l1_b);
  for (int i = 0; i < 8; ++i) {
    if (il1 > static_cast<int32_t>(s0_b[i]) && static_cast<int32_t>(s1_b[i]) > il0) m |= (1u << i);
  }
  return m;
#endif
}

// 16 x non-negative int16_t (< 32768) half-open range overlap: (l1 > s0[i]) && (s1[i] > l0)
inline uint32_t range_overlap_i16_16(const uint16_t *s0, const uint16_t *s1, uint16_t l0, uint16_t l1) {
#if defined(__AVX2__)
  const __m256i vs0 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(s0));
  const __m256i vs1 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(s1));
  const __m256i vl0 = _mm256_set1_epi16(static_cast<short>(l0));
  const __m256i vl1 = _mm256_set1_epi16(static_cast<short>(l1));
  const __m256i ov = _mm256_and_si256(_mm256_cmpgt_epi16(vl1, vs0), _mm256_cmpgt_epi16(vs1, vl0));
  const __m128i lo = _mm256_castsi256_si128(ov);
  const __m128i hi = _mm256_extracti128_si256(ov, 1);
  return static_cast<uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(lo, hi))) & 0xFFFFu;
#else
  uint32_t m = 0;
  for (int i = 0; i < 16; ++i) {
    if (l1 > s0[i] && s1[i] > l0) m |= (1u << i);
  }
  return m;
#endif
}

// 8 x TLB entry match: ((page27 & vpn_mask[i]) == vpn_val[i]) && ((asid & asid_mask[i]) == asid_val[i])
// Invalid/padded slots set vpn_mask=0, vpn_val=0xFFFFFFFFu so bit31=1 never matches 27-bit page27.
inline uint32_t tlb_match_8(const uint32_t *vpn_val, const uint32_t *vpn_mask,
                            const uint32_t *asid_val, const uint32_t *asid_mask,
                            uint32_t page27, uint32_t asid) {
#if defined(__AVX2__)
  const __m256i vp = _mm256_and_si256(_mm256_set1_epi32(static_cast<int>(page27)),
                                      _mm256_loadu_si256(reinterpret_cast<const __m256i *>(vpn_mask)));
  const __m256i ok_v = _mm256_cmpeq_epi32(vp, _mm256_loadu_si256(reinterpret_cast<const __m256i *>(vpn_val)));
  const __m256i va = _mm256_and_si256(_mm256_set1_epi32(static_cast<int>(asid)),
                                      _mm256_loadu_si256(reinterpret_cast<const __m256i *>(asid_mask)));
  const __m256i ok_a = _mm256_cmpeq_epi32(va, _mm256_loadu_si256(reinterpret_cast<const __m256i *>(asid_val)));
  return static_cast<uint32_t>(_mm256_movemask_ps(_mm256_castsi256_ps(_mm256_and_si256(ok_v, ok_a))));
#else
  uint32_t m = 0;
  for (int i = 0; i < 8; ++i) {
    if (((page27 & vpn_mask[i]) == vpn_val[i]) && ((asid & asid_mask[i]) == asid_val[i])) m |= (1u << i);
  }
  return m;
#endif
}

// Rotate 64-bit mask right by `r` bits (0 <= r < 64)
inline uint64_t rotr64(uint64_t x, uint32_t r) {
  r &= 63u;
  return r ? ((x >> r) | (x << (64u - r))) : x;
}

}  // namespace simd
