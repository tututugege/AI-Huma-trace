#pragma once
// Single-set unified 2-Ahead block branch prediction unit + BTB-X btbx_8k_u256_opt (rtl/docs/modules/bpu.md).
//   - S0: uFTB (64 x 4 = 256 FF, 106b + 1b valid, W0/C0 pre-decoded) with directions / ITT target from the 2-Ahead read
//   - S1/S2: Main FTB (ftb1 2048 x 4 = 8192, 4-bank 1RW, 108b/way) + shared FarHi-16 FF pool
//   - 2-Ahead: 2-way 6-table Ahead ExBlockTage (base counter = the FTB slot counter) + 4-table Ahead ITT (512 x 4)
//   - Single unified folded-history engine ex_fh[3][6] (lengths {5,11,22,44,89,178}); zero-T0-read meta + WRBypass + PLRU
#include "BPU.h"
#include "BpuBackTage.h"
#include "BpuExTage.h"
#include "BpuLoopHw.h"
#include "BpuSc.h"
#include "ZeroCopy.h"
#include "simd_ops.h"
#include <algorithm>
#include <cstring>
#include <vector>

namespace bpuf {

// Fixed geometry (BTB-X btbx_8k_u256_opt; sourced from config.h)
constexpr int FTB_SLOTS     = 4;
constexpr int FTB_S0_N      = BPU_FTB0_SETS * BPU_FTB0_WAYS;  // 32 sets x 8 ways = 256 Compact 2-Slot FF uFTB
constexpr int FTB_S0_W      = BPU_FTB0_WAYS;
constexpr int FTB_S0_TAGB   = BPU_FTB0_TAGB;
constexpr int FTB_S0_TGTB   = BPU_FTB0_TGTB;
constexpr int FTB_S1_N      = BPU_FTB1_SETS * BPU_FTB1_WAYS;  // 2048 sets x 4 ways = 8192 (4-Bank 1RW: 512x432b -> 24 x 512x72 macros)
constexpr int FTB_S1_W      = BPU_FTB1_WAYS;
constexpr int FTB_S1_TAGB   = BPU_FTB1_TAGB;
constexpr int FTB_FAR_HI_N  = BPU_FAR_HI_N;                   // 16 x 18b upper VA (target[38:21]) FarHi FF pool
constexpr int FTB_ITT_N     = 512;   // Ahead ITT: 4 tables x 512 (2-bank 1RW)
constexpr int FTB_BRQ_N     = 4;     // 4-entry 1-lane T0 buffer (0 8-lane muxes)
constexpr int FTB_REC_N     = FTQ_SIZE;  // 64 (A2: direct ftq_idx[5:0] true 1R1W 2prf_64x64_wm)
constexpr int FTB_RF_REC_N  = FTQ_SIZE;  // 64 (A2: direct ftq_idx[5:0] 1RW hsrf_64x64_wm)
constexpr uint16_t FTB_TAGE_TAG_MASK = 0x3ffu;
constexpr int AFTB_SETS  = BPU_AFTB_SETS;
constexpr int AFTB_WAYS  = BPU_AFTB_WAYS;
constexpr int AFTB_BANKS = BPU_AFTB_BANKS;
constexpr int AFTB_TAGB  = BPU_AFTB_TAGB;
constexpr int AFTB_WRBUF = BPU_AFTB_WRBUF;
constexpr int AFTB_WRB_N = BPU_AFTB_WRB_N;

// RV64GC B-type / CB-type 12-bit signed halfword relative offset helpers (exact +-4 KB: [-4096, +4094] bytes, UB-free)
inline bool btbx_off12_fits(pc_t bpc, pc_t target) {
  const int64_t diff = static_cast<int64_t>(sv39_va_roundtrip(target)) - static_cast<int64_t>(sv39_va_roundtrip(bpc));
  if (diff & 1) return false;
  const int64_t hw = diff >> 1;
  return hw >= -2048 && hw <= 2047;
}
inline int16_t btbx_encode_off12(pc_t bpc, pc_t target) {
  const int64_t diff = static_cast<int64_t>(sv39_va_roundtrip(target)) - static_cast<int64_t>(sv39_va_roundtrip(bpc));
  return static_cast<int16_t>((diff >> 1) & 0xfff);
}
inline pc_t btbx_decode_off12(pc_t bpc, int16_t off12_raw) {
  const uint16_t u = static_cast<uint16_t>(off12_raw) & 0xfffu;
  const int64_t s = (u & 0x800u) ? (static_cast<int64_t>(u) - 4096) : static_cast<int64_t>(u);
  return sv39_va_roundtrip(bpc + static_cast<pc_t>(s * 2));
}
inline bool btbx_tgt20_fits(pc_t base, pc_t target) {
  constexpr pc_t mask = ~((pc_t(1) << (FTB_S0_TGTB + SLOT_SHIFT)) - 1u);
  return (sv39_va_roundtrip(base) & mask) == (sv39_va_roundtrip(target) & mask);
}
inline uint32_t btbx_tgt20_pack(pc_t target) {
  return static_cast<uint32_t>((sv39_va_roundtrip(target) >> SLOT_SHIFT) & ((1u << FTB_S0_TGTB) - 1u));
}
inline pc_t btbx_tgt20_unpack(pc_t base, uint32_t tgt20) {
  constexpr pc_t lo_mask = (pc_t(1) << (FTB_S0_TGTB + SLOT_SHIFT)) - 1u;
  return sv39_va_roundtrip((base & ~lo_mask) | (static_cast<pc_t>(tgt20) << SLOT_SHIFT));
}

// Shared FarHi-16 FF pool (16 x 18b upper VA target[38:21])
struct FarAllocPlan {
  bool valid = false;
  bool evicted = false;
  uint8_t idx = 0;
  uint32_t hi18 = 0;
};

struct FarHiPool {
  static constexpr int N = FTB_FAR_HI_N;
  bool valid[N] = {};
  uint32_t hi18[N] = {};
  uint8_t rr_ptr = 0;

  void init() {
    for (int i = 0; i < N; i++) { valid[i] = false; hi18[i] = 0; }
    rr_ptr = 0;
  }
  uint8_t plan_alloc(pc_t target, FarAllocPlan &plan) const {
    const uint32_t h = static_cast<uint32_t>((sv39_va_roundtrip(target) >> (FTB_S0_TGTB + SLOT_SHIFT)) & 0x3ffffu);
    for (int i = 0; i < N; i++) {
      if (valid[i] && hi18[i] == h) {
        plan = FarAllocPlan{};
        return static_cast<uint8_t>(i);
      }
    }
    int slot = -1;
    for (int i = 0; i < N; i++) if (!valid[i]) { slot = i; break; }
    bool ev = false;
    if (slot < 0) { slot = rr_ptr % N; ev = true; }
    plan.valid = true;
    plan.evicted = ev;
    plan.idx = static_cast<uint8_t>(slot);
    plan.hi18 = h;
    return static_cast<uint8_t>(slot);
  }
  void apply_alloc(const FarAllocPlan &plan) {
    if (!plan.valid) return;
    valid[plan.idx] = true;
    hi18[plan.idx] = plan.hi18;
    if (plan.evicted) rr_ptr = static_cast<uint8_t>((plan.idx + 1) % N);
  }
  pc_t decode(pc_t base, uint8_t idx, uint32_t tgt20) const {
    if (idx < N && valid[idx]) {
      const pc_t raw = (static_cast<pc_t>(hi18[idx]) << (FTB_S0_TGTB + SLOT_SHIFT)) |
                       (static_cast<pc_t>(tgt20) << SLOT_SHIFT);
      return sv39_va_roundtrip(raw);
    }
    return btbx_tgt20_unpack(base, tgt20);
  }
};

struct FtbSlot {
  pc_t target = 0;          // decoded-only 38-bit Sv39 sign-extended target address (0 in stored entries)
  uint32_t tgt20 = 0;       // 20-bit target[20:1] (slot 3)
  int16_t off12 = 0;        // 12-bit signed halfword relative offset from bpc (slots 0..2)
  bool valid = false;
  uint8_t offset = 0;       // 4b: halfword slot offset (0..15) from block base
  bool carried = false;     // decoded-only (stored strictly at block level ent.carried; always false in arrays)
  bool is_rvc = false;      // 1b: 16-bit instruction (slot 3 only)
  uint8_t type = BR_NONCTL; // 3b: branch type (slots 0..2 implicitly BR_DIRECT)
  uint8_t ctr = 2;          // 2b: saturating taken counter (0..3, taken >= 2)
  bool is_far = false;      // 1b: slot 3 uses FarHi-16 pool
  uint8_t far_idx = 0;      // 4b: index into FarHi-16 pool
  bool operator==(const FtbSlot &o) const {
    if (!valid && !o.valid) return true;
    return valid == o.valid && offset == o.offset && carried == o.carried &&
           is_rvc == o.is_rvc && type == o.type && ctr == o.ctr && target == o.target &&
           off12 == o.off12 && tgt20 == o.tgt20 && is_far == o.is_far && far_idx == o.far_idx;
  }
};

struct FtbEnt {
  bool valid = false;
  uint16_t tag = 0;         // 13b tag (Main FTB) / 12b tag (uFTB)
  bool carried = false;     // 1b block-level carried flag (invariant: carried => offset == 0)
  FtbSlot s[FTB_SLOTS];
  bool payload_eq(const FtbEnt &o) const {
    if (valid != o.valid || tag != o.tag || carried != o.carried) return false;
    for (int k = 0; k < FTB_SLOTS; k++) if (!(s[k] == o.s[k])) return false;
    return true;
  }
};

// Block-level index/tag bundle for the 4-table Ahead ITT (derived from unified ex_fh)
constexpr int ITT_MAX_EXT = 4;
constexpr int ITT_EX_MAP4[ITT_MAX_EXT] = {1, 2, 3, 5};
struct FtbBlkIdx {
  uint32_t w = 0;
  uint32_t base_idx = 0;
  uint32_t idx[TN] = {};
  uint16_t tag[TN] = {};
  uint32_t itt_idx[ITT_MAX_EXT] = {};
  uint16_t itt_tag[ITT_MAX_EXT] = {};
};

// Tiny 8-entry FF WRBypass for FTB entries (allows single-way write without T0 SRAM read!)
struct FtbWrBypass {
  struct Ent {
    bool valid = false;
    uint32_t set = 0;
    uint32_t tag = 0;
    uint8_t way = 0;
    FtbEnt ent{};
  };
  Ent e[BPU_WRB_N];
  uint8_t ptr = 0;

  void reset() {
    for (int i = 0; i < BPU_WRB_N; i++) e[i] = Ent{};
    ptr = 0;
  }
  bool lookup(uint32_t set, uint32_t tag, uint8_t &way_out, FtbEnt &ent_out) const {
    unsigned mask = 0;
    for (int i=0; i<BPU_WRB_N; ++i)
      if (e[i].valid && e[i].set==set && e[i].tag==tag) mask |= 1u << i;
    if (!mask) return false;
    if (mask & (mask - 1)) std::abort();
    const auto &hit=e[__builtin_ctz(mask)];
    way_out=hit.way;
    ent_out=hit.ent;
    return true;
  }
  void insert(uint32_t set, uint32_t tag, uint8_t way, const FtbEnt &ent) {
    for (int i = 0; i < BPU_WRB_N; i++) {
      if (e[i].valid && e[i].set == set && e[i].tag == tag) {
        e[i].way = way;
        e[i].ent = ent;
        return;
      }
    }
    e[ptr] = Ent{true, set, tag, way, ent};
    ptr = static_cast<uint8_t>((ptr + 1) % BPU_WRB_N);
  }
};

// Tree-PLRU helper for 4-way (3b/set) and 8-way (7b/set) FTB replacement (zero multi-way RMW!)
struct PlruArray {
  int W = 4;
  std::vector<uint8_t> bits;

  void init(int sets, int ways) {
    W = ways;
    bits.assign(sets, 0);
  }
  uint8_t victim(uint32_t s) const {
    const uint8_t b = bits[s];
    if (W == 4) {
      if ((b & 1u) == 0) return (b & 2u) ? 1 : 0;
      else return (b & 4u) ? 3 : 2;
    } else {
      if ((b & 1u) == 0) {
        if ((b & 2u) == 0) return (b & 8u) ? 1 : 0;
        else return (b & 16u) ? 3 : 2;
      } else {
        if ((b & 4u) == 0) return (b & 32u) ? 5 : 4;
        else return (b & 64u) ? 7 : 6;
      }
    }
  }
  void touch(uint32_t s, uint8_t w) {
    uint8_t &b = bits[s];
    if (W == 4) {
      if (w < 2) {
        b |= 1u;
        if (w == 0) b |= 2u; else b &= ~2u;
      } else {
        b &= ~1u;
        if (w == 2) b |= 4u; else b &= ~4u;
      }
    } else {
      if (w < 4) {
        b |= 1u;
        if (w < 2) {
          b |= 2u;
          if (w == 0) b |= 8u; else b &= ~8u;
        } else {
          b &= ~2u;
          if (w == 2) b |= 16u; else b &= ~16u;
        }
      } else {
        b &= ~1u;
        if (w < 6) {
          b |= 4u;
          if (w == 4) b |= 32u; else b &= ~32u;
        } else {
          b &= ~4u;
          if (w == 6) b |= 64u; else b &= ~64u;
        }
      }
    }
  }
};

// Set-associative FTB table (used for S0 uFTB FF and S1/S2 Main FTB 4-Bank 1RW)
struct FtbTab {
  static constexpr uint16_t kInvalidTag = 0xFFFFu;
  int N = 0, W = 1, S = 1, set_bits = 0, tag_bits = 14, tgt_bits = 0;
  std::vector<FtbEnt> e;
  std::vector<uint16_t> tags;  // compact SoA shadow: valid ? tag : 0xFFFFu (tag_bits <= 14 < 15)
  PlruArray plru;
  std::vector<uint8_t> rrpv;
  FtbWrBypass wrb;

  struct LookupMeta {
    bool hit = false;
    uint32_t set = 0;
    uint8_t way = 0;
    FtbEnt ent{};
  };

  void init(int n, int w, int tb, int tgtb) {
    N = n; W = w; S = (n > 0 && w > 0) ? (n / w) : 1;
    set_bits = ceil_log2_u32(static_cast<uint32_t>(S));
    tag_bits = tb;
    tgt_bits = tgtb;
    e.assign(static_cast<size_t>(S) * W, FtbEnt{});
    tags.assign(static_cast<size_t>(S) * W, kInvalidTag);
    plru.init(S, W);
    rrpv.assign(static_cast<size_t>(S) * W, 3);
    wrb.reset();
  }

  inline void sync_tag(uint32_t s, int w) {
    const FtbEnt &en = e[s * W + w];
    tags[s * W + w] = en.valid ? en.tag : kInvalidTag;
  }
  inline void write_ent(uint32_t s, int w, const FtbEnt &ent) {
    e[s * W + w] = ent;
    tags[s * W + w] = ent.valid ? ent.tag : kInvalidTag;
  }
  inline int find_tag_way(uint32_t s, uint16_t t) const {
    const uint16_t *row = &tags[s * W];
    if (W == 8) return simd::find_u16_8(row, t);
    if (W == 4) return simd::find_u16_4(row, t);
    for (int w = 0; w < W; w++) if (row[w] == t) return w;
    return -1;
  }

  uint32_t index(pc_t base) const {
    const uint32_t w = static_cast<uint32_t>(base >> SLOT_SHIFT);
    return (w ^ (w >> set_bits)) & static_cast<uint32_t>(S - 1);
  }
  uint16_t tag(pc_t base) const {
    const uint32_t w = static_cast<uint32_t>(base >> SLOT_SHIFT);
    return static_cast<uint16_t>((w >> set_bits) & ((1u << tag_bits) - 1u));
  }
  bool tgt_fits(pc_t base, pc_t target) const {
    if (tgt_bits <= 0) return true;
    const pc_t mask = ~((pc_t(1) << (tgt_bits + SLOT_SHIFT)) - 1u);
    return (base & mask) == (target & mask);
  }

  const FtbEnt *lookup_ptr(pc_t base, uint32_t &set_out, uint8_t &way_out) const {
    const uint32_t s = index(base);
    const uint16_t t = tag(base);
    const int w = find_tag_way(s, t);
    if (w >= 0) {
      set_out = s;
      way_out = static_cast<uint8_t>(w);
      return &e[s * W + w];
    }
    return nullptr;
  }

  bool lookup(pc_t base, FtbEnt &out, LookupMeta *meta_out = nullptr) const {
    const uint32_t s = index(base);
    const uint16_t t = tag(base);
    const int w = find_tag_way(s, t);
    if (w >= 0) {
      const FtbEnt &en = e[s * W + w];
      out = en;
      if (meta_out) { meta_out->hit = true; meta_out->set = s; meta_out->way = static_cast<uint8_t>(w); meta_out->ent = en; }
      return true;
    }
    if (meta_out) {
      const int inv_w = find_tag_way(s, kInvalidTag);
      meta_out->hit = false;
      meta_out->set = s;
      meta_out->way = (inv_w >= 0) ? static_cast<uint8_t>(inv_w) : plru.victim(s);
      meta_out->ent = FtbEnt{};
    }
    return false;
  }

  void touch_lru(uint32_t s, int hit_w) {
    plru.touch(s, static_cast<uint8_t>(hit_w));
  }
};

// Tiny 8-entry tag-only CAM (valid, set, tag, way) preventing duplicate tags on back-to-back AFTB fills
struct AftbWayWrb {
  struct Ent {
    bool valid = false;
    uint32_t set = 0;
    uint16_t tag = 0;
    uint8_t way = 0;
  };
  Ent e[AFTB_WRB_N];
  uint8_t ptr = 0;
  void reset() {
    for (int i = 0; i < AFTB_WRB_N; i++) e[i] = Ent{};
    ptr = 0;
  }
  bool lookup(uint32_t set, uint16_t tag, uint8_t &way_out) const {
    for (int i = 0; i < AFTB_WRB_N; i++) {
      if (e[i].valid && e[i].set == set && e[i].tag == tag) {
        way_out = e[i].way;
        return true;
      }
    }
    return false;
  }
  void insert(uint32_t set, uint16_t tag, uint8_t way) {
    for (int i = 0; i < AFTB_WRB_N; i++) {
      if (e[i].valid && e[i].set == set && e[i].tag == tag) {
        e[i].way = way;
        return;
      }
    }
    e[ptr] = Ent{true, set, tag, way};
    ptr = static_cast<uint8_t>((ptr + 1) % AFTB_WRB_N);
  }
};

// 3-Block Ahead 1-Bank 1RW SRAM FTB (512x8w -> 12x sm12_hsrf_512x72_wm, PC-only index, S2 FastFill only)
struct AftbTab {
  static constexpr uint16_t kInvalidTag = 0xFFFFu;
  int S = AFTB_SETS, W = AFTB_WAYS, B = AFTB_BANKS, set_bits = 9, tag_bits = AFTB_TAGB;
  std::vector<FtbEnt> e;
  std::vector<uint16_t> tags;  // compact 16B/set tag shadow (valid ? tag : 0xFFFFu)
  PlruArray plru;
  AftbWayWrb wrb;

  void init() {
    S = AFTB_SETS;
    W = AFTB_WAYS;
    B = AFTB_BANKS;
    set_bits = ceil_log2_u32(static_cast<uint32_t>(S));
    tag_bits = AFTB_TAGB;
    e.assign(static_cast<size_t>(S) * W, FtbEnt{});
    tags.assign(static_cast<size_t>(S) * W, kInvalidTag);
    plru.init(S, W);
    wrb.reset();
  }

  uint32_t index(pc_t key_base) const {
    const uint32_t wk = static_cast<uint32_t>(key_base >> SLOT_SHIFT);
    return (wk ^ (wk >> set_bits)) & static_cast<uint32_t>(S - 1);
  }

  // Folded tag of cur_base (A(n+2)): 13b distinguishes all blocks within 16KB with 0 alias
  uint16_t tag(pc_t cur_base) const {
    const uint32_t wc = static_cast<uint32_t>(cur_base >> SLOT_SHIFT);
    const uint32_t t = wc ^ (wc >> tag_bits) ^ (wc >> (2 * tag_bits));
    return static_cast<uint16_t>(t & ((1u << tag_bits) - 1u));
  }

  void read_set(pc_t key_base, FtbEnt out_set[AFTB_WAYS], uint16_t out_tags[AFTB_WAYS] = nullptr) const {
    const uint32_t s = index(key_base);
    for (int w = 0; w < W; w++) out_set[w] = e[s * W + w];
    if (out_tags) std::memcpy(out_tags, &tags[s * W], sizeof(uint16_t) * AFTB_WAYS);
  }

  // Zero-copy Copy-on-Write bind of an 8-way AFTB set (only copies 16B tag vector; full set copied only on rare write conflict).
  void read_set_ref(pc_t key_base, cowref<FtbEnt, AFTB_WAYS> &out_ref, uint16_t out_tags[AFTB_WAYS]) const {
    const uint32_t s = index(key_base);
    out_ref.bind(s);
    std::memcpy(out_tags, &tags[s * W], sizeof(uint16_t) * AFTB_WAYS);
  }

  const FtbEnt *match_set_ptr(pc_t cur_base, const cowref<FtbEnt, AFTB_WAYS> &in_ref,
                              const uint16_t in_tags[AFTB_WAYS],
                              uint8_t &hit_way, bool &inv_v, uint8_t &inv_way) const {
    const uint16_t tg = tag(cur_base);
    const int hw = simd::find_u16_8(in_tags, tg);
    const int iw = simd::find_u16_8(in_tags, kInvalidTag);
    inv_v = (iw >= 0);
    inv_way = (iw >= 0) ? static_cast<uint8_t>(iw) : 0;
    hit_way = (hw >= 0) ? static_cast<uint8_t>(hw) : 0;
    return (hw >= 0) ? &in_ref.data(e.data())[hw] : nullptr;
  }

  const FtbEnt *match_set_ptr(pc_t cur_base, const FtbEnt in_set[AFTB_WAYS],
                              const uint16_t in_tags[AFTB_WAYS],
                              uint8_t &hit_way, bool &inv_v, uint8_t &inv_way) const {
    const uint16_t tg = tag(cur_base);
    const int hw = simd::find_u16_8(in_tags, tg);
    const int iw = simd::find_u16_8(in_tags, kInvalidTag);
    inv_v = (iw >= 0);
    inv_way = (iw >= 0) ? static_cast<uint8_t>(iw) : 0;
    hit_way = (hw >= 0) ? static_cast<uint8_t>(hw) : 0;
    return (hw >= 0) ? &in_set[hw] : nullptr;
  }

  const FtbEnt *match_set_ptr(pc_t cur_base, const FtbEnt in_set[AFTB_WAYS],
                              uint8_t &hit_way, bool &inv_v, uint8_t &inv_way) const {
    uint16_t tmp_tags[AFTB_WAYS];
    for (int w = 0; w < AFTB_WAYS; w++) tmp_tags[w] = in_set[w].valid ? in_set[w].tag : kInvalidTag;
    return match_set_ptr(cur_base, in_set, tmp_tags, hit_way, inv_v, inv_way);
  }

  bool match_set(pc_t cur_base, const FtbEnt in_set[AFTB_WAYS], FtbEnt &out_ent,
                 uint8_t &hit_way, bool &inv_v, uint8_t &inv_way) const {
    const uint16_t tg = tag(cur_base);
    inv_v = false;
    inv_way = 0;
    hit_way = 0;
    bool hit = false;
    for (int w = 0; w < W; w++) {
      if (!in_set[w].valid && !inv_v) {
        inv_v = true;
        inv_way = static_cast<uint8_t>(w);
      }
      if (!hit && in_set[w].valid && in_set[w].tag == tg) {
        out_ent = in_set[w];
        hit_way = static_cast<uint8_t>(w);
        hit = true;
      }
    }
    return hit;
  }

  // Single-port PLRU is touched at enqueue time; write_way only writes the 1RW SRAM entry.
  void write_way(uint32_t s, uint8_t w, const FtbEnt &ent) {
    if (w >= W) return;
    e[s * W + w] = ent;
    tags[s * W + w] = ent.valid ? ent.tag : kInvalidTag;
  }
};

// Block-level 4-table Indirect Target Table (Ahead ITT; 2-bank 1RW, zero T0 read via meta)
struct BlockItt {
  struct Ent {
    bool valid = false;
    uint16_t tag = 0;
    uint8_t conf = 0;
    uint8_t u = 0;
    target_addr_t target = 0;
  };
  struct Raw {
    Ent e[ITT_MAX_EXT];
  };
  struct Meta {
    bool hit = false;
    uint8_t hit_k = 0;
    uint8_t conf = 0;
    uint8_t valid_mask = 0;
    uint8_t u_mask = 0;
    target_addr_t target = 0;
  };
  struct WritePlan {
    uint8_t wr_mask = 0;
    bool u_clr_only[ITT_MAX_EXT] = {};
    uint32_t idx[ITT_MAX_EXT] = {};
    Ent ent[ITT_MAX_EXT];
  };

  static constexpr int N = FTB_ITT_N;
  static constexpr int nt = ITT_MAX_EXT;
  static constexpr uint32_t mask = FTB_ITT_N - 1;
  std::vector<Ent> tbl[ITT_MAX_EXT];

  void init() {
    for (int k = 0; k < ITT_MAX_EXT; k++) tbl[k].assign(N, Ent{});
  }

  void read(const FtbBlkIdx &ix, Raw &r, uint8_t sup_mask = 0) const {
    for (int k = 0; k < nt; k++) {
      if ((sup_mask >> k) & 1u) {
        r.e[k] = Ent{};
      } else {
        r.e[k] = tbl[k][ix.itt_idx[k] & mask];
      }
    }
  }

  bool select(const FtbBlkIdx &ix, const Raw &r, target_addr_t &tgt, Meta *meta_out = nullptr) const {
    if (meta_out) {
      *meta_out = Meta{};
      for (int k = 0; k < nt; k++) {
        if (r.e[k].valid) meta_out->valid_mask |= static_cast<uint8_t>(1u << k);
        if (r.e[k].u) meta_out->u_mask |= static_cast<uint8_t>(1u << k);
      }
    }
    for (int k = nt - 1; k >= 0; k--) {
      if (r.e[k].valid && r.e[k].tag == ix.itt_tag[k]) {
        tgt = r.e[k].target;
        if (meta_out) {
          meta_out->hit = true;
          meta_out->hit_k = static_cast<uint8_t>(k);
          meta_out->conf = r.e[k].conf;
          meta_out->target = r.e[k].target;
        }
        return true;
      }
    }
    return false;
  }

  void compute_plan_from_meta(const FtbBlkIdx &ix, target_addr_t actual_tgt, bool meta_valid,
                              const Meta &m, WritePlan &wp) const {
    wp = WritePlan{};
    actual_tgt = sv39_va_roundtrip(actual_tgt);
    const int hit = (meta_valid && m.hit) ? int(m.hit_k) : -1;
    bool correct = false;
    if (hit >= 0 && hit < nt) {
      const uint32_t id = ix.itt_idx[hit] & mask;
      Ent en{};
      en.valid = true;
      en.tag = ix.itt_tag[hit];
      en.conf = m.conf;
      en.u = (m.u_mask >> hit) & 1u;
      en.target = m.target;
      correct = (en.target == actual_tgt);
      const uint8_t old_conf = en.conf;
      const uint8_t old_u = en.u;
      if (correct) {
        if (en.conf < 3) en.conf++;
        en.u = 1;
      } else {
        if (en.conf > 0) en.conf--;
        if (en.conf == 0) { en.target = actual_tgt; en.conf = 1; }
        en.u = 0;
      }
      if (!correct || en.conf != old_conf || en.u != old_u) {
        wp.wr_mask |= static_cast<uint8_t>(1u << hit);
        wp.idx[hit] = id;
        wp.ent[hit] = en;
      }
    }
    if (!correct) {
      const int start_k = (hit >= 0) ? (hit + 1) : 0;
      int alloc = -1;
      for (int k = start_k; k < nt; k++) {
        const bool v = meta_valid ? (((m.valid_mask >> k) & 1u) != 0) : false;
        const bool u = meta_valid ? (((m.u_mask >> k) & 1u) != 0) : false;
        if (!v || !u) { alloc = k; break; }
      }
      if (alloc >= 0) {
        const uint32_t id = ix.itt_idx[alloc] & mask;
        Ent en{};
        en.valid = true;
        en.tag = ix.itt_tag[alloc];
        en.target = actual_tgt;
        en.conf = 1;
        en.u = 0;
        wp.wr_mask |= static_cast<uint8_t>(1u << alloc);
        wp.idx[alloc] = id;
        wp.ent[alloc] = en;
      } else {
        for (int k = start_k; k < nt; k++) {
          wp.wr_mask |= static_cast<uint8_t>(1u << k);
          wp.u_clr_only[k] = true;
          wp.idx[k] = ix.itt_idx[k] & mask;
        }
      }
    }
  }

  void apply_plan(const WritePlan &wp) {
    for (int k = 0; k < nt; k++) {
      if (((wp.wr_mask >> k) & 1u) == 0) continue;
      if (wp.u_clr_only[k]) tbl[k][wp.idx[k]].u = 0;
      else tbl[k][wp.idx[k]] = wp.ent[k];
    }
  }

  void update(const FtbBlkIdx &ix, target_addr_t actual_tgt) {
    Raw r;
    read(ix, r, 0);
    Meta m;
    target_addr_t dummy = 0;
    select(ix, r, dummy, &m);
    WritePlan wp;
    compute_plan_from_meta(ix, actual_tgt, true, m, wp);
    apply_plan(wp);
  }
};

struct FtbAhRaw {
  ExBlockTage::Raw ex_tage_raw{};
  BlockItt::Raw itt_raw{};
};

struct FtbAhPipe {
  bool path_bit = false;
  bool valid = false;
  bool aftb_valid = true;  // EXP-122: allows 1-bank u_aftb WrBuf drain on sc_patch without starving AFTB
  pc_t key_base = 0;
  uint16_t key_ex_fh[EX_FH_K][EX_TN] = {};
  FtbAhRaw raw{};
  cowref<FtbEnt, AFTB_WAYS> aftb_ref{};
  uint16_t aftb_tags[AFTB_WAYS] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
};

struct FtbRaw {
  bool ftb_hit = false;
  FtbTab::LookupMeta ftb_meta{};
  FtbEnt ent{};
  bool self0_v = false;
  FtbAhPipe self0_pipe{};
};

struct FtbTrkBr {
  uint8_t offset = 0;
  bool carried = false;
  bool is_rvc = false;
  uint8_t type = BR_NONCTL;
  bool actual_dir = false;
  bool pred_dir = false;
  pc_t target = 0;
};

struct FtbTrainEv {
  pc_t start = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  bool ah_v = false;
  pc_t ah_key_base = 0;
  uint16_t ah_key_ex_fh[EX_FH_K][EX_TN] = {};
  uint8_t nbr = 0;
  FtbTrkBr br[FW];
};

// Compact prediction-time block metadata stored in the single-bank 512-entry 1R1W ftb_rec_
struct FtbBlkRec {
  bool path_bit = false;
  bool valid = false;
  uint16_t id = 0;
  pc_t base = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  uint32_t train_idx[EX_TN] = {};
  bool ah_v = false;
  bool ah_self0 = false;
  pc_t ah_key_base = 0;
  pc_t prev_base = 0;
  uint16_t ah_key_ex_fh[EX_FH_K][EX_TN] = {};
  FtbTab::LookupMeta ftb1_meta{};
  ExBlockTage::Meta ah_ex_tage_meta{};
  BlockItt::Meta ah_itt_meta{};
  // Unified S3 metadata stored once in u_rec[512] at S3 (724 + 70 SC + 180 BackTAGE = 974b <= 7x140 = 980b):
  //   SC (70b): sc_fh[0](4b) + sc_fh[1..2](18b) + cghr(12b) + bw(10b) + imli(8b) + blk_lht(10b) + pred_mask(4b) + low_conf_mask(4b)
  //   BackTAGE (180b): ix(4x9b idx + 4x12b tag = 84b) + 4xSlotMeta(4x24b = 96b)
  //   LoopPredHw (0b), Skew-TAGE (0b: idx1 reconstructed from train_idx + kbase)
  uint16_t sc_fh[SC_GEHL_N] = {};
  uint16_t sc_cghr = 0;
  uint16_t sc_bw_hist = 0;
  uint8_t sc_imli = 0;
  uint16_t sc_blk_lht = 0;
  uint8_t sc_pred_mask = 0;
  uint8_t sc_low_conf_mask = 0x0fu;
  BackTage::Meta bt_meta{};
};

struct FtbBrqEnt {
  uint16_t blk_id = 0;
  pc_t pc = 0;
  bool is_rvc = false;
  uint8_t type = BR_NONCTL;
  bool actual_dir = false;
  bool pred_dir = false;
  pc_t target = 0;
};

struct FtbTrkState {
  bool v = false;
  pc_t start = 0;
  pc_t expect = 0;
  uint16_t ex_fh[EX_FH_K][EX_TN] = {};
  uint8_t nbr = 0;
  FtbTrkBr br[FW];
  FtbBrqEnt brq[FTB_BRQ_N];
  uint8_t brq_h = 0, brq_n = 0;
};

struct FtbWrBuf {
  bool valid = false;
  uint32_t set = 0;
  uint8_t way = 0;
  FtbEnt ent{};
};

struct BpuFtb {
  FtbTab ftb0_;            // S0 uFTB (64 x 4 = 256 FF, 106b + 1b valid, W0/C0 pre-decoded, SEL=1)
  FtbTab ftb1_;            // S1/S2 Main FTB (2048 x 4 = 8192, 4-bank 1RW, 512x432b -> 24 x 512x72 macros)
  AftbTab aftb_;           // 3-Block Ahead 1-Bank 1RW SRAM FTB (512x8w -> 12 x 512x72_wm, S2 FastFill only)
  FarHiPool far_hi_;       // BTB-X shared FarHi-16 FF pool (16 x 18b upper VA target[38:21])
  ExBlockTage ah_ex_tage_; // 2-Ahead skewed 2-way 6-table ExBlockTage (base counter = FTB slot counter)
  BlockItt aitt_;          // 2-Ahead 4-table ITT (512 x 4)
  BackTage back_tage_;     // S0-rd->S1-latch->S2-pureFF->S3-patch 4t BackTAGE (512x2w, 8 x 512x72_wm)
  CompactSc sc_;           // S0-rd->S1-latch->S2-pureFF->S3-patch c2_pack8_blklht SC (5b static, 8 macros)
  LoopPredHw loop_;        // S2-pureFF->S3-patch bounded 64e (16x4) + ovl16 FF Loop Predictor (0 macros)

  struct AhMeta {
    bool path_bit = false;
    uint32_t train_idx[EX_TN] = {};
    ExBlockTage::Meta ex_tage{};
    BlockItt::Meta itt{};
  };
  struct S2Meta {
    FtbTab::LookupMeta ftb{};
  };

  void reset();

  // Decode compressed BTB-X entry slots strictly from block-level ent.carried + off12 / tgt20 / FarHi-16
  pc_t btbx_decode_slot(pc_t base, bool ent_carried, const FtbSlot &sl, int k) const;

  void btbx_decode_ent(pc_t base, const FtbEnt &in, FtbEnt &out) const;

  // Index / tag builder for the 2-Ahead ITT (projects directly from unified ex_fh[3][6]); the tag also hashes the current
  // block (cur_base, its history tag_ex_fh) and, except for self0, the previous block (prev_base)
  static FtbBlkIdx make_ahead_index(pc_t key_base, pc_t cur_base, const uint16_t ex_fh[EX_FH_K][EX_TN],
                                    const uint16_t (*tag_ex_fh)[EX_TN] = nullptr,
                                    uint64_t prev_base = 0, bool is_self0 = false);

  struct AhSlotTage {
    uint8_t pcpn = EX_TN;
    bool prov_dir = false;
    bool alt_is_tagged = false;
    bool alt_dir = false;
    bool use_alt = false;
  };
  struct AhDirIttOut {
    bool valid = false;
    AhSlotTage s[FTB_SLOTS];
    bool itt_hit = false;
    target_addr_t itt_tgt = 0;
  };

  static bool resolve_ah_dir(const AhSlotTage &ts, uint8_t ftb_ctr, bool &alt_out, bool &used_alt_out) {
    const bool bp = (ftb_ctr >= 2);
    alt_out = ts.alt_is_tagged ? ts.alt_dir : bp;
    if (ts.pcpn >= EX_TN) {
      used_alt_out = false;
      return bp;
    }
    used_alt_out = ts.use_alt;
    return ts.use_alt ? alt_out : ts.prov_dir;
  }

  void ahead_read_tage_itt_ways(pc_t key_base, const uint16_t key_ex_fh[EX_FH_K][EX_TN], FtbAhRaw &r,
                                uint8_t tage_sup0 = 0, uint8_t tage_sup1 = 0, uint8_t itt_sup = 0) const;

  void ahead_dir_itt_select(pc_t cur_base, const uint16_t cur_ex_fh[EX_FH_K][EX_TN],
                            const FtbAhPipe &ah, AhDirIttOut &out, AhMeta *meta_out = nullptr,
                            pc_t prev_base = 0, bool is_self0 = false) const;

  template <class GuessT>
  static void eval_ent(pc_t base, pc_t bnd, const FtbEnt &ent,
                       bool use_dir_ovr, const bool dir_ovr[FTB_SLOTS],
                       bool itt_hit, target_addr_t itt_tgt,
                       uint8_t rcnt, target_addr_t rtop,
                       GuessT &g, bool *slot_dir_out = nullptr) {
    g.next = bnd;
    g.taken = false;
    g.slot = 0;
    g.type = BR_NONCTL;
    g.nbits = 0;
    g.bits = 0;
    g.ras_op = 0;
    g.ras_val = 0;
    g.cghr_n = 0;
    g.cghr_bits = 0;
    g.sc_br_bwd = 0;
    int best_k = -1;
    uint8_t best_off = 255;
    bool slot_tk_loc[FTB_SLOTS] = {};
    for (int k = 0; k < FTB_SLOTS; k++) {
      const FtbSlot &sl = ent.s[k];
      if (!sl.valid) continue;
      if (sl.carried && sl.offset != 0) std::abort();
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      if (bpc >= bnd) continue;
      const bool tk = (sl.type == BR_DIRECT) ? (use_dir_ovr ? dir_ovr[k] : (sl.ctr >= 2)) : true;
      slot_tk_loc[k] = tk;
      if (slot_dir_out) slot_dir_out[k] = tk;
      if (tk && sl.offset < best_off) {
        best_off = sl.offset;
        best_k = k;
      }
    }
    if (best_k >= 0) {
      const FtbSlot &sl = ent.s[best_k];
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      pc_t tgt = sl.target;
      if (sl.type == BR_RET && rcnt > 0) tgt = rtop;
      else if (br_ind(sl.type) && itt_hit) tgt = itt_tgt;
      g.taken = true;
      g.slot = sl.offset;
      g.type = sl.type;
      g.rvc = sl.is_rvc;
      g.carried = sl.carried;
      g.next = tgt;
      g.nbits = HSYM_BITS;
      g.bits = hist_sym(bpc, tgt);
      if (br_call(sl.type)) { g.ras_op = 1; g.ras_val = bpc + ilen_of(sl.is_rvc); }
      else if (sl.type == BR_RET) { g.ras_op = 2; }
    }
    // Extract ordered conditional branch outcomes (up to first taken branch) for SC histories
    int ord[FTB_SLOTS];
    int nord = 0;
    for (int k = 0; k < FTB_SLOTS; k++) {
      const FtbSlot &sl = ent.s[k];
      if (!sl.valid || sl.type != BR_DIRECT) continue;
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      if (bpc >= bnd) continue;
      if (best_k >= 0 && sl.offset > best_off) continue;
      ord[nord++] = k;
    }
    for (int i = 1; i < nord; i++) {
      int key = ord[i], j = i - 1;
      while (j >= 0 && ent.s[ord[j]].offset > ent.s[key].offset) { ord[j + 1] = ord[j]; j--; }
      ord[j + 1] = key;
    }
    g.cghr_n = static_cast<uint8_t>(nord);
    uint8_t cbits = 0, bwd_bits = 0;
    for (int i = 0; i < nord; i++) {
      const FtbSlot &sl = ent.s[ord[i]];
      if (slot_tk_loc[ord[i]]) cbits |= static_cast<uint8_t>(1u << i);
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      if (sl.target < bpc) bwd_bits |= static_cast<uint8_t>(1u << i);
    }
    g.cghr_bits = cbits;
    g.sc_br_bwd = bwd_bits;
  }

  struct S0AftbInfo {
    bool uftb_hit = false;
    uint32_t uftb_set = 0;
    uint8_t uftb_way = 0;
    bool aftb_hit = false;
    bool aftb_used = false;
    uint8_t aftb_way = 0;
    bool aftb_inv_v = false;
    uint8_t aftb_inv_way = 0;
  };

  template <class S0GuessT>
  S0GuessT s0_lookup_with_ah(pc_t base, pc_t bnd, const AhDirIttOut &ah_di,
                             uint8_t rcnt, target_addr_t rtop,
                             const FtbAhPipe *ah_src = nullptr,
                             S0AftbInfo *info_out = nullptr,
                             bool allow_uftb = true) const {
    S0GuessT g{};
    g.next = bnd;
    S0AftbInfo info{};
    const FtbEnt *u_ptr = allow_uftb ? ftb0_.lookup_ptr(base, info.uftb_set, info.uftb_way) : nullptr;
    info.uftb_hit = (u_ptr != nullptr);
    const FtbEnt *a_ptr = nullptr;
    if (ah_src && ah_src->valid && ah_src->aftb_valid) {
      a_ptr = aftb_.match_set_ptr(base, ah_src->aftb_ref, ah_src->aftb_tags, info.aftb_way, info.aftb_inv_v, info.aftb_inv_way);
      info.aftb_hit = (a_ptr != nullptr);
    }
    // AFTB_PRIO=1: full 4-slot AFTB wins over Compact 2-Slot uFTB whenever AFTB hits
    const FtbEnt *raw_ent = nullptr;
    if (a_ptr) { raw_ent = a_ptr; info.aftb_used = true; }
    else if (u_ptr) { raw_ent = u_ptr; }
    if (info_out) *info_out = info;
    if (!raw_ent) return g;
    g.hit = true;
    // BTB-X uFTB/AFTB stores exact compressed 106b/108b format (block carried + 3x19b off12 + 36b tgt20/FarHi-16)
    FtbEnt dec{};
    btbx_decode_ent(base, *raw_ent, dec);
    bool dirs[FTB_SLOTS] = {};
    bool unused_alt = false, unused_ualt = false;
    for (int k = 0; k < FTB_SLOTS; k++) {
      dirs[k] = ah_di.valid ? resolve_ah_dir(ah_di.s[k], dec.s[k].ctr, unused_alt, unused_ualt)
                            : (dec.s[k].ctr >= 2);
    }
    eval_ent(base, bnd, dec, true, dirs, ah_di.valid && ah_di.itt_hit, ah_di.itt_tgt, rcnt, rtop, g);
    return g;
  }

  template <class S0GuessT>
  S0GuessT eval_aftb_ent_with_ah(pc_t base, pc_t bnd, const FtbEnt &raw_ent, const AhDirIttOut &ah_di,
                                 uint8_t rcnt, target_addr_t rtop) const {
    S0GuessT g{};
    g.next = bnd;
    g.hit = true;
    FtbEnt dec{};
    btbx_decode_ent(base, raw_ent, dec);
    bool dirs[FTB_SLOTS] = {};
    bool unused_alt = false, unused_ualt = false;
    for (int k = 0; k < FTB_SLOTS; k++) {
      dirs[k] = ah_di.valid ? resolve_ah_dir(ah_di.s[k], dec.s[k].ctr, unused_alt, unused_ualt)
                            : (dec.s[k].ctr >= 2);
    }
    eval_ent(base, bnd, dec, true, dirs, ah_di.valid && ah_di.itt_hit, ah_di.itt_tgt, rcnt, rtop, g);
    return g;
  }

  void s1_read(pc_t base, FtbRaw &r) const {
    r = FtbRaw{};
    r.ftb_hit = ftb1_.lookup(base, r.ent, &r.ftb_meta);
  }

  template <class MainOutT>
  void s2_select(pc_t base, pc_t bnd, const FtbRaw &r, bool ah_v, const AhDirIttOut &ah_di, const AhMeta &s0_ah_meta,
                     const uint16_t cur_ex_fh[EX_FH_K][EX_TN],
                     uint8_t rcnt, target_addr_t rtop,
                     MainOutT &o, S2Meta *s2_meta_out = nullptr, AhMeta *ah_meta_out = nullptr,
                     bool *self0_used_out = nullptr,
                     bool *itt_hit_out = nullptr, target_addr_t *itt_tgt_out = nullptr,
                     FtbEnt *dec_ent_out = nullptr) const {
    o = MainOutT{};
    if (self0_used_out) *self0_used_out = false;
    if (itt_hit_out) *itt_hit_out = false;
    if (itt_tgt_out) *itt_tgt_out = 0;
    if (dec_ent_out) *dec_ent_out = FtbEnt{};
    if (s2_meta_out) {
      *s2_meta_out = S2Meta{};
      s2_meta_out->ftb = r.ftb_meta;
    }
    bool eff_ah_v = ah_v;
    AhDirIttOut self0_di{};
    const AhDirIttOut *di_ptr = &ah_di;
    if (!ah_v && r.self0_v) {
      ahead_dir_itt_select(base, cur_ex_fh, r.self0_pipe, self0_di, ah_meta_out, 0, true);
      eff_ah_v = true;
      di_ptr = &self0_di;
      if (self0_used_out) *self0_used_out = true;
    } else if (ah_meta_out) {
      *ah_meta_out = s0_ah_meta;
    }
    const AhDirIttOut &eff_di = *di_ptr;
    o.next = bnd;
    if (!r.ftb_hit) return;

    bool dirs[FTB_SLOTS] = {};
    for (int k = 0; k < FTB_SLOTS; k++) {
      bool ah_alt = (r.ent.s[k].ctr >= 2), ah_ualt = false;
      const bool ah_dir = eff_ah_v ? resolve_ah_dir(eff_di.s[k], r.ent.s[k].ctr, ah_alt, ah_ualt)
                                   : (r.ent.s[k].ctr >= 2);
      if (ah_meta_out) {
        auto &am = ah_meta_out->ex_tage.s[k];
        am.base_cnt = r.ent.s[k].ctr;
        am.alt = ah_alt;
        am.pred = ah_dir;
        if (am.pcpn >= EX_TN) am.prov_cnt = r.ent.s[k].ctr;
      }
      dirs[k] = ah_dir;
    }
    const bool itt_hit = eff_ah_v && eff_di.itt_hit;
    const target_addr_t itt_tgt = eff_di.itt_tgt;
    if (itt_hit_out) *itt_hit_out = itt_hit;
    if (itt_tgt_out) *itt_tgt_out = itt_tgt;
    bool slot_tk[FTB_SLOTS] = {};
    FtbEnt dec_ent{};
    btbx_decode_ent(base, r.ent, dec_ent);
    if (dec_ent_out) *dec_ent_out = dec_ent;
    eval_ent(base, bnd, dec_ent, true, dirs, itt_hit, itt_tgt, rcnt, rtop, o, slot_tk);
    if (o.taken) {
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (dec_ent.s[k].valid && dec_ent.s[k].offset == o.slot) { o.rvc = dec_ent.s[k].is_rvc; break; }
      }
    }
    for (int k = 0; k < FTB_SLOTS; k++) {
      const FtbSlot &sl = dec_ent.s[k];
      if (!sl.valid || sl.offset >= FW) continue;
      if (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES >= bnd) continue;
      const int off = sl.offset;
      o.dir[off] = slot_tk[k];
    }
  }

  // Pure-FF S2 late-override evaluation (100% decoupled from S2 bpu_eval outputs; latches into R_s3 for S3-patch!).
  // Priority: L_hw (ovl16) > SC (c2_pack8_blklht 5b static) > BackTAGE 4t (pol=2) > S2 ExBlockTage
  struct S2LateStats {
    bool bt_flipped = false;
    bool sc_flipped = false;
    bool loop_flipped = false;
  };
  template <class MainOutT>
  bool s2_late_eval(pc_t base, pc_t bnd, bool ftb_hit, const FtbEnt &dec_ent,
                    bool eff_ah_v, const AhMeta &s2_ah_meta,
                    bool itt_hit, target_addr_t itt_tgt, uint8_t rcnt, target_addr_t rtop,
                    const MainOutT &s2_out,
                    const BackTageIdx &bt_ix, const BackTage::Raw &bt_raw,
                    const CompactSc::Raw &sc_raw,
                    const LoopPredHw::S2Update &s3_loop_bypass,
                    MainOutT &s3_out, BackTage::Meta &bt_meta_out,
                    uint8_t &sc_pred_mask_out, uint8_t &sc_low_conf_mask_out,
                    uint16_t &can_skip_mask_out,
                    LoopPredHw::S2Update &loop_upd_out, S2LateStats &lstat) const {
    s3_out = s2_out;
    bt_meta_out = BackTage::Meta{};
    sc_pred_mask_out = 0;
    sc_low_conf_mask_out = 0x0fu;
    can_skip_mask_out = 0;
    loop_upd_out = LoopPredHw::S2Update{};
    lstat = S2LateStats{};
    if (!ftb_hit || !bt_raw.valid || !sc_raw.valid) return false;

    bt_meta_out.valid = true;
    bt_meta_out.ix = bt_ix;

    // Sort valid slots in PC offset order for in-block LoopPredHw forwarding & !prev_taken gating
    int ord[FTB_SLOTS];
    int nord = 0;
    for (int k = 0; k < FTB_SLOTS; k++) {
      if (dec_ent.s[k].valid) ord[nord++] = k;
    }
    for (int i = 1; i < nord; i++) {
      int key = ord[i], j = i - 1;
      while (j >= 0 && dec_ent.s[ord[j]].offset > dec_ent.s[key].offset) { ord[j + 1] = ord[j]; j--; }
      ord[j + 1] = key;
    }

    const uint32_t w = static_cast<uint32_t>(base >> SLOT_SHIFT);
    bool dirs[FTB_SLOTS] = {};
    uint8_t pm = 0, lm = 0;
    bool any_flip = false;
    bool prev_taken = false;

    for (int oi = 0; oi < nord; oi++) {
      const int k = ord[oi];
      const FtbSlot &sl = dec_ent.s[k];
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      if (bpc >= bnd) continue;
      if (sl.type != BR_DIRECT) {
        dirs[k] = true;
        prev_taken = true;
        continue;
      }

      const auto &am = s2_ah_meta.ex_tage.s[k];
      const bool s2_dir = am.pred;
      const bool s2_ph = eff_ah_v && (am.pcpn < EX_TN);

      // 1. BackTAGE 4t (pol=2)
      bool bt_dir = s2_dir;
      uint8_t bt_cnt = am.prov_cnt;
      bool bt_used = false;
      back_tage_.select_slot(bt_ix, bt_raw.s[k], s2_dir, eff_ah_v, am.pcpn, am.prov_cnt,
                             bt_dir, bt_cnt, bt_used, bt_meta_out.s[k]);
      bool cur_dir = bt_used ? bt_dir : s2_dir;
      if (cur_dir != s2_dir) lstat.bt_flipped = true;

      // 2. Compact SC (c2_pack8_blklht, 5-bit static counters, 0 wt_*_q; fed by BackTAGE when bt_used)
      const bool sc_tp = bt_used ? bt_dir : s2_dir;
      const bool sc_ph = bt_used ? true : s2_ph;
      const uint8_t sc_pc = bt_used ? bt_cnt : am.prov_cnt;
      const bool sc_ap = bt_used ? s2_dir : am.alt;
      bool sc_fl = false, sp = false, lc = true;
      const bool sc_dir = sc_.eval_slot(w, sc_raw, k, sc_tp, sc_ph, sc_pc, am.base_cnt, sc_ap, &sc_fl, &sp, &lc);
      if (sp) pm |= uint8_t(1u << k);
      if (lc) lm |= uint8_t(1u << k);
      if (sc_fl) {
        cur_dir = sc_dir;
        lstat.sc_flipped = true;
      }

      // 3. Bounded LoopPredHw (direct-indexed spec_iter[64] + 1-cycle S3->S2 bypass, highest priority on loop exit)
      if (!prev_taken) {
        bool ldir = cur_dir, lovr = false;
        int lidx = -1;
        uint16_t lpre = 0;
        if (loop_.predict_slot(bpc, cur_dir, s3_loop_bypass, loop_upd_out, ldir, lovr, lidx, lpre)) {
          if (lovr) {
            cur_dir = ldir;
            loop_upd_out.n_ovr++;
            lstat.loop_flipped = true;
          }
          const uint16_t post = (cur_dir == loop_.e[lidx].dir)
                                    ? static_cast<uint16_t>(std::min<int>(LoopPredHw::MAX_ITER, int(lpre) + 1))
                                    : uint16_t(0);
          loop_upd_out.t[k] = LoopPredHw::S2Touch{true, static_cast<uint8_t>(lidx), post};
          loop_upd_out.n++;
        }
      }

      dirs[k] = cur_dir;
      if (cur_dir != s2_dir) any_flip = true;
      if (cur_dir) prev_taken = true;
    }

    sc_pred_mask_out = pm;
    sc_low_conf_mask_out = lm;
    // Strict per-slot saturation mask (EXP-109): FTB1 hit + slot ctr saturated + ExTAGE/BackTAGE/SC/ITT saturated
    uint16_t cskip = 0;
    for (int k = 0; k < FTB_SLOTS; k++) {
      const FtbSlot &sl = dec_ent.s[k];
      if (!sl.valid || sl.offset >= FW) continue;
      const pc_t bpc = (sl.offset == 0 && sl.carried)
                           ? (base - SLOT_BYTES)
                           : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
      if (bpc >= bnd) continue;
      bool skip = false;
      if (sl.type == BR_DIRECT) {
        const bool pdir = dirs[k];
        const bool ftb_sat = pdir ? (sl.ctr == 3) : (sl.ctr == 0);
        const auto &am = s2_ah_meta.ex_tage.s[k];
        const bool ex_sat = !eff_ah_v || (
            (am.pred == pdir) &&
            ((am.pcpn >= EX_TN) ||
             ((pdir ? (am.prov_cnt == 7) : (am.prov_cnt == 0)) &&
              ((pdir == am.alt) || (am.prov_u == 3)))));
        const auto &btm = bt_meta_out.s[k];
        const bool bt_sat = !btm.hit || (pdir ? (btm.prov_cnt == 7) : (btm.prov_cnt == 0));
        const bool sp = ((pm >> k) & 1u) != 0;
        const bool lc = ((lm >> k) & 1u) != 0;
        const bool sc_sat = !lc && (sp == pdir);
        const bool lp_sat = !loop_upd_out.t[k].valid;
        skip = ftb_sat && ex_sat && bt_sat && sc_sat && lp_sat;
      } else if (br_ind(sl.type)) {
        const auto &im = s2_ah_meta.itt;
        const bool itt_sat = !eff_ah_v ||
            (im.hit && (im.conf == 3) && (((im.u_mask >> im.hit_k) & 1u) != 0));
        skip = (sl.ctr == 3) && itt_sat;
      } else {
        skip = (sl.ctr == 3);
      }
      if (skip) cskip |= static_cast<uint16_t>(1u << sl.offset);
    }
    can_skip_mask_out = cskip;
    if (!any_flip) return false;

    bool slot_tk[FTB_SLOTS] = {};
    s3_out = MainOutT{};
    eval_ent(base, bnd, dec_ent, true, dirs, itt_hit, itt_tgt, rcnt, rtop, s3_out, slot_tk);
    if (s3_out.taken) {
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (dec_ent.s[k].valid && dec_ent.s[k].offset == s3_out.slot) { s3_out.rvc = dec_ent.s[k].is_rvc; break; }
      }
    }
    for (int i = 0; i < FW; i++) s3_out.dir[i] = false;
    for (int k = 0; k < FTB_SLOTS; k++) {
      const FtbSlot &sl = dec_ent.s[k];
      if (!sl.valid || sl.offset >= FW) continue;
      if (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES >= bnd) continue;
      s3_out.dir[sl.offset] = slot_tk[k];
    }
    return true;
  }

  // Compact 2-Slot uFTB payload builder (retains original slot index k for exact Skew-TAGE alignment,
  // stores 1-bit bias = ctr>=2 normalized as ctr in {0, 2} to match bpu_uftb.sv bit-for-bit!)
  static bool build_uftb_ent(const FtbEnt &src, uint16_t tag, const FtbEnt *existing,
                             bool pref_v, uint8_t pref_off, bool has_taken,
                             FtbEnt &dst, bool &skip_write);

  // FastWarm direct uFTB mirror (cycle-accurate execution uses W0/C0 pre-decoded uftb_step in BPU_pipe.h)
  void mirror_ent_to_ftb0(pc_t base, const FtbEnt &main_ent, bool has_taken,
                          bool pref_v = false, uint8_t pref_off = 0);

  // BTB-X heterogeneous slot upsert:
  //   - slots 0..2: BR_DIRECT only (12-bit signed halfword relative offset from bpc)
  //   - slot 3: tail slot (BR_DIRECT or unconditional jump; 20b + FarHi-16)
  int upsert_branch(pc_t base, FtbEnt &ent, const FtbTrkBr &b, FarAllocPlan &far_plan) const;

  // Used only by FastWarm
  void apply_train_ev(const FtbTrainEv &ev);

  // ---- ZERO-T0-READ 1-Cycle Pure Commit Write Plan (ExTAGE & ITT updates registered 1 cycle -> T2) ----
  struct TageUpdPipe {
    bool valid = false;
    ExTageIdx ix{};
    int slot = 0;
    bool dir = false;
    int base_ctr = 0;
    bool meta_valid = false;
    ExBlockTage::SlotMeta meta{};
  };
  struct IttUpdPipe {
    bool valid = false;
    FtbBlkIdx ix{};
    target_addr_t target = 0;
    BlockItt::Meta meta{};
  };
  struct CommitPlan {
    bool valid = false;
    bool ev_has_taken = false;
    FtbTrainEv ev{};
    bool ftb1_wr = false;
    uint32_t ftb1_s = 0;
    uint16_t ftb1_tag = 0;
    uint8_t ftb1_way = 0;
    FtbEnt ftb1_ent{};
    FarAllocPlan far_alloc{};
    TageUpdPipe tage_upd{};
    IttUpdPipe itt_upd{};
    BackTage::UpdPipe bt_upd{};
    CompactSc::UpdReq sc_upd{};
  };

  void compute_commit_plan(const FtbBlkRec &rc, const FtbTrkBr &b, CommitPlan &p) const;

  void compute_tage_plan(const TageUpdPipe &u, ExBlockTage::WritePlan &wp) const;
  void compute_itt_plan(const IttUpdPipe &u, BlockItt::WritePlan &wp) const;

  void s0_read_set(pc_t base, FtbEnt out_set[FTB_S1_W]) const;
  void s0_read_set_ref(pc_t base, cowref<FtbEnt, FTB_S1_W> &out_ref, uint16_t out_tags[FTB_S1_W]) const {
    const uint32_t s = ftb1_.index(base);
    out_ref.bind(s);
    std::memcpy(out_tags, &ftb1_.tags[s * FTB_S1_W], sizeof(uint16_t) * FTB_S1_W);
  }
  void s1_match_set_ref(pc_t base, const cowref<FtbEnt, FTB_S1_W> &in_ref,
                        const uint16_t in_tags[FTB_S1_W], FtbRaw &r) const {
    r.ftb_hit = false;
    r.ftb_meta.hit = false;
    r.self0_v = false;
    const uint16_t tg = ftb1_.tag(base);
    const int w = simd::find_u16_4(in_tags, tg);
    if (w >= 0) {
      const FtbEnt &hit_ent = in_ref.data(ftb1_.e.data())[w];
      r.ftb_hit = true;
      r.ent = hit_ent;
      r.ftb_meta.hit = true;
      r.ftb_meta.way = static_cast<uint8_t>(w);
      r.ftb_meta.ent = hit_ent;
    }
  }
  void s1_match_set(pc_t base, const FtbEnt in_set[FTB_S1_W], FtbRaw &r) const;

  void apply_ftb1_write(uint32_t s, uint8_t way, const FtbEnt &ent);
  void apply_commit_ftb_meta(const CommitPlan &p);
  void apply_tage_itt_plans(const ExBlockTage::WritePlan &tage_wp, const BlockItt::WritePlan &itt_wp);

  void apply_ftb1_clr_write(uint32_t s, uint16_t tg, uint8_t way, const FtbEnt &ent);
};

}  // namespace bpuf
