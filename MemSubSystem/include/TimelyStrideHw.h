#pragma once
#include "PfStats.h"
#include "config.h"
#include <cstdint>

// ---------------------------------------------------------------------------------------------------------------
// Timely-Berti: Unified Hardware Timely-Stride Engine (dcache_pf_tstride.sv)
//   * Shares BertiHw's latency infrastructure (infl/pfi+LATEFIX/pfl -> registered lat_fb_q), trnq, reqq, xq/xans
//   * Separate 16x4w set-associative UniTab (64 entries, 3-bit Tree-PLRU, invertible RVC XOR hash + 27-bit PC tag)
//   * 4-stage hazard-free pipeline (S1a: 4w PC lookup+PLRU, S1b: stride+EWMA, S2: zero-divider tSteps, S3: HWM+launch)
//   * QOPT: MAX_LA=64, L2_MULT=3 (hi2 = end1 + 2*tSteps*stride)
//   * Streaming 2-slot L1 Near + 2-slot L2 Far burst generators (1 candidate/cycle/channel)
// ---------------------------------------------------------------------------------------------------------------
class TimelyStrideHw {
 public:
  static constexpr int SETS = PF_TS_SETS;
  static constexpr int WAYS = PF_TS_WAYS;
  static constexpr int UNIS = SETS * WAYS;
  static constexpr int DEG_L1 = 4;
  static constexpr int MAX_LA = PF_TS_MAX_LA;
  static constexpr int L2_MULT = PF_TS_L2_MULT;
  static constexpr int STRM_N = 2;
  static constexpr uint32_t CYC_MASK = (1u << 20) - 1u;
  static_assert(SETS == 16 && WAYS == 4, "TimelyStrideHw matches RTL 16x4w set-associative UniTab");

  struct UniE {
    bool v = false;
    uint32_t tag = 0;         // 27b: pc[31:5] (invertible with set = pc[4:1]^pc[8:5] for RVC pc[31:1])
    uint32_t last_vline = 0;
    int8_t stride = 0;        // signed 8b [-64..+64]
    uint8_t conf = 0;         // 3b [0..7]
    uint32_t last_t = 0;      // 20b
    uint16_t per_q4 = 0;      // 12b [0, 4..4095]
    uint16_t lat_ewma = 0;    // 11b [0, 4..1024]
    bool l1_hwm_v = false;
    uint32_t last_l1 = 0;
    bool l2_hwm_v = false;
    uint32_t last_l2 = 0;
  };

  struct Pipe1a {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    uint32_t cyc = 0;
  };

  struct Pipe1 {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    int8_t stride = 0;
    uint16_t lat = 64;   // 11b [8..1024]
    uint16_t per = 64;   // 12b [4..4095]
  };

  struct Pipe2 {
    bool v = false;
    uint8_t idx = 0;
    uint32_t vline = 0;
    uint32_t pline = 0;
    bool vaneg = false;
    int8_t stride = 0;
    uint8_t tsteps = 2;       // 7b [2..64]
    int16_t ts_off = 0;       // 14b signed: tsteps * stride ([-4096..+4096])
    uint8_t pre = 1;          // 3b [1..4]
    int16_t pre_off = 0;      // 10b signed: pre * stride
    uint8_t l2_cap_j = 2;     // 4b [2..8]
    int16_t l2_cold_off = 0;  // 11b signed: l2_cap_j * stride
  };

  struct StreamE {
    uint32_t cur = 0;
    uint32_t end = 0;
    int8_t stride = 0;
    uint32_t trig_vpage = 0;  // 26b: trig_vline[31:6]
    uint32_t trig_ppn = 0;    // 24b: trig_pline[29:6]
    bool vaneg = false;
    uint8_t left = 0;         // 6b [1..32]
  };

  struct StreamPeek {
    bool v = false;
    bool same_page = false;
    uint32_t sp_line = 0;
    uint8_t vcolor = 0;
    uint64_t xp_va = 0;
  };

  struct LatFb {
    bool v = false;
    uint32_t pc = 0;
    uint16_t lat = 0;
  };

  UniE uni[UNIS];
  uint8_t plru[SETS] = {};
  uint16_t lat_avg = 64;
  Pipe1a p1a;
  Pipe1 p1;
  Pipe2 p2;
  StreamE l1_q[STRM_N];
  int l1_head = 0, l1_cnt = 0;
  StreamE l2_q[STRM_N];
  int l2_head = 0, l2_cnt = 0;

  // Diagnostics (PF_STATS=1)
  uint64_t st_trig = 0, st_l1_gen = 0, st_l2_gen = 0, st_tsteps_sum = 0;

  static inline int ts_set_of(uint32_t pc) { return int(((pc >> 1) ^ (pc >> 5)) & (SETS - 1)); }
  static inline uint32_t ts_tag_of(uint32_t pc) { return (pc >> 5) & 0x07FFFFFFu; }

  static inline int plru4_victim(uint8_t p) {
    return int(((p & 1u) << 1) | (((p & 1u) ? (p >> 2) : (p >> 1)) & 1u));
  }
  static inline uint8_t plru4_touch(uint8_t p, int way) {
    uint8_t n = p;
    if (way < 2) {
      n |= 1u;
      if (way == 0) n |= 2u;
      else          n &= uint8_t(~2u);
    } else {
      n &= uint8_t(~1u);
      if (way == 2) n |= 4u;
      else          n &= uint8_t(~4u);
    }
    return n;
  }

  static uint8_t approx_tsteps(uint16_t lat, uint16_t per) {
    // Zero-divider leading-one exponent + 3-bit mantissa 8-entry reciprocal LUT
    static constexpr uint8_t kRecip[8] = {16, 14, 13, 12, 11, 10, 9, 9};
    uint32_t per_ext = (uint32_t(per) << 1);
    int e = 2;
    int m = 0;
    for (int b = 2; b <= 11; b++) {
      if ((per >> b) & 1u) {
        e = b;
        m = int((per_ext >> (b - 2)) & 7u);
      }
    }
    uint32_t prod = uint32_t(lat) * uint32_t(kRecip[m]);
    uint32_t round_mask = (1u << e) - 1u;
    uint32_t t = (prod + round_mask) >> e;
    if (t < 2u) t = 2u;
    if (t > uint32_t(MAX_LA)) t = uint32_t(MAX_LA);
    return uint8_t(t);
  }

  static StreamPeek peek_stream(const StreamE *q, int head, int cnt) {
    StreamPeek r;
    if (cnt == 0) return r;
    const StreamE &s = q[head];
    r.v = true;
    r.same_page = ((s.cur >> 6) == s.trig_vpage);
    r.sp_line = (s.trig_ppn << 6) | (s.cur & 63u);
    r.vcolor = static_cast<uint8_t>(s.trig_vpage & 3u);
    const uint64_t hi = s.vaneg ? ~uint64_t(0x3fffffffffull) : 0ull;
    r.xp_va = hi | (uint64_t(s.cur) << 6);
    return r;
  }

  StreamPeek peek_l1() const { return peek_stream(l1_q, l1_head, l1_cnt); }
  StreamPeek peek_l2() const { return peek_stream(l2_q, l2_head, l2_cnt); }

  // Advance all 4 pipeline stages (S1a->S1b->S2->S3) + latency EWMA + stream queues on clock edge
  // (matches dcache_pf_tstride.sv 16x4w set-assoc + 3b Tree-PLRU + QOPT)
  void step(uint32_t cyc, bool trn_v, uint32_t trn_pc, uint32_t trn_vline, uint32_t trn_pline, bool trn_vaneg,
            const LatFb &lat_fb, bool l1_ack, bool l2_ack) {
    // --- Stage 1a combinational: 16x4w set-assoc PC lookup + 3b Tree-PLRU victim ---
    const int s1a_set = ts_set_of(trn_pc);
    const uint32_t s1a_tag = ts_tag_of(trn_pc);
    const int s1a_base = s1a_set * WAYS;
    int s1a_hit_way = -1;
    int s1a_inv_way = -1;
    for (int w = 0; w < WAYS; ++w) {
      if (uni[s1a_base + w].v) {
        if (s1a_hit_way < 0 && uni[s1a_base + w].tag == s1a_tag) s1a_hit_way = w;
      } else if (s1a_inv_way < 0) {
        s1a_inv_way = w;
      }
    }
    const bool s1a_hit_any = (s1a_hit_way >= 0);
    const int s1a_vic_way = (s1a_inv_way >= 0) ? s1a_inv_way : plru4_victim(plru[s1a_set]);
    const int s1a_way = s1a_hit_any ? s1a_hit_way : s1a_vic_way;
    const int s1a_e = s1a_base + s1a_way;
    const bool s1a_alloc_new = trn_v && !s1a_hit_any;
    Pipe1a next_p1a;
    if (trn_v && s1a_hit_any) {
      next_p1a = {true, uint8_t(s1a_e), trn_vline, trn_pline, trn_vaneg, cyc};
    }

    // --- Stage 1b combinational: stride match + Q4 period EWMA (from registered p1a) ---
    bool s1b_reset_hwm = false;
    bool s1b_step_hit = false;
    bool s1b_per_we = false;
    bool s1b_ignore = false;
    bool s1b_mismatch = false;
    int8_t s1b_new_stride = 0;
    uint8_t s1b_new_conf = 0;
    uint16_t s1b_np = 0;
    Pipe1 next_p1;

    if (p1a.v) {
      const UniE &u = uni[p1a.idx];
      const int32_t d32 = int32_t(p1a.vline - u.last_vline);
      const int32_t s32 = int32_t(u.stride);
      const bool is_k1 = (u.stride != 0) && (d32 == s32);
      const bool is_k2 = (u.stride != 0) && (u.conf >= 2) && (d32 == (s32 << 1));
      const bool is_k3 = (u.stride != 0) && (u.conf >= 2) && (d32 == ((s32 << 1) + s32));
      const bool is_k4 = (u.stride != 0) && (u.conf >= 2) && (d32 == (s32 << 2));
      const bool is_strag = (u.stride != 0) && (u.conf >= 3) && (d32 == -s32 || d32 == -(s32 << 1));
      if (is_k1 || is_k2 || is_k3 || is_k4) {
        s1b_step_hit = true;
        s1b_new_conf = (u.conf < 7) ? uint8_t(u.conf + 1) : uint8_t(7);
        const uint32_t dt = (p1a.cyc - u.last_t) & CYC_MASK;
        uint16_t new_per = u.per_q4;
        if (dt <= 255u) {
          s1b_per_we = true;
          uint32_t sq4 = 0;
          if (is_k1)      sq4 = (dt << 4);
          else if (is_k2) sq4 = (dt << 3);
          else if (is_k3) sq4 = ((dt << 4) + (dt << 2) + dt) >> 2;
          else            sq4 = (dt << 2);
          if (sq4 < 4u) sq4 = 4u;
          if (sq4 > 4095u) sq4 = 4095u;
          uint32_t np = (u.per_q4 == 0) ? sq4 : (uint32_t(u.per_q4) - (uint32_t(u.per_q4) >> 3) + (sq4 >> 3));
          if (np < 4u) np = 4u;
          if (np > 4095u) np = 4095u;
          s1b_np = uint16_t(np);
          new_per = s1b_np;
        }
        if (s1b_new_conf >= 3) {
          uint16_t lat_use = u.lat_ewma ? u.lat_ewma : lat_avg;
          if (lat_use < 8u) lat_use = 8u;
          if (lat_use > 1024u) lat_use = 1024u;
          uint16_t per_use = new_per ? new_per : uint16_t(64);
          if (per_use < 4u) per_use = 4u;
          if (per_use > 4095u) per_use = 4095u;
          next_p1 = {true, p1a.idx, p1a.vline, p1a.pline, p1a.vaneg, u.stride, lat_use, per_use};
        }
      } else if (d32 == 0 || is_strag) {
        s1b_ignore = true;
      } else {
        s1b_mismatch = true;
        s1b_new_conf = (u.conf > 0) ? uint8_t(u.conf - 1) : uint8_t(0);
        if (s1b_new_conf == 0) {
          s1b_reset_hwm = true;
          s1b_new_stride = (d32 >= -64 && d32 <= 64) ? int8_t(d32) : int8_t(0);
        } else {
          s1b_new_stride = u.stride;
        }
      }
    }

    // --- Stage 2 combinational: zero-divider tSteps + stride offsets (from registered p1) ---
    Pipe2 next_p2;
    if (p1.v && !(s1b_reset_hwm && p1.idx == p1a.idx) && !(s1a_alloc_new && p1.idx == uint8_t(s1a_e))) {
      const uint8_t ts = approx_tsteps(p1.lat, p1.per);
      const uint8_t pre = uint8_t((ts - 1u < 4u) ? (ts - 1u) : 4u);
      const uint8_t l2cap = uint8_t((ts < 8u) ? ts : 8u);
      next_p2.v = true;
      next_p2.idx = p1.idx;
      next_p2.vline = p1.vline;
      next_p2.pline = p1.pline;
      next_p2.vaneg = p1.vaneg;
      next_p2.stride = p1.stride;
      next_p2.tsteps = ts;
      next_p2.ts_off = int16_t(int32_t(ts) * int32_t(p1.stride));
      next_p2.pre = pre;
      next_p2.pre_off = int16_t(int32_t(pre) * int32_t(p1.stride));
      next_p2.l2_cap_j = l2cap;
      next_p2.l2_cold_off = int16_t(int32_t(l2cap) * int32_t(p1.stride));
    }

    // --- Stage 3 combinational: HWM check + L1 Near / L2 Far burst launch (from registered p2) ---
    bool l1_launch = false, l2_launch = false;
    StreamE l1_new{}, l2_new{};
    bool s3_upd_l1_hwm = false, s3_upd_l2_hwm = false;
    uint32_t s3_new_l1_hwm = 0, s3_new_l2_hwm = 0;
    const bool s3_act = p2.v && !(s1b_reset_hwm && p2.idx == p1a.idx) && !(s1a_alloc_new && p2.idx == uint8_t(s1a_e));

    if (s3_act) {
      st_trig++;
      st_tsteps_sum += p2.tsteps;
      const int32_t s32 = int32_t(p2.stride);
      const bool s_neg = (p2.stride < 0);
      const uint32_t abs_s = uint32_t(s_neg ? -s32 : s32);
      const int32_t win_lim = int32_t(abs_s << 5); // 32 * |s|
      const uint32_t base1 = p2.vline + uint32_t(int32_t(p2.ts_off));
      const uint32_t end1 = base1 + uint32_t((s32 << 1) + s32); // base1 + 3*s
      const uint32_t hi2 = end1 + uint32_t(int32_t(p2.ts_off) * (L2_MULT - 1)); // L2_MULT=3 -> +2*ts_off

      // L1 Near HWM
      const UniE &u3 = uni[p2.idx];
      const uint32_t lo1 = base1 - uint32_t(s32);
      const int32_t d_lo = s_neg ? int32_t(lo1 - u3.last_l1) : int32_t(u3.last_l1 - lo1);
      const int32_t d_hi = s_neg ? int32_t(end1 - u3.last_l1) : int32_t(u3.last_l1 - end1);
      const bool inWin = u3.l1_hwm_v && (d_lo >= 0) && (d_hi <= win_lim);
      if (inWin) {
        if (d_hi < 0) {
          l1_launch = true;
          l1_new = {u3.last_l1 + uint32_t(s32), end1, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, 8};
          s3_upd_l1_hwm = true;
          s3_new_l1_hwm = end1;
        }
      } else {
        l1_launch = true;
        l1_new = {base1 - uint32_t(int32_t(p2.pre_off)), end1, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg,
                  uint8_t(p2.pre + DEG_L1)};
        s3_upd_l1_hwm = true;
        s3_new_l1_hwm = end1;
      }

      // L2 Far HWM
      const int32_t f_lo = s_neg ? int32_t(end1 - u3.last_l2) : int32_t(u3.last_l2 - end1);
      const int32_t f_hi = s_neg ? int32_t(hi2 - u3.last_l2) : int32_t(u3.last_l2 - hi2);
      const bool fIn = u3.l2_hwm_v && (f_lo >= 0) && (f_hi <= win_lim);
      if (fIn) {
        if (f_hi < 0) {
          l2_launch = true;
          l2_new = {u3.last_l2 + uint32_t(s32), hi2, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, 32};
          s3_upd_l2_hwm = true;
          s3_new_l2_hwm = hi2;
        }
      } else {
        const uint32_t hi2_cold = end1 + uint32_t(int32_t(p2.l2_cold_off));
        l2_launch = true;
        l2_new = {end1 + uint32_t(s32), hi2_cold, p2.stride, p2.vline >> 6, p2.pline >> 6, p2.vaneg, p2.l2_cap_j};
        s3_upd_l2_hwm = true;
        s3_new_l2_hwm = hi2_cold;
      }
    }

    // --- Commit registers (non-blocking order) ---
    // 1. Latency feedback EWMA (from registered lat_fb)
    if (lat_fb.v) {
      uint16_t lc = lat_fb.lat;
      if (lc < 4u) lc = 4u;
      if (lc > 1024u) lc = 1024u;
      uint16_t na = uint16_t(lat_avg - (lat_avg >> 3) + (lc >> 3));
      if (na < 8u) na = 8u;
      lat_avg = na;
      const int fb_base = ts_set_of(lat_fb.pc) * WAYS;
      const uint32_t fb_tag = ts_tag_of(lat_fb.pc);
      for (int w = 0; w < WAYS; ++w) {
        const int i = fb_base + w;
        if (uni[i].v && uni[i].tag == fb_tag) {
          if (uni[i].lat_ewma == 0) uni[i].lat_ewma = lc;
          else uni[i].lat_ewma = uint16_t(uni[i].lat_ewma - (uni[i].lat_ewma >> 2) + (lc >> 2));
        }
      }
    }

    // 2. Stage 3 HWM writeback
    if (s3_upd_l1_hwm) { uni[p2.idx].l1_hwm_v = true; uni[p2.idx].last_l1 = s3_new_l1_hwm; }
    if (s3_upd_l2_hwm) { uni[p2.idx].l2_hwm_v = true; uni[p2.idx].last_l2 = s3_new_l2_hwm; }

    // 3. Stage 1b UniTab commit (overrides S3 HWM on s1b_reset_hwm)
    if (s1b_step_hit) {
      uni[p1a.idx].conf = s1b_new_conf;
      if (s1b_per_we) uni[p1a.idx].per_q4 = s1b_np;
      uni[p1a.idx].last_vline = p1a.vline;
      uni[p1a.idx].last_t = p1a.cyc;
    } else if (s1b_mismatch) {
      uni[p1a.idx].conf = s1b_new_conf;
      uni[p1a.idx].stride = s1b_new_stride;
      if (s1b_reset_hwm) {
        uni[p1a.idx].per_q4 = 0;
        uni[p1a.idx].l1_hwm_v = false;
        uni[p1a.idx].l2_hwm_v = false;
      }
      uni[p1a.idx].last_vline = p1a.vline;
      uni[p1a.idx].last_t = p1a.cyc;
    }
    (void)s1b_ignore;

    // 4. Stage 1a PLRU & alloc commit (overrides lat_ewma/hwm/S1b on s1a_alloc_new)
    if (trn_v) {
      plru[s1a_set] = plru4_touch(plru[s1a_set], s1a_way);
      if (s1a_alloc_new) {
        uni[s1a_e] = UniE{};
        uni[s1a_e].v = true;
        uni[s1a_e].tag = s1a_tag;
        uni[s1a_e].last_vline = trn_vline;
        uni[s1a_e].last_t = cyc;
      }
    }

    // 5. Advance pipeline regs
    p1a = next_p1a;
    p1 = next_p1;
    p2 = next_p2;

    // 6. Update streaming burst queues (step head on ack, then push new launch)
    auto upd_strm = [](StreamE *q, int &head, int &cnt, bool ack, bool launch, const StreamE &ns, uint64_t &stat_gen) {
      if (ack && cnt > 0) {
        stat_gen++;
        StreamE &h = q[head];
        const int32_t s32 = int32_t(h.stride);
        const bool s_neg = (h.stride < 0);
        const uint32_t next_cur = h.cur + uint32_t(s32);
        const bool past_end = s_neg ? (int32_t(next_cur - h.end) < 0) : (int32_t(h.end - next_cur) < 0);
        if (h.left <= 1 || past_end) {
          head = (head + 1) & (STRM_N - 1);
          cnt--;
        } else {
          h.cur = next_cur;
          h.left--;
        }
      }
      if (launch) {
        if (cnt == STRM_N) {
          head = (head + 1) & (STRM_N - 1);
          cnt--;
        }
        q[(head + cnt) & (STRM_N - 1)] = ns;
        cnt++;
      }
    };
    upd_strm(l1_q, l1_head, l1_cnt, l1_ack, l1_launch, l1_new, st_l1_gen);
    upd_strm(l2_q, l2_head, l2_cnt, l2_ack, l2_launch, l2_new, st_l2_gen);
  }
};
