#include "AXI_L3.h"
#include "simd_ops.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace axi_interconnect {

namespace {

inline uint32_t u32_log2(uint32_t v) {
  uint32_t r = 0;
  while (v > 1u) {
    v >>= 1u;
    ++r;
  }
  return r;
}

inline void unpack_beat_256(const sim_ddr::axi_data_t &beat, std::array<uint32_t, 8> &out) {
  for (uint32_t w = 0; w < 8u; ++w) out[w] = axi_compat::get_u32(beat, w);
}

inline sim_ddr::axi_data_t pack_beat_256(const uint32_t *words) {
  sim_ddr::axi_data_t v{};
  for (uint32_t w = 0; w < 8u; ++w) axi_compat::set_u32(v, w, words[w]);
  return v;
}

inline uint32_t unpack_strb_32(const sim_ddr::axi_strb_t &strb) {
  uint32_t mask = 0;
  for (uint32_t b = 0; b < 32u; ++b) {
    if (axi_compat::test_bit(strb, b)) mask |= (1u << b);
  }
  return mask;
}

inline sim_ddr::axi_strb_t pack_strb_32(uint32_t mask) {
  sim_ddr::axi_strb_t s{};
  for (uint32_t b = 0; b < 32u; ++b) {
    if ((mask >> b) & 1u) axi_compat::set_bit(s, b, true);
  }
  return s;
}

} // namespace

// ============================================================================
// Slice Helpers
// ============================================================================

void AXI_L3::Slice::reset(uint32_t slice_id, const AXI_L3Config &cfg) {
  id = slice_id;
  sets = cfg.sets_per_slice();
  ways = cfg.ways;
  const size_t n = size_t(sets) * ways;
  tag.assign(n, 0u);
  valid.assign(n, 0u);
  dirty.assign(n, 0u);
  pf_bit.assign(n, 0u);
  rrpv.assign(n, 3u);
  if (cfg.track_data) {
    data.assign(n, LineData{});
  } else {
    data.clear();
    data.shrink_to_fit();
  }
  psel = 512;
  bip_ctr = 0;
  rd_q.clear();
  wr_q.clear();
  pf_q.clear();
  r_out_q.clear();
  rout_reg_v = false;
  rout_reg = {};
  tag_pipe.clear();
  data_pipe.clear();
  mshr.assign(cfg.mshr_per_slice, MshrEnt{});
  vqd.assign(cfg.vqd_per_slice, VqdEnt{});
  if (cfg.track_data) {
    mshr_data.assign(cfg.mshr_per_slice, LineData{});
    vqd_data.assign(cfg.vqd_per_slice, LineData{});
    snap_mshr_data.assign(cfg.mshr_per_slice, LineData{});
    snap_vqd_data.assign(cfg.vqd_per_slice, LineData{});
  } else {
    mshr_data.clear(); mshr_data.shrink_to_fit();
    vqd_data.clear(); vqd_data.shrink_to_fit();
    snap_mshr_data.clear(); snap_mshr_data.shrink_to_fit();
    snap_vqd_data.clear(); snap_vqd_data.shrink_to_fit();
  }
  tag_wr_busy_q = false;
  tag_rd_hold_q = false;
  data_rd_hold_q = false;
  ev_st_q = EvState::IDLE;
  ev_vqd_slot_q = 0;
  ev_cap1_v_q = false;
  ev_cap1_vqd_slot_q = 0;
  ev_cap2_v_q = false;
  ev_cap2_vqd_slot_q = 0;
  snap_mshr.assign(cfg.mshr_per_slice, MshrEnt{});
  snap_vqd.assign(cfg.vqd_per_slice, VqdEnt{});
  snap_tp.clear();
  snap_tp.reserve(16);
  snap_dp_cnt = 0;
  snap_rout_cnt = 0;
  snap_wr_cnt = 0;
  snap_rd_cnt = 0;
  snap_pf_cnt = 0;
  snap_pf_lines.clear();
  snap_pf_lines.reserve(16);
  snap_wr_lines.clear();
  snap_wr_lines.reserve(16);
  snap_tag_wr_busy = false;
  snap_tag_rd_hold = false;
  snap_s3_stalled = false;
  snap_any_wait_ar = false;
  snap_any_wait_aw = false;
  snap_any_wait_refill = false;
  snap_any_stale_drop = false;
  snap_any_mshr_active = false;
  snap_any_vqd_active = false;
  snap_idle_clean = true;
  snap_mshr_busy_mask = 0;
  snap_vqd_busy_mask = 0;
}

void AXI_L3::Slice::capture_snapshot(bool track_data) {
  bool any_wait_ar = false;
  bool any_wait_refill = false;
  bool any_stale = false;
  uint16_t mshr_mask = 0;
  for (size_t i = 0; i < mshr.size(); ++i) {
    const MshrState st = mshr[i].state;
    if (st != MshrState::FREE || snap_mshr[i].state != MshrState::FREE) {
      snap_mshr[i] = mshr[i];
      if (track_data) snap_mshr_data[i] = mshr_data[i];
    }
    if (st != MshrState::FREE) {
      mshr_mask |= static_cast<uint16_t>(1u << i);
      if (mshr[i].stale_drop) any_stale = true;
      else if (st == MshrState::WAIT_AR) any_wait_ar = true;
      else if (st == MshrState::WAIT_REFILL) any_wait_refill = true;
    }
  }
  snap_mshr_busy_mask = mshr_mask;
  snap_any_wait_ar = any_wait_ar;
  snap_any_wait_refill = any_wait_refill;
  snap_any_stale_drop = any_stale;
  snap_any_mshr_active = (mshr_mask != 0);

  bool any_wait_aw = false;
  uint16_t vqd_mask = 0;
  for (size_t i = 0; i < vqd.size(); ++i) {
    const VqdState st = vqd[i].state;
    if (st != VqdState::FREE || snap_vqd[i].state != VqdState::FREE) {
      snap_vqd[i] = vqd[i];
      if (track_data) snap_vqd_data[i] = vqd_data[i];
    }
    if (st != VqdState::FREE) {
      vqd_mask |= static_cast<uint16_t>(1u << i);
      if (st == VqdState::WAIT_AW) any_wait_aw = true;
    }
  }
  snap_vqd_busy_mask = vqd_mask;
  snap_any_wait_aw = any_wait_aw;
  snap_any_vqd_active = (vqd_mask != 0);

  snap_tp.clear();
  for (const auto &s : tag_pipe) {
    snap_tp.push_back(SnapTpEnt{s.kind, s.mshr_slot, s.addr});
  }
  snap_dp_cnt = uint32_t(data_pipe.size());
  snap_rout_cnt = uint32_t(r_out_q.size());
  snap_wr_cnt = uint32_t(wr_q.size());
  snap_rd_cnt = uint32_t(rd_q.size());
  snap_pf_cnt = uint32_t(pf_q.size());
  if (!snap_pf_lines.empty() || !pf_q.empty()) snap_pf_lines.assign(pf_q.begin(), pf_q.end());
  if (!snap_wr_lines.empty() || !wr_q.empty()) {
    snap_wr_lines.clear();
    for (const auto &w : wr_q) snap_wr_lines.push_back(w.addr & ~63ULL);
  }
  snap_tag_wr_busy = tag_wr_busy_q;
  snap_tag_rd_hold = tag_rd_hold_q;
  bool s3_v = false;
  for (const auto &t : tag_pipe) {
    if (t.delay_left == 0u && t.kind != OpKind::NONE) { s3_v = true; break; }
  }
  snap_s3_stalled = s3_v && (data_rd_hold_q || (ev_st_q != EvState::IDLE) || (tag_wr_busy_q && tag_rd_hold_q));
  snap_idle_clean = (mshr_mask == 0) && (vqd_mask == 0) && tag_pipe.empty() && data_pipe.empty() &&
                    rd_q.empty() && wr_q.empty() && pf_q.empty() && r_out_q.empty() && !rout_reg_v &&
                    !tag_wr_busy_q && !tag_rd_hold_q && !data_rd_hold_q &&
                    ev_st_q == EvState::IDLE && !ev_cap1_v_q && !ev_cap2_v_q;
}

uint32_t AXI_L3::Slice::snap_free_mshr_count() const {
  return uint32_t(snap_mshr.size()) - static_cast<uint32_t>(__builtin_popcount(snap_mshr_busy_mask));
}

uint32_t AXI_L3::Slice::snap_inflight_pf_count() const {
  uint32_t c = 0;
  for (uint32_t bm = snap_mshr_busy_mask; bm; bm &= bm - 1) {
    const auto &m = snap_mshr[__builtin_ctz(bm)];
    if (m.is_pf && m.waiter_cnt == 0 && !m.stale_drop) ++c;
  }
  return c;
}

uint32_t AXI_L3::Slice::snap_free_vqd_count() const {
  return uint32_t(snap_vqd.size()) - static_cast<uint32_t>(__builtin_popcount(snap_vqd_busy_mask));
}

int AXI_L3::Slice::snap_find_free_mshr() const {
  const uint32_t all_m = (1u << snap_mshr.size()) - 1u;
  const uint32_t free_m = all_m & ~uint32_t(snap_mshr_busy_mask);
  return free_m ? __builtin_ctz(free_m) : -1;
}

int AXI_L3::Slice::snap_find_free_vqd() const {
  const uint32_t all_m = (1u << snap_vqd.size()) - 1u;
  const uint32_t free_m = all_m & ~uint32_t(snap_vqd_busy_mask);
  return free_m ? __builtin_ctz(free_m) : -1;
}

int AXI_L3::Slice::snap_find_mshr_by_line(uint64_t line, bool include_stale) const {
  for (uint32_t bm = snap_mshr_busy_mask; bm; bm &= bm - 1) {
    const int i = __builtin_ctz(bm);
    const auto &m = snap_mshr[i];
    if (!include_stale && m.stale_drop) continue;
    if ((m.addr & ~63ULL) == line) return i;
  }
  return -1;
}

bool AXI_L3::Slice::snap_line_in_tag_pipe(uint64_t line) const {
  for (const auto &p : snap_tp) {
    if (p.kind != OpKind::NONE && (p.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::snap_evict_set_haz(uint32_t set, uint32_t set_shift, uint32_t set_mask) const {
  for (const auto &p : snap_tp) {
    if ((p.kind == OpKind::REFILL || p.kind == OpKind::CACHE_WR) &&
        (((p.addr >> set_shift) & set_mask) == set)) {
      return true;
    }
  }
  return false;
}

bool AXI_L3::Slice::snap_line_in_vqd(uint64_t line) const {
  for (uint32_t bm = snap_vqd_busy_mask; bm; bm &= bm - 1) {
    const auto &v = snap_vqd[__builtin_ctz(bm)];
    if ((v.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::snap_line_in_wr_q(uint64_t line) const {
  for (uint64_t ln : snap_wr_lines) {
    if (ln == line) return true;
  }
  return false;
}

uint32_t AXI_L3::Slice::free_mshr_count() const {
  uint32_t c = 0;
  for (const auto &m : mshr) if (m.state == MshrState::FREE) ++c;
  return c;
}

uint32_t AXI_L3::Slice::inflight_pf_count() const {
  uint32_t c = 0;
  for (const auto &m : mshr) {
    if (m.state != MshrState::FREE && m.is_pf && m.waiter_cnt == 0 && !m.stale_drop) ++c;
  }
  return c;
}

uint32_t AXI_L3::Slice::free_vqd_count() const {
  uint32_t c = 0;
  for (const auto &v : vqd) if (v.state == VqdState::FREE) ++c;
  return c;
}

int AXI_L3::Slice::find_free_mshr() const {
  for (size_t i = 0; i < mshr.size(); ++i) {
    if (mshr[i].state == MshrState::FREE) return int(i);
  }
  return -1;
}

int AXI_L3::Slice::find_free_vqd() const {
  for (size_t i = 0; i < vqd.size(); ++i) {
    if (vqd[i].state == VqdState::FREE) return int(i);
  }
  return -1;
}

int AXI_L3::Slice::find_mshr_by_line(uint64_t line, bool include_stale) const {
  for (size_t i = 0; i < mshr.size(); ++i) {
    const auto &m = mshr[i];
    if (m.state == MshrState::FREE) continue;
    if (!include_stale && m.stale_drop) continue;
    if ((m.addr & ~63ULL) == line) return int(i);
  }
  return -1;
}

bool AXI_L3::Slice::line_in_tag_pipe(uint64_t line) const {
  for (const auto &p : tag_pipe) {
    if (p.kind != OpKind::NONE && (p.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::line_in_vqd(uint64_t line) const {
  for (const auto &v : vqd) {
    if (v.state != VqdState::FREE && (v.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::line_in_wr_q(uint64_t line) const {
  for (const auto &w : wr_q) {
    if ((w.addr & ~63ULL) == line) return true;
  }
  return false;
}

// ============================================================================
// Hardware 32-entry 5-bit Tree-PLRU Bidirectional Stream Prefetcher
// ============================================================================

void AXI_L3::StreamPrefetcher::init(const AXI_L3Config &cfg) {
  enabled = cfg.pf_enable;
  degree = cfg.pf_degree > 0 ? cfg.pf_degree : 4u;
  max_dist = cfg.pf_max_dist > 0 ? cfg.pf_max_dist : 16u;
  ram_max_addr = cfg.pf_ram_max_addr;
  plru_bits = 0;
  emit_rr = 0;
  valid_mask = 0;
  pend_mask = 0;
  trn_v_q = false;
  trn_line_q = 0;
  trn_miss_q = false;
  s2_v_q = false;
  s2_hit_any_q = false;
  s2_hit_idx_q = 0;
  s2_hit_pos_q = false;
  s2_step_m_q = 0;
  s2_line_q = 0;
  for (auto &e : ent) e = Ent{};
}

uint32_t AXI_L3::StreamPrefetcher::touch_plru_bits(uint32_t bits, uint32_t idx) {
  uint32_t node = 0;
  for (int lvl = 4; lvl >= 0; --lvl) {
    const uint32_t dir = (idx >> lvl) & 1u;
    if (dir == 0u) bits |= (1u << node);
    else           bits &= ~(1u << node);
    node = (node << 1u) + 1u + dir;
  }
  return bits;
}

uint32_t AXI_L3::StreamPrefetcher::pick_plru() const {
  uint32_t node = 0;
  uint32_t idx = 0;
  for (int lvl = 4; lvl >= 0; --lvl) {
    const uint32_t dir = (plru_bits >> node) & 1u;
    idx = (idx << 1u) | dir;
    node = (node << 1u) + 1u + dir;
  }
  return idx;
}

bool AXI_L3::StreamPrefetcher::check_next_ok(bool in_rng, uint32_t nln, uint32_t last_ln, uint8_t conf) const {
  if (!in_rng) return false;
  const bool page_ok = (conf >= 2u) || ((nln >> 6) == (last_ln >> 6));
  const uint64_t paddr = static_cast<uint64_t>(nln) << 6;
  return page_ok && AXI_L3::is_ram_line_ok(paddr) && (paddr + 64ull <= ram_max_addr);
}

bool AXI_L3::StreamPrefetcher::tick(bool train_v, uint64_t train_addr, bool train_miss, uint64_t &out_addr) {
  if (!enabled) {
    trn_v_q = false;
    trn_line_q = 0;
    trn_miss_q = false;
    s2_v_q = false;
    s2_hit_any_q = false;
    s2_hit_idx_q = 0;
    s2_hit_pos_q = false;
    s2_step_m_q = 0;
    s2_line_q = 0;
    return false;
  }

  // Fast path: nothing pending to emit, no S1/S2 in flight, no new train event
  if (!train_v && !trn_v_q && !s2_v_q && pend_mask == 0u) {
    return false;
  }

  auto target_dist_of = [&](uint8_t conf) -> uint32_t {
    return (conf == 1u) ? 4u : (conf == 2u) ? 8u : max_dist;
  };

  // Step A: Pure-FF eligibility + circular priority pick (iterate only entries with pend_cnt != 0)
  uint32_t kill_pend_mask = 0;
  int win_hi = -1;
  int win_lo = -1;
  for (uint32_t pm = pend_mask; pm; pm &= pm - 1) {
    const uint32_t i = uint32_t(__builtin_ctz(pm));
    const Ent &e = ent[i];
    const uint32_t tdist = target_dist_of(e.conf);
    const bool good = e.next_ok && (uint32_t(e.ahead) <= tdist);
    if (good) {
      if (win_lo < 0) win_lo = int(i);
      if (i >= emit_rr && win_hi < 0) win_hi = int(i);
    } else {
      kill_pend_mask |= (1u << i);
    }
  }
  const int pop_win = (win_hi >= 0) ? win_hi : win_lo;
  const bool cand_v = (pop_win >= 0);
  uint32_t a_next_ln = 0;
  bool a_next_ok = false;
  uint8_t a_ahead = 0;
  uint32_t emit_rr_d = emit_rr;
  if (cand_v) {
    const Ent &we = ent[pop_win];
    out_addr = static_cast<uint64_t>(we.next_line) << 6;
    emit_rr_d = (uint32_t(pop_win) + 1u) % kMaxEntries;
    const int64_t nxt_s = int64_t(we.next_line) + int64_t(we.dir);
    const bool in_rng = (nxt_s >= 0) && (nxt_s < (1ll << PA_LINE_BITS));
    a_next_ln = uint32_t(nxt_s) & PA_LINE_MASK;
    a_next_ok = check_next_ok(in_rng, a_next_ln, we.last_line, we.conf);
    a_ahead = (we.ahead < 31u) ? uint8_t(we.ahead + 1u) : 31u;
  }

  // Step B — Stage S2 (Update): consumes registered s2_*_q, reads pre-step ent[] & plru_bits only
  uint32_t vic_idx = 0;
  uint32_t s2_wr_idx = 0;
  Ent trn_hit_ent{};
  Ent trn_alloc_ent{};
  uint32_t plru_d = plru_bits;

  if (s2_v_q) {
    if (s2_hit_any_q) {
      s2_wr_idx = uint32_t(s2_hit_idx_q);
      assert(ent[s2_hit_idx_q].valid && "StreamPrefetcher: S2 hit entry must remain valid");
      Ent e = ent[s2_hit_idx_q];
      const uint32_t old_pf_ahead = (e.ahead > 0u) ? uint32_t(e.ahead - 1u) : 0u;
      uint32_t cur_ahead = 0;
      if (e.dir == 0) {
        e.dir = s2_hit_pos_q ? 1 : -1;
        e.conf = 1;
        e.last_line = s2_line_q;
        cur_ahead = 0;
        const int64_t nxt_s = int64_t(s2_line_q) + int64_t(e.dir);
        const bool in_rng = (nxt_s >= 0) && (nxt_s < (1ll << PA_LINE_BITS));
        e.next_line = uint32_t(nxt_s) & PA_LINE_MASK;
        e.next_ok = check_next_ok(in_rng, e.next_line, s2_line_q, 1u);
        e.ahead = 1u;
      } else {
        if (e.conf < 3u) e.conf++;
        e.last_line = s2_line_q;
        if (old_pf_ahead > uint32_t(s2_step_m_q)) {
          cur_ahead = old_pf_ahead - uint32_t(s2_step_m_q);
          e.ahead = uint8_t(cur_ahead + 1u);
          e.next_ok = check_next_ok(true, e.next_line, s2_line_q, e.conf) &&
                      ((e.dir > 0) ? (e.next_line > s2_line_q) : (e.next_line < s2_line_q));
        } else {
          cur_ahead = 0;
          const int64_t nxt_s = int64_t(s2_line_q) + int64_t(e.dir);
          const bool in_rng = (nxt_s >= 0) && (nxt_s < (1ll << PA_LINE_BITS));
          e.next_line = uint32_t(nxt_s) & PA_LINE_MASK;
          e.next_ok = check_next_ok(in_rng, e.next_line, s2_line_q, e.conf);
          e.ahead = 1u;
        }
      }
      const uint32_t tdist = target_dist_of(e.conf);
      if (cur_ahead < tdist) {
        const uint32_t room = tdist - cur_ahead;
        const uint32_t add = std::min<uint32_t>(degree, room);
        e.pend_cnt = uint8_t(std::min<uint32_t>(uint32_t(e.pend_cnt) + add, room));
      }
      trn_hit_ent = e;
      plru_d = touch_plru_bits(plru_bits, uint32_t(s2_hit_idx_q));
    } else {
      const uint32_t inv_bits = ~valid_mask;
      vic_idx = inv_bits ? uint32_t(__builtin_ctz(inv_bits)) : pick_plru();
      s2_wr_idx = vic_idx;
      trn_alloc_ent = Ent{true, 0, 0, s2_line_q, s2_line_q, 0, false, 0};
      plru_d = touch_plru_bits(plru_bits, vic_idx);
    }
  }

  // Step B — Stage S1 (Lookup): parallel narrow-delta CAM on registered trn_*_q vs pre-step ent[]
  int s1_hit_idx = -1;
  bool s1_hit_pos = false;
  uint32_t s1_hit_step_m = 0;
  if (trn_v_q) {
    for (uint32_t vm = valid_mask; vm; vm &= vm - 1) {
      const uint32_t i = uint32_t(__builtin_ctz(vm));
      const int64_t diff = int64_t(trn_line_q) - int64_t(ent[i].last_line);
      const bool pos_ok = (diff >= 1) && (diff <= int64_t(max_dist) + 4);
      const bool neg_ok = (diff <= -1) && (-diff <= int64_t(max_dist) + 4);
      bool match = false;
      if (ent[i].dir == 0) {
        match = ((trn_line_q >> 6) == (ent[i].last_line >> 6)) &&
                ((pos_ok && diff <= 4) || (neg_ok && -diff <= 4));
      } else if (ent[i].dir > 0) {
        match = pos_ok;
      } else {
        match = neg_ok;
      }
      if (match) {
        s1_hit_idx = int(i);
        s1_hit_pos = pos_ok;
        s1_hit_step_m = uint32_t(pos_ok ? diff : -diff);
        break;
      }
    }
  }
  const bool s1_hit_any = (s1_hit_idx >= 0);
  const bool s1_haz_same_ent = s2_v_q && s1_hit_any && (uint32_t(s1_hit_idx) == s2_wr_idx);
  const bool s1_haz_same_line = s2_v_q && (trn_line_q == s2_line_q);
  const bool s2_v_d = trn_v_q && (s1_hit_any || trn_miss_q) && !(s1_haz_same_ent || s1_haz_same_line);
  const bool s2_hit_any_d = s1_hit_any;
  const uint8_t s2_hit_idx_d = s1_hit_any ? uint8_t(s1_hit_idx) : 0u;
  const bool s2_hit_pos_d = s1_hit_pos;
  const uint8_t s2_step_m_d = uint8_t(s1_hit_step_m);
  const uint32_t s2_line_d = trn_line_q;

  // Merge Step A and Step B-S2 into ent[] (Step B-S2 wins on collision)
  for (uint32_t km = kill_pend_mask; km; km &= km - 1) {
    const uint32_t i = uint32_t(__builtin_ctz(km));
    ent[i].pend_cnt = 0;
    pend_mask &= ~(1u << i);
  }
  if (cand_v) {
    ent[pop_win].next_line = a_next_ln;
    ent[pop_win].next_ok = a_next_ok;
    ent[pop_win].ahead = a_ahead;
    ent[pop_win].pend_cnt--;
    if (ent[pop_win].pend_cnt == 0) pend_mask &= ~(1u << pop_win);
  }
  if (s2_v_q) {
    if (s2_hit_any_q) {
      ent[s2_hit_idx_q] = trn_hit_ent;
      if (trn_hit_ent.dir != 0 && trn_hit_ent.pend_cnt != 0) pend_mask |= (1u << s2_hit_idx_q);
      else pend_mask &= ~(1u << s2_hit_idx_q);
    } else {
      ent[vic_idx] = trn_alloc_ent;
      valid_mask |= (1u << vic_idx);
      pend_mask &= ~(1u << vic_idx);
    }
  }

  plru_bits = plru_d;
  emit_rr = emit_rr_d;
  s2_v_q = s2_v_d;
  s2_hit_any_q = s2_hit_any_d;
  s2_hit_idx_q = s2_hit_idx_d;
  s2_hit_pos_q = s2_hit_pos_d;
  s2_step_m_q = s2_step_m_d;
  s2_line_q = s2_line_d;
  trn_v_q = train_v;
  trn_line_q = static_cast<uint32_t>((train_addr >> 6) & PA_LINE_MASK);
  trn_miss_q = train_miss;
  return cand_v;
}

// ============================================================================
// SRRIP / DRRIP Replacement & Data Merge Helpers
// ============================================================================

uint32_t AXI_L3::rrip_pick_victim(const Slice &sl, uint32_t set) {
  const size_t base = size_t(set) * sl.ways;
  for (uint32_t w = 0; w < sl.ways; ++w) {
    if (!sl.valid[base + w]) return w;
  }
  uint8_t max_r = 0;
  uint32_t vic = 0;
  for (uint32_t w = 0; w < sl.ways; ++w) {
    if (sl.rrpv[base + w] > max_r) {
      max_r = sl.rrpv[base + w];
      vic = w;
      if (max_r == 3u) break;
    }
  }
  return vic;
}

void AXI_L3::rrip_insert(Slice &sl, uint32_t set, uint32_t way) {
  const size_t base = size_t(set) * sl.ways;
  uint8_t max_r = 0;
  for (uint32_t w = 0; w < sl.ways; ++w) {
    if (sl.rrpv[base + w] > max_r) max_r = sl.rrpv[base + w];
  }
  const uint8_t add = uint8_t(3u - max_r);
  if (add != 0u) {
    for (uint32_t w = 0; w < sl.ways; ++w) {
      sl.rrpv[base + w] = uint8_t(sl.rrpv[base + w] + add);
    }
  }
  uint8_t ins_rrpv = 2u; // SRRIP default
  if (cfg_.use_drrip) {
    // Set-dueling: 32 leader sets per slice (16 SRRIP when lo5 == hi5, 16 BRRIP when lo5 == ~hi5)
    const uint32_t lo5 = set & 0x1fu;
    const uint32_t hi5 = (set >> 5) & 0x1fu;
    const bool srrip_leader = (sl.sets >= 1024u) && (lo5 == hi5);
    const bool brrip_leader = (sl.sets >= 1024u) && (lo5 == (~hi5 & 0x1fu));
    bool use_brrip = false;
    if (srrip_leader) {
      if (sl.psel < 1023u) sl.psel++; // miss in SRRIP leader favors BRRIP
      use_brrip = false;
    } else if (brrip_leader) {
      if (sl.psel > 0u) sl.psel--;    // miss in BRRIP leader favors SRRIP
      use_brrip = true;
    } else {
      use_brrip = (sl.psel >= 512u);
    }
    if (use_brrip) {
      ins_rrpv = (sl.bip_ctr == 0u) ? 2u : 3u;
      sl.bip_ctr = uint8_t((sl.bip_ctr + 1u) & 0x1fu);
    }
  }
  sl.rrpv[base + way] = ins_rrpv;
}

void AXI_L3::merge_line_bytes(LineData &dst, const LineData &src, uint64_t strb) {
  for (uint32_t b = 0; b < 64u; ++b) {
    if (!((strb >> b) & 1ull)) continue;
    const uint32_t w = b >> 2;
    const uint32_t sh = (b & 3u) << 3;
    const uint32_t mask = 0xffu << sh;
    dst[w] = (dst[w] & ~mask) | (src[w] & mask);
  }
}

// ============================================================================
// Configuration & Lifecycle
// ============================================================================

void AXI_L3::set_config(const AXI_L3Config &cfg) {
  cfg_ = cfg;
  enabled_ = cfg_.enable && cfg_.valid();
}

void AXI_L3::init() {
  stats_ = {};
  up_io = {};
  dn_io = {};
  up_ar_q_.clear();
  up_aw_q_.clear();
  up_w_q_.clear();
  up_r_q_.clear();
  up_b_q_.clear();
  dn_ar_ = {};
  dn_wr_ = {};
  dn_ar_rr_ = 0;
  dn_aw_rr_ = 0;
  up_r_rr_ = 0;

  enabled_ = cfg_.enable && cfg_.valid();
  if (!enabled_) {
    slices_.clear();
    return;
  }

  slice_bits_ = u32_log2(cfg_.slices);
  slice_mask_ = cfg_.slices - 1u;
  const uint32_t sets = cfg_.sets_per_slice();
  set_bits_ = u32_log2(sets);
  set_shift_ = 6u + slice_bits_;
  set_mask_ = sets - 1u;
  tag_shift_ = set_shift_ + set_bits_;

  slices_.resize(cfg_.slices);
  for (uint32_t s = 0; s < cfg_.slices; ++s) {
    slices_[s].reset(s, cfg_);
  }
  pf_.init(cfg_);
}

void AXI_L3::warm_access(uint64_t addr, bool is_write) {
  if (!enabled_ || !is_ram_line_ok(addr)) return;
  Slice &sl = slices_[slice_of(addr)];
  const uint32_t set = set_of(addr);
  const uint32_t tag = tag_of(addr);
  const size_t base = size_t(set) * sl.ways;
  for (uint32_t w = 0; w < sl.ways; ++w) {
    if (sl.valid[base + w] && sl.tag[base + w] == tag) {
      sl.rrpv[base + w] = 0u;
      if (is_write) sl.dirty[base + w] = 1u;
      return;
    }
  }
  const uint32_t vic = rrip_pick_victim(sl, set);
  sl.valid[base + vic] = 1u;
  sl.tag[base + vic] = tag;
  sl.dirty[base + vic] = is_write ? 1u : 0u;
  sl.pf_bit[base + vic] = 0u;
  rrip_insert(sl, set, vic);
}

void AXI_L3::print_stats() const {
  if (!enabled_) return;
  const double hr = stats_.rd_access ? (100.0 * double(stats_.rd_hit) / double(stats_.rd_access)) : 0.0;
  std::printf("[L3] %lluMB %uw %us (%s, %s, xor=%d, tag=%u data=%u extra=%u): rd=%llu hit=%llu (%.2f%%) miss=%llu mrg=%llu "
              "| wr=%llu hit=%llu clean_vic=%llu dirty_ev=%llu | pf=%llu useful=%llu late=%llu stale=%llu 1rw_stalls=%llu\n",
              (unsigned long long)(cfg_.size_bytes >> 20), cfg_.ways, cfg_.slices,
              cfg_.use_drrip ? "DRRIP" : "SRRIP",
              cfg_.victim_mode ? "Victim/MostlyExcl" : "NINE",
              cfg_.slice_xor ? 1 : 0,
              cfg_.tag_lat, cfg_.data_lat, cfg_.resp_extra_lat,
              (unsigned long long)stats_.rd_access, (unsigned long long)stats_.rd_hit, hr,
              (unsigned long long)stats_.rd_miss, (unsigned long long)stats_.rd_merge,
              (unsigned long long)stats_.wr_access, (unsigned long long)stats_.wr_hit,
              (unsigned long long)stats_.clean_vic_install, (unsigned long long)stats_.dirty_evicts,
              (unsigned long long)stats_.pf_issued, (unsigned long long)stats_.pf_useful,
              (unsigned long long)stats_.pf_late, (unsigned long long)stats_.pf_stale_drop,
              (unsigned long long)stats_.data_1rw_stalls);
}

void AXI_L3::dump_debug() const {
  std::fprintf(stderr, "[L3-DBG] up(ar=%zu aw=%zu w=%zu r=%zu b=%zu) dn_ar(v=%d s=%u sl=%u a=0x%09llx) dn_wr(act=%d aw=%d w=%d s=%u sl=%u a=0x%09llx)\n",
               up_ar_q_.size(), up_aw_q_.size(), up_w_q_.size(), up_r_q_.size(), up_b_q_.size(),
               (int)dn_ar_.valid, dn_ar_.slice, dn_ar_.slot, (unsigned long long)dn_ar_.addr,
               (int)dn_wr_.act, (int)dn_wr_.aw_done, (int)dn_wr_.w_done, dn_wr_.slice, dn_wr_.slot, (unsigned long long)dn_wr_.addr);
  for (const auto &sl : slices_) {
    std::fprintf(stderr, "  slice[%u] rd_q=%zu wr_q=%zu tp=%zu dp=%zu rout=%zu\n",
                 sl.id, sl.rd_q.size(), sl.wr_q.size(), sl.tag_pipe.size(), sl.data_pipe.size(), sl.r_out_q.size());
    for (size_t i = 0; i < sl.mshr.size(); ++i) {
      const auto &m = sl.mshr[i];
      if (m.state != MshrState::FREE)
        std::fprintf(stderr, "    mshr[%zu] st=%d a=0x%09llx wcnt=%u pf=%d stale=%d\n",
                     i, (int)m.state, (unsigned long long)m.addr, m.waiter_cnt, (int)m.is_pf, (int)m.stale_drop);
    }
    for (size_t i = 0; i < sl.vqd.size(); ++i) {
      const auto &v = sl.vqd[i];
      if (v.state != VqdState::FREE)
        std::fprintf(stderr, "    vqd[%zu] st=%d a=0x%09llx byp=%d\n",
                     i, (int)v.state, (unsigned long long)v.addr, (int)v.is_bypass);
    }
  }
  std::fflush(stderr);
}

// ============================================================================
// Strictly Moore Combinational Outputs
// ============================================================================

void AXI_L3::comb_outputs() {
  up_io.ar.arready = (up_ar_q_.size() < kUpArQDepth);
  up_io.aw.awready = (up_aw_q_.size() < kUpAwQDepth);
  up_io.w.wready   = (up_w_q_.size()  < kUpWQDepth);

  up_io.r.rvalid = !up_r_q_.empty();
  up_io.r.rresp = sim_ddr::AXI_RESP_OKAY;
  if (!up_r_q_.empty()) {
    const UpREnt &r = up_r_q_.front();
    up_io.r.rid = r.id;
    up_io.r.rlast = (r.beat == r.len);
    up_io.r.rdata = cfg_.track_data ? pack_beat_256(&r.data[size_t(r.beat) * 8u]) : sim_ddr::axi_data_t{};
  } else {
    up_io.r.rid = 0;
    up_io.r.rlast = false;
    up_io.r.rdata = sim_ddr::axi_data_t{};
  }

  up_io.b.bvalid = !up_b_q_.empty();
  if (!up_b_q_.empty()) {
    up_io.b.bid = up_b_q_.front().id;
    up_io.b.bresp = up_b_q_.front().resp;
  } else {
    up_io.b.bid = 0;
    up_io.b.bresp = sim_ddr::AXI_RESP_OKAY;
  }

  dn_io.ar.arvalid = dn_ar_.valid;
  dn_io.ar.arid    = dn_ar_.valid ? dn_ar_.id : 0;
  dn_io.ar.araddr  = dn_ar_.valid
                         ? ((dn_ar_.is_bypass && dn_ar_.len == 0u) ? (dn_ar_.addr & ~31ULL) : dn_ar_.addr)
                         : 0;
  dn_io.ar.arlen   = dn_ar_.valid ? dn_ar_.len : 0;
  dn_io.ar.arsize  = sim_ddr::AXI_SIZE_CODE;
  dn_io.ar.arburst = sim_ddr::AXI_BURST_INCR;
  dn_io.r.rready   = true;

  dn_io.aw.awvalid = dn_wr_.act && !dn_wr_.aw_done;
  dn_io.aw.awid    = dn_io.aw.awvalid ? dn_wr_.id : 0;
  dn_io.aw.awaddr  = dn_io.aw.awvalid
                         ? ((dn_wr_.is_bypass && dn_wr_.len == 0u) ? (dn_wr_.addr & ~31ULL) : dn_wr_.addr)
                         : 0;
  dn_io.aw.awlen   = dn_io.aw.awvalid ? dn_wr_.len : 0;
  dn_io.aw.awsize  = sim_ddr::AXI_SIZE_CODE;
  dn_io.aw.awburst = sim_ddr::AXI_BURST_INCR;

  dn_io.w.wvalid = dn_wr_.act && dn_wr_.aw_done && !dn_wr_.w_done;
  if (dn_io.w.wvalid) {
    dn_io.w.wdata = cfg_.track_data ? pack_beat_256(&dn_wr_.data[size_t(dn_wr_.beat) * 8u]) : sim_ddr::axi_data_t{};
    dn_io.w.wstrb = pack_strb_32(uint32_t((dn_wr_.strb >> (dn_wr_.beat * 32u)) & 0xffffffffull));
    dn_io.w.wlast = (dn_wr_.beat == dn_wr_.len);
  } else {
    dn_io.w.wdata = sim_ddr::axi_data_t{};
    dn_io.w.wstrb = sim_ddr::axi_strb_t{};
    dn_io.w.wlast = false;
  }
  dn_io.b.bready = (up_b_q_.size() < kUpBQDepth);
}

// ============================================================================
// Slice Resolve (End of Tag SRAM Latency)
// ============================================================================

void AXI_L3::resolve_slice_op(Slice &sl, PipeEnt &op, bool &next_tag_wr_busy, bool &next_data_rd_hold,
                              EvState &next_ev_st, uint8_t &next_ev_vqd_slot) {
  const uint32_t set = set_of(op.addr);
  const uint32_t tag = tag_of(op.addr);
  const size_t base = size_t(set) * sl.ways;

  int hit_way = -1;
  if (sl.ways == 16) {
    const uint32_t hm = simd::eq_u32_valid_16(&sl.tag[base], &sl.valid[base], tag);
    if (hm) hit_way = __builtin_ctz(hm);
  } else {
    for (uint32_t w = 0; w < sl.ways; ++w) {
      if (sl.valid[base + w] && sl.tag[base + w] == tag) {
        hit_way = int(w);
        break;
      }
    }
  }

  const uint32_t ret_lat = cfg_.data_lat + cfg_.resp_extra_lat;

  switch (op.kind) {
    case OpKind::DEMAND_RD: {
      stats_.rd_access++;
      if (hit_way >= 0) {
        stats_.rd_hit++;
        if ((sl.rrpv[base + hit_way] != 0u) || (sl.pf_bit[base + hit_way] != 0u)) {
          next_tag_wr_busy = true;
        }
        if (cfg_.enforce_1rw_data) next_data_rd_hold = true;
        sl.rrpv[base + hit_way] = 0u;
        if (sl.pf_bit[base + hit_way]) {
          sl.pf_bit[base + hit_way] = 0u;
          stats_.pf_useful++;
        }
        if (!pf_ev_v_) {
          pf_ev_v_ = true;
          pf_ev_addr_ = line_of(op.addr);
          pf_ev_miss_ = false;
        }
        PipeEnt d = op;
        d.resolved = true;
        d.hit = true;
        d.way = uint32_t(hit_way);
        if (cfg_.track_data) d.data = sl.data[base + hit_way];
        d.delay_left = ret_lat > 0 ? (ret_lat - 1u) : 0u;
        sl.data_pipe.push_back(d);
      } else {
        stats_.rd_miss++;
        if (!pf_ev_v_) {
          pf_ev_v_ = true;
          pf_ev_addr_ = line_of(op.addr);
          pf_ev_miss_ = true;
        }
        const int slot = sl.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L3: MSHR credit invariant violated on DEMAND_RD");
        MshrEnt &m = sl.mshr[slot];
        m = MshrEnt{};
        m.state = MshrState::WAIT_AR;
        m.addr = line_of(op.addr);
        m.len = 1u;
        m.is_pf = false;
        m.is_bypass = false;
        m.stale_drop = false;
        m.waiter_cnt = 1u;
        m.waiters[0] = MshrWaiter{op.up_id, op.len, op.addr};
      }
      break;
    }

    case OpKind::BYPASS_RD: {
      stats_.bypass_rd++;
      if (hit_way >= 0) {
        if (cfg_.enforce_1rw_data) next_data_rd_hold = true;
        PipeEnt d = op;
        d.resolved = true;
        d.hit = true;
        d.way = uint32_t(hit_way);
        if (cfg_.track_data) {
          if (op.len == 0u && ((op.addr & 32u) != 0u)) {
            for (uint32_t w = 0; w < 8u; ++w) d.data[w] = sl.data[base + hit_way][w + 8u];
          } else {
            d.data = sl.data[base + hit_way];
          }
        }
        d.delay_left = ret_lat > 0 ? (ret_lat - 1u) : 0u;
        sl.data_pipe.push_back(d);
      } else {
        const int slot = sl.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L3: MSHR credit invariant violated on BYPASS_RD");
        MshrEnt &m = sl.mshr[slot];
        m = MshrEnt{};
        m.state = MshrState::WAIT_AR;
        m.addr = op.addr;
        m.len = op.len;
        m.is_pf = false;
        m.is_bypass = true;
        m.stale_drop = false;
        m.waiter_cnt = 1u;
        m.waiters[0] = MshrWaiter{op.up_id, op.len, op.addr};
      }
      break;
    }

    case OpKind::PREFETCH: {
      if (hit_way >= 0) {
        stats_.pf_hit_drop++;
      } else {
        const int slot = sl.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L3: MSHR credit invariant violated on PREFETCH");
        stats_.pf_issued++;
        MshrEnt &m = sl.mshr[slot];
        m = MshrEnt{};
        m.state = MshrState::WAIT_AR;
        m.addr = line_of(op.addr);
        m.len = 1u;
        m.is_pf = true;
        m.is_bypass = false;
        m.stale_drop = false;
        m.waiter_cnt = 0u;
      }
      break;
    }

    case OpKind::CACHE_WR: {
      stats_.wr_access++;
      next_tag_wr_busy = true;
      const bool clean_vic = op.is_clean_victim;
      if (clean_vic) stats_.clean_vic_install++;
      if (hit_way >= 0) {
        stats_.wr_hit++;
        if (!clean_vic) sl.dirty[base + hit_way] = 1u;
        sl.pf_bit[base + hit_way] = 0u;
        sl.rrpv[base + hit_way] = 0u;
        if (cfg_.track_data && !clean_vic) merge_line_bytes(sl.data[base + hit_way], op.data, op.strb);
      } else {
        stats_.wr_miss++;
        const uint32_t vic = rrip_pick_victim(sl, set);
        if (sl.valid[base + vic] && sl.dirty[base + vic]) {
          const int vslot = sl.snap_find_free_vqd();
          assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on CACHE_WR");
          stats_.dirty_evicts++;
          VqdEnt &v = sl.vqd[vslot];
          v = VqdEnt{};
          if (cfg_.enforce_1rw_data) {
            next_ev_st = EvState::WAIT_RD;
            next_ev_vqd_slot = uint8_t(vslot);
            v.state = VqdState::WAIT_DATA;
          } else {
            v.state = VqdState::WAIT_AW;
          }
          v.addr = addr_of(sl.id, set, sl.tag[base + vic]);
          v.len = 1u;
          v.up_id = 0;
          v.is_bypass = false;
          v.strb = ~0ull;
          if (cfg_.track_data) sl.vqd_data[vslot] = sl.data[base + vic];
        }
        sl.valid[base + vic] = 1u;
        sl.tag[base + vic] = tag;
        sl.dirty[base + vic] = clean_vic ? 0u : 1u;
        sl.pf_bit[base + vic] = 0u;
        if (cfg_.track_data) sl.data[base + vic] = op.data;
        rrip_insert(sl, set, vic);
      }
      break;
    }

    case OpKind::BYPASS_WR: {
      stats_.bypass_wr++;
      if (hit_way >= 0) {
        if (!sl.dirty[base + hit_way]) {
          // P0-3c: Clean bypass write hit -> invalidate Tag entry (0 Data SRAM access, MASK_W=1)
          sl.valid[base + hit_way] = 0u;
          sl.dirty[base + hit_way] = 0u;
          sl.pf_bit[base + hit_way] = 0u;
          sl.rrpv[base + hit_way] = 3u;
          next_tag_wr_busy = true;
        } else {
          // P0-3c: Dirty bypass write hit -> 4-cycle full-line RMW via ev_st_q (MASK_W=1)
          if (cfg_.track_data) {
            if (op.len == 0u && ((op.addr & 32u) != 0u)) {
              LineData shifted{};
              for (uint32_t w = 0; w < 8u; ++w) shifted[w + 8u] = op.data[w];
              const uint64_t s64 = (op.strb & 0xffffffffull) << 32u;
              merge_line_bytes(sl.data[base + hit_way], shifted, s64);
            } else {
              merge_line_bytes(sl.data[base + hit_way], op.data, op.strb);
            }
          }
          if (cfg_.enforce_1rw_data) {
            next_ev_st = EvState::RMW_RD;
          }
        }
      }
      const int vslot = sl.snap_find_free_vqd();
      assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on BYPASS_WR");
      VqdEnt &v = sl.vqd[vslot];
      v = VqdEnt{};
      v.state = VqdState::WAIT_AW;
      v.addr = op.addr;
      v.len = op.len;
      v.up_id = op.up_id;
      v.is_bypass = true;
      v.strb = op.strb;
      if (cfg_.track_data) sl.vqd_data[vslot] = op.data;
      break;
    }

    case OpKind::REFILL: {
      const MshrEnt &mq = sl.snap_mshr[op.mshr_slot];
      assert(mq.state == MshrState::WAIT_REFILL);
      if (mq.stale_drop) {
        stats_.pf_stale_drop++;
        sl.mshr[op.mshr_slot] = MshrEnt{};
        break;
      }
      const bool should_alloc = !mq.is_bypass && (!cfg_.victim_mode || (mq.is_pf && mq.waiter_cnt == 0u));
      if (should_alloc) {
        next_tag_wr_busy = true;
        if (hit_way >= 0) {
          if (!sl.dirty[base + hit_way]) {
            if (cfg_.track_data) sl.data[base + hit_way] = sl.snap_mshr_data[op.mshr_slot];
          }
          sl.rrpv[base + hit_way] = 0u;
        } else {
          const uint32_t vic = rrip_pick_victim(sl, set);
          if (sl.valid[base + vic] && sl.dirty[base + vic]) {
            const int vslot = sl.snap_find_free_vqd();
            assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on REFILL");
            stats_.dirty_evicts++;
            VqdEnt &v = sl.vqd[vslot];
            v = VqdEnt{};
            if (cfg_.enforce_1rw_data) {
              next_ev_st = EvState::WAIT_RD;
              next_ev_vqd_slot = uint8_t(vslot);
              v.state = VqdState::WAIT_DATA;
            } else {
              v.state = VqdState::WAIT_AW;
            }
            v.addr = addr_of(sl.id, set, sl.tag[base + vic]);
            v.len = 1u;
            v.up_id = 0;
            v.is_bypass = false;
            v.strb = ~0ull;
            if (cfg_.track_data) sl.vqd_data[vslot] = sl.data[base + vic];
          }
          sl.valid[base + vic] = 1u;
          sl.tag[base + vic] = tag;
          sl.dirty[base + vic] = 0u;
          sl.pf_bit[base + vic] = (mq.is_pf && mq.waiter_cnt == 0) ? 1u : 0u;
          if (cfg_.track_data) sl.data[base + vic] = sl.snap_mshr_data[op.mshr_slot];
          rrip_insert(sl, set, vic);
        }
      }
      for (uint8_t i = 0; i < mq.waiter_cnt; ++i) {
        UpREnt resp{};
        resp.id = mq.waiters[i].up_id;
        resp.len = mq.waiters[i].len;
        resp.beat = 0u;
        if (cfg_.track_data) resp.data = sl.snap_mshr_data[op.mshr_slot];
        sl.r_out_q.push_back(resp);
      }
      sl.mshr[op.mshr_slot] = MshrEnt{};
      break;
    }

    default:
      break;
  }
}

// ============================================================================
// Slice Pipeline Advance & S0 Arbitration (Wave 1c Decoupled + 2-Cycle Tag/Data)
// ============================================================================

void AXI_L3::step_slice_pipes(Slice &sl) {
  bool next_tag_wr_busy = (sl.snap_tag_wr_busy && sl.snap_tag_rd_hold);
  bool next_data_rd_hold = false;
  EvState next_ev_st = EvState::IDLE;
  uint8_t next_ev_vqd_slot = sl.ev_vqd_slot_q;

  bool next_ev_cap1_v = false;
  uint8_t next_ev_cap1_vqd_slot = sl.ev_vqd_slot_q;
  bool next_ev_cap2_v = sl.ev_cap1_v_q;
  uint8_t next_ev_cap2_vqd_slot = sl.ev_cap1_vqd_slot_q;

  if (sl.ev_cap2_v_q) {
    sl.vqd[sl.ev_cap2_vqd_slot_q].state = VqdState::WAIT_AW;
  }
  if (sl.ev_st_q == EvState::WAIT_RD) {
    next_ev_st = EvState::DO_WR;
  } else if (sl.ev_st_q == EvState::DO_WR) {
    next_ev_cap1_v = true;
    next_ev_st = EvState::IDLE;
  } else if (sl.ev_st_q == EvState::RMW_RD) {
    next_ev_st = EvState::RMW_HOLD;
  } else if (sl.ev_st_q == EvState::RMW_HOLD) {
    next_ev_st = EvState::RMW_CAP;
  } else if (sl.ev_st_q == EvState::RMW_CAP) {
    next_ev_st = EvState::RMW_WR;
  } else if (sl.ev_st_q == EvState::RMW_WR) {
    next_ev_st = EvState::IDLE;
  }

  if (sl.snap_any_stale_drop) {
    auto refill_in_snap_tp = [&](uint8_t slot) {
      for (const auto &p : sl.snap_tp) {
        if (p.kind == OpKind::REFILL && p.mshr_slot == slot) return true;
      }
      return false;
    };
    for (size_t i = 0; i < sl.snap_mshr.size(); ++i) {
      const MshrEnt &mq = sl.snap_mshr[i];
      if (!mq.stale_drop) continue;
      const bool drop_refill = (mq.state == MshrState::WAIT_REFILL) && !refill_in_snap_tp(uint8_t(i));
      const bool drop_wait_ar = (mq.state == MshrState::WAIT_AR) &&
                                !(snap_dn_ar_.valid && snap_dn_ar_.slice == sl.id && snap_dn_ar_.slot == uint8_t(i));
      if (drop_refill || drop_wait_ar) {
        stats_.pf_stale_drop++;
        sl.mshr[i] = MshrEnt{};
      }
    }
  }

  if (!sl.data_pipe.empty()) {
    size_t w = 0;
    for (size_t i = 0; i < sl.data_pipe.size(); ++i) {
      auto &d = sl.data_pipe[i];
      if (d.delay_left == 0u) {
        UpREnt resp{};
        resp.id = d.up_id;
        resp.len = d.len;
        resp.beat = 0u;
        if (cfg_.track_data) resp.data = d.data;
        sl.r_out_q.push_back(resp);
      } else {
        d.delay_left--;
        if (w != i) sl.data_pipe[w] = d;
        ++w;
      }
    }
    sl.data_pipe.resize(w);
  }

  const bool s3_stalled = sl.snap_s3_stalled;
  if (!sl.tag_pipe.empty()) {
    size_t w = 0;
    for (size_t i = 0; i < sl.tag_pipe.size(); ++i) {
      auto &t = sl.tag_pipe[i];
      if (t.delay_left == 0u) {
        if (s3_stalled) {
          stats_.data_1rw_stalls++;
          if (w != i) sl.tag_pipe[w] = t;
          ++w;
        } else {
          resolve_slice_op(sl, t, next_tag_wr_busy, next_data_rd_hold, next_ev_st, next_ev_vqd_slot);
        }
      } else {
        if (!s3_stalled) t.delay_left--;
        if (w != i) sl.tag_pipe[w] = t;
        ++w;
      }
    }
    sl.tag_pipe.resize(w);
  }

  sl.tag_wr_busy_q = next_tag_wr_busy;
  sl.data_rd_hold_q = next_data_rd_hold;
  sl.ev_st_q = next_ev_st;
  sl.ev_vqd_slot_q = next_ev_vqd_slot;
  sl.ev_cap1_v_q = next_ev_cap1_v;
  sl.ev_cap1_vqd_slot_q = next_ev_cap1_vqd_slot;
  sl.ev_cap2_v_q = next_ev_cap2_v;
  sl.ev_cap2_vqd_slot_q = next_ev_cap2_vqd_slot;
}

void AXI_L3::step_slice_s0(Slice &sl) {
  sl.tag_rd_hold_q = false;
  const bool tag_avail = !sl.snap_s3_stalled && !sl.snap_tag_wr_busy && !sl.snap_tag_rd_hold;
  if (!tag_avail) return;

  uint32_t tp_mshr = 0, tp_pf = 0, tp_vqd = 0, tp_rout = 0;
  for (const auto &p : sl.snap_tp) {
    if (p.kind == OpKind::DEMAND_RD || p.kind == OpKind::BYPASS_RD) {
      ++tp_mshr;
      ++tp_rout;
    } else if (p.kind == OpKind::PREFETCH) {
      ++tp_mshr;
      ++tp_pf;
    } else if (p.kind == OpKind::CACHE_WR || p.kind == OpKind::BYPASS_WR) {
      ++tp_vqd;
    } else if (p.kind == OpKind::REFILL) {
      const MshrEnt &m = sl.snap_mshr[p.mshr_slot];
      if (!m.stale_drop && !m.is_bypass) ++tp_vqd;
      tp_rout += m.waiter_cnt;
    }
  }
  const uint32_t dp_rout = sl.snap_dp_cnt;
  const uint32_t free_mshr = sl.snap_free_mshr_count();
  const uint32_t free_vqd = sl.snap_free_vqd_count();
  const uint32_t avail_mshr = (free_mshr > tp_mshr) ? (free_mshr - tp_mshr) : 0u;
  const uint32_t avail_vqd  = (free_vqd  > tp_vqd)  ? (free_vqd  - tp_vqd)  : 0u;
  const uint32_t used_rout  = sl.snap_rout_cnt + dp_rout + tp_rout;
  const uint32_t avail_rout = (kSliceROutQDepth > used_rout) ? (kSliceROutQDepth - used_rout) : 0u;

  auto refill_in_tp = [&](uint8_t slot) {
    for (const auto &p : sl.snap_tp) {
      if (p.kind == OpKind::REFILL && p.mshr_slot == slot) return true;
    }
    return false;
  };

  // Priority 1: Refill (including BYPASS_RD routed through S0->S1->S2->S3)
  for (size_t i = 0; i < sl.snap_mshr.size(); ++i) {
    const MshrEnt &m = sl.snap_mshr[i];
    if (m.state != MshrState::WAIT_REFILL || m.stale_drop) continue;
    if (refill_in_tp(uint8_t(i))) continue;
    const uint64_t line = line_of(m.addr);
    if (m.is_bypass) {
      if (avail_rout < m.waiter_cnt) continue;
    } else {
      if (sl.snap_line_in_tag_pipe(line)) continue;
      if (avail_vqd < 1u || avail_rout < m.waiter_cnt) continue;
    }
    PipeEnt op{};
    op.kind = OpKind::REFILL;
    op.addr = m.addr;
    op.mshr_slot = uint8_t(i);
    op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
    sl.tag_pipe.push_back(op);
    if (!m.is_bypass) sl.tag_rd_hold_q = true;
    return;
  }

  // Priority 2: L2 Writeback / Clean Victim / Bypass Write
  if (sl.snap_wr_cnt != 0u) {
    const SliceWrReq &w = sl.wr_q.front();
    const uint64_t line = line_of(w.addr);
    const uint32_t wset = set_of(w.addr);
    bool blocked = sl.snap_line_in_tag_pipe(line) || sl.snap_line_in_vqd(line) || (avail_vqd < 1u) ||
                   (!w.is_bypass && sl.snap_evict_set_haz(wset, set_shift_, set_mask_));
    int mark_stale_ms = -1;
    if (!blocked) {
      const int ms = sl.snap_find_mshr_by_line(line, false);
      if (ms >= 0) {
        const MshrEnt &mq = sl.snap_mshr[ms];
        if (!w.is_bypass && mq.is_pf && mq.waiter_cnt == 0u) {
          mark_stale_ms = ms;
        } else {
          blocked = true;
        }
      }
    }
    if (!blocked) {
      if (mark_stale_ms >= 0) {
        sl.mshr[mark_stale_ms].stale_drop = true;
      }
      PipeEnt op{};
      op.kind = w.is_bypass ? OpKind::BYPASS_WR : OpKind::CACHE_WR;
      op.addr = w.addr;
      op.up_id = w.up_id;
      op.len = w.len;
      op.is_clean_victim = w.is_clean_victim;
      op.strb = w.strb;
      if (cfg_.track_data) op.data = w.data;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      sl.tag_pipe.push_back(op);
      sl.wr_q.pop_front();
      sl.tag_rd_hold_q = true;
      return;
    }
  }

  // Priority 3: Demand Read / Bypass Read
  if (sl.snap_rd_cnt != 0u) {
    const SliceRdReq &r = sl.rd_q.front();
    const uint64_t line = line_of(r.addr);
    const uint32_t rset = set_of(r.addr);
    const bool haz = sl.snap_line_in_wr_q(line) || sl.snap_line_in_tag_pipe(line) ||
                     sl.snap_line_in_vqd(line) || sl.snap_evict_set_haz(rset, set_shift_, set_mask_);
    if (!haz) {
      const int ms = sl.snap_find_mshr_by_line(line, false);
      if (ms >= 0) {
        const MshrEnt &mq = sl.snap_mshr[ms];
        if (!r.is_bypass && !mq.is_bypass && mq.waiter_cnt < kMaxWaiters && !refill_in_tp(uint8_t(ms))) {
          MshrEnt &m = sl.mshr[ms];
          stats_.rd_access++;
          stats_.rd_merge++;
          if (mq.is_pf && mq.waiter_cnt == 0u) {
            stats_.pf_late++;
            m.is_pf = false;
          }
          m.waiters[mq.waiter_cnt] = MshrWaiter{r.up_id, r.len, r.addr};
          m.waiter_cnt = uint8_t(mq.waiter_cnt + 1u);
          if (!pf_ev_v_) {
            pf_ev_v_ = true;
            pf_ev_addr_ = line;
            pf_ev_miss_ = true;
          }
          sl.rd_q.pop_front();
          return;
        }
      } else if (avail_mshr >= 1u && avail_rout >= 1u) {
        PipeEnt op{};
        op.kind = r.is_bypass ? OpKind::BYPASS_RD : OpKind::DEMAND_RD;
        op.addr = r.addr;
        op.up_id = r.up_id;
        op.len = r.len;
        op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
        sl.tag_pipe.push_back(op);
        sl.rd_q.pop_front();
        sl.tag_rd_hold_q = true;
        return;
      }
    }
  }

  // Priority 4: Hardware Stream Prefetch
  if (sl.snap_pf_cnt != 0u && sl.snap_rd_cnt == 0u && sl.snap_wr_cnt == 0u) {
    const uint64_t addr = sl.pf_q.front();
    const uint64_t line = line_of(addr);
    const uint32_t pset = set_of(addr);
    if (sl.snap_line_in_tag_pipe(line) || sl.snap_line_in_vqd(line) || sl.snap_find_mshr_by_line(line, true) >= 0) {
      sl.pf_q.pop_front();
      return;
    }
    const uint32_t pf_inflight = sl.snap_inflight_pf_count() + tp_pf;
    if (!sl.snap_evict_set_haz(pset, set_shift_, set_mask_) &&
        avail_mshr > cfg_.pf_res_mshr && pf_inflight < cfg_.pf_max_inflight) {
      PipeEnt op{};
      op.kind = OpKind::PREFETCH;
      op.addr = addr;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      sl.tag_pipe.push_back(op);
      sl.pf_q.pop_front();
      sl.tag_rd_hold_q = true;
      return;
    }
  }
}

// ============================================================================
// Upstream Ingress / Egress & Downstream DDR Channel Stepping
// ============================================================================

void AXI_L3::step_upstream_ingress() {
  const bool ar_hs = up_io.ar.arvalid && (up_ar_q_.size() < kUpArQDepth);
  const bool aw_hs = up_io.aw.awvalid && (up_aw_q_.size() < kUpAwQDepth);
  const bool w_hs  = up_io.w.wvalid   && (up_w_q_.size()  < kUpWQDepth);

  // P0-3b: Strictly registered l3_cache -> l3_slice ingress (dispatch previously queued entries first)
  if (!up_aw_q_.empty()) {
    const UpAwEnt &aw = up_aw_q_.front();
    const uint32_t need_beats = uint32_t(aw.len) + 1u;
    if (up_w_q_.size() >= need_beats) {
      Slice &sl = slices_[slice_of(aw.addr)];
      uint64_t strb64 = 0;
      LineData wline{};
      for (uint32_t b = 0; b < need_beats && b < 2u; ++b) {
        strb64 |= uint64_t(up_w_q_[b].strb) << (b * 32u);
        if (cfg_.track_data) {
          for (uint32_t w = 0; w < 8u; ++w) wline[b * 8u + w] = up_w_q_[b].data[w];
        }
      }
      const bool full_cacheable =
          (aw.len == 1u) && ((aw.addr & 63u) == 0u) && (strb64 == ~0ull) && is_ram_line_ok(aw.addr);
      const bool can_push_wr = sl.snap_wr_cnt < kSliceWrQDepth;
      const bool can_post_b  = !full_cacheable || (up_b_q_.size() < kUpBQDepth);
      if (can_push_wr && can_post_b) {
        SliceWrReq req{};
        req.addr = aw.addr;
        req.up_id = aw.id;
        req.len = aw.len;
        req.is_bypass = !full_cacheable;
        req.is_clean_victim = full_cacheable && aw.is_clean_victim;
        req.strb = strb64;
        if (cfg_.track_data) req.data = wline;
        sl.wr_q.push_back(req);
        if (full_cacheable) {
          up_b_q_.push_back(UpBEnt{aw.id, sim_ddr::AXI_RESP_OKAY});
        }
        up_aw_q_.pop_front();
        for (uint32_t b = 0; b < need_beats; ++b) up_w_q_.pop_front();
      }
    }
  }

  if (!up_ar_q_.empty()) {
    const UpArEnt &ar = up_ar_q_.front();
    const uint64_t line = line_of(ar.addr);
    bool aw_haz = false;
    for (const auto &aw : up_aw_q_) {
      if (line_of(aw.addr) == line) { aw_haz = true; break; }
    }
    Slice &sl = slices_[slice_of(ar.addr)];
    if (!aw_haz && sl.snap_rd_cnt < kSliceRdQDepth) {
      sl.rd_q.push_back(SliceRdReq{ar.addr, ar.id, ar.len, ar.is_bypass});
      up_ar_q_.pop_front();
    }
  }

  // Enqueue newly accepted AR/AW/W beats after dispatch (available next cycle, no empty-queue bypass)
  if (ar_hs) {
    UpArEnt e{};
    e.id = uint8_t(up_io.ar.arid);
    e.addr = uint64_t(up_io.ar.araddr);
    e.len = uint8_t(up_io.ar.arlen);
    e.size = uint8_t(up_io.ar.arsize);
    const bool cacheable = (e.len == 1u) && ((e.addr & 63u) == 0u) && is_ram_line_ok(e.addr);
    e.is_bypass = !cacheable;
    up_ar_q_.push_back(e);
  }
  if (aw_hs) {
    UpAwEnt e{};
    const uint8_t raw_id = uint8_t(up_io.aw.awid);
    e.id = raw_id; // preserve full ID for upstream B response (L2 strips bit 6)
    e.is_clean_victim = ((raw_id & kAxiCleanVictimIdBit) != 0u);
    e.addr = uint64_t(up_io.aw.awaddr);
    e.len = uint8_t(up_io.aw.awlen);
    e.size = uint8_t(up_io.aw.awsize);
    up_aw_q_.push_back(e);
  }
  if (w_hs) {
    UpWBeat wb{};
    if (cfg_.track_data) unpack_beat_256(up_io.w.wdata, wb.data);
    wb.strb = unpack_strb_32(up_io.w.wstrb);
    wb.last = bool(up_io.w.wlast);
    up_w_q_.push_back(wb);
  }

  uint64_t pf_addr = 0;
  if (pf_.tick(pf_ev_v_, pf_ev_addr_, pf_ev_miss_, pf_addr)) {
    Slice &sl = slices_[slice_of(pf_addr)];
    if (sl.snap_pf_cnt < cfg_.pf_q_depth) {
      bool dup = false;
      for (uint64_t a : sl.snap_pf_lines) if (a == pf_addr) { dup = true; break; }
      if (!dup) {
        sl.pf_q.push_back(pf_addr);
        stats_.pf_gen++;
      }
    }
  }
}

void AXI_L3::step_upstream_egress() {
  if (!up_r_q_.empty() && up_io.r.rready) {
    UpREnt &r = up_r_q_.front();
    if (r.beat == r.len) up_r_q_.pop_front();
    else                 r.beat++;
  }
  if (!up_b_q_.empty() && up_io.b.bready) {
    up_b_q_.pop_front();
  }

  // P0-3b: 1-cycle Register Slice on l3_slice -> l3_cache response path:
  // Drain from per-slice rout_reg -> up_r_q_, then refill empty rout_reg from slice r_out_q.
  if (up_r_q_.size() < kUpRQDepth) {
    for (uint32_t k = 0; k < cfg_.slices; ++k) {
      const uint32_t s = (up_r_rr_ + k) % cfg_.slices;
      if (slices_[s].rout_reg_v) {
        up_r_q_.push_back(slices_[s].rout_reg);
        slices_[s].rout_reg_v = false;
        up_r_rr_ = (s + 1u) % cfg_.slices;
        break;
      }
    }
  }
  for (uint32_t s = 0; s < cfg_.slices; ++s) {
    if (!slices_[s].rout_reg_v && !slices_[s].r_out_q.empty()) {
      slices_[s].rout_reg = slices_[s].r_out_q.front();
      slices_[s].rout_reg_v = true;
      slices_[s].r_out_q.pop_front();
    }
  }
}

void AXI_L3::step_downstream() {
  if (dn_ar_.valid && dn_io.ar.arready) {
    MshrEnt &m = slices_[dn_ar_.slice].mshr[dn_ar_.slot];
    if (m.state == MshrState::WAIT_AR) {
      m.state = MshrState::WAIT_R;
      m.beats_done = 0u;
    }
    dn_ar_.valid = false;
  }

  if (dn_io.r.rvalid) {
    const uint8_t rid = uint8_t(dn_io.r.rid);
    const uint32_t s = (rid >> 4) & 0x3u;
    const uint32_t slot = rid & 0x0fu;
    assert(s < cfg_.slices && slot < slices_[s].mshr.size());
    MshrEnt &m = slices_[s].mshr[slot];
    assert(m.state == MshrState::WAIT_R);
    if (cfg_.track_data && m.beats_done < 2u) {
      std::array<uint32_t, 8> beat{};
      unpack_beat_256(dn_io.r.rdata, beat);
      for (uint32_t w = 0; w < 8u; ++w) slices_[s].mshr_data[slot][size_t(m.beats_done) * 8u + w] = beat[w];
    }
    m.beats_done++;
    if (dn_io.r.rlast || m.beats_done > m.len) {
      m.state = MshrState::WAIT_REFILL;
    }
  }

  if (dn_wr_.act) {
    if (!dn_wr_.aw_done && dn_io.aw.awready) {
      dn_wr_.aw_done = true;
    } else if (dn_wr_.aw_done && !dn_wr_.w_done && dn_io.w.wready) {
      if (dn_wr_.beat == dn_wr_.len) {
        dn_wr_.w_done = true;
        slices_[dn_wr_.slice].vqd[dn_wr_.slot].state = VqdState::WAIT_B;
        dn_wr_.act = false;
      } else {
        dn_wr_.beat++;
      }
    }
  }

  if (dn_io.b.bvalid && dn_io.b.bready) {
    const uint8_t bid = uint8_t(dn_io.b.bid);
    const uint32_t s = (bid >> 4) & 0x3u;
    const uint32_t slot = bid & 0x0fu;
    assert(s < cfg_.slices && slot < slices_[s].vqd.size());
    VqdEnt &v = slices_[s].vqd[slot];
    assert(v.state == VqdState::WAIT_B);
    if (v.is_bypass) {
      up_b_q_.push_back(UpBEnt{v.up_id, uint8_t(dn_io.b.bresp)});
    }
    v = VqdEnt{};
  }

  if (!dn_ar_.valid) {
    bool any_ar = false;
    for (const auto &sl : slices_) if (sl.snap_any_wait_ar) { any_ar = true; break; }
    if (any_ar) {
      const bool ar_just_hs = snap_dn_ar_.valid && dn_io.ar.arready;
      auto try_pick_ar = [&](bool want_pf) -> bool {
        for (uint32_t k = 0; k < cfg_.slices; ++k) {
          const uint32_t s = (dn_ar_rr_ + k) % cfg_.slices;
          Slice &sl = slices_[s];
          if (!sl.snap_any_wait_ar) continue;
          for (size_t i = 0; i < sl.snap_mshr.size(); ++i) {
            const MshrEnt &m = sl.snap_mshr[i];
            if (m.state != MshrState::WAIT_AR || m.stale_drop) continue;
            if (ar_just_hs && snap_dn_ar_.slice == uint8_t(s) && snap_dn_ar_.slot == uint8_t(i)) continue;
            const bool is_pure_pf = (m.is_pf && m.waiter_cnt == 0u);
            if (is_pure_pf != want_pf) continue;
            if (sl.snap_line_in_vqd(line_of(m.addr))) continue;
            dn_ar_.valid = true;
            dn_ar_.slice = uint8_t(s);
            dn_ar_.slot = uint8_t(i);
            dn_ar_.id = uint8_t((s << 4) | i);
            dn_ar_.addr = m.addr;
            dn_ar_.len = m.len;
            dn_ar_.is_bypass = m.is_bypass;
            dn_ar_rr_ = (s + 1u) % cfg_.slices;
            return true;
          }
        }
        return false;
      };
      if (!try_pick_ar(false)) try_pick_ar(true);
    }
  }

  if (!dn_wr_.act) {
    bool any_aw = false;
    for (const auto &sl : slices_) if (sl.snap_any_wait_aw) { any_aw = true; break; }
    if (any_aw) {
      const bool w_just_last = snap_dn_wr_.act && snap_dn_wr_.aw_done && !snap_dn_wr_.w_done &&
                               dn_io.w.wready && (snap_dn_wr_.beat == snap_dn_wr_.len);
      for (uint32_t k = 0; k < cfg_.slices; ++k) {
        const uint32_t s = (dn_aw_rr_ + k) % cfg_.slices;
        Slice &sl = slices_[s];
        if (!sl.snap_any_wait_aw) continue;
        for (size_t i = 0; i < sl.snap_vqd.size(); ++i) {
          const VqdEnt &v = sl.snap_vqd[i];
          if (v.state != VqdState::WAIT_AW) continue;
          if (w_just_last && snap_dn_wr_.slice == uint8_t(s) && snap_dn_wr_.slot == uint8_t(i)) continue;
          const int ms = sl.snap_find_mshr_by_line(line_of(v.addr), true);
          if (ms >= 0 && sl.snap_mshr[ms].state != MshrState::WAIT_AR) continue;
          dn_wr_.act = true;
          dn_wr_.aw_done = false;
          dn_wr_.w_done = false;
          dn_wr_.slice = uint8_t(s);
          dn_wr_.slot = uint8_t(i);
          dn_wr_.id = uint8_t((s << 4) | i);
          dn_wr_.addr = v.addr;
          dn_wr_.len = v.len;
          dn_wr_.beat = 0u;
          dn_wr_.is_bypass = v.is_bypass;
          dn_wr_.strb = v.strb;
          if (cfg_.track_data) dn_wr_.data = sl.snap_vqd_data[i];
          dn_aw_rr_ = (s + 1u) % cfg_.slices;
          return;
        }
      }
    }
  }
}

// ============================================================================
// Clock Edge Update (seq)
// ============================================================================

void AXI_L3::seq() {
  if (!enabled_) return;
  if (all_slices_idle_ && up_ar_q_.empty() && up_aw_q_.empty() && up_w_q_.empty() &&
      up_r_q_.empty() && up_b_q_.empty() && !dn_ar_.valid && !dn_wr_.act &&
      !up_io.ar.arvalid && !up_io.aw.awvalid && !up_io.w.wvalid &&
      !dn_io.r.rvalid && !dn_io.b.bvalid && pf_.is_idle()) {
    return;
  }
  pf_ev_v_ = false;
  pf_ev_addr_ = 0;
  pf_ev_miss_ = false;
  snap_dn_ar_ = dn_ar_;
  snap_dn_wr_ = dn_wr_;
  bool all_slices_idle = true;
  for (auto &sl : slices_) {
    if (!(sl.snap_idle_clean && sl.rd_q.empty() && sl.wr_q.empty() && sl.pf_q.empty())) {
      sl.capture_snapshot(cfg_.track_data);
    }
    if (!sl.snap_idle_clean) all_slices_idle = false;
  }
  if (all_slices_idle && up_ar_q_.empty() && up_aw_q_.empty() && up_w_q_.empty() &&
      up_r_q_.empty() && up_b_q_.empty() && !dn_ar_.valid && !dn_wr_.act &&
      !up_io.ar.arvalid && !up_io.aw.awvalid && !up_io.w.wvalid &&
      !dn_io.r.rvalid && !dn_io.b.bvalid && pf_.is_idle()) {
    all_slices_idle_ = true;
    return;
  }
  all_slices_idle_ = false;
  step_upstream_egress();
  step_downstream();
  for (auto &sl : slices_) {
    if (!sl.tag_pipe.empty() || !sl.data_pipe.empty() || sl.tag_wr_busy_q || sl.data_rd_hold_q ||
        sl.ev_st_q != EvState::IDLE || sl.ev_cap1_v_q || sl.ev_cap2_v_q || sl.snap_any_stale_drop) {
      step_slice_pipes(sl);
    }
  }
  for (auto &sl : slices_) {
    if (sl.snap_any_wait_refill || sl.snap_wr_cnt != 0u || sl.snap_rd_cnt != 0u || sl.snap_pf_cnt != 0u) {
      step_slice_s0(sl);
    } else {
      sl.tag_rd_hold_q = false;
    }
  }
  step_upstream_ingress();
}

} // namespace axi_interconnect
