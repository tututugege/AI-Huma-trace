#include "AXI_L2.h"
#include "simd_ops.h"
#include <algorithm>
#include <cassert>
#include <cstdio>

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

inline sim_ddr::axi_data_t pack_u32_beat(uint32_t w0) {
  sim_ddr::axi_data_t v{};
  axi_compat::set_u32(v, 0, w0);
  return v;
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
// Bank Helpers
// ============================================================================

void AXI_L2::Bank::reset(uint32_t bank_id, const AXI_L2Config &cfg) {
  if (cfg.mshr_per_bank > 64 || cfg.vqd_per_bank > 64) {
    std::fprintf(stderr, "AXI_L2::Bank::reset: mshr_per_bank (%u) and vqd_per_bank (%u) must be <= 64 (64-bit bitmask)\n",
                 cfg.mshr_per_bank, cfg.vqd_per_bank);
    std::abort();
  }
  id = bank_id;
  sets = cfg.sets_per_bank();
  ways = cfg.ways;
  const size_t n = size_t(sets) * ways;
  tag.assign(n, 0u);
  valid.assign(n, 0u);
  dirty.assign(n, 0u);
  pf_bit.assign(n, 0u);
  pf_src_bingo.assign(n, 0u);
  rrpv.assign(n, 3u);
  ptw_q.clear();
  rd_q.clear();
  wr_q.clear();
  pf_q.clear();
  r_out_q.clear();
  tag_pipe.clear();
  data_pipe.clear();
  mshr.assign(cfg.mshr_per_bank, MshrEnt{});
  vqd.assign(cfg.vqd_per_bank, VqdEnt{});
  tag_wr_busy_q = false;
  data_rd_hold_q = false;
  ev_st_q = EvState::IDLE;
  ev_vqd_slot_q = 0;
  snap_mshr.assign(cfg.mshr_per_bank, MshrEnt{});
  snap_vqd.assign(cfg.vqd_per_bank, VqdEnt{});
  snap_tp.clear();
  snap_dp_cnt = 0;
  snap_mshr_busy_mask = 0;
  snap_vqd_busy_mask = 0;
  snap_rout_cnt = 0;
  snap_wr_cnt = 0;
  snap_ptw_cnt = 0;
  snap_rd_cnt = 0;
  snap_pf_cnt = 0;
  snap_pf_lines.clear();
  snap_wr_lines.clear();
  snap_tag_wr_busy = false;
  snap_s2_stalled = false;
  snap_any_wait_ar = false;
  snap_any_wait_aw = false;
  snap_any_wait_refill = false;
  snap_any_stale_drop = false;
  snap_any_mshr_active = false;
  snap_any_vqd_active = false;
  snap_idle_clean = true;
}

void AXI_L2::Bank::capture_snapshot(uint32_t /*set_shift*/, uint32_t /*set_mask*/) {
  bool any_wait_ar = false;
  bool any_wait_refill = false;
  bool any_stale = false;
  uint64_t mshr_bm = 0;
  for (size_t i = 0; i < mshr.size(); ++i) {
    const MshrState st = mshr[i].state;
    if (st != MshrState::FREE || snap_mshr[i].state != MshrState::FREE) {
      snap_mshr[i] = mshr[i];
    }
    if (st != MshrState::FREE) {
      mshr_bm |= (1ull << i);
      if (mshr[i].stale_drop) any_stale = true;
      else if (st == MshrState::WAIT_AR) any_wait_ar = true;
      else if (st == MshrState::WAIT_REFILL) any_wait_refill = true;
    }
  }
  snap_mshr_busy_mask = mshr_bm;
  snap_any_wait_ar = any_wait_ar;
  snap_any_wait_refill = any_wait_refill;
  snap_any_stale_drop = any_stale;
  snap_any_mshr_active = (mshr_bm != 0);

  bool any_wait_aw = false;
  uint64_t vqd_bm = 0;
  for (size_t i = 0; i < vqd.size(); ++i) {
    const VqdState st = vqd[i].state;
    if (st != VqdState::FREE || snap_vqd[i].state != VqdState::FREE) {
      snap_vqd[i] = vqd[i];
    }
    if (st != VqdState::FREE) {
      vqd_bm |= (1ull << i);
      if (st == VqdState::WAIT_AW) any_wait_aw = true;
    }
  }
  snap_vqd_busy_mask = vqd_bm;
  snap_any_wait_aw = any_wait_aw;
  snap_any_vqd_active = (vqd_bm != 0);

  if (!tag_pipe.empty() || !snap_tp.empty()) {
    snap_tp.clear();
    for (const auto &t : tag_pipe) snap_tp.push_back(SnapTpEnt{t.addr, t.kind, t.mshr_slot});
  }
  snap_dp_cnt = uint32_t(data_pipe.size());
  snap_rout_cnt = uint32_t(r_out_q.size());
  snap_wr_cnt = uint32_t(wr_q.size());
  snap_ptw_cnt = uint32_t(ptw_q.size());
  snap_rd_cnt = uint32_t(rd_q.size());
  snap_pf_cnt = uint32_t(pf_q.size());
  if (!snap_pf_lines.empty() || !pf_q.empty()) {
    snap_pf_lines.clear();
    for (const auto &p : pf_q) snap_pf_lines.push_back(p.line_addr);
  }
  if (!snap_wr_lines.empty() || !wr_q.empty()) {
    snap_wr_lines.clear();
    for (const auto &w : wr_q) snap_wr_lines.push_back(w.addr & ~63ULL);
  }
  snap_tag_wr_busy = tag_wr_busy_q;
  bool s2_v = false;
  for (const auto &t : tag_pipe) {
    if (t.delay_left == 0u && t.kind != OpKind::NONE) { s2_v = true; break; }
  }
  snap_s2_stalled = s2_v && (data_rd_hold_q || (ev_st_q != EvState::IDLE));
  snap_idle_clean = (mshr_bm == 0) && (vqd_bm == 0) && tag_pipe.empty() && data_pipe.empty() &&
                    ptw_q.empty() && rd_q.empty() && wr_q.empty() && pf_q.empty() && r_out_q.empty() &&
                    !tag_wr_busy_q && !data_rd_hold_q && ev_st_q == EvState::IDLE;
}

uint32_t AXI_L2::Bank::snap_free_mshr_count() const {
  return uint32_t(snap_mshr.size()) - uint32_t(__builtin_popcountll(snap_mshr_busy_mask));
}

uint32_t AXI_L2::Bank::snap_inflight_pf_count() const {
  uint32_t c = 0;
  for (uint64_t bm = snap_mshr_busy_mask; bm; bm &= bm - 1) {
    const auto &m = snap_mshr[__builtin_ctzll(bm)];
    if (m.is_pf && m.waiter_cnt == 0 && !m.stale_drop) ++c;
  }
  return c;
}

uint32_t AXI_L2::Bank::snap_free_vqd_count() const {
  return uint32_t(snap_vqd.size()) - uint32_t(__builtin_popcountll(snap_vqd_busy_mask));
}

int AXI_L2::Bank::snap_find_free_mshr() const {
  const uint64_t all_m = (snap_mshr.size() >= 64) ? ~0ull : ((1ull << snap_mshr.size()) - 1ull);
  const uint64_t free_m = all_m & ~snap_mshr_busy_mask;
  return free_m ? __builtin_ctzll(free_m) : -1;
}

int AXI_L2::Bank::snap_find_free_vqd() const {
  const uint64_t all_m = (snap_vqd.size() >= 64) ? ~0ull : ((1ull << snap_vqd.size()) - 1ull);
  const uint64_t free_m = all_m & ~snap_vqd_busy_mask;
  return free_m ? __builtin_ctzll(free_m) : -1;
}

int AXI_L2::Bank::snap_find_mshr_by_line(uint64_t line, bool include_stale) const {
  for (uint64_t bm = snap_mshr_busy_mask; bm; bm &= bm - 1) {
    const int i = __builtin_ctzll(bm);
    const auto &m = snap_mshr[i];
    if (!include_stale && m.stale_drop) continue;
    if ((m.addr & ~63ULL) == line) return i;
  }
  return -1;
}

bool AXI_L2::Bank::snap_line_in_tag_pipe(uint64_t line) const {
  for (const auto &p : snap_tp) {
    if (p.kind != OpKind::NONE && (p.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L2::Bank::snap_evict_set_haz(uint32_t set, uint32_t set_shift, uint32_t set_mask) const {
  for (const auto &p : snap_tp) {
    if ((p.kind == OpKind::REFILL || p.kind == OpKind::CACHE_WR) &&
        (((p.addr >> set_shift) & set_mask) == set)) {
      return true;
    }
  }
  return false;
}

bool AXI_L2::Bank::snap_line_in_vqd(uint64_t line) const {
  for (uint64_t bm = snap_vqd_busy_mask; bm; bm &= bm - 1) {
    const auto &v = snap_vqd[__builtin_ctzll(bm)];
    if ((v.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L2::Bank::snap_line_in_wr_q(uint64_t line) const {
  for (uint64_t ln : snap_wr_lines) {
    if (ln == line) return true;
  }
  return false;
}

uint32_t AXI_L2::Bank::free_mshr_count() const {
  uint32_t c = 0;
  for (const auto &m : mshr) if (m.state == MshrState::FREE) ++c;
  return c;
}

uint32_t AXI_L2::Bank::inflight_pf_count() const {
  uint32_t c = 0;
  for (const auto &m : mshr) {
    if (m.state != MshrState::FREE && m.is_pf && m.waiter_cnt == 0 && !m.stale_drop) ++c;
  }
  return c;
}

uint32_t AXI_L2::Bank::free_vqd_count() const {
  uint32_t c = 0;
  for (const auto &v : vqd) if (v.state == VqdState::FREE) ++c;
  return c;
}

int AXI_L2::Bank::find_free_mshr() const {
  for (size_t i = 0; i < mshr.size(); ++i) {
    if (mshr[i].state == MshrState::FREE) return int(i);
  }
  return -1;
}

int AXI_L2::Bank::find_free_vqd() const {
  for (size_t i = 0; i < vqd.size(); ++i) {
    if (vqd[i].state == VqdState::FREE) return int(i);
  }
  return -1;
}

int AXI_L2::Bank::find_mshr_by_line(uint64_t line, bool include_stale) const {
  for (size_t i = 0; i < mshr.size(); ++i) {
    const auto &m = mshr[i];
    if (m.state == MshrState::FREE) continue;
    if (!include_stale && m.stale_drop) continue;
    if ((m.addr & ~63ULL) == line) return int(i);
  }
  return -1;
}

bool AXI_L2::Bank::line_in_tag_pipe(uint64_t line) const {
  for (const auto &p : tag_pipe) {
    if (p.kind != OpKind::NONE && (p.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L2::Bank::line_in_vqd(uint64_t line) const {
  for (const auto &v : vqd) {
    if (v.state != VqdState::FREE && (v.addr & ~63ULL) == line) return true;
  }
  return false;
}

bool AXI_L2::Bank::line_in_wr_q(uint64_t line) const {
  for (const auto &w : wr_q) {
    if ((w.addr & ~63ULL) == line) return true;
  }
  return false;
}

// ============================================================================
// SRRIP Replacement
// ============================================================================

uint32_t AXI_L2::srrip_pick_victim(const Bank &bk, uint32_t set) {
  const size_t base = size_t(set) * bk.ways;
  for (uint32_t w = 0; w < bk.ways; ++w) {
    if (!bk.valid[base + w]) return w;
  }
  uint8_t max_r = 0;
  uint32_t vic = 0;
  for (uint32_t w = 0; w < bk.ways; ++w) {
    if (bk.rrpv[base + w] > max_r) {
      max_r = bk.rrpv[base + w];
      vic = w;
      if (max_r == 3u) break;
    }
  }
  return vic;
}

void AXI_L2::srrip_insert(Bank &bk, uint32_t set, uint32_t way) {
  const size_t base = size_t(set) * bk.ways;
  uint8_t max_r = 0;
  for (uint32_t w = 0; w < bk.ways; ++w) {
    if (bk.rrpv[base + w] > max_r) max_r = bk.rrpv[base + w];
  }
  const uint8_t add = uint8_t(3u - max_r);
  if (add != 0u) {
    for (uint32_t w = 0; w < bk.ways; ++w) {
      bk.rrpv[base + w] = uint8_t(bk.rrpv[base + w] + add);
    }
  }
  bk.rrpv[base + way] = 2u;
}

// ============================================================================
// Configuration & Lifecycle
// ============================================================================

void AXI_L2::set_config(const AXI_L2Config &cfg) {
  cfg_ = cfg;
  enabled_ = cfg_.enable && cfg_.valid();
}

void AXI_L2::init() {
  stats_ = {};
  dn_ddr_io = {};
  dn_mmio_io = {};
  for (uint32_t m = 0; m < NUM_READ_MASTERS; ++m) {
    up_rd_q_[m] = {};
    rd_acc_q_[m] = false;
    rd_acc_id_q_[m] = 0;
    up_r_q_[m].clear();
  }
  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    up_wr_q_[w] = {};
    wr_acc_q_[w] = false;
    up_b_q_[w].clear();
    snap_up_b_cnt_[w] = 0;
  }
  dn_ar_ = {};
  dn_wr_ = {};
  mmio_rd_ = {};
  mmio_wr_ = {};
  dn_ar_rr_ = 0;
  dn_aw_rr_ = 0;
  up_r_rr_ = 0;
  up_rd_rr_ = 0;
  ic_dem_q_.clear();
  ic_pf_q_.clear();
  ic_sel_ = false;
  ic_front_stall_ = 0;
  ic_switch_hold_ = false;
  ext_pf_q_.clear();
  ext_pf_in_v_ = false;
  ext_pf_in_addr_ = 0;
  bop_bingo_rr_ = false;
  pf_ev_trig_v_q_ = false;
  pf_ev_trig_pf_q_ = false;
  pf_ev_trig_bop_pf_q_ = false;
  pf_ev_trig_line_q_ = 0;
  pf_ev_trig_pch_q_ = 0;
  pf_ev_fill_v_q_ = false;
  pf_ev_fill_pf_q_ = false;
  pf_ev_fill_line_q_ = 0;
  pf_ev_bingo_sent_q_ = false;
  bop_.reset();
  bingo_.reset();

  enabled_ = cfg_.enable && cfg_.valid();
  if (!enabled_) {
    banks_.clear();
    return;
  }

  bank_bits_ = u32_log2(cfg_.banks);
  bank_mask_ = cfg_.banks - 1u;
  const uint32_t sets = cfg_.sets_per_bank();
  const uint32_t set_bits = u32_log2(sets);
  set_shift_ = 6u + bank_bits_;
  set_mask_ = sets - 1u;
  tag_shift_ = set_shift_ + set_bits;

  banks_.resize(cfg_.banks);
  for (uint32_t b = 0; b < cfg_.banks; ++b) {
    banks_[b].reset(b, cfg_);
  }
}

uint64_t AXI_L2::warm_access(uint64_t addr, bool is_write, bool *victim_dirty, bool *was_miss) {
  if (victim_dirty) *victim_dirty = false;
  if (was_miss) *was_miss = false;
  if (!enabled_ || !is_ram_line_ok(addr)) return ~0ULL;
  Bank &bk = banks_[bank_of(addr)];
  const uint32_t set = set_of(addr);
  const uint32_t tag = tag_of(addr);
  const size_t base = size_t(set) * bk.ways;
  for (uint32_t w = 0; w < bk.ways; ++w) {
    if (bk.valid[base + w] && bk.tag[base + w] == tag) {
      bk.rrpv[base + w] = 0u;
      if (is_write) bk.dirty[base + w] = 1u;
      return ~0ULL;
    }
  }
  if (was_miss) *was_miss = true;
  const uint32_t vic = srrip_pick_victim(bk, set);
  uint64_t evict_addr = ~0ULL;
  if (bk.valid[base + vic]) {
    evict_addr = addr_of(bk.id, set, bk.tag[base + vic]);
    if (victim_dirty) *victim_dirty = (bk.dirty[base + vic] != 0);
  }
  bk.valid[base + vic] = 1u;
  bk.tag[base + vic] = tag;
  bk.dirty[base + vic] = is_write ? 1u : 0u;
  bk.pf_bit[base + vic] = 0u;
  bk.pf_src_bingo[base + vic] = 0u;
  srrip_insert(bk, set, vic);
  return evict_addr;
}

void AXI_L2::print_stats() const {
  if (!enabled_) return;
  uint64_t tot_acc = 0, tot_hit = 0, tot_miss = 0, tot_mrg = 0;
  for (int m = 0; m < NUM_READ_MASTERS; ++m) {
    tot_acc += stats_.rd_access[m];
    tot_hit += stats_.rd_hit[m];
    tot_miss += stats_.rd_miss[m];
    tot_mrg += stats_.rd_merge[m];
  }
  const double hr = tot_acc ? (100.0 * double(tot_hit) / double(tot_acc)) : 0.0;
  std::printf("[L2] %lluKB %uw %ub (tag=%u data=%u extra=%u): rd=%llu hit=%llu (%.2f%%) miss=%llu mrg=%llu "
              "| ic=%llu/%llu dc=%llu/%llu ptw=%llu/%llu | wr=%llu hit=%llu dirty_ev=%llu clean_ev=%llu "
              "| pf_bop=%llu pf_bingo=%llu useful=%llu late=%llu stale=%llu 1rw_stalls=%llu\n",
              (unsigned long long)(cfg_.size_bytes >> 10), cfg_.ways, cfg_.banks,
              cfg_.tag_lat, cfg_.data_lat, cfg_.resp_extra_lat,
              (unsigned long long)tot_acc, (unsigned long long)tot_hit, hr,
              (unsigned long long)tot_miss, (unsigned long long)tot_mrg,
              (unsigned long long)stats_.rd_hit[MASTER_ICACHE], (unsigned long long)stats_.rd_access[MASTER_ICACHE],
              (unsigned long long)stats_.rd_hit[MASTER_DCACHE_R], (unsigned long long)stats_.rd_access[MASTER_DCACHE_R],
              (unsigned long long)stats_.rd_hit[MASTER_PTW_R], (unsigned long long)stats_.rd_access[MASTER_PTW_R],
              (unsigned long long)stats_.wr_access, (unsigned long long)stats_.wr_hit,
              (unsigned long long)stats_.dirty_evicts, (unsigned long long)stats_.clean_evicts_sent,
              (unsigned long long)stats_.pf_bop_issued, (unsigned long long)stats_.pf_bingo_issued,
              (unsigned long long)stats_.pf_useful, (unsigned long long)stats_.pf_late,
              (unsigned long long)stats_.pf_stale_drop, (unsigned long long)stats_.data_1rw_stalls);
}

void AXI_L2::dump_debug() const {
  std::fprintf(stderr, "[L2-DBG] dn_ar(v=%d b=%u s=%u a=0x%09llx) dn_wr(act=%d aw=%d w=%d b=%u s=%u id=0x%02x a=0x%09llx)\n",
               (int)dn_ar_.valid, dn_ar_.bank, dn_ar_.slot, (unsigned long long)dn_ar_.addr,
               (int)dn_wr_.act, (int)dn_wr_.aw_done, (int)dn_wr_.w_done, dn_wr_.bank, dn_wr_.slot, dn_wr_.id, (unsigned long long)dn_wr_.addr);
  for (uint32_t m = 0; m < NUM_READ_MASTERS; ++m) {
    if (up_rd_q_[m].valid || !up_r_q_[m].empty()) {
      std::fprintf(stderr, "  up_rd[%u] v=%d a=0x%09llx acc=%d r_q=%zu (req_v=%d req_id=%u resp_rdy=%d) ids=",
                   m, (int)up_rd_q_[m].valid, (unsigned long long)up_rd_q_[m].addr, (int)rd_acc_q_[m], up_r_q_[m].size(),
                   (int)read_ports[m].req.valid, (unsigned)read_ports[m].req.id, (int)read_ports[m].resp.ready);
      for (const auto &r : up_r_q_[m]) std::fprintf(stderr, "%u,", (unsigned)r.id);
      std::fprintf(stderr, "\n");
    }
  }
  for (const auto &bk : banks_) {
    std::fprintf(stderr, "  bank[%u] ptw_q=%zu rd_q=%zu wr_q=%zu tp=%zu dp=%zu rout=%zu\n",
                 bk.id, bk.ptw_q.size(), bk.rd_q.size(), bk.wr_q.size(), bk.tag_pipe.size(), bk.data_pipe.size(), bk.r_out_q.size());
    for (size_t i = 0; i < bk.mshr.size(); ++i) {
      const auto &m = bk.mshr[i];
      if (m.state != MshrState::FREE)
        std::fprintf(stderr, "    mshr[%zu] st=%d a=0x%09llx wcnt=%u ptw=%d pf=%d stale=%d\n",
                     i, (int)m.state, (unsigned long long)m.addr, m.waiter_cnt, (int)m.is_ptw, (int)m.is_pf, (int)m.stale_drop);
    }
    for (size_t i = 0; i < bk.vqd.size(); ++i) {
      const auto &v = bk.vqd[i];
      if (v.state != VqdState::FREE)
        std::fprintf(stderr, "    vqd[%zu] st=%d a=0x%09llx clean=%d byp=%d\n",
                     i, (int)v.state, (unsigned long long)v.addr, (int)v.is_clean_victim, (int)v.is_bypass);
    }
  }
  std::fflush(stderr);
}

// ============================================================================
// Strictly Moore Combinational Outputs (reads registers only)
// ============================================================================

void AXI_L2::comb_outputs() {
  for (uint32_t m = 0; m < NUM_READ_MASTERS; ++m) {
    const bool same_cycle = (m == MASTER_DCACHE_R);
    read_ports[m].req.ready = !up_rd_q_[m].valid && (same_cycle || !rd_acc_q_[m]);
    read_ports[m].req.accepted = rd_acc_q_[m];
    read_ports[m].req.accepted_id = rd_acc_id_q_[m];
    if (m == MASTER_ICACHE) {
      const auto &icq = ic_sel_ ? ic_pf_q_ : ic_dem_q_;
      read_ports[m].resp.valid = !icq.empty() && !ic_switch_hold_;
      if (read_ports[m].resp.valid) {
        read_ports[m].resp.id = icq.front().id;
        read_ports[m].resp.data = icq.front().data;
      } else {
        read_ports[m].resp.id = 0;
        read_ports[m].resp.data.clear();
      }
    } else {
      read_ports[m].resp.valid = !up_r_q_[m].empty();
      if (read_ports[m].resp.valid) {
        read_ports[m].resp.id = up_r_q_[m].front().id;
        read_ports[m].resp.data = up_r_q_[m].front().data;
      } else {
        read_ports[m].resp.id = 0;
        read_ports[m].resp.data.clear();
      }
    }
  }

  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    const bool same_cycle = (w == MASTER_DCACHE_W);
    write_ports[w].req.ready = !up_wr_q_[w].valid && (same_cycle || !wr_acc_q_[w]);
    write_ports[w].req.accepted = wr_acc_q_[w];
    write_ports[w].resp.valid = !up_b_q_[w].empty();
    if (!up_b_q_[w].empty()) {
      write_ports[w].resp.id = up_b_q_[w].front().id;
      write_ports[w].resp.resp = up_b_q_[w].front().resp;
    } else {
      write_ports[w].resp.id = 0;
      write_ports[w].resp.resp = sim_ddr::AXI_RESP_OKAY;
    }
  }

  // Downstream DDR / L3 AXI4 Master outputs
  dn_ddr_io.ar.arvalid = dn_ar_.valid;
  dn_ddr_io.ar.arid    = dn_ar_.valid ? dn_ar_.id : 0;
  dn_ddr_io.ar.araddr  = dn_ar_.valid
                             ? ((dn_ar_.is_bypass && dn_ar_.len == 0u) ? (dn_ar_.addr & ~31ULL) : dn_ar_.addr)
                             : 0;
  dn_ddr_io.ar.arlen   = dn_ar_.valid ? dn_ar_.len : 0;
  dn_ddr_io.ar.arsize  = sim_ddr::AXI_SIZE_CODE;
  dn_ddr_io.ar.arburst = sim_ddr::AXI_BURST_INCR;
  dn_ddr_io.r.rready   = true;

  dn_ddr_io.aw.awvalid = dn_wr_.act && !dn_wr_.aw_done;
  dn_ddr_io.aw.awid    = dn_ddr_io.aw.awvalid ? dn_wr_.id : 0;
  dn_ddr_io.aw.awaddr  = dn_ddr_io.aw.awvalid
                             ? ((dn_wr_.is_bypass && dn_wr_.len == 0u) ? (dn_wr_.addr & ~31ULL) : dn_wr_.addr)
                             : 0;
  dn_ddr_io.aw.awlen   = dn_ddr_io.aw.awvalid ? dn_wr_.len : 0;
  dn_ddr_io.aw.awsize  = sim_ddr::AXI_SIZE_CODE;
  dn_ddr_io.aw.awburst = sim_ddr::AXI_BURST_INCR;

  dn_ddr_io.w.wvalid = dn_wr_.act && dn_wr_.aw_done && !dn_wr_.w_done;
  if (dn_ddr_io.w.wvalid) {
    dn_ddr_io.w.wdata = (dn_wr_.beat == 0) ? pack_u32_beat(dn_wr_.wdata0) : sim_ddr::axi_data_t{};
    dn_ddr_io.w.wstrb = pack_strb_32(uint32_t((dn_wr_.strb >> (dn_wr_.beat * 32u)) & 0xffffffffull));
    dn_ddr_io.w.wlast = (dn_wr_.beat == dn_wr_.len);
  } else {
    dn_ddr_io.w.wdata = sim_ddr::axi_data_t{};
    dn_ddr_io.w.wstrb = sim_ddr::axi_strb_t{};
    dn_ddr_io.w.wlast = false;
  }
  dn_ddr_io.b.bready = true;

  // Downstream MMIO AXI4 Master outputs
  dn_mmio_io.ar.arvalid = mmio_rd_.active && !mmio_rd_.ar_done;
  dn_mmio_io.ar.arid    = 0;
  dn_mmio_io.ar.araddr  = dn_mmio_io.ar.arvalid ? mmio_rd_.addr : 0;
  dn_mmio_io.ar.arlen   = 0;
  dn_mmio_io.ar.arsize  = dn_mmio_io.ar.arvalid ? mmio_rd_.size_code : 2;
  dn_mmio_io.ar.arburst = sim_ddr::AXI_BURST_INCR;
  dn_mmio_io.r.rready   = mmio_rd_.active && mmio_rd_.ar_done && (up_r_q_[mmio_rd_.master].size() < kUpRQDepth);

  dn_mmio_io.aw.awvalid = mmio_wr_.active && !mmio_wr_.aw_done;
  dn_mmio_io.aw.awid    = 0;
  dn_mmio_io.aw.awaddr  = dn_mmio_io.aw.awvalid ? mmio_wr_.addr : 0;
  dn_mmio_io.aw.awlen   = 0;
  dn_mmio_io.aw.awsize  = dn_mmio_io.aw.awvalid ? mmio_wr_.size_code : 2;
  dn_mmio_io.aw.awburst = sim_ddr::AXI_BURST_INCR;

  dn_mmio_io.w.wvalid = mmio_wr_.active && mmio_wr_.aw_done && !mmio_wr_.w_done;
  dn_mmio_io.w.wdata  = dn_mmio_io.w.wvalid ? pack_u32_beat(mmio_wr_.wdata0) : sim_ddr::axi_data_t{};
  dn_mmio_io.w.wstrb  = dn_mmio_io.w.wvalid ? pack_strb_32(mmio_wr_.wstrb4) : sim_ddr::axi_strb_t{};
  dn_mmio_io.w.wlast  = dn_mmio_io.w.wvalid;
  dn_mmio_io.b.bready = mmio_wr_.active && mmio_wr_.w_done && (up_b_q_[mmio_wr_.master].size() < kUpBQDepth);
}

// ============================================================================
// Prefetcher Trigger Helper (DCache demand only; never PTW/ICache)
// ============================================================================

void AXI_L2::on_dcache_pf_trigger(uint64_t line_addr, uint16_t pc_hash, bool was_pf, bool from_bingo) {
  const uint32_t line = static_cast<uint32_t>(line_addr >> 6);
  if (!pf_ev_trig_v_) {
    pf_ev_trig_v_ = true;
    pf_ev_trig_pf_ = was_pf && from_bingo;
    pf_ev_trig_bop_pf_ = was_pf && !from_bingo;
    pf_ev_trig_line_ = line;
    pf_ev_trig_pch_ = pc_hash;
  }
}

// ============================================================================
// Bank Resolve (End of Tag SRAM Latency)
// ============================================================================

void AXI_L2::resolve_bank_op(Bank &bk, PipeEnt &op, bool &next_tag_wr_busy, bool &next_data_rd_hold,
                             EvState &next_ev_st, uint8_t &next_ev_vqd_slot) {
  const uint32_t set = set_of(op.addr);
  const uint32_t tag = tag_of(op.addr);
  const size_t base = size_t(set) * bk.ways;

  int hit_way = -1;
  if (bk.ways == 8) {
    const uint32_t hm = simd::eq_u32_valid_8(&bk.tag[base], &bk.valid[base], tag);
    if (hm) hit_way = __builtin_ctz(hm);
  } else {
    for (uint32_t w = 0; w < bk.ways; ++w) {
      if (bk.valid[base + w] && bk.tag[base + w] == tag) {
        hit_way = int(w);
        break;
      }
    }
  }

  const uint32_t ret_lat = cfg_.data_lat + cfg_.resp_extra_lat;

  auto maybe_evict_victim = [&](uint32_t vic) {
    if (!bk.valid[base + vic]) return;
    const uint64_t vaddr = addr_of(bk.id, set, bk.tag[base + vic]);
    const bool is_dirty = (bk.dirty[base + vic] != 0);
    if (cfg_.pf_bingo_enable && !pf_ev_evict_v_) {
      pf_ev_evict_v_ = true;
      pf_ev_evict_line_ = static_cast<uint32_t>(vaddr >> 6);
    }
    if (is_dirty || cfg_.send_clean_victims) {
      const int vslot = bk.snap_find_free_vqd();
      assert(vslot >= 0 && "AXI_L2: VQD credit invariant violated on eviction");
      VqdEnt &v = bk.vqd[vslot];
      v = VqdEnt{};
      if (is_dirty) {
        stats_.dirty_evicts++;
        if (cfg_.enforce_1rw_data) {
          next_ev_st = EvState::WAIT_RD;
          next_ev_vqd_slot = uint8_t(vslot);
          v.state = VqdState::WAIT_DATA;
        } else {
          v.state = VqdState::WAIT_AW;
        }
      } else {
        stats_.clean_evicts_sent++;
        v.state = VqdState::WAIT_AW;
      }
      v.addr = vaddr;
      v.len = 1u;
      v.is_bypass = false;
      v.is_clean_victim = !is_dirty;
      v.strb = ~0ull;
    }
  };

  switch (op.kind) {
    case OpKind::PTW_RD:
    case OpKind::DEMAND_RD: {
      const uint8_t m = op.master;
      stats_.rd_access[m]++;
      if (hit_way >= 0) {
        stats_.rd_hit[m]++;
        bk.rrpv[base + hit_way] = 0u;
        next_tag_wr_busy = true;
        if (bk.pf_bit[base + hit_way]) {
          const bool from_bingo = (bk.pf_src_bingo[base + hit_way] != 0);
          bk.pf_bit[base + hit_way] = 0u;
          bk.pf_src_bingo[base + hit_way] = 0u;
          stats_.pf_useful++;
          // Only DCache demand triggers BOP/Bingo; PTW/ICache never train L2 prefetcher
          if (m == MASTER_DCACHE_R) {
            on_dcache_pf_trigger(line_of(op.addr), op.pc_hash, true, from_bingo);
          }
        }
        if (cfg_.enforce_1rw_data) next_data_rd_hold = true;
        PipeEnt d = op;
        d.delay_left = ret_lat > 0 ? (ret_lat - 1u) : 0u;
        bk.data_pipe.push_back(d);
      } else {
        stats_.rd_miss[m]++;
        if (m == MASTER_DCACHE_R) {
          on_dcache_pf_trigger(line_of(op.addr), op.pc_hash, false, false);
        }
        const int slot = bk.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L2: MSHR credit invariant violated on DEMAND/PTW RD");
        MshrEnt &ms = bk.mshr[slot];
        ms = MshrEnt{};
        ms.state = MshrState::WAIT_AR;
        ms.addr = line_of(op.addr);
        ms.len = 1u;
        ms.is_pf = false;
        ms.is_ptw = (op.kind == OpKind::PTW_RD);
        ms.is_bypass = false;
        ms.stale_drop = false;
        ms.waiter_cnt = 1u;
        ms.waiters[0] = MshrWaiter{m, op.id, op.addr};
      }
      break;
    }

    case OpKind::BYPASS_RD: {
      const uint8_t m = op.master;
      stats_.rd_access[m]++;
      if (hit_way >= 0) {
        stats_.rd_hit[m]++;
        if (cfg_.enforce_1rw_data) next_data_rd_hold = true;
        PipeEnt d = op;
        d.delay_left = ret_lat > 0 ? (ret_lat - 1u) : 0u;
        bk.data_pipe.push_back(d);
      } else {
        stats_.rd_miss[m]++;
        const int slot = bk.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L2: MSHR credit invariant violated on BYPASS_RD");
        MshrEnt &ms = bk.mshr[slot];
        ms = MshrEnt{};
        ms.state = MshrState::WAIT_AR;
        ms.addr = op.addr;
        ms.len = (op.total_size >= 32u) ? 1u : 0u;
        ms.is_pf = false;
        ms.is_ptw = false;
        ms.is_bypass = true;
        ms.stale_drop = false;
        ms.waiter_cnt = 1u;
        ms.waiters[0] = MshrWaiter{m, op.id, op.addr};
      }
      break;
    }

    case OpKind::PREFETCH: {
      if (hit_way >= 0) {
        stats_.pf_hit_drop++;
      } else {
        const int slot = bk.snap_find_free_mshr();
        assert(slot >= 0 && "AXI_L2: MSHR credit invariant violated on PREFETCH");
        if (op.from_bingo) {
          stats_.pf_bingo_issued++;
          pf_ev_bingo_sent_ = true;
        } else {
          stats_.pf_bop_issued++;
          if (cfg_.pf_bop_enable) bop_.stats_sent++;
        }
        MshrEnt &ms = bk.mshr[slot];
        ms = MshrEnt{};
        ms.state = MshrState::WAIT_AR;
        ms.addr = line_of(op.addr);
        ms.len = 1u;
        ms.is_pf = true;
        ms.pf_from_bingo = op.from_bingo;
        ms.is_ptw = false;
        ms.is_bypass = false;
        ms.stale_drop = false;
        ms.waiter_cnt = 0u;
      }
      break;
    }

    case OpKind::CACHE_WR: {
      stats_.wr_access++;
      next_tag_wr_busy = true;
      if (hit_way >= 0) {
        stats_.wr_hit++;
        bk.dirty[base + hit_way] = 1u;
        bk.pf_bit[base + hit_way] = 0u;
        bk.pf_src_bingo[base + hit_way] = 0u;
        bk.rrpv[base + hit_way] = 0u;
      } else {
        stats_.wr_miss++;
        const uint32_t vic = srrip_pick_victim(bk, set);
        maybe_evict_victim(vic);
        bk.valid[base + vic] = 1u;
        bk.tag[base + vic] = tag;
        bk.dirty[base + vic] = 1u;
        bk.pf_bit[base + vic] = 0u;
        bk.pf_src_bingo[base + vic] = 0u;
        srrip_insert(bk, set, vic);
      }
      break;
    }

    case OpKind::BYPASS_WR: {
      stats_.wr_access++;
      const int vslot = bk.snap_find_free_vqd();
      assert(vslot >= 0 && "AXI_L2: VQD credit invariant violated on BYPASS_WR");
      VqdEnt &v = bk.vqd[vslot];
      v = VqdEnt{};
      v.state = VqdState::WAIT_AW;
      v.addr = op.addr;
      v.len = (op.total_size >= 32u) ? 1u : 0u;
      v.master = op.master;
      v.up_id = op.id;
      v.is_bypass = true;
      v.is_clean_victim = false;
      v.wdata0 = op.wdata0;
      v.strb = op.strb;
      break;
    }

    case OpKind::REFILL: {
      const MshrEnt &ms_q = bk.snap_mshr[op.mshr_slot];
      assert(ms_q.state == MshrState::WAIT_REFILL);
      if (ms_q.stale_drop) {
        stats_.pf_stale_drop++;
        bk.mshr[op.mshr_slot] = MshrEnt{};
        break;
      }
      if (!ms_q.is_bypass) {
        next_tag_wr_busy = true;
        if (hit_way >= 0) {
          bk.rrpv[base + hit_way] = 0u;
        } else {
          const uint32_t vic = srrip_pick_victim(bk, set);
          maybe_evict_victim(vic);
          bk.valid[base + vic] = 1u;
          bk.tag[base + vic] = tag;
          bk.dirty[base + vic] = 0u;
          const bool pure_pf = (ms_q.is_pf && ms_q.waiter_cnt == 0u);
          bk.pf_bit[base + vic] = pure_pf ? 1u : 0u;
          bk.pf_src_bingo[base + vic] = (pure_pf && ms_q.pf_from_bingo) ? 1u : 0u;
          srrip_insert(bk, set, vic);
          if (cfg_.pf_bop_enable && !pf_ev_fill_v_) {
            pf_ev_fill_v_ = true;
            pf_ev_fill_pf_ = pure_pf && !ms_q.pf_from_bingo;
            pf_ev_fill_line_ = line_of(ms_q.addr) >> 6;
          }
        }
      }
      for (uint8_t i = 0; i < ms_q.waiter_cnt; ++i) {
        bk.r_out_q.push_back(BankROut{ms_q.waiters[i].master, ms_q.waiters[i].id, ms_q.rdata0});
      }
      bk.mshr[op.mshr_slot] = MshrEnt{};
      break;
    }

    default:
      break;
  }
}

// ============================================================================
// Bank Pipeline Advance & S0 Arbitration (Wave 1c Decoupled)
// ============================================================================

void AXI_L2::step_bank_pipes(Bank &bk) {
  bool next_tag_wr_busy = false;
  bool next_data_rd_hold = false;
  EvState next_ev_st = EvState::IDLE;
  uint8_t next_ev_vqd_slot = bk.ev_vqd_slot_q;

  // 0. Eviction 2-cycle read-hold FSM (WAIT_RD -> DO_WR -> IDLE)
  if (bk.ev_st_q == EvState::WAIT_RD) {
    next_ev_st = EvState::DO_WR;
  } else if (bk.ev_st_q == EvState::DO_WR) {
    bk.vqd[bk.ev_vqd_slot_q].state = VqdState::WAIT_AW;
    next_ev_st = EvState::IDLE;
  }

  // 0b. Independent FF-only stale_drop cleanup (disjoint from Step 2 & Step 4)
  if (bk.snap_any_stale_drop) {
    auto refill_in_snap_tp = [&](uint8_t slot) {
      for (const auto &p : bk.snap_tp) {
        if (p.kind == OpKind::REFILL && p.mshr_slot == slot) return true;
      }
      return false;
    };
    for (size_t i = 0; i < bk.snap_mshr.size(); ++i) {
      const MshrEnt &mq = bk.snap_mshr[i];
      if (!mq.stale_drop) continue;
      const bool drop_refill = (mq.state == MshrState::WAIT_REFILL) && !refill_in_snap_tp(uint8_t(i));
      const bool drop_wait_ar = (mq.state == MshrState::WAIT_AR) &&
                                !(snap_dn_ar_.valid && snap_dn_ar_.bank == bk.id && snap_dn_ar_.slot == uint8_t(i));
      if (drop_refill || drop_wait_ar) {
        stats_.pf_stale_drop++;
        bk.mshr[i] = MshrEnt{};
      }
    }
  }

  // 1. Advance data/return pipeline -> r_out_q (in-place compaction, zero heap alloc)
  if (!bk.data_pipe.empty()) {
    size_t w = 0;
    for (size_t i = 0; i < bk.data_pipe.size(); ++i) {
      auto &d = bk.data_pipe[i];
      if (d.delay_left == 0u) {
        bk.r_out_q.push_back(BankROut{d.master, d.id, 0u});
      } else {
        d.delay_left--;
        if (w != i) bk.data_pipe[w] = d;
        ++w;
      }
    }
    bk.data_pipe.resize(w);
  }

  // 2. Advance tag pipeline (stallable S1 -> S2; pure-FF s2_stalled) -> Resolve (in-place compaction)
  const bool s2_stalled = bk.snap_s2_stalled;
  if (!bk.tag_pipe.empty()) {
    size_t w = 0;
    for (size_t i = 0; i < bk.tag_pipe.size(); ++i) {
      auto &t = bk.tag_pipe[i];
      if (t.delay_left == 0u) {
        if (s2_stalled) {
          stats_.data_1rw_stalls++;
          if (w != i) bk.tag_pipe[w] = t;
          ++w;
        } else {
          resolve_bank_op(bk, t, next_tag_wr_busy, next_data_rd_hold, next_ev_st, next_ev_vqd_slot);
        }
      } else {
        if (!s2_stalled) t.delay_left--;
        if (w != i) bk.tag_pipe[w] = t;
        ++w;
      }
    }
    bk.tag_pipe.resize(w);
  }

  bk.tag_wr_busy_q = next_tag_wr_busy;
  bk.data_rd_hold_q = next_data_rd_hold;
  bk.ev_st_q = next_ev_st;
  bk.ev_vqd_slot_q = next_ev_vqd_slot;
}

void AXI_L2::step_bank_s0(Bank &bk) {
  // Pure-FF tag_avail
  const bool tag_avail = !bk.snap_s2_stalled && !bk.snap_tag_wr_busy;
  if (!tag_avail) return;

  // Credits computed purely from start-of-cycle registered snapshot (*_q)
  uint32_t tp_mshr = 0, tp_pf = 0, tp_vqd = 0, tp_rout = 0;
  for (const auto &p : bk.snap_tp) {
    if (p.kind == OpKind::DEMAND_RD || p.kind == OpKind::PTW_RD || p.kind == OpKind::BYPASS_RD) {
      ++tp_mshr;
      ++tp_rout;
    } else if (p.kind == OpKind::PREFETCH) {
      ++tp_mshr;
      ++tp_pf;
    } else if (p.kind == OpKind::CACHE_WR || p.kind == OpKind::BYPASS_WR) {
      ++tp_vqd;
    } else if (p.kind == OpKind::REFILL) {
      const MshrEnt &m = bk.snap_mshr[p.mshr_slot];
      if (!m.stale_drop && !m.is_bypass) ++tp_vqd;
      tp_rout += m.waiter_cnt;
    }
  }
  const uint32_t dp_rout = bk.snap_dp_cnt;
  const uint32_t free_mshr = bk.snap_free_mshr_count();
  const uint32_t free_vqd = bk.snap_free_vqd_count();
  const uint32_t avail_mshr = (free_mshr > tp_mshr) ? (free_mshr - tp_mshr) : 0u;
  const uint32_t avail_vqd  = (free_vqd  > tp_vqd)  ? (free_vqd  - tp_vqd)  : 0u;
  const uint32_t used_rout  = bk.snap_rout_cnt + dp_rout + tp_rout;
  const uint32_t avail_rout = (kBankROutQDepth > used_rout) ? (kBankROutQDepth - used_rout) : 0u;

  auto refill_in_tp = [&](uint8_t slot) {
    for (const auto &p : bk.snap_tp) {
      if (p.kind == OpKind::REFILL && p.mshr_slot == slot) return true;
    }
    return false;
  };

  // Priority 1: Refill (WAIT_REFILL MSHRs, including BYPASS_RD routed through S0->S1->S2)
  for (size_t i = 0; i < bk.snap_mshr.size(); ++i) {
    const MshrEnt &m = bk.snap_mshr[i];
    if (m.state != MshrState::WAIT_REFILL || m.stale_drop) continue;
    if (refill_in_tp(uint8_t(i))) continue;
    const uint64_t line = line_of(m.addr);
    if (m.is_bypass) {
      if (avail_rout < m.waiter_cnt) continue;
    } else {
      if (bk.snap_line_in_tag_pipe(line)) continue;
      if (avail_vqd < 1u || avail_rout < m.waiter_cnt) continue;
    }
    PipeEnt op{};
    op.kind = OpKind::REFILL;
    op.addr = m.addr;
    op.mshr_slot = uint8_t(i);
    op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
    bk.tag_pipe.push_back(op);
    return;
  }

  // Priority 2: L1D Writeback / Bypass Write (wr_q)
  if (bk.snap_wr_cnt != 0u) {
    const BankWrReq &w = bk.wr_q.front();
    const uint64_t line = line_of(w.addr);
    const uint32_t wset = set_of(w.addr);
    bool blocked = bk.snap_line_in_tag_pipe(line) || bk.snap_line_in_vqd(line) || (avail_vqd < 1u) ||
                   (!w.is_bypass && bk.snap_evict_set_haz(wset, set_shift_, set_mask_));
    int mark_stale_ms = -1;
    if (!blocked) {
      const int ms = bk.snap_find_mshr_by_line(line, false);
      if (ms >= 0) {
        const MshrEnt &mq = bk.snap_mshr[ms];
        if (!w.is_bypass && mq.is_pf && mq.waiter_cnt == 0u) {
          mark_stale_ms = ms;
        } else {
          blocked = true;
        }
      }
    }
    if (!blocked) {
      if (mark_stale_ms >= 0) {
        bk.mshr[mark_stale_ms].stale_drop = true;
      }
      PipeEnt op{};
      op.kind = w.is_bypass ? OpKind::BYPASS_WR : OpKind::CACHE_WR;
      op.master = w.master;
      op.addr = w.addr;
      op.total_size = w.total_size;
      op.id = w.id;
      op.wdata0 = w.wdata0;
      op.strb = w.strb;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      bk.tag_pipe.push_back(op);
      bk.wr_q.pop_front();
      return;
    }
  }

  // Helper to launch a read from ptw_q or rd_q (reads snapshot *_q only)
  auto try_launch_read = [&](std::deque<BankRdReq> &q, uint32_t snap_cnt, bool is_ptw) -> bool {
    if (snap_cnt == 0u) return false;
    const BankRdReq &r = q.front();
    const uint64_t line = line_of(r.addr);
    const uint32_t rset = set_of(r.addr);
    if (bk.snap_line_in_wr_q(line) || bk.snap_line_in_tag_pipe(line) || bk.snap_line_in_vqd(line) ||
        bk.snap_evict_set_haz(rset, set_shift_, set_mask_)) {
      return false;
    }

    const int ms = bk.snap_find_mshr_by_line(line, false);
    if (ms >= 0) {
      const MshrEnt &mq = bk.snap_mshr[ms];
      if (!r.is_bypass && !mq.is_bypass && mq.waiter_cnt < kMaxWaiters && !refill_in_tp(uint8_t(ms))) {
        MshrEnt &m = bk.mshr[ms];
        stats_.rd_access[r.master]++;
        stats_.rd_merge[r.master]++;
        if (mq.is_pf && mq.waiter_cnt == 0u) {
          stats_.pf_late++;
          const bool from_bingo = mq.pf_from_bingo;
          m.is_pf = false;
          if (r.master == MASTER_DCACHE_R) {
            on_dcache_pf_trigger(line, r.pc_hash, true, from_bingo);
          }
        }
        if (is_ptw) m.is_ptw = true;
        m.waiters[mq.waiter_cnt] = MshrWaiter{r.master, r.id, r.addr};
        m.waiter_cnt = uint8_t(mq.waiter_cnt + 1u);
        q.pop_front();
        return true;
      }
      return false;
    }

    const uint32_t min_mshr = is_ptw ? 1u : (1u + cfg_.ptw_res_mshr);
    if (avail_mshr >= min_mshr && avail_rout >= 1u) {
      PipeEnt op{};
      op.kind = r.is_bypass ? OpKind::BYPASS_RD : (is_ptw ? OpKind::PTW_RD : OpKind::DEMAND_RD);
      op.master = r.master;
      op.addr = r.addr;
      op.total_size = r.total_size;
      op.id = r.id;
      op.pc_hash = r.pc_hash;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      bk.tag_pipe.push_back(op);
      q.pop_front();
      return true;
    }
    return false;
  };

  // Priority 3: PTW Read
  if (try_launch_read(bk.ptw_q, bk.snap_ptw_cnt, true)) return;

  // Priority 4: L1D / L1I / Extra Demand Read
  if (try_launch_read(bk.rd_q, bk.snap_rd_cnt, false)) return;

  // Priority 5: L2 Prefetch (BOP / Bingo) — only when demand queues are idle
  if (bk.snap_pf_cnt != 0u && bk.snap_ptw_cnt == 0u && bk.snap_rd_cnt == 0u && bk.snap_wr_cnt == 0u) {
    const BankPfReq pf = bk.pf_q.front();
    const uint64_t line = line_of(pf.line_addr);
    const uint32_t pset = set_of(line);
    if (bk.snap_line_in_tag_pipe(line) || bk.snap_line_in_vqd(line) || bk.snap_find_mshr_by_line(line, true) >= 0) {
      bk.pf_q.pop_front();
      return;
    }
    const uint32_t pf_inflight = bk.snap_inflight_pf_count() + tp_pf;
    if (!bk.snap_evict_set_haz(pset, set_shift_, set_mask_) &&
        avail_mshr > (cfg_.pf_res_mshr + cfg_.ptw_res_mshr) && pf_inflight < cfg_.pf_max_inflight) {
      PipeEnt op{};
      op.kind = OpKind::PREFETCH;
      op.addr = line;
      op.from_bingo = pf.from_bingo;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      bk.tag_pipe.push_back(op);
      bk.pf_q.pop_front();
      return;
    }
  }
}

// ============================================================================
// Prefetcher Dispatch (BOP > Bingo -> Bank pf_q)
// ============================================================================

void AXI_L2::step_prefetchers() {
  bool bop_pop = false;
  bool bingo_pop = false;

  // Dispatch at most 1 candidate per cycle: ext_pf_q_ (L1-directed L2 far / Berti LLC) > Fair-RR(BOP <-> Bingo)
  auto try_dispatch_bop = [&]() -> bool {
    if (!cfg_.pf_bop_enable || bop_.q_empty()) return false;
    const uint64_t addr = static_cast<uint64_t>(bop_.q_head_line()) << 6;
    Bank &bk = banks_[bank_of(addr)];
    if (bk.snap_pf_cnt < cfg_.pf_q_depth) {
      bool dup = false;
      for (uint64_t ln : bk.snap_pf_lines) if (ln == addr) { dup = true; break; }
      if (!dup) bk.pf_q.push_back(BankPfReq{addr, false});
      bop_pop = true;
      return true;
    }
    return false;
  };
  auto try_dispatch_bingo = [&]() -> bool {
    if (!cfg_.pf_bingo_enable || bingo_.q_empty()) return false;
    const uint64_t addr = static_cast<uint64_t>(bingo_.q_head_line()) << 6;
    if (is_ram_line_ok(addr)) {
      Bank &bk = banks_[bank_of(addr)];
      if (bk.snap_pf_cnt < cfg_.pf_q_depth) {
        bool dup = false;
        for (uint64_t ln : bk.snap_pf_lines) if (ln == addr) { dup = true; break; }
        if (!dup) bk.pf_q.push_back(BankPfReq{addr, true});
        bingo_pop = true;
        return true;
      }
      return false;
    } else {
      bingo_pop = true; // drop out-of-RAM line
      return true;
    }
  };

  if (!ext_pf_q_.empty()) {
    const uint64_t addr = ext_pf_q_.front();
    Bank &bk = banks_[bank_of(addr)];
    if (bk.snap_pf_cnt < cfg_.pf_q_depth) {
      bool dup = false;
      for (uint64_t ln : bk.snap_pf_lines) if (ln == addr) { dup = true; break; }
      if (!dup) bk.pf_q.push_back(BankPfReq{addr, false});
      ext_pf_q_.pop_front();
    }
  } else if (bop_bingo_rr_) {
    if (try_dispatch_bingo()) bop_bingo_rr_ = false;
    else if (try_dispatch_bop()) bop_bingo_rr_ = true;
  } else {
    if (try_dispatch_bop()) bop_bingo_rr_ = true;
    else if (try_dispatch_bingo()) bop_bingo_rr_ = false;
  }

  // Enqueue registered external L2 prefetch input AFTER pop (matches l2_cache ext_pfq[32] dedup & drop-oldest)
  if (ext_pf_in_v_) {
    if (enabled_ && is_ram_line_ok(ext_pf_in_addr_)) {
      const uint64_t pa = line_of(ext_pf_in_addr_);
      bool dup = false;
      for (uint64_t q : ext_pf_q_) if (q == pa) { dup = true; break; }
      if (!dup) {
        if (ext_pf_q_.size() >= size_t(L2_EXT_PF_Q_DEPTH)) ext_pf_q_.pop_front();
        ext_pf_q_.push_back(pa);
      }
    }
    ext_pf_in_v_ = false;
    ext_pf_in_addr_ = 0;
  }

  // Wave 3B (W4): Feed 1-cycle registered event FFs into 2-stage pipelined BopHw and BingoHw
  if (cfg_.pf_bop_enable) {
    bop_.tick(bop_pop, pf_ev_fill_v_q_, pf_ev_fill_pf_q_, pf_ev_fill_line_q_,
              pf_ev_trig_v_q_, pf_ev_trig_line_q_);
    if (pf_ev_trig_v_q_ && pf_ev_trig_bop_pf_q_) bop_.stats_useful++;
  }

  if (cfg_.pf_bingo_enable) {
    bingo_.tick(bingo_pop, pf_ev_bingo_sent_q_,
                pf_ev_trig_v_q_, pf_ev_trig_pf_q_, pf_ev_trig_line_q_, pf_ev_trig_pch_q_,
                pf_ev_evict_v_, pf_ev_evict_line_);
  }

  // Latch current cycle's bank events for next cycle (evict_v is latched inside BingoHw)
  pf_ev_trig_v_q_ = pf_ev_trig_v_;
  pf_ev_trig_pf_q_ = pf_ev_trig_pf_;
  pf_ev_trig_bop_pf_q_ = pf_ev_trig_bop_pf_;
  pf_ev_trig_line_q_ = pf_ev_trig_line_;
  pf_ev_trig_pch_q_ = pf_ev_trig_pch_;
  pf_ev_fill_v_q_ = pf_ev_fill_v_;
  pf_ev_fill_pf_q_ = pf_ev_fill_pf_;
  pf_ev_fill_line_q_ = pf_ev_fill_line_;
  pf_ev_bingo_sent_q_ = pf_ev_bingo_sent_;
}

// ============================================================================
// Upstream Egress & Ingress
// ============================================================================

void AXI_L2::step_upstream_egress(const ReadMasterPort_t read_ports[NUM_READ_MASTERS],
                                  const WriteMasterPort_t write_ports[NUM_WRITE_MASTERS]) {
  // 1. Pop consumed upstream responses
  // Note: ic_pop is NOT gated by !ic_switch_hold_ so if ICache accepts the
  // adapter-latched response during the 1-cycle hold window, it is popped cleanly.
  const bool ic_cur_v = ic_sel_ ? !ic_pf_q_.empty() : !ic_dem_q_.empty();
  const bool ic_pop = ic_cur_v && read_ports[MASTER_ICACHE].resp.ready;
  if (ic_pop) {
    if (ic_sel_) ic_pf_q_.pop_front();
    else         ic_dem_q_.pop_front();
  }
  for (uint32_t m = 1; m < NUM_READ_MASTERS; ++m) {
    if (!up_r_q_[m].empty() && read_ports[m].resp.ready) {
      up_r_q_[m].pop_front();
    }
  }
  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    if (!up_b_q_[w].empty() && write_ports[w].resp.ready) {
      up_b_q_[w].pop_front();
    }
  }

  // 2. Drain up to 1 ready read response per destination queue (RR across banks, WR_PORTS=1)
  bool ic_dem_pushed = false;
  bool ic_pf_pushed = false;
  bool up_r_pushed[NUM_READ_MASTERS]{};
  for (uint32_t k = 0; k < cfg_.banks; ++k) {
    const uint32_t b = (up_r_rr_ + k) % cfg_.banks;
    Bank &bk = banks_[b];
    if (!bk.r_out_q.empty()) {
      const BankROut &ro = bk.r_out_q.front();
      UpReadResp r{};
      r.id = ro.id;
      r.data.clear();
      r.data[0] = ro.data0;
      if (ro.master == MASTER_ICACHE) {
        if ((ro.id & 8u) == 0u) {
          if (!ic_dem_pushed && ic_dem_q_.size() < kIcRQDepth) {
            ic_dem_q_.push_back(r);
            ic_dem_pushed = true;
            bk.r_out_q.pop_front();
          }
        } else {
          if (!ic_pf_pushed && ic_pf_q_.size() < kIcRQDepth) {
            ic_pf_q_.push_back(r);
            ic_pf_pushed = true;
            bk.r_out_q.pop_front();
          }
        }
      } else {
        const size_t rq_cap = (ro.master == MASTER_DCACHE_R) ? size_t(kUpDcRQDepth) : size_t(kUpRQDepth);
        if (!up_r_pushed[ro.master] && up_r_q_[ro.master].size() < rq_cap) {
          up_r_q_[ro.master].push_back(r);
          up_r_pushed[ro.master] = true;
          bk.r_out_q.pop_front();
        }
      }
    }
  }
  up_r_rr_ = (up_r_rr_ + 1u) % cfg_.banks;

  // 3. MASTER_ICACHE 2:1 priority arbitration (Demand > Prefetch) + race-free HoL escape hatch
  const bool prev_switch_hold = ic_switch_hold_;
  ic_switch_hold_ = false;
  if (!ic_cur_v || ic_pop) {
    ic_front_stall_ = 0;
    ic_sel_ = !ic_dem_q_.empty() ? false : (!ic_pf_q_.empty() ? true : false);
  } else if (prev_switch_hold) {
    ic_front_stall_ = 0;
    if (ic_sel_ && !ic_dem_q_.empty()) ic_sel_ = false;
  } else if (ic_sel_) {
    if (ic_front_stall_ < 255u) ic_front_stall_++;
    if (ic_front_stall_ >= 16u && !ic_dem_q_.empty()) ic_switch_hold_ = true;
  } else {
    ic_front_stall_ = 0;
  }
}

void AXI_L2::step_upstream_ingress(const ReadMasterPort_t read_ports[NUM_READ_MASTERS],
                                   const WriteMasterPort_t write_ports[NUM_WRITE_MASTERS]) {
  // 1. Dispatch captured up_wr_q slots -> MMIO or target Bank wr_q (uses registered wr_cnt_q snapshot)
  // Wave 3B (W16b): snapshot start-of-cycle up_wr_q validity/line for decoupled Step 6.2 RAW hazard check
  bool snap_up_wr_v[NUM_WRITE_MASTERS]{};
  uint64_t snap_up_wr_line[NUM_WRITE_MASTERS]{};
  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    snap_up_wr_v[w] = up_wr_q_[w].valid;
    snap_up_wr_line[w] = line_of(up_wr_q_[w].addr);
  }
  uint32_t wr_cnt_cur[8]{};
  uint32_t ptw_cnt_cur[8]{};
  uint32_t rd_cnt_cur[8]{};
  for (uint32_t b = 0; b < cfg_.banks; ++b) {
    wr_cnt_cur[b]  = banks_[b].snap_wr_cnt;
    ptw_cnt_cur[b] = banks_[b].snap_ptw_cnt;
    rd_cnt_cur[b]  = banks_[b].snap_rd_cnt;
  }
  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    if (!up_wr_q_[w].valid) continue;
    const UpWrSlot &s = up_wr_q_[w];
    if (is_mmio_addr(s.addr)) {
      if (!mmio_wr_.active) {
        mmio_wr_ = {};
        mmio_wr_.active = true;
        mmio_wr_.master = uint8_t(w);
        mmio_wr_.up_id = s.id;
        mmio_wr_.addr = s.addr;
        mmio_wr_.size_code = size_code_of(s.total_size);
        mmio_wr_.wdata0 = s.wdata[0];
        mmio_wr_.wstrb4 = uint8_t(uint64_t(s.wstrb) & 0xfu);
        up_wr_q_[w].valid = false;
      }
      continue;
    }
    const uint64_t strb64 = uint64_t(s.wstrb);
    const bool full_cacheable = !s.bypass && (s.total_size == 63u) && ((s.addr & 63u) == 0u) &&
                                (strb64 == ~0ull) && is_ram_line_ok(s.addr);
    const uint32_t wb = bank_of(s.addr);
    Bank &bk = banks_[wb];
    const bool can_push = wr_cnt_cur[wb] < kBankWrQDepth;
    // Wave 3B (W16b): check registered snap_up_b_cnt_ < (kUpBQDepth - 1) to decouple Step 2.4 B-channel
    const bool can_post_b = !full_cacheable || (snap_up_b_cnt_[w] < (kUpBQDepth - 1u));
    if (can_push && can_post_b) {
      BankWrReq req{};
      req.master = uint8_t(w);
      req.addr = s.addr;
      req.total_size = s.total_size;
      req.id = s.id;
      req.is_bypass = !full_cacheable;
      req.wdata0 = s.wdata[0];
      req.strb = strb64;
      bk.wr_q.push_back(req);
      wr_cnt_cur[wb]++;
      if (full_cacheable) {
        up_b_q_[w].push_back(UpWriteResp{s.id, sim_ddr::AXI_RESP_OKAY});
      }
      up_wr_q_[w].valid = false;
    }
  }

  // 2. Dispatch captured up_rd_q slots -> MMIO or target Bank ptw_q / rd_q (uses registered ptw/rd_cnt_q snapshot)
  for (uint32_t k = 0; k < NUM_READ_MASTERS; ++k) {
    const uint32_t m = (up_rd_rr_ + k) % NUM_READ_MASTERS;
    if (!up_rd_q_[m].valid) continue;
    const UpRdSlot &s = up_rd_q_[m];
    if (is_mmio_addr(s.addr)) {
      if (!mmio_rd_.active) {
        mmio_rd_ = {};
        mmio_rd_.active = true;
        mmio_rd_.master = uint8_t(m);
        mmio_rd_.up_id = s.id;
        mmio_rd_.addr = s.addr;
        mmio_rd_.size_code = size_code_of(s.total_size);
        up_rd_q_[m].valid = false;
      }
      continue;
    }
    // Preserve RAW ordering against any start-of-cycle captured write to the same line (W16b decoupled)
    const uint64_t line = line_of(s.addr);
    bool wr_haz = false;
    for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
      if (snap_up_wr_v[w] && snap_up_wr_line[w] == line) { wr_haz = true; break; }
    }
    if (wr_haz) continue;

    const bool cacheable = !s.bypass && (s.total_size == 63u) && ((s.addr & 63u) == 0u) && is_ram_line_ok(s.addr);
    const uint32_t rb = bank_of(s.addr);
    Bank &bk = banks_[rb];
    if (m == MASTER_PTW_R && cacheable) {
      if (ptw_cnt_cur[rb] < kBankRdQDepth) {
        bk.ptw_q.push_back(BankRdReq{uint8_t(m), s.addr, s.total_size, s.id, false, s.pc_hash});
        ptw_cnt_cur[rb]++;
        up_rd_q_[m].valid = false;
      }
    } else if (rd_cnt_cur[rb] < kBankRdQDepth) {
      bk.rd_q.push_back(BankRdReq{uint8_t(m), s.addr, s.total_size, s.id, !cacheable, s.pc_hash});
      rd_cnt_cur[rb]++;
      up_rd_q_[m].valid = false;
    }
  }
  up_rd_rr_ = (up_rd_rr_ + 1u) % NUM_READ_MASTERS;

  // 3. Accept new upstream read/write requests into free slots
  for (uint32_t m = 0; m < NUM_READ_MASTERS; ++m) {
    const bool same_cycle = (m == MASTER_DCACHE_R);
    const bool can_acc = !up_rd_q_[m].valid && (same_cycle || !rd_acc_q_[m]);
    if (can_acc && read_ports[m].req.valid) {
      up_rd_q_[m].valid = true;
      up_rd_q_[m].addr = read_ports[m].req.addr;
      up_rd_q_[m].total_size = read_ports[m].req.total_size;
      up_rd_q_[m].id = read_ports[m].req.id;
      up_rd_q_[m].bypass = read_ports[m].req.bypass;
      up_rd_q_[m].pc_hash = (m == MASTER_DCACHE_R) ? read_ports[m].req.pc_hash : uint16_t(0);
      rd_acc_q_[m] = true;
      rd_acc_id_q_[m] = read_ports[m].req.id;
    } else {
      rd_acc_q_[m] = false;
      rd_acc_id_q_[m] = 0;
    }
  }

  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    const bool same_cycle = (w == MASTER_DCACHE_W);
    const bool can_acc = !up_wr_q_[w].valid && (same_cycle || !wr_acc_q_[w]);
    if (can_acc && write_ports[w].req.valid) {
      up_wr_q_[w].valid = true;
      up_wr_q_[w].addr = write_ports[w].req.addr;
      up_wr_q_[w].total_size = write_ports[w].req.total_size;
      up_wr_q_[w].id = write_ports[w].req.id;
      up_wr_q_[w].bypass = write_ports[w].req.bypass;
      up_wr_q_[w].wdata = write_ports[w].req.wdata;
      up_wr_q_[w].wstrb = write_ports[w].req.wstrb;
      wr_acc_q_[w] = true;
    } else {
      wr_acc_q_[w] = false;
    }
  }
}

// ============================================================================
// Downstream DDR / L3 & MMIO Stepping
// ============================================================================

void AXI_L2::step_downstream_ddr() {
  // 1. AR handshake completion
  if (dn_ar_.valid && dn_ddr_io.ar.arready) {
    MshrEnt &m = banks_[dn_ar_.bank].mshr[dn_ar_.slot];
    if (m.state == MshrState::WAIT_AR) {
      m.state = MshrState::WAIT_R;
      m.beats_done = 0u;
    }
    dn_ar_.valid = false;
  }

  // 2. Receive R beat (rready is always true; ID = {bank[2:0], slot[2:0]})
  if (dn_ddr_io.r.rvalid) {
    const uint8_t rid = uint8_t(dn_ddr_io.r.rid);
    const uint32_t b = (rid >> 3) & 0x7u;
    const uint32_t slot = rid & 0x7u;
    assert(b < cfg_.banks && slot < banks_[b].mshr.size());
    MshrEnt &m = banks_[b].mshr[slot];
    assert(m.state == MshrState::WAIT_R);
    if (m.beats_done == 0u) {
      m.rdata0 = axi_compat::get_u32(dn_ddr_io.r.rdata, 0);
    }
    m.beats_done++;
    if (dn_ddr_io.r.rlast || m.beats_done > m.len) {
      m.state = MshrState::WAIT_REFILL;
    }
  }

  // 3. AW / W handshake completion
  if (dn_wr_.act) {
    if (!dn_wr_.aw_done && dn_ddr_io.aw.awready) {
      dn_wr_.aw_done = true;
    } else if (dn_wr_.aw_done && !dn_wr_.w_done && dn_ddr_io.w.wready) {
      if (dn_wr_.beat == dn_wr_.len) {
        dn_wr_.w_done = true;
        banks_[dn_wr_.bank].vqd[dn_wr_.slot].state = VqdState::WAIT_B;
        dn_wr_.act = false;
      } else {
        dn_wr_.beat++;
      }
    }
  }

  // 4. Receive B response (ID = {clean_victim[6], bank[5:3], slot[2:0]})
  if (dn_ddr_io.b.bvalid) {
    const uint8_t bid = uint8_t(dn_ddr_io.b.bid) & ~kAxiCleanVictimIdBit;
    const uint32_t b = (bid >> 3) & 0x7u;
    const uint32_t slot = bid & 0x7u;
    assert(b < cfg_.banks && slot < banks_[b].vqd.size());
    VqdEnt &v = banks_[b].vqd[slot];
    assert(v.state == VqdState::WAIT_B);
    if (v.is_bypass) {
      up_b_q_[v.master].push_back(UpWriteResp{v.up_id, uint8_t(dn_ddr_io.b.bresp)});
    }
    v = VqdEnt{};
  }

  // 5. Launch next downstream AR (priority: PTW > Demand/Bypass > Prefetch; reads registered snapshot *_q)
  if (!dn_ar_.valid) {
    bool any_ar = false;
    for (const auto &bk : banks_) if (bk.snap_any_wait_ar) { any_ar = true; break; }
    if (any_ar) {
      const bool ar_just_hs = snap_dn_ar_.valid && dn_ddr_io.ar.arready;
      auto try_pick_ar = [&](int prio) -> bool {
        for (uint32_t k = 0; k < cfg_.banks; ++k) {
          const uint32_t b = (dn_ar_rr_ + k) % cfg_.banks;
          Bank &bk = banks_[b];
          if (!bk.snap_any_wait_ar) continue;
          for (size_t i = 0; i < bk.snap_mshr.size(); ++i) {
            const MshrEnt &m = bk.snap_mshr[i];
            if (m.state != MshrState::WAIT_AR || m.stale_drop) continue;
            if (ar_just_hs && snap_dn_ar_.bank == uint8_t(b) && snap_dn_ar_.slot == uint8_t(i)) continue;
            const bool is_pure_pf = (m.is_pf && m.waiter_cnt == 0u);
            if (prio == 0 && !m.is_ptw) continue;
            if (prio == 1 && (m.is_ptw || is_pure_pf)) continue;
            if (prio == 2 && !is_pure_pf) continue;
            if (bk.snap_line_in_vqd(line_of(m.addr))) continue;
            dn_ar_.valid = true;
            dn_ar_.bank = uint8_t(b);
            dn_ar_.slot = uint8_t(i);
            dn_ar_.id = uint8_t((b << 3) | i);
            dn_ar_.addr = m.addr;
            dn_ar_.len = m.len;
            dn_ar_.is_bypass = m.is_bypass;
            dn_ar_rr_ = (b + 1u) % cfg_.banks;
            return true;
          }
        }
        return false;
      };
      if (!try_pick_ar(0)) {
        if (!try_pick_ar(1)) try_pick_ar(2);
      }
    }
  }

  // 6. Launch next downstream AW+W (round-robin across banks; reads registered snapshot *_q)
  if (!dn_wr_.act) {
    bool any_aw = false;
    for (const auto &bk : banks_) if (bk.snap_any_wait_aw) { any_aw = true; break; }
    if (any_aw) {
      const bool w_just_last = snap_dn_wr_.act && snap_dn_wr_.aw_done && !snap_dn_wr_.w_done &&
                               dn_ddr_io.w.wready && (snap_dn_wr_.beat == snap_dn_wr_.len);
      for (uint32_t k = 0; k < cfg_.banks; ++k) {
        const uint32_t b = (dn_aw_rr_ + k) % cfg_.banks;
        Bank &bk = banks_[b];
        if (!bk.snap_any_wait_aw) continue;
        for (size_t i = 0; i < bk.snap_vqd.size(); ++i) {
          const VqdEnt &v = bk.snap_vqd[i];
          if (v.state != VqdState::WAIT_AW) continue;
          if (w_just_last && snap_dn_wr_.bank == uint8_t(b) && snap_dn_wr_.slot == uint8_t(i)) continue;
          const int ms = bk.snap_find_mshr_by_line(line_of(v.addr), true);
          if (ms >= 0 && bk.snap_mshr[ms].state != MshrState::WAIT_AR) continue;
          dn_wr_.act = true;
          dn_wr_.aw_done = false;
          dn_wr_.w_done = false;
          dn_wr_.bank = uint8_t(b);
          dn_wr_.slot = uint8_t(i);
          dn_wr_.id = uint8_t(((b & 0x7u) << 3) | (i & 0x7u) | (v.is_clean_victim ? kAxiCleanVictimIdBit : 0u));
          dn_wr_.addr = v.addr;
          dn_wr_.len = v.len;
          dn_wr_.beat = 0u;
          dn_wr_.is_bypass = v.is_bypass;
          dn_wr_.wdata0 = v.wdata0;
          dn_wr_.strb = v.strb;
          dn_aw_rr_ = (b + 1u) % cfg_.banks;
          return;
        }
      }
    }
  }
}

void AXI_L2::step_downstream_mmio() {
  if (mmio_rd_.active) {
    if (!mmio_rd_.ar_done) {
      if (dn_mmio_io.ar.arready) mmio_rd_.ar_done = true;
    } else if (dn_mmio_io.r.rvalid && (up_r_q_[mmio_rd_.master].size() < kUpRQDepth)) {
      UpReadResp r{};
      r.id = mmio_rd_.up_id;
      r.data.clear();
      r.data[0] = axi_compat::get_u32(dn_mmio_io.r.rdata, 0);
      up_r_q_[mmio_rd_.master].push_back(r);
      mmio_rd_ = {};
    }
  }

  if (mmio_wr_.active) {
    if (!mmio_wr_.aw_done) {
      if (dn_mmio_io.aw.awready) mmio_wr_.aw_done = true;
    } else if (!mmio_wr_.w_done) {
      if (dn_mmio_io.w.wready) mmio_wr_.w_done = true;
    } else if (dn_mmio_io.b.bvalid && (up_b_q_[mmio_wr_.master].size() < kUpBQDepth)) {
      up_b_q_[mmio_wr_.master].push_back(UpWriteResp{mmio_wr_.up_id, uint8_t(dn_mmio_io.b.bresp)});
      mmio_wr_ = {};
    }
  }
}

// ============================================================================
// Clock Edge Update (seq)
// ============================================================================

void AXI_L2::seq() {
  if (!enabled_) return;

  auto is_globally_idle = [&](bool banks_idle) -> bool {
    if (!banks_idle || dn_ar_.valid || dn_wr_.act || mmio_rd_.active || mmio_wr_.active ||
        !ic_dem_q_.empty() || !ic_pf_q_.empty() || ic_sel_ || ic_switch_hold_ || ic_front_stall_ != 0 ||
        !ext_pf_q_.empty() || ext_pf_in_v_ ||
        pf_ev_trig_v_q_ || pf_ev_fill_v_q_ || pf_ev_bingo_sent_q_ ||
        dn_ddr_io.r.rvalid || dn_ddr_io.b.bvalid || dn_mmio_io.r.rvalid || dn_mmio_io.b.bvalid) {
      return false;
    }
    if (cfg_.pf_bop_enable && !bop_.is_idle()) return false;
    if (cfg_.pf_bingo_enable && !bingo_.is_idle()) return false;
    for (uint32_t m = 0; m < NUM_READ_MASTERS; ++m) {
      if (up_rd_q_[m].valid || rd_acc_q_[m] || !up_r_q_[m].empty() || read_ports[m].req.valid) return false;
    }
    for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
      if (up_wr_q_[w].valid || wr_acc_q_[w] || !up_b_q_[w].empty() || write_ports[w].req.valid) return false;
    }
    return true;
  };

  if (is_globally_idle(all_banks_idle_)) {
    up_r_rr_ = (up_r_rr_ + 1u) % cfg_.banks;
    up_rd_rr_ = (up_rd_rr_ + 1u) % NUM_READ_MASTERS;
    return;
  }

  pf_ev_trig_v_ = false;
  pf_ev_trig_pf_ = false;
  pf_ev_trig_bop_pf_ = false;
  pf_ev_trig_line_ = 0;
  pf_ev_trig_pch_ = 0;
  pf_ev_fill_v_ = false;
  pf_ev_fill_pf_ = false;
  pf_ev_fill_line_ = 0;
  pf_ev_evict_v_ = false;
  pf_ev_evict_line_ = 0;
  pf_ev_bingo_sent_ = false;

  // 0. Capture start-of-cycle registered snapshots (*_q) for decoupled Steps 2-6
  snap_dn_ar_ = dn_ar_;
  snap_dn_wr_ = dn_wr_;
  for (uint32_t w = 0; w < NUM_WRITE_MASTERS; ++w) {
    snap_up_b_cnt_[w] = uint32_t(up_b_q_[w].size());
  }
  bool all_banks_idle = true;
  for (auto &bk : banks_) {
    if (!(bk.snap_idle_clean && bk.ptw_q.empty() && bk.rd_q.empty() && bk.wr_q.empty() && bk.pf_q.empty())) {
      bk.capture_snapshot(set_shift_, set_mask_);
    }
    if (!bk.snap_idle_clean) all_banks_idle = false;
  }
  if (is_globally_idle(all_banks_idle)) {
    all_banks_idle_ = true;
    up_r_rr_ = (up_r_rr_ + 1u) % cfg_.banks;
    up_rd_rr_ = (up_rd_rr_ + 1u) % NUM_READ_MASTERS;
    return;
  }
  all_banks_idle_ = false;

  // 1. Egress: pop consumed upstream responses & drain bank r_out_q
  step_upstream_egress(read_ports, write_ports);
  // 2. Downstream: step DDR/L3 and MMIO AXI4 channels
  step_downstream_ddr();
  step_downstream_mmio();
  // 3. Advance per-bank Tag/Data pipelines (skip idle banks)
  for (auto &bk : banks_) {
    if (!bk.tag_pipe.empty() || !bk.data_pipe.empty() || bk.tag_wr_busy_q || bk.data_rd_hold_q ||
        bk.ev_st_q != EvState::IDLE || bk.snap_any_stale_drop) {
      step_bank_pipes(bk);
    }
  }
  // 4. Per-bank S0 arbitration (Refill > Write > PTW > Demand > Prefetch; skip empty banks)
  for (auto &bk : banks_) {
    if (bk.snap_any_wait_refill || bk.snap_wr_cnt != 0u || bk.snap_ptw_cnt != 0u ||
        bk.snap_rd_cnt != 0u || bk.snap_pf_cnt != 0u) {
      step_bank_s0(bk);
    }
  }
  // 5. Prefetchers (BOP + Bingo 4KB)
  step_prefetchers();
  // 6. Upstream ingress: dispatch captured slots & accept new requests
  step_upstream_ingress(read_ports, write_ports);
}

} // namespace axi_interconnect
