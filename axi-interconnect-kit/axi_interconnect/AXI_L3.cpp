#include "AXI_L3.h"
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
  tag_pipe.clear();
  data_pipe.clear();
  mshr.assign(cfg.mshr_per_slice, MshrEnt{});
  vqd.assign(cfg.vqd_per_slice, VqdEnt{});
  tag_port_used = false;
  data_port_used = false;
  ev_pend = false;
  s2_stalled = false;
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

int AXI_L3::Slice::find_mshr_by_line(uint32_t line, bool include_stale) const {
  for (size_t i = 0; i < mshr.size(); ++i) {
    const auto &m = mshr[i];
    if (m.state == MshrState::FREE) continue;
    if (!include_stale && m.stale_drop) continue;
    if ((m.addr & ~63u) == line) return int(i);
  }
  return -1;
}

bool AXI_L3::Slice::line_in_tag_pipe(uint32_t line) const {
  for (const auto &p : tag_pipe) {
    if (p.kind != OpKind::NONE && (p.addr & ~63u) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::line_in_vqd(uint32_t line) const {
  for (const auto &v : vqd) {
    if (v.state != VqdState::FREE && (v.addr & ~63u) == line) return true;
  }
  return false;
}

bool AXI_L3::Slice::line_in_wr_q(uint32_t line) const {
  for (const auto &w : wr_q) {
    if ((w.addr & ~63u) == line) return true;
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
  for (auto &e : ent) e = Ent{};
}

void AXI_L3::StreamPrefetcher::touch_plru(uint32_t idx) {
  uint32_t node = 0;
  for (int lvl = 4; lvl >= 0; --lvl) {
    const uint32_t dir = (idx >> lvl) & 1u;
    if (dir == 0u) plru_bits |= (1u << node);
    else           plru_bits &= ~(1u << node);
    node = (node << 1u) + 1u + dir;
  }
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

void AXI_L3::StreamPrefetcher::train(uint32_t addr, bool is_miss) {
  if (!enabled) return;
  const uint32_t line = addr >> 6;
  int hit = -1;
  for (uint32_t i = 0; i < kMaxEntries; ++i) {
    if (!ent[i].valid) continue;
    const int64_t diff = int64_t(line) - int64_t(ent[i].last_line);
    if (ent[i].dir == 0) {
      if (diff != 0 && std::llabs(diff) <= 4 && (line >> 6) == (ent[i].last_line >> 6)) {
        hit = int(i);
        break;
      }
    } else {
      const int64_t step = diff * int64_t(ent[i].dir);
      if (step >= 1 && step <= int64_t(max_dist) + 4) {
        hit = int(i);
        break;
      }
    }
  }
  if (hit >= 0) {
    Ent &e = ent[hit];
    touch_plru(uint32_t(hit));
    if (e.dir == 0) {
      e.dir = (line > e.last_line) ? 1 : -1;
      e.conf = 1;
      e.last_line = line;
      e.pf_line = line;
    } else {
      if (e.conf < 3u) e.conf++;
      e.last_line = line;
      if ((e.dir > 0 && e.pf_line < line) || (e.dir < 0 && e.pf_line > line)) {
        e.pf_line = line;
      }
    }
    const uint32_t target_dist = (e.conf == 1u) ? 4u : (e.conf == 2u) ? 8u : max_dist;
    const int64_t ahead = (int64_t(e.pf_line) - int64_t(e.last_line)) * int64_t(e.dir);
    if (ahead < int64_t(target_dist)) {
      const uint32_t room = uint32_t(int64_t(target_dist) - ahead);
      const uint32_t add = std::min<uint32_t>(degree, room);
      e.pend_cnt = uint8_t(std::min<uint32_t>(uint32_t(e.pend_cnt) + add, room));
    }
  } else if (is_miss) {
    uint32_t vic = kMaxEntries;
    for (uint32_t i = 0; i < kMaxEntries; ++i) {
      if (!ent[i].valid) { vic = i; break; }
    }
    if (vic == kMaxEntries) vic = pick_plru();
    ent[vic] = Ent{true, 0, 0, line, line, 0};
    touch_plru(vic);
  }
}

bool AXI_L3::StreamPrefetcher::pop_candidate(uint32_t &out_addr) {
  if (!enabled) return false;
  for (uint32_t k = 0; k < kMaxEntries; ++k) {
    const uint32_t idx = (emit_rr + k) % kMaxEntries;
    Ent &e = ent[idx];
    if (!e.valid || e.dir == 0 || e.pend_cnt == 0) continue;
    const uint32_t target_dist = (e.conf == 1u) ? 4u : (e.conf == 2u) ? 8u : max_dist;
    const int64_t ahead = (int64_t(e.pf_line) - int64_t(e.last_line)) * int64_t(e.dir);
    if (ahead >= int64_t(target_dist)) {
      e.pend_cnt = 0;
      continue;
    }
    const int64_t next_line_s = int64_t(e.pf_line) + int64_t(e.dir);
    if (next_line_s < 0 || next_line_s >= (1ll << 26)) {
      e.pend_cnt = 0;
      continue;
    }
    const uint32_t next_line = uint32_t(next_line_s);
    if (e.conf < 2u && (next_line >> 6) != (e.last_line >> 6)) {
      e.pend_cnt = 0;
      continue;
    }
    const uint32_t paddr = next_line << 6;
    if (!AXI_L3::is_ram_line_ok(paddr) || uint64_t(paddr) + 64ull > ram_max_addr) {
      e.pend_cnt = 0;
      continue;
    }
    e.pf_line = next_line;
    e.pend_cnt--;
    emit_rr = (idx + 1u) % kMaxEntries;
    out_addr = paddr;
    return true;
  }
  return false;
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

void AXI_L3::warm_access(uint32_t addr, bool is_write) {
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
  std::fprintf(stderr, "[L3-DBG] up(ar=%zu aw=%zu w=%zu r=%zu b=%zu) dn_ar(v=%d s=%u sl=%u a=0x%08x) dn_wr(act=%d aw=%d w=%d s=%u sl=%u a=0x%08x)\n",
               up_ar_q_.size(), up_aw_q_.size(), up_w_q_.size(), up_r_q_.size(), up_b_q_.size(),
               (int)dn_ar_.valid, dn_ar_.slice, dn_ar_.slot, dn_ar_.addr,
               (int)dn_wr_.act, (int)dn_wr_.aw_done, (int)dn_wr_.w_done, dn_wr_.slice, dn_wr_.slot, dn_wr_.addr);
  for (const auto &sl : slices_) {
    std::fprintf(stderr, "  slice[%u] rd_q=%zu wr_q=%zu tp=%zu dp=%zu rout=%zu\n",
                 sl.id, sl.rd_q.size(), sl.wr_q.size(), sl.tag_pipe.size(), sl.data_pipe.size(), sl.r_out_q.size());
    for (size_t i = 0; i < sl.mshr.size(); ++i) {
      const auto &m = sl.mshr[i];
      if (m.state != MshrState::FREE)
        std::fprintf(stderr, "    mshr[%zu] st=%d a=0x%08x wcnt=%u pf=%d stale=%d\n",
                     i, (int)m.state, m.addr, m.waiter_cnt, (int)m.is_pf, (int)m.stale_drop);
    }
    for (size_t i = 0; i < sl.vqd.size(); ++i) {
      const auto &v = sl.vqd[i];
      if (v.state != VqdState::FREE)
        std::fprintf(stderr, "    vqd[%zu] st=%d a=0x%08x byp=%d\n",
                     i, (int)v.state, v.addr, (int)v.is_bypass);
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
                         ? ((dn_ar_.is_bypass && dn_ar_.len == 0u) ? (dn_ar_.addr & ~31u) : dn_ar_.addr)
                         : 0;
  dn_io.ar.arlen   = dn_ar_.valid ? dn_ar_.len : 0;
  dn_io.ar.arsize  = sim_ddr::AXI_SIZE_CODE;
  dn_io.ar.arburst = sim_ddr::AXI_BURST_INCR;
  dn_io.r.rready   = true;

  dn_io.aw.awvalid = dn_wr_.act && !dn_wr_.aw_done;
  dn_io.aw.awid    = dn_io.aw.awvalid ? dn_wr_.id : 0;
  dn_io.aw.awaddr  = dn_io.aw.awvalid
                         ? ((dn_wr_.is_bypass && dn_wr_.len == 0u) ? (dn_wr_.addr & ~31u) : dn_wr_.addr)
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

void AXI_L3::resolve_slice_op(Slice &sl, PipeEnt &op) {
  const uint32_t set = set_of(op.addr);
  const uint32_t tag = tag_of(op.addr);
  const size_t base = size_t(set) * sl.ways;

  int hit_way = -1;
  for (uint32_t w = 0; w < sl.ways; ++w) {
    if (sl.valid[base + w] && sl.tag[base + w] == tag) {
      hit_way = int(w);
      break;
    }
  }

  const uint32_t ret_lat = cfg_.data_lat + cfg_.resp_extra_lat;

  switch (op.kind) {
    case OpKind::DEMAND_RD: {
      stats_.rd_access++;
      if (hit_way >= 0) {
        stats_.rd_hit++;
        sl.tag_port_used = true;
        sl.data_port_used = true;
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
        const int slot = sl.find_free_mshr();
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
        sl.data_port_used = true;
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
        const int slot = sl.find_free_mshr();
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
        const int slot = sl.find_free_mshr();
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
      sl.tag_port_used = true;
      sl.data_port_used = true;
      const bool clean_vic = op.is_clean_victim;
      if (clean_vic) stats_.clean_vic_install++;
      if (hit_way >= 0) {
        stats_.wr_hit++;
        if (!clean_vic) sl.dirty[base + hit_way] = 1u; // clean victim never clears existing dirty bit
        sl.pf_bit[base + hit_way] = 0u;
        sl.rrpv[base + hit_way] = 0u;
        if (cfg_.track_data && !clean_vic) merge_line_bytes(sl.data[base + hit_way], op.data, op.strb);
      } else {
        stats_.wr_miss++;
        const uint32_t vic = rrip_pick_victim(sl, set);
        if (sl.valid[base + vic] && sl.dirty[base + vic]) {
          const int vslot = sl.find_free_vqd();
          assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on CACHE_WR");
          stats_.dirty_evicts++;
          if (cfg_.enforce_1rw_data) sl.ev_pend = true; // Cycle 1 reads dirty victim; Cycle 2 writes new line
          VqdEnt &v = sl.vqd[vslot];
          v.state = VqdState::WAIT_AW;
          v.addr = addr_of(sl.id, set, sl.tag[base + vic]);
          v.len = 1u;
          v.up_id = 0;
          v.is_bypass = false;
          v.strb = ~0ull;
          if (cfg_.track_data) v.data = sl.data[base + vic];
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
        sl.data_port_used = true;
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
      }
      const int vslot = sl.find_free_vqd();
      assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on BYPASS_WR");
      VqdEnt &v = sl.vqd[vslot];
      v.state = VqdState::WAIT_AW;
      v.addr = op.addr;
      v.len = op.len;
      v.up_id = op.up_id;
      v.is_bypass = true;
      v.strb = op.strb;
      if (cfg_.track_data) v.data = op.data;
      break;
    }

    case OpKind::REFILL: {
      MshrEnt &m = sl.mshr[op.mshr_slot];
      assert(m.state == MshrState::WAIT_REFILL);
      if (m.stale_drop) {
        stats_.pf_stale_drop++;
        m = MshrEnt{};
        break;
      }
      // Victim/Mostly-Exclusive mode: demand fills bypass L3 allocation (allocated when evicted from L2);
      // L3 prefetches still allocate in L3!
      const bool should_alloc = !m.is_bypass && (!cfg_.victim_mode || (m.is_pf && m.waiter_cnt == 0u));
      if (should_alloc) {
        sl.tag_port_used = true;
        sl.data_port_used = true;
        if (hit_way >= 0) {
          if (!sl.dirty[base + hit_way]) {
            if (cfg_.track_data) sl.data[base + hit_way] = m.data;
          }
          sl.rrpv[base + hit_way] = 0u;
        } else {
          const uint32_t vic = rrip_pick_victim(sl, set);
          if (sl.valid[base + vic] && sl.dirty[base + vic]) {
            const int vslot = sl.find_free_vqd();
            assert(vslot >= 0 && "AXI_L3: VQD credit invariant violated on REFILL");
            stats_.dirty_evicts++;
            if (cfg_.enforce_1rw_data) sl.ev_pend = true; // Cycle 1 reads dirty victim; Cycle 2 writes new line
            VqdEnt &v = sl.vqd[vslot];
            v.state = VqdState::WAIT_AW;
            v.addr = addr_of(sl.id, set, sl.tag[base + vic]);
            v.len = 1u;
            v.up_id = 0;
            v.is_bypass = false;
            v.strb = ~0ull;
            if (cfg_.track_data) v.data = sl.data[base + vic];
          }
          sl.valid[base + vic] = 1u;
          sl.tag[base + vic] = tag;
          sl.dirty[base + vic] = 0u;
          sl.pf_bit[base + vic] = (m.is_pf && m.waiter_cnt == 0) ? 1u : 0u;
          if (cfg_.track_data) sl.data[base + vic] = m.data;
          rrip_insert(sl, set, vic);
        }
      }
      for (uint8_t i = 0; i < m.waiter_cnt; ++i) {
        UpREnt resp{};
        resp.id = m.waiters[i].up_id;
        resp.len = m.waiters[i].len;
        resp.beat = 0u;
        if (cfg_.track_data) resp.data = m.data;
        sl.r_out_q.push_back(resp);
      }
      m = MshrEnt{};
      break;
    }

    default:
      break;
  }
}

// ============================================================================
// Slice Pipeline Advance & S0 Arbitration
// ============================================================================

void AXI_L3::step_slice_pipes(Slice &sl) {
  sl.tag_port_used = false;
  sl.data_port_used = sl.ev_pend; // Cycle 2 of dirty-victim eviction writes new line into 1RW Data SRAM
  sl.ev_pend = false;
  sl.s2_stalled = false;

  {
    std::vector<PipeEnt> next_dp;
    next_dp.reserve(sl.data_pipe.size());
    for (auto &d : sl.data_pipe) {
      if (d.delay_left == 0u) {
        UpREnt resp{};
        resp.id = d.up_id;
        resp.len = d.len;
        resp.beat = 0u;
        if (cfg_.track_data) resp.data = d.data;
        sl.r_out_q.push_back(resp);
      } else {
        d.delay_left--;
        next_dp.push_back(d);
      }
    }
    sl.data_pipe.swap(next_dp);
  }

  {
    std::vector<PipeEnt> next_tp;
    next_tp.reserve(sl.tag_pipe.size());
    for (auto &t : sl.tag_pipe) {
      if (t.delay_left == 0u) {
        const bool needs_data = (t.kind == OpKind::CACHE_WR || t.kind == OpKind::BYPASS_WR ||
                                 t.kind == OpKind::REFILL ||
                                 t.kind == OpKind::DEMAND_RD || t.kind == OpKind::BYPASS_RD);
        if (cfg_.enforce_1rw_data && sl.data_port_used && needs_data) {
          stats_.data_1rw_stalls++;
          sl.s2_stalled = true;
          next_tp.push_back(t);
        } else {
          resolve_slice_op(sl, t);
        }
      } else {
        if (!sl.s2_stalled) t.delay_left--;
        next_tp.push_back(t);
      }
    }
    sl.tag_pipe.swap(next_tp);
  }
}

void AXI_L3::step_slice_s0(Slice &sl) {
  uint32_t tp_mshr = 0, tp_pf = 0, tp_vqd = 0, tp_rout = 0;
  for (const auto &p : sl.tag_pipe) {
    if (p.kind == OpKind::DEMAND_RD || p.kind == OpKind::BYPASS_RD) {
      ++tp_mshr;
      ++tp_rout;
    } else if (p.kind == OpKind::PREFETCH) {
      ++tp_mshr;
      ++tp_pf;
    } else if (p.kind == OpKind::CACHE_WR || p.kind == OpKind::BYPASS_WR) {
      ++tp_vqd;
    } else if (p.kind == OpKind::REFILL) {
      const MshrEnt &m = sl.mshr[p.mshr_slot];
      if (!m.stale_drop && !m.is_bypass) ++tp_vqd;
      tp_rout += m.waiter_cnt;
    }
  }
  const uint32_t dp_rout = uint32_t(sl.data_pipe.size());
  const uint32_t free_mshr = sl.free_mshr_count();
  const uint32_t free_vqd = sl.free_vqd_count();
  const uint32_t avail_mshr = (free_mshr > tp_mshr) ? (free_mshr - tp_mshr) : 0u;
  const uint32_t avail_vqd  = (free_vqd  > tp_vqd)  ? (free_vqd  - tp_vqd)  : 0u;
  const uint32_t used_rout  = uint32_t(sl.r_out_q.size()) + dp_rout + tp_rout;
  const uint32_t avail_rout = (kSliceROutQDepth > used_rout) ? (kSliceROutQDepth - used_rout) : 0u;

  auto refill_in_tp = [&](uint8_t slot) {
    for (const auto &p : sl.tag_pipe) {
      if (p.kind == OpKind::REFILL && p.mshr_slot == slot) return true;
    }
    return false;
  };

  // Priority 1: Refill
  for (size_t i = 0; i < sl.mshr.size(); ++i) {
    MshrEnt &m = sl.mshr[i];
    if (m.state != MshrState::WAIT_REFILL) continue;
    if (refill_in_tp(uint8_t(i))) continue;
    const uint32_t line = line_of(m.addr);
    if (m.stale_drop) {
      stats_.pf_stale_drop++;
      m = MshrEnt{};
      return;
    }
    if (m.is_bypass) {
      if (avail_rout < m.waiter_cnt) continue;
      for (uint8_t w = 0; w < m.waiter_cnt; ++w) {
        UpREnt resp{};
        resp.id = m.waiters[w].up_id;
        resp.len = m.waiters[w].len;
        resp.beat = 0u;
        if (cfg_.track_data) resp.data = m.data;
        sl.r_out_q.push_back(resp);
      }
      m = MshrEnt{};
      return;
    }
    if (sl.s2_stalled || sl.tag_port_used) continue;
    if (sl.line_in_tag_pipe(line)) continue;
    if (avail_vqd < 1u || avail_rout < m.waiter_cnt) continue;
    PipeEnt op{};
    op.kind = OpKind::REFILL;
    op.addr = m.addr;
    op.mshr_slot = uint8_t(i);
    op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
    sl.tag_pipe.push_back(op);
    return;
  }

  // 1RW Tag/Meta SRAM exclusion & pipeline stall: S0 cannot launch a new Tag read while Tag pipe is stalled or writing Tag
  if (sl.s2_stalled || sl.tag_port_used) return;

  // Priority 2: L2 Writeback / Clean Victim / Bypass Write
  if (!sl.wr_q.empty()) {
    const SliceWrReq &w = sl.wr_q.front();
    const uint32_t line = line_of(w.addr);
    bool blocked = sl.line_in_tag_pipe(line) || sl.line_in_vqd(line) || (avail_vqd < 1u);
    if (!blocked) {
      const int ms = sl.find_mshr_by_line(line, false);
      if (ms >= 0) {
        MshrEnt &m = sl.mshr[ms];
        if (!w.is_bypass && m.is_pf && m.waiter_cnt == 0u) {
          if (m.state == MshrState::WAIT_AR && !(dn_ar_.valid && dn_ar_.slice == sl.id && dn_ar_.slot == uint8_t(ms))) {
            stats_.pf_stale_drop++;
            m = MshrEnt{};
          } else {
            m.stale_drop = true;
          }
        } else {
          blocked = true;
        }
      }
    }
    if (!blocked) {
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
      return;
    }
  }

  // Priority 3: Demand Read / Bypass Read
  if (!sl.rd_q.empty()) {
    const SliceRdReq &r = sl.rd_q.front();
    const uint32_t line = line_of(r.addr);
    const bool haz = sl.line_in_wr_q(line) || sl.line_in_tag_pipe(line) || sl.line_in_vqd(line);
    if (!haz) {
      const int ms = sl.find_mshr_by_line(line, false);
      if (ms >= 0) {
        MshrEnt &m = sl.mshr[ms];
        if (!r.is_bypass && !m.is_bypass && m.waiter_cnt < kMaxWaiters && !refill_in_tp(uint8_t(ms))) {
          stats_.rd_access++;
          stats_.rd_merge++;
          if (m.is_pf && m.waiter_cnt == 0u) {
            stats_.pf_late++;
            m.is_pf = false;
          }
          m.waiters[m.waiter_cnt++] = MshrWaiter{r.up_id, r.len, r.addr};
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
        return;
      }
    }
  }

  // Priority 4: Hardware Stream Prefetch
  if (!sl.pf_q.empty() && sl.rd_q.empty() && sl.wr_q.empty()) {
    const uint32_t addr = sl.pf_q.front();
    const uint32_t line = line_of(addr);
    if (sl.line_in_tag_pipe(line) || sl.line_in_vqd(line) || sl.find_mshr_by_line(line, true) >= 0) {
      sl.pf_q.pop_front();
      return;
    }
    const uint32_t pf_inflight = sl.inflight_pf_count() + tp_pf;
    if (avail_mshr > cfg_.pf_res_mshr && pf_inflight < cfg_.pf_max_inflight) {
      PipeEnt op{};
      op.kind = OpKind::PREFETCH;
      op.addr = addr;
      op.delay_left = cfg_.tag_lat > 0 ? (cfg_.tag_lat - 1u) : 0u;
      sl.tag_pipe.push_back(op);
      sl.pf_q.pop_front();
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

  if (ar_hs) {
    UpArEnt e{};
    e.id = uint8_t(up_io.ar.arid);
    e.addr = uint32_t(up_io.ar.araddr);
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
    e.addr = uint32_t(up_io.aw.awaddr);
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
      const bool can_push_wr = sl.wr_q.size() < kSliceWrQDepth;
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
    const uint32_t line = line_of(ar.addr);
    bool aw_haz = false;
    for (const auto &aw : up_aw_q_) {
      if (line_of(aw.addr) == line) { aw_haz = true; break; }
    }
    Slice &sl = slices_[slice_of(ar.addr)];
    if (!aw_haz && sl.rd_q.size() < kSliceRdQDepth) {
      sl.rd_q.push_back(SliceRdReq{ar.addr, ar.id, ar.len, ar.is_bypass});
      up_ar_q_.pop_front();
    }
  }

  uint32_t pf_addr = 0;
  if (pf_.pop_candidate(pf_addr)) {
    Slice &sl = slices_[slice_of(pf_addr)];
    if (sl.pf_q.size() < cfg_.pf_q_depth) {
      bool dup = false;
      for (uint32_t a : sl.pf_q) if (a == pf_addr) { dup = true; break; }
      if (!dup) {
        sl.pf_q.push_back(pf_addr);
        stats_.pf_gen++;
      }
    }
  }
  if (pf_ev_v_) {
    pf_.train(pf_ev_addr_, pf_ev_miss_);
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

  if (up_r_q_.size() < kUpRQDepth) {
    for (uint32_t k = 0; k < cfg_.slices; ++k) {
      const uint32_t s = (up_r_rr_ + k) % cfg_.slices;
      if (!slices_[s].r_out_q.empty()) {
        up_r_q_.push_back(slices_[s].r_out_q.front());
        slices_[s].r_out_q.pop_front();
        up_r_rr_ = (s + 1u) % cfg_.slices;
        break;
      }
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
      for (uint32_t w = 0; w < 8u; ++w) m.data[size_t(m.beats_done) * 8u + w] = beat[w];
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
    auto try_pick_ar = [&](bool want_pf) -> bool {
      for (uint32_t k = 0; k < cfg_.slices; ++k) {
        const uint32_t s = (dn_ar_rr_ + k) % cfg_.slices;
        Slice &sl = slices_[s];
        for (size_t i = 0; i < sl.mshr.size(); ++i) {
          const MshrEnt &m = sl.mshr[i];
          if (m.state != MshrState::WAIT_AR || m.stale_drop) continue;
          const bool is_pure_pf = (m.is_pf && m.waiter_cnt == 0u);
          if (is_pure_pf != want_pf) continue;
          if (sl.line_in_vqd(line_of(m.addr))) continue;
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

  if (!dn_wr_.act) {
    for (uint32_t k = 0; k < cfg_.slices; ++k) {
      const uint32_t s = (dn_aw_rr_ + k) % cfg_.slices;
      Slice &sl = slices_[s];
      for (size_t i = 0; i < sl.vqd.size(); ++i) {
        const VqdEnt &v = sl.vqd[i];
        if (v.state != VqdState::WAIT_AW) continue;
        // WAIT_AR waits for VQD to drain first; only defer VQD if an MSHR for this line is already in WAIT_R/WAIT_REFILL
        const int ms = sl.find_mshr_by_line(line_of(v.addr), true);
        if (ms >= 0 && sl.mshr[ms].state != MshrState::WAIT_AR) continue;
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
        if (cfg_.track_data) dn_wr_.data = v.data;
        dn_aw_rr_ = (s + 1u) % cfg_.slices;
        return;
      }
    }
  }
}

// ============================================================================
// Clock Edge Update (seq)
// ============================================================================

void AXI_L3::seq() {
  if (!enabled_) return;
  pf_ev_v_ = false;
  pf_ev_addr_ = 0;
  pf_ev_miss_ = false;
  step_upstream_egress();
  step_downstream();
  for (auto &sl : slices_) step_slice_pipes(sl);
  for (auto &sl : slices_) step_slice_s0(sl);
  step_upstream_ingress();
}

} // namespace axi_interconnect
