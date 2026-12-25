#pragma once
/**
 * @file AXI_L3.h
 * @brief Hardware-faithful 4-Slice Pipelined 1RW Shared LLC (16 MiB default)
 *        with AXI4 Slave/Master ports, SRRIP/DRRIP replacement, NINE vs
 *        Mostly-Exclusive/Victim inclusion switch, XOR slice hashing, and
 *        optional 32-entry PLRU bidirectional Stream Prefetcher.
 *
 * Microarchitecture (1:1 RTL mapping target for rtl/memsys/l3_cache):
 * - Standard 256-bit AXI4 Slave (up_io) -> 256-bit AXI4 Master (dn_io)
 * - Strictly Moore outputs (comb_outputs reads registered state only)
 * - N slices interleaved by XOR-hashed line address (default 4 slices x 4 MiB = 16 MiB)
 * - Sequential Tag-then-Data stall-free 1RW pipeline with MSHR/VQD credit reservation at S0
 * - Posted Write for cacheable 64B line writebacks (including clean victims when victim_mode=1)
 * - Coherent hazard handling:
 *     * Demand read coalesces into in-flight demand or prefetch MSHR (late prefetch upgrade)
 *     * L2 writeback hitting in-flight prefetch MSHR marks it stale_drop
 *     * Same-line read waits for older wr_q / VQD; Refill strictly highest priority -> DAG deadlock-free
 */

#include "AXI_L2.h"
#include "SimDDR_IO.h"
#include "axi_interconnect_compat.h"
#include <array>
#include <cstdint>
#include <deque>
#include <vector>

namespace axi_interconnect {

struct AXI_L3Config {
  bool enable = false;
  uint64_t size_bytes = 16ull << 20;   // default 16 MiB
  uint32_t line_bytes = 64;
  uint32_t ways = 16;
  uint32_t slices = 4;                 // power of 2: 1, 2, or 4
  uint32_t mshr_per_slice = 8;         // 4 slices x 8 = 32 global MSHRs
  uint32_t vqd_per_slice = 8;          // 4 slices x 8 = 32 global victim WB entries
  uint32_t tag_lat = 3;                // synchronous 1RW Tag/Meta SRAM read latency (cycles)
  uint32_t data_lat = 5;               // synchronous 1RW single-way Data SRAM read latency (cycles)
  uint32_t resp_extra_lat = 10;        // NoC / slice interconnect round-trip + ECC latency (cycles)
  bool slice_xor = true;               // XOR-hash slice index to prevent stride hotspotting
  bool use_drrip = true;               // true: DRRIP (set-dueling SRRIP/BRRIP); false: SRRIP
  bool victim_mode = false;            // false: NINE (fill-both); true: Mostly-Exclusive/Victim L3
  bool enforce_1rw_data = true;        // model 1RW single-port Data SRAM bank conflict per slice
  bool track_data = false;             // true: store real 64B data arrays for standalone unit tests

  // Optional hardware 32-entry PLRU bidirectional Stream Prefetcher
  bool pf_enable = false;
  uint32_t pf_entries = 32;
  uint32_t pf_degree = 4;
  uint32_t pf_max_dist = 16;
  uint32_t pf_res_mshr = 2;
  uint32_t pf_max_inflight = 4;
  uint32_t pf_q_depth = 8;
  uint64_t pf_ram_max_addr = PADDR_LIMIT;

  bool valid() const {
    if (line_bytes != 64 || ways == 0 || (ways & (ways - 1)) != 0) return false;
    if (slices == 0 || (slices & (slices - 1)) != 0 || slices > 4) return false;
    if (mshr_per_slice == 0 || mshr_per_slice > 14) return false;
    if (vqd_per_slice == 0 || vqd_per_slice > 16) return false;
    const uint64_t slice_bytes = size_bytes / slices;
    if (slice_bytes * slices != size_bytes) return false;
    const uint64_t denom = uint64_t(line_bytes) * ways;
    if (denom == 0 || (slice_bytes % denom) != 0) return false;
    const uint64_t sets = slice_bytes / denom;
    return sets > 0 && (sets & (sets - 1)) == 0;
  }

  uint32_t sets_per_slice() const {
    if (!valid()) return 0;
    return static_cast<uint32_t>((size_bytes / slices) / (uint64_t(line_bytes) * ways));
  }
};

struct AXI_L3Stats {
  uint64_t rd_access = 0;
  uint64_t rd_hit = 0;
  uint64_t rd_miss = 0;
  uint64_t rd_merge = 0;
  uint64_t wr_access = 0;
  uint64_t wr_hit = 0;
  uint64_t wr_miss = 0;
  uint64_t clean_vic_install = 0;
  uint64_t dirty_evicts = 0;
  uint64_t bypass_rd = 0;
  uint64_t bypass_wr = 0;
  uint64_t pf_gen = 0;
  uint64_t pf_issued = 0;
  uint64_t pf_hit_drop = 0;
  uint64_t pf_useful = 0;
  uint64_t pf_late = 0;
  uint64_t pf_stale_drop = 0;
  uint64_t data_1rw_stalls = 0;
};

class AXI_L3 {
public:
  sim_ddr::SimDDR_IO_t up_io{};   // Slave port facing L2 / AXI_Interconnect
  sim_ddr::SimDDR_IO_t dn_io{};   // Master port facing DDR (SimDDR)

  void set_config(const AXI_L3Config &cfg);
  const AXI_L3Config &get_config() const { return cfg_; }
  bool enabled() const { return enabled_; }
  const AXI_L3Stats &stats() const { return stats_; }
  void reset_stats() { stats_ = {}; }
  void print_stats() const;
  void dump_debug() const;

  void init();
  void comb_outputs();  // Strictly Moore: drive up_io slave outputs & dn_io master outputs from registers
  void comb_inputs() {} // Symmetry with SimDDR: handshake inputs sampled in seq()
  void seq();

  // FastWarm support: warm-install a cache line (no timing side effect)
  void warm_access(uint64_t addr, bool is_write);

  static bool is_ram_line_ok(uint64_t addr) {
    return (addr >= 0x40000000ull && addr < 0x50000000ull) ||
           (addr >= 0x80000000ull && addr < PADDR_LIMIT);
  }

private:
  static constexpr uint32_t kUpArQDepth = 8;
  static constexpr uint32_t kUpAwQDepth = 8;
  static constexpr uint32_t kUpWQDepth = 16;
  static constexpr uint32_t kUpRQDepth = 16;
  static constexpr uint32_t kUpBQDepth = 16;
  static constexpr uint32_t kSliceRdQDepth = 8;
  static constexpr uint32_t kSliceWrQDepth = 8;
  static constexpr uint32_t kSliceROutQDepth = 16;
  static constexpr uint32_t kMaxWaiters = 4;

  using LineData = std::array<uint32_t, 16>;

  struct UpArEnt {
    uint8_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 0;
    uint8_t size = 0;
    bool is_bypass = false;
  };
  struct UpAwEnt {
    uint8_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 0;
    uint8_t size = 0;
    bool is_clean_victim = false;
  };
  struct UpWBeat {
    std::array<uint32_t, 8> data{};
    uint32_t strb = 0;
    bool last = false;
  };
  struct UpREnt {
    uint8_t id = 0;
    uint8_t len = 0;
    uint8_t beat = 0;
    LineData data{};
  };
  struct UpBEnt {
    uint8_t id = 0;
    uint8_t resp = 0;
  };

  enum class OpKind : uint8_t {
    NONE = 0,
    DEMAND_RD,
    BYPASS_RD,
    CACHE_WR,
    BYPASS_WR,
    PREFETCH,
    REFILL
  };

  struct SliceRdReq {
    uint64_t addr = 0;
    uint8_t up_id = 0;
    uint8_t len = 0;
    bool is_bypass = false;
  };

  struct SliceWrReq {
    uint64_t addr = 0;
    uint8_t up_id = 0;
    uint8_t len = 0;
    bool is_bypass = false;
    bool is_clean_victim = false;
    uint64_t strb = 0;
    LineData data{};
  };

  struct PipeEnt {
    OpKind kind = OpKind::NONE;
    uint64_t addr = 0;
    uint8_t up_id = 0;
    uint8_t len = 0;
    uint8_t mshr_slot = 0;
    bool is_clean_victim = false;
    uint64_t strb = 0;
    LineData data{};
    bool resolved = false;
    bool hit = false;
    uint32_t way = 0;
    uint32_t delay_left = 0;
  };

  enum class MshrState : uint8_t { FREE = 0, WAIT_AR, WAIT_R, WAIT_REFILL };

  struct MshrWaiter {
    uint8_t up_id = 0;
    uint8_t len = 0;
    uint64_t addr = 0;
  };

  struct MshrEnt {
    MshrState state = MshrState::FREE;
    uint64_t addr = 0;
    uint8_t len = 1;
    bool is_pf = false;
    bool is_bypass = false;
    bool stale_drop = false;
    uint8_t beats_done = 0;
    uint8_t waiter_cnt = 0;
    MshrWaiter waiters[kMaxWaiters]{};
  };

  enum class VqdState : uint8_t { FREE = 0, WAIT_AW, WAIT_B, WAIT_DATA };
  enum class EvState  : uint8_t { IDLE = 0, WAIT_RD, DO_WR, RMW_RD, RMW_HOLD, RMW_CAP, RMW_WR };

  struct VqdEnt {
    VqdState state = VqdState::FREE;
    uint64_t addr = 0;
    uint8_t len = 1;
    uint8_t up_id = 0;
    bool is_bypass = false;
    uint64_t strb = ~0ull;
  };

  struct SnapTpEnt {
    OpKind kind = OpKind::NONE;
    uint8_t mshr_slot = 0;
    uint64_t addr = 0;
  };

  struct Slice {
    uint32_t id = 0;
    uint32_t sets = 0;
    uint32_t ways = 0;
    std::vector<uint32_t> tag;
    std::vector<uint8_t> valid;
    std::vector<uint8_t> dirty;
    std::vector<uint8_t> pf_bit;
    std::vector<uint8_t> rrpv;
    std::vector<LineData> data;

    // DRRIP set-dueling state per slice
    uint16_t psel = 512;      // 10-bit saturating counter [0..1023]: >=512 selects BRRIP
    uint8_t bip_ctr = 0;      // 5-bit counter for 1/32 RRPV=2 insertion in BRRIP

    std::deque<SliceRdReq> rd_q;
    std::deque<SliceWrReq> wr_q;
    std::deque<uint64_t> pf_q;
    std::deque<UpREnt> r_out_q;
    bool rout_reg_v = false;
    UpREnt rout_reg{};

    std::vector<PipeEnt> tag_pipe;
    std::vector<PipeEnt> data_pipe;

    std::vector<MshrEnt> mshr;
    std::vector<VqdEnt> vqd;
    std::vector<LineData> mshr_data;
    std::vector<LineData> vqd_data;

    bool tag_wr_busy_q = false;
    bool tag_rd_hold_q = false;
    bool data_rd_hold_q = false;
    EvState ev_st_q = EvState::IDLE;
    uint8_t ev_vqd_slot_q = 0;
    bool ev_cap1_v_q = false;
    uint8_t ev_cap1_vqd_slot_q = 0;
    bool ev_cap2_v_q = false;
    uint8_t ev_cap2_vqd_slot_q = 0;

    // Start-of-cycle snapshots for decoupled Steps 2-5 (Wave 1c)
    std::vector<MshrEnt> snap_mshr;
    std::vector<LineData> snap_mshr_data;
    std::vector<VqdEnt> snap_vqd;
    std::vector<LineData> snap_vqd_data;
    std::vector<SnapTpEnt> snap_tp;
    uint32_t snap_dp_cnt = 0;
    uint32_t snap_rout_cnt = 0;
    uint32_t snap_wr_cnt = 0;
    uint32_t snap_rd_cnt = 0;
    uint32_t snap_pf_cnt = 0;
    std::vector<uint64_t> snap_pf_lines;
    std::vector<uint64_t> snap_wr_lines;
    bool snap_tag_wr_busy = false;
    bool snap_tag_rd_hold = false;
    bool snap_s3_stalled = false;
    bool snap_any_wait_ar = false;
    bool snap_any_wait_aw = false;
    bool snap_any_wait_refill = false;
    bool snap_any_stale_drop = false;
    bool snap_any_mshr_active = false;
    bool snap_any_vqd_active = false;
    bool snap_idle_clean = false;
    uint16_t snap_mshr_busy_mask = 0;
    uint16_t snap_vqd_busy_mask = 0;

    void reset(uint32_t slice_id, const AXI_L3Config &cfg);
    void capture_snapshot(bool track_data);
    uint32_t free_mshr_count() const;
    uint32_t inflight_pf_count() const;
    uint32_t free_vqd_count() const;
    int find_free_mshr() const;
    int find_free_vqd() const;
    int find_mshr_by_line(uint64_t line, bool include_stale = false) const;
    bool line_in_tag_pipe(uint64_t line) const;
    bool line_in_vqd(uint64_t line) const;
    bool line_in_wr_q(uint64_t line) const;
    uint32_t snap_free_mshr_count() const;
    uint32_t snap_inflight_pf_count() const;
    uint32_t snap_free_vqd_count() const;
    int snap_find_free_mshr() const;
    int snap_find_free_vqd() const;
    int snap_find_mshr_by_line(uint64_t line, bool include_stale = false) const;
    bool snap_line_in_tag_pipe(uint64_t line) const;
    bool snap_evict_set_haz(uint32_t set, uint32_t set_shift, uint32_t set_mask) const;
    bool snap_line_in_vqd(uint64_t line) const;
    bool snap_line_in_wr_q(uint64_t line) const;
  };

  struct StreamPrefetcher {
    static constexpr uint32_t kMaxEntries = 32;
    struct Ent {
      bool valid = false;
      int8_t dir = 0;
      uint8_t conf = 0;
      uint32_t last_line = 0;
      uint32_t next_line = 0;
      uint8_t ahead = 0;
      bool next_ok = false;
      uint8_t pend_cnt = 0;
    };
    bool enabled = false;
    uint32_t degree = 4;
    uint32_t max_dist = 16;
    uint64_t ram_max_addr = PADDR_LIMIT;
    uint32_t plru_bits = 0;
    uint32_t emit_rr = 0;
    uint32_t valid_mask = 0;
    uint32_t pend_mask = 0;
    bool trn_v_q = false;
    uint32_t trn_line_q = 0;
    bool trn_miss_q = false;
    // P0-4: S1 -> S2 pipeline registers (splits Step B CAM lookup from entry/PLRU update)
    bool s2_v_q = false;
    bool s2_hit_any_q = false;
    uint8_t s2_hit_idx_q = 0;
    bool s2_hit_pos_q = false;
    uint8_t s2_step_m_q = 0;
    uint32_t s2_line_q = 0;
    Ent ent[kMaxEntries]{};

    bool is_idle() const { return !enabled || (!trn_v_q && !s2_v_q && pend_mask == 0u); }

    void init(const AXI_L3Config &cfg);
    static uint32_t touch_plru_bits(uint32_t bits, uint32_t idx);
    uint32_t pick_plru() const;
    bool check_next_ok(bool in_rng, uint32_t nln, uint32_t last_ln, uint8_t conf) const;
    bool tick(bool train_v, uint64_t train_addr, bool train_miss, uint64_t &out_addr);
  };

  struct DnArCur {
    bool valid = false;
    uint8_t slice = 0;
    uint8_t slot = 0;
    uint8_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 1;
    bool is_bypass = false;
  };
  struct DnWrCur {
    bool act = false;
    bool aw_done = false;
    bool w_done = false;
    uint8_t slice = 0;
    uint8_t slot = 0;
    uint8_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 1;
    uint8_t beat = 0;
    bool is_bypass = false;
    uint64_t strb = ~0ull;
    LineData data{};
  };

  AXI_L3Config cfg_{};
  AXI_L3Stats stats_{};
  bool enabled_ = false;
  uint32_t slice_bits_ = 2;
  uint32_t slice_mask_ = 3;
  uint32_t set_shift_ = 8;
  uint32_t set_bits_ = 12;
  uint32_t set_mask_ = 0;
  uint32_t tag_shift_ = 20;

  std::vector<Slice> slices_;
  bool all_slices_idle_ = true;
  StreamPrefetcher pf_;

  std::deque<UpArEnt> up_ar_q_;
  std::deque<UpAwEnt> up_aw_q_;
  std::deque<UpWBeat> up_w_q_;
  std::deque<UpREnt> up_r_q_;
  std::deque<UpBEnt> up_b_q_;

  DnArCur dn_ar_{};
  DnWrCur dn_wr_{};
  uint32_t dn_ar_rr_ = 0;
  uint32_t dn_aw_rr_ = 0;
  uint32_t up_r_rr_ = 0;

  // Single-event-per-cycle Stream Prefetcher train latch (1-port hardware l3_stream_pf)
  bool pf_ev_v_ = false;
  uint64_t pf_ev_addr_ = 0;
  bool pf_ev_miss_ = false;

  // Invertible XOR slice hash using bits inside `set` (zero extra tag bits!)
  uint32_t xor_of_set(uint32_t set) const {
    if (!cfg_.slice_xor || slice_mask_ == 0u) return 0u;
    const uint32_t sh = (set_bits_ >= 6u + slice_bits_) ? 6u : 0u;
    return (set >> sh) & slice_mask_;
  }
  uint32_t set_of(uint64_t addr) const { return static_cast<uint32_t>((addr >> set_shift_) & set_mask_); }
  uint32_t slice_of(uint64_t addr) const {
    return static_cast<uint32_t>((addr >> 6) & slice_mask_) ^ xor_of_set(set_of(addr));
  }
  uint32_t tag_of(uint64_t addr) const { return static_cast<uint32_t>(addr >> tag_shift_); }
  uint64_t addr_of(uint32_t slice_id, uint32_t set, uint32_t tag) const {
    const uint32_t raw_slice = slice_id ^ xor_of_set(set);
    return (static_cast<uint64_t>(tag) << tag_shift_) |
           (static_cast<uint64_t>(set) << set_shift_) |
           (static_cast<uint64_t>(raw_slice) << 6);
  }
  static uint64_t line_of(uint64_t addr) { return addr & ~63ULL; }

  static uint32_t rrip_pick_victim(const Slice &sl, uint32_t set);
  void rrip_insert(Slice &sl, uint32_t set, uint32_t way);
  static void merge_line_bytes(LineData &dst, const LineData &src, uint64_t strb);

  void resolve_slice_op(Slice &sl, PipeEnt &op, bool &next_tag_wr_busy, bool &next_data_rd_hold,
                        EvState &next_ev_st, uint8_t &next_ev_vqd_slot);
  void step_slice_s0(Slice &sl);
  void step_slice_pipes(Slice &sl);
  void step_upstream_ingress();
  void step_upstream_egress();
  void step_downstream();
  DnArCur snap_dn_ar_{};
  DnWrCur snap_dn_wr_{};
};

} // namespace axi_interconnect
