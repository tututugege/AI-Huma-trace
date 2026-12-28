#pragma once
/**
 * @file AXI_L2.h
 * @brief Hardware-faithful Multi-Bank Pipelined 1RW Private L2 Cache with
 *        dedicated PTW port, MSHR reservation, embedded BOP + Bingo 4KB
 *        prefetchers, and clean 256-bit AXI4 downstream Master + MMIO bypass.
 *
 * Microarchitecture (1:1 RTL mapping target for rtl/memsys/l2_cache):
 * - Upstream: standard ReadMasterPort_t[4] (ICache=0, DCache=1, PTW=2, Extra=3)
 *             and WriteMasterPort_t[2] (DCache WB=0, Extra=1).
 * - Downstream: 256-bit AXI4 Master (dn_ddr_io -> AXI_L3 or SimDDR) +
 *               MMIO AXI4 Master (dn_mmio_io -> MMIO_Bus_AXI4).
 * - Strictly Moore outputs (comb_outputs reads registered state only).
 * - N banks interleaved by line address bits [6 +: bank_bits] (default 4 banks x
 *   512 sets x 8 ways = 1 MiB; zero padding on 512x72 28nm PDK 1RW macros).
 * - Per-bank stall-free Serial Tag-then-Data 1RW pipeline with credit
 *   reservation at S0 (Refill > Write > PTW > Demand Read > Prefetch).
 * - PTW (MASTER_PTW_R) gets highest read priority, per-bank reserved MSHRs
 *   (cannot be starved by DCache/prefetch traffic), and NEVER trains BOP/Bingo.
 * - Embedded BOP + Bingo 4KB spatial prefetchers (migrated from LLC to private L2),
 *   trained solely by MASTER_DCACHE_R misses & first demand use of prefetched lines.
 * - Optional clean-victim eviction forwarding (send_clean_victims) to support
 *   Mostly-Exclusive / Victim L3 evaluation (encodes clean flag in awid bit 5).
 */

#include "AXI_Interconnect_IO.h"
#include "BopHw.h"
#include "PmpHw.h"
#include "SimDDR_IO.h"
#include "axi_mmio_map.h"
#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace axi_interconnect {

constexpr uint8_t kAxiCleanVictimIdBit = 0x40u; // bit 6 of AXI AWID (stripped by L3): clean victim eviction L2 -> L3

struct AXI_L2Config {
  bool enable = false;
  uint64_t size_bytes = 1ull << 20;    // default 1 MiB
  uint32_t line_bytes = 64;
  uint32_t ways = 8;                   // 1 MiB / 64B / 8w = 2048 sets = 4 banks x 512 sets
  uint32_t banks = 4;                  // power of 2: 1, 2, 4, or 8
  uint32_t mshr_per_bank = 6;          // 4 x 6 = 24 global L2 MSHRs (max 7 so 3-bit slot fits in 6b AXI ID)
  uint32_t ptw_res_mshr = 1;           // per-bank MSHRs reserved exclusively for PTW (never consumed by DCache/ICache/PF)
  uint32_t pf_res_mshr = 2;            // additional per-bank MSHRs reserved for demand (L2 PF cannot consume)
  uint32_t vqd_per_bank = 4;           // 4 x 4 = 16 global victim writeback entries (max 8)
  uint32_t tag_lat = 2;                // synchronous 1RW Tag/Meta SRAM read latency (cycles)
  uint32_t data_lat = 3;               // synchronous 1RW single-way Data SRAM read latency (cycles)
  uint32_t resp_extra_lat = 0;         // extra return latency knob (cycles)
  bool pf_bop_enable = true;           // embedded BOP prefetcher (DCache demand triggers only)
  bool pf_bingo_enable = true;         // embedded Bingo 4KB spatial prefetcher (DCache pc_hash)
  uint32_t pf_max_inflight = 2;        // max in-flight prefetch MSHRs per bank (4 x 2 = 8 global)
  uint32_t pf_q_depth = 8;             // per-bank prefetch candidate queue depth
  bool send_clean_victims = false;     // true when L3 is Mostly-Exclusive / Victim cache
  bool enforce_1rw_data = true;        // model 1RW single-port Data SRAM bank conflict (1 data op/cycle/bank)

  bool valid() const {
    if (line_bytes != 64 || ways == 0 || (ways & (ways - 1)) != 0) return false;
    if (banks == 0 || (banks & (banks - 1)) != 0 || banks > 8) return false;
    if (mshr_per_bank == 0 || mshr_per_bank > 7) return false;
    if (vqd_per_bank == 0 || vqd_per_bank > 8) return false;
    const uint64_t bank_bytes = size_bytes / banks;
    if (bank_bytes * banks != size_bytes) return false;
    const uint64_t denom = uint64_t(line_bytes) * ways;
    if (denom == 0 || (bank_bytes % denom) != 0) return false;
    const uint64_t sets = bank_bytes / denom;
    return sets > 0 && (sets & (sets - 1)) == 0;
  }

  uint32_t sets_per_bank() const {
    if (!valid()) return 0;
    return static_cast<uint32_t>((size_bytes / banks) / (uint64_t(line_bytes) * ways));
  }
};

struct AXI_L2Stats {
  uint64_t rd_access[NUM_READ_MASTERS]{};
  uint64_t rd_hit[NUM_READ_MASTERS]{};
  uint64_t rd_miss[NUM_READ_MASTERS]{};
  uint64_t rd_merge[NUM_READ_MASTERS]{};
  uint64_t wr_access = 0;
  uint64_t wr_hit = 0;
  uint64_t wr_miss = 0;
  uint64_t dirty_evicts = 0;
  uint64_t clean_evicts_sent = 0;
  uint64_t pf_bop_issued = 0;
  uint64_t pf_bingo_issued = 0;
  uint64_t pf_hit_drop = 0;
  uint64_t pf_useful = 0;
  uint64_t pf_late = 0;
  uint64_t pf_stale_drop = 0;
  uint64_t data_1rw_stalls = 0;
};

class AXI_L2 {
public:
  ReadMasterPort_t *read_ports = nullptr;    // bound to AxiSubsystem's read_ports[4]
  WriteMasterPort_t *write_ports = nullptr;  // bound to AxiSubsystem's write_ports[2]
  sim_ddr::SimDDR_IO_t dn_ddr_io{};   // 256-bit AXI4 Master -> AXI_L3 or SimDDR
  sim_ddr::SimDDR_IO_t dn_mmio_io{};  // AXI4 Master -> MMIO_Bus_AXI4

  void set_config(const AXI_L2Config &cfg);
  const AXI_L2Config &get_config() const { return cfg_; }
  bool enabled() const { return enabled_; }
  const AXI_L2Stats &stats() const { return stats_; }
  void reset_stats() { stats_ = {}; }
  void print_stats() const;
  void dump_debug() const;

  void init();
  void set_ext_pf_in(bool valid, uint64_t line_addr) {
    ext_pf_in_v_ = valid;
    ext_pf_in_addr_ = line_addr;
  }
  bool ext_pf_q_near_full() const { return ext_pf_q_.size() >= size_t(L2_EXT_PF_BP_THR); }
  // Strictly Moore: drive upstream master ports (accepted/ready/resp) & downstream AXI4 master outputs
  void comb_outputs();
  void comb_inputs() {}
  // Clock-edge update: sample upstream requests/resp_ready & downstream slave handshakes
  void seq();

  // FastWarm support: warm-install a cache line (returns dirty/clean victim addr or ~0ULL)
  uint64_t warm_access(uint64_t addr, bool is_write, bool *victim_dirty = nullptr, bool *was_miss = nullptr);

  static bool is_mmio_addr(uint64_t addr) {
    for (const auto &r : kAxiMmioRanges) {
      if (addr >= r.base && addr < static_cast<uint64_t>(r.base) + r.size) return true;
    }
    return false;
  }

  static bool is_ram_line_ok(uint64_t addr) {
    return (addr >= 0x40000000ull && addr < 0x50000000ull) ||
           (addr >= 0x80000000ull && addr < PADDR_LIMIT);
  }

private:
  static constexpr uint32_t kBankRdQDepth = 8;
  static constexpr uint32_t kBankWrQDepth = 4;
  static constexpr uint32_t kBankROutQDepth = 8;
  static constexpr uint32_t kUpDcRQDepth = L2_UP_DC_RQ_DEPTH;
  static constexpr uint32_t kUpRQDepth = 32;
  static constexpr uint32_t kUpBQDepth = 16;
  static constexpr uint32_t kMaxWaiters = 8;
  static constexpr uint32_t kBopQDepth = 8;

  struct UpReadResp {
    uint8_t id = 0;
    WideReadData_t data{};
  };
  struct UpWriteResp {
    uint8_t id = 0;
    uint8_t resp = 0;
  };

  struct UpRdSlot {
    bool valid = false;
    uint64_t addr = 0;
    uint8_t total_size = 0;
    uint8_t id = 0;
    bool bypass = false;
    uint16_t pc_hash = 0;
  };
  struct UpWrSlot {
    bool valid = false;
    uint64_t addr = 0;
    uint8_t total_size = 0;
    uint8_t id = 0;
    bool bypass = false;
    WideWriteData_t wdata{};
    WideWriteStrb_t wstrb{};
  };

  enum class OpKind : uint8_t {
    NONE = 0,
    PTW_RD,
    DEMAND_RD,
    BYPASS_RD,
    CACHE_WR,
    BYPASS_WR,
    PREFETCH,
    REFILL
  };

  struct BankRdReq {
    uint8_t master = 0;
    uint64_t addr = 0;
    uint8_t total_size = 0;
    uint8_t id = 0;
    bool is_bypass = false;
    uint16_t pc_hash = 0;
  };

  struct BankWrReq {
    uint8_t master = 0;
    uint64_t addr = 0;
    uint8_t total_size = 0;
    uint8_t id = 0;
    bool is_bypass = false;
    uint32_t wdata0 = 0;
    uint64_t strb = 0;
  };

  struct BankPfReq {
    uint64_t line_addr = 0;
    bool from_bingo = false;
  };

  struct PipeEnt {
    OpKind kind = OpKind::NONE;
    uint8_t master = 0;
    uint64_t addr = 0;
    uint8_t total_size = 0;
    uint8_t id = 0;
    uint16_t pc_hash = 0;
    uint8_t mshr_slot = 0;
    bool from_bingo = false;
    uint32_t wdata0 = 0;
    uint64_t strb = 0;
    uint32_t delay_left = 0;
  };

  struct BankROut {
    uint8_t master = 0;
    uint8_t id = 0;
    uint32_t data0 = 0;
  };

  enum class MshrState : uint8_t { FREE = 0, WAIT_AR, WAIT_R, WAIT_REFILL };

  struct MshrWaiter {
    uint8_t master = 0;
    uint8_t id = 0;
    uint64_t addr = 0;
  };

  struct MshrEnt {
    MshrState state = MshrState::FREE;
    uint64_t addr = 0;        // line-aligned for cacheable, raw for bypass
    uint8_t len = 1;          // AXI ARLEN (1 = 64B, 0 = <=32B)
    bool is_pf = false;
    bool pf_from_bingo = false;
    bool is_ptw = false;
    bool is_bypass = false;
    bool stale_drop = false;
    uint8_t beats_done = 0;
    uint32_t rdata0 = 0;
    uint8_t waiter_cnt = 0;
    MshrWaiter waiters[kMaxWaiters]{};
  };

  enum class VqdState : uint8_t { FREE = 0, WAIT_AW, WAIT_B, WAIT_DATA };
  enum class EvState  : uint8_t { IDLE = 0, WAIT_RD, DO_WR };

  struct VqdEnt {
    VqdState state = VqdState::FREE;
    uint64_t addr = 0;
    uint8_t len = 1;
    uint8_t master = 0;
    uint8_t up_id = 0;
    bool is_bypass = false;
    bool is_clean_victim = false;
    uint32_t wdata0 = 0;
    uint64_t strb = ~0ull;
  };

  struct Bank {
    uint32_t id = 0;
    uint32_t sets = 0;
    uint32_t ways = 0;
    std::vector<uint32_t> tag;
    std::vector<uint8_t> valid;
    std::vector<uint8_t> dirty;
    std::vector<uint8_t> pf_bit;
    std::vector<uint8_t> pf_src_bingo;
    std::vector<uint8_t> rrpv;

    std::deque<BankRdReq> ptw_q;
    std::deque<BankRdReq> rd_q;
    std::deque<BankWrReq> wr_q;
    std::deque<BankPfReq> pf_q;
    std::deque<BankROut> r_out_q;

    std::vector<PipeEnt> tag_pipe;
    std::vector<PipeEnt> data_pipe;

    std::vector<MshrEnt> mshr;
    std::vector<VqdEnt> vqd;

    bool tag_wr_busy_q = false;   // registered 1-entry tag_wr_q busy (blocks S0 tag read next cycle)
    bool data_rd_hold_q = false;  // 2-cycle Data SRAM read hold (en=0 on cycle t+1, stalls S2)
    EvState ev_st_q = EvState::IDLE; // 3-cycle dirty eviction: S2 data_re -> WAIT_RD -> DO_WR
    uint8_t ev_vqd_slot_q = 0;

    // Start-of-cycle snapshots for decoupled Step 2/3/4/5/6 (Wave 1c)
    struct SnapTpEnt {
      uint64_t addr = 0;
      OpKind kind = OpKind::NONE;
      uint8_t mshr_slot = 0;
    };
    std::vector<MshrEnt> snap_mshr;
    std::vector<VqdEnt> snap_vqd;
    std::vector<SnapTpEnt> snap_tp;
    uint32_t snap_dp_cnt = 0;
    uint64_t snap_mshr_busy_mask = 0;
    uint64_t snap_vqd_busy_mask = 0;
    uint32_t snap_rout_cnt = 0;
    uint32_t snap_wr_cnt = 0;
    uint32_t snap_ptw_cnt = 0;
    uint32_t snap_rd_cnt = 0;
    uint32_t snap_pf_cnt = 0;
    std::vector<uint64_t> snap_pf_lines;
    std::vector<uint64_t> snap_wr_lines;
    bool snap_tag_wr_busy = false;
    bool snap_s2_stalled = false;
    bool snap_any_wait_ar = false;
    bool snap_any_wait_aw = false;
    bool snap_any_wait_refill = false;
    bool snap_any_stale_drop = false;
    bool snap_any_mshr_active = false;
    bool snap_any_vqd_active = false;
    bool snap_idle_clean = true;

    void reset(uint32_t bank_id, const AXI_L2Config &cfg);
    void capture_snapshot(uint32_t set_shift, uint32_t set_mask);
    uint32_t free_mshr_count() const;
    uint32_t inflight_pf_count() const;
    uint32_t free_vqd_count() const;
    int find_free_mshr() const;
    int find_free_vqd() const;
    int find_mshr_by_line(uint64_t line, bool include_stale = false) const;
    bool line_in_tag_pipe(uint64_t line) const;
    bool line_in_vqd(uint64_t line) const;
    bool line_in_wr_q(uint64_t line) const;
    // Snapshot-based queries (reading *_q registered state only)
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

  // Downstream active AXI4 DDR AR / AW+W state (Moore outputs)
  struct DnArCur {
    bool valid = false;
    uint8_t bank = 0;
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
    uint8_t bank = 0;
    uint8_t slot = 0;
    uint8_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 1;
    uint8_t beat = 0;
    bool is_bypass = false;
    uint32_t wdata0 = 0;
    uint64_t strb = ~0ull;
  };

  // Dedicated MMIO bypass channel (single outstanding read & write, matching MMIO_Bus_AXI4)
  struct MmioRdCur {
    bool active = false;
    bool ar_done = false;
    uint8_t master = 0;
    uint8_t up_id = 0;
    uint64_t addr = 0;
    uint8_t size_code = 2;
  };
  struct MmioWrCur {
    bool active = false;
    bool aw_done = false;
    bool w_done = false;
    uint8_t master = 0;
    uint8_t up_id = 0;
    uint64_t addr = 0;
    uint8_t size_code = 2;
    uint32_t wdata0 = 0;
    uint8_t wstrb4 = 0xf;
  };

  AXI_L2Config cfg_{};
  AXI_L2Stats stats_{};
  bool enabled_ = false;
  uint32_t bank_bits_ = 2;
  uint32_t bank_mask_ = 3;
  uint32_t set_shift_ = 8;
  uint32_t set_mask_ = 0;
  uint32_t tag_shift_ = 17;

  std::vector<Bank> banks_;
  bool all_banks_idle_ = true;

  // Upstream capture latches & accept pulses (Moore)
  UpRdSlot up_rd_q_[NUM_READ_MASTERS]{};
  UpWrSlot up_wr_q_[NUM_WRITE_MASTERS]{};
  bool rd_acc_q_[NUM_READ_MASTERS]{};
  uint8_t rd_acc_id_q_[NUM_READ_MASTERS]{};
  bool wr_acc_q_[NUM_WRITE_MASTERS]{};
  static constexpr size_t kIcRQDepth = L2_UP_IC_RQ_DEPTH;
  std::deque<UpReadResp> up_r_q_[NUM_READ_MASTERS]{};
  std::deque<UpReadResp> ic_dem_q_{};
  std::deque<UpReadResp> ic_pf_q_{};
  std::deque<UpWriteResp> up_b_q_[NUM_WRITE_MASTERS]{};
  bool ic_sel_ = false;
  uint8_t ic_front_stall_ = 0;
  bool ic_switch_hold_ = false;

  // Downstream channels
  DnArCur dn_ar_{};
  DnWrCur dn_wr_{};
  MmioRdCur mmio_rd_{};
  MmioWrCur mmio_wr_{};
  uint32_t dn_ar_rr_ = 0;
  uint32_t dn_aw_rr_ = 0;
  uint32_t up_r_rr_ = 0;
  uint32_t up_rd_rr_ = 0;

  // Embedded L2 prefetchers (BOP + MICRO'22 PMP-6.75K-Tagged 4KB spatial)
  BopHw bop_;
  PmpHw bingo_;
  std::deque<uint64_t> ext_pf_q_;
  bool ext_pf_in_v_ = false;
  uint64_t ext_pf_in_addr_ = 0;
  bool bop_bingo_rr_ = false; // 1-FF Fair Bingo<->BOP RR arbitration
  // Per-cycle prefetcher event accumulators (captured into 1-cycle *_q_ FFs before BOP/Bingo)
  bool pf_ev_trig_v_ = false;
  bool pf_ev_trig_pf_ = false;
  bool pf_ev_trig_bop_pf_ = false;
  uint32_t pf_ev_trig_line_ = 0;
  uint16_t pf_ev_trig_pch_ = 0;
  bool pf_ev_fill_v_ = false;
  bool pf_ev_fill_pf_ = false;
  uint32_t pf_ev_fill_line_ = 0;
  bool pf_ev_evict_v_ = false;
  uint32_t pf_ev_evict_line_ = 0;
  bool pf_ev_bingo_sent_ = false;
  // Wave 3B (W4): 1-cycle registered event stage between banks and {BopHw, BingoHw}
  bool pf_ev_trig_v_q_ = false;
  bool pf_ev_trig_pf_q_ = false;
  bool pf_ev_trig_bop_pf_q_ = false;
  uint32_t pf_ev_trig_line_q_ = 0;
  uint16_t pf_ev_trig_pch_q_ = 0;
  bool pf_ev_fill_v_q_ = false;
  bool pf_ev_fill_pf_q_ = false;
  uint32_t pf_ev_fill_line_q_ = 0;
  bool pf_ev_bingo_sent_q_ = false;

  uint32_t bank_of(uint64_t addr) const { return static_cast<uint32_t>((addr >> 6) & bank_mask_); }
  uint32_t set_of(uint64_t addr) const { return static_cast<uint32_t>((addr >> set_shift_) & set_mask_); }
  uint32_t tag_of(uint64_t addr) const { return static_cast<uint32_t>(addr >> tag_shift_); }
  uint64_t addr_of(uint32_t bank_id, uint32_t set, uint32_t tag) const {
    return (static_cast<uint64_t>(tag) << tag_shift_) |
           (static_cast<uint64_t>(set) << set_shift_) |
           (static_cast<uint64_t>(bank_id) << 6);
  }
  static uint64_t line_of(uint64_t addr) { return addr & ~63ULL; }
  static uint8_t size_code_of(uint8_t total_size) {
    if (total_size == 0) return 0;      // 1B
    if (total_size == 1) return 1;      // 2B
    if (total_size <= 3) return 2;      // 4B
    if (total_size <= 7) return 3;      // 8B
    if (total_size <= 15) return 4;     // 16B
    return sim_ddr::AXI_SIZE_CODE;      // 32B beat
  }

  static uint32_t srrip_pick_victim(const Bank &bk, uint32_t set);
  static void srrip_insert(Bank &bk, uint32_t set, uint32_t way);

  void on_dcache_pf_trigger(uint64_t line_addr, uint16_t pc_hash, bool was_pf, bool from_bingo);
  void resolve_bank_op(Bank &bk, PipeEnt &op, bool &next_tag_wr_busy, bool &next_data_rd_hold,
                       EvState &next_ev_st, uint8_t &next_ev_vqd_slot);
  void step_bank_pipes(Bank &bk);
  void step_bank_s0(Bank &bk);
  void step_prefetchers();
  void step_upstream_egress(const ReadMasterPort_t read_ports[NUM_READ_MASTERS],
                            const WriteMasterPort_t write_ports[NUM_WRITE_MASTERS]);
  void step_upstream_ingress(const ReadMasterPort_t read_ports[NUM_READ_MASTERS],
                             const WriteMasterPort_t write_ports[NUM_WRITE_MASTERS]);
  void step_downstream_ddr();
  void step_downstream_mmio();
  // Start-of-cycle downstream state snapshot for decoupled AR/AW launch, stale_drop & W16b B-queue check
  DnArCur snap_dn_ar_{};
  DnWrCur snap_dn_wr_{};
  uint32_t snap_up_b_cnt_[NUM_WRITE_MASTERS]{};
};

} // namespace axi_interconnect
