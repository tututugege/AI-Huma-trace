#pragma once

#include "MSHR.h"
#include "DirtyArray.h"
#include "WriteBuffer.h"
#include "config.h"
#include "types.h"
#include "DcacheConfig.h"   
#include "IO.h"
#include "DataPrefetcher.h"
#include <cstdint>

class SimContext;

// ─────────────────────────────────────────────────────────────────────────────
// S1S2Reg — pipeline register between Stage 1 (SRAM read) and Stage 2 (hit check)
// ─────────────────────────────────────────────────────────────────────────────
struct S1S2Reg {
    reg<LSU_LDU_WIDTH+1> icache_req; // latched from in.lsu2dcache->icache_req at comb_stage1(); used for timing the critical path of hit check and MSHR lookup
    
    FillWrite fill_write; // latched from in.mshr2dcache->fill_req at comb_stage1(); used for timing the critical path of hit check and MSHR lookup
    // Load slots
    struct LoadSlot {
        reg<1>     valid    = false;
        reg<PA_BITS> addr   = 0;
        reg<32>     req_id   = 0;
        reg<1>    replayed  = false; // whether this load has been replayed due to MSHR full or conflict, used to avoid accepting new requests for the same load and causing starvation when there are multiple back-to-back misses
        reg<1>    bank_conflict = false;
        reg<1>    perf_replay = false;
        reg<1>    pf = false;        // prefetch tag probe riding an idle load port (no response to the LSU)
        reg<1>    pf_llc = false;    // ... whose line only goes to the LLC
        reg<32>   pc = 0;            // EXP-048: the load's PC (prefetcher training)
        reg<64>   va = 0;            // EXP-048: the load's virtual address
        reg<1>    tlb_ok = true;     // VIPT S2 qualification from registered pl12_q
    } loads[LSU_LDU_COUNT];

    // Store slots (64B line writes from Micro-WCB; pruned to DCACHE_STORE_PORTS = 1)
    struct StoreSlot {
        reg<1>     valid    = false;
        reg<PA_BITS> addr   = 0;
        reg<32>    req_id   = 0;
        reg<1>     replayed  = false;
        reg<1>     bank_conflict = false;
        reg<1>     perf_replay = false;
        reg<2>     vcolor = 0;       // VIPT VA[13:12]
        reg<8>     wmask = 0;        // 8-bit 8B word-bank mask
        uint64_t   dbg_bmask = 0;
    } stores[DCACHE_STORE_PORTS];
};
// Comb phases in this block's own ports (MemSubsystem::init binds them; scripts/comb/modules.py checks them):
//   CONTRACT comb_stage2  in: in.mshr2dcache in.wb2dcache out.dcache2mshr out.dcache2route  out: out.dcache2mshr out.dcache2route out.dcache2wb
//   CONTRACT comb_stage1  in: in.lsu2dcache in.mshr2dcache out.dcache2mshr out.dcache2route  out: out.dcache2mshr out.dcache2wb
class RealDcache {
public:
    void init();
    void seq();

    DcacheINIO in;
    DcacheOUTIO out;
    DcacheArrays arrays;   // the tag / valid / dirty / prefetched / PLRU arrays

    void comb_stage2();   // the array read, stage 2, the array writes, the response to the route block
    void comb_stage1();
    const DcacheS1Reg &s1_q() const { return s1_q_; }   // register: the stage-1 requests of the last cycle (MSHR / WB read it)
    void set_hidden_bank_retry_blocked(
        const bool load_blocked[LSU_LDU_COUNT],
        const bool store_blocked[DCACHE_STORE_PORTS]) {
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            bank_retry_load_blocked[i] = load_blocked[i];
        }
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            bank_retry_store_blocked[i] = store_blocked[i];
        }
    }

    bool load_retry_pending(int i) const { return q_.bank_retry.loads[i].valid; }
    bool store_retry_pending(int i) const { return q_.bank_retry.stores[i].valid; }
    uint8_t pmu_dc_ld_hit_q() const { return pmu_dc_ld_hit_q_; }
    uint8_t pmu_dc_ld_miss_q() const { return pmu_dc_ld_miss_q_; }

private:
    struct FillReqMerge {
        wire<1> valid = false;
    };
    struct BankRetryLoad {
        reg<1> valid = false;
        reg<PA_BITS> addr = 0;
        reg<32> req_id = 0;
        reg<32> pc = 0;
        reg<64> va = 0;
    };
    struct BankRetryStore {
        reg<1> valid = false;
        reg<PA_BITS> addr = 0;
        reg<32> req_id = 0;
        reg<2> vcolor = 0;
        reg<8> wmask = 0;
        uint64_t dbg_bmask = 0;
    };
    struct BankRetryState {
        BankRetryLoad loads[LSU_LDU_COUNT];
        BankRetryStore stores[DCACHE_STORE_PORTS];
    };

    // registers: q (read in comb through a const reference, written only by seq / init) and d (comb writes it; d == q at the start of every cycle)
    static constexpr int kMaxSwbEntries = 16;
    struct SwbEntry {
        bool valid = false;
        uint16_t set_idx = 0;
        uint8_t way_idx = 0;
        uint8_t bank_mask = 0;
    };
    enum class SynState : uint8_t {
        IDLE = 0,
        SYN_EVICT_S1 = 1,
        SYN_EVICT_S2 = 2,
    };
    // Stage P0->P1 pre-arbitrated probe FF (100% decoupled from P2 Tag SRAM outputs)
    struct ProbeP0Reg {
        bool valid = false;
        uint8_t mshr_id = 0;
        uint64_t pa_line = 0;      // 64B-aligned PA[PA_BITS-1:6] << 6
        uint8_t target_vcolor = 0; // 0..3
        uint8_t tried_mask = 0;    // 4-bit bitmask of colors already launched/skipped
        bool skip_sram = false;
    };
    // Stage P1->P2 in-flight Tag SRAM compare FF (aligned with probe_snap_[0..2])
    struct ProbeP2Reg {
        bool valid = false;
        bool is_final = false;     // true on the last burst beat for this MSHR
        bool skip_sram = false;
        uint8_t mshr_id = 0;
        uint64_t pa_line = 0;
    };
    // Separate pure-FF Synonym Evict FSM (triggered by P2 hit; takes effect next cycle!)
    struct SynEvictReg {
        SynState state = SynState::IDLE;
        uint8_t mshr_id = 0;
        uint64_t pa_line = 0;
        uint16_t syn_set = 0;      // {old_color, PA[11:6]}
        uint8_t syn_way = 0;       // 0..3
    };
    struct ProbeRegs {
        ProbeP0Reg p0;
        ProbeP2Reg p2;
        SynEvictReg syn;
        uint32_t inflight_mask = 0; // bit m: MSHR m currently in P0, P2, or SYN_EVICT
    };
    struct ProbeTagSnap {
        bool valid = false;
        uint8_t color = 0;
        uint16_t set_idx = 0;
        bool way_valid[DCACHE_WAYS_NUM] = {};
        uint32_t way_tag[DCACHE_WAYS_NUM] = {};
    };
    struct SynInval {
        bool valid = false;
        uint16_t set_idx = 0;
        uint8_t way_idx = 0;
    };
    struct Regs {
        S1S2Reg s1s2;               // the stage-1 -> stage-2 pipeline register
        BankRetryState bank_retry;  // per-port hidden retry latches for LSU bank conflicts
        ProbeRegs probe;            // Scheme B 3-Color Tag Probe & Synonym Evict FSM
    };
    Regs q_, d;
    uint8_t dc_ld_hit_d_ = 0, dc_ld_miss_d_ = 0;
    uint8_t pmu_dc_ld_hit_q_ = 0, pmu_dc_ld_miss_q_ = 0;
    darr<SwbEntry, kMaxSwbEntries> swb_;
    uint32_t swb_valid_mask_ = 0;
    static constexpr int kProbePorts = 1 + (DCACHE_STORE_PORTS < 2 ? DCACHE_STORE_PORTS : 2); // {u_tag_fs_sram, u_tag_st_sram[0]} (zero mux on load Tag SRAMs)
    SynEvictReg syn_after_s2_{};
    uint32_t p2_clear_inflight_w_ = 0;
    bool probe_sram_rd_nxt_[kProbePorts] = {};
    uint16_t probe_sram_set_nxt_[kProbePorts] = {};
    uint8_t probe_sram_color_nxt_[kProbePorts] = {};
    bool probe_sram_rd_q_[kProbePorts] = {};
    uint16_t probe_sram_set_q_[kProbePorts] = {};
    uint8_t probe_sram_color_q_[kProbePorts] = {};
    ProbeTagSnap probe_snap_[kProbePorts]{};
    SynInval syn_inval_{};
    bool probe_evict_swb_valid_ = false;
    uint16_t probe_evict_swb_set_ = 0;
    uint8_t probe_evict_swb_way_ = 0;
    bool dirty_push_v_ = false;
    uint64_t dirty_push_addr_ = 0;
    bool probe_resp_valid_w_ = false;
    uint8_t probe_resp_id_w_ = 0;
    uint32_t fill_victim_ = 0;
    uint32_t fill_way_tgt_ = 0;
    // Combinational scratch from comb_stage2() to comb_stage1(); not sequenced state.
    FillReqMerge fill_req_merge_wires[DCACHE_STORE_PORTS] = {};
    BankRetryState bank_retry_issue_wires = {};
    bool bank_retry_load_blocked[LSU_LDU_COUNT] = {};
    bool bank_retry_store_blocked[DCACHE_STORE_PORTS] = {};
    // the D-cache's own wires of the cycle (stage 1 -> the array read, stage 2 -> the array write and the response)
    // and its registers (the stage-1 requests, the response metadata), loaded by seq
    struct RespMeta {
        bool valid = false;
        bool is_store = false;
        uint64_t addr = 0;
    };
    DcacheLsuIO resp_raw_{};                                        // stage 2's response, before drive_response
    DcacheLineReadReq line_read_req_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};
    DcacheLineReadResp line_read_resp_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};
    PendingWrite pending_writes_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};
    LruUpdate lru_updates_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};
    FillWrite fill_write_{};
    FillIn fill_in_{};
    FillOut fill_out_{};
    bool fill_store_dirty_ = false;   // drive_response -> stage 1: a store merged into the arriving fill
    RespMeta resp_meta_cur_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};   // register
    RespMeta resp_meta_nxt_[LSU_LDU_COUNT + DCACHE_STORE_PORTS]{};
    DcacheS1Reg s1_q_{};                                        // register
    // Sideband 64B data buffers for VIPT_DATA_CHECK=1 only (zero traffic when disabled)
    uint8_t s1s2_store_dbg_cur_[DCACHE_STORE_PORTS][64] = {};
    uint8_t s1s2_store_dbg_nxt_[DCACHE_STORE_PORTS][64] = {};
    uint8_t retry_store_dbg_cur_[DCACHE_STORE_PORTS][64] = {};
    uint8_t retry_store_dbg_nxt_[DCACHE_STORE_PORTS][64] = {};
    uint8_t retry_issue_dbg_[DCACHE_STORE_PORTS][64] = {};
    uint8_t pending_write_dbg_[DCACHE_STORE_PORTS][64] = {};
    void stage1();
    void stage2();
    void drive_response();
    void record_metadata();
public:
    DataPrefetcher pf; // L1D data prefetcher (EXP-009)
    int pf_probe_outcome_ = 0;   // EXP-048 diagnostics: 1 alloc, 2 present, 3 in an MSHR, 4 no MSHR
};
