#pragma once
#include <cmath>
#include <cstdint>
#include "IO.h"
#include "config.h"


static_assert((DCACHE_WAYS_NUM & (DCACHE_WAYS_NUM - 1)) == 0,
              "tree-PLRU requires power-of-two DCACHE_WAYS_NUM");
static_assert(DCACHE_BANK_NUM > 0, "DCACHE_BANK_NUM must be positive");
static_assert((DCACHE_BANK_NUM & (DCACHE_BANK_NUM - 1)) == 0,
              "DCache bank conflict model requires power-of-two DCACHE_BANK_NUM");
constexpr int DCACHE_PLRU_TREE_BITS =
    (DCACHE_WAYS_NUM > 1) ? (DCACHE_WAYS_NUM - 1) : 1;

struct MSHRFindReq{
    wire<1> valid;
    wire<1> is_prefetch; // the lookup comes from a prefetch probe (it must not promote an in-flight prefetch)
    wire<DCACHE_SET_BITS> set_idx;
    wire<DCACHE_TAG_BITS> tag;
    wire<2> vcolor = 0;
};
struct MSHRFindResp{
    wire<1> valid;
    wire<1> hit;
};

struct MSHRReq{
    wire<1> valid;
    wire<32> addr;
    wire<1> is_store;
    wire<1> lsu_origin;
    wire<1> is_prefetch; // allocated by the L1D prefetcher (lowest priority towards AXI)
    wire<1> no_fill;     // prefetch into the LLC only: the response is dropped, the line is not filled into the L1D
    uint16_t pc_hash = 0; // EXP-058: 12-bit load PC hash -> AXI ARUSER -> LLC Bingo
    uint8_t vcolor = 0;   // VIPT target virtual color VA[13:12]
    bool dirty_evict_seen = false; // Latch if normal dirty eviction matched PA while in 1-cycle pipe_req
    // Shadow byte-merge payload for VIPT_DATA_CHECK=1 (not hardware timing state)
    uint8_t dbg_word1 = 0;
    uint8_t dbg_strb1 = 0;
    uint64_t dbg_data1 = 0;
    bool dbg_l2_valid = false;
    uint8_t dbg_word2 = 0;
    uint8_t dbg_strb2 = 0;
    uint64_t dbg_data2 = 0;
};

struct MSHRFillReq{
    wire<1> valid;
    wire<DCACHE_MSHR_BITS> id;
    wire<1> dirty;
    wire<1> lsu_origin;
    wire<1> is_prefetch;
    wire<DCACHE_WAY_BITS> way_idx;
    wire<32> addr;
    uint8_t vcolor = 0;   // VIPT fill set = {vcolor, addr[11:6]}
};
struct MSHRFillResp{
    wire<1> done;
    wire<DCACHE_MSHR_BITS> id;
    // 3-Color Tag Probe feedback, dirty-eviction snoop & WB-presence mask (dcache_.comb_stage2 -> mshr_.comb_dcache_to_axi)
    bool probe_valid = false;
    uint8_t probe_id = 0;
    bool probe_done = false;
    bool probe_syn_dirty = false;
    bool dirty_evict_valid = false;
    uint32_t dirty_evict_addr = 0;
    uint32_t wb_has_mask = 0; // bit e: line_q[e] is currently present in WriteBuffer (or being pushed this cycle)
};
struct MSHRProbeReq {
    bool valid = false;
    uint8_t id = 0;
    uint32_t addr = 0;    // 64B-aligned PA[31:6] << 6
    uint8_t vcolor = 0;   // target virtual color VA[13:12]
};
struct MSHRDcacheIO {
    MSHRFillReq fill_req;
    MSHRFindResp find_resp[LSU_LDU_COUNT + LSU_STA_COUNT]; // one MSHRResp per load/store slot, for miss allocation and hit check
    wire<DCACHE_MSHR_COUNT_BITS> free;
    wire<1> release_event; // an LLC-only prefetch entry was released this cycle (wakes loads waiting for a free MSHR)
    MSHRProbeReq probe_req;
    uint32_t mshr_valid_mask = 0;
    uint32_t mshr_probe_need_mask = 0;
    uint32_t mshr_line_addr[DCACHE_MSHR_ENTRIES] = {};
    uint8_t mshr_vcolor[DCACHE_MSHR_ENTRIES] = {};
    void clear() {
        *this = {};
    }
};

struct DcacheMSHRIO {
    MSHRFindReq find_req[LSU_LDU_COUNT + LSU_STA_COUNT]; // one MSHRReq per load/store slot, for miss allocation and hit check
    MSHRReq mshr_req[LSU_LDU_COUNT + LSU_STA_COUNT];
    MSHRFillResp fill_resp;
    
    void clear() {
        *this = {};
    }
};

struct BypassReq {
    wire<1> valid;
    wire<32> addr;
};

struct BypassResp {
    wire<1> valid;
};

struct MergeReq {
    wire<1> valid;
    wire<32> addr;
};

struct MergeResp {
    wire<1> valid;
    wire<1> busy;
};

struct DirtyInfo {
    wire<1> valid;
    wire<1> lsu_origin;
    wire<32> addr;
};

struct DcacheWBIO{
    DirtyInfo dirty_info;
    BypassReq bypass_req[LSU_LDU_COUNT];
    MergeReq merge_req[LSU_STA_COUNT];

    void clear() {
        *this = {};
    }
};

struct WBDcacheIO{
    wire<DCACHE_WB_COUNT_BITS> free;

    BypassResp bypass_resp[LSU_LDU_COUNT];
    MergeResp merge_resp[LSU_STA_COUNT];
    uint8_t wb_valid_mask = 0;
    uint32_t wb_line_addr[DCACHE_WB_ENTRIES] = {};

    void clear() {
        *this = {};
    }
};
struct PendingWrite {
    wire<1>     valid    = false;
    wire<DCACHE_SET_BITS> set_idx  = 0;
    wire<DCACHE_WAY_BITS> way_idx  = 0;
    wire<DCACHE_OFFSET_BITS> word_off = 0;
    wire<1>     l2_valid = false;
    wire<3>     l2_word  = 0;
    uint32_t    dbg_addr = 0;
    uint8_t     dbg_strb = 0;
    uint64_t    dbg_data = 0;
    uint8_t     dbg_l2_strb = 0;
    uint64_t    dbg_l2_data = 0;
};
struct FillWrite {
    wire<1>     valid    = false;
    wire<DCACHE_MSHR_BITS> id = 0;
    wire<1>     dirty    = false;
    wire<1>     lsu_origin = false;
    wire<1>     is_prefetch = false;
    wire<DCACHE_SET_BITS> set_idx  = 0;
    wire<DCACHE_TAG_BITS> tag      = 0;
    wire<DCACHE_WAY_BITS> way_idx  = 0;
};

struct LruUpdate {
    wire<1>     valid   = false;
    wire<DCACHE_SET_BITS> set_idx = 0;
    wire<DCACHE_WAY_BITS> way     = 0;
};

struct DcacheLineReadReq {
    wire<1> valid;
    wire<DCACHE_SET_BITS> set_idx;
    wire<DCACHE_OFFSET_BITS> word_off;
};


struct DcacheLineReadResp {
    wire<1> valid[DCACHE_WAYS_NUM];
    wire<DCACHE_TAG_BITS> tag[DCACHE_WAYS_NUM];
    wire<1> dirty[DCACHE_WAYS_NUM];
};
struct FillIn {
    wire<1> valid_snap[DCACHE_WAYS_NUM];
    wire<1> dirty_snap[DCACHE_WAYS_NUM];
    wire<DCACHE_TAG_BITS> tag_snap [DCACHE_WAYS_NUM];
    wire<1> plru_tree_state[DCACHE_PLRU_TREE_BITS];
};

struct FillOut {
    wire<1> valid;
    wire<DCACHE_SET_BITS> set_idx;
};

// The stage-1 -> stage-2 register of the DCache: what stage 1 requested in the last cycle, used at the start of this
// cycle by the MSHR / write-buffer lookups (comb_outputs_dcache) and the tag / fill array reads (Dcache_Read).
struct DcacheS1Reg {
    MSHRFindReq find_req[LSU_LDU_COUNT + LSU_STA_COUNT];
    BypassReq bypass_req[LSU_LDU_COUNT];
    MergeReq merge_req[LSU_STA_COUNT];
    DcacheLineReadReq line_read_req[LSU_LDU_COUNT + LSU_STA_COUNT];
    FillOut fill_out;
};

struct DcacheINIO {
    LsuDcacheIO  *lsu2dcache  = nullptr;  // LSU → DCache requests
    MSHRDcacheIO *mshr2dcache = nullptr;  // MSHR fill/free → DCache
    WBDcacheIO   *wb2dcache   = nullptr;  // WB bypass/merge resp → DCache
};

struct DcacheOUTIO {
    DcacheLsuIO  *dcache2route = nullptr; // DCache → the route block: this cycle's responses
    DcacheMSHRIO *dcache2mshr = nullptr;  // DCache miss alloc → MSHR
    DcacheWBIO   *dcache2wb   = nullptr;  // DCache bypass/merge req → WB
};

// ─────────────────────────────────────────────────────────────────────────────
// Address field decomposition helper
// ─────────────────────────────────────────────────────────────────────────────
struct AddrFields {
    wire<DCACHE_BANK_BITS> bank;
    wire<DCACHE_TAG_BITS> tag;
    wire<DCACHE_SET_BITS> set_idx;
    wire<DCACHE_OFFSET_BITS> word_off; // which 32-bit word within the cacheline [4:2]
};

AddrFields decode(uint32_t addr);
AddrFields decode_vipt(uint32_t paddr, uint8_t vcolor);
uint32_t dcache_runtime_bank_mask();
bool dcache_runtime_1rw();
bool dcache_runtime_word_bank();
int dcache_runtime_swb_entries();
uint32_t get_addr(uint32_t set_idx, uint32_t tag, uint32_t word_off);
uint32_t choose_plru_tree_victim(const bool plru_tree[DCACHE_PLRU_TREE_BITS], const bool valid[DCACHE_WAYS_NUM]);
bool cache_line_match(uint32_t addr1, uint32_t addr2);

// The D-cache's tag / valid / dirty / prefetched arrays and its tree-PLRU state (a register file, owned by RealDcache:
// read in stage 2 and written at its end, Dcache_Read / Dcache_Write), with a per-cycle data-bank conflict check (a
// debug aid: two accesses to one bank in a cycle abort).
class DcacheArrays {
public:
    uint32_t tag_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};
    wire<1> valid_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};
    wire<1> dirty_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};
    wire<1> pf_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};   // line was brought in by the prefetcher and not used yet
    wire<1> plru_tree_state[DCACHE_SETS_NUM][DCACHE_PLRU_TREE_BITS] = {};

    void init();
    void write_dcache_line(uint32_t set_idx, uint32_t way, uint32_t tag);
    void plru_touch_way(uint32_t set_idx, uint32_t way);
    bool warm_access(uint32_t paddr, bool is_store, uint32_t *wb_line, uint64_t vaddr = 0);   // fast-warmup replay (EXP-011)
    void begin_data_bank_cycle();
    void check_data_bank_access(uint32_t set_idx, uint32_t word_off, const char *op, const char *source, bool all_banks = false);

private:
    struct DataBankAccessRecord {
        bool valid = false;
        const char *op = "";
        const char *source = "";
        uint32_t set_idx = 0;
    };
    DataBankAccessRecord data_bank_access[DCACHE_BANK_NUM] = {};
};

void Dcache_Read(DcacheArrays &a, const DcacheLineReadReq read_req[LSU_LDU_COUNT+LSU_STA_COUNT],DcacheLineReadResp resp[LSU_LDU_COUNT+LSU_STA_COUNT], const FillOut &fillout,FillIn &fillin);
void Dcache_Write(DcacheArrays &a, const PendingWrite pws[LSU_LDU_COUNT+LSU_STA_COUNT], const LruUpdate lru_updates[LSU_LDU_COUNT+LSU_STA_COUNT], const FillWrite &fillwrite);

bool CheckAddr(uint32_t addr1, uint8_t strb1, uint32_t addr2, uint8_t strb2);
