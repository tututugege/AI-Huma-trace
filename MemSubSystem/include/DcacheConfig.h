#pragma once
#include <cmath>
#include <cstdint>
#include "IO.h"
#include "PfStats.h"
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
    wire<1> pa_known = true; // Scheme A: 0 = resolve PA & valid from dtlb_s2[i] in Cycle 2
    wire<DCACHE_SET_BITS> set_idx;
    wire<DCACHE_TAG_BITS> tag;
    wire<2> vcolor = 0;
    uint16_t utag = 0;
    bool utag_valid = false;
};
struct MSHRFindResp{
    wire<1> valid;
    wire<1> hit;
    bool st_dirty = false;
};

struct MSHRReq{
    wire<1> valid = 0;
    wire<PA_BITS> addr = 0;
    wire<1> is_store = 0;
    wire<1> lsu_origin = 0;
    wire<1> is_prefetch = 0; // allocated by the L1D prefetcher (lowest priority towards AXI)
    wire<1> no_fill = 0;     // prefetch into the LLC only: the response is dropped, the line is not filled into the L1D
    uint16_t pc_hash = 0; // EXP-058: 12-bit load PC hash -> AXI ARUSER -> LLC Bingo
    uint8_t vcolor = 0;   // VIPT target virtual color VA[13:12]
    uint16_t utag = 0;    // Scheme A: 10-bit ASID-mixed micro-tag
    bool utag_valid = false;
    bool dirty_evict_seen = false; // Latch if normal dirty eviction matched PA while in 1-cycle pipe_req
};

struct MSHRFillReq{
    wire<1> valid;
    wire<DCACHE_MSHR_BITS> id;
    wire<1> dirty;
    wire<1> lsu_origin;
    wire<1> is_prefetch;
    wire<DCACHE_WAY_BITS> way_idx;
    wire<PA_BITS> addr;
    uint8_t vcolor = 0;   // VIPT fill set = {vcolor, addr[11:6]}
    uint16_t utag = 0;    // Scheme A: 10-bit ASID-mixed micro-tag
    bool utag_valid = false;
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
    uint64_t dirty_evict_addr = 0;
    uint32_t wb_has_mask = 0; // bit e: line_q[e] is currently present in WriteBuffer (or being pushed this cycle)
};
struct MSHRProbeReq {
    bool valid = false;
    uint8_t id = 0;
    uint64_t addr = 0;    // 64B-aligned PA[PA_BITS-1:6] << 6
    uint8_t vcolor = 0;   // target virtual color VA[13:12]
};
struct MSHRDcacheIO {
    MSHRFillReq fill_req;
    MSHRFindResp find_resp[LSU_LDU_COUNT + DCACHE_STORE_PORTS]; // [0..NLD-1]: C3 s2s3_q loads; [NLD..]: C2 stores
    MSHRFindResp p3_find_resp;                                  // C2 pure-FF P3 ICache/PTW probe
    wire<DCACHE_MSHR_COUNT_BITS> free;
    int st_pool_free = DCACHE_MSHR_ST_POOL_ENTRIES;
    wire<1> release_event; // an LLC-only prefetch entry was released this cycle (wakes loads waiting for a free MSHR)
    MSHRProbeReq probe_req;
    uint32_t mshr_valid_mask = 0;
    uint32_t mshr_probe_need_mask = 0;
    uint64_t mshr_line_addr[DCACHE_MSHR_ENTRIES] = {};
    uint8_t mshr_vcolor[DCACHE_MSHR_ENTRIES] = {};
    void clear() {
        *this = {};
    }
};

struct DcacheMSHRIO {
    MSHRFindReq find_req[LSU_LDU_COUNT + DCACHE_STORE_PORTS]; // one MSHRReq per load/store slot, for miss allocation and hit check
    MSHRReq mshr_req[LSU_LDU_COUNT + DCACHE_STORE_PORTS];
    MSHRFillResp fill_resp;
    
    void clear() {
        *this = {};
    }
};

struct BypassReq {
    wire<1> valid;
    wire<1> pa_known = true; // Scheme A: 0 = resolve PA & valid from dtlb_s2[i] in Cycle 2
    wire<PA_BITS> addr;
};

struct BypassResp {
    wire<1> valid;
};

struct MergeReq {
    wire<1> valid;
    wire<PA_BITS> addr;
};

struct MergeResp {
    wire<1> valid;
    wire<1> busy;
};

struct DirtyInfo {
    wire<1> valid;
    wire<1> lsu_origin;
    wire<PA_BITS> addr;
};

struct DcacheWBIO{
    DirtyInfo dirty_info;
    BypassReq bypass_req[LSU_LDU_COUNT];
    MergeReq merge_req[DCACHE_STORE_PORTS];

    void clear() {
        *this = {};
    }
};

struct WBDcacheIO{
    wire<DCACHE_WB_COUNT_BITS> free;

    BypassResp bypass_resp[LSU_LDU_COUNT]; // C3 pure-FF s2s3_q loads
    BypassResp p3_bypass_resp;             // C2 pure-FF P3 ICache/PTW probe
    MergeResp merge_resp[DCACHE_STORE_PORTS];
    uint8_t wb_valid_mask = 0;
    uint64_t wb_line_addr[DCACHE_WB_ENTRIES] = {};

    void clear() {
        *this = {};
    }
};
struct PendingWrite {
    wire<1>     valid    = false;
    wire<DCACHE_SET_BITS> set_idx  = 0;
    wire<DCACHE_WAY_BITS> way_idx  = 0;
    wire<8>     wmask    = 0;
    uint64_t    dbg_addr = 0;
    uint64_t    dbg_bmask = 0;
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
    uint16_t    utag     = 0;
    bool        utag_valid = false;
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
    wire<1> uvalid[DCACHE_WAYS_NUM];
    uint16_t utag[DCACHE_WAYS_NUM];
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

// A1-v2: Pure-FF lookup registers exported to MSHR / WriteBuffer (ZERO dtlb_s2 combinational path!):
//   - s3_find_req[0..NLD-1], s3_bypass_req[0..NLD-1]: Cycle-3 pure-FF PA from s2s3_q (all non-probe loads & PF)
//   - p3_find_req, p3_bypass_req: Cycle-2 pure-FF PA from s1_q (P3 ICache/PTW coherent probe, pa_known==1)
//   - find_req[NLD..NLD+NST-1], merge_req[0..NST-1]: Cycle-2 pure-FF PA from s1_q (store ports)
struct DcacheS1Reg {
    MSHRFindReq find_req[LSU_LDU_COUNT + DCACHE_STORE_PORTS];
    MSHRFindReq p3_find_req;
    BypassReq bypass_req[LSU_LDU_COUNT];
    BypassReq p3_bypass_req;
    MergeReq merge_req[DCACHE_STORE_PORTS];
    DcacheLineReadReq line_read_req[LSU_LDU_COUNT + DCACHE_STORE_PORTS];
    FillOut fill_out;
};

struct DcacheINIO {
    LsuDcacheIO  *lsu2dcache  = nullptr;  // LSU → DCache requests
    const LsuDtlbS2IO *dtlb_s2 = nullptr; // Scheme A: Cycle-2 DTLB sideband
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

AddrFields decode(uint64_t addr);
AddrFields decode_vipt(uint64_t paddr, uint8_t vcolor);
uint32_t dcache_runtime_bank_mask();
bool dcache_runtime_1rw();
bool dcache_runtime_word_bank();
int dcache_runtime_swb_entries();
uint64_t get_addr(uint32_t set_idx, uint32_t tag, uint32_t word_off);
uint32_t choose_plru_tree_victim(const bool plru_tree[DCACHE_PLRU_TREE_BITS], const bool valid[DCACHE_WAYS_NUM]);
bool cache_line_match(uint64_t addr1, uint64_t addr2);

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
    // Scheme A: 10-bit ASID-mixed linear-address micro-tag (utag) array (256 sets x 4 ways x 11b {uvalid, utag[9:0]})
    uint16_t utag_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};
    wire<1> uvalid_array[DCACHE_SETS_NUM][DCACHE_WAYS_NUM] = {};

    void init();
    void utag_install_unique(uint32_t set_idx, uint32_t way, uint16_t utag, bool valid);
    void utag_apply_repair(uint32_t set_idx, uint8_t way_oh, uint8_t clr_oh, uint16_t utag);
    void assert_utag_unique() const;
    void write_dcache_line(uint32_t set_idx, uint32_t way, uint32_t tag);
    void plru_touch_way(uint32_t set_idx, uint32_t way);
    bool warm_access(uint64_t paddr, bool is_store, uint64_t *wb_line, uint64_t vaddr = 0);   // fast-warmup replay (EXP-011)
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

void Dcache_Read(DcacheArrays &a, const DcacheLineReadReq read_req[LSU_LDU_COUNT+DCACHE_STORE_PORTS],DcacheLineReadResp resp[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const FillOut &fillout,FillIn &fillin);
void Dcache_Write(DcacheArrays &a, const PendingWrite pws[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const LruUpdate lru_updates[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const FillWrite &fillwrite);

bool CheckAddr(uint64_t addr1, uint8_t strb1, uint64_t addr2, uint8_t strb2);
