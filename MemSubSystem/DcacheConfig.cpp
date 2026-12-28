#include "DcacheConfig.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// No L1D line-data storage (P3): load data is a fact of the trace; tags/valid/dirty/PLRU are kept.


namespace {
inline uint32_t data_bank_from_addr(uint32_t /*set_idx*/, uint32_t word_off) {
    return (word_off >> 1) & 0x7u; // EXP-076: 8 doubleword (64-bit) banks: addr[5:3]
}
}  // namespace

uint32_t dcache_runtime_bank_mask() { return 0x7u; }
bool dcache_runtime_1rw()           { return true; }
bool dcache_runtime_word_bank()     { return true; }
int dcache_runtime_swb_entries()    { return DCACHE_SWB_ENTRIES; }

void DcacheArrays::begin_data_bank_cycle() {
    for (auto &record : data_bank_access) {
        record = {};
    }
}

void DcacheArrays::check_data_bank_access(uint32_t set_idx, uint32_t word_off, const char *op, const char *source, bool all_banks) {
    if (all_banks && dcache_runtime_word_bank()) {
        for (uint32_t bank = 0; bank < 8u; ++bank) {
            auto &record = data_bank_access[bank];
            if (record.valid) {
                std::fprintf(stderr,
                             "[DCacheConfig] word-bank conflict: bank=%u new=%s/%s set=%u previous=%s/%s set=%u\n",
                             bank, op, source, set_idx, record.op, record.source, record.set_idx);
                std::fflush(stderr);
                std::abort();
            }
            record.valid = true;
            record.op = op;
            record.source = source;
            record.set_idx = set_idx;
        }
        return;
    }
    const uint32_t bank = data_bank_from_addr(set_idx, word_off);
    auto &record = data_bank_access[bank];
    if (record.valid) {
        std::fprintf(stderr,
                     "[DCacheConfig] data_array bank conflict: bank=%u new=%s/%s set=%u previous=%s/%s set=%u\n",
                     bank,
                     op,
                     source,
                     set_idx,
                     record.op,
                     record.source,
                     record.set_idx);
        std::fflush(stderr);
        std::abort();
    }

    record.valid = true;
    record.op = op;
    record.source = source;
    record.set_idx = set_idx;
}

void DcacheArrays::plru_touch_way(uint32_t set_idx, uint32_t way) {
    if (set_idx >= DCACHE_SETS_NUM || way >= DCACHE_WAYS_NUM) {
        return;
    }

    uint32_t node = 0;
    uint32_t left_way = 0;
    uint32_t span = DCACHE_WAYS_NUM;
    while (span > 1) {
        const uint32_t half = span / 2;
        const bool went_right = way >= left_way + half;
        plru_tree_state[set_idx][node] = went_right ? 0 : 1;
        node = node * 2 + (went_right ? 2 : 1);
        if (went_right) {
            left_way += half;
        }
        span = half;
    }
}

void DcacheArrays::init()
{
    std::memset(tag_array, 0, sizeof(tag_array));
    std::memset(valid_array, 0, sizeof(valid_array));
    std::memset(dirty_array, 0, sizeof(dirty_array));
    std::memset(pf_array, 0, sizeof(pf_array));
    std::memset(plru_tree_state, 0, sizeof(plru_tree_state));
    std::memset(utag_array, 0, sizeof(utag_array));
    std::memset(uvalid_array, 0, sizeof(uvalid_array));
    begin_data_bank_cycle();
}

void DcacheArrays::utag_install_unique(uint32_t set_idx, uint32_t way, uint16_t utag, bool valid) {
    if (set_idx >= DCACHE_SETS_NUM || way >= DCACHE_WAYS_NUM) return;
    uvalid_array[set_idx][way] = valid;
    utag_array[set_idx][way] = utag & static_cast<uint16_t>((1u << DCACHE_UTAG_BITS) - 1u);
    if (valid) {
        const uint16_t m_utag = utag_array[set_idx][way];
        for (uint32_t w = 0; w < DCACHE_WAYS_NUM; ++w) {
            if (w != way && uvalid_array[set_idx][w] && utag_array[set_idx][w] == m_utag) {
                uvalid_array[set_idx][w] = false;
            }
        }
    }
}

void DcacheArrays::utag_apply_repair(uint32_t set_idx, uint8_t way_oh, uint8_t clr_oh, uint16_t utag) {
    if (set_idx >= DCACHE_SETS_NUM) return;
    const uint16_t m_utag = utag & static_cast<uint16_t>((1u << DCACHE_UTAG_BITS) - 1u);
    for (uint32_t w = 0; w < DCACHE_WAYS_NUM; ++w) {
        if ((way_oh >> w) & 1u) {
            uvalid_array[set_idx][w] = true;
            utag_array[set_idx][w] = m_utag;
        } else if ((clr_oh >> w) & 1u) {
            uvalid_array[set_idx][w] = false;
        }
    }
    assert_utag_unique();
}

void DcacheArrays::assert_utag_unique() const {
#ifndef NDEBUG
    for (uint32_t s = 0; s < DCACHE_SETS_NUM; ++s) {
        for (uint32_t w1 = 0; w1 < DCACHE_WAYS_NUM; ++w1) {
            if (!uvalid_array[s][w1]) continue;
            for (uint32_t w2 = w1 + 1; w2 < DCACHE_WAYS_NUM; ++w2) {
                if (uvalid_array[s][w2] && utag_array[s][w1] == utag_array[s][w2]) {
                    std::fprintf(stderr,
                                 "[DcacheArrays] utag uniqueness invariant violated! set=%u w1=%u w2=%u utag=0x%x\n",
                                 s, w1, w2, unsigned(utag_array[s][w1]));
                    std::abort();
                }
            }
        }
    }
#endif
}

AddrFields decode(uint64_t addr)
{
    AddrFields f;
    f.tag = static_cast<uint32_t>((addr >> 12) & PPN_MASK);
    f.set_idx = static_cast<uint32_t>((addr >> DCACHE_OFFSET_BITS) & (DCACHE_SETS_NUM - 1));
    f.word_off = static_cast<uint32_t>((addr >> 2) & (DCACHE_WORD_NUM - 1));
    f.bank = dcache_runtime_word_bank() ? ((f.word_off >> 1) & 0x7u)
                                        : (f.set_idx & dcache_runtime_bank_mask());
    return f;
}

AddrFields decode_vipt(uint64_t paddr, uint8_t vcolor)
{
    AddrFields f;
    f.tag = static_cast<uint32_t>((paddr >> 12) & PPN_MASK); // full physical PPN PA[PA_BITS-1:12]
    f.set_idx = ((static_cast<uint32_t>(vcolor) & 3u) << 6) | static_cast<uint32_t>((paddr >> DCACHE_OFFSET_BITS) & 0x3Fu);
    f.word_off = static_cast<uint32_t>((paddr >> 2) & (DCACHE_WORD_NUM - 1));
    f.bank = dcache_runtime_word_bank() ? ((f.word_off >> 1) & 0x7u)
                                        : (f.set_idx & dcache_runtime_bank_mask());
    return f;
}

uint64_t get_addr(uint32_t set_idx, uint32_t tag, uint32_t word_off)
{
    return (static_cast<uint64_t>(tag & PPN_MASK) << 12) |
           (static_cast<uint64_t>(set_idx & 0x3Fu) << DCACHE_OFFSET_BITS) |
           (static_cast<uint64_t>(word_off) << 2);
}

uint32_t choose_plru_tree_victim(const bool plru_tree[DCACHE_PLRU_TREE_BITS], const bool valid[DCACHE_WAYS_NUM])
{
    for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
        if (!valid[w]) {
            return w;
        }
    }

    uint32_t node = 0;
    uint32_t victim_way = 0;
    uint32_t span = DCACHE_WAYS_NUM;
    while (span > 1) {
        const uint32_t half = span / 2;
        const bool go_right = (plru_tree[node] & 1) != 0;
        node = node * 2 + (go_right ? 2 : 1);
        if (go_right) {
            victim_way += half;
        }
        span = half;
    }
    return victim_way;
}



void DcacheArrays::write_dcache_line(uint32_t set_idx, uint32_t way, uint32_t tag)
{
    check_data_bank_access(set_idx, 0, "write", "fill_line", /*all_banks=*/true);

    uint32_t target_way = way;
    for (uint32_t w = 0; w < DCACHE_WAYS_NUM; w++)
    {
        if (valid_array[set_idx][w] && tag_array[set_idx][w] == tag)
        {
            target_way = w;
            break;
        }
    }

    valid_array[set_idx][target_way] = true;
    dirty_array[set_idx][target_way] = false;
    tag_array[set_idx][target_way] = tag;
    plru_touch_way(set_idx, target_way);
}

bool cache_line_match(uint64_t addr1, uint64_t addr2){
    return (addr1 >> DCACHE_OFFSET_BITS) == (addr2 >> DCACHE_OFFSET_BITS);
}
void Dcache_Read(DcacheArrays &a, const DcacheLineReadReq read_req[LSU_LDU_COUNT+DCACHE_STORE_PORTS],DcacheLineReadResp resp[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const FillOut &fillout,FillIn &fillin)
{
    a.begin_data_bank_cycle();

    for (int i = 0; i < LSU_LDU_COUNT + DCACHE_STORE_PORTS; i++) {
        const auto &req = read_req[i];
        if (!req.valid) {
            resp[i] = {};
            continue;
        }
        // Only load ports read 1RW Data SRAM word-banks; store ports read only replicated Tag SRAM and write SWB.
        if (i < LSU_LDU_COUNT) {
            a.check_data_bank_access(req.set_idx, req.word_off, "read", "read_req");
        }
        memcpy(resp[i].valid, a.valid_array[req.set_idx], sizeof(a.valid_array[req.set_idx]));
        memcpy(resp[i].tag, a.tag_array[req.set_idx], sizeof(a.tag_array[req.set_idx]));
        memcpy(resp[i].dirty, a.dirty_array[req.set_idx], sizeof(a.dirty_array[req.set_idx]));
        memcpy(resp[i].uvalid, a.uvalid_array[req.set_idx], sizeof(a.uvalid_array[req.set_idx]));
        memcpy(resp[i].utag, a.utag_array[req.set_idx], sizeof(a.utag_array[req.set_idx]));
    }

    if(fillout.valid){
        memcpy(fillin.valid_snap,a.valid_array[fillout.set_idx], sizeof(a.valid_array[fillout.set_idx]));
        memcpy(fillin.tag_snap,a.tag_array[fillout.set_idx], sizeof(a.tag_array[fillout.set_idx]));
        memcpy(fillin.dirty_snap,a.dirty_array[fillout.set_idx], sizeof(a.dirty_array[fillout.set_idx]));
        memcpy(fillin.plru_tree_state,a.plru_tree_state[fillout.set_idx], sizeof(a.plru_tree_state[fillout.set_idx]));
    }
    else{
        fillin = {};
    }
}
void Dcache_Write(DcacheArrays &a, const PendingWrite pws[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const LruUpdate lru_updates[LSU_LDU_COUNT+DCACHE_STORE_PORTS], const FillWrite &fillwrite){
    for(int i=0;i<LSU_LDU_COUNT+DCACHE_STORE_PORTS;i++){
        const PendingWrite &pw = pws[i];
        const LruUpdate &lru_update = lru_updates[i];
        if(pw.valid){
            a.dirty_array[pw.set_idx][pw.way_idx] = true;
        }

        if(lru_update.valid){
            a.plru_touch_way(lru_update.set_idx, lru_update.way);
        }
    }
    if(fillwrite.valid){
        uint32_t target_way = fillwrite.way_idx;
        for (uint32_t w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (a.valid_array[fillwrite.set_idx][w] &&
                a.tag_array[fillwrite.set_idx][w] == fillwrite.tag) {
                target_way = w;
                break;
            }
        }
        a.write_dcache_line(fillwrite.set_idx, fillwrite.way_idx, fillwrite.tag);
        a.pf_array[fillwrite.set_idx][target_way] = fillwrite.is_prefetch;
        if (fillwrite.dirty) {
            a.dirty_array[fillwrite.set_idx][target_way] = true;
        }
        a.utag_install_unique(fillwrite.set_idx, target_way, fillwrite.utag, fillwrite.utag_valid);
    }

}


// Fast-warmup replay (EXP-011): one L1D access applied to the tag/valid/dirty/PLRU arrays as the cache would (hit: touch,
// store marks dirty; miss: PLRU victim, install, store installs dirty). Returns true on a miss; *wb_line is the dirty
// victim's line address, or ~0ULL if there is none.
bool DcacheArrays::warm_access(uint64_t paddr, bool is_store, uint64_t *wb_line, uint64_t vaddr) {
    const uint8_t vcolor = static_cast<uint8_t>((vaddr >> 12) & 3u);
    const AddrFields f = decode_vipt(paddr, vcolor);
    *wb_line = ~0ULL;
    for (uint32_t w = 0; w < DCACHE_WAYS_NUM; w++) {
        if (valid_array[f.set_idx][w] && tag_array[f.set_idx][w] == f.tag) {
            if (is_store) dirty_array[f.set_idx][w] = true;
            plru_touch_way(f.set_idx, w);
            return false;
        }
    }
    // Single-color residency invariant during FastWarm: evict/migrate any synonym in other 3 colors
    bool syn_dirty = false;
    const uint32_t po_set = f.set_idx & 0x3Fu;
    for (uint32_t c = 0; c < 4u; c++) {
        if (c == vcolor) continue;
        const uint32_t oset = (c << 6) | po_set;
        for (uint32_t w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (valid_array[oset][w] && tag_array[oset][w] == f.tag) {
                syn_dirty |= static_cast<bool>(dirty_array[oset][w]);
                valid_array[oset][w] = false;
                dirty_array[oset][w] = false;
                pf_array[oset][w] = false;
                uvalid_array[oset][w] = false;
            }
        }
    }
    const uint32_t v = choose_plru_tree_victim(plru_tree_state[f.set_idx], valid_array[f.set_idx]);
    if (valid_array[f.set_idx][v] && dirty_array[f.set_idx][v]) *wb_line = get_addr(f.set_idx, tag_array[f.set_idx][v], 0);
    valid_array[f.set_idx][v] = true;
    dirty_array[f.set_idx][v] = is_store || syn_dirty;
    tag_array[f.set_idx][v] = f.tag;
    utag_install_unique(f.set_idx, v, dcache_utag_hash10(vaddr, 0u), true);
    plru_touch_way(f.set_idx, v);
    return true;
}

bool CheckAddr(uint64_t addr1, uint8_t strb1, uint64_t addr2, uint8_t strb2) {
    uint64_t base1 = addr1 & ~0x3ULL;
    uint64_t base2 = addr2 & ~0x3ULL;
    uint64_t min_base = base1 < base2 ? base1 : base2;

    uint64_t diff1 = base1 - min_base;
    uint64_t diff2 = base2 - min_base;
    if (diff1 >= 8 || diff2 >= 8) return false;

    uint64_t mask1 = static_cast<uint64_t>(strb1) << diff1;
    uint64_t mask2 = static_cast<uint64_t>(strb2) << diff2;
    return (mask1 & mask2) != 0;
}
