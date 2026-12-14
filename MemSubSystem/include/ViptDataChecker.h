#pragma once

#include "config.h"

#include "DcacheConfig.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>

// Shadow byte-level coherence verifier for VIPT L1D Scheme B (enabled ONLY when env VIPT_DATA_CHECK=1).
// Tracks committed store bytes across L1D SRAM, SWB, WriteBuffer, L2/DRAM, and MSHR merge buffers,
// verifying zero dirty-byte loss and zero stale-synonym reads across all cross-color collisions.
struct ViptLineBytes {
    uint8_t data[64] = {};
    uint64_t mask = 0;

    void clear() {
        mask = 0;
        std::memset(data, 0, sizeof(data));
    }
    void overlay(const ViptLineBytes &src) {
        uint64_t m = src.mask;
        while (m) {
            int b = __builtin_ctzll(m);
            data[b] = src.data[b];
            m &= (m - 1);
        }
        mask |= src.mask;
    }
    void apply_store(uint32_t addr, uint8_t strb, uint64_t dbg_data,
                     bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        const uint32_t w0 = (addr >> 3) & 7u;
        for (uint32_t b = 0; b < 8u; ++b) {
            if ((strb >> b) & 1u) {
                const uint32_t off = w0 * 8u + b;
                data[off] = static_cast<uint8_t>((dbg_data >> (8u * b)) & 0xFFu);
                mask |= (1ull << off);
            }
        }
        if (l2_valid) {
            const uint32_t w1 = static_cast<uint32_t>(l2_word) & 7u;
            for (uint32_t b = 0; b < 8u; ++b) {
                if ((dbg_l2_strb >> b) & 1u) {
                    const uint32_t off = w1 * 8u + b;
                    data[off] = static_cast<uint8_t>((dbg_l2_data >> (8u * b)) & 0xFFu);
                    mask |= (1ull << off);
                }
            }
        }
    }
};

struct ViptDataChecker {
    static constexpr int kMaxSwb = 16;
    static constexpr int kMaxPorts = LSU_LDU_COUNT + LSU_STA_COUNT;

    bool enabled = false;
    bool initialized = false;

    std::unordered_map<uint32_t, ViptLineBytes> oracle;
    std::unordered_map<uint32_t, ViptLineBytes> l2_mem;

    ViptLineBytes l1_sram[DCACHE_SETS_NUM][DCACHE_WAYS_NUM];
    ViptLineBytes swb[kMaxSwb];
    bool swb_valid[kMaxSwb] = {};
    uint16_t swb_set[kMaxSwb] = {};
    uint8_t swb_way[kMaxSwb] = {};

    ViptLineBytes wb[DCACHE_WB_ENTRIES];
    uint32_t wb_addr[DCACHE_WB_ENTRIES] = {};
    bool wb_valid[DCACHE_WB_ENTRIES] = {};

    ViptLineBytes mshr_pipe[kMaxPorts];
    ViptLineBytes mshr_merge[DCACHE_MSHR_ENTRIES];
    ViptLineBytes mshr_l2[DCACHE_MSHR_ENTRIES];
    ViptLineBytes fill_merge_s1s2;
    ViptLineBytes fill_merge_this_cyc;
    bool fill_merge_s1s2_valid = false;

    uint64_t stores_checked = 0;
    uint64_t loads_checked = 0;
    uint64_t wb_bypasses_checked = 0;
    uint64_t wb_merges_checked = 0;
    uint64_t fills_checked = 0;
    uint64_t syn_clean_checked = 0;
    uint64_t syn_dirty_checked = 0;
    uint64_t swb_evict_merges_checked = 0;
    uint64_t mismatches = 0;

    void init_once() {
        if (!initialized) {
            const char *e = std::getenv("VIPT_DATA_CHECK");
            enabled = (e && e[0] == '1');
            initialized = true;
            if (enabled) {
                std::atexit([]() {
                    extern ViptDataChecker g_vipt_dc;
                    g_vipt_dc.print_summary();
                });
            }
        }
        reset();
    }

    void reset() {
        oracle.clear();
        l2_mem.clear();
        for (int s = 0; s < DCACHE_SETS_NUM; ++s)
            for (int w = 0; w < DCACHE_WAYS_NUM; ++w)
                l1_sram[s][w].clear();
        for (int k = 0; k < kMaxSwb; ++k) {
            swb[k].clear();
            swb_valid[k] = false;
            swb_set[k] = 0;
            swb_way[k] = 0;
        }
        for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
            wb[k].clear();
            wb_addr[k] = 0;
            wb_valid[k] = false;
        }
        for (int p = 0; p < kMaxPorts; ++p) mshr_pipe[p].clear();
        for (int m = 0; m < DCACHE_MSHR_ENTRIES; ++m) {
            mshr_merge[m].clear();
            mshr_l2[m].clear();
        }
        fill_merge_s1s2.clear();
        fill_merge_this_cyc.clear();
        fill_merge_s1s2_valid = false;
    }

    static uint32_t line_of(uint32_t addr) {
        return addr & ~(static_cast<uint32_t>(DCACHE_LINE_SIZE) - 1u);
    }

    void fail(const char *tag, uint32_t pa_line, const ViptLineBytes &got, const ViptLineBytes &exp) {
        mismatches++;
        std::fprintf(stderr,
                     "[VIPT-DATA-CHECK][FAIL] %s pa_line=0x%08x got_mask=0x%016llx exp_mask=0x%016llx\n",
                     tag, pa_line,
                     static_cast<unsigned long long>(got.mask),
                     static_cast<unsigned long long>(exp.mask));
        for (int b = 0; b < 64; ++b) {
            const bool em = (exp.mask >> b) & 1u;
            const bool gm = (got.mask >> b) & 1u;
            if (em && (!gm || got.data[b] != exp.data[b])) {
                std::fprintf(stderr, "  byte[%02d]: exp=0x%02x got=%s0x%02x\n",
                             b, exp.data[b], gm ? "" : "<MISSING>", got.data[b]);
            }
        }
        std::fflush(stderr);
        std::abort();
    }

    void check_matches(const char *tag, uint32_t pa_line, const ViptLineBytes &got, const ViptLineBytes &exp) {
        if ((got.mask & exp.mask) != exp.mask) {
            fail(tag, pa_line, got, exp);
        }
        uint64_t m = exp.mask;
        while (m) {
            int b = __builtin_ctzll(m);
            if (got.data[b] != exp.data[b]) {
                fail(tag, pa_line, got, exp);
            }
            m &= (m - 1);
        }
    }

    ViptLineBytes read_l1_plus_swb(uint16_t set_idx, uint8_t way_idx) const {
        ViptLineBytes res = l1_sram[set_idx][way_idx];
        for (int k = 0; k < kMaxSwb; ++k) {
            if (swb_valid[k] && swb_set[k] == set_idx && swb_way[k] == way_idx) {
                res.overlay(swb[k]);
            }
        }
        return res;
    }

    // Record accepted store in oracle
    void on_store_oracle(uint32_t addr, uint8_t strb, uint64_t dbg_data,
                         bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        stores_checked++;
        oracle[line_of(addr)].apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
    }

    // Check Load/ICache/PTW L1D hit against oracle
    void on_load_l1_hit(uint32_t addr, uint16_t set_idx, uint8_t way_idx) {
        if (!enabled) return;
        loads_checked++;
        const uint32_t pl = line_of(addr);
        auto it = oracle.find(pl);
        if (it == oracle.end() || it->second.mask == 0) return;
        ViptLineBytes got = read_l1_plus_swb(set_idx, way_idx);
        check_matches("LOAD_L1_HIT", pl, got, it->second);
    }

    // Check Load/ICache/PTW WB bypass against oracle
    void on_load_wb_bypass(uint32_t addr) {
        if (!enabled) return;
        wb_bypasses_checked++;
        const uint32_t pl = line_of(addr);
        auto it = oracle.find(pl);
        if (it == oracle.end() || it->second.mask == 0) return;
        int found = -1;
        for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
            if (wb_valid[k] && wb_addr[k] == pl) { found = k; break; }
        }
        if (found < 0) fail("LOAD_WB_BYPASS_MISSING", pl, ViptLineBytes{}, it->second);
        check_matches("LOAD_WB_BYPASS", pl, wb[found], it->second);
    }

    // Store merged into WB entry
    void on_store_wb_merge(uint32_t addr, uint8_t strb, uint64_t dbg_data,
                           bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        wb_merges_checked++;
        const uint32_t pl = line_of(addr);
        int found = -1;
        for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
            if (wb_valid[k] && wb_addr[k] == pl) { found = k; break; }
        }
        if (found < 0) fail("STORE_WB_MERGE_MISSING", pl, ViptLineBytes{}, oracle[pl]);
        wb[found].apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
    }

    // Drain 1 bank (8 bytes) from SWB slot k to L1D SRAM
    void on_swb_drain_bank(int k, int bank) {
        if (!enabled || !swb_valid[k]) return;
        const uint16_t s = swb_set[k];
        const uint8_t w = swb_way[k];
        for (int b = 0; b < 8; ++b) {
            const int off = bank * 8 + b;
            if ((swb[k].mask >> off) & 1u) {
                l1_sram[s][w].data[off] = swb[k].data[off];
                l1_sram[s][w].mask |= (1ull << off);
                swb[k].mask &= ~(1ull << off);
            }
        }
        if (swb[k].mask == 0) {
            swb_valid[k] = false;
        }
    }

    // Enqueue or merge L1D store hit into SWB slot k (or directly to SRAM if !hw_swb)
    void on_swb_enqueue(int k, uint16_t set_idx, uint8_t way_idx,
                        uint32_t addr, uint8_t strb, uint64_t dbg_data,
                        bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        if (!swb_valid[k]) {
            swb[k].clear();
            swb_valid[k] = true;
            swb_set[k] = set_idx;
            swb_way[k] = way_idx;
        }
        swb[k].apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
    }

    void on_l1_direct_write(uint16_t set_idx, uint8_t way_idx,
                            uint32_t addr, uint8_t strb, uint64_t dbg_data,
                            bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        l1_sram[set_idx][way_idx].apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
    }

    // Clean eviction / clean synonym invalidation: verify no dirty bytes lost vs L2
    void on_clean_evict_or_inval(uint32_t pa_line, uint16_t set_idx, uint8_t way_idx, bool is_syn) {
        if (!enabled) return;
        if (is_syn) syn_clean_checked++;
        ViptLineBytes cur = read_l1_plus_swb(set_idx, way_idx);
        if (cur.mask != 0) {
            auto it = l2_mem.find(pa_line);
            ViptLineBytes l2v = (it != l2_mem.end()) ? it->second : ViptLineBytes{};
            check_matches(is_syn ? "SYN_CLEAN_INVAL_LOST_DIRTY" : "FILL_CLEAN_EVICT_LOST_DIRTY",
                          pa_line, l2v, cur);
        }
        l1_sram[set_idx][way_idx].clear();
        for (int k = 0; k < kMaxSwb; ++k) {
            if (swb_valid[k] && swb_set[k] == set_idx && swb_way[k] == way_idx) {
                swb[k].clear();
                swb_valid[k] = false;
            }
        }
    }

    // Dirty eviction (fill victim or dirty synonym): merge SWB + SRAM, stage for WB push, clear L1+SWB
    ViptLineBytes staged_dirty_push;
    uint32_t staged_dirty_addr = 0;
    bool staged_dirty_valid = false;

    void on_dirty_evict(uint32_t pa_line, uint16_t set_idx, uint8_t way_idx, bool is_syn) {
        if (!enabled) return;
        if (is_syn) syn_dirty_checked++;
        ViptLineBytes ev = l1_sram[set_idx][way_idx];
        for (int k = 0; k < kMaxSwb; ++k) {
            if (swb_valid[k] && swb_set[k] == set_idx && swb_way[k] == way_idx) {
                ev.overlay(swb[k]);
                swb[k].clear();
                swb_valid[k] = false;
                swb_evict_merges_checked++;
            }
        }
        l1_sram[set_idx][way_idx].clear();
        staged_dirty_push = ev;
        staged_dirty_addr = pa_line;
        staged_dirty_valid = true;
    }

    void on_wb_push(int wb_idx, uint32_t pa_line) {
        if (!enabled) return;
        if (staged_dirty_valid && staged_dirty_addr == pa_line) {
            wb[wb_idx] = staged_dirty_push;
            staged_dirty_valid = false;
        } else {
            wb[wb_idx].clear();
        }
        wb_addr[wb_idx] = pa_line;
        wb_valid[wb_idx] = true;
    }

    void on_wb_pop(int wb_idx) {
        if (!enabled || !wb_valid[wb_idx]) return;
        l2_mem[wb_addr[wb_idx]].overlay(wb[wb_idx]);
        wb[wb_idx].clear();
        wb_valid[wb_idx] = false;
    }

    // MSHR store payload tracking (through 1-cycle pipe_req into mshr_merge[id])
    ViptLineBytes next_mshr_pipe[kMaxPorts];

    void on_mshr_req_store(int port, uint32_t addr, uint8_t strb, uint64_t dbg_data,
                           bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        next_mshr_pipe[port].clear();
        next_mshr_pipe[port].apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
    }

    void on_mshr_pipe_consume(int port, int entry_idx, bool is_new_alloc) {
        if (!enabled) return;
        if (is_new_alloc) {
            mshr_merge[entry_idx].clear();
            mshr_l2[entry_idx].clear();
        }
        if (mshr_pipe[port].mask != 0) {
            mshr_merge[entry_idx].overlay(mshr_pipe[port]);
        }
    }

    void on_mshr_pipe_advance() {
        if (!enabled) return;
        for (int p = 0; p < kMaxPorts; ++p) {
            mshr_pipe[p] = next_mshr_pipe[p];
            next_mshr_pipe[p].clear();
        }
    }

    // Snapshot L2 on non-discarded AXI R beat
    void on_mshr_axi_r_accept(int id, uint32_t pa_line) {
        if (!enabled) return;
        auto it = l2_mem.find(pa_line);
        if (it != l2_mem.end()) mshr_l2[id] = it->second;
        else mshr_l2[id].clear();
    }

    // Store merged into fill_req
    void on_fill_req_merge(bool same_cyc_install, uint32_t addr, uint8_t strb, uint64_t dbg_data,
                           bool l2_valid, uint8_t l2_word, uint8_t dbg_l2_strb, uint64_t dbg_l2_data) {
        if (!enabled) return;
        if (same_cyc_install) {
            fill_merge_this_cyc.apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
        } else {
            fill_merge_s1s2.apply_store(addr, strb, dbg_data, l2_valid, l2_word, dbg_l2_strb, dbg_l2_data);
            fill_merge_s1s2_valid = true;
        }
    }

    // Install MSHR fill into L1D (set, way) and verify against oracle!
    void on_fill_install(int mshr_id, uint32_t pa_line, uint16_t set_idx, uint8_t way_idx) {
        if (!enabled) return;
        fills_checked++;
        ViptLineBytes filled = mshr_l2[mshr_id];
        filled.overlay(mshr_merge[mshr_id]);
        if (fill_merge_s1s2_valid) {
            filled.overlay(fill_merge_s1s2);
            fill_merge_s1s2.clear();
            fill_merge_s1s2_valid = false;
        }
        if (fill_merge_this_cyc.mask != 0) {
            filled.overlay(fill_merge_this_cyc);
            fill_merge_this_cyc.clear();
        }
        l1_sram[set_idx][way_idx] = filled;
        mshr_merge[mshr_id].clear();
        mshr_l2[mshr_id].clear();
        auto it = oracle.find(pa_line);
        if (it != oracle.end() && it->second.mask != 0) {
            check_matches("FILL_INSTALL_VS_ORACLE", pa_line, filled, it->second);
        }
    }

    void print_summary() const {
        if (!enabled) return;
        std::fprintf(stderr,
                     "[VIPT-DATA-CHECK] stores=%llu loads=%llu wb_byp=%llu wb_mrg=%llu "
                     "fills=%llu syn_clean=%llu syn_dirty=%llu swb_evict_mrg=%llu mismatches=%llu\n",
                     static_cast<unsigned long long>(stores_checked),
                     static_cast<unsigned long long>(loads_checked),
                     static_cast<unsigned long long>(wb_bypasses_checked),
                     static_cast<unsigned long long>(wb_merges_checked),
                     static_cast<unsigned long long>(fills_checked),
                     static_cast<unsigned long long>(syn_clean_checked),
                     static_cast<unsigned long long>(syn_dirty_checked),
                     static_cast<unsigned long long>(swb_evict_merges_checked),
                     static_cast<unsigned long long>(mismatches));
    }
};

inline ViptDataChecker g_vipt_dc;

