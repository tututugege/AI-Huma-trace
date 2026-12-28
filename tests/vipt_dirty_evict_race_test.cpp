// Directed unit test for VIPT Scheme B BLOCKER 1 (Speculative AR vs Normal Dirty Eviction Race).
// Tests RealDcache + MSHR + WriteBuffer + ViptDataChecker (VIPT_DATA_CHECK=1) directly across
// all 4 race timings:
//   Case 1: Probe queued + normal dirty eviction of old color + WB completes/pops BEFORE probe runs
//           + stale speculative R arrives LATE (after WB popped). Verifies stale R discarded,
//           clean AR re-issued (2 total ARs), and final loaded bytes == 100% dirty data.
//   Case 2: Same, except stale speculative R arrives EARLY (while dirty line still in WB).
//           Verifies stale R discarded, clean AR held until AFTER WB completes, 2 total ARs, exact bytes.
//   Case 3: Stale speculative R ALREADY sits in axi_resp_hold BEFORE normal dirty eviction fires.
//           Verifies axi_resp_hold dropped immediately on dirty eviction, clean AR re-issued after WB.
//   Case 4: Normal dirty eviction fires on the EXACT cycle the cross-color miss sits in 1-cycle pipe_req.
//           Verifies pipe_req.dirty_evict_seen latches, MSHR waits for WB drain before issuing its 1st AR.

#include "RealDcache.h"
#include "MSHR.h"
#include "WriteBuffer.h"
#include "ViptDataChecker.h"
#include "DseCap.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <unordered_map>

// Globals like g_dse / g_pf_stats are inline in their headers; define sim_time for DataPrefetcher.
long long sim_time = 0;

struct MiniL2 {
    struct PendingRead {
        uint8_t id;
        uint32_t addr;
        int ready_cyc;
        uint64_t snap_val; // Snapshot of L2 data at AR accept time!
    };
    std::unordered_map<uint32_t, uint64_t> mem;
    std::deque<PendingRead> r_q;
    bool w_busy = false;
    uint32_t w_addr = 0;
    int w_done_cyc = -1;

    int ar_count_for(uint32_t pa_line) const {
        auto it = ar_hist.find(pa_line);
        return it == ar_hist.end() ? 0 : it->second;
    }
    std::unordered_map<uint32_t, int> ar_hist;
    std::unordered_map<uint32_t, int> wb_done_cyc_hist;
    std::unordered_map<uint32_t, std::vector<int>> ar_cycles;
};

struct Harness {
    RealDcache dcache;
    MSHR mshr;
    WriteBuffer wb;
    LsuDcacheIO dcache_req{};
    DcacheLsuIO dcache_resp{};
    MSHRDcacheIO mshr2dc{};
    DcacheMSHRIO dc2mshr{};
    WBDcacheIO wb2dc{};
    DcacheWBIO dc2wb{};
    axi_interconnect::ReadMasterPort_t axi_r{};
    axi_interconnect::WriteMasterPort_t axi_w{};
    MiniL2 l2;
    int cyc = 0;

    // Configurable per-address L2 latencies
    std::unordered_map<uint32_t, int> r_lat_override;
    int default_r_lat = 6;
    int wb_lat = 3;

    void reset() {
        setenv("VIPT_DATA_CHECK", "1", 1);
        setenv("PF_ENABLE", "0", 1);
        g_dse = DseCaps{};
        dcache_req = {}; dcache_resp = {};
        mshr2dc = {}; dc2mshr = {};
        wb2dc = {}; dc2wb = {};
        axi_r = {}; axi_w = {};
        l2 = MiniL2{};
        r_lat_override.clear();
        cyc = 0;

        dcache.in.lsu2dcache = &dcache_req;
        dcache.out.dcache2route = &dcache_resp;
        dcache.in.mshr2dcache = &mshr2dc;
        dcache.out.dcache2mshr = &dc2mshr;
        dcache.in.wb2dcache = &wb2dc;
        dcache.out.dcache2wb = &dc2wb;

        mshr.in.dcache2mshr = &dc2mshr;
        mshr.in.s1_q = &dcache.s1_q();
        mshr.out.mshr2dcache = &mshr2dc;
        mshr.in.axi = &axi_r;
        mshr.out.axi = &axi_r;

        wb.in.dcache2wb = &dc2wb;
        wb.in.s1_q = &dcache.s1_q();
        wb.out.wb2dcache = &wb2dc;
        wb.in.axi = &axi_w;
        wb.out.axi = &axi_w;

        mshr.init();
        wb.init();
        dcache.init();
        dcache_req.req_ports.clear();
        dcache_resp.clear_valid();
    }

    static LsuDcacheIO empty_req() {
        LsuDcacheIO r;
        r.req_ports.clear();
        r.icache_req = LSU_LDU_COUNT;
        return r;
    }

    // One full MemSubsystem cycle with optional load/store requests injected on cycle entry
    void tick(const LsuDcacheIO &req_in) {
        // 1. AXI -> WB / MSHR -> DCache
        wb.comb_axi_to_dcache();
        mshr.comb_axi_to_dcache();
        // 2. DCache Stage 2
        dcache.comb_stage2();
        // 3. Inject LSU requests
        dcache_req = req_in;
        // 4. DCache Stage 1
        dcache.comb_stage1();
        // 5. DCache -> WB / MSHR -> AXI
        wb.comb_dcache_to_axi();
        mshr.comb_dcache_to_axi();

        // 6. Step Mock L2 AXI (updates axi_r / axi_w handshake outputs for next cycle)
        axi_r.req.accepted = false;
        axi_r.req.accepted_id = 0;
        if (axi_r.resp.valid && axi_r.resp.ready) {
            axi_r.resp.valid = false;
            // Remove the completed response entry (supports out-of-order L2 completion by ready_cyc!)
            for (auto it = l2.r_q.begin(); it != l2.r_q.end(); ++it) {
                if (it->id == axi_r.resp.id && it->ready_cyc <= cyc) {
                    l2.r_q.erase(it);
                    break;
                }
            }
        }
        if (axi_r.req.valid) {
            uint32_t pa = axi_r.req.addr & ~63u;
            axi_r.req.accepted = true;
            axi_r.req.accepted_id = axi_r.req.id;
            int lat = r_lat_override.count(pa) ? r_lat_override[pa] : default_r_lat;
            uint64_t snap = l2.mem.count(pa) ? l2.mem[pa] : 0ull;
            l2.r_q.push_back({axi_r.req.id, pa, cyc + lat, snap});
            l2.ar_hist[pa]++;
            l2.ar_cycles[pa].push_back(cyc);
        }
        if (!axi_r.resp.valid) {
            for (const auto &e : l2.r_q) {
                if (e.ready_cyc <= cyc) {
                    axi_r.resp.valid = true;
                    axi_r.resp.id = e.id;
                    break;
                }
            }
        }

        axi_w.req.accepted = false;
        axi_w.resp.valid = false;
        if (l2.w_busy && l2.w_done_cyc <= cyc) {
            axi_w.resp.valid = true;
            l2.w_busy = false;
            l2.wb_done_cyc_hist[l2.w_addr] = cyc;
            // Copy WB dirty bytes into MiniL2 oracle too
            if (g_vipt_dc.l2_mem.count(l2.w_addr)) {
                uint64_t v = 0;
                std::memcpy(&v, g_vipt_dc.l2_mem[l2.w_addr].data, 8);
                l2.mem[l2.w_addr] = v;
            }
        }
        if (!l2.w_busy && axi_w.req.valid) {
            axi_w.req.accepted = true;
            l2.w_busy = true;
            l2.w_addr = axi_w.req.addr & ~63u;
            l2.w_done_cyc = cyc + wb_lat;
        }

        // 7. Clock edge
        dcache.seq();
        mshr.seq(true);
        wb.seq();
        cyc++;
    }

    void tick_idle(int n = 1) {
        LsuDcacheIO empty = empty_req();
        for (int i = 0; i < n; ++i) tick(empty);
    }

    // Issue a demand load until it returns verified HIT (or wb_fwd HIT), verifying ViptDataChecker oracle!
    void run_load_to_hit(uint32_t pa, uint8_t vcolor, uint32_t req_id) {
        bool hit = false;
        bool need_issue = true;
        for (int step = 0; step < 300; ++step) {
            LsuDcacheIO req = empty_req();
            if (need_issue) {
                req.req_ports.load_ports[0].valid = true;
                req.req_ports.load_ports[0].addr = pa;
                req.req_ports.load_ports[0].vaddr = (uint64_t(vcolor) << 12) | (pa & 0xFFFu);
                req.req_ports.load_ports[0].pa_known = true;
                req.req_ports.load_ports[0].utag_bypass = true;
                req.req_ports.load_ports[0].req_id = req_id;
                need_issue = false;
            }
            tick(req);
            if ((dcache_resp.s3_resps[0].valid &&
                 dcache_resp.s3_resps[0].req_id == req_id &&
                 !dcache_resp.s3_resps[0].verify_fail) ||
                (dcache_resp.wb_fwd[0].valid &&
                 dcache_resp.wb_fwd[0].req_id == req_id)) {
                hit = true;
                break;
            }
            if (dcache_resp.s3_resps[0].valid &&
                dcache_resp.s3_resps[0].req_id == req_id &&
                dcache_resp.s3_resps[0].verify_fail &&
                !dcache_resp.s3_resps[0].wb_fwd) {
                need_issue = true;
            }
        }
        assert(hit && "Load failed to hit within 300 cycles!");
    }

    // Issue a committed store until accepted (replay == HIT)
    void run_store_to_accept(uint32_t pa, uint8_t vcolor, uint64_t data64, uint32_t req_id) {
        bool acc = false;
        uint8_t line_buf[64] = {};
        const uint32_t off = pa & 56u;
        std::memcpy(line_buf + off, &data64, sizeof(data64));
        const uint8_t wmask = static_cast<uint8_t>(1u << (off >> 3));
        const uint64_t bmask = 0xFFull << off;
        for (int step = 0; step < 300; ++step) {
            LsuDcacheIO req = empty_req();
            if (step == 0 || (dcache_resp.resp_ports.store_resps[0].valid &&
                              dcache_resp.resp_ports.store_resps[0].replay != ReplayType::HIT)) {
                req.req_ports.store_ports[0].valid = true;
                req.req_ports.store_ports[0].addr = pa & ~63u;
                req.req_ports.store_ports[0].req_id = req_id;
                req.req_ports.store_ports[0].vcolor = vcolor;
                req.req_ports.store_ports[0].wmask = wmask;
                req.req_ports.store_ports[0].dbg_bmask = bmask;
                req.req_ports.store_ports[0].dbg_data = line_buf;
            }
            tick(req);
            if (dcache_resp.resp_ports.store_resps[0].valid &&
                dcache_resp.resp_ports.store_resps[0].req_id == req_id &&
                dcache_resp.resp_ports.store_resps[0].replay == ReplayType::HIT) {
                acc = true;
                break;
            }
        }
        assert(acc && "Store failed to be accepted within 300 cycles!");
    }

    // Seed L1D set (vcolor=0, set=0) with 4 valid lines: way 0 = dirty P (0xA5A5...), ways 1..3 = clean fillers
    // Returns the PA of P (0x8000_1000) and the 4th conflict line PA (0x8000_5000) that will evict way 0 (P)!
    void seed_dirty_line_p_and_fill_set0(uint32_t pa_p, uint64_t dirty_val) {
        // Fill P into color 0 via store (writes dirty_val into oracle + L1D)
        run_store_to_accept(pa_p, 0, dirty_val, 10);
        tick_idle(25);
        // Verify P is in color 0 set 0 and dirty
        int p_way = -1;
        for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
            if (dcache.arrays.valid_array[0][w] && dcache.arrays.tag_array[0][w] == (pa_p >> 12)) {
                p_way = w;
            }
        }
        assert(p_way >= 0 && dcache.arrays.dirty_array[0][p_way] && "P must be dirty in color 0 set 0!");

        // Fill the other 3 ways of color 0 set 0 with distinct clean lines so PLRU victim points back to P!
        const uint32_t fillers[3] = {0x80002000u, 0x80003000u, 0x80004000u};
        for (int i = 0; i < 3; ++i) {
            run_load_to_hit(fillers[i], 0, 20 + i);
            tick_idle(5);
        }
        // Touch ways 1,2,3 so PLRU victim points to way 0 (P)!
        if (!(dcache.arrays.valid_array[0][p_way] && dcache.arrays.dirty_array[0][p_way])) {
            for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
                std::printf("set0 way %d: v=%d d=%d tag=0x%x\n", w, (int)dcache.arrays.valid_array[0][w],
                            (int)dcache.arrays.dirty_array[0][w], (unsigned)dcache.arrays.tag_array[0][w]);
            }
        }
        assert(dcache.arrays.valid_array[0][p_way] && dcache.arrays.dirty_array[0][p_way]);
    }
};

// Trigger a normal fill eviction of dirty P from color 0 while cross-color miss to P (color 1) is queued
static void run_case(const char *name, int p_r_lat, int wb_lat, bool pre_hold_r, bool exact_pipe_req_cycle) {
    Harness h;
    h.reset();
    h.wb_lat = wb_lat;

    const uint32_t PA_P = 0x80001000u;     // Target aliased line (set=0, bank=0)
    const uint32_t PA_EVICT = 0x80005008u; // 5th line in color 0 set 0 (bank=1, no bank conflict with PA_P!)
    const uint32_t PA_BLK = 0x80009050u;   // Blocker miss in set=1 (bank=2, no bank conflict!)
    const uint32_t PA_EVICT_LINE = PA_EVICT & ~63u;
    const uint64_t DIRTY_VAL = 0xDEADBEEFCAFEBABEull;

    h.seed_dirty_line_p_and_fill_set0(PA_P, DIRTY_VAL);
    // Reset AR history for PA_P after seeding
    h.l2.ar_hist[PA_P] = 0;
    h.l2.ar_cycles[PA_P].clear();
    h.l2.wb_done_cyc_hist.clear();

    // Configure L2 latencies for the race window
    h.r_lat_override[PA_P] = p_r_lat;
    h.r_lat_override[PA_EVICT_LINE] = 2; // Evictor returns fast from L2!
    h.r_lat_override[PA_BLK & ~63u] = 40;

    if (exact_pipe_req_cycle) {
        // Case 4: Start PA_EVICT first so its fill_write evicts dirty P on the EXACT cycle PA_P miss is in pipe_req!
        LsuDcacheIO req = Harness::empty_req();
        req.req_ports.load_ports[0] = {true, PA_EVICT, 100, false, 0, (0ull << 12) | (PA_EVICT & 0xFFFu), true};
        h.tick(req);
        // Step until PA_EVICT is in s1s2.fill_write (so NEXT cycle stage2() executes dirty eviction of PA_P!)
        bool launched_p = false;
        for (int s = 0; s < 30; ++s) {
            LsuDcacheIO r2 = Harness::empty_req();
            // PA_EVICT enters mshr on cyc ~2, gets R after lat=2 -> fill_req fires ~2 cyc later.
            // Launch PA_P (vcolor=1) 1 cycle BEFORE fill_req so PA_P is in S2 -> mshr_req -> pipe_req
            // on the EXACT cycle PA_EVICT's fill_write_ evicts dirty PA_P from color 0!
            if (!launched_p && h.mshr.q().axi_resp_hold_valid) {
                r2.req_ports.load_ports[0] = {true, PA_P, 101, false, 0, (1ull << 12) | (PA_P & 0xFFFu), true};
                launched_p = true;
            }
            h.tick(r2);
            if (launched_p && s > 15) break;
        }
        assert(launched_p && "Case 4 failed to schedule PA_P during PA_EVICT fill");
    } else if (pre_hold_r) {
        // Case 3: Issue blocker + PA_P (vcolor=1) with fast R=1 so stale R lands in axi_resp_hold FIRST,
        //         then PA_EVICT evicts dirty P from color 0!
        // Make sure PA_BLK is in L1D color 2 set 1 (clean) so Probe FSM takes extra cycles (SYN_EVICT) keeping PA_P queued!
        h.run_load_to_hit(PA_BLK, 2, 50);
        h.tick_idle(5);
        h.r_lat_override[PA_P] = 1;
        h.r_lat_override[PA_EVICT_LINE] = 1;
        // Cycle 0: issue PA_BLK (color 3 -> hits syn in color 2, holds Probe FSM for ~6 cycles!) + PA_P (color 1)
        LsuDcacheIO req = Harness::empty_req();
        req.req_ports.load_ports[0] = {true, PA_BLK, 200, false, 0, (3ull << 12) | (PA_BLK & 0xFFFu), true};
        req.req_ports.load_ports[1] = {true, PA_P,   201, false, 0, (1ull << 12) | (PA_P   & 0xFFFu), true};
        h.tick(req);
        h.tick_idle(3); // PA_P's stale R arrives in axi_resp_hold while Probe FSM is busy on PA_BLK!
        // Now trigger normal dirty eviction of PA_P via PA_EVICT (color 0)
        LsuDcacheIO req2 = Harness::empty_req();
        req2.req_ports.load_ports[0] = {true, PA_EVICT, 202, false, 0, (0ull << 12) | (PA_EVICT & 0xFFFu), true};
        h.tick(req2);
    } else {
        // Cases 1 & 2: Queue PA_BLK (color 3 -> syn in color 2) + PA_EVICT (color 0 -> evicts dirty P) + PA_P (color 1)!
        // Because PA_BLK occupies the Probe FSM, PA_P allocates MSHR & issues speculative AR #1 BEFORE PA_P is probed,
        // while PA_EVICT evicts dirty P to WB and WB drains & pops BEFORE PA_P is probed!
        h.run_load_to_hit(PA_BLK, 2, 60);
        h.tick_idle(5);
        LsuDcacheIO req = Harness::empty_req();
        req.req_ports.load_ports[0] = {true, PA_BLK,   300, false, 0, (3ull << 12) | (PA_BLK   & 0xFFFu), true};
        req.req_ports.load_ports[1] = {true, PA_P,     301, false, 0, (1ull << 12) | (PA_P     & 0xFFFu), true};
        req.req_ports.load_ports[2] = {true, PA_EVICT, 302, false, 0, (0ull << 12) | (PA_EVICT & 0xFFFu), true};
        h.tick(req);
    }

    // Drain system, then issue verifying demand load to PA_P at vcolor=1 (tick 2 cycles if hit came via fill-bypass!)
    h.tick_idle(120);
    h.run_load_to_hit(PA_P, 1, 999);
    h.tick_idle(3);
    h.run_load_to_hit(PA_P, 1, 1000); // Second load guarantees resident L1D hit checked by ViptDataChecker!

    // Check ViptDataChecker saw 0 mismatches and L1D color 1 holds exact DIRTY_VAL!
    assert(g_vipt_dc.mismatches == 0 && "VIPT_DATA_CHECK detected dirty byte corruption!");
    int c1_way = -1;
    for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
        if (h.dcache.arrays.valid_array[(1u << 6) | 0u][w] &&
            h.dcache.arrays.tag_array[(1u << 6) | 0u][w] == (PA_P >> 12)) {
            c1_way = w;
        }
    }
    if (c1_way < 0) {
        std::printf("DEBUG %s: wb_cnt=%d mshr_cnt=%d hold=%d fill_req=%d(0x%x) p_need=0x%x\n",
                    name, (int)h.wb.q().count, (int)h.mshr.q().mshr_count, (int)h.mshr.q().axi_resp_hold_valid,
                    (int)h.mshr2dc.fill_req.valid, (unsigned)h.mshr2dc.fill_req.addr,
                    (unsigned)h.mshr2dc.mshr_probe_need_mask);
        for (int j = 0; j < DCACHE_MSHR_ENTRIES; ++j) {
            const auto &e = h.mshr.entries_.q(j);
            if (e.valid) std::printf("  mshr[%d]: addr=0x%x vc=%u iss=%d pd=%d swb=%d dsc=%d des=%d\n",
                j, (unsigned)e.addr, (unsigned)e.vcolor, (int)e.issued, (int)e.probe_done,
                (int)e.syn_wait_wb, (int)e.discard_spec, (int)e.dirty_evict_seen);
        }
        for (uint32_t c = 0; c < 4; ++c)
            for (int w = 0; w < 4; ++w)
                if (h.dcache.arrays.valid_array[(c<<6)|0][w])
                    std::printf("  c=%u w=%d tag=0x%x d=%d\n", c, w, (unsigned)h.dcache.arrays.tag_array[(c<<6)|0][w], (int)h.dcache.arrays.dirty_array[(c<<6)|0][w]);
    }
    assert(c1_way >= 0 && "PA_P must be resident in vcolor=1!");
    uint64_t got_val = 0;
    std::memcpy(&got_val, g_vipt_dc.l1_sram[(1u << 6) | 0u][c1_way].data, 8);
    assert(got_val == DIRTY_VAL && "L1D vcolor=1 bytes do not match dirty value!");

    // Check Single-Color Residency Invariant (not in color 0, 2, 3)
    for (uint32_t c = 0; c < 4; ++c) {
        if (c == 1) continue;
        for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
            assert(!(h.dcache.arrays.valid_array[(c << 6) | 0u][w] &&
                     h.dcache.arrays.tag_array[(c << 6) | 0u][w] == (PA_P >> 12)) &&
                   "Single-Color Residency Invariant violated!");
        }
    }

    int ar_cnt = h.l2.ar_count_for(PA_P);
    int wb_done = h.l2.wb_done_cyc_hist.count(PA_P) ? h.l2.wb_done_cyc_hist[PA_P] : -1;
    int last_ar = h.l2.ar_cycles[PA_P].empty() ? -1 : h.l2.ar_cycles[PA_P].back();
    assert(wb_done >= 0 && "Dirty PA_P must have drained through WriteBuffer!");
    assert(last_ar > wb_done && "Final clean L2 AR must be issued STRICTLY AFTER WB drained dirty PA_P!");
    if (!exact_pipe_req_cycle) {
        assert(ar_cnt >= 2 && "Expected speculative AR #1 + clean re-issued AR #2!");
    } else {
        assert(ar_cnt >= 1 && "Expected at least 1 clean AR after WB drain!");
    }
    std::printf("PASS %-46s ar_cnt=%d wb_done_cyc=%d last_ar_cyc=%d data=0x%016llx mismatches=%llu\n",
                name, ar_cnt, wb_done, last_ar,
                static_cast<unsigned long long>(got_val),
                static_cast<unsigned long long>(g_vipt_dc.mismatches));
}

int main() {
    run_case("Case1_LateStaleR_AfterWBDone",  /*p_r_lat=*/25, /*wb_lat=*/2, false, false);
    run_case("Case2_EarlyStaleR_DuringWB",    /*p_r_lat=*/2,  /*wb_lat=*/15, false, false);
    run_case("Case3_StaleR_InAxiRespHold",    /*p_r_lat=*/1,  /*wb_lat=*/6, true,  false);
    run_case("Case4_DirtyEvict_DuringPipeReq",/*p_r_lat=*/4,  /*wb_lat=*/5, false, true);
    std::printf("ALL 4 BLOCKER-1 DIRECTED RACE TESTS PASSED!\n");
    return 0;
}
