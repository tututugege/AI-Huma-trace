// Directed unit test for VIPT Scheme B R2-final fixes:
//   - BLOCKER 1 (PTW & ICache): Dirty PTE / code line evicted by normal fill during 4-color P3 scan
//     while speculative parallel MASTER_PTW_R / ICache L2 read is in flight:
//       Case 1: PTW late stale R (arrives AFTER WB already drained & popped before P3 reached old color).
//       Case 2: PTW early stale R (arrives WHILE dirty PTE is still in WB; clean AR held until post-WB).
//       Case 3: ICache dirty code line evicted during 4-color scan -> MemRouteBlock waits for WB drain
//               and signals icache_resp.resp_l2_stale=true strictly after WB completion.
//   - BLOCKER 2 (Pure-FF MSHR comb_outputs_axi): MSHR issues AR from pure FF on the EXACT same cycle
//     a normal fill dirty-evicts the same PA -> comb_inputs_axi arms discard_spec cleanly, discards
//     stale R, re-issues clean AR strictly after WB drains, and delivers exact dirty bytes.

#include "RealDcache.h"
#include "MSHR.h"
#include "WriteBuffer.h"
#include "MemRouteBlock.h"
#include "ViptDataChecker.h"
#include "DseCap.h"
#include "trace_hook.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <unordered_map>

long long sim_time = 0;

// Minimal committed-memory stub required by MemRouteBlock.cpp
namespace tbhook {
static std::unordered_map<uint64_t, uint32_t> g_stub_mem;
uint32_t mem_read_committed(uint64_t addr) {
    auto it = g_stub_mem.find(addr & ~3ULL);
    return (it != g_stub_mem.end()) ? it->second : 0u;
}
} // namespace tbhook

namespace {

static LsuDcacheIO make_empty_lsu_req() {
    LsuDcacheIO r;
    r.req_ports.clear();
    r.icache_req = LSU_LDU_COUNT;
    return r;
}

struct PendingRead {
    uint8_t id = 0;
    uint32_t addr = 0;
    uint64_t l2_word = 0; // actual 64-bit word snapshot from backing L2 at AR accept time!
    int ready_cyc = 0;
};

struct PendingWrite {
    uint8_t id = 0;
    uint32_t addr = 0;
    uint64_t data_word = 0;
    int ready_cyc = 0;
};

struct RouteHarness {
    RealDcache dcache;
    MSHR mshr;
    WriteBuffer wb;
    MemRouteBlock route;

    LsuDcacheIO dcache_req_mux{};
    DcacheLsuIO dcache_resp_route{};
    DcacheLsuIO lsu_resp{};
    DCacheReqPorts lsu_req{};
    ICacheMemPortReq ic_req{};
    ICacheMemPortResp ic_resp{};
    PtwReq ptw_req{};
    PtwGrant ptw_grant{};
    PtwEvent ptw_events{};
    ReplayWakeup wakeup{};

    DcacheMSHRIO dcache_mshr_io{};
    MSHRDcacheIO mshr_dcache_io{};
    DcacheWBIO dcache_wb_io{};
    WBDcacheIO wb_dcache_io{};

    axi_interconnect::ReadMasterPort_t dc_axi_r{};
    axi_interconnect::WriteMasterPort_t dc_axi_w{};
    axi_interconnect::ReadMasterPort_t ptw_axi_r{};

    std::deque<PendingRead> dc_r_q;
    std::deque<PendingRead> ptw_r_q;
    std::deque<PendingWrite> dc_w_q;

    // Backing L2 word store (real payload tracked independently of tbhook!)
    std::unordered_map<uint32_t, uint64_t> l2_word;
    std::unordered_map<uint32_t, uint64_t> l1_shadow_word;

    int cyc = 0;
    int dc_ar_lat = 4;
    int ptw_ar_lat = 4;
    int wb_aw_lat = 2;
    bool hold_dc_ar = false;
    bool hold_wb_b = false;

    int ptw_ar_cnt = 0;
    int ptw_last_ar_cyc = -1;
    uint64_t ptw_delivered_l2_word = 0;
    bool ptw_event_seen = false;
    int ptw_event_cyc = -1;

    int dc_ar_cnt = 0;
    int dc_last_ar_cyc = -1;
    int wb_done_cyc = -1;

    bool ic_stale_seen = false;
    int ic_stale_cyc = -1;

    void reset() {
        setenv("VIPT_DATA_CHECK", "1", 1);
        g_vipt_dc = ViptDataChecker{};
        g_vipt_dc.enabled = true;
        tbhook::g_stub_mem.clear();
        dcache_req_mux = make_empty_lsu_req();
        dcache_resp_route = {};
        lsu_resp = {};
        lsu_req.clear();
        ic_req = {};
        ic_resp = {};
        ptw_req = {};
        ptw_grant = {};
        ptw_events = {};
        wakeup = {};
        dcache_mshr_io = {};
        mshr_dcache_io = {};
        dcache_wb_io = {};
        wb_dcache_io = {};
        dc_axi_r = {};
        dc_axi_w = {};
        ptw_axi_r = {};
        dc_r_q.clear();
        ptw_r_q.clear();
        dc_w_q.clear();
        l2_word.clear();
        l1_shadow_word.clear();

        dcache.in.lsu2dcache = &dcache_req_mux;
        dcache.out.dcache2route = &dcache_resp_route;
        dcache.in.mshr2dcache = &mshr_dcache_io;
        dcache.out.dcache2mshr = &dcache_mshr_io;
        dcache.in.wb2dcache = &wb_dcache_io;
        dcache.out.dcache2wb = &dcache_wb_io;

        mshr.in.dcache2mshr = &dcache_mshr_io;
        mshr.in.s1_q = &dcache.s1_q();
        mshr.out.mshr2dcache = &mshr_dcache_io;
        mshr.in.axi = &dc_axi_r;
        mshr.out.axi = &dc_axi_r;

        wb.in.dcache2wb = &dcache_wb_io;
        wb.in.s1_q = &dcache.s1_q();
        wb.out.wb2dcache = &wb_dcache_io;
        wb.in.axi = &dc_axi_w;
        wb.out.axi = &dc_axi_w;

        route.in.dcache_resp = &dcache_resp_route;
        route.out.dcache_req = &dcache_req_mux;
        route.in.lsu_req = &lsu_req;
        route.out.lsu_resp = &lsu_resp;
        route.in.icache_req = &ic_req;
        route.out.icache_resp = &ic_resp;
        route.in.ptw_walk_req = &ptw_req;
        route.out.ptw_grant = &ptw_grant;
        route.out.ptw_events = &ptw_events;
        route.out.wakeup = &wakeup;
        route.in.ptw_axi = &ptw_axi_r;
        route.out.ptw_axi = &ptw_axi_r;

        mshr.init();
        wb.init();
        dcache.init();
        route.init();

        cyc = 0;
        dc_ar_lat = 4;
        ptw_ar_lat = 4;
        wb_aw_lat = 2;
        hold_dc_ar = false;
        hold_wb_b = false;
        ptw_ar_cnt = 0;
        ptw_last_ar_cyc = -1;
        ptw_delivered_l2_word = 0;
        ptw_event_seen = false;
        ptw_event_cyc = -1;
        dc_ar_cnt = 0;
        dc_last_ar_cyc = -1;
        wb_done_cyc = -1;
        ic_stale_seen = false;
        ic_stale_cyc = -1;
    }

    void tick(const DCacheReqPorts &lsu_in, const PtwReq &ptw_in, const ICacheMemPortReq &ic_in) {
        lsu_req = lsu_in;
        ptw_req = ptw_in;
        ic_req = ic_in;

        // 1. AXI outputs (deliver ready responses & clear previous accepted pulses)
        dc_axi_r.req.ready = !hold_dc_ar;
        dc_axi_r.req.accepted = false;
        dc_axi_r.resp.valid = false;
        if (!dc_r_q.empty() && dc_r_q.front().ready_cyc <= cyc) {
            dc_axi_r.resp.valid = true;
            dc_axi_r.resp.id = dc_r_q.front().id;
        }

        ptw_axi_r.req.ready = true;
        ptw_axi_r.req.accepted = false;
        ptw_axi_r.resp.valid = false;
        if (!ptw_r_q.empty() && ptw_r_q.front().ready_cyc <= cyc) {
            ptw_axi_r.resp.valid = true;
            ptw_axi_r.resp.id = ptw_r_q.front().id;
        }

        dc_axi_w.req.ready = true;
        dc_axi_w.req.accepted = false;
        dc_axi_w.resp.valid = false;
        if (!hold_wb_b && !dc_w_q.empty() && dc_w_q.front().ready_cyc <= cyc) {
            dc_axi_w.resp.valid = true;
            dc_axi_w.resp.id = dc_w_q.front().id;
        }

        // Handle pending accepted pulses from previous cycle's AXI request handshakes
        if (prev_dc_ar_acc_) {
            dc_axi_r.req.accepted = true;
            dc_axi_r.req.accepted_id = prev_dc_ar_id_;
            prev_dc_ar_acc_ = false;
        }
        if (prev_ptw_ar_acc_) {
            ptw_axi_r.req.accepted = true;
            ptw_axi_r.req.accepted_id = prev_ptw_ar_id_;
            prev_ptw_ar_acc_ = false;
        }
        if (prev_wb_aw_acc_) {
            dc_axi_w.req.accepted = true;
            prev_wb_aw_acc_ = false;
        }

        // 2. Comb phases (exact MemSubsystem order)
        mshr.comb_axi_to_dcache();
        wb.comb_axi_to_dcache();
        dcache.comb_stage2();
        route.comb_response();
        route.comb_request();
        dcache.comb_stage1();
        wb.comb_dcache_to_axi();
        mshr.comb_dcache_to_axi();

        // Capture PTW / ICache outputs (ptw_events is 1-cycle FF-registered after ptw_axi_r handshake)
        if (!ptw_r_q.empty() && ptw_axi_r.resp.valid && ptw_axi_r.resp.ready) {
            ptw_last_l2_word_ = ptw_r_q.front().l2_word;
        }
        if (ptw_events.valid) {
            ptw_event_seen = true;
            ptw_event_cyc = cyc;
            ptw_delivered_l2_word = ptw_events.data;
            assert(ptw_last_l2_word_ == ptw_events.data && "L2 mock word and MemRouteBlock ptw_events.data diverged!");
        }
        if (ic_resp.resp_valid && ic_resp.resp_l2_stale) {
            ic_stale_seen = true;
            ic_stale_cyc = cyc;
        }

        // 3. AXI inputs (consume handshakes)
        if (dc_axi_r.resp.valid && dc_axi_r.resp.ready) dc_r_q.pop_front();
        if (ptw_axi_r.resp.valid && ptw_axi_r.resp.ready) ptw_r_q.pop_front();
        if (dc_axi_w.resp.valid && dc_axi_w.resp.ready) {
            const uint32_t waddr = dc_w_q.front().addr;
            l2_word[waddr & ~63u] = dc_w_q.front().data_word;
            tbhook::g_stub_mem[waddr & ~63u] = static_cast<uint32_t>(dc_w_q.front().data_word & 0xffffffffu);
            tbhook::g_stub_mem[(waddr & ~63u) + 4] = static_cast<uint32_t>(dc_w_q.front().data_word >> 32);
            dc_w_q.pop_front();
            wb_done_cyc = cyc;
        }

        if (dc_axi_r.req.valid && dc_axi_r.req.ready) {
            prev_dc_ar_acc_ = true;
            prev_dc_ar_id_ = dc_axi_r.req.id;
            const uint32_t line_pa = dc_axi_r.req.addr & ~63u;
            dc_r_q.push_back(PendingRead{dc_axi_r.req.id, line_pa, l2_word[line_pa], cyc + dc_ar_lat});
            dc_ar_cnt++;
            dc_last_ar_cyc = cyc;
        }
        if (ptw_axi_r.req.valid && ptw_axi_r.req.ready) {
            prev_ptw_ar_acc_ = true;
            prev_ptw_ar_id_ = ptw_axi_r.req.id;
            const uint32_t line_pa = ptw_axi_r.req.addr & ~63u;
            ptw_r_q.push_back(PendingRead{ptw_axi_r.req.id, line_pa, l2_word[line_pa], cyc + ptw_ar_lat});
            ptw_ar_cnt++;
            ptw_last_ar_cyc = cyc;
        }
        if (dc_axi_w.req.valid && dc_axi_w.req.ready) {
            prev_wb_aw_acc_ = true;
            prev_wb_aw_id_ = dc_axi_w.req.id;
            const uint32_t line_pa = dc_axi_w.req.addr & ~63u;
            dc_w_q.push_back(PendingWrite{dc_axi_w.req.id, line_pa, l1_shadow_word[line_pa], cyc + wb_aw_lat});
        }

        // 4. Clock edge
        dcache.seq();
        mshr.seq(false);
        wb.seq();
        route.seq();
        cyc++;
    }

    void tick_idle(int n = 1) {
        DCacheReqPorts e; e.clear();
        PtwReq p{};
        ICacheMemPortReq ic{};
        for (int i = 0; i < n; ++i) tick(e, p, ic);
    }

    // Install a clean line at (pa, vcolor) via a demand load until HIT
    void load_install(uint32_t pa, uint8_t vcolor, uint32_t req_id) {
        for (int t = 0; t < 80; ++t) {
            DCacheReqPorts r; r.clear();
            r.load_ports[0].valid = true;
            r.load_ports[0].addr = pa;
            r.load_ports[0].vaddr = (uint64_t(vcolor) << 12) | (pa & 0xFFFu);
            r.load_ports[0].pa_known = true;
            r.load_ports[0].utag_bypass = true;
            r.load_ports[0].req_id = req_id;
            tick(r, PtwReq{}, ICacheMemPortReq{});
            tick_idle(2);
            if ((lsu_resp.s3_resps[0].valid && !lsu_resp.s3_resps[0].verify_fail) ||
                lsu_resp.wb_fwd[0].valid) {
                tick_idle(2);
                return;
            }
        }
        assert(false && "load_install timed out");
    }

    // Write a 64-bit dirty value into (pa, vcolor) via store port 0 until HIT
    void store_dirty(uint32_t pa, uint8_t vcolor, uint64_t val, uint32_t req_id) {
        l1_shadow_word[pa & ~63u] = val;
        uint8_t line_buf[64] = {};
        const uint32_t off = pa & 56u;
        std::memcpy(line_buf + off, &val, sizeof(val));
        const uint8_t wmask = static_cast<uint8_t>(1u << (off >> 3));
        const uint64_t bmask = 0xFFull << off;
        for (int t = 0; t < 80; ++t) {
            DCacheReqPorts r; r.clear();
            r.store_ports[0].valid = true;
            r.store_ports[0].addr = pa & ~63u;
            r.store_ports[0].vcolor = vcolor;
            r.store_ports[0].wmask = wmask;
            r.store_ports[0].req_id = req_id;
            r.store_ports[0].dbg_bmask = bmask;
            r.store_ports[0].dbg_data = line_buf;
            tick(r, PtwReq{}, ICacheMemPortReq{});
            tick_idle(1);
            if (lsu_resp.resp_ports.store_resps[0].valid &&
                lsu_resp.resp_ports.store_resps[0].replay == ReplayType::HIT) {
                for (int w = 0; w < 40 && find_way(pa, vcolor) < 0; ++w) tick_idle(1);
                tick_idle(2);
                return;
            }
        }
        assert(false && "store_dirty timed out");
    }

    // Issue 1 load miss to a colliding PA in the same set (vcolor) to trigger a normal fill eviction
    void launch_normal_fill_evictor(uint32_t pa, uint8_t vcolor, uint32_t req_id) {
        DCacheReqPorts r; r.clear();
        r.load_ports[0].valid = true;
        r.load_ports[0].addr = pa;
        r.load_ports[0].vaddr = (uint64_t(vcolor) << 12) | (pa & 0xFFFu);
        r.load_ports[0].pa_known = true;
        r.load_ports[0].utag_bypass = true;
        r.load_ports[0].req_id = req_id;
        tick(r, PtwReq{}, ICacheMemPortReq{});
    }

    int find_way(uint32_t pa, uint8_t vcolor) const {
        const uint32_t set = (uint32_t(vcolor) << 6) | ((pa >> 6) & 0x3Fu);
        const uint32_t tag = pa >> 12;
        for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
            if (dcache.arrays.valid_array[set][w] && dcache.arrays.tag_array[set][w] == tag) return w;
        }
        return -1;
    }

private:
    bool prev_dc_ar_acc_ = false;
    uint8_t prev_dc_ar_id_ = 0;
    bool prev_ptw_ar_acc_ = false;
    uint8_t prev_ptw_ar_id_ = 0;
    bool prev_wb_aw_acc_ = false;
    uint8_t prev_wb_aw_id_ = 0;
    uint64_t ptw_last_l2_word_ = 0;
};

// Setup helper: place dirty target line at color=3 (PA[13:12]=0 -> PTW/ICache scans c0->c1->c2->c3!)
// and fill the other 3 ways of color 3 so ONE normal fill into color 3 evicts target_pa!
static void setup_dirty_line_in_c3_ready_to_evict(RouteHarness &h, uint32_t target_pa, uint64_t dirty_val) {
    h.l2_word[target_pa] = 0x1111111122222222ULL; // stale L2 data
    h.store_dirty(target_pa, 3, dirty_val, 10);
    assert(h.find_way(target_pa, 3) >= 0);

    for (int k = 1; k <= 3; ++k) {
        const uint32_t filler_pa = target_pa + uint32_t(k) * 0x10000u;
        h.load_install(filler_pa, 3, 20 + k);
    }
    assert(h.find_way(target_pa, 3) >= 0 && "target_pa must still reside in color 3 before evictor fill");
}

static void run_ptw_case(const char *name, int ptw_ar_lat, int wb_aw_lat, bool expect_late_r) {
    RouteHarness h;
    h.reset();
    const uint32_t target_pa = 0x80000000u; // PA[13:12] == 0 -> PTW starts at c0=0, scans 0->1->2->3
    const uint64_t dirty_pte = 0x00000000801234cfULL;
    setup_dirty_line_in_c3_ready_to_evict(h, target_pa, dirty_pte);

    // Reset counters before race window
    h.ptw_ar_cnt = 0;
    h.ptw_last_ar_cyc = -1;
    h.wb_done_cyc = -1;
    h.ptw_ar_lat = ptw_ar_lat;
    h.wb_aw_lat = wb_aw_lat;

    // Launch evictor load to color 3 so its normal dirty eviction of target_pa fires RIGHT AFTER PTW Step 0 S1
    // (when Step 0 has already missed both L1D c0 and WB, and speculative MASTER_PTW_R AR #1 is already in flight!).
    // WB then completes & pops BEFORE Step 2/3, so NO step hits WB bypass and all 4 colors miss!
    const uint32_t evictor_pa = target_pa + 0x40000u;
    h.dc_ar_lat = 5;
    h.launch_normal_fill_evictor(evictor_pa, 3, 50);
    while (h.dc_r_q.empty()) h.tick_idle(1);
    // Start PTW while evictor's L2 R is still 3 cycles away -> PTW Step 0 misses L1D+WB & sends spec AR #1,
    // then evictor dirty-evicts target_pa from c3 to WB, and WB pops before Step 3!
    while (h.dc_r_q.front().ready_cyc - h.cyc > 3) h.tick_idle(1);

    // Launch PTW walk read for target_pa (starts P3 Step 0 at c0=0 + parallel MASTER_PTW_R AR #1!)
    bool ptw_granted = false;
    for (int t = 0; t < 120 && !h.ptw_event_seen; ++t) {
        DCacheReqPorts e; e.clear();
        PtwReq pr{};
        if (!ptw_granted) {
            pr.valid = true;
            pr.addr = target_pa;
        }
        h.tick(e, pr, ICacheMemPortReq{});
        if (h.ptw_grant.valid) ptw_granted = true;
    }

    if (h.wb_done_cyc < 0 || h.ptw_ar_cnt != 2) {
        std::fprintf(stderr, "DBG %s: cyc=%d ptw_ev=%d ptw_ev_cyc=%d ptw_ar=%d wb_done=%d last_ar=%d c3_way=%d pte=0x%llx\n",
                     name, h.cyc, h.ptw_event_seen, h.ptw_event_cyc, h.ptw_ar_cnt, h.wb_done_cyc, h.ptw_last_ar_cyc,
                     h.find_way(target_pa, 3), (unsigned long long)h.ptw_delivered_l2_word);
    }
    assert(h.ptw_event_seen && "PTW event did not complete!");
    assert(h.wb_done_cyc >= 0 && "Dirty PTE was not evicted to WB during race!");
    assert(h.find_way(target_pa, 3) < 0 && "Dirty PTE should have been evicted from L1D c3!");
    assert(h.ptw_ar_cnt == 2 && "Expected exactly 2 MASTER_PTW_R ARs (1 stale spec + 1 clean post-WB)!");
    assert(h.ptw_last_ar_cyc > h.wb_done_cyc && "Clean PTW AR #2 MUST issue strictly AFTER WB drain!");
    assert(h.ptw_delivered_l2_word == dirty_pte && "PTW received STALE L2 PTE instead of fresh dirty PTE!");
    assert(g_vipt_dc.mismatches == 0);
    std::printf("PASS %-42s ar_cnt=%d wb_done_cyc=%d last_ar_cyc=%d pte=0x%016llx late_r=%d mismatches=0\n",
                name, h.ptw_ar_cnt, h.wb_done_cyc, h.ptw_last_ar_cyc,
                (unsigned long long)h.ptw_delivered_l2_word, int(expect_late_r));
}

static void run_icache_dirty_evict_case() {
    RouteHarness h;
    h.reset();
    const uint32_t target_pa = 0x80000000u; // c3 holds dirty code line; ic_hint_color starts at 0!
    const uint64_t dirty_code = 0x0000051300100093ULL;
    setup_dirty_line_in_c3_ready_to_evict(h, target_pa, dirty_code);

    h.wb_done_cyc = -1;
    h.wb_aw_lat = 1;

    const uint32_t evictor_pa = target_pa + 0x40000u;
    h.dc_ar_lat = 5;
    h.launch_normal_fill_evictor(evictor_pa, 3, 60);
    while (h.dc_r_q.empty()) h.tick_idle(1);
    while (h.dc_r_q.front().ready_cyc - h.cyc > 3) h.tick_idle(1);

    // Pulse 1-cycle ICache probe request (starts at ic_hint_color=0, scans 0->1->2->3 while evictor evicts c3!)
    ICacheMemPortReq ic{};
    ic.req_valid = true;
    ic.req_addr = target_pa;
    DCacheReqPorts e; e.clear();
    h.tick(e, PtwReq{}, ic);

    for (int t = 0; t < 100 && !h.ic_stale_seen; ++t) {
        h.tick_idle(1);
    }

    assert(h.wb_done_cyc >= 0 && "Dirty code line was not evicted to WB!");
    assert(h.ic_stale_seen && "MemRouteBlock failed to assert icache_resp.resp_l2_stale!");
    assert(h.ic_stale_cyc > h.wb_done_cyc && "resp_l2_stale MUST fire strictly AFTER WB drain!");
    assert(h.l2_word[target_pa] == dirty_code && "L2 did not receive dirty code line before resp_l2_stale!");
    assert(g_vipt_dc.mismatches == 0);
    std::printf("PASS %-42s wb_done_cyc=%d ic_stale_cyc=%d l2_code=0x%016llx mismatches=0\n",
                "Case3_ICache_DirtyEvict_StaleSignal", h.wb_done_cyc, h.ic_stale_cyc,
                (unsigned long long)h.l2_word[target_pa]);
}

static void run_mshr_same_cycle_pure_ff_ar_case() {
    RouteHarness h;
    h.reset();
    const uint32_t target_pa = 0x80000000u;
    const uint64_t dirty_val = 0xfeedface12345678ULL;
    setup_dirty_line_in_c3_ready_to_evict(h, target_pa, dirty_val);

    h.dc_ar_cnt = 0;
    h.dc_last_ar_cyc = -1;
    h.wb_done_cyc = -1;
    h.wb_aw_lat = 4;

    // Launch evictor in c3, then time cross-color load in c0 so MSHR allocates & issues pure-FF AR
    // right as the evictor dirty-evicts target_pa from c3!
    const uint32_t evictor_pa = target_pa + 0x40000u;
    h.dc_ar_lat = 4;
    h.launch_normal_fill_evictor(evictor_pa, 3, 70);
    while (h.dc_r_q.empty()) h.tick_idle(1);
    while (h.dc_r_q.front().ready_cyc - h.cyc > 2) h.tick_idle(1);

    bool c0_hit = false;
    for (int t = 0; t < 120 && !c0_hit; ++t) {
        DCacheReqPorts r; r.clear();
        r.load_ports[0].valid = true;
        r.load_ports[0].addr = target_pa;
        r.load_ports[0].vaddr = target_pa; // color 0
        r.load_ports[0].pa_known = true;
        r.load_ports[0].utag_bypass = true;
        r.load_ports[0].req_id = 71;
        h.tick(r, PtwReq{}, ICacheMemPortReq{});
        if ((h.lsu_resp.s3_resps[0].valid && !h.lsu_resp.s3_resps[0].verify_fail) ||
            h.lsu_resp.wb_fwd[0].valid) {
            c0_hit = true;
        }
    }
    h.tick_idle(3);
    assert(c0_hit && "Cross-color load failed to complete!");
    assert(h.wb_done_cyc >= 0 && "Dirty eviction did not complete!");
    assert(h.dc_last_ar_cyc > h.wb_done_cyc && "Clean MSHR AR must issue strictly after WB drain!");
    assert(h.l2_word[target_pa] == dirty_val);
    assert(g_vipt_dc.mismatches == 0);
    std::printf("PASS %-42s dc_ar_cnt=%d wb_done_cyc=%d last_ar_cyc=%d val=0x%016llx mismatches=0\n",
                "Case4_MSHR_PureFF_AR_SameCycleDirtyEvict", h.dc_ar_cnt, h.wb_done_cyc, h.dc_last_ar_cyc,
                (unsigned long long)h.l2_word[target_pa]);
}

} // namespace

int main() {
    // Case 1: PTW stale R arrives LATE (ptw_ar_lat=18 > wb_aw_lat=1) after WB popped before P3 reached c3
    run_ptw_case("Case1_PTW_LateStaleR_AfterWBDone", /*ptw_ar_lat=*/18, /*wb_aw_lat=*/1, true);
    // Case 2: PTW stale R arrives EARLY (ptw_ar_lat=4, wb_aw_lat=1 -> stale R lands while dirty evict/WB active; clean AR strictly post-WB)
    run_ptw_case("Case2_PTW_EarlyStaleR_DuringWB", /*ptw_ar_lat=*/4, /*wb_aw_lat=*/1, false);
    // Case 3: ICache dirty code line evicted during 4-color probe -> resp_l2_stale after WB drain
    run_icache_dirty_evict_case();
    // Case 4: BLOCKER 2 pure-FF MSHR AR colliding with normal dirty eviction
    run_mshr_same_cycle_pure_ff_ar_case();
    std::printf("ALL 4 PTW/ICACHE/PURE-FF RACE TESTS PASSED!\n");
    return 0;
}
