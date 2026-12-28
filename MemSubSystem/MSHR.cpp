#include "MSHR.h"
#include "ViptDataChecker.h"
#include "types.h"
#include "DseCap.h"
#include "PfStats.h"
#include "simd_ops.h"

#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
int find_entry_idx(const darr<MSHREntry, DCACHE_MSHR_ENTRIES> &entries, uint64_t line_addr) {
    for (int i = 0; i < DCACHE_MSHR_ENTRIES; i++) {
        const MSHREntry &e = entries.d(i);
        if (e.valid && e.addr == line_addr) {
            return i;
        }
    }
    return -1;
}

void clear_store_merge(MSHREntry &entry) {
    entry.merged_store_dirty = false;
}

void merge_store_into_entry(MSHREntry &entry, const MSHRReq &req) {
    if (!req.is_store) {
        return;
    }
    entry.merged_store_dirty = true;
}
} // namespace


// ─────────────────────────────────────────────────────────────────────────────
// init
// ─────────────────────────────────────────────────────────────────────────────

void MSHR::init()
{
    q_ = {};
    d = {};
    entries_.reset();
    axi_resp_accepted_this_cycle = false;
}
void MSHR::comb_outputs_dcache()
{   
    int pipe_resv = 0;
    int pipe_st_resv = 0;
    for (int p = 0; p < LSU_LDU_COUNT + DCACHE_STORE_PORTS; p++) {
        if (d.pipe_req[p].valid) {
            pipe_resv++;
            if (d.pipe_req[p].is_store) pipe_st_resv++;
        }
    }
    out.mshr2dcache->free = dse_free(g_dse.mshr, (int)d.mshr_count + pipe_resv);
    {
        int st_used = pipe_st_resv;
        for (uint32_t j = 0; j < DCACHE_MSHR_ENTRIES; j++) {
            const MSHREntry &e = entries_.d(j);
            if (e.valid && e.merged_store_dirty) st_used++;
        }
        out.mshr2dcache->st_pool_free =
            (DCACHE_MSHR_ST_POOL_ENTRIES > st_used) ? (DCACHE_MSHR_ST_POOL_ENTRIES - st_used) : 0;
    }
    out.mshr2dcache->release_event = nofill_released;

    // Pre-gather live MSHR valid mask and 64B line indices (PA_LINE_BITS <= 32) once for SIMD find_req lookup.
    static_assert(PA_LINE_BITS <= 32, "MSHR SIMD live_lines assumes PA_LINE_BITS <= 32");
    alignas(32) uint32_t live_lines[DCACHE_MSHR_ENTRIES] = {};
    uint32_t live_vm = 0;
    if (d.mshr_count > 0) {
        for (uint32_t j = 0; j < DCACHE_MSHR_ENTRIES; j++) {
            const MSHREntry &e = entries_.d(j);
            if (e.valid) {
                live_vm |= (1u << j);
                live_lines[j] = static_cast<uint32_t>(e.addr >> 6);
            }
        }
    }

    for(int i=0;i<LSU_LDU_COUNT + DCACHE_STORE_PORTS;i++){
        bool hit = false;
        bool hit_st_dirty = false;
        const MSHRFindReq &fr = in.s1_q->find_req[i];
        if (fr.valid && (live_vm != 0 || pipe_resv > 0)) {
            const uint64_t find_addr = get_addr(fr.set_idx, fr.tag, 0);
            const uint32_t find_line = static_cast<uint32_t>(find_addr >> 6);
            if (live_vm != 0) {
                static_assert(DCACHE_MSHR_ENTRIES == 16, "MSHR SIMD assumes 16 entries");
                const uint32_t hm = live_vm & simd::eq_u32_16(live_lines, find_line);
                if (hm) {
                    const int j = __builtin_ctz(hm);
                    const MSHREntry &er = entries_.d(j);
                    hit = true;
                    hit_st_dirty = static_cast<bool>(er.merged_store_dirty);
                    if (er.is_prefetch && !fr.is_prefetch) {
                        MSHREntry &e = entries_.w(j);
                        if (e.no_fill) {
                            e.vcolor = static_cast<uint8_t>(fr.vcolor);
                            e.probe_done = false;
                        }
                        if (!e.utag_valid && fr.utag_valid) {
                            e.utag = fr.utag;
                            e.utag_valid = true;
                        }
                        e.is_prefetch = false;
                        e.no_fill = false;
                        g_pf_stats.late++;
                    } else if (!er.utag_valid && !fr.is_prefetch && fr.utag_valid) {
                        MSHREntry &e = entries_.w(j);
                        e.utag = fr.utag;
                        e.utag_valid = true;
                    }
                }
            }
            if (!hit && pipe_resv > 0) {
                for (int p = 0; p < LSU_LDU_COUNT + DCACHE_STORE_PORTS; p++) {
                    if (!d.pipe_req[p].valid) continue;
                    const AddrFields pf = decode(d.pipe_req[p].addr);
                    if (get_addr(pf.set_idx, pf.tag, 0) == find_addr) {
                        hit = true;
                        hit_st_dirty = static_cast<bool>(d.pipe_req[p].is_store);
                        if (d.pipe_req[p].is_prefetch && !fr.is_prefetch) {
                            if (d.pipe_req[p].no_fill) {
                                d.pipe_req[p].vcolor = static_cast<uint8_t>(fr.vcolor);
                            }
                            if (!d.pipe_req[p].utag_valid && fr.utag_valid) {
                                d.pipe_req[p].utag = fr.utag;
                                d.pipe_req[p].utag_valid = true;
                            }
                            d.pipe_req[p].is_prefetch = false;
                            d.pipe_req[p].no_fill = false;
                            g_pf_stats.late++;
                        } else if (!d.pipe_req[p].utag_valid && !fr.is_prefetch && fr.utag_valid) {
                            d.pipe_req[p].utag = fr.utag;
                            d.pipe_req[p].utag_valid = true;
                        }
                        break;
                    }
                }
            }
        }
        out.mshr2dcache->find_resp[i].valid = hit;
        out.mshr2dcache->find_resp[i].hit = hit;
        out.mshr2dcache->find_resp[i].st_dirty = hit_st_dirty;
    }
    // Cycle-2 pure-FF P3 ICache/PTW coherent probe MSHR presence check (lookup-only, never promotes)
    {
        bool p3_hit = false;
        const MSHRFindReq &p3 = in.s1_q->p3_find_req;
        if (p3.valid && (live_vm != 0 || pipe_resv > 0)) {
            const uint64_t find_addr = get_addr(p3.set_idx, p3.tag, 0);
            const uint32_t find_line = static_cast<uint32_t>(find_addr >> 6);
            if (live_vm != 0 && (live_vm & simd::eq_u32_16(live_lines, find_line))) {
                p3_hit = true;
            }
            if (!p3_hit && pipe_resv > 0) {
                for (int p = 0; p < LSU_LDU_COUNT + DCACHE_STORE_PORTS; p++) {
                    if (!d.pipe_req[p].valid) continue;
                    const AddrFields pf = decode(d.pipe_req[p].addr);
                    if (get_addr(pf.set_idx, pf.tag, 0) == find_addr) { p3_hit = true; break; }
                }
            }
        }
        out.mshr2dcache->p3_find_resp.valid = p3_hit;
        out.mshr2dcache->p3_find_resp.hit = p3_hit;
    }

    bool pipe_match_hold = false;
    if (q().axi_resp_hold_valid && pipe_resv > 0) {
        const MSHREntry &eh = entries_.d(q().axi_resp_hold_id);
        for (int p = 0; p < LSU_LDU_COUNT + DCACHE_STORE_PORTS; p++) {
            if (!d.pipe_req[p].valid) continue;
            const AddrFields pf = decode(d.pipe_req[p].addr);
            if (get_addr(pf.set_idx, pf.tag, 0) == eh.addr) { pipe_match_hold = true; break; }
        }
    }
    // Expose MSHR lines, vcolors, and entries needing 3-Color Tag Probe
    out.mshr2dcache->probe_req = {};
    out.mshr2dcache->mshr_valid_mask = live_vm;
    out.mshr2dcache->mshr_probe_need_mask = 0;
    bool found_probe = false;
    for (uint32_t m = live_vm; m; m &= m - 1) {
        const uint32_t j = static_cast<uint32_t>(__builtin_ctz(m));
        const MSHREntry &e = entries_.d(j);
        out.mshr2dcache->mshr_line_addr[j] = e.addr;
        out.mshr2dcache->mshr_vcolor[j] = e.vcolor;
        if (!e.probe_done && !e.syn_wait_wb && !e.no_fill) {
            out.mshr2dcache->mshr_probe_need_mask |= (1u << j);
            if (!found_probe) {
                found_probe = true;
                out.mshr2dcache->probe_req.valid = true;
                out.mshr2dcache->probe_req.id = static_cast<uint8_t>(j);
                out.mshr2dcache->probe_req.addr = e.addr;
                out.mshr2dcache->probe_req.vcolor = e.vcolor;
            }
        }
    }
    const bool hold_probe_ok =
        q().axi_resp_hold_valid &&
        entries_.d(q().axi_resp_hold_id).probe_done &&
        !entries_.d(q().axi_resp_hold_id).syn_wait_wb &&
        !entries_.d(q().axi_resp_hold_id).discard_spec;
    if (q().axi_resp_hold_valid && !pipe_match_hold && hold_probe_ok) {
        out.mshr2dcache->fill_req.valid = true;
        const MSHREntry &e = entries_.d(q().axi_resp_hold_id);
        out.mshr2dcache->fill_req.id = q().axi_resp_hold_id;
        out.mshr2dcache->fill_req.addr = e.addr;
        out.mshr2dcache->fill_req.dirty = e.merged_store_dirty;
        out.mshr2dcache->fill_req.lsu_origin = e.lsu_origin;
        out.mshr2dcache->fill_req.is_prefetch = e.is_prefetch;
        out.mshr2dcache->fill_req.vcolor = e.vcolor;
        out.mshr2dcache->fill_req.utag = e.utag;
        out.mshr2dcache->fill_req.utag_valid = e.utag_valid;
    } else {
        out.mshr2dcache->fill_req.valid = false;
        out.mshr2dcache->fill_req.id = 0;
        out.mshr2dcache->fill_req.dirty = false;
        out.mshr2dcache->fill_req.lsu_origin = false;
        out.mshr2dcache->fill_req.is_prefetch = false;
        out.mshr2dcache->fill_req.way_idx = 0;
        out.mshr2dcache->fill_req.addr = 0;
        out.mshr2dcache->fill_req.vcolor = 0;
        out.mshr2dcache->fill_req.utag = 0;
        out.mshr2dcache->fill_req.utag_valid = false;
    }
}
void MSHR::comb_outputs_axi()
{  
    clear_master_fields(*out.axi);

    // demand misses go out before prefetches (two fixed-priority passes over the entries)
    if (d.mshr_count > 0) {
        for (int pass = 0; pass < 2 && !out.axi->req.valid; pass++) {
            for(uint32_t i=0; i<DCACHE_MSHR_ENTRIES; i++){
                const MSHREntry &ce = entries_.d(i);
                // Pure-FF AXI AR gating (ZERO combinational path from RealDcache::stage2 dirty_evict / probe_syn_dirty!).
                // If an AR issues on the exact same cycle a dirty eviction hits this line, comb_inputs_dcache() latches
                // syn_wait_wb + dirty_evict_seen and comb_inputs_axi() marks the accepted AR discard_spec=true next cycle.
                if (ce.valid && !ce.issued && !ce.syn_wait_wb && !ce.discard_spec && !ce.dirty_evict_seen &&
                    ce.is_prefetch == (pass == 1))
                {
                    out.axi->req.valid = true;
                    out.axi->req.addr = ce.addr;
                    out.axi->req.total_size = DCACHE_LINE_SIZE - 1;
                    out.axi->req.id = i;
                    out.axi->req.pc_hash = ce.pc_hash;
                    break;
                }
            }
        }
    }
    out.axi->resp.ready =
        in.axi->resp.valid ? axi_resp_accepted_this_cycle
                              : !d.axi_resp_hold_valid;
}

void MSHR::comb_inputs_dcache()
{
    MSHRReq req_src[LSU_LDU_COUNT + DCACHE_STORE_PORTS];
    for (int i = 0; i < LSU_LDU_COUNT + DCACHE_STORE_PORTS; i++) {
        req_src[i] = d.pipe_req[i];
        d.pipe_req[i] = in.dcache2mshr->mshr_req[i];
    }

    // Allocate/merge S3 pipe_req against pre-release valid_a (matches dcache_mshr.sv u_alloc(.ent_valid(valid_a)))
    for(int i=0;i<LSU_LDU_COUNT + DCACHE_STORE_PORTS;i++){
        if(req_src[i].valid){
            const AddrFields f = decode(req_src[i].addr);
            const uint64_t line_addr = get_addr(f.set_idx, f.tag, 0);

            int entry_idx = find_entry_idx(entries_, line_addr);
            bool is_new_alloc = false;

            if (entry_idx < 0 && (int)d.mshr_count < g_dse.mshr) {
                for(int j=0;j<DCACHE_MSHR_ENTRIES;j++){
                    if(!entries_.d(j).valid){
                        entry_idx = j;
                        is_new_alloc = true;
                        MSHREntry &ne = entries_.w(j);
                        ne.valid = true;
                        ne.issued = false;
                        ne.addr = line_addr;
                        clear_store_merge(ne);
                        ne.lsu_origin = req_src[i].lsu_origin;
                        ne.is_prefetch = req_src[i].is_prefetch;
                        ne.no_fill = req_src[i].no_fill;
                        ne.pc_hash = req_src[i].pc_hash;
                        ne.vcolor = req_src[i].vcolor;
                        ne.utag = req_src[i].utag;
                        ne.utag_valid = req_src[i].utag_valid;
                        ne.dirty_evict_seen = req_src[i].dirty_evict_seen;
                        ne.syn_wait_wb = req_src[i].dirty_evict_seen;
                        ne.probe_done = req_src[i].no_fill && !req_src[i].dirty_evict_seen;
                        ne.discard_spec = false;
                        if (req_src[i].is_prefetch) g_pf_stats.issued++;
                        d.mshr_count = d.mshr_count + 1;
                        break;
                    }
                }
            }

            if (entry_idx >= 0) {
                if (entries_.d(entry_idx).is_prefetch && !req_src[i].is_prefetch) {
                    MSHREntry &me = entries_.w(entry_idx);
                    if (me.no_fill) {
                        me.vcolor = req_src[i].vcolor;
                        me.probe_done = false;
                    }
                    if (!me.utag_valid && req_src[i].utag_valid) {
                        me.utag = req_src[i].utag;
                        me.utag_valid = true;
                    }
                    me.is_prefetch = false;  // a demand request caught up with the prefetch
                    me.no_fill = false;      // ... and now it fills the L1D like a demand miss
                    g_pf_stats.late++;
                } else if (!entries_.d(entry_idx).utag_valid && req_src[i].utag_valid) {
                    MSHREntry &me = entries_.w(entry_idx);
                    me.utag = req_src[i].utag;
                    me.utag_valid = true;
                }
                if (req_src[i].is_store) {
                    merge_store_into_entry(entries_.w(entry_idx), req_src[i]);
                }
                g_vipt_dc.on_mshr_pipe_consume(i, entry_idx, is_new_alloc);
            }
        }
    }
    g_vipt_dc.on_mshr_pipe_advance();

    if(in.dcache2mshr->fill_resp.done){
        const uint8_t hold_id =
            static_cast<uint8_t>(in.dcache2mshr->fill_resp.id);
        const bool valid_id = hold_id < DCACHE_MSHR_ENTRIES;
        const bool matches_hold =
            valid_id && q().axi_resp_hold_valid &&
            q().axi_resp_hold_id == hold_id;
        const bool matches_entry =
            valid_id && entries_.d(hold_id).valid &&
            entries_.d(hold_id).issued;
        if (matches_hold && matches_entry) {
            MSHREntry &he = entries_.w(hold_id);
            const bool entry_was_valid = he.valid;
            he.valid = false;
            he.issued = false;
            clear_store_merge(he);
            he.lsu_origin = false;
            he.is_prefetch = false;
            he.no_fill = false;
            he.vcolor = 0;
            he.utag = 0;
            he.utag_valid = false;
            he.probe_done = false;
            he.syn_wait_wb = false;
            he.discard_spec = false;
            he.dirty_evict_seen = false;
            if (entry_was_valid && d.mshr_count > 0) {
                d.mshr_count = d.mshr_count - 1;
            }
            if (d.axi_resp_hold_valid && d.axi_resp_hold_id == hold_id) {
                d.axi_resp_hold_valid = false;
                d.axi_resp_hold_id = 0;
            }
        }
    }

    // 1. Release previously waiting syn_wait_wb entries once WB has finished draining the dirty line
    //    AND any speculative R beat has been discarded (and no fresh dirty eviction hits it this cycle).
    const auto &pr = in.dcache2mshr->fill_resp;
    if (d.mshr_count > 0) {
        for (uint32_t j = 0; j < DCACHE_MSHR_ENTRIES; j++) {
            const MSHREntry &er = entries_.d(j);
            if (!er.valid || !er.syn_wait_wb || er.discard_spec || er.issued) continue;
            const bool evict_hit_now = pr.dirty_evict_valid && cache_line_match(pr.dirty_evict_addr, er.addr);
            const bool syn_hit_now = pr.probe_valid && pr.probe_syn_dirty && pr.probe_id == j;
            if (!evict_hit_now && !syn_hit_now && (((pr.wb_has_mask >> j) & 1u) == 0u)) {
                MSHREntry &e = entries_.w(j);
                e.syn_wait_wb = false;
                e.dirty_evict_seen = false;
                e.probe_done = true;
            }
        }
    }
    // 2. Snoop ANY dirty eviction (normal fill victim OR dirty synonym) against all in-flight MSHRs & pipe_req.
    //    Closes the speculative-AR vs normal-dirty-eviction race even if WB completes before 3-Color Probe runs!
    if (pr.dirty_evict_valid) {
        if (d.mshr_count > 0) {
            for (uint32_t j = 0; j < DCACHE_MSHR_ENTRIES; j++) {
                const MSHREntry &er = entries_.d(j);
                if (!er.valid || !cache_line_match(er.addr, pr.dirty_evict_addr)) continue;
                MSHREntry &e = entries_.w(j);
                e.dirty_evict_seen = true;
                e.syn_wait_wb = true;
                e.probe_done = false;
                if (d.axi_resp_hold_valid && d.axi_resp_hold_id == j) {
                    d.axi_resp_hold_valid = false;
                    d.axi_resp_hold_id = 0;
                    e.issued = false;
                    e.discard_spec = false;
                } else if (e.issued) {
                    e.discard_spec = true;
                }
            }
        }
        for (int p = 0; p < LSU_LDU_COUNT + DCACHE_STORE_PORTS; p++) {
            if (d.pipe_req[p].valid && cache_line_match(d.pipe_req[p].addr, pr.dirty_evict_addr)) {
                d.pipe_req[p].dirty_evict_seen = true;
            }
        }
    }
    // 3. Apply 3-Color Tag Probe feedback from RealDcache::stage2
    if (pr.probe_valid && pr.probe_id < DCACHE_MSHR_ENTRIES && entries_.d(pr.probe_id).valid) {
        if (pr.probe_syn_dirty) {
            MSHREntry &pe = entries_.w(pr.probe_id);
            pe.syn_wait_wb = true;
            pe.probe_done = false;
            // If stale speculative L2 response already landed in hold slot, drop it and allow clean re-issue after WB drains
            if (d.axi_resp_hold_valid && d.axi_resp_hold_id == pr.probe_id) {
                d.axi_resp_hold_valid = false;
                d.axi_resp_hold_id = 0;
                pe.issued = false;
                pe.discard_spec = false;
            } else if (pe.issued) {
                // Speculative AR already sent to L2: discard its R beat upon arrival before re-issuing
                pe.discard_spec = true;
            }
        } else if (pr.probe_done) {
            const MSHREntry &per = entries_.d(pr.probe_id);
            // Do not allow probe_done to bypass an active dirty_evict_seen / syn_wait_wb / discard_spec!
            if (!per.syn_wait_wb && !per.dirty_evict_seen && !per.discard_spec) {
                entries_.w(pr.probe_id).probe_done = true;
            }
        }
    }

}
void MSHR::comb_inputs_axi()
{
    axi_resp_accepted_this_cycle = false;
    nofill_released = false;
    const bool req_accepted = in.axi->req.accepted;
    const uint8_t accepted_id = in.axi->req.accepted_id;

    // The AXI/LLC fabric can accept a DCache read and produce the response
    // before the next CPU cycle observes the issued bit. Make the accepted
    // state visible to response handling in this same comb pass.
    if (req_accepted) {
        if (accepted_id < DCACHE_MSHR_ENTRIES) {
            const MSHREntry &ner = entries_.d(accepted_id);
            if (ner.valid && !ner.issued) {
                MSHREntry &ne = entries_.w(accepted_id);
                ne.issued = true;
                // If pure-FF comb_outputs_axi() launched this AR on the same cycle a dirty eviction / dirty synonym
                // latched syn_wait_wb or dirty_evict_seen, arm discard_spec immediately so its stale R is discarded.
                if (ne.syn_wait_wb || ne.dirty_evict_seen) {
                    ne.discard_spec = true;
                }
            }
        }
        else
        {
            Assert(false && "Invalid MSHR accepted request ID");
        }
    }

    // ── Accept R channel response ─────────────────────────────────────────────
    // L2 hit latency >= 4 cycles, so an R-beat never returns on the exact cycle AR is accepted.
    // Match against pure-FF q() state (decouples ax_req_accepted -> resp_match -> free/ax_resp_ready).
    if (in.axi->resp.valid) {
        const uint8_t resp_id = in.axi->resp.id;
        Assert(!(req_accepted && resp_id == accepted_id &&
                 resp_id < DCACHE_MSHR_ENTRIES &&
                 entries_.q(resp_id).valid &&
                 !entries_.q(resp_id).issued) &&
               "MSHR: same-cycle AR accept and R response for identical ID is architecturally impossible");
        const bool resp_matches_entry =
            (resp_id < DCACHE_MSHR_ENTRIES) &&
            entries_.q(resp_id).valid &&
            entries_.q(resp_id).issued;
        if (resp_matches_entry && entries_.q(resp_id).discard_spec) {
            // Discard stale speculative L2 read response immediately even if axi_resp_hold is occupied (no R-channel HoL block)
            MSHREntry &fe = entries_.w(resp_id);
            fe.issued = false;
            fe.discard_spec = false;
            axi_resp_accepted_this_cycle = true;
        } else if (!d.axi_resp_hold_valid) {
            if (resp_matches_entry && entries_.d(resp_id).no_fill) {
                // LLC-only prefetch: the response is consumed and dropped, the entry is released without an L1D fill
                MSHREntry &fe = entries_.w(resp_id);
                fe.valid = false; fe.issued = false; clear_store_merge(fe);
                fe.lsu_origin = false; fe.is_prefetch = false; fe.no_fill = false;
                fe.vcolor = 0; fe.probe_done = false; fe.syn_wait_wb = false; fe.discard_spec = false; fe.dirty_evict_seen = false;
                if (d.mshr_count > 0) d.mshr_count = d.mshr_count - 1;
                axi_resp_accepted_this_cycle = true;
                nofill_released = true;
            } else if (resp_matches_entry) {
                d.axi_resp_hold_valid = true;
                d.axi_resp_hold_id = resp_id;
                axi_resp_accepted_this_cycle = true;
                g_vipt_dc.on_mshr_axi_r_accept(static_cast<int>(resp_id), entries_.d(resp_id).addr);
            }
        }
    }

}
void MSHR::seq(bool sample_perf)
{
    entries_.seq();
    q_ = d;
}

void MSHR::comb_axi_to_dcache() {
    comb_inputs_axi();
    comb_outputs_dcache();
}

void MSHR::comb_dcache_to_axi() {
    comb_outputs_axi();
    comb_inputs_dcache();
}
