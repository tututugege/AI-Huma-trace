#include <cstdlib>
#include "RealDcache.h"
#include "PmpHw.h"
#include "types.h"
#include <cassert>
#include <cstring>
#include <MemUtils.h>
#include "ViptDataChecker.h"

namespace {
struct ViptDcacheStats {
    uint64_t probes_started = 0;
    uint64_t probe_sram_reads = 0;
    uint64_t probe_empty_skips = 0;
    uint64_t probe_done_nosyn = 0;
    uint64_t probe_wb_race = 0;
    uint64_t syn_hits_total = 0;
    uint64_t syn_clean_inval = 0;
    uint64_t syn_dirty_evict = 0;
    uint64_t syn_swb_merged = 0;
    uint64_t syn_gone_before_evict = 0;
    uint64_t syn_wb_full_stalls = 0;
    uint64_t tlb_cancel_loads = 0;
    uint64_t fills_checked = 0;
    ~ViptDcacheStats() {
        if (!std::getenv("VIPT_STATS")) return;
        std::fprintf(stderr,
                     "[VIPT-DCACHE] probes=%llu sram_rds=%llu empty_skips=%llu nosyn=%llu wb_race=%llu | "
                     "syn_hits=%llu (clean=%llu dirty=%llu swb_merged=%llu gone=%llu wb_full_stalls=%llu) | "
                     "tlb_cancel_ld=%llu fills_inv_ok=%llu\n",
                     (unsigned long long)probes_started, (unsigned long long)probe_sram_reads,
                     (unsigned long long)probe_empty_skips, (unsigned long long)probe_done_nosyn,
                     (unsigned long long)probe_wb_race, (unsigned long long)syn_hits_total,
                     (unsigned long long)syn_clean_inval, (unsigned long long)syn_dirty_evict,
                     (unsigned long long)syn_swb_merged, (unsigned long long)syn_gone_before_evict,
                     (unsigned long long)syn_wb_full_stalls, (unsigned long long)tlb_cancel_loads,
                     (unsigned long long)fills_checked);
    }
};
ViptDcacheStats g_vipt_stats;
} // namespace

namespace {
static bool dcache_req_id_is_lsu(uint32_t req_id) {
    return (req_id & (1u << 31)) == 0;
}
} // namespace

namespace {

static bool l1d_perf_is_lsu_req(uint32_t req_id) {
    return dcache_req_id_is_lsu(req_id);
}
} // namespace

void RealDcache::init() {
    arrays.init();
    resp_raw_ = {};
    for (auto &meta : resp_meta_cur_) meta = {};
    for (auto &meta : resp_meta_nxt_) meta = {};
    for (auto &r : line_read_req_) r = {};
    for (auto &r : line_read_resp_) r = {};
    for (auto &entry : lru_updates_) entry = {};
    for (auto &entry : pending_writes_) entry = {};
    fill_write_ = {};
    fill_in_ = {};
    fill_out_ = {};
    fill_store_dirty_ = false;
    s1_q_ = {};
    q_.s1s2 = {};
    d.s1s2 = {};
    for (int i = 0; i < LSU_LDU_COUNT; ++i) {
        q_.s2s3[i] = {};
        d.s2s3[i] = {};
        s2s3_d_[i] = {};
        s1_new_retry_unres_[i] = false;
        br_new_retry_unres_[i] = false;
    }
    q_.prev_fill_v = d.prev_fill_v = false;
    q_.prev_fill_line = d.prev_fill_line = 0;
    p3_find_req_d_ = {};
    p3_bypass_req_d_ = {};
    q_.bank_retry = {};
    d.bank_retry = {};
    swb_.reset();
    swb_valid_mask_ = 0;
    g_vipt_dc.init_once();
    q_.probe = {};
    d.probe = {};
    q_.utag_rep = {};
    d.utag_rep = {};
    utag_rep_new_ = {};
    utag_rep_fire_ = false;
    for (int i = 0; i < LSU_LDU_COUNT; ++i) {
        q_.wb_fwd[i] = {};
        d.wb_fwd[i] = {};
        wb_fwd_d_[i] = {};
    }
    utag_stats_ = {};
    dc_ld_hit_d_ = dc_ld_miss_d_ = 0;
    pmu_dc_ld_hit_q_ = pmu_dc_ld_miss_q_ = 0;
    syn_after_s2_ = {};
    p2_clear_inflight_w_ = 0;
    for (int p = 0; p < kProbePorts; ++p) {
        probe_sram_rd_nxt_[p] = false;
        probe_sram_set_nxt_[p] = 0;
        probe_sram_color_nxt_[p] = 0;
        probe_sram_rd_q_[p] = false;
        probe_sram_set_q_[p] = 0;
        probe_sram_color_q_[p] = 0;
        probe_snap_[p] = {};
    }
    syn_inval_ = {};
    probe_evict_swb_valid_ = false;
    probe_evict_swb_set_ = 0;
    probe_evict_swb_way_ = 0;
    fill_victim_ = 0;
    fill_way_tgt_ = 0;
    bank_retry_issue_wires = {};
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        bank_retry_load_blocked[i] = false;
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
        bank_retry_store_blocked[i] = false;
    }
    for (auto &entry : fill_req_merge_wires) {
        entry = {};
    }
}

void RealDcache::print_utag_stats() const {
    const auto &s = utag_stats_;
    const uint64_t misp = s.utag_wrong_way + s.utag_miss_pa_hit;
    const uint64_t pred_hits = s.utag_ok + misp;
    const double acc = pred_hits ? (100.0 * double(s.utag_ok) / double(pred_hits)) : 0.0;
    const double misp_pct = pred_hits ? (100.0 * double(misp) / double(pred_hits)) : 0.0;
    const double wb_pct = s.ld_probed ? (100.0 * double(s.ld_wb_fwd) / double(s.ld_probed)) : 0.0;
    const uint64_t s3_late = s.s3_late_fail_wrong + s.s3_late_fail_miss + s.s3_late_fail_dtlb + s.s3_late_fail_wbfwd;
    std::printf("[L1D-UTAG] bits=%d probed=%llu pa_hit=%llu pa_miss=%llu wb_fwd=%llu (%.4f%%) fr_fwd=%llu | "
                "ok=%llu (%.4f%%) misp=%llu (%.4f%%: wrong=%llu miss_hit=%llu) byp_hit=%llu | "
                "s3_late=%llu (wrong=%llu miss=%llu dtlb=%llu wb=%llu) | rep_wr=%llu rep_stale=%llu\n",
                DCACHE_UTAG_BITS,
                (unsigned long long)s.ld_probed, (unsigned long long)s.ld_pa_hit,
                (unsigned long long)s.ld_pa_miss, (unsigned long long)s.ld_wb_fwd, wb_pct,
                (unsigned long long)s.ld_fr_fwd,
                (unsigned long long)s.utag_ok, acc, (unsigned long long)misp, misp_pct,
                (unsigned long long)s.utag_wrong_way, (unsigned long long)s.utag_miss_pa_hit,
                (unsigned long long)s.utag_bypass_hit,
                (unsigned long long)s3_late, (unsigned long long)s.s3_late_fail_wrong,
                (unsigned long long)s.s3_late_fail_miss, (unsigned long long)s.s3_late_fail_dtlb,
                (unsigned long long)s.s3_late_fail_wbfwd,
                (unsigned long long)s.rep_writes, (unsigned long long)s.rep_stale_drop);
}

void RealDcache::stage1() {
    const Regs &q = q_;
    d.bank_retry = q.bank_retry;
    if (g_vipt_dc.enabled) std::memcpy(retry_store_dbg_nxt_, retry_store_dbg_cur_, sizeof(retry_store_dbg_nxt_));

    auto line_id = [](uint64_t addr) -> uint32_t {
        return static_cast<uint32_t>(addr >> DCACHE_OFFSET_BITS);
    };
    auto bank_index = [](const AddrFields &f) -> uint32_t {
        return static_cast<uint32_t>(f.bank);
    };

    AddrFields fill_f = decode_vipt(in.mshr2dcache->fill_req.addr, in.mshr2dcache->fill_req.vcolor);
    const uint32_t fill_line_id = line_id(in.mshr2dcache->fill_req.addr);
    
    bool same_fill_already_in_s2 =
    q.s1s2.fill_write.valid &&
    in.mshr2dcache->fill_req.valid &&
    q.s1s2.fill_write.set_idx == fill_f.set_idx &&
    q.s1s2.fill_write.tag == fill_f.tag;

    const bool word_bank = dcache_runtime_word_bank();
    const int swb_cap = dcache_runtime_swb_entries();
    const bool hw_swb = word_bank && dcache_runtime_1rw() && (swb_cap > 0);

    // 3-Stage Pipelined 3-Color Tag Probe (P0 -> P1 -> P2) + Pure-FF Synonym Evict FSM (SYN_EVICT_S1/S2):
    // 100% pure-FF driven in Stage 1 — ZERO combinational dependency on Stage 2 Tag SRAM outputs!
    d.probe = q.probe;
    for (int p = 0; p < kProbePorts; ++p) {
        probe_sram_rd_nxt_[p] = false;
        probe_sram_set_nxt_[p] = 0;
        probe_sram_color_nxt_[p] = 0;
    }

    // Pure-FF bank-blocking signals (driven strictly from registered q.probe.syn & q.s1s2.fill_write!)
    const bool syn_evict_hold = (q.probe.syn.state == SynState::SYN_EVICT_S2);
    const bool syn_evict_launch =
        (q.probe.syn.state == SynState::SYN_EVICT_S1) &&
        !q.s1s2.fill_write.valid;
    const bool syn_blocks_banks = syn_evict_launch || syn_evict_hold;

    const bool hold_fill_in_s2 =
        same_fill_already_in_s2 && !fill_write_.valid;
    const bool fillout_needs_snapshot =
        !syn_blocks_banks &&
        in.mshr2dcache->fill_req.valid &&
        !(same_fill_already_in_s2 && fill_write_.valid) &&
        !(hw_swb && fill_write_.valid);
    const bool fill_blocks_banks =
        syn_blocks_banks ||
        (hw_swb ? (in.mshr2dcache->fill_req.valid || q.s1s2.fill_write.valid)
                : fillout_needs_snapshot);

    // Scheme A: 1-entry pure-FF 1RW u_utag_sram repair arbitration (zero extra ports; mutually exclusive with fill/syn/loads)
    const bool utag_rep_stale =
        q.utag_rep.valid &&
        ((fill_write_.valid && fill_write_.set_idx == q.utag_rep.set_idx) ||
         (syn_inval_.valid && syn_inval_.set_idx == q.utag_rep.set_idx));
    utag_rep_fire_ = q.utag_rep.valid && !utag_rep_stale && !fill_blocks_banks;
    if (utag_rep_stale) utag_stats_.rep_stale_drop++;
    const bool utag_rep_new_conflict =
        utag_rep_new_.valid &&
        ((fill_write_.valid && fill_write_.set_idx == utag_rep_new_.set_idx) ||
         (syn_inval_.valid && syn_inval_.set_idx == utag_rep_new_.set_idx) ||
         (utag_rep_fire_ && q.utag_rep.set_idx == utag_rep_new_.set_idx));
    if (q.utag_rep.valid && !utag_rep_fire_ && !utag_rep_stale) {
        d.utag_rep = q.utag_rep;
    } else if (utag_rep_new_.valid && !utag_rep_new_conflict) {
        d.utag_rep = utag_rep_new_;
    } else {
        d.utag_rep = {};
    }

    bool bank_valid[DCACHE_BANK_NUM] = {};
    uint32_t bank_line_id[DCACHE_BANK_NUM] = {};
    bool bank_from_fillout[DCACHE_BANK_NUM] = {};
    bool s1_rd_bank_busy[8] = {};
    bool fillout_granted = false;
    uint64_t same_line_merge_count = 0;
    uint64_t fillout_bank_conflict_count = 0;

    auto pw_bank_of = [&](const PendingWrite &pw) -> uint32_t {
        if (word_bank) return 0u;
        return static_cast<uint32_t>(pw.set_idx) & dcache_runtime_bank_mask();
    };

    if (fill_blocks_banks) {
        if (word_bank) {
            for (uint32_t b = 0; b < 8u; ++b) {
                bank_valid[b] = true;
                bank_line_id[b] = fill_line_id;
                bank_from_fillout[b] = true;
                s1_rd_bank_busy[b] = true;
            }
        } else {
            const uint32_t bank = bank_index(fill_f);
            bank_valid[bank] = true;
            bank_line_id[bank] = fill_line_id;
            bank_from_fillout[bank] = true;
        }
        fillout_granted = fillout_needs_snapshot;
    }

    bool swb_pick_any[8] = {};
    int  swb_pick_idx[8] = {};
    bool st_swb_full = false;
    if (hw_swb) {
        const uint32_t swb_vm = swb_valid_mask_;
        if (swb_vm != 0u) {
            const int used_q = __builtin_popcount(swb_vm);
            int s2_st_cnt = 0;
            for (int i = 0; i < DCACHE_STORE_PORTS; ++i) {
                if (q.s1s2.stores[i].valid && !q.s1s2.stores[i].replayed) ++s2_st_cnt;
            }
            for (int b = 0; b < 8; ++b) {
                for (uint32_t m = swb_vm; m; m &= m - 1) {
                    const int k = __builtin_ctz(m);
                    if ((swb_.q(k).bank_mask >> b) & 1u) {
                        swb_pick_any[b] = true;
                        swb_pick_idx[b] = k;
                        break;
                    }
                }
            }
            const bool preempt_active = !fill_blocks_banks && (used_q + s2_st_cnt > swb_cap - DCACHE_STORE_PORTS);
            if (preempt_active) {
                for (int b = 0; b < 8; ++b) {
                    if (swb_pick_any[b]) {
                        bank_valid[b] = true;
                        bank_line_id[b] = 0xffffffffu;
                    }
                }
            }
            int used_after_preempt = 0;
            for (uint32_t m = swb_vm; m; m &= m - 1) {
                const int k = __builtin_ctz(m);
                uint8_t rem = swb_.q(k).bank_mask;
                if (preempt_active) {
                    for (int b = 0; b < 8; ++b) {
                        if (swb_pick_any[b] && swb_pick_idx[b] == k) rem &= static_cast<uint8_t>(~(1u << b));
                    }
                }
                if (rem != 0) ++used_after_preempt;
            }
            st_swb_full = (used_after_preempt + s2_st_cnt > swb_cap - DCACHE_STORE_PORTS);
        } else {
            int s2_st_cnt = 0;
            for (int i = 0; i < DCACHE_STORE_PORTS; ++i) {
                if (q.s1s2.stores[i].valid && !q.s1s2.stores[i].replayed) ++s2_st_cnt;
            }
            st_swb_full = (s2_st_cnt > swb_cap - DCACHE_STORE_PORTS);
        }
    } else if (dcache_runtime_1rw()) {
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            if (pending_writes_[i].valid) {
                const uint32_t pw_bank = pw_bank_of(pending_writes_[i]);
                bank_valid[pw_bank] = true;
                bank_line_id[pw_bank] = 0xffffffffu;
            }
        }
    }

    auto try_grant_bank = [&](const AddrFields &f, uint32_t req_line_id) -> bool {
        const uint32_t bank = bank_index(f);
        if (!bank_valid[bank]) {
            bank_valid[bank] = true;
            bank_line_id[bank] = req_line_id;
            bank_from_fillout[bank] = false;
            if (word_bank) s1_rd_bank_busy[bank] = true;
            return true;
        }
        if (bank_line_id[bank] == req_line_id) {
            same_line_merge_count++;
            // return true;
        }
        if (bank_from_fillout[bank]) {
            fillout_bank_conflict_count++;
        }
        return false;
    };

    if (hold_fill_in_s2) {
        d.s1s2.fill_write = q.s1s2.fill_write;
    } else {
        d.s1s2.fill_write = {};
        if (fillout_granted && !same_fill_already_in_s2) {
            d.s1s2.fill_write.valid = true;
            d.s1s2.fill_write.id = in.mshr2dcache->fill_req.id;
            d.s1s2.fill_write.dirty = in.mshr2dcache->fill_req.dirty || fill_store_dirty_;
            d.s1s2.fill_write.lsu_origin = in.mshr2dcache->fill_req.lsu_origin;
            d.s1s2.fill_write.is_prefetch = in.mshr2dcache->fill_req.is_prefetch;
            d.s1s2.fill_write.set_idx = fill_f.set_idx;
            d.s1s2.fill_write.tag = fill_f.tag;
            d.s1s2.fill_write.utag = in.mshr2dcache->fill_req.utag;
            d.s1s2.fill_write.utag_valid = in.mshr2dcache->fill_req.utag_valid;
        }
    }

    if (d.s1s2.fill_write.valid) {
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            if (!fill_req_merge_wires[i].valid) continue;
            d.s1s2.fill_write.dirty = true;
        }
    } else {
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            Assert(!fill_req_merge_wires[i].valid &&
                   "fill_req_merge_wires fired while d.s1s2.fill_write.valid==false (store data would be lost!)");
        }
    }


    for (auto &r : out.dcache2wb->bypass_req) r.valid = false;
    for (auto &r : out.dcache2wb->merge_req) r.valid = false;
    for (auto &r : out.dcache2mshr->find_req) r.valid = false;
    p3_find_req_d_ = {};
    p3_bypass_req_d_ = {};
    for (int i = 0; i < LSU_LDU_COUNT; ++i) {
        s1_new_retry_unres_[i] = false;
        br_new_retry_unres_[i] = false;
    }
    fill_out_.valid = false;

    for (int i = 0; i < LSU_LDU_COUNT + DCACHE_STORE_PORTS; i++) {
        line_read_req_[i].valid = false;
    }


    // Bank arbitration order:
    //   1. Under VIPT, a coherence probe on P3 (ICache/PTW, in.lsu2dcache->icache_req) has highest bank priority
    //      so speculative DTLB-missing LSU loads on LDU 0..2 can never starve PTW walks into livelock.
    //   2. Hidden bank-retry LSU loads go next so a retry cannot be starved by lower-numbered ports.
    //   3. Remaining LSU load ports in fixed order.
    int ld_order[LSU_LDU_COUNT];
    {
        int n = 0;
        if (in.lsu2dcache->icache_req < LSU_LDU_COUNT &&
            in.lsu2dcache->req_ports.load_ports[in.lsu2dcache->icache_req].valid) {
            ld_order[n++] = static_cast<int>(in.lsu2dcache->icache_req);
        }
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            bool already = false;
            for (int k = 0; k < n; k++) already |= (ld_order[k] == i);
            if (already) continue;
            const bool lv = in.lsu2dcache->req_ports.load_ports[i].valid;
            const bool new_rty_ok = bank_retry_issue_wires.loads[i].valid;
            if (!lv && !bank_retry_load_blocked[i] && (q.bank_retry.loads[i].valid || new_rty_ok)) ld_order[n++] = i;
        }
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            bool in_first = false;
            for (int k = 0; k < n; k++) in_first |= (ld_order[k] == i);
            if (!in_first) ld_order[n++] = i;
        }
    }
    for (int oi = 0; oi < LSU_LDU_COUNT; oi++) {
        const int i = ld_order[oi];
        const LoadReq &lsu_req = in.lsu2dcache->req_ports.load_ports[i];
        const BankRetryLoad &pending_retry = q.bank_retry.loads[i];
        const BankRetryLoad &new_retry = bank_retry_issue_wires.loads[i];
        const bool retry_blocked = bank_retry_load_blocked[i];
        const bool use_pending_retry =
            !lsu_req.valid && !retry_blocked && pending_retry.valid;
        // A1-v2: use_new_retry uses pure-FF va/utag for S1 SRAM (ZERO DTLB into S1!);
        // for !pa_known bank-conflict retries, dtlb_s2 resolves valid/addr at C2->C3 FF D-pin in seq().
        const bool use_new_retry =
            !lsu_req.valid && !retry_blocked && !use_pending_retry &&
            new_retry.valid;
        const bool use_hidden_retry = use_pending_retry || use_new_retry;
        const bool req_valid =
            lsu_req.valid || use_pending_retry || use_new_retry;
        const uint64_t req_addr =
            lsu_req.valid ? lsu_req.addr
                          : (use_pending_retry ? pending_retry.addr
                                               : new_retry.addr);
        const uint32_t req_id =
            lsu_req.valid ? lsu_req.req_id
                          : (use_pending_retry ? pending_retry.req_id
                                               : new_retry.req_id);
        const uint32_t req_pc =
            lsu_req.valid ? uint32_t(lsu_req.pc)
                          : (use_pending_retry ? uint32_t(pending_retry.pc)
                                               : uint32_t(new_retry.pc));
        const uint64_t req_va =
            lsu_req.valid ? uint64_t(lsu_req.vaddr)
                          : (use_pending_retry ? uint64_t(pending_retry.va)
                                               : uint64_t(new_retry.va));
        const bool req_pa_known =
            lsu_req.valid ? static_cast<bool>(lsu_req.pa_known)
                          : (use_pending_retry ? true : static_cast<bool>(new_retry.pa_known));
        const uint16_t req_utag =
            lsu_req.valid ? lsu_req.utag
                          : (use_pending_retry ? pending_retry.utag : new_retry.utag);
        const bool req_utag_v =
            lsu_req.valid ? static_cast<bool>(lsu_req.utag_valid)
                          : (use_pending_retry ? static_cast<bool>(pending_retry.utag_valid)
                                               : static_cast<bool>(new_retry.utag_valid));
        const bool req_utag_byp =
            lsu_req.valid ? static_cast<bool>(lsu_req.utag_bypass)
                          : (use_pending_retry ? static_cast<bool>(pending_retry.utag_bypass)
                                               : static_cast<bool>(new_retry.utag_bypass));
        S1S2Reg::LoadSlot &slot = d.s1s2.loads[i];
        slot.pf = false;
        if (use_pending_retry) {
            d.bank_retry.loads[i] = {};
        }
        if (new_retry.valid && !use_new_retry) {
            Assert(!d.bank_retry.loads[i].valid &&
                   "DCache load bank retry latch overflow");
            d.bank_retry.loads[i] = new_retry;
            br_new_retry_unres_[i] = !static_cast<bool>(new_retry.pa_known);
        }
        if (use_new_retry && !static_cast<bool>(new_retry.pa_known)) {
            s1_new_retry_unres_[i] = true;
        }
        if (!req_valid){
            slot.valid = false;
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = false;
            slot.pa_known = true;
            slot.utag = 0;
            slot.utag_valid = false;
            slot.utag_bypass = false;
        }
        else{
            // VIPT S1 indexing uses ONLY VA[13:3] (vset=VA[13:6], wbank=VA[5:3]); zero DTLB dependency!
            const uint8_t req_vcolor = static_cast<uint8_t>((req_va >> 12) & 3u);
            AddrFields f_va = {};
            f_va.set_idx = static_cast<uint32_t>((req_va >> DCACHE_OFFSET_BITS) & (DCACHE_SETS_NUM - 1));
            f_va.word_off = static_cast<uint32_t>((req_va >> 2) & (DCACHE_WORD_NUM - 1));
            f_va.bank = (f_va.word_off >> 1) & 0x7u;
            const bool bank_granted = !utag_rep_fire_ && try_grant_bank(f_va, static_cast<uint32_t>(req_va >> DCACHE_OFFSET_BITS));
            slot.valid    = true;
            slot.addr     = req_pa_known ? req_addr : 0ULL;
            slot.req_id   = req_id;
            slot.pc       = req_pc;
            slot.va       = req_va;
            slot.pa_known = req_pa_known;
            slot.utag     = req_utag;
            slot.utag_valid = req_utag_v;
            slot.utag_bypass = req_utag_byp;
            slot.replayed  = !bank_granted;
            slot.bank_conflict = !bank_granted;
            slot.perf_replay = use_hidden_retry ? true : lsu_req.replay;
            if (!bank_granted) {
                continue;
            }

            line_read_req_[i].valid = true;
            line_read_req_[i].set_idx = f_va.set_idx;
            line_read_req_[i].word_off = f_va.word_off;
            // Only Cycle-2 P3 ICache/PTW coherent probe uses S1->S2 WB/MSHR lookup (ALWAYS pa_known==1!).
            // All LSU demand loads & PF probes look up WB/MSHR in Cycle 3 from pure-FF s2s3_q (ZERO DTLB!).
            if (in.lsu2dcache->icache_req == i) {
                const AddrFields f_pa = decode_vipt(req_addr, req_vcolor);
                p3_bypass_req_d_ = BypassReq{.valid = true, .pa_known = true, .addr = req_addr};
                p3_find_req_d_ = MSHRFindReq{.valid = true, .is_prefetch = false, .pa_known = true, .set_idx = f_pa.set_idx, .tag = f_pa.tag, .vcolor = req_vcolor, .utag = 0, .utag_valid = false};
            }
        }        
    }

    int st_order[DCACHE_STORE_PORTS];
    {
        int n = 0;
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            if (!in.lsu2dcache->req_ports.store_ports[i].valid && !bank_retry_store_blocked[i] &&
                (q.bank_retry.stores[i].valid || bank_retry_issue_wires.stores[i].valid)) st_order[n++] = i;
        }
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            bool in_first = false;
            for (int k = 0; k < n; k++) in_first |= (st_order[k] == i);
            if (!in_first) st_order[n++] = i;
        }
    }
    for (int oi = 0; oi < DCACHE_STORE_PORTS; oi++) {
        const int i = st_order[oi];
        const StoreReq &lsu_req = in.lsu2dcache->req_ports.store_ports[i];
        const BankRetryStore &pending_retry = q.bank_retry.stores[i];
        const BankRetryStore &new_retry = bank_retry_issue_wires.stores[i];
        const bool retry_blocked = bank_retry_store_blocked[i];
        const bool use_pending_retry =
            !lsu_req.valid && !retry_blocked && pending_retry.valid;
        const bool use_new_retry =
            !lsu_req.valid && !retry_blocked && !use_pending_retry &&
            new_retry.valid;
        const bool use_hidden_retry = use_pending_retry || use_new_retry;
        const bool req_valid =
            lsu_req.valid || use_pending_retry || use_new_retry;
        const uint64_t req_addr =
            lsu_req.valid ? lsu_req.addr
                          : (use_pending_retry ? pending_retry.addr
                                               : new_retry.addr);
        const uint32_t req_id =
            lsu_req.valid ? lsu_req.req_id
                          : (use_pending_retry ? pending_retry.req_id
                                               : new_retry.req_id);
        const uint8_t req_vcolor =
            lsu_req.valid ? static_cast<uint8_t>(lsu_req.vcolor)
                          : (use_pending_retry ? static_cast<uint8_t>(pending_retry.vcolor)
                                               : static_cast<uint8_t>(new_retry.vcolor));
        const uint8_t req_wmask =
            lsu_req.valid ? static_cast<uint8_t>(lsu_req.wmask)
                          : (use_pending_retry ? static_cast<uint8_t>(pending_retry.wmask)
                                               : static_cast<uint8_t>(new_retry.wmask));
        const uint16_t req_st_utag =
            lsu_req.valid ? lsu_req.utag
                          : (use_pending_retry ? pending_retry.utag : new_retry.utag);
        const bool req_st_utag_v =
            lsu_req.valid ? static_cast<bool>(lsu_req.utag_valid)
                          : (use_pending_retry ? static_cast<bool>(pending_retry.utag_valid)
                                               : static_cast<bool>(new_retry.utag_valid));
        const uint64_t req_dbg_bmask =
            lsu_req.valid ? lsu_req.dbg_bmask
                          : (use_pending_retry ? pending_retry.dbg_bmask : new_retry.dbg_bmask);
        const uint8_t *req_dbg_data =
            lsu_req.valid ? lsu_req.dbg_data
                          : (use_pending_retry ? retry_store_dbg_cur_[i] : retry_issue_dbg_[i]);
        S1S2Reg::StoreSlot &slot = d.s1s2.stores[i];
        int idx       = LSU_LDU_COUNT + i;
        if (use_pending_retry) {
            d.bank_retry.stores[i] = {};
        }
        if (new_retry.valid && !use_new_retry) {
            Assert(!d.bank_retry.stores[i].valid &&
                   "DCache store bank retry latch overflow");
            d.bank_retry.stores[i] = new_retry;
            if (g_vipt_dc.enabled && new_retry.dbg_bmask)
                std::memcpy(retry_store_dbg_nxt_[i], retry_issue_dbg_[i], 64);
        }
        if(!req_valid){
            slot.valid = false;
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = false;
            slot.vcolor = 0;
            slot.wmask = 0;
            slot.utag = 0;
            slot.utag_valid = false;
            slot.dbg_bmask = 0;
            out.dcache2wb->merge_req[i].valid = false;
        }
        else{
            AddrFields f  = decode_vipt(req_addr, req_vcolor);
            // DC_ST_NOBANK=1: stores only read their dedicated Tag SRAM and enqueue into SWB (never read 1RW Data SRAM).
            const bool bank_granted = !fill_blocks_banks && !st_swb_full;
            slot.valid    = true;
            slot.addr     = req_addr;
            slot.req_id   = req_id;
            slot.vcolor   = req_vcolor;
            slot.wmask    = req_wmask;
            slot.utag     = req_st_utag;
            slot.utag_valid = req_st_utag_v;
            slot.dbg_bmask = req_dbg_bmask;
            if (g_vipt_dc.enabled && req_dbg_bmask && req_dbg_data)
                std::memcpy(s1s2_store_dbg_nxt_[i], req_dbg_data, 64);
            slot.replayed = !bank_granted;
            slot.bank_conflict = !bank_granted;
            slot.perf_replay = use_hidden_retry ? true : lsu_req.replay;
            if (!bank_granted) {
                continue;
            }

            line_read_req_[idx].valid = true;
            line_read_req_[idx].set_idx = f.set_idx;
            line_read_req_[idx].word_off = 0;
            out.dcache2wb->merge_req[i].valid = true;
            out.dcache2wb->merge_req[i].addr = req_addr;

            out.dcache2mshr->find_req[idx] = MSHRFindReq{.valid = true, .is_prefetch = false, .pa_known = true, .set_idx = f.set_idx, .tag = f.tag, .vcolor = req_vcolor, .utag = req_st_utag, .utag_valid = req_st_utag_v};
        }
    }

    // Prefetch tag probe: lowest priority, rides an idle load port (it competes for the bank like any load).
    if (pf.enabled() && in.lsu2dcache != nullptr && pf.head_valid() && !utag_rep_fire_) {
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            S1S2Reg::LoadSlot &slot = d.s1s2.loads[i];
            if (slot.valid) continue;                      // port busy with a demand request or a retry
            const uint64_t pf_addr = pf.head_addr();
            const uint8_t pf_vcolor = pf.head_vcolor();
            const AddrFields f = decode_vipt(pf_addr, pf_vcolor);
            if (!try_grant_bank(f, line_id(pf_addr))) break;
            slot.valid = true;
            slot.pf = true;
            slot.pf_llc = pf.head_llc_only();
            slot.addr = pf_addr;
            slot.va = (static_cast<uint64_t>(pf_vcolor) << 12) | (pf_addr & 0xFFFu);
            slot.pa_known = true;
            slot.utag = pf.head_utag();
            slot.utag_valid = pf.head_utag_valid();
            slot.utag_bypass = false;
            slot.req_id = 1u << 31;                        // not an LSU request
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = true;
            line_read_req_[i].valid = true;
            line_read_req_[i].set_idx = f.set_idx;
            line_read_req_[i].word_off = f.word_off;
            pf.head_taken = true;
            break;
        }
    }

    // Hardware SWB next-state update (drain on idle/preempted banks, fill eviction invalidation, S2 store hit enqueue):
    if (hw_swb) {
        if (swb_valid_mask_ != 0u) {
            for (int b = 0; b < 8; ++b) {
                if (!s1_rd_bank_busy[b] && swb_pick_any[b]) {
                    const int k = swb_pick_idx[b];
                    SwbEntry &sw = swb_.w(k);
                    sw.bank_mask &= static_cast<uint8_t>(~(1u << b));
                    if (sw.bank_mask == 0) sw.valid = false;
                    g_vipt_dc.on_swb_drain_bank(k, b);
                }
            }
            if (fill_write_.valid) {
                for (uint32_t m = swb_valid_mask_; m; m &= m - 1) {
                    const int k = __builtin_ctz(m);
                    const SwbEntry &sr = swb_.d(k);
                    if (sr.valid && sr.set_idx == fill_write_.set_idx &&
                        (sr.way_idx == fill_victim_ || sr.way_idx == fill_way_tgt_)) {
                        swb_.w(k) = {};
                    }
                }
            }
            // Dirty synonym eviction merges & clears matching (old_set, old_way) in SWB via fs_evict_out
            if (probe_evict_swb_valid_) {
                for (uint32_t m = swb_valid_mask_; m; m &= m - 1) {
                    const int k = __builtin_ctz(m);
                    const SwbEntry &sr = swb_.d(k);
                    if (sr.valid && sr.set_idx == probe_evict_swb_set_ &&
                        sr.way_idx == probe_evict_swb_way_) {
                        swb_.w(k) = {};
                        g_vipt_stats.syn_swb_merged++;
                    }
                }
            }
        }
        for (int i = 0; i < DCACHE_STORE_PORTS; ++i) {
            if (!pending_writes_[i].valid) continue;
            const uint16_t sidx = static_cast<uint16_t>(pending_writes_[i].set_idx);
            const uint8_t way = static_cast<uint8_t>(pending_writes_[i].way_idx);
            const uint8_t wmask = static_cast<uint8_t>(pending_writes_[i].wmask);
            bool merged = false;
            int free_slot = -1;
            int target_k = -1;
            for (int k = 0; k < swb_cap; ++k) {
                const SwbEntry &sr = swb_.d(k);
                if (sr.valid && sr.set_idx == sidx && sr.way_idx == way) {
                    swb_.w(k).bank_mask |= wmask;
                    merged = true;
                    target_k = k;
                    break;
                }
                if (!sr.valid && free_slot < 0) free_slot = k;
            }
            if (!merged) {
                Assert(free_slot >= 0 && "DCache SWB overflow (invariant violated)");
                swb_.w(free_slot) = SwbEntry{true, sidx, way, wmask};
                target_k = free_slot;
            }
            if (g_vipt_dc.enabled) {
                g_vipt_dc.on_swb_enqueue(target_k, sidx, way,
                                         pending_writes_[i].dbg_bmask, pending_write_dbg_[i]);
            }
        }
    } else if (g_vipt_dc.enabled) {
        for (int i = 0; i < DCACHE_STORE_PORTS; ++i) {
            if (!pending_writes_[i].valid) continue;
            g_vipt_dc.on_l1_direct_write(static_cast<uint16_t>(pending_writes_[i].set_idx),
                                         static_cast<uint8_t>(pending_writes_[i].way_idx),
                                         pending_writes_[i].dbg_bmask, pending_write_dbg_[i]);
        }
    }

    if (syn_evict_launch) {
        fill_out_.valid = true;
        fill_out_.set_idx = q.probe.syn.syn_set;
    } else if (syn_evict_hold) {
        fill_out_.valid = true;
        fill_out_.set_idx = q.probe.syn.syn_set;
    } else {
        fill_out_.valid = fillout_granted;
        fill_out_.set_idx = fillout_granted ? fill_f.set_idx : 0;
    }

    // ── Independent 3-Stage Pipelined Probe Engine (1.0 probes/cycle, ZERO SRAM->cmp->arb->SRAM loops) ──
    // Note: P0 & P1 read ONLY pure registered FFs (q.probe.*, q.s1s2.*, in.mshr2dcache->mshr_probe_need_mask, valid_q).
    //       P2's outputs (syn_after_s2_, p2_clear_inflight_w_) ONLY latch into d.probe.* for NEXT cycle!
    uint32_t next_inflight = q.probe.inflight_mask & ~p2_clear_inflight_w_;

    // Update Synonym Evict FSM next-state register (pure FF -> next cycle)
    if (q.probe.syn.state == SynState::SYN_EVICT_S1) {
        if (((in.mshr2dcache->mshr_valid_mask >> q.probe.syn.mshr_id) & 1u) == 0u) {
            d.probe.syn = {};
            next_inflight &= ~(1u << q.probe.syn.mshr_id);
        } else if (syn_evict_launch) {
            d.probe.syn.state = SynState::SYN_EVICT_S2;
        }
    } else {
        // IDLE (accepts new synonym hit from P2) or SYN_EVICT_S2 (accepts done/hold from stage2)
        d.probe.syn = syn_after_s2_;
    }

    // Stage P1: Launch burst Tag SRAM reads from pure FF q.probe.p0 -> d.probe.p2
    d.probe.p2 = {};
    bool p0_free_for_new = !q.probe.p0.valid;
    if (q.probe.p0.valid) {
        const uint8_t p0_id = q.probe.p0.mshr_id;
        const bool p0_canceled =
            (((in.mshr2dcache->mshr_probe_need_mask >> p0_id) & 1u) == 0u) ||
            (q.probe.syn.state != SynState::IDLE && q.probe.syn.mshr_id == p0_id);
        if (p0_canceled) {
            d.probe.p0 = {};
            if (!(q.probe.syn.state != SynState::IDLE && q.probe.syn.mshr_id == p0_id)) {
                next_inflight &= ~(1u << p0_id);
            }
            p0_free_for_new = true;
        } else if (q.probe.syn.state == SynState::IDLE) {
            if (q.probe.p0.skip_sram || ((q.probe.p0.tried_mask & 0xFu) == 0xFu)) {
                d.probe.p2 = ProbeP2Reg{true, true, true, p0_id, q.probe.p0.pa_line};
                d.probe.p0 = {};
                p0_free_for_new = true;
            } else if (!q.s1s2.fill_write.valid) {
                const uint32_t po_set = (q.probe.p0.pa_line >> DCACHE_OFFSET_BITS) & 0x3Fu;
                bool port_free[kProbePorts] = {};
                port_free[0] = !fill_out_.valid;
                for (int sp = 0; sp < kProbePorts - 1; ++sp) {
                    port_free[1 + sp] = !line_read_req_[LSU_LDU_COUNT + sp].valid;
                }
                uint8_t new_tried = q.probe.p0.tried_mask;
                int launched = 0;
                for (uint32_t k = 1; k <= 3u; ++k) {
                    const uint8_t c = static_cast<uint8_t>((q.probe.p0.target_vcolor + k) & 3u);
                    if ((new_tried >> c) & 1u) continue;
                    int free_p = -1;
                    for (int p = 0; p < kProbePorts; ++p) {
                        if (port_free[p]) { free_p = p; break; }
                    }
                    if (free_p < 0) break;
                    port_free[free_p] = false;
                    probe_sram_rd_nxt_[free_p] = true;
                    probe_sram_set_nxt_[free_p] = static_cast<uint16_t>((uint32_t(c) << 6) | po_set);
                    probe_sram_color_nxt_[free_p] = c;
                    new_tried |= static_cast<uint8_t>(1u << c);
                    launched++;
                }
                if (launched > 0) {
                    const bool done_launch = ((new_tried & 0xFu) == 0xFu);
                    d.probe.p2 = ProbeP2Reg{true, done_launch, false, p0_id, q.probe.p0.pa_line};
                    g_vipt_stats.probe_sram_reads += static_cast<uint64_t>(launched);
                    if (done_launch) {
                        d.probe.p0 = {};
                        p0_free_for_new = true;
                    } else {
                        d.probe.p0.tried_mask = new_tried;
                    }
                }
            }
        }
    }

    // Stage P0: Pre-arbitrate next unprobed MSHR + pre-skip empty sets via valid_q FFs -> d.probe.p0
    // Strictly reads pure registered FFs (q.probe.inflight_mask, mshr_probe_need_mask, valid_q)!
    if (p0_free_for_new && q.probe.syn.state == SynState::IDLE) {
        const uint32_t need = in.mshr2dcache->mshr_probe_need_mask & ~q.probe.inflight_mask;
        if (need != 0u) {
            const uint8_t nid = static_cast<uint8_t>(__builtin_ctz(need));
            const uint8_t nvc = in.mshr2dcache->mshr_vcolor[nid] & 3u;
            const uint64_t npa = in.mshr2dcache->mshr_line_addr[nid];
            const uint32_t po_set = static_cast<uint32_t>((npa >> DCACHE_OFFSET_BITS) & 0x3Fu);
            uint8_t tried = static_cast<uint8_t>(1u << nvc);
            for (uint32_t c = 0; c < 4u; ++c) {
                if ((tried >> c) & 1u) continue;
                const uint32_t cset = (c << 6) | po_set;
                bool any_valid = false;
                for (int w = 0; w < DCACHE_WAYS_NUM; ++w) any_valid |= static_cast<bool>(arrays.valid_array[cset][w]);
                if (!any_valid) {
                    tried |= static_cast<uint8_t>(1u << c);
                    g_vipt_stats.probe_empty_skips++;
                }
            }
            d.probe.p0 = ProbeP0Reg{true, nid, npa, nvc, tried, ((tried & 0xFu) == 0xFu)};
            next_inflight |= (1u << nid);
            g_vipt_stats.probes_started++;
        }
    }
    // If P2 either retried an MSHR (hit while SYN_EVICT busy) or handed it to SYN_EVICT_S1,
    // invalidate any stale partial-burst remainder for that MSHR in d.probe.p0 (FF D-pin only; zero S1 SRAM path).
    if (d.probe.p0.valid) {
        const uint8_t dp0_id = d.probe.p0.mshr_id;
        if (((p2_clear_inflight_w_ >> dp0_id) & 1u) ||
            (syn_after_s2_.state != SynState::IDLE && syn_after_s2_.mshr_id == dp0_id)) {
            d.probe.p0 = {};
        }
    }
    d.probe.inflight_mask = next_inflight & in.mshr2dcache->mshr_valid_mask;
    if (d.probe.p0.valid) d.probe.inflight_mask |= (1u << d.probe.p0.mshr_id);




    d.s1s2.icache_req = in.lsu2dcache->icache_req;
    
}

void RealDcache::stage2() {
    const Regs &q = q_;

    for (auto &r : resp_raw_.resp_ports.load_resps) r = {};
    for (auto &r : resp_raw_.resp_ports.store_resps) r = {};
    for (auto &r : resp_raw_.s3_resps) r = {};
    for (int i = 0; i < LSU_LDU_COUNT; i++) s2s3_d_[i] = {};
    for (auto &r : out.dcache2mshr->mshr_req) r.valid = false;
    out.dcache2wb->dirty_info.valid = false;
    out.dcache2mshr->fill_resp = {};
    syn_after_s2_ = q.probe.syn;
    dc_ld_hit_d_ = 0;
    dc_ld_miss_d_ = 0;
    p2_clear_inflight_w_ = 0;
    syn_inval_ = {};
    probe_evict_swb_valid_ = false;
    probe_evict_swb_set_ = 0;
    probe_evict_swb_way_ = 0;
    probe_resp_valid_w_ = false;
    probe_resp_id_w_ = 0;
    bool dirty_push_v = false;
    uint64_t dirty_push_addr = 0;
    dirty_push_v_ = false;
    dirty_push_addr_ = 0;
    
    fill_write_.valid = false;
    fill_victim_ = 0;
    fill_way_tgt_ = 0;
    utag_rep_new_ = {};
    for (int i = 0; i < LSU_LDU_COUNT; i++) wb_fwd_d_[i] = {};
    if (in.dtlb_s2) pf.cur_asid = in.dtlb_s2->eff_asid;
    for(int i=0;i<LSU_LDU_COUNT + DCACHE_STORE_PORTS;i++){
        lru_updates_[i].valid = false;
        pending_writes_[i].valid = false;
    }
    for (auto &entry : fill_req_merge_wires) {
        entry = {};
    }
    bank_retry_issue_wires = {};

    if(q.s1s2.fill_write.valid){
        int select_way = choose_plru_tree_victim(fill_in_.plru_tree_state, fill_in_.valid_snap);
        int target_way = select_way;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (fill_in_.valid_snap[w] && fill_in_.tag_snap[w] == q.s1s2.fill_write.tag) {
                target_way = w;
                break;
            }
        }
        fill_victim_ = static_cast<uint32_t>(select_way);
        fill_way_tgt_ = static_cast<uint32_t>(target_way);
        if(fill_in_.valid_snap[select_way] && fill_in_.dirty_snap[select_way]){
            if(in.wb2dcache->free>0){
                out.dcache2wb->dirty_info.valid = true;
                out.dcache2wb->dirty_info.lsu_origin =
                    q.s1s2.fill_write.lsu_origin;
                const uint64_t evict_pa = get_addr(q.s1s2.fill_write.set_idx, fill_in_.tag_snap[select_way], 0);
                out.dcache2wb->dirty_info.addr = evict_pa;
                dirty_push_v = true;
                dirty_push_addr = evict_pa;
                g_vipt_dc.on_dirty_evict(evict_pa, q.s1s2.fill_write.set_idx,
                                         static_cast<uint8_t>(select_way), false);

                fill_write_.valid = true;
                fill_write_.dirty = q.s1s2.fill_write.dirty;
                fill_write_.lsu_origin = q.s1s2.fill_write.lsu_origin;
                fill_write_.is_prefetch = q.s1s2.fill_write.is_prefetch;
                fill_write_.set_idx = q.s1s2.fill_write.set_idx;
                fill_write_.tag = q.s1s2.fill_write.tag;
                fill_write_.way_idx = select_way;
                fill_write_.utag = q.s1s2.fill_write.utag;
                fill_write_.utag_valid = q.s1s2.fill_write.utag_valid;
                pf.fill_in = PfFill{true, get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), q.s1s2.fill_write.is_prefetch};
                out.dcache2mshr->fill_resp.done = true; // Mark the MSHR fill as done to unblock the waiting load/store, even though the line is not yet filled into the cache. This allows the writeback to be issued in parallel with the fill, improving performance when the evicted line is dirty.
                out.dcache2mshr->fill_resp.id = q.s1s2.fill_write.id;
            }
            else{
                fill_write_.valid = false; // Can't accept new fill, so stall the MSHR fill response and the waiting load/store. This may cause deadlock when MSHR and WB are both full, but it's a rare case and can be resolved by replaying the load/store.
                out.dcache2wb->dirty_info.valid = false; // Can't accept new writeback, so treat the line as clean and let it be overwritten without writeback. This may cause data loss but prevents deadlock when MSHR and WB are both full.
            }
        }
        else{
            if (fill_in_.valid_snap[select_way]) {
                const uint64_t old_pa = get_addr(q.s1s2.fill_write.set_idx, fill_in_.tag_snap[select_way], 0);
                g_vipt_dc.on_clean_evict_or_inval(old_pa, q.s1s2.fill_write.set_idx,
                                                  static_cast<uint8_t>(select_way), false);
            }
            fill_write_.valid = true;
            fill_write_.dirty = q.s1s2.fill_write.dirty;
            fill_write_.lsu_origin = q.s1s2.fill_write.lsu_origin;
            fill_write_.is_prefetch = q.s1s2.fill_write.is_prefetch;
            fill_write_.set_idx = q.s1s2.fill_write.set_idx;
            fill_write_.tag = q.s1s2.fill_write.tag;
            fill_write_.way_idx = select_way;
            fill_write_.utag = q.s1s2.fill_write.utag;
            fill_write_.utag_valid = q.s1s2.fill_write.utag_valid;
            pf.fill_in = PfFill{true, get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), q.s1s2.fill_write.is_prefetch};
            out.dcache2mshr->fill_resp.done = true; // Mark the MSHR fill as done to unblock the waiting load/store, even though the line is not yet filled into the cache. This allows the fill to complete and the line to be allocated in cache without waiting for an unnecessary writeback to drain when the evicted line is clean.
            out.dcache2mshr->fill_resp.id = q.s1s2.fill_write.id;
        }
    }

    // Helper: check if physical line (64B-aligned) is in WriteBuffer OR being pushed to WB this cycle
    const WBDcacheIO *wb_in = in.wb2dcache;
    auto wb_has_line = [wb_in, &dirty_push_v, &dirty_push_addr](uint64_t line_pa) -> bool {
        if (dirty_push_v && cache_line_match(dirty_push_addr, line_pa)) {
            return true;
        }
        for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
            if (((wb_in->wb_valid_mask >> k) & 1u) &&
                cache_line_match(wb_in->wb_line_addr[k], line_pa)) {
                return true;
            }
        }
        return false;
    };

    // ── Stage P2 (Tag SRAM Compare) & SYN_EVICT_S2 (Data SRAM + live dirty_q FF) ──
    // Both output ONLY to MSHR/WB & next-cycle registers (syn_after_s2_, p2_clear_inflight_w_); ZERO feedback to Stage 1!
    if (q.probe.syn.state == SynState::SYN_EVICT_S2) {
        Assert(!q.s1s2.fill_write.valid && "VIPT SYN_EVICT_S2 cannot overlap fill_write");
        const bool syn_mshr_valid = (((in.mshr2dcache->mshr_valid_mask >> q.probe.syn.mshr_id) & 1u) != 0u);
        if (!syn_mshr_valid) {
            p2_clear_inflight_w_ |= (1u << q.probe.syn.mshr_id);
            syn_after_s2_ = {};
        } else {
            const uint8_t w = q.probe.syn.syn_way;
            const uint32_t ptag = static_cast<uint32_t>((q.probe.syn.pa_line >> 12) & PPN_MASK);
            const bool still_there = fill_in_.valid_snap[w] && fill_in_.tag_snap[w] == ptag;
            if (!still_there) {
                g_vipt_stats.syn_gone_before_evict++;
                const bool in_wb = wb_has_line(q.probe.syn.pa_line);
                out.dcache2mshr->fill_resp.probe_valid = true;
                out.dcache2mshr->fill_resp.probe_id = q.probe.syn.mshr_id;
                out.dcache2mshr->fill_resp.probe_done = !in_wb;
                out.dcache2mshr->fill_resp.probe_syn_dirty = in_wb;
                if (in_wb) g_vipt_stats.probe_wb_race++;
                p2_clear_inflight_w_ |= (1u << q.probe.syn.mshr_id);
                syn_after_s2_ = {};
            } else if (!fill_in_.dirty_snap[w]) {
                // Clean synonym: invalidate old slot in place, no WB push or L2 re-issue needed
                g_vipt_stats.syn_clean_inval++;
                g_vipt_dc.on_clean_evict_or_inval(q.probe.syn.pa_line, q.probe.syn.syn_set, w, true);
                syn_inval_ = SynInval{true, q.probe.syn.syn_set, w};
                out.dcache2mshr->fill_resp.probe_valid = true;
                out.dcache2mshr->fill_resp.probe_id = q.probe.syn.mshr_id;
                out.dcache2mshr->fill_resp.probe_done = true;
                out.dcache2mshr->fill_resp.probe_syn_dirty = false;
                p2_clear_inflight_w_ |= (1u << q.probe.syn.mshr_id);
                syn_after_s2_ = {};
            } else if (in.wb2dcache->free > 0) {
                // Dirty synonym: merge SWB bytes via fs_evict_out, push to WB, invalidate old slot & SWB
                g_vipt_stats.syn_dirty_evict++;
                g_vipt_dc.on_dirty_evict(q.probe.syn.pa_line, q.probe.syn.syn_set, w, true);
                out.dcache2wb->dirty_info.valid = true;
                out.dcache2wb->dirty_info.lsu_origin = false;
                out.dcache2wb->dirty_info.addr = q.probe.syn.pa_line;
                dirty_push_v = true;
                dirty_push_addr = q.probe.syn.pa_line;
                syn_inval_ = SynInval{true, q.probe.syn.syn_set, w};
                probe_evict_swb_valid_ = true;
                probe_evict_swb_set_ = q.probe.syn.syn_set;
                probe_evict_swb_way_ = w;
                out.dcache2mshr->fill_resp.probe_valid = true;
                out.dcache2mshr->fill_resp.probe_id = q.probe.syn.mshr_id;
                out.dcache2mshr->fill_resp.probe_done = false;
                out.dcache2mshr->fill_resp.probe_syn_dirty = true;
                p2_clear_inflight_w_ |= (1u << q.probe.syn.mshr_id);
                syn_after_s2_ = {};
            } else {
                // WB full: hold SYN_EVICT_S2 until WB drains a slot
                g_vipt_stats.syn_wb_full_stalls++;
                syn_after_s2_ = q.probe.syn;
            }
        }
    }

    if (q.probe.p2.valid) {
        const uint8_t p2_id = q.probe.p2.mshr_id;
        const bool p2_mshr_valid = (((in.mshr2dcache->mshr_valid_mask >> p2_id) & 1u) != 0u);
        const bool p2_owned_by_syn = (q.probe.syn.state != SynState::IDLE && q.probe.syn.mshr_id == p2_id);
        if (!p2_mshr_valid) {
            p2_clear_inflight_w_ |= (1u << p2_id);
        } else if (!p2_owned_by_syn) {
            if (q.probe.p2.skip_sram) {
                const bool in_wb = wb_has_line(q.probe.p2.pa_line);
                if (!out.dcache2mshr->fill_resp.probe_valid) {
                    out.dcache2mshr->fill_resp.probe_valid = true;
                    out.dcache2mshr->fill_resp.probe_id = p2_id;
                    out.dcache2mshr->fill_resp.probe_done = !in_wb;
                    out.dcache2mshr->fill_resp.probe_syn_dirty = in_wb;
                    if (in_wb) g_vipt_stats.probe_wb_race++;
                    else g_vipt_stats.probe_done_nosyn++;
                }
                p2_clear_inflight_w_ |= (1u << p2_id);
            } else {
                const uint32_t ptag = static_cast<uint32_t>((q.probe.p2.pa_line >> 12) & PPN_MASK);
                int hit_w = -1;
                uint16_t hit_set = 0;
                int any_snap = 0;
                for (int p = 0; p < kProbePorts; ++p) {
                    if (!probe_snap_[p].valid) continue;
                    any_snap++;
                    for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
                        if (probe_snap_[p].way_valid[w] && probe_snap_[p].way_tag[w] == ptag) {
                            Assert(hit_w < 0 && "VIPT Single-Color Residency Invariant violated across probe burst!");
                            hit_w = w;
                            hit_set = probe_snap_[p].set_idx;
                        }
                    }
                }
                Assert(any_snap > 0 && "VIPT P2 missing Tag SRAM snapshot");
                if (hit_w >= 0) {
                    if (syn_after_s2_.state == SynState::IDLE) {
                        g_vipt_stats.syn_hits_total++;
                        syn_after_s2_ = SynEvictReg{SynState::SYN_EVICT_S1, p2_id, q.probe.p2.pa_line, hit_set, static_cast<uint8_t>(hit_w)};
                    } else {
                        // Rare: back-to-back synonym while SYN_EVICT is busy -> drop back to unprobed for next cycle
                        p2_clear_inflight_w_ |= (1u << p2_id);
                    }
                } else if (q.probe.p2.is_final) {
                    if (!out.dcache2mshr->fill_resp.probe_valid) {
                        const bool in_wb = wb_has_line(q.probe.p2.pa_line);
                        out.dcache2mshr->fill_resp.probe_valid = true;
                        out.dcache2mshr->fill_resp.probe_id = p2_id;
                        out.dcache2mshr->fill_resp.probe_done = !in_wb;
                        out.dcache2mshr->fill_resp.probe_syn_dirty = in_wb;
                        if (in_wb) g_vipt_stats.probe_wb_race++;
                        else g_vipt_stats.probe_done_nosyn++;
                    }
                    p2_clear_inflight_w_ |= (1u << p2_id);
                }
            }
        }
    }

    // Export dirty-eviction snoop (both normal fill evictions & dirty synonym evictions) + per-MSHR WB presence mask
    dirty_push_v_ = dirty_push_v;
    dirty_push_addr_ = dirty_push_addr;
    out.dcache2mshr->fill_resp.dirty_evict_valid = dirty_push_v;
    out.dcache2mshr->fill_resp.dirty_evict_addr = dirty_push_addr;
    uint32_t wb_mask = 0;
    for (uint32_t j = 0; j < DCACHE_MSHR_ENTRIES; ++j) {
        if (((in.mshr2dcache->mshr_valid_mask >> j) & 1u) &&
            wb_has_line(in.mshr2dcache->mshr_line_addr[j])) {
            wb_mask |= (1u << j);
        }
    }
    out.dcache2mshr->fill_resp.wb_has_mask = wb_mask;

    int mshr_free_entries = in.mshr2dcache->free;
    int mshr_st_pool_free = in.mshr2dcache->st_pool_free;

    // ── 1. Store ports FIRST (MSHR priority 0: 100% decoupled from loads -> breaks u_ld->u_st->u_swb!) ──
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
        const S1S2Reg::StoreSlot &slot = q.s1s2.stores[i];
        StoreResp &resp = resp_raw_.resp_ports.store_resps[i];
        const int iidx = LSU_LDU_COUNT + i;

        if (!slot.valid) continue;

        AddrFields f          = decode_vipt(slot.addr, static_cast<uint8_t>(slot.vcolor));
        uint32_t tag_expected = f.tag;

        if(slot.replayed){
            if (slot.bank_conflict && dcache_req_id_is_lsu(slot.req_id) &&
                !q.bank_retry.stores[i].valid) {
                bank_retry_issue_wires.stores[i].valid = true;
                bank_retry_issue_wires.stores[i].addr = slot.addr;
                bank_retry_issue_wires.stores[i].req_id = slot.req_id;
                bank_retry_issue_wires.stores[i].vcolor = slot.vcolor;
                bank_retry_issue_wires.stores[i].wmask = slot.wmask;
                bank_retry_issue_wires.stores[i].utag = slot.utag;
                bank_retry_issue_wires.stores[i].utag_valid = slot.utag_valid;
                bank_retry_issue_wires.stores[i].dbg_bmask = slot.dbg_bmask;
                if (g_vipt_dc.enabled && slot.dbg_bmask) std::memcpy(retry_issue_dbg_[i], s1s2_store_dbg_cur_[i], 64);
                continue;
            }
            resp.valid  = true;
            resp.bank_conflict = slot.bank_conflict;
            resp.replay = ReplayType::CONFLICT;
            resp.req_id = slot.req_id;
            continue;
        }
        const bool syn_blocks_banks_s2 =
            (q.probe.syn.state == SynState::SYN_EVICT_S2) ||
            ((q.probe.syn.state == SynState::SYN_EVICT_S1) && !q.s1s2.fill_write.valid);
        if(!syn_blocks_banks_s2 && cache_line_match(slot.addr,in.mshr2dcache->fill_req.addr)&&in.mshr2dcache->fill_req.valid){
            const AddrFields fill_req_f = decode_vipt(in.mshr2dcache->fill_req.addr, in.mshr2dcache->fill_req.vcolor);
            const bool fill_req_already_in_s2 =
                q.s1s2.fill_write.valid &&
                q.s1s2.fill_write.set_idx == fill_req_f.set_idx &&
                q.s1s2.fill_write.tag == fill_req_f.tag;

            if (fill_req_already_in_s2 && fill_write_.valid) {
                fill_write_.dirty = true;
            } else {
                fill_req_merge_wires[i].valid = true;
            }
            if (g_vipt_dc.enabled) {
                g_vipt_dc.on_store_oracle(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                g_vipt_dc.on_fill_req_merge(fill_req_already_in_s2 && fill_write_.valid, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
            }
            resp.valid  = true;
            resp.replay = ReplayType::HIT;
            resp.req_id = slot.req_id;
            continue;
        }
        wire<DCACHE_WAY_BITS> hit_way = DCACHE_WAYS_NUM;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (line_read_resp_[iidx].valid[w] && line_read_resp_[iidx].tag[w] == tag_expected) {
                hit_way = w;
                break;
            }
        }

        if (hit_way < DCACHE_WAYS_NUM) {
            if(q.s1s2.fill_write.set_idx == f.set_idx && q.s1s2.fill_write.valid&&fill_write_.way_idx == hit_way){
                resp.valid  = true;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;
            }
            else{
                resp.valid  = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
                pending_writes_[i] = {};
                pending_writes_[i].valid = true;
                pending_writes_[i].set_idx = f.set_idx;
                pending_writes_[i].way_idx = hit_way;
                pending_writes_[i].wmask = slot.wmask;
                pending_writes_[i].dbg_addr = slot.addr;
                pending_writes_[i].dbg_bmask = slot.dbg_bmask;
                if (g_vipt_dc.enabled) {
                    if (slot.dbg_bmask) std::memcpy(pending_write_dbg_[i], s1s2_store_dbg_cur_[i], 64);
                    g_vipt_dc.on_store_oracle(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                }
                lru_updates_[LSU_LDU_COUNT + i] = {true, f.set_idx, hit_way};
            }
        }
        else {
            const bool st_wb_mrg = !in.mshr2dcache->find_resp[iidx].valid && in.wb2dcache->merge_resp[i].valid;
            const bool st_wb_busy = !in.mshr2dcache->find_resp[iidx].valid && in.wb2dcache->merge_resp[i].busy;
            if (st_wb_mrg) {
                if (g_vipt_dc.enabled) {
                    g_vipt_dc.on_store_oracle(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                    g_vipt_dc.on_store_wb_merge(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                }
                resp.valid = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
            }
            else if (st_wb_busy) {
                resp.valid = true;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;
            }
            else if(in.mshr2dcache->find_resp[iidx].valid){
                if (!in.mshr2dcache->find_resp[iidx].st_dirty && mshr_st_pool_free == 0) {
                    resp.valid = true;
                    resp.replay = ReplayType::MSHR_FULL;
                    resp.req_id = slot.req_id;
                } else {
                    out.dcache2mshr->mshr_req[iidx] = MSHRReq{.valid = true, .addr = slot.addr, .is_store = true, .lsu_origin = l1d_perf_is_lsu_req(slot.req_id), .vcolor = static_cast<uint8_t>(slot.vcolor), .utag = slot.utag, .utag_valid = static_cast<bool>(slot.utag_valid)};
                    if (g_vipt_dc.enabled) {
                        g_vipt_dc.on_store_oracle(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                        g_vipt_dc.on_mshr_req_store(iidx, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                    }
                    if (!in.mshr2dcache->find_resp[iidx].st_dirty) mshr_st_pool_free--;
                    resp.valid = true;
                    resp.replay = ReplayType::HIT;
                    resp.req_id = slot.req_id;
                }
            }
            else{
                if(mshr_free_entries == 0 || mshr_st_pool_free == 0){
                    resp.valid = true;
                    resp.replay = ReplayType::MSHR_FULL;
                    resp.req_id = slot.req_id;
                }
                else {
                    out.dcache2mshr->mshr_req[iidx] = MSHRReq{.valid = true, .addr = slot.addr, .is_store = true, .lsu_origin = l1d_perf_is_lsu_req(slot.req_id), .vcolor = static_cast<uint8_t>(slot.vcolor), .utag = slot.utag, .utag_valid = static_cast<bool>(slot.utag_valid)};
                    if (g_vipt_dc.enabled) {
                        g_vipt_dc.on_store_oracle(slot.addr, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                        g_vipt_dc.on_mshr_req_store(iidx, slot.dbg_bmask, s1s2_store_dbg_cur_[i]);
                    }
                    resp.valid = true;
                    resp.replay = ReplayType::HIT;
                    resp.req_id = slot.req_id;
                    mshr_free_entries--;
                    mshr_st_pool_free--;
                }
            }
        }
    }

    // ── 2. A1-v2 Cycle-3 Track 2 Pure-FF Load PA Verify (`dcache_s3_ld`, ZERO DTLB comb in C2!) ──
    int pf_slot = -1;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const S2S3LoadSlot &s3 = q.s2s3[i];
        LoadS3Resp &sr = resp_raw_.s3_resps[i];
        sr = {};
        if (!s3.valid) continue;
        if (s3.pf) { pf_slot = i; continue; }
        if (!s3.dtlb_ok) {
            g_vipt_stats.tlb_cancel_loads++;
            if (s3.fast_hit) utag_stats_.s3_late_fail_dtlb++;
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            sr.tlb_cancel = true;
            continue;
        }
        if (s3.replayed) {
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            sr.replay = ReplayType::CONFLICT;
            continue;
        }
        const uint8_t ld_vcolor = static_cast<uint8_t>((s3.va >> 12) & 3u);
        const AddrFields f = decode_vipt(s3.pa, ld_vcolor);
        const uint32_t tag_expected = f.tag;
        int hit_way = -1;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (s3.rd_valid[w] && s3.rd_tag[w] == tag_expected) {
                hit_way = w;
                break;
            }
        }
        const bool ld_wb_byp = in.wb2dcache->bypass_resp[i].valid && !in.mshr2dcache->find_resp[i].valid;
        const bool prev_fill_same = q.prev_fill_v && cache_line_match(q.prev_fill_line, s3.pa);
        const bool fr_word_hit = in.mshr2dcache->fill_req.valid && cache_line_match(s3.pa, in.mshr2dcache->fill_req.addr);
        utag_stats_.ld_probed++;
        // Check PA tag hit FIRST (100% C2->C3 eviction-to-WB race-free: C2 data SRAM already read valid line!).
        if (hit_way >= 0) {
            const uint8_t pa_hit_oh = static_cast<uint8_t>(1u << hit_way);
            const bool utag_match = s3.utag_bypass || (s3.utag_valid && (s3.utag_hit_oh == pa_hit_oh));
            utag_stats_.ld_pa_hit++;
            if (s3.utag_bypass) {
                utag_stats_.utag_bypass_hit++;
            } else if (utag_match) {
                utag_stats_.utag_ok++;
            } else if (s3.utag_hit_oh == 0u) {
                utag_stats_.utag_miss_pa_hit++;
            } else {
                utag_stats_.utag_wrong_way++;
            }
            if (utag_match && s3.fast_hit) {
                g_vipt_dc.on_load_l1_hit(s3.pa, f.set_idx, static_cast<uint8_t>(hit_way));
                if (!s3.perf_replay && dcache_req_id_is_lsu(s3.req_id)) {
                    dc_ld_hit_d_++;
                    g_pf_stats.demand_hit++;
                    if (s3.rd_pf[hit_way] && arrays.pf_array[f.set_idx][hit_way]) {
                        arrays.pf_array[f.set_idx][hit_way] = false;
                        g_pf_stats.useful++;
                        pf.acc[i] = PfAccess{true, s3.pa, false, true, s3.pc, s3.va, pf.cur_asid};
                    }
                }
                sr.valid = true;
                sr.req_id = s3.req_id;
                sr.verify_fail = false;
                sr.replay = ReplayType::HIT;
                lru_updates_[i].valid = true;
                lru_updates_[i].set_idx = f.set_idx;
                lru_updates_[i].way = hit_way;
            } else {
                if (s3.fast_hit) utag_stats_.s3_late_fail_wrong++;
                sr.valid = true;
                sr.req_id = s3.req_id;
                sr.verify_fail = true;
                sr.utag_misp = true;
                sr.replay = ReplayType::CONFLICT;
                if (!utag_rep_new_.valid && s3.utag_valid) {
                    utag_rep_new_ = UtagRepReg{
                        true,
                        static_cast<uint16_t>(f.set_idx),
                        pa_hit_oh,
                        static_cast<uint8_t>(s3.utag_hit_oh & ~pa_hit_oh),
                        s3.utag
                    };
                }
            }
        } else if (ld_wb_byp) {
            g_vipt_dc.on_load_wb_bypass(s3.pa);
            utag_stats_.ld_wb_fwd++;
            if (s3.fast_hit) utag_stats_.s3_late_fail_wbfwd++;
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            sr.wb_fwd = true;
            wb_fwd_d_[i].valid = true;
            wb_fwd_d_[i].req_id = s3.req_id;
        } else if (prev_fill_same) {
            // Line just filled into L1D at C2->C3 edge: replay so next pass hits L1D cleanly (0 dup MSHR!)
            if (s3.fast_hit) utag_stats_.s3_late_fail_miss++;
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            sr.replay = ReplayType::CONFLICT;
        } else if (fr_word_hit) {
            // Lever 4: Arriving MSHR fill matches C3 miss -> 1-cycle wb_fwd_q sideband (0 ps on Track 1!)
            utag_stats_.ld_fr_fwd++;
            if (s3.fast_hit) utag_stats_.s3_late_fail_wbfwd++;
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            sr.wb_fwd = true;
            wb_fwd_d_[i].valid = true;
            wb_fwd_d_[i].req_id = s3.req_id;
        } else {
            utag_stats_.ld_pa_miss++;
            if (s3.fast_hit) utag_stats_.s3_late_fail_miss++;
            if (!s3.perf_replay && dcache_req_id_is_lsu(s3.req_id)) {
                dc_ld_miss_d_++;
                g_pf_stats.demand_miss++;
                pf.acc[i] = PfAccess{true, s3.pa, true, false, s3.pc, s3.va, pf.cur_asid};
            }
            sr.valid = true;
            sr.req_id = s3.req_id;
            sr.verify_fail = true;
            if (in.mshr2dcache->find_resp[i].valid) {
                sr.replay = ReplayType::MSHR_HIT;
            } else if (mshr_free_entries == 0) {
                sr.replay = ReplayType::MSHR_FULL;
            } else {
                const bool is_lsu = l1d_perf_is_lsu_req(s3.req_id);
                out.dcache2mshr->mshr_req[i] = MSHRReq{.valid = true, .addr = s3.pa, .lsu_origin = is_lsu, .pc_hash = is_lsu ? PmpHw::hash_pc(s3.pc) : uint16_t(0), .vcolor = ld_vcolor, .utag = s3.utag, .utag_valid = s3.utag_valid};
                sr.replay = ReplayType::MSHR_HIT;
                mshr_free_entries--;
            }
        }
    }

    // ── 3. Cycle-3 Prefetch probe (lowest MSHR priority, pure FF s2s3_q) ──
    if (pf_slot >= 0) {
        const S2S3LoadSlot &s3 = q.s2s3[pf_slot];
        const uint8_t pf_vc = static_cast<uint8_t>((s3.va >> 12) & 3u);
        const AddrFields f = decode_vipt(s3.pa, pf_vc);
        const bool pf_llc_only = s3.pf_llc;
        int hit_way = -1;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++)
            if (s3.rd_valid[w] && s3.rd_tag[w] == f.tag) { hit_way = w; break; }
        const bool fill_same =
            (q.prev_fill_v && cache_line_match(q.prev_fill_line, s3.pa)) ||
            (q.s1s2.fill_write.valid &&
             cache_line_match(get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), s3.pa)) ||
            (in.mshr2dcache->fill_req.valid && cache_line_match(s3.pa, in.mshr2dcache->fill_req.addr));
        pf_probe_outcome_ = (in.wb2dcache->bypass_resp[pf_slot].valid || hit_way >= 0 || fill_same) ? 2
                            : in.mshr2dcache->find_resp[pf_slot].valid ? 3 : mshr_free_entries <= PF_MSHR_RESERVE ? 4 : 1;
        if (in.wb2dcache->bypass_resp[pf_slot].valid || hit_way >= 0 || fill_same || in.mshr2dcache->find_resp[pf_slot].valid ||
            mshr_free_entries <= PF_MSHR_RESERVE) {
        } else {
            out.dcache2mshr->mshr_req[pf_slot] = MSHRReq{.valid = true, .addr = s3.pa, .is_prefetch = true, .no_fill = pf_llc_only, .vcolor = pf_vc, .utag = s3.utag, .utag_valid = s3.utag_valid};
            if (!pf_llc_only) {
                pf.s2_pf_alloc_v = true;
                pf.s2_pf_alloc_line = static_cast<uint32_t>((s3.pa >> 6) & pf::wmask(PF_LINE_BITS));
            }
            mshr_free_entries--;
        }
    }

    // ── 4. Cycle-2 Track 1 Fast utag Hit + P3 Probe + C2->C3 Latch Prep (ZERO DTLB comb!) ──
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const S1S2Reg::LoadSlot &slot = q.s1s2.loads[i];
        LoadResp &resp = resp_raw_.resp_ports.load_resps[i];
        const DcacheLineReadResp &line_resp = line_read_resp_[i];
        resp = {};
        if (!slot.valid) continue;
        const bool is_probe = (q.s1s2.icache_req == i);
        if (is_probe) {
            // P3 ICache/PTW coherent probe: ALWAYS pa_known==1 (pure FF slot.addr, ZERO DTLB!)
            if (slot.replayed) {
                resp.valid = true;
                resp.retry = true;
                resp.bank_conflict = slot.bank_conflict;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;
                continue;
            }
            const uint8_t p3_vc = static_cast<uint8_t>((slot.va >> 12) & 3u);
            const AddrFields f = decode_vipt(slot.addr, p3_vc);
            int hit_way = -1;
            for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
                if (line_resp.valid[w] && line_resp.tag[w] == f.tag) { hit_way = w; break; }
            }
            const bool p3_wb_byp = in.wb2dcache->p3_bypass_resp.valid && !in.mshr2dcache->p3_find_resp.valid;
            if (p3_wb_byp) {
                g_vipt_dc.on_load_wb_bypass(slot.addr);
                resp.valid = true;
                resp.req_id = slot.req_id;
                resp.retry = false;
                resp.replay = ReplayType::HIT;
            } else if (hit_way >= 0) {
                g_vipt_dc.on_load_l1_hit(slot.addr, f.set_idx, static_cast<uint8_t>(hit_way));
                resp.valid = true;
                resp.req_id = slot.req_id;
                resp.retry = false;
                resp.replay = ReplayType::HIT;
            } else {
                const bool fill_same =
                    (q.s1s2.fill_write.valid &&
                     cache_line_match(get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), slot.addr)) ||
                    (in.mshr2dcache->fill_req.valid && cache_line_match(slot.addr, in.mshr2dcache->fill_req.addr));
                resp.valid = true;
                resp.retry = in.mshr2dcache->p3_find_resp.valid || fill_same;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;
            }
            continue;
        }
        if (slot.replayed) {
            // Pure-FF bank-conflict retry issue (ZERO DTLB! dtlb_s2 resolves at C2->C3 FF D-pin in seq()!)
            if (slot.bank_conflict && dcache_req_id_is_lsu(slot.req_id) && !q.bank_retry.loads[i].valid) {
                bank_retry_issue_wires.loads[i].valid = true;
                bank_retry_issue_wires.loads[i].pa_known = slot.pa_known;
                bank_retry_issue_wires.loads[i].addr = slot.addr;
                bank_retry_issue_wires.loads[i].req_id = slot.req_id;
                bank_retry_issue_wires.loads[i].pc = slot.pc;
                bank_retry_issue_wires.loads[i].va = slot.va;
                bank_retry_issue_wires.loads[i].utag = slot.utag;
                bank_retry_issue_wires.loads[i].utag_valid = slot.utag_valid;
                bank_retry_issue_wires.loads[i].utag_bypass = slot.utag_bypass;
                continue;
            }
            S2S3LoadSlot &ns = s2s3_d_[i];
            ns.valid = true;
            ns.replayed = true;
            ns.bank_conflict = slot.bank_conflict;
            ns.req_id = slot.req_id;
            ns.va = slot.va;
            ns.dtlb_ok = static_cast<bool>(slot.pa_known);
            ns.pa = slot.addr;
            continue;
        }
        // Track 1 (Fast 3c Data Path — ZERO DTLB, ZERO WB, ZERO MSHR!)
        uint8_t utag_hit_oh = 0;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (line_resp.uvalid[w] && line_resp.utag[w] == slot.utag) {
                utag_hit_oh |= static_cast<uint8_t>(1u << w);
            }
        }
        Assert((utag_hit_oh & (utag_hit_oh - 1u)) == 0u && "utag_hit_oh must be onehot0!");
        bool fast_hit = false;
        if (!slot.pf) {
            if (slot.utag_bypass) {
                Assert(slot.pa_known && "utag_bypass load must have registered PA!");
                const uint32_t tag_ff = static_cast<uint32_t>((uint64_t(slot.addr) >> 12) & PPN_MASK);
                for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
                    if (line_resp.valid[w] && line_resp.tag[w] == tag_ff) { fast_hit = true; break; }
                }
            } else {
                fast_hit = static_cast<bool>(slot.utag_valid) && (utag_hit_oh != 0u);
            }
            if (fast_hit) {
                resp.valid = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
                resp.retry = false;
            }
        }
        // Prepare Cycle 2 -> Cycle 3 Track 2 register (dtlb_ok/pa latched at C2->C3 posedge in seq()!)
        S2S3LoadSlot &ns = s2s3_d_[i];
        ns.valid = true;
        ns.pf = slot.pf;
        ns.pf_llc = slot.pf_llc;
        ns.perf_replay = slot.perf_replay;
        ns.replayed = false;
        ns.bank_conflict = false;
        ns.dtlb_ok = static_cast<bool>(slot.pa_known);
        ns.pa = slot.addr;
        ns.fast_hit = fast_hit;
        ns.utag_valid = slot.utag_valid;
        ns.utag_bypass = slot.utag_bypass;
        ns.utag_hit_oh = utag_hit_oh;
        ns.utag = slot.utag;
        ns.req_id = slot.req_id;
        ns.pc = slot.pc;
        ns.va = slot.va;
        const uint32_t sidx = static_cast<uint32_t>((uint64_t(slot.va) >> DCACHE_OFFSET_BITS) & (DCACHE_SETS_NUM - 1));
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            ns.rd_valid[w] = line_resp.valid[w];
            ns.rd_tag[w] = line_resp.tag[w];
            ns.rd_pf[w] = arrays.pf_array[sidx][w];
        }
    }

    resp_raw_.mshr_fill = fill_write_.valid || in.mshr2dcache->release_event; // Inform LSU about MSHR fill in the same cycle, so that it can prioritize the waiting load/store to consume the fill data and free up the MSHR entry as soon as possible, improving performance when there are back-to-back misses.
    resp_raw_.mshr_fill_addr =
        fill_write_.valid
            ? get_addr(fill_write_.set_idx, fill_write_.tag, 0)
            : 0;
    if (fill_write_.valid) {
        g_vipt_dc.on_fill_install(static_cast<int>(q.s1s2.fill_write.id),
                                  get_addr(fill_write_.set_idx, fill_write_.tag, 0),
                                  fill_write_.set_idx,
                                  static_cast<uint8_t>(fill_write_.way_idx));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// seq — advance all state on the simulated clock edge.
// ─────────────────────────────────────────────────────────────────────────────
void RealDcache::seq() {
    // 1. Advance pipeline register + apply 1RW utag repair write at clock edge (mutually exclusive with S1/fill/syn).
    if (utag_rep_fire_) {
        Assert(!fill_write_.valid && !syn_inval_.valid && "utag_rep_fire violated 1RW exclusion!");
        arrays.utag_apply_repair(q_.utag_rep.set_idx, q_.utag_rep.way_oh, q_.utag_rep.clr_oh, q_.utag_rep.utag);
        utag_stats_.rep_writes++;
    }
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        d.wb_fwd[i] = wb_fwd_d_[i];
        // A1-v2: Capture C2 DTLB result strictly at C2->C3 FF D-pin (ZERO comb logic after dtlb_s2!)
        S2S3LoadSlot ns = s2s3_d_[i];
        if (ns.valid && !ns.dtlb_ok) {
            ns.dtlb_ok = (in.dtlb_s2 && in.dtlb_s2->tlb_ok[i]);
            ns.pa = (in.dtlb_s2 ? uint64_t(in.dtlb_s2->paddr[i]) : 0ULL);
        }
        d.s2s3[i] = ns;
        if (s1_new_retry_unres_[i]) {
            const bool ok = (in.dtlb_s2 && in.dtlb_s2->tlb_ok[i]);
            d.s1s2.loads[i].valid = static_cast<bool>(d.s1s2.loads[i].valid) && ok;
            d.s1s2.loads[i].pa_known = true;
            d.s1s2.loads[i].addr = (in.dtlb_s2 ? uint64_t(in.dtlb_s2->paddr[i]) : 0ULL);
        }
        if (br_new_retry_unres_[i]) {
            const bool ok = (in.dtlb_s2 && in.dtlb_s2->tlb_ok[i]);
            d.bank_retry.loads[i].valid = static_cast<bool>(d.bank_retry.loads[i].valid) && ok;
            d.bank_retry.loads[i].pa_known = true;
            d.bank_retry.loads[i].addr = (in.dtlb_s2 ? uint64_t(in.dtlb_s2->paddr[i]) : 0ULL);
        }
    }
    d.prev_fill_v = fill_write_.valid;
    d.prev_fill_line = fill_write_.valid ? get_addr(fill_write_.set_idx, fill_write_.tag, 0) : 0ULL;
    swb_.seq_with([&](size_t k, const SwbEntry &, const SwbEntry &nd) {
        if (nd.valid) swb_valid_mask_ |= (1u << k);
        else swb_valid_mask_ &= ~(1u << k);
    });
    q_ = d;
    pmu_dc_ld_hit_q_ = dc_ld_hit_d_;
    pmu_dc_ld_miss_q_ = dc_ld_miss_d_;
    if (g_vipt_dc.enabled) {
        std::memcpy(s1s2_store_dbg_cur_, s1s2_store_dbg_nxt_, sizeof(s1s2_store_dbg_cur_));
        std::memcpy(retry_store_dbg_cur_, retry_store_dbg_nxt_, sizeof(retry_store_dbg_cur_));
    }
    switch (pf_probe_outcome_) {   // EXP-048 diagnostics
    case 1: g_pf_stats.pr_alloc++; break;
    case 2: g_pf_stats.pr_present++; break;
    case 3: g_pf_stats.pr_inflight++; break;
    case 4: g_pf_stats.pr_nomshr++; break;
    }
    pf_probe_outcome_ = 0;
    pf.seq();
    // 2. Pure-FF lookup registers for next cycle:
    //    - find_req[0..NLD-1] / bypass_req[0..NLD-1]: from Cycle-3 s2s3_q (ZERO dtlb_s2!)
    //    - p3_find_req / p3_bypass_req: from Cycle-2 P3 probe (pa_known==1)
    //    - find_req[NLD..] / merge_req[0..]: from Cycle-2 store ports (pa_known==1)
    for (int i = 0; i < LSU_LDU_COUNT; ++i) {
        const S2S3LoadSlot &s3 = q_.s2s3[i];
        if (s3.valid && s3.dtlb_ok && !s3.replayed) {
            const uint8_t vc = static_cast<uint8_t>((s3.va >> 12) & 3u);
            const AddrFields f = decode_vipt(s3.pa, vc);
            s1_q_.bypass_req[i] = BypassReq{.valid = true, .pa_known = true, .addr = s3.pa};
            s1_q_.find_req[i] = MSHRFindReq{.valid = true, .is_prefetch = s3.pf, .pa_known = true, .set_idx = f.set_idx, .tag = f.tag, .vcolor = vc, .utag = s3.utag, .utag_valid = s3.utag_valid};
        } else {
            s1_q_.bypass_req[i] = {};
            s1_q_.find_req[i] = {};
        }
    }
    s1_q_.p3_find_req = p3_find_req_d_;
    s1_q_.p3_bypass_req = p3_bypass_req_d_;
    for (int i = 0; i < DCACHE_STORE_PORTS; ++i) {
        s1_q_.find_req[LSU_LDU_COUNT + i] = out.dcache2mshr->find_req[LSU_LDU_COUNT + i];
        s1_q_.merge_req[i] = out.dcache2wb->merge_req[i];
    }
    std::memcpy(s1_q_.line_read_req, line_read_req_, sizeof(s1_q_.line_read_req));
    s1_q_.fill_out = fill_out_;
    Assert(!(probe_sram_rd_nxt_[0] && (fill_out_.valid || fill_write_.valid)) &&
           "VIPT 1RW Tag SRAM violation on u_tag_fs_sram!");
    for (int sp = 0; sp < kProbePorts - 1; ++sp) {
        Assert(!(probe_sram_rd_nxt_[1 + sp] && (line_read_req_[LSU_LDU_COUNT + sp].valid || fill_write_.valid)) &&
               "VIPT 1RW Tag SRAM violation on u_tag_st_sram!");
    }
    for (int p = 0; p < kProbePorts; ++p) {
        probe_sram_rd_q_[p] = probe_sram_rd_nxt_[p];
        probe_sram_set_q_[p] = probe_sram_set_nxt_[p];
        probe_sram_color_q_[p] = probe_sram_color_nxt_[p];
    }
    for (int i = 0; i < LSU_LDU_COUNT + DCACHE_STORE_PORTS; i++) {
        resp_meta_cur_[i] = resp_meta_nxt_[i];
    }
}

static bool replay_waits_for_mshr_fill(ReplayType replay) {
    return replay == ReplayType::MSHR_HIT || replay == ReplayType::MSHR_FULL;
}

// Stage 2 of the request that stage 1 issued last cycle: the tag / fill array read, the stage-2 logic, the array
// writes, the response to the route block.
void RealDcache::comb_stage2() {
    Dcache_Read(arrays, s1_q_.line_read_req, line_read_resp_, s1_q_.fill_out, fill_in_);
    for (int p = 0; p < kProbePorts; ++p) {
        probe_snap_[p] = {};
        if (probe_sram_rd_q_[p]) {
            probe_snap_[p].valid = true;
            probe_snap_[p].color = probe_sram_color_q_[p];
            probe_snap_[p].set_idx = probe_sram_set_q_[p];
            for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
                probe_snap_[p].way_valid[w] = arrays.valid_array[probe_sram_set_q_[p]][w];
                probe_snap_[p].way_tag[w] = arrays.tag_array[probe_sram_set_q_[p]][w];
            }
        }
    }
    stage2();
    Dcache_Write(arrays, pending_writes_, lru_updates_, fill_write_);
    if (syn_inval_.valid) {
        arrays.valid_array[syn_inval_.set_idx][syn_inval_.way_idx] = false;
        arrays.dirty_array[syn_inval_.set_idx][syn_inval_.way_idx] = false;
        arrays.pf_array[syn_inval_.set_idx][syn_inval_.way_idx] = false;
        arrays.uvalid_array[syn_inval_.set_idx][syn_inval_.way_idx] = false;
    }
    if (fill_write_.valid) {
#ifndef NDEBUG
        // Hard runtime check of VIPT Single-Color Residency Invariant across all 4 color sets
        const uint32_t po_set = fill_write_.set_idx & 0x3Fu;
        int copies = 0;
        for (uint32_t c = 0; c < 4u; ++c) {
            const uint32_t cset = (c << 6) | po_set;
            for (int w = 0; w < DCACHE_WAYS_NUM; ++w) {
                if (arrays.valid_array[cset][w] && arrays.tag_array[cset][w] == fill_write_.tag) {
                    copies++;
                }
            }
        }
        Assert(copies == 1 && "VIPT Single-Color Residency Invariant violated: duplicate physical line across colors!");
#endif
        g_vipt_stats.fills_checked++;
    }
    drive_response();
}

// This cycle's response as the route block sees it (and through it the LSU, the I-cache probe, the PTW): the valid
// stage-2 responses, a response that waits for an MSHR fill arriving now turned into a hit (matched through the
// stage-1 metadata register), and the hidden bank-retry busy bits.
void RealDcache::drive_response() {
    DcacheLsuIO &route = *out.dcache2route;
    route = {};
    fill_store_dirty_ = false;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        if (resp_raw_.resp_ports.load_resps[i].valid) route.resp_ports.load_resps[i] = resp_raw_.resp_ports.load_resps[i];
        if (resp_raw_.s3_resps[i].valid) route.s3_resps[i] = resp_raw_.s3_resps[i];
        route.wb_fwd[i] = q_.wb_fwd[i];
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++)
        if (resp_raw_.resp_ports.store_resps[i].valid) route.resp_ports.store_resps[i] = resp_raw_.resp_ports.store_resps[i];
    if (resp_raw_.mshr_fill) {
        route.mshr_fill = true;
        route.mshr_fill_addr = resp_raw_.mshr_fill_addr;
    }

    // Scheme A: load fr_word same-cycle fill bypass removed from 3c fast data path; keep store fill_store_dirty_ only.
    const MSHRFillReq &fill = in.mshr2dcache->fill_req;
    if (fill.valid) {
        for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
            const StoreResp &resp = route.resp_ports.store_resps[i];
            const RespMeta &meta = resp_meta_cur_[LSU_LDU_COUNT + i];
            if (!resp.valid || !meta.valid || !meta.is_store || !replay_waits_for_mshr_fill(resp.replay) ||
                !cache_line_match(meta.addr, fill.addr))
                continue;
            fill_store_dirty_ = true;
            route.resp_ports.store_resps[i].replay = ReplayType::HIT;
        }
    }

    for (int i = 0; i < LSU_LDU_COUNT; i++) route.load_retry_busy[i] = load_retry_pending(i);
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) route.store_retry_busy[i] = store_retry_pending(i);
    route.dirty_evict_valid = dirty_push_v_;
    route.dirty_evict_addr = dirty_push_addr_;
    route.wb_valid_mask = in.wb2dcache ? in.wb2dcache->wb_valid_mask : 0u;
    if (in.wb2dcache) {
        for (int k = 0; k < DCACHE_WB_ENTRIES; ++k) {
            route.wb_line_addr[k] = in.wb2dcache->wb_line_addr[k];
        }
    }
}

// Stage 1 of this cycle's requests (a port whose response is still held is blocked), and its metadata for the
// response next cycle.
void RealDcache::comb_stage1() {
    bool load_resp_blocked[LSU_LDU_COUNT] = {};
    bool store_resp_blocked[DCACHE_STORE_PORTS] = {};
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        load_resp_blocked[i] = out.dcache2route->resp_ports.load_resps[i].valid;
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
        store_resp_blocked[i] = out.dcache2route->resp_ports.store_resps[i].valid;
    }
    set_hidden_bank_retry_blocked(load_resp_blocked, store_resp_blocked);

    stage1();
    record_metadata();
}

void RealDcache::record_metadata() {
    for (auto &meta : resp_meta_nxt_) {
        meta = {};
    }
    const S1S2Reg &stage1 = d.s1s2;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const auto &load = stage1.loads[i];
        if (!load.valid || !load.pa_known) {
            continue;
        }
        resp_meta_nxt_[i].valid = true;
        resp_meta_nxt_[i].is_store = false;
        resp_meta_nxt_[i].addr = load.addr;
    }
    for (int i = 0; i < DCACHE_STORE_PORTS; i++) {
        const auto &store = stage1.stores[i];
        if (!store.valid) {
            continue;
        }
        const int idx = LSU_LDU_COUNT + i;
        resp_meta_nxt_[idx].valid = true;
        resp_meta_nxt_[idx].is_store = true;
        resp_meta_nxt_[idx].addr = store.addr;
    }
}
