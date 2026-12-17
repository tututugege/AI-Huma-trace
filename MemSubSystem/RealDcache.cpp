#include <cstdlib>
#include "RealDcache.h"
#include "BingoHw.h"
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
    q_.bank_retry = {};
    d.bank_retry = {};
    for (int k = 0; k < kMaxSwbEntries; ++k) { q_.swb[k] = {}; d.swb[k] = {}; }
    g_vipt_dc.init_once();
    q_.probe = {};
    d.probe = {};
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
    for (int i = 0; i < LSU_STA_COUNT; i++) {
        bank_retry_store_blocked[i] = false;
    }
    for (auto &entry : fill_req_merge_wires) {
        entry = {};
    }
}

void RealDcache::stage1() {
    const Regs &q = q_;
    d.bank_retry = q.bank_retry;

    auto line_id = [](uint32_t addr) -> uint32_t {
        return addr >> DCACHE_OFFSET_BITS;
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

    bool bank_valid[DCACHE_BANK_NUM] = {};
    uint32_t bank_line_id[DCACHE_BANK_NUM] = {};
    bool bank_from_fillout[DCACHE_BANK_NUM] = {};
    bool s1_rd_bank_busy[8] = {};
    bool fillout_granted = false;
    uint64_t same_line_merge_count = 0;
    uint64_t fillout_bank_conflict_count = 0;

    auto pw_bank_of = [&](const PendingWrite &pw) -> uint32_t {
        if (word_bank) return (static_cast<uint32_t>(pw.word_off) >> 1) & 0x7u;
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

    for (int k = 0; k < kMaxSwbEntries; ++k) d.swb[k] = q.swb[k];
    bool swb_pick_any[8] = {};
    int  swb_pick_idx[8] = {};
    bool st_swb_full = false;
    if (hw_swb) {
        int used_q = 0;
        for (int k = 0; k < swb_cap; ++k) if (q.swb[k].valid) ++used_q;
        int s2_st_cnt = 0;
        for (int i = 0; i < LSU_STA_COUNT; ++i) {
            if (q.s1s2.stores[i].valid && !q.s1s2.stores[i].replayed) ++s2_st_cnt;
        }
        for (int b = 0; b < 8; ++b) {
            for (int k = 0; k < swb_cap; ++k) {
                if (q.swb[k].valid && ((q.swb[k].bank_mask >> b) & 1u)) {
                    swb_pick_any[b] = true;
                    swb_pick_idx[b] = k;
                    break;
                }
            }
        }
        const bool preempt_active = !fill_blocks_banks && (used_q + s2_st_cnt > swb_cap - LSU_STA_COUNT);
        if (preempt_active) {
            for (int b = 0; b < 8; ++b) {
                if (swb_pick_any[b]) {
                    bank_valid[b] = true;
                    bank_line_id[b] = 0xffffffffu;
                }
            }
        }
        int used_after_preempt = 0;
        for (int k = 0; k < swb_cap; ++k) {
            if (!q.swb[k].valid) continue;
            uint8_t rem = q.swb[k].bank_mask;
            if (preempt_active) {
                for (int b = 0; b < 8; ++b) {
                    if (swb_pick_any[b] && swb_pick_idx[b] == k) rem &= static_cast<uint8_t>(~(1u << b));
                }
            }
            if (rem != 0) ++used_after_preempt;
        }
        st_swb_full = (used_after_preempt + s2_st_cnt > swb_cap - LSU_STA_COUNT);
    } else if (dcache_runtime_1rw()) {
        for (int i = 0; i < LSU_STA_COUNT; i++) {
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
        }
    }

    if (d.s1s2.fill_write.valid) {
        for (int i = 0; i < LSU_STA_COUNT; i++) {
            if (!fill_req_merge_wires[i].valid) continue;
            d.s1s2.fill_write.dirty = true;
        }
    } else {
        for (int i = 0; i < LSU_STA_COUNT; i++) {
            Assert(!fill_req_merge_wires[i].valid &&
                   "fill_req_merge_wires fired while d.s1s2.fill_write.valid==false (store data would be lost!)");
        }
    }


    for (auto &r : out.dcache2wb->bypass_req) r.valid = false;
    for (auto &r : out.dcache2wb->merge_req) r.valid = false;
    for (auto &r : out.dcache2mshr->find_req) r.valid = false;
    fill_out_.valid = false;

    for (int i = 0; i < LSU_LDU_COUNT + LSU_STA_COUNT; i++) {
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
            if (!lv && !bank_retry_load_blocked[i] && (q.bank_retry.loads[i].valid || bank_retry_issue_wires.loads[i].valid)) ld_order[n++] = i;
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
        const bool use_new_retry =
            !lsu_req.valid && !retry_blocked && !use_pending_retry &&
            new_retry.valid;
        const bool use_hidden_retry = use_pending_retry || use_new_retry;
        const bool req_valid =
            lsu_req.valid || use_pending_retry || use_new_retry;
        const uint32_t req_addr =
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
        const bool req_tlb_ok =
            lsu_req.valid ? static_cast<bool>(lsu_req.tlb_ok) : true;
        S1S2Reg::LoadSlot &slot = d.s1s2.loads[i];
        slot.pf = false;
        if (use_pending_retry) {
            d.bank_retry.loads[i] = {};
        }
        if (new_retry.valid && !use_new_retry) {
            Assert(!d.bank_retry.loads[i].valid &&
                   "DCache load bank retry latch overflow");
            d.bank_retry.loads[i] = new_retry;
        }
        if (!req_valid){
            slot.valid = false;
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = false;
            slot.tlb_ok = true;
            out.dcache2wb->bypass_req[i].valid = false;
        }
        else{
            // VIPT S1 indexing uses ONLY VA[13:3] (vset=VA[13:6], wbank=VA[5:3]); zero DTLB dependency!
            const uint8_t req_vcolor = static_cast<uint8_t>((req_va >> 12) & 3u);
            AddrFields f_va = {};
            f_va.set_idx = static_cast<uint32_t>((req_va >> DCACHE_OFFSET_BITS) & (DCACHE_SETS_NUM - 1));
            f_va.word_off = static_cast<uint32_t>((req_va >> 2) & (DCACHE_WORD_NUM - 1));
            f_va.bank = (f_va.word_off >> 1) & 0x7u;
            const bool bank_granted = try_grant_bank(f_va, static_cast<uint32_t>(req_va >> DCACHE_OFFSET_BITS));
            slot.valid    = true;
            slot.addr     = req_addr;
            slot.req_id   = req_id;
            slot.pc       = req_pc;
            slot.va       = req_va;
            slot.tlb_ok   = req_tlb_ok;
            slot.replayed  = !bank_granted;
            slot.bank_conflict = !bank_granted;
            slot.perf_replay = use_hidden_retry ? true : lsu_req.replay;
            if (!bank_granted) {
                continue;
            }

            line_read_req_[i].valid = true;
            line_read_req_[i].set_idx = f_va.set_idx;
            line_read_req_[i].word_off = f_va.word_off;
            if (req_tlb_ok) {
                const AddrFields f_pa = decode_vipt(req_addr, req_vcolor);
                out.dcache2wb->bypass_req[i].valid = true;
                out.dcache2wb->bypass_req[i].addr = req_addr;
                out.dcache2mshr->find_req[i] = MSHRFindReq{.valid = true, .is_prefetch = false, .set_idx = f_pa.set_idx, .tag = f_pa.tag, .vcolor = req_vcolor};
            }
        }        
    }

    int st_order[LSU_STA_COUNT];
    {
        int n = 0;
        for (int i = 0; i < LSU_STA_COUNT; i++) {
            if (!in.lsu2dcache->req_ports.store_ports[i].valid && !bank_retry_store_blocked[i] &&
                (q.bank_retry.stores[i].valid || bank_retry_issue_wires.stores[i].valid)) st_order[n++] = i;
        }
        for (int i = 0; i < LSU_STA_COUNT; i++) {
            bool in_first = false;
            for (int k = 0; k < n; k++) in_first |= (st_order[k] == i);
            if (!in_first) st_order[n++] = i;
        }
    }
    for (int oi = 0; oi < LSU_STA_COUNT; oi++) {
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
        const uint32_t req_addr =
            lsu_req.valid ? lsu_req.addr
                          : (use_pending_retry ? pending_retry.addr
                                               : new_retry.addr);
        const uint8_t req_strb =
            lsu_req.valid ? lsu_req.strb
                          : (use_pending_retry ? pending_retry.strb
                                               : new_retry.strb);
        const uint32_t req_id =
            lsu_req.valid ? lsu_req.req_id
                          : (use_pending_retry ? pending_retry.req_id
                                               : new_retry.req_id);
        const bool req_l2_valid =
            lsu_req.valid ? static_cast<bool>(lsu_req.l2_valid)
                          : (use_pending_retry ? static_cast<bool>(pending_retry.l2_valid)
                                               : static_cast<bool>(new_retry.l2_valid));
        const uint8_t req_l2_word =
            lsu_req.valid ? static_cast<uint8_t>(lsu_req.l2_word)
                          : (use_pending_retry ? static_cast<uint8_t>(pending_retry.l2_word)
                                               : static_cast<uint8_t>(new_retry.l2_word));
        const uint8_t req_vcolor =
            lsu_req.valid ? static_cast<uint8_t>(lsu_req.vcolor)
                          : (use_pending_retry ? static_cast<uint8_t>(pending_retry.vcolor)
                                               : static_cast<uint8_t>(new_retry.vcolor));
        const uint64_t req_dbg_data =
            lsu_req.valid ? lsu_req.dbg_data
                          : (use_pending_retry ? pending_retry.dbg_data : new_retry.dbg_data);
        const uint64_t req_dbg_l2_data =
            lsu_req.valid ? lsu_req.dbg_l2_data
                          : (use_pending_retry ? pending_retry.dbg_l2_data : new_retry.dbg_l2_data);
        const uint8_t req_dbg_l2_strb =
            lsu_req.valid ? lsu_req.dbg_l2_strb
                          : (use_pending_retry ? pending_retry.dbg_l2_strb : new_retry.dbg_l2_strb);
        S1S2Reg::StoreSlot &slot = d.s1s2.stores[i];
        int idx       = LSU_LDU_COUNT + i;
        if (use_pending_retry) {
            d.bank_retry.stores[i] = {};
        }
        if (new_retry.valid && !use_new_retry) {
            Assert(!d.bank_retry.stores[i].valid &&
                   "DCache store bank retry latch overflow");
            d.bank_retry.stores[i] = new_retry;
        }
        if(!req_valid){
            slot.valid = false;
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = false;
            slot.l2_valid = false;
            slot.l2_word = 0;
            slot.vcolor = 0;
            slot.dbg_data = 0;
            slot.dbg_l2_data = 0;
            slot.dbg_l2_strb = 0;
            out.dcache2wb->merge_req[i].valid = false;
        }
        else{
            AddrFields f  = decode_vipt(req_addr, req_vcolor);
            const bool bank_granted = !st_swb_full && try_grant_bank(f, line_id(req_addr));
            slot.valid    = true;
            slot.addr     = req_addr;
            slot.strb     = req_strb;
            slot.req_id   = req_id;
            slot.l2_valid = req_l2_valid;
            slot.l2_word  = req_l2_word;
            slot.vcolor   = req_vcolor;
            slot.dbg_data = req_dbg_data;
            slot.dbg_l2_data = req_dbg_l2_data;
            slot.dbg_l2_strb = req_dbg_l2_strb;
            slot.replayed = !bank_granted;
            slot.bank_conflict = !bank_granted;
            slot.perf_replay = use_hidden_retry ? true : lsu_req.replay;
            if (!bank_granted) {
                continue;
            }

            line_read_req_[idx].valid = true;
            line_read_req_[idx].set_idx = f.set_idx;
            line_read_req_[idx].word_off = f.word_off;
            out.dcache2wb->merge_req[i].valid = true;
            out.dcache2wb->merge_req[i].addr = req_addr;

            out.dcache2mshr->find_req[idx] = MSHRFindReq{.valid = true, .is_prefetch = false, .set_idx = f.set_idx, .tag = f.tag, .vcolor = req_vcolor};
        }
    }

    // Prefetch tag probe: lowest priority, rides an idle load port (it competes for the bank like any load).
    if (pf.enabled() && in.lsu2dcache != nullptr && pf.head_valid()) {
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            S1S2Reg::LoadSlot &slot = d.s1s2.loads[i];
            if (slot.valid) continue;                      // port busy with a demand request or a retry
            const uint32_t pf_addr = pf.head_addr();
            const uint8_t pf_vcolor = pf.head_vcolor();
            const AddrFields f = decode_vipt(pf_addr, pf_vcolor);
            if (!try_grant_bank(f, line_id(pf_addr))) break;
            slot.valid = true;
            slot.pf = true;
            slot.pf_llc = pf.head_llc_only();
            slot.addr = pf_addr;
            slot.va = (static_cast<uint64_t>(pf_vcolor) << 12) | (pf_addr & 0xFFFu);
            slot.tlb_ok = true;
            slot.req_id = 1u << 31;                        // not an LSU request
            slot.replayed = false;
            slot.bank_conflict = false;
            slot.perf_replay = true;
            line_read_req_[i].valid = true;
            line_read_req_[i].set_idx = f.set_idx;
            line_read_req_[i].word_off = f.word_off;
            out.dcache2wb->bypass_req[i].valid = true;     // a line still in the write buffer must not be re-read
            out.dcache2wb->bypass_req[i].addr = pf_addr;
            out.dcache2mshr->find_req[i] = MSHRFindReq{.valid = true, .is_prefetch = true, .set_idx = f.set_idx, .tag = f.tag, .vcolor = pf_vcolor};
            pf.head_taken = true;
            break;
        }
    }

    // Hardware SWB next-state update (drain on idle/preempted banks, fill eviction invalidation, S2 store hit enqueue):
    if (hw_swb) {
        for (int b = 0; b < 8; ++b) {
            if (!s1_rd_bank_busy[b] && swb_pick_any[b]) {
                const int k = swb_pick_idx[b];
                d.swb[k].bank_mask &= static_cast<uint8_t>(~(1u << b));
                if (d.swb[k].bank_mask == 0) d.swb[k].valid = false;
                g_vipt_dc.on_swb_drain_bank(k, b);
            }
        }
        if (fill_write_.valid) {
            for (int k = 0; k < swb_cap; ++k) {
                if (d.swb[k].valid && d.swb[k].set_idx == fill_write_.set_idx &&
                    (d.swb[k].way_idx == fill_victim_ || d.swb[k].way_idx == fill_way_tgt_)) {
                    d.swb[k] = {};
                }
            }
        }
        // Dirty synonym eviction merges & clears matching (old_set, old_way) in SWB via fs_evict_out
        if (probe_evict_swb_valid_) {
            for (int k = 0; k < swb_cap; ++k) {
                if (d.swb[k].valid && d.swb[k].set_idx == probe_evict_swb_set_ &&
                    d.swb[k].way_idx == probe_evict_swb_way_) {
                    d.swb[k] = {};
                    g_vipt_stats.syn_swb_merged++;
                }
            }
        }
        for (int i = 0; i < LSU_STA_COUNT; ++i) {
            if (!pending_writes_[i].valid) continue;
            const uint16_t sidx = static_cast<uint16_t>(pending_writes_[i].set_idx);
            const uint8_t way = static_cast<uint8_t>(pending_writes_[i].way_idx);
            uint8_t wmask = static_cast<uint8_t>(1u << ((static_cast<uint32_t>(pending_writes_[i].word_off) >> 1) & 0x7u));
            if (pending_writes_[i].l2_valid) {
                wmask |= static_cast<uint8_t>(1u << (static_cast<uint32_t>(pending_writes_[i].l2_word) & 0x7u));
            }
            bool merged = false;
            int free_slot = -1;
            int target_k = -1;
            for (int k = 0; k < swb_cap; ++k) {
                if (d.swb[k].valid && d.swb[k].set_idx == sidx && d.swb[k].way_idx == way) {
                    d.swb[k].bank_mask |= wmask;
                    merged = true;
                    target_k = k;
                    break;
                }
                if (!d.swb[k].valid && free_slot < 0) free_slot = k;
            }
            if (!merged) {
                Assert(free_slot >= 0 && "DCache SWB overflow (invariant violated)");
                d.swb[free_slot] = SwbEntry{true, sidx, way, wmask};
                target_k = free_slot;
            }
            g_vipt_dc.on_swb_enqueue(target_k, sidx, way,
                                     pending_writes_[i].dbg_addr, pending_writes_[i].dbg_strb,
                                     pending_writes_[i].dbg_data, pending_writes_[i].l2_valid,
                                     static_cast<uint8_t>(pending_writes_[i].l2_word),
                                     pending_writes_[i].dbg_l2_strb, pending_writes_[i].dbg_l2_data);
        }
    } else {
        for (int i = 0; i < LSU_STA_COUNT; ++i) {
            if (!pending_writes_[i].valid) continue;
            g_vipt_dc.on_l1_direct_write(static_cast<uint16_t>(pending_writes_[i].set_idx),
                                         static_cast<uint8_t>(pending_writes_[i].way_idx),
                                         pending_writes_[i].dbg_addr, pending_writes_[i].dbg_strb,
                                         pending_writes_[i].dbg_data, pending_writes_[i].l2_valid,
                                         static_cast<uint8_t>(pending_writes_[i].l2_word),
                                         pending_writes_[i].dbg_l2_strb, pending_writes_[i].dbg_l2_data);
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
                bool port_free[kProbePorts] = {
                    !fill_out_.valid,
                    !line_read_req_[LSU_LDU_COUNT + 0].valid,
                    (LSU_STA_COUNT > 1) ? !line_read_req_[LSU_LDU_COUNT + 1].valid : false
                };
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
            const uint32_t npa = in.mshr2dcache->mshr_line_addr[nid];
            const uint32_t po_set = (npa >> DCACHE_OFFSET_BITS) & 0x3Fu;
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
    for (auto &r : out.dcache2mshr->mshr_req) r.valid = false;
    out.dcache2wb->dirty_info.valid = false;
    out.dcache2mshr->fill_resp = {};
    syn_after_s2_ = q.probe.syn;
    p2_clear_inflight_w_ = 0;
    syn_inval_ = {};
    probe_evict_swb_valid_ = false;
    probe_evict_swb_set_ = 0;
    probe_evict_swb_way_ = 0;
    probe_resp_valid_w_ = false;
    probe_resp_id_w_ = 0;
    bool dirty_push_v = false;
    uint32_t dirty_push_addr = 0;
    dirty_push_v_ = false;
    dirty_push_addr_ = 0;
    
    fill_write_.valid = false;
    fill_victim_ = 0;
    fill_way_tgt_ = 0;
    for(int i=0;i<LSU_LDU_COUNT + LSU_STA_COUNT;i++){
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
                const uint32_t evict_pa = get_addr(q.s1s2.fill_write.set_idx, fill_in_.tag_snap[select_way], 0);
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
                const uint32_t old_pa = get_addr(q.s1s2.fill_write.set_idx, fill_in_.tag_snap[select_way], 0);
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
            pf.fill_in = PfFill{true, get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), q.s1s2.fill_write.is_prefetch};
            out.dcache2mshr->fill_resp.done = true; // Mark the MSHR fill as done to unblock the waiting load/store, even though the line is not yet filled into the cache. This allows the fill to complete and the line to be allocated in cache without waiting for an unnecessary writeback to drain when the evicted line is clean.
            out.dcache2mshr->fill_resp.id = q.s1s2.fill_write.id;
        }
    }

    // Helper: check if physical line (64B-aligned) is in WriteBuffer OR being pushed to WB this cycle
    const WBDcacheIO *wb_in = in.wb2dcache;
    auto wb_has_line = [wb_in, &dirty_push_v, &dirty_push_addr](uint32_t line_pa) -> bool {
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
            const uint32_t ptag = q.probe.syn.pa_line >> 12;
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
                const uint32_t ptag = q.probe.p2.pa_line >> 12;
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
    int pf_slot = -1;
    // ── Load ports ────────────────────────────────────────────────────────────
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        const S1S2Reg::LoadSlot &slot = q.s1s2.loads[i];
        LoadResp &resp = resp_raw_.resp_ports.load_resps[i];
        DcacheLineReadResp &line_resp = line_read_resp_[i];
        resp.valid = false; 
        if (!slot.valid) continue;
        if (slot.pf) { pf_slot = i; continue; }            // handled after the demand requests
        if (!slot.tlb_ok) {
            // Speculative VIPT S1 read whose DTLB missed/faulted/hit MMIO: silently cancel in S2
            g_vipt_stats.tlb_cancel_loads++;
            continue;
        }
        const uint8_t ld_vcolor = static_cast<uint8_t>((slot.va >> 12) & 3u);
        AddrFields f          = decode_vipt(slot.addr, ld_vcolor);
        uint32_t tag_expected = f.tag;

        if(slot.replayed){
            if (slot.bank_conflict && dcache_req_id_is_lsu(slot.req_id) &&
                !q.bank_retry.loads[i].valid) {
                bank_retry_issue_wires.loads[i].valid = true;
                bank_retry_issue_wires.loads[i].addr = slot.addr;
                bank_retry_issue_wires.loads[i].req_id = slot.req_id;
                bank_retry_issue_wires.loads[i].pc = slot.pc;
                bank_retry_issue_wires.loads[i].va = slot.va;

                continue;
            }
            resp.valid  = true;
            resp.retry = true;
            resp.bank_conflict = slot.bank_conflict;
            resp.replay = ReplayType::CONFLICT; // This load has been replayed due to MSHR full or conflict, so replay again to give chance for the MSHR state to be updated and avoid starvation when there are multiple back-to-back misses.
            resp.req_id = slot.req_id;

            continue;
        }
        int hit_way = -1;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++) {
            if (line_resp.valid[w] && line_resp.tag[w] == tag_expected) {
                hit_way = w;
                break;
            }
        }

        
        // Suppress WB bypass when the line is also active in MSHR (dirty synonym draining via WB while MSHR holds newer merged stores)
        const bool ld_wb_byp = in.wb2dcache->bypass_resp[i].valid && !in.mshr2dcache->find_resp[i].valid;
        if (ld_wb_byp) {
            g_vipt_dc.on_load_wb_bypass(slot.addr);
            resp.valid = true;
            resp.req_id = slot.req_id;
            resp.retry = false;
            resp.replay = ReplayType::HIT;
        }else if (hit_way >= 0 ) {
            g_vipt_dc.on_load_l1_hit(slot.addr, f.set_idx, static_cast<uint8_t>(hit_way));
            if (!slot.perf_replay && dcache_req_id_is_lsu(slot.req_id)) {
                g_pf_stats.demand_hit++;
                if (arrays.pf_array[f.set_idx][hit_way]) {        // first use of a prefetched line
                    arrays.pf_array[f.set_idx][hit_way] = false;
                    g_pf_stats.useful++;
                    pf.acc[i] = PfAccess{true, slot.addr, false, true, slot.pc, slot.va};
                }
            }
            // ── Cache Hit ────────────────────────────────────────────────────
            resp.valid  = true;
            resp.replay = ReplayType::HIT;
            resp.req_id = slot.req_id;
            resp.retry = false;
            lru_updates_[i].valid = true;
            lru_updates_[i].set_idx = f.set_idx;
            lru_updates_[i].way = hit_way;
        }
        else {
            if(q.s1s2.icache_req==i){
                // ICache coherent probes are lookup-only: retry while the line is in flight in MSHR or fill pipeline
                // so SMC stores merged into MSHR are never bypassed as misses; otherwise report miss without MSHR alloc.
                const bool fill_same =
                    (q.s1s2.fill_write.valid &&
                     cache_line_match(get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), slot.addr)) ||
                    (in.mshr2dcache->fill_req.valid && cache_line_match(slot.addr, in.mshr2dcache->fill_req.addr));
                resp.valid = true;
                resp.retry = in.mshr2dcache->find_resp[i].valid || fill_same;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;
                continue;
            }
            if (!slot.perf_replay && dcache_req_id_is_lsu(slot.req_id)) {
                g_pf_stats.demand_miss++;
                pf.acc[i] = PfAccess{true, slot.addr, true, false, slot.pc, slot.va};
            }
            if(in.mshr2dcache->find_resp[i].valid){
                resp.valid = true;
                resp.replay = ReplayType::MSHR_HIT;
                resp.req_id = slot.req_id;

            }
            else {
                // Miss with no existing MSHR entry: allocate a new MSHR and replay later when it is ready.
                if(mshr_free_entries == 0){
                    resp.valid = true;
                    resp.replay = ReplayType::MSHR_FULL;
                    resp.req_id = slot.req_id;

                }
                else { // The only free MSHR entry is being allocated by the other load port in the same cycle, so can't accept this new miss
                    const bool is_lsu = l1d_perf_is_lsu_req(slot.req_id);
                    out.dcache2mshr->mshr_req[i] = MSHRReq{.valid = true, .addr = slot.addr, .lsu_origin = is_lsu, .pc_hash = is_lsu ? BingoHw::hash_pc(slot.pc) : uint16_t(0), .vcolor = ld_vcolor};

                    resp.valid = true;
                    resp.replay = ReplayType::MSHR_HIT;
                    resp.req_id = slot.req_id;
                    mshr_free_entries--;

                }
            }
        } 
    }

    // ── Store ports ───────────────────────────────────────────────────────────
    for (int i = 0; i < LSU_STA_COUNT; i++) {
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
                bank_retry_issue_wires.stores[i].strb = slot.strb;
                bank_retry_issue_wires.stores[i].req_id = slot.req_id;
                bank_retry_issue_wires.stores[i].l2_valid = slot.l2_valid;
                bank_retry_issue_wires.stores[i].l2_word = slot.l2_word;
                bank_retry_issue_wires.stores[i].vcolor = slot.vcolor;
                bank_retry_issue_wires.stores[i].dbg_data = slot.dbg_data;
                bank_retry_issue_wires.stores[i].dbg_l2_data = slot.dbg_l2_data;
                bank_retry_issue_wires.stores[i].dbg_l2_strb = slot.dbg_l2_strb;

                continue;
            }
            resp.valid  = true;
            resp.bank_conflict = slot.bank_conflict;
            resp.replay = ReplayType::CONFLICT; // This store has been replayed due to MSHR full or conflict, so replay again to give chance for the MSHR state to be updated and avoid starvation when there are multiple back-to-back misses.
            resp.req_id = slot.req_id;

            continue;
        }        
        const bool syn_blocks_banks_s2 =
            (q.probe.syn.state == SynState::SYN_EVICT_S2) ||
            ((q.probe.syn.state == SynState::SYN_EVICT_S1) && !q.s1s2.fill_write.valid);
        if(!syn_blocks_banks_s2 && cache_line_match(slot.addr,in.mshr2dcache->fill_req.addr)&&in.mshr2dcache->fill_req.valid){ // merge the store into the incoming fill only when S1 will snapshot fill_req (otherwise fall through to MSHR merge)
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
            g_vipt_dc.on_store_oracle(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                      static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                      slot.dbg_l2_strb, slot.dbg_l2_data);
            g_vipt_dc.on_fill_req_merge(fill_req_already_in_s2 && fill_write_.valid,
                                        slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                        static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                        slot.dbg_l2_strb, slot.dbg_l2_data);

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
            if(q.s1s2.fill_write.set_idx == f.set_idx && q.s1s2.fill_write.valid&&fill_write_.way_idx == hit_way){ // hit the line being filled in the same cycle, treat it as a hit and update the pending fill write to avoid a deadlock when MSHR is full
                resp.valid  = true;
                resp.replay = ReplayType::CONFLICT;
                resp.req_id = slot.req_id;

            }
            else{
                resp.valid  = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
                pending_writes_[i] = {
                    true,
                    f.set_idx,
                    hit_way,
                    f.word_off,
                    slot.l2_valid,
                    slot.l2_word
                };
                pending_writes_[i].dbg_addr = slot.addr;
                pending_writes_[i].dbg_strb = static_cast<uint8_t>(slot.strb);
                pending_writes_[i].dbg_data = slot.dbg_data;
                pending_writes_[i].dbg_l2_strb = slot.dbg_l2_strb;
                pending_writes_[i].dbg_l2_data = slot.dbg_l2_data;
                g_vipt_dc.on_store_oracle(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                          static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                          slot.dbg_l2_strb, slot.dbg_l2_data);
                lru_updates_[LSU_LDU_COUNT + i] = {true, f.set_idx, hit_way};
            }
        }
        else {
            // If line is in BOTH WB (dirty old synonym draining) and MSHR, merge into MSHR so younger bytes overlay WB!
            const bool st_wb_mrg = !in.mshr2dcache->find_resp[iidx].valid && in.wb2dcache->merge_resp[i].valid;
            const bool st_wb_busy = !in.mshr2dcache->find_resp[iidx].valid && in.wb2dcache->merge_resp[i].busy;
            if (st_wb_mrg) {
                g_vipt_dc.on_store_oracle(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                          static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                          slot.dbg_l2_strb, slot.dbg_l2_data);
                g_vipt_dc.on_store_wb_merge(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                            static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                            slot.dbg_l2_strb, slot.dbg_l2_data);
                resp.valid = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
            }
            else if (st_wb_busy) {
                resp.valid = true;
                resp.replay = ReplayType::CONFLICT; // The store can proceed but the merge logic is busy, so replay later to give chance for the merge logic to catch up and avoid long latency on the following stores that hit the same line.
                resp.req_id = slot.req_id;

            }
            else if(in.mshr2dcache->find_resp[iidx].valid){
                out.dcache2mshr->mshr_req[iidx] = MSHRReq{.valid = true, .addr = slot.addr, .is_store = true, .lsu_origin = l1d_perf_is_lsu_req(slot.req_id), .vcolor = static_cast<uint8_t>(slot.vcolor)};
                g_vipt_dc.on_store_oracle(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                          static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                          slot.dbg_l2_strb, slot.dbg_l2_data);
                g_vipt_dc.on_mshr_req_store(iidx, slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                            static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                            slot.dbg_l2_strb, slot.dbg_l2_data);
                resp.valid = true;
                resp.replay = ReplayType::HIT;
                resp.req_id = slot.req_id;
            }
            else{
                // Miss with no existing MSHR entry: allocate a new MSHR and replay later when it is ready.
                if(mshr_free_entries == 0){ // No free MSHR entry, or the only free entry is being allocated by the other store port in the same cycle, so can't accept this new miss
                    resp.valid = true;
                    resp.replay = ReplayType::MSHR_FULL; // MSHR full, replay later
                    resp.req_id = slot.req_id;

                }
                else {
                    out.dcache2mshr->mshr_req[iidx] = MSHRReq{.valid = true, .addr = slot.addr, .is_store = true, .lsu_origin = l1d_perf_is_lsu_req(slot.req_id), .vcolor = static_cast<uint8_t>(slot.vcolor)};
                    g_vipt_dc.on_store_oracle(slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                              static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                              slot.dbg_l2_strb, slot.dbg_l2_data);
                    g_vipt_dc.on_mshr_req_store(iidx, slot.addr, static_cast<uint8_t>(slot.strb), slot.dbg_data,
                                                static_cast<bool>(slot.l2_valid), static_cast<uint8_t>(slot.l2_word),
                                                slot.dbg_l2_strb, slot.dbg_l2_data);

                    resp.valid = true;
                    resp.replay = ReplayType::HIT;
                    resp.req_id = slot.req_id;
                    mshr_free_entries--;
                }
            }
        }
    }

    // ── Prefetch probe (lowest priority: after every demand request has taken its MSHR) ──────────
    if (pf_slot >= 0) {
        const S1S2Reg::LoadSlot &slot = q.s1s2.loads[pf_slot];
        const uint8_t pf_vc = static_cast<uint8_t>((slot.va >> 12) & 3u);
        const AddrFields f = decode_vipt(slot.addr, pf_vc);
        const bool pf_llc_only = slot.pf_llc;
        const DcacheLineReadResp &line_resp = line_read_resp_[pf_slot];
        int hit_way = -1;
        for (int w = 0; w < DCACHE_WAYS_NUM; w++)
            if (line_resp.valid[w] && line_resp.tag[w] == f.tag) { hit_way = w; break; }
        const bool fill_same =
            (q.s1s2.fill_write.valid &&
             cache_line_match(get_addr(q.s1s2.fill_write.set_idx, q.s1s2.fill_write.tag, 0), slot.addr)) ||
            (in.mshr2dcache->fill_req.valid && cache_line_match(slot.addr, in.mshr2dcache->fill_req.addr));
        // EXP-048 diagnostics: the outcome of this cycle's probe (counted once in seq)
        pf_probe_outcome_ = (in.wb2dcache->bypass_resp[pf_slot].valid || hit_way >= 0 || fill_same) ? 2
                            : in.mshr2dcache->find_resp[pf_slot].valid ? 3 : mshr_free_entries <= PF_MSHR_RESERVE ? 4 : 1;
        if (in.wb2dcache->bypass_resp[pf_slot].valid || hit_way >= 0 || fill_same || in.mshr2dcache->find_resp[pf_slot].valid ||
            mshr_free_entries <= PF_MSHR_RESERVE) {
            // the line is in the write buffer / the cache / an MSHR, or the MSHRs are reserved for demand misses: the prefetch is dropped
        } else {
            out.dcache2mshr->mshr_req[pf_slot] = MSHRReq{.valid = true, .addr = slot.addr, .is_prefetch = true, .no_fill = pf_llc_only, .vcolor = pf_vc};
            if (!pf_llc_only) {
                pf.s2_pf_alloc_v = true;
                pf.s2_pf_alloc_line = (slot.addr >> 6) & pf::wmask(PF_LINE_BITS);
            }
            mshr_free_entries--;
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
    // 1. Advance pipeline register.
    q_ = d;
    switch (pf_probe_outcome_) {   // EXP-048 diagnostics
    case 1: g_pf_stats.pr_alloc++; break;
    case 2: g_pf_stats.pr_present++; break;
    case 3: g_pf_stats.pr_inflight++; break;
    case 4: g_pf_stats.pr_nomshr++; break;
    }
    pf_probe_outcome_ = 0;
    pf.seq();
    // 2. the stage-1 requests (find / bypass / merge, line reads, fill read) and the response metadata of this cycle
    std::memcpy(s1_q_.find_req, out.dcache2mshr->find_req, sizeof(s1_q_.find_req));
    std::memcpy(s1_q_.bypass_req, out.dcache2wb->bypass_req, sizeof(s1_q_.bypass_req));
    std::memcpy(s1_q_.merge_req, out.dcache2wb->merge_req, sizeof(s1_q_.merge_req));
    std::memcpy(s1_q_.line_read_req, line_read_req_, sizeof(s1_q_.line_read_req));
    s1_q_.fill_out = fill_out_;
    Assert(!(probe_sram_rd_nxt_[0] && (fill_out_.valid || fill_write_.valid)) &&
           "VIPT 1RW Tag SRAM violation on u_tag_fs_sram!");
    Assert(!(probe_sram_rd_nxt_[1] && (line_read_req_[LSU_LDU_COUNT + 0].valid || fill_write_.valid)) &&
           "VIPT 1RW Tag SRAM violation on u_tag_st_sram[0]!");
    Assert(!(probe_sram_rd_nxt_[2] && ((LSU_STA_COUNT > 1 && line_read_req_[LSU_LDU_COUNT + 1].valid) || fill_write_.valid)) &&
           "VIPT 1RW Tag SRAM violation on u_tag_st_sram[1]!");
    for (int p = 0; p < kProbePorts; ++p) {
        probe_sram_rd_q_[p] = probe_sram_rd_nxt_[p];
        probe_sram_set_q_[p] = probe_sram_set_nxt_[p];
        probe_sram_color_q_[p] = probe_sram_color_nxt_[p];
    }
    for (int i = 0; i < LSU_LDU_COUNT + LSU_STA_COUNT; i++) {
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
    }
    if (fill_write_.valid) {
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
    for (int i = 0; i < LSU_LDU_COUNT; i++)
        if (resp_raw_.resp_ports.load_resps[i].valid) route.resp_ports.load_resps[i] = resp_raw_.resp_ports.load_resps[i];
    for (int i = 0; i < LSU_STA_COUNT; i++)
        if (resp_raw_.resp_ports.store_resps[i].valid) route.resp_ports.store_resps[i] = resp_raw_.resp_ports.store_resps[i];
    if (resp_raw_.mshr_fill) {
        route.mshr_fill = true;
        route.mshr_fill_addr = resp_raw_.mshr_fill_addr;
    }

    const MSHRFillReq &fill = in.mshr2dcache->fill_req;
    if (fill.valid) {
        for (int i = 0; i < LSU_LDU_COUNT; i++) {
            const LoadResp &resp = route.resp_ports.load_resps[i];
            const RespMeta &meta = resp_meta_cur_[i];
            if (!resp.valid || !meta.valid || meta.is_store || !replay_waits_for_mshr_fill(resp.replay) ||
                !cache_line_match(meta.addr, fill.addr))
                continue;
            route.resp_ports.load_resps[i].replay = ReplayType::HIT;
        }
        for (int i = 0; i < LSU_STA_COUNT; i++) {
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
    for (int i = 0; i < LSU_STA_COUNT; i++) route.store_retry_busy[i] = store_retry_pending(i);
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
    bool store_resp_blocked[LSU_STA_COUNT] = {};
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
        load_resp_blocked[i] = out.dcache2route->resp_ports.load_resps[i].valid;
    }
    for (int i = 0; i < LSU_STA_COUNT; i++) {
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
        if (!load.valid || !load.tlb_ok) {
            continue;
        }
        resp_meta_nxt_[i].valid = true;
        resp_meta_nxt_[i].is_store = false;
        resp_meta_nxt_[i].addr = load.addr;
    }
    for (int i = 0; i < LSU_STA_COUNT; i++) {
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
