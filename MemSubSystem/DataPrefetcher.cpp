#include "DataPrefetcher.h"
#include <algorithm>
#include <cstdlib>

extern long long sim_time;

DataPrefetcher::DataPrefetcher()
    : reqq("pf_reqq", 1), stride("pf_stride", PF_TRAIN_PORTS, PF_TRAIN_PORTS) {
  enabled_ = pf::param("ENABLE", 1) != 0;   // default on; PF_ENABLE=0 turns the prefetcher off
  pc_stats_ = std::getenv("PF_STATS") != nullptr;
  const char *k = std::getenv("PF_KIND");   // EXP-048: 0 = h1, 1 = Best-Offset, 2/3 = Berti sw, 4 = Timely-Berti hw
  kind_ = k ? std::atoi(k) : 4;
  if (kind_ == 1) {
    bop_ = new Bop("PF_BOP");
    g_bop_l1 = bop_;
    g_pf_extra_report = []() { if (g_bop_l1) g_bop_l1->print("L1D"); };
  }
  if (kind_ == 4) {
    const char *a = std::getenv("PF_BERTI_HWALLOC");
    if (a) bertihw_.alloc_per_srch = std::max(1, std::atoi(a));
  }
  if (kind_ == 2 || kind_ == 3) {
    auto g = [](const char *n, int d) { const char *v = std::getenv(n); return v ? std::atoi(v) : d; };
    berti_.deg = g("PF_BERTI_DEG", 12);
    berti_.hi = g("PF_BERTI_HI", 65);
    berti_.lo = g("PF_BERTI_LO", 35);
    berti_.alloc_found = g("PF_BERTI_ALLOC", 1) != 0;
    berti_.hw = std::max(1, std::min(BertiPf::HWAYS, g("PF_BERTI_HW", 64)));
    berti_.hdedup = g("PF_BERTI_HDEDUP", 0);
    berti_.late_fix = g("PF_BERTI_LATEFIX", 1) != 0;
    berti_.far_first = g("PF_BERTI_FAR", 0) != 0;
    bappend_ = g("PF_BERTI_APPEND", 0) != 0;
    bramp_ = g("PF_BERTI_RAMP", 0);
    bva_ = g("PF_BERTI_VA", 0) != 0;
    berti_.cross_page = bva_;
    bxlate_ = g("PF_BERTI_XLATE", 1);
    bwalk_ = g("PF_BERTI_WALK", 0) != 0;
    bxport_ = g("PF_BERTI_XPORT", 0) != 0;
    brf_n_ = std::max(0, std::min(256, g("PF_BERTI_RFILT", 64)));
  }
}

void DataPrefetcher::seq() {
  bxlate_used_ = 0;
  if (head_taken) {
    if ((kind_ == 2 || kind_ == 3) && !reqq.front().llc) berti_.pf_issued(reqq.front().line, sim_time);
    reqq.pop();
  }
  head_taken = false;
  if (!enabled_) {
    if (g_l2_ext_pf_in) g_l2_ext_pf_in(false, 0);
    clear_in();
    return;
  }
  if (pc_stats_)
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      const PfAccess &a = acc[i];
      if (a.valid && a.miss) { g_pf_stats.pc_miss[a.pc].first++; g_pf_stats.off_miss[(a.paddr >> 9) & 7]++; }
      if (a.valid && a.pf_hit) { g_pf_stats.pc_miss[a.pc].second++; g_pf_stats.off_pfu[(a.paddr >> 9) & 7]++; }
    }
  if (kind_ == 1) { seq_bop(); return; }
  if (kind_ == 2) { seq_berti(); return; }
  if (kind_ == 4) { seq_berti_hw(); return; }

  // EXP-048 PF_KIND=3: h1 and Berti together (one FIFO push per cycle: h1 stride burst > Berti > h1 LLC next-line)
  if (kind_ == 3 && fill_in.valid) berti_.fill((fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS), fill_in.is_prefetch, sim_time);
  // 1. the stride generator pushes one candidate per cycle (page-limited, de-duplicated against the FIFO)
  bool port_used = false;
  if (gen.valid) {
    port_used = true;
    const uint32_t line = gen.next;
    if ((line >> 6) != (gen.base >> 6)) {          // stay inside the 4 KiB page: no translation is needed
      gen.valid = false;
    } else {
      push_candidate(line, /*llc=*/false);
      gen.pushed++;
      gen.next = (gen.next + uint32_t(gen.stride)) & pf::wmask(PF_LINE_BITS);
      if (--gen.left == 0) gen.valid = false;
    }
  }
  if (kind_ == 3 && !port_used && g_pf_xans_n > 0) {
    port_used = true;
    push_candidate(g_pf_xans[0].line, g_pf_xans[0].llc);
    for (int i = 1; i < g_pf_xans_n; i++) g_pf_xans[i - 1] = g_pf_xans[i];
    g_pf_xans_n--;
  }
  if (kind_ == 3 && !port_used && bn_head < bn_cnt) {
    port_used = true;
    push_candidate(bcand[bn_head].line, bcand[bn_head].llc);
    berti_.st_pushed++;
    bn_head++;
  }
  // 2. the LLC next-line engine uses the FIFO write port only when the stride generator did not
  if (!port_used && gen2.valid) {
    const uint32_t line = gen2.next;
    if ((line >> 6) != (gen2.base >> 6)) {
      gen2.valid = false;
    } else {
      push_candidate(line, /*llc=*/true);
      gen2.next = (gen2.next + 1) & pf::wmask(PF_LINE_BITS);
      if (--gen2.left == 0) gen2.valid = false;
    }
  }
  // 3. training on the events registered in the previous cycle (keeps the prefetcher off the L1D stage-2 path)
  for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) train(q_acc[k]);
  if (kind_ == 3) for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) berti_train(q_acc[k]);

  // 4. input registers: the first PF_TRAIN_PORTS events (in load-port order) that are misses or first uses of prefetched lines
  {
    PfAccess nq[PF_TRAIN_PORTS];
    int taken = 0;
    for (int i = 0; i < LSU_LDU_COUNT; i++) {
      const PfAccess &a = acc[i];
      if (!a.valid || !(a.miss || a.pf_hit)) continue;
      if (taken >= PF_TRAIN_PORTS) continue;
      nq[taken++] = a;
    }
    for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
  }
  clear_in();
  reqq.tick(); stride.tick();
}

void DataPrefetcher::clear_in() {
  for (auto &a : acc) a = PfAccess{};
  fill_in = PfFill{};
  s2_pf_alloc_v = false;
  s2_pf_alloc_line = 0;
}

void DataPrefetcher::seq_bop() {
  if (fill_in.valid) bop_->fill(fill_in.paddr >> 6, fill_in.is_prefetch);
  if (!bop_pend_.empty()) { push_candidate(bop_pend_.front(), /*llc=*/false); bop_pend_.pop_front(); bop_->stats_sent++; }
  for (int k = 0; k < PF_TRAIN_PORTS; k++) {
    if (!q_acc[k].valid) continue;
    bop_->stats_useful += q_acc[k].pf_hit;
    uint32_t out[8];
    const int n = bop_->trigger((q_acc[k].paddr >> 6) & pf::wmask(PF_LINE_BITS), out, 8);
    for (int i = 0; i < n; i++) {
      if (bop_pend_.size() >= 8) bop_pend_.pop_front();
      bop_pend_.push_back(out[i]);
    }
  }
  PfAccess nq[PF_TRAIN_PORTS];
  int taken = 0;
  for (int i = 0; i < LSU_LDU_COUNT; i++) {
    const PfAccess &a = acc[i];
    if (!a.valid || !(a.miss || a.pf_hit) || taken >= PF_TRAIN_PORTS) continue;
    nq[taken++] = a;
  }
  for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
  clear_in();
  reqq.tick(); stride.tick();
}

// Timely-Berti (Unified Far-Berti Prefetcher, PF_KIND=4): exact RTL spec for dcache_pf.sv + dcache_pf_tstride.sv.
void DataPrefetcher::seq_berti_hw() {
  // 0. Forward previous cycle's registered ext_pf output to AXI_L2 (matches posedge clk sampling in l2_cache)
  if (g_l2_ext_pf_in) g_l2_ext_pf_in(ext_pf_r_v_, static_cast<uint64_t>(ext_pf_r_line_) << 6);

  // 1. S4b 2-bank 1RW RF history scan: evaluate previous cycle's RF read pair (S2) & arbitrate next RF read vs write (S1)
  //    Must read hist before step 4 commits hist_we!
  bool pair_ok[2] = {false, false};
  int8_t pair_d[2] = {0, 0};
  const bool prev_rd_v = bertihw_.rd_v;
  const uint8_t prev_rd_step = bertihw_.rd_step;
  const bool prev_rd_last = bertihw_.rd_last;
  const uint32_t prev_scan_pc = bertihw_.scan_ev.pc;
  bertihw_.eval_rf_pair(pair_ok, pair_d);

  const bool trn_v_cur = (bertihw_.trnq_n > 0);
  const bool hist_we = trn_v_cur && bertihw_.will_write_hist(bertihw_.trnq[0].pc, bertihw_.trnq[0].vline);
  const bool srch_stall = bertihw_.srch_pipe.v || bertihw_.tab1a_pipe.v;
  const bool scan_start = !bertihw_.scan_active && !bertihw_.rd_v && !bertihw_.hist1_pipe.v &&
                          !srch_stall && (bertihw_.srchq_n > 0) && !hist_we;
  const bool scan_cont  = bertihw_.scan_active && !hist_we;
  const bool scan_rd_go = scan_start || scan_cont;

  BertiHw::SrchEv next_scan_ev = bertihw_.scan_ev;
  bool next_scan_active = bertihw_.scan_active;
  uint8_t next_scan_step = bertihw_.scan_step;
  bool next_rd_v = false;
  uint8_t next_rd_step = 0;
  bool next_rd_last = false;
  bool next_rd_way_v[2] = {false, false};
  BertiHw::H next_rd_he[2] = {};

  if (scan_start) {
    next_scan_ev = bertihw_.srchq[0];
    for (int i = 1; i < bertihw_.srchq_n; i++) bertihw_.srchq[i - 1] = bertihw_.srchq[i];
    bertihw_.srchq_n--;
    const int s = BertiHw::hset(next_scan_ev.pc);
    next_scan_active = true;
    next_scan_step = 1;
    next_rd_v = true;
    next_rd_step = 0;
    next_rd_last = false;
    next_rd_way_v[0] = ((bertihw_.hist_vm[s] >> 0) & 1u) != 0;
    next_rd_way_v[1] = ((bertihw_.hist_vm[s] >> 1) & 1u) != 0;
    next_rd_he[0] = bertihw_.hist[s][0];
    next_rd_he[1] = bertihw_.hist[s][1];
  } else if (scan_cont) {
    const int s = BertiHw::hset(bertihw_.scan_ev.pc);
    const int w0 = int(bertihw_.scan_step) << 1;
    next_rd_v = true;
    next_rd_step = bertihw_.scan_step;
    next_rd_last = (bertihw_.scan_step == 7);
    next_rd_way_v[0] = ((bertihw_.hist_vm[s] >> w0) & 1u) != 0;
    next_rd_way_v[1] = ((bertihw_.hist_vm[s] >> (w0 + 1)) & 1u) != 0;
    next_rd_he[0] = bertihw_.hist[s][w0];
    next_rd_he[1] = bertihw_.hist[s][w0 + 1];
    if (bertihw_.scan_step == 7) {
      next_scan_active = false;
    } else {
      next_scan_step = uint8_t(bertihw_.scan_step + 1);
    }
  }
  (void)scan_rd_go;

  // 2. Push previous cycle's registered L1 candidate to reqq; arbitrate 3 channels (L1 reqq, L2 ext_pf, xq)
  if (push_r_v_) push_candidate(push_r_line_, /*llc=*/false, push_r_vcolor_, push_r_utag_, push_r_utag_v_);

  // W4-4: 1-cycle registered pf_xans input buffer (xans_r_) -> xa_q_ (matches dcache_pf xans_r_*_q)
  for (int q = 0; q < xans_r_n_; q++) {
    if (xa_cnt_ < 8) xa_q_[xa_cnt_++] = xans_r_[q];
  }
  const bool xa_pop = (xa_cnt_ > 0);
  const PfXAns xa_head = xa_pop ? xa_q_[0] : PfXAns{};
  if (xa_pop) {
    for (int i = 1; i < xa_cnt_; i++) xa_q_[i - 1] = xa_q_[i];
    xa_cnt_--;
  }
  xans_r_n_ = 0;
  for (int q = 0; q < g_pf_xans_n && xans_r_n_ < 4; q++) xans_r_[xans_r_n_++] = g_pf_xans[q];
  g_pf_xans_n = 0;

  const TimelyStrideHw::StreamPeek ts_l1 = tstride_.peek_l1();
  const TimelyStrideHw::StreamPeek ts_l2 = tstride_.peek_l2();
  const BertiHw::GenPeek gp = bertihw_.gen_best;

  // Channel A: L1 reqq (priority: xans[!llc] > ts_l1[sp] > gen[sp & !llc])
  bool next_push_v = false;
  uint32_t next_push_line = 0;
  uint8_t next_push_vcolor = 0;
  uint16_t next_push_utag = 0;
  bool next_push_utag_v = false;
  bool ts_l1_sp_win = false, gen_l1_sp_win = false;
  if (xa_pop && !xa_head.llc) {
    next_push_v = true; next_push_line = xa_head.line; next_push_vcolor = xa_head.vcolor;
    next_push_utag = xa_head.utag; next_push_utag_v = xa_head.utag_valid;
  } else if (ts_l1.v && ts_l1.same_page) {
    next_push_v = true; next_push_line = ts_l1.sp_line; next_push_vcolor = ts_l1.vcolor;
    next_push_utag = dcache_utag_hash10(ts_l1.xp_va, cur_asid); next_push_utag_v = true;
    ts_l1_sp_win = true;
  } else if (gp.v && gp.same_page && !gp.llc) {
    next_push_v = true; next_push_line = gp.sp_line; next_push_vcolor = gp.vcolor;
    next_push_utag = dcache_utag_hash10(gp.xp_va, cur_asid); next_push_utag_v = true;
    gen_l1_sp_win = true;
  }

  // Channel B: L2 direct ext_pf (priority: xans[llc] > ts_l2[sp] > gen[sp & llc], gated by QOPT ext_bp)
  const bool ext_bp = g_l2_ext_pf_full && g_l2_ext_pf_full();
  bool next_ext_v = false;
  uint32_t next_ext_line = 0;
  bool ts_l2_sp_win = false, gen_l2_sp_win = false;
  if (xa_pop && xa_head.llc) {
    next_ext_v = true; next_ext_line = xa_head.line;
  } else if (!ext_bp && ts_l2.v && ts_l2.same_page) {
    next_ext_v = true; next_ext_line = ts_l2.sp_line;
    ts_l2_sp_win = true;
  } else if (!ext_bp && gp.v && gp.same_page && gp.llc) {
    next_ext_v = true; next_ext_line = gp.sp_line;
    gen_l2_sp_win = true;
  }

  // Channel C: Cross-page xq (priority: ts_l1[xp] > gen[xp] > ts_l2[xp, stall if xq_n >= PF_XQ_L2_LIM])
  bool ts_l1_xp_win = false, gen_xp_win = false, ts_l2_xp_win = false;
  if (ts_l1.v && !ts_l1.same_page) {
    g_pf_xq.push({ts_l1.xp_va, false});
    ts_l1_xp_win = true;
  } else if (gp.v && !gp.same_page) {
    g_pf_xq.push({gp.xp_va, gp.llc});
    gen_xp_win = true;
  } else if (ts_l2.v && !ts_l2.same_page) {
    if (g_pf_xq.n < PF_XQ_L2_LIM) {
      g_pf_xq.push({ts_l2.xp_va, true});
      ts_l2_xp_win = true;
    }
  }

  const bool ts_l1_ack = ts_l1_sp_win || ts_l1_xp_win;
  const bool ts_l2_ack = ts_l2_sp_win || ts_l2_xp_win;
  const bool gen_ack   = gen_l1_sp_win || gen_l2_sp_win || gen_xp_win;

  push_r_v_ = next_push_v; push_r_line_ = next_push_line; push_r_llc_ = false; push_r_vcolor_ = next_push_vcolor;
  push_r_utag_ = next_push_utag; push_r_utag_v_ = next_push_utag_v;
  ext_pf_r_v_ = next_ext_v; ext_pf_r_line_ = next_ext_line;

  // 3. Stage F1: pfi/infl fill CAM match (from 1-cycle registered fill_r_q_); W5-D F1->F2 pipeline cut
  const uint32_t fill_pline = fill_r_line_;
  int pfi_fill_idx = fill_r_v_ ? bertihw_.find_pfi(fill_pline) : -1;
  uint32_t pfi_fill_t = (pfi_fill_idx >= 0) ? bertihw_.pfi[pfi_fill_idx].t : 0;
  int infl_fill_idx = (fill_r_v_ && !fill_r_is_pf_) ? bertihw_.find_infl(fill_pline) : -1;
  uint32_t infl_fill_pc = 0, infl_fill_vline = 0, infl_fill_t = 0;
  if (infl_fill_idx >= 0) {
    infl_fill_pc = bertihw_.infl[infl_fill_idx].pc;
    infl_fill_vline = bertihw_.infl[infl_fill_idx].vline;
    infl_fill_t = bertihw_.infl[infl_fill_idx].t;
  }

  const bool infl_fl_any = (infl_fill_idx >= 0);
  // 3b. Stage F2: latency arithmetic, LATEFIX compare, pfl CAM write, srchq push & lat_fb (from f1_*_q_)
  const uint32_t f2_pfi_diff = (f1_cyc_q_ - f1_pfi_t_q_) & BertiHw::CYC_MASK;
  const uint16_t f2_pf_fill_lat = uint16_t(f2_pfi_diff > 4095u ? 4095u : f2_pfi_diff);
  const uint32_t f2_dem_diff = (f1_cyc_q_ - f1_infl_t_q_) & BertiHw::CYC_MASK;
  const uint16_t f2_dem_lat = uint16_t(f2_dem_diff > 4095u ? 4095u : f2_dem_diff);
  const uint16_t f2_fl_lat =
      (f1_pfi_v_q_ && f2_pfi_diff <= 4000u && f2_pf_fill_lat > f2_dem_lat) ? f2_pf_fill_lat : f2_dem_lat;

  int pfl_wr_idx = (f1_pfi_is_pf_q_ && f1_pfi_v_q_) ? bertihw_.find_pfl(f1_pfi_pline_q_) : -1;

  TimelyStrideHw::LatFb next_lat_fb{};
  if (f1_infl_v_q_) {
    bertihw_.push_srch({f1_infl_pc_q_, f1_infl_vline_q_, f1_infl_t_q_, f2_fl_lat});
    next_lat_fb = {true, f1_infl_pc_q_, f2_fl_lat};
  }

  // 4. Pop 1 training event from trnq -> hist + tab trigger + tstride 4-stage step
  int pfl_rd_idx = -1;
  BertiHw::TrnEv trn_ev{};
  bool trig_go = false;
  const bool trn_pop = (bertihw_.trnq_n > 0);
  if (trn_pop) {
    trn_ev = bertihw_.trnq[0];
    for (int i = 1; i < bertihw_.trnq_n; i++) bertihw_.trnq[i - 1] = bertihw_.trnq[i];
    bertihw_.trnq_n--;
    if (trn_ev.miss) {
      const bool have = bertihw_.find_infl(trn_ev.pline, infl_fill_idx) >= 0;
      if (!have) {
        if (infl_fill_idx >= 0) { bertihw_.clr_infl(infl_fill_idx); infl_fill_idx = -1; }
        bertihw_.set_infl(bertihw_.infl_ptr, trn_ev.pline, trn_ev.vline, trn_ev.pc, bertihw_.cyc);
        bertihw_.infl_ptr = (bertihw_.infl_ptr + 1) & (BertiHw::INFL - 1);
      }
    } else {
      const int i = bertihw_.find_pfl(trn_ev.pline);
      if (i >= 0) {
        bertihw_.push_srch({trn_ev.pc, trn_ev.vline, bertihw_.cyc, bertihw_.pfl[i].lat});
        if (!next_lat_fb.v) next_lat_fb = {true, trn_ev.pc, bertihw_.pfl[i].lat};
        pfl_rd_idx = i;
      }
    }
    bertihw_.record_1rw(trn_ev.pc, trn_ev.vline);
    trig_go = bertihw_.start_gen(trn_ev);
  }
  if (infl_fill_idx >= 0) bertihw_.clr_infl(infl_fill_idx);
  bertihw_.step_gen_reg(trig_go, gen_ack);

  // Step TimelyStrideHw (uses registered lat_fb_q_ from previous cycle); skip completely when idle.
  if (trn_pop || tstride_.p1a.v || tstride_.p1.v || tstride_.p2.v || lat_fb_q_.v || ts_l1_ack || ts_l2_ack) {
    tstride_.step(bertihw_.cyc, trn_pop, trn_ev.pc, trn_ev.vline, trn_ev.pline, trn_ev.vaneg,
                  lat_fb_q_, ts_l1_ack, ts_l2_ack);
  }
  lat_fb_q_ = next_lat_fb;

  // Commit pfi (F1) and pfl (F2) updates
  if (pfi_r_v_) bertihw_.pf_issued(pfi_r_line_);
  if (pfi_fill_idx >= 0) bertihw_.clr_pfi(pfi_fill_idx);
  if (f1_pfi_is_pf_q_ && f1_pfi_v_q_) {
    if (pfl_wr_idx >= 0) {
      bertihw_.pfl[pfl_wr_idx].lat = f2_pf_fill_lat;
    } else {
      bertihw_.set_pfl(bertihw_.pfl_ptr, f1_pfi_pline_q_, f2_pf_fill_lat);
      bertihw_.pfl_ptr = (bertihw_.pfl_ptr + 1) & (BertiHw::PFL_N - 1);
    }
  }
  if (pfl_rd_idx >= 0) bertihw_.clr_pfl(pfl_rd_idx);
  f1_infl_v_q_ = infl_fl_any;
  f1_infl_pc_q_ = infl_fill_pc;
  f1_infl_vline_q_ = infl_fill_vline;
  f1_infl_t_q_ = infl_fill_t;
  f1_pfi_v_q_ = (pfi_fill_idx >= 0);
  f1_pfi_is_pf_q_ = fill_r_is_pf_;
  f1_pfi_pline_q_ = fill_pline;
  f1_pfi_t_q_ = pfi_fill_t;
  f1_cyc_q_ = bertihw_.cyc;
  pfi_r_v_ = s2_pf_alloc_v;
  pfi_r_line_ = s2_pf_alloc_line;
  fill_r_v_ = fill_in.valid;
  fill_r_line_ = static_cast<uint32_t>((fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS));
  fill_r_is_pf_ = fill_in.is_prefetch;

  // 4b. Evaluate active pipeline stages lazily (eval_tab_s1a reads tab before commit_tab_s2 writes it), then advance.
  const bool has_srch_pipe = bertihw_.srch_pipe.v;
  BertiHw::TabStage1a next_tab1a;
  if (has_srch_pipe) next_tab1a = bertihw_.eval_tab_s1a(bertihw_.srch_pipe);
  if (bertihw_.tab_pipe.v) bertihw_.commit_tab_s2(bertihw_.tab_pipe);
  if (bertihw_.tab1a_pipe.v) bertihw_.tab_pipe = bertihw_.eval_tab_s1b(bertihw_.tab1a_pipe);
  else bertihw_.tab_pipe.v = false;
  if (has_srch_pipe) bertihw_.tab1a_pipe = next_tab1a;
  else bertihw_.tab1a_pipe.v = false;
  if (bertihw_.hist1_pipe.v) bertihw_.srch_pipe = bertihw_.eval_hist_dedup(bertihw_.hist1_pipe);
  else bertihw_.srch_pipe.v = false;
  // Commit S4b 2-bank 1RW RF scan registers & H1 accumulator (matches dcache_pf_berti_hist.sv posedge)
  bertihw_.scan_ev = next_scan_ev;
  bertihw_.scan_active = next_scan_active;
  bertihw_.scan_step = next_scan_step;
  bertihw_.rd_v = next_rd_v;
  bertihw_.rd_step = next_rd_step;
  bertihw_.rd_last = next_rd_last;
  bertihw_.rd_way_v[0] = next_rd_way_v[0];
  bertihw_.rd_way_v[1] = next_rd_way_v[1];
  bertihw_.rd_he[0] = next_rd_he[0];
  bertihw_.rd_he[1] = next_rd_he[1];
  if (scan_start) {
    bertihw_.hist1_pipe.ok = 0;
  }
  if (prev_rd_v) {
    const int w0 = int(prev_rd_step) << 1;
    if (pair_ok[0]) bertihw_.hist1_pipe.ok |= uint16_t(1u << w0);
    else            bertihw_.hist1_pipe.ok &= uint16_t(~(1u << w0));
    if (pair_ok[1]) bertihw_.hist1_pipe.ok |= uint16_t(1u << (w0 + 1));
    else            bertihw_.hist1_pipe.ok &= uint16_t(~(1u << (w0 + 1)));
    bertihw_.hist1_pipe.d[w0]     = pair_d[0];
    bertihw_.hist1_pipe.d[w0 + 1] = pair_d[1];
    bertihw_.hist1_pipe.v  = prev_rd_last;
    bertihw_.hist1_pipe.pc = prev_scan_pc;
  } else {
    bertihw_.hist1_pipe.v = false;
  }

  // 5. Enqueue up to PF_TRAIN_PORTS new load miss/pf_hit events into trnq
  int taken = 0;
  for (int i = 0; i < LSU_LDU_COUNT && taken < PF_TRAIN_PORTS; i++) {
    const PfAccess &a = acc[i];
    if (!a.valid || !(a.miss || a.pf_hit)) continue;
    if (bertihw_.trnq_n < BertiHw::TRNQ_N) {
      bertihw_.trnq[bertihw_.trnq_n++] = {
        a.pc, uint32_t(a.va >> 6), static_cast<uint32_t>((a.paddr >> 6) & pf::wmask(PF_LINE_BITS)), ((a.va >> 38) & 1ull) != 0, a.miss
      };
    }
    taken++;
  }
  bertihw_.cyc = (bertihw_.cyc + 1u) & BertiHw::CYC_MASK;
  clear_in();
  reqq.tick();
}

void DataPrefetcher::seq_berti() {
  if (fill_in.valid) berti_.fill((fill_in.paddr >> 6) & pf::wmask(PF_LINE_BITS), fill_in.is_prefetch, sim_time);
  if (g_pf_xans_n > 0) {   // EXP-048 XPORT: a translated cross-page candidate takes this cycle's FIFO push
    push_candidate(g_pf_xans[0].line, g_pf_xans[0].llc);
    for (int i = 1; i < g_pf_xans_n; i++) g_pf_xans[i - 1] = g_pf_xans[i];
    g_pf_xans_n--;
  } else if (bn_head < bn_cnt) {
    push_candidate(bcand[bn_head].line, bcand[bn_head].llc);
    berti_.st_pushed++;
    if (brf_n_ > 0) { brf_[brf_ptr_] = bcand[bn_head].line + 1; brf_ptr_ = (brf_ptr_ + 1) % brf_n_; }
    bn_head++;
  }
  for (int k = 0; k < PF_TRAIN_PORTS; k++) if (q_acc[k].valid) berti_train(q_acc[k]);
  PfAccess nq[PF_TRAIN_PORTS];
  int taken = 0;
  for (int i = 0; i < LSU_LDU_COUNT; i++) {
    const PfAccess &a = acc[i];
    if (!a.valid || !(a.miss || a.pf_hit) || taken >= PF_TRAIN_PORTS) continue;
    nq[taken++] = a;
  }
  for (int k = 0; k < PF_TRAIN_PORTS; k++) q_acc[k] = nq[k];
  clear_in();
  reqq.tick(); stride.tick();
}

void DataPrefetcher::berti_train(const PfAccess &a) {
  const uint32_t pline = (a.paddr >> 6) & pf::wmask(PF_LINE_BITS);
  const uint32_t line = bva_ ? uint32_t(a.va >> 6) : pline;   // virtual mode: training/target lines are virtual
  if (a.miss) berti_.miss(a.pc, line, sim_time, pline); else berti_.pf_hit(a.pc, line, sim_time, pline);
  BertiPf::Cand c[64];
  int n = berti_.trigger(a.pc, line, c);
  if (bva_) {
    int m = 0;
    for (int i = 0; i < n; i++) {
      const uint32_t t = c[i].line;
      if ((t >> 6) == (line >> 6)) {
        c[m++] = {((pline >> 6) << 6) | (t & 63u), c[i].llc};
        continue;
      }
      if (bxport_) {
        g_pf_xq.push({(a.va & ~uint64_t(0x3fffffffffull)) | (uint64_t(t) << 6), c[i].llc});
        continue;
      }
      if (bxlate_used_ >= bxlate_) { g_pf_stats.x_port++; continue; }
      bxlate_used_++;
      uint64_t pa = 0;
      const uint64_t tva = (a.va & ~uint64_t(0x3fffffffffull)) | (uint64_t(t) << 6);
      if (g_pf_translate && g_pf_translate(pa, tva)) { g_pf_stats.x_ok++; c[m++] = {static_cast<uint32_t>((pa >> 6) & pf::wmask(PF_LINE_BITS)), c[i].llc}; }
      else { g_pf_stats.x_miss++; if (bwalk_) g_pf_walk.push(tva); }
    }
    n = m;
  }
  if (bramp_ > 0 && a.miss && n > 0) {
    int dmin = 64;
    for (int i = 0; i < n; i++) if (!c[i].llc) { const int d = int(c[i].line - line); if (d > 0 && d < dmin) dmin = d; }
    BertiPf::Cand r[64];
    int m = 0;
    for (int d = 1; d < dmin && d <= bramp_ && m < 64; d++) {
      const uint32_t t = line + uint32_t(d);
      if ((t >> 6) != (line >> 6)) break;
      r[m++] = {t, false};
    }
    for (int i = 0; i < n && m < 64; i++) r[m++] = c[i];
    for (int i = 0; i < m; i++) c[i] = r[i];
    n = m;
  }
  if (brf_n_ > 0) {
    int m = 0;
    for (int i = 0; i < n; i++) {
      bool recent = false;
      for (int j = 0; j < brf_n_ && !recent; j++) recent = brf_[j] == c[i].line + 1;
      if (!recent) c[m++] = c[i]; else st_rfilt_++;
    }
    n = m;
  }
  if (n > 0 && bappend_) {
    const int cap = int(sizeof(bcand) / sizeof(bcand[0]));
    int m = 0;
    BertiPf::Cand t[sizeof(bcand) / sizeof(bcand[0]) + 64];
    for (int i = bn_head; i < bn_cnt; i++) t[m++] = bcand[i];
    for (int i = 0; i < n; i++) {
      bool dup = false;
      for (int j = 0; j < m && !dup; j++) dup = t[j].line == c[i].line;
      if (dup) continue;
      if (m == cap) { for (int j = 1; j < m; j++) t[j - 1] = t[j]; m--; berti_.st_replaced++; }
      t[m++] = c[i];
    }
    for (int i = 0; i < m; i++) bcand[i] = t[i];
    bn_head = 0;
    bn_cnt = m;
  } else if (n > 0) {
    berti_.st_replaced += uint64_t(bn_cnt - bn_head);
    bn_cnt = std::min(n, int(sizeof(bcand) / sizeof(bcand[0])));
    for (int i = 0; i < bn_cnt; i++) bcand[i] = c[i];
    bn_head = 0;
  }
}

void DataPrefetcher::push_candidate(uint32_t line, bool llc, uint8_t vcolor, uint16_t utag, bool utag_v) {
  const bool dup = reqq.contains([&](const PfReqE &x) { return x.line == line; }, PF_LINE_BITS);
  if (dup) { g_pf_stats.q_dup++; return; }
  if (reqq.count() == PF_QUEUE) g_pf_stats.q_full++; else g_pf_stats.q_push++;
  PfReqE e; e.line = line; e.llc = llc; e.vcolor = vcolor & 3u;
  e.utag = utag & static_cast<uint16_t>((1u << DCACHE_UTAG_BITS) - 1u);
  e.utag_v = utag_v ? 1u : 0u;
  reqq.push(e);   // a full queue drops the candidate
}

void DataPrefetcher::start_gen(uint32_t base_line, int32_t stride_lines) {
  gen.valid = true;
  gen.base = base_line;
  gen.stride = stride_lines;
  gen.next = (base_line + uint32_t(stride_lines * PF_DIST)) & pf::wmask(PF_LINE_BITS);
  gen.left = PF_DEGREE;
  gen.pushed = 0;
}

void DataPrefetcher::train(const PfAccess &a) {
  const uint32_t line = (a.paddr >> 6) & pf::wmask(PF_LINE_BITS);
  if (a.miss) {  // LLC engine: the next PF_LLC_LINES lines of every load miss
    gen2.valid = true; gen2.base = line; gen2.next = (line + 1) & pf::wmask(PF_LINE_BITS); gen2.left = PF_LLC_LINES;
  }
  PfStrideE e = stride.rd(0);
  if (!e.valid) {
    PfStrideE n; n.valid = 1; n.last = line; n.stride = 0; n.conf = 0;
    stride.wr(0, n);
    return;
  }
  const int64_t d = pf::sext((line - e.last) & pf::wmask(PF_LINE_BITS), PF_LINE_BITS);
  if (d == 0) return;
  const bool in_range = d >= -(int64_t(1) << (PF_STRIDE_BITS - 1)) && d < (int64_t(1) << (PF_STRIDE_BITS - 1));
  const int64_t cur = pf::sext(e.stride, PF_STRIDE_BITS);
  if (in_range && d == cur) {
    if (e.conf < 3) e.conf++;
  } else if (e.conf > 0) {
    e.conf--;
    if (e.conf == 0 && in_range) e.stride = uint32_t(d) & pf::wmask(PF_STRIDE_BITS);
  } else {
    e.stride = in_range ? (uint32_t(d) & pf::wmask(PF_STRIDE_BITS)) : 0;
  }
  e.last = line;
  stride.wr(0, e);
  const int32_t sv = int32_t(pf::sext(e.stride, PF_STRIDE_BITS));
  if (e.conf >= uint32_t(PF_CONF_THR) && sv != 0) start_gen(line, sv);
}
