#pragma once
// Runtime-configurable INT PRF write-bank scheduling exploration (branch exp/int-prf-wbank).
// ALL knobs default to 0 (OFF) -> 100% bit-exact to main @ 77ba05e3.
//
// Environment variables:
//   INT_WB_REN_BAL   : 0 = off (single unified FIFO freelist)
//                      1 = 4-bank INT freelist, global round-robin + fallback
//                      2 = 4-bank INT freelist, split ALU/LD round-robin + fallback
//                      3 = 4-bank INT freelist, max-free-bank tie-broken by split ALU/LD RR
//                     11 = single 8-entry pre-interleaved list from 4 bank freelists (0/1/2 pop/bank, B0/B1 CSR/DIV align)
//   INT_WB_IQ_MODE   : 0 = off (unrestricted)
//                      1 = 2+2 half-binding (IQ_INT -> B0/B1, IQ_INT1 -> B2/B3; 3W EXU/bank)
//                      2 = 1:1 full-binding (P0->B0, P1->B1, P2->B2, P3->B3, P4->{B0,B1}, P5->{B2,B3}; 2W EXU/bank)
//                      3 = 1:1 + 1W EXU/bank gate (same as 2 + at most 1 EXU INT write/bank/cycle; 1W EXU/bank)
//   INT_WB_LSU_CAP   : 0 = off (4W LSU/bank)
//                      2 = <= 2W LSU INT/bank (defer overflow to L_WBP, mirroring FP 4B x 2W)
//                      1 = <= 1W LSU INT/bank
//   INT_WB_SHARE_F2I : 0 = off (FP2 F2I has its own dedicated write port)
//                      1 = share LSU INT bank write ports with FP2 F2I (F2I priority, LSU uses remainder)
//   INT_WB_STATS     : 0 = print stats only when any knob != 0; 1 = always print [INT-WBANK] stats
#include "config.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

struct IntWbankCfg {
  int ren_bal = 11;
  int iq_mode = 1;
  int lsu_cap = 2;
  int share_f2i = 1;
  bool stats = false;

  bool any_on() const { return ren_bal != 0 || iq_mode != 0 || lsu_cap != 0 || share_f2i != 0; }

  IntWbankCfg() {
    auto rd = [](const char *name, int def) -> int {
      const char *v = std::getenv(name);
      return v ? std::atoi(v) : def;
    };
    ren_bal = rd("INT_WB_REN_BAL", 11);
    iq_mode = rd("INT_WB_IQ_MODE", 1);
    lsu_cap = rd("INT_WB_LSU_CAP", 2);
    share_f2i = rd("INT_WB_SHARE_F2I", 1);
    stats = (rd("INT_WB_STATS", 0) != 0);
  }
};

inline const IntWbankCfg &int_wbank_exp() {
  static const IntWbankCfg cfg;
  return cfg;
}

struct IntWbankStats {
  uint64_t cycles = 0;
  uint64_t ren_bank_stall = 0;       // Rename stalled due to allowed bank empty while another bank had free regs
  uint64_t isu_p45_wbank_blk = 0;    // Mode 3: P0/P1/P4/P5 1W EXU/bank conflict blocks
  uint64_t lsu_int_l3_defer = 0;     // LSU INT L2b/L3 bank-cap deferrals to L_WBP
  uint64_t lsu_int_wbp_defer = 0;    // LSU INT WBP/SC/AMO bank-cap retries
  uint64_t int_rf_cancel_cyc = 0;    // Cycles with >= 1 INT PRF read-bank cancel
  uint64_t int_rf_cancel_uops = 0;   // Total INT uops cancelled by 4B x 4R read-bank conflict
  uint64_t max_exu_w_hist[8] = {};   // Per-cycle max_b(exu_int_wr[b]) histogram (0..6, 7=7+)
  uint64_t max_lsu_w_hist[6] = {};   // Per-cycle max_b(lsu_int_wr[b]) histogram (0..4, 5=5+)
  uint64_t max_tot_w_hist[12] = {};  // Per-cycle max_b(tot_int_wr[b]) histogram (0..11)
  uint64_t bank_wr_tot[PRF_BANK_NUM] = {};
  uint32_t peak_exu_w = 0;
  uint32_t peak_lsu_w = 0;
  uint32_t peak_tot_w = 0;

  void reset() { std::memset(this, 0, sizeof(*this)); }

  void report() const {
    if (!int_wbank_exp().stats) return;
    const auto &c = int_wbank_exp();
    const double cyc = cycles ? static_cast<double>(cycles) : 1.0;
    const uint64_t exu_ge2 = max_exu_w_hist[2] + max_exu_w_hist[3] + max_exu_w_hist[4] + max_exu_w_hist[5] + max_exu_w_hist[6] + max_exu_w_hist[7];
    const uint64_t exu_ge3 = max_exu_w_hist[3] + max_exu_w_hist[4] + max_exu_w_hist[5] + max_exu_w_hist[6] + max_exu_w_hist[7];
    const uint64_t lsu_ge2 = max_lsu_w_hist[2] + max_lsu_w_hist[3] + max_lsu_w_hist[4] + max_lsu_w_hist[5];
    const uint64_t lsu_ge3 = max_lsu_w_hist[3] + max_lsu_w_hist[4] + max_lsu_w_hist[5];
    uint64_t tot_ge3 = 0, tot_ge4 = 0, tot_ge5 = 0;
    for (int i = 3; i < 12; i++) tot_ge3 += max_tot_w_hist[i];
    for (int i = 4; i < 12; i++) tot_ge4 += max_tot_w_hist[i];
    for (int i = 5; i < 12; i++) tot_ge5 += max_tot_w_hist[i];
    std::printf(
        "[INT-WBANK] cfg(ren=%d,iq=%d,lsu=%d,shf2i=%d) cyc=%llu peak(exu=%u,lsu=%u,tot=%u) "
        "rf_cn_cyc=%llu(%.3f%%) rf_cn_uops=%llu ren_bstall=%llu p45_blk=%llu l3_def=%llu wbp_def=%llu "
        "pct(exu>=2:%.2f%%,exu>=3:%.2f%%,lsu>=2:%.2f%%,lsu>=3:%.2f%%,tot>=3:%.2f%%,tot>=4:%.2f%%,tot>=5:%.2f%%) "
        "banks(%llu,%llu,%llu,%llu)\n",
        c.ren_bal, c.iq_mode, c.lsu_cap, c.share_f2i,
        (unsigned long long)cycles, peak_exu_w, peak_lsu_w, peak_tot_w,
        (unsigned long long)int_rf_cancel_cyc, 100.0 * int_rf_cancel_cyc / cyc,
        (unsigned long long)int_rf_cancel_uops,
        (unsigned long long)ren_bank_stall,
        (unsigned long long)isu_p45_wbank_blk,
        (unsigned long long)lsu_int_l3_defer,
        (unsigned long long)lsu_int_wbp_defer,
        100.0 * exu_ge2 / cyc, 100.0 * exu_ge3 / cyc,
        100.0 * lsu_ge2 / cyc, 100.0 * lsu_ge3 / cyc,
        100.0 * tot_ge3 / cyc, 100.0 * tot_ge4 / cyc, 100.0 * tot_ge5 / cyc,
        (unsigned long long)bank_wr_tot[0], (unsigned long long)bank_wr_tot[1],
        (unsigned long long)bank_wr_tot[2], (unsigned long long)bank_wr_tot[3]);
  }
};

inline IntWbankStats g_int_wbank_stats;
