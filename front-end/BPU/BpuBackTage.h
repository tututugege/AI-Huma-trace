#pragma once
// Long-History Exact-Index Backing TAGE (BackTAGE 4t) running in S0-rd -> S1-latch -> S2-pureFF -> S3-patch.
// ZERO impact on S0/S1/S2 bpu_eval critical path!
//
// 12nm PDK 9T HS 1RW RF physical mapping (8 macros total, 100% 1-Bank 1RW Predict-Always-Wins):
//   - 4 tagged tables (L = {80, 180, 360, 700}), 512 sets x 2 ways -> 8 x sm12_hsrf_512x72_wm
//     (12-bit tag + 3-bit cnt + 2-bit useful = 17b/slot x 4 slots = 68b/way <= 72b!)
//   - Shares unified 1024-bit GHR ring in HistRing; folded histories bt_fh[3][4] with lengths {9, 12, 11} (128b)
//   - Policy pol=2: strict history-length / weak-main eligibility + suppress weak u==0 S3 overrides
//   - Training: 1-Bank 1RW Predict-Always-Wins + 4-entry bounded WrBuf FIFO draining on idle S0 cycles (explicit drop counter) + 8-entry FF WRBypass
#include "config.h"
#include <algorithm>
#include <cstdint>
#include <cstring>

namespace bpuf {

constexpr int BT_TN = BPU_BT_TN;              // 4
constexpr int BT_SETS = BPU_BT_SETS;          // 512
constexpr int BT_WAYS = BPU_BT_WAYS;          // 2
constexpr uint32_t BT_MASK = BT_SETS - 1u;
constexpr int BT_FH_K = 2;
constexpr int BT_GHR_LEN[BT_TN] = {80, 180, 320, 480};
constexpr int BT_FH_LEN[BT_FH_K] = {10, 11};  // Coprime-to-3 2-copy FH (FH13: lcm(10,11)=110, 84b in u_rf_rec)
constexpr uint16_t BT_TAG_MASK = (1u << BPU_BT_TAGB) - 1u;  // 0xfffu (12-bit tags)
constexpr int BT_WRB_N = BPU_BT_WRB_N;        // 8
constexpr int BT_WRBUF_N = BPU_BT_WRBUF_N;    // 4
constexpr int BT_URST = 11;

struct BackTageIdx {
  uint32_t w = 0;
  uint16_t idx[BT_TN] = {};
  uint16_t tag[BT_TN] = {};
};

inline BackTageIdx make_btage_index(uint64_t base, const uint16_t fh[BT_FH_K][BT_TN]) {
  BackTageIdx ix{};
  const uint32_t wc = static_cast<uint32_t>(base >> 1);
  ix.w = wc;
  for (int t = 0; t < BT_TN; t++) {
    const uint32_t tf0 = uint32_t(fh[0][t]) & 0x3ffu;
    const uint32_t tf1 = uint32_t(fh[1][t]) & 0x7ffu;
    ix.idx[t] = static_cast<uint16_t>((wc ^ (wc >> 9) ^ (wc >> 18) ^ tf0) & BT_MASK);
    ix.tag[t] = static_cast<uint16_t>((wc ^ (wc >> 11) ^ (tf1 << 1) ^ ((tf1 >> 10) & 1u) ^ (tf0 << 2) ^ (tf0 >> 8)) & BT_TAG_MASK);
  }
  return ix;
}

struct BackTage {
  static constexpr int SLOTS = 4;

  uint16_t tag[BT_TN][SLOTS][BT_WAYS][BT_SETS] = {};
  uint8_t cnt[BT_TN][SLOTS][BT_WAYS][BT_SETS] = {};
  uint8_t useful[BT_TN][SLOTS][BT_WAYS][BT_SETS] = {};
  uint8_t use_alt[16] = {};
  uint8_t lsfr = 8;
  uint32_t reset_cnt = 0;
  uint8_t rst_pend_mask = 0;
  uint16_t rst_row = 0;
  uint8_t rst_sl = 0;

  struct WrbEnt {
    bool valid = false;
    uint8_t sl = 0, way = 0;
    uint16_t idx = 0;
    uint8_t cnt = 0, u = 0;
  };
  WrbEnt wrb[BT_TN][BT_WRB_N]{};
  uint8_t wrb_ptr[BT_TN] = {};

  struct WrTblEnt {
    bool is_alloc = false;
    bool u_only = false;
    uint8_t sl = 0, way = 0;
    uint16_t idx = 0;
    uint16_t tag = 0;
    uint8_t cnt = 0, u = 0;
  };

  // Bounded 4-entry FIFO WrBuf draining on idle S0 cycles (100% 1RW compliant!)
  struct WrBufItem {
    uint8_t wr_mask = 0;
    WrTblEnt ent[BT_TN]{};
  };
  WrBufItem wb_q[BT_WRBUF_N]{};
  uint8_t wb_h = 0, wb_n = 0;

  struct RawSlot {
    uint16_t tag[BT_TN][BT_WAYS] = {};
    uint8_t cnt[BT_TN][BT_WAYS] = {};
    uint8_t useful[BT_TN][BT_WAYS] = {};
  };
  struct Raw {
    bool valid = false;
    RawSlot s[SLOTS];
  };

  // Exact compact u_rec slot metadata (24b/slot x 4 = 96b + 84b ix = 180b total):
  //   hit(1) + pcpn(2) + prov_way(1) + prov_cnt(3) + used(1) + useful[4][2](16) = 24b!
  //   (pred = prov_cnt >= 4; prov_u = useful[pcpn][prov_way]; main_dir = ah_ex_tage_meta.s[sl].pred!)
  struct SlotMeta {
    bool hit = false;
    uint8_t pcpn = 0;       // 2 bits (valid when hit==true)
    uint8_t prov_way = 0;   // 1 bit
    uint8_t prov_cnt = 4;   // 3 bits (pred = prov_cnt >= 4)
    bool used = false;      // 1 bit (whether BackTAGE overrode/fed SC)
    uint8_t useful[BT_TN][BT_WAYS] = {};  // 16 bits
    bool pred() const { return prov_cnt >= 4; }
    uint8_t prov_u() const { return hit ? useful[pcpn][prov_way] : 0; }
  };
  struct Meta {
    bool valid = false;
    BackTageIdx ix{};
    SlotMeta s[SLOTS];
  };

  struct UpdPipe {
    bool valid = false;
    BackTageIdx ix{};
    int slot = 0;
    bool real_dir = false;
    bool final_pred = false;
    bool main_dir = false;
    SlotMeta m{};
  };

  struct WritePlan {
    bool valid = false;
    uint32_t w = 0;
    bool do_ua = false;
    bool ua_alt_ok = false;
    uint8_t sl = 0;
    uint8_t wr_mask = 0;
    WrTblEnt ent[BT_TN]{};
  };

  void init() {
    std::memset(tag, 0, sizeof tag);
    std::memset(cnt, 0, sizeof cnt);
    std::memset(useful, 0, sizeof useful);
    for (int i = 0; i < 16; i++) use_alt[i] = 7;
    lsfr = 8;
    reset_cnt = 0;
    rst_pend_mask = 0;
    rst_row = 0;
    rst_sl = 0;
    for (int t = 0; t < BT_TN; t++) {
      wrb_ptr[t] = 0;
      for (int i = 0; i < BT_WRB_N; i++) wrb[t][i] = WrbEnt{};
    }
    for (auto &w : wb_q) w = WrBufItem{};
    wb_h = wb_n = 0;
  }

  bool wrb_lookup(int t, uint8_t sl, uint8_t way, uint16_t idx, uint8_t &c_out, uint8_t &u_out) const {
    for (int i = 0; i < BT_WRB_N; i++) {
      const auto &e = wrb[t][i];
      if (e.valid && e.sl == sl && e.way == way && e.idx == idx) {
        c_out = e.cnt; u_out = e.u;
        return true;
      }
    }
    return false;
  }
  void wrb_insert(int t, uint8_t sl, uint8_t way, uint16_t idx, uint8_t c, uint8_t u) {
    for (int i = 0; i < BT_WRB_N; i++) {
      auto &e = wrb[t][i];
      if (e.valid && e.sl == sl && e.way == way && e.idx == idx) {
        e.cnt = c; e.u = u; return;
      }
    }
    wrb[t][wrb_ptr[t]] = WrbEnt{true, sl, way, idx, c, u};
    wrb_ptr[t] = static_cast<uint8_t>((wrb_ptr[t] + 1) % BT_WRB_N);
  }

  // S0 synchronous 1RW SRAM read -> pure FF latch in S1 (ZERO bypass mux on SRAM Q!)
  void read_s0(const BackTageIdx &ix, Raw &r) const {
    r = Raw{};
    r.valid = true;
    for (int t = 0; t < BT_TN; t++) {
      const uint16_t ti = ix.idx[t] & BT_MASK;
      for (int sl = 0; sl < SLOTS; sl++) {
        for (int w = 0; w < BT_WAYS; w++) {
          r.s[sl].tag[t][w] = tag[t][sl][w][ti];
          r.s[sl].cnt[t][w] = cnt[t][sl][w][ti];
          r.s[sl].useful[t][w] = useful[t][sl][w][ti];
        }
      }
    }
  }

  // Pure-FF S2 tag-match & pol=2 arbitration against Main ExBlockTage (L={5,11,22,44,89,178})
  bool select_slot(const BackTageIdx &ix, const RawSlot &r,
                   bool main_dir, bool eff_ah_v, uint8_t main_pcpn, uint8_t main_prov_cnt,
                   bool &dir_out, uint8_t &conf_cnt_out, bool &used_out, SlotMeta &sm) const {
    static constexpr int kMainLen[6] = {5, 11, 22, 44, 89, 178};
    sm = SlotMeta{};
    dir_out = main_dir;
    conf_cnt_out = main_prov_cnt;
    used_out = false;

    int hit_t = BT_TN, hit_w = 0;
    for (int t = 0; t < BT_TN; t++) {
      for (int w = 0; w < BT_WAYS; w++) {
        sm.useful[t][w] = r.useful[t][w];
        if (r.tag[t][w] == ix.tag[t]) {
          hit_t = t;
          hit_w = w;
          break;
        }
      }
    }
    if (hit_t >= BT_TN) return false;

    const uint8_t pc = r.cnt[hit_t][hit_w];
    const uint8_t pu = r.useful[hit_t][hit_w];
    const bool bt_dir = (pc >= 4);
    const bool weak = (pc == 3 || pc == 4);

    sm.hit = true;
    sm.pcpn = static_cast<uint8_t>(hit_t);
    sm.prov_way = static_cast<uint8_t>(hit_w);
    sm.prov_cnt = pc;

    const int main_len = (eff_ah_v && main_pcpn < 6) ? kMainLen[main_pcpn] : 0;
    const int bt_len = BT_GHR_LEN[hit_t];
    const bool main_weak = (main_pcpn >= 6) || (main_prov_cnt == 3 || main_prov_cnt == 4);

    // pol=2: strict length / blind / weak-main eligibility, suppress newly-allocated weak u==0 S3 overrides!
    const bool eligible = (!eff_ah_v) || (bt_len >= main_len) || main_weak;
    const bool use_bt = eligible && !(weak && pu == 0);

    if (use_bt) {
      dir_out = bt_dir;
      conf_cnt_out = pc;
      used_out = true;
      sm.used = true;
    }
    return use_bt;
  }

  // Zero-T0-read commit write plan using S2 SlotMeta (from u_rec) + 8-entry FF WRBypass
  void compute_plan(const UpdPipe &u, WritePlan &wp) const {
    wp = WritePlan{};
    if (!u.valid) return;
    wp.valid = true;
    wp.w = u.ix.w;
    wp.sl = static_cast<uint8_t>(u.slot);

    const SlotMeta &m = u.m;
    const int pcpn = m.hit ? int(m.pcpn) : BT_TN;
    const uint8_t pw = m.prov_way;

    if (pcpn < BT_TN) {
      const uint16_t pi = u.ix.idx[pcpn] & BT_MASK;
      uint8_t c = m.prov_cnt, pu = m.prov_u();
      wrb_lookup(pcpn, wp.sl, pw, pi, c, pu);
      const bool pdir = (c >= 4);
      const bool weak = (c == 3 || c == 4);
      if (weak && pdir != u.main_dir) {
        wp.do_ua = true;
        wp.ua_alt_ok = (u.main_dir == u.real_dir);
      }
      const uint8_t nc = u.real_dir ? (c < 7 ? c + 1 : 7) : (c > 0 ? c - 1 : 0);
      const uint8_t nu = (pdir != u.main_dir)
                             ? ((pdir == u.real_dir) ? (pu < 3 ? uint8_t(pu + 1) : 3) : (pu > 0 ? uint8_t(pu - 1) : 0))
                             : pu;
      if (nc != c || nu != pu) {
        wp.wr_mask |= static_cast<uint8_t>(1u << pcpn);
        wp.ent[pcpn] = WrTblEnt{false, false, wp.sl, pw, pi, u.ix.tag[pcpn], nc, nu};
      }
    }

    const bool need_alloc = (u.final_pred != u.real_dir) || (!m.hit && u.main_dir != u.real_dir);
    if (need_alloc && (pcpn == BT_TN || pcpn < BT_TN - 1)) {
      const int start_t = (pcpn == BT_TN) ? 0 : (pcpn + 1);
      int free_t[BT_TN];
      uint8_t free_w[BT_TN];
      int nf = 0;
      uint8_t u_eff[BT_TN][BT_WAYS] = {};
      for (int t = start_t; t < BT_TN; t++) {
        const uint16_t ti = u.ix.idx[t] & BT_MASK;
        int cand_w = -1, nzero = 0;
        for (int w = 0; w < BT_WAYS; w++) {
          uint8_t ut = m.useful[t][w], cd = 0;
          wrb_lookup(t, wp.sl, static_cast<uint8_t>(w), ti, cd, ut);
          u_eff[t][w] = ut;
          if (ut == 0) { nzero++; if (cand_w < 0) cand_w = w; }
        }
        if (nzero > 0) {
          if (nzero == 2) cand_w = (lsfr & 1u);
          free_t[nf] = t;
          free_w[nf] = static_cast<uint8_t>(cand_w);
          nf++;
        }
      }
      if (nf > 0) {
        int pick = 0;
        if (nf > 1 && ((lsfr & 3u) == 0)) pick = 1;
        const int chosen = free_t[pick];
        const uint8_t cw = free_w[pick];
        const uint16_t ci = u.ix.idx[chosen] & BT_MASK;
        wp.wr_mask |= static_cast<uint8_t>(1u << chosen);
        wp.ent[chosen] = WrTblEnt{true, false, wp.sl, cw, ci, u.ix.tag[chosen],
                                  static_cast<uint8_t>(u.real_dir ? 4 : 3), 0};
      } else {
        for (int t = start_t; t < BT_TN; t++) {
          uint8_t dw = (u_eff[t][1] < u_eff[t][0]) ? 1 : 0;
          if (u_eff[t][dw] == 0) dw = static_cast<uint8_t>(1u - dw);
          if (u_eff[t][dw] > 0) {
            const uint16_t ti = u.ix.idx[t] & BT_MASK;
            wp.wr_mask |= static_cast<uint8_t>(1u << t);
            wp.ent[t] = WrTblEnt{false, true, wp.sl, dw, ti, 0, 0, static_cast<uint8_t>(u_eff[t][dw] - 1)};
          }
        }
      }
    }
  }

  void commit_item(const WrBufItem &it) {
    for (int t = 0; t < BT_TN; t++) {
      if (((it.wr_mask >> t) & 1u) == 0) continue;
      const WrTblEnt &we = it.ent[t];
      const uint16_t ti = we.idx & BT_MASK;
      if (we.is_alloc) {
        tag[t][we.sl][we.way][ti] = we.tag;
        cnt[t][we.sl][we.way][ti] = we.cnt;
        useful[t][we.sl][we.way][ti] = we.u;
      } else if (we.u_only) {
        useful[t][we.sl][we.way][ti] = we.u;
      } else {
        cnt[t][we.sl][we.way][ti] = we.cnt;
        useful[t][we.sl][we.way][ti] = we.u;
      }
    }
  }

  // Strict 1-Bank 1RW Predict-Always-Wins + 4-entry bounded WrBuf FIFO draining on idle S0 cycles!
  void apply_plan_1bank(const WritePlan &wp, bool s0_rd_busy,
                        uint64_t &st_enq, uint64_t &st_drop, uint64_t &st_wr) {
    if (wp.valid) {
      if (wp.do_ua) {
        uint8_t &ua = use_alt[(wp.w >> 2) & 15u];
        if (wp.ua_alt_ok) { if (ua > 0) ua--; }
        else { if (ua < 15) ua++; }
      }
      const uint8_t fb = ((lsfr >> 3) ^ (lsfr >> 2)) & 1u;
      lsfr = static_cast<uint8_t>(((lsfr << 1) | fb) & 0xfu);
      if (lsfr == 0) lsfr = 1;
      reset_cnt++;
      if ((reset_cnt & ((1u << BT_URST) - 1u)) == 0) {
        rst_pend_mask = static_cast<uint8_t>((1u << BT_TN) - 1u);
        rst_row = static_cast<uint16_t>((reset_cnt >> BT_URST) & BT_MASK);
        rst_sl = wp.sl;
      }
      // Update FF WRBypass immediately (0 SRAM ports)
      for (int t = 0; t < BT_TN; t++) {
        if (((wp.wr_mask >> t) & 1u) && !wp.ent[t].u_only) {
          wrb_insert(t, wp.ent[t].sl, wp.ent[t].way, wp.ent[t].idx, wp.ent[t].cnt, wp.ent[t].u);
        }
      }
    }

    const bool has_new = wp.valid && (wp.wr_mask != 0);
    bool port_used = s0_rd_busy;

    // Priority 1 (on idle S0): drain oldest WrBuf entry
    if (!port_used && wb_n > 0) {
      commit_item(wb_q[wb_h]);
      wb_h = static_cast<uint8_t>((wb_h + 1u) % BT_WRBUF_N);
      wb_n--;
      port_used = true;
      st_wr++;
    }

    // Priority 2: always enqueue new T2 write into 4-entry WrBuf (zero T2->SRAM same-cycle direct write bypass!)
    if (has_new) {
      st_enq++;
      WrBufItem it{};
      it.wr_mask = wp.wr_mask;
      for (int t = 0; t < BT_TN; t++) it.ent[t] = wp.ent[t];
      if (wb_n < BT_WRBUF_N) {
        wb_q[(wb_h + wb_n) % BT_WRBUF_N] = it;
        wb_n++;
      } else {
        st_drop++;  // Explicitly drop when 4-entry WrBuf is full (0 unmodeled writes!)
      }
    }

    // Priority 3: deferred 1RW useful reset on completely idle S0 cycle
    if (!port_used && rst_pend_mask != 0) {
      for (int t = 0; t < BT_TN; t++) {
        if ((rst_pend_mask >> t) & 1u) {
          for (int w = 0; w < BT_WAYS; w++) useful[t][rst_sl][w][rst_row] &= 1u;
        }
      }
      rst_pend_mask = 0;
    }
  }
};

}  // namespace bpuf
