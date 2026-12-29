#include "Exu.h"
#include "FtqIbuf.h"
#include "Csr.h"
#include "Rob.h"
#include "BackPorts.h"
#include "MsData.h"
#include "util.h"
#include "config.h"
#include "env.h"
#include "IntWbankExp.h"
#include "trace_hook.h"
#include <cstring>

namespace {
// A uop whose branch was squashed by this cycle's mispredict is dead.
inline bool is_br_killed(const ExuInst &uop, const DecBroadcastIO &db) {
  return db.mispred && is_younger_rob(uop->rob_idx, uop->rob_flag, db.redirect_rob_idx, db.redirect_rob_flag);
}

// S6a helpers: narrow-value sign-extension check, 40-bit sign-extension, INT WB value extraction, and ROB age comparison.
inline bool s6a_fits_sext(uint64_t v) {
  const uint64_t upper = v >> (PRF_LO_BITS - 1);
  const uint64_t all_ones = (~0ULL) >> (PRF_LO_BITS - 1);
  return upper == 0ULL || upper == all_ones;
}

inline uint64_t s6a_sext_lo(uint64_t v) {
  constexpr int sh = 64 - PRF_LO_BITS;
  return static_cast<uint64_t>(static_cast<int64_t>(v << sh) >> sh);
}

inline bool s6a_rob_older(uint16_t o_idx, bool o_flag, uint16_t y_idx, bool y_flag) {
  const uint32_t o_tag = (static_cast<uint32_t>(o_flag) << ROB_IDX_WIDTH) | o_idx;
  const uint32_t y_tag = (static_cast<uint32_t>(y_flag) << ROB_IDX_WIDTH) | y_idx;
  const uint32_t gap = (y_tag - o_tag) & ((1u << (ROB_IDX_WIDTH + 1)) - 1u);
  return ((gap >> ROB_IDX_WIDTH) == 0u) && ((gap & (ROB_NUM - 1u)) != 0u);
}

inline uint64_t s6a_extract_int_wb_val(const Uop &u) {
  const uint32_t preg = u->dest_preg;
  if (preg == 0 || preg >= static_cast<uint32_t>(PRF_NUM)) return 0ULL;
  if (msd::live(preg)) return static_cast<uint64_t>(msd::view(preg).v);
  if (u.op == UOP_CSR || u.op == UOP_JUMP) return static_cast<uint64_t>(u.result);
  if (u.op == UOP_LOAD && (u.is_mmio || u->is_atomic)) return static_cast<uint64_t>(u.result);
  if (const tb::Fact *f = tbhook::fact_by_rob(u->rob_idx)) {
    if (f->rd_valid && !f->rd_is_fp) return static_cast<uint64_t>(f->rd_value);
    if (u->is_atomic && f->has_mem_write) return static_cast<uint64_t>(f->mem_old);
  }
  return static_cast<uint64_t>(u.result);
}

// The issue ports whose uop needs the instruction PC from the FTQ: Ports 4 and 5 (BRU and src1_is_pc ALU uops).
inline bool needs_ftq_pc(int p, const Uop &uop) {
  if (p < IQ_BR_PORT_BASE || p >= IQ_BR_PORT_BASE + BRU_NUM) return false;
  const uint64_t bit = 1ULL << uop.op;
  return ((bit & OP_MASK_ALU) && uop->src1_is_pc) || (bit & OP_MASK_BR);
}
}  // namespace

Exu::Exu(SimContext *ctx) : ctx(ctx) {}

// Functional units are created per issue port, in write-back priority order (MUL first).
void Exu::init() {
  struct Spec { FuKind kind; uint64_t mask; };
  static const Spec kSpecs[] = {{FuKind::MUL, OP_MASK_MUL}, {FuKind::DIV, OP_MASK_DIV},
                                {FuKind::AGU, OP_MASK_LD | OP_MASK_STA}, {FuKind::SDU, OP_MASK_STD},
                                {FuKind::BRU, OP_MASK_BR},
                                {FuKind::I2F, OP_MASK_I2F},   // integer -> FP: ahead of the ALU, which would otherwise starve it (write-back priority = this order)
                                {FuKind::ALU, OP_MASK_ALU}, {FuKind::CSR, OP_MASK_CSR},
                                {FuKind::FMA, OP_MASK_FMA}, {FuKind::FDIV, OP_MASK_FDIV}, {FuKind::FMISC, OP_MASK_FMISC}};
  int agu = 0, sdu = 0;
  q_ = {};
  for (int b = 0; b < PRF_BANK_NUM; b++) {
    for (int h = 0; h < PRF_HI_LOCAL_NUM; h++) q_.loc_free[b][h] = true;
  }
  for (int h = 0; h < PRF_HI_SHARED_NUM; h++) q_.sh_free[h] = true;
  q_.hi_free_cnt = PRF_HI_REACH_NUM;
  div_fu_idx = -1;
  active_pipe_iter_mask_ = 0;
  units.clear();
  for (int i = 0; i < ISSUE_WIDTH; i++) {
    port_slot_valid[i] = false;
    port_fus[i].clear();
    port_fu_mask[i] = 0;
    for (const Spec &spec : kSpecs) {
      if (!(GLOBAL_ISSUE_PORT_CONFIG[i].support_mask & spec.mask)) continue;
      FuUnit u;
      u.kind = spec.kind;
      u.mode = fu_mode(spec.kind);
      u.port = i;
      u.support_mask = spec.mask;
      if (spec.kind == FuKind::AGU) u.lsu_agu_port = agu++;
      if (spec.kind == FuKind::SDU) u.lsu_sdu_port = sdu++;
      if (spec.kind == FuKind::DIV) div_fu_idx = static_cast<int>(units.size());
      if (u.mode == FuMode::PIPE) {
        u.depth = fu_pipe_latency(spec.kind);
        u.ring.resize(u.depth);
      }
      port_fus[i].push_back(static_cast<int>(units.size()));
      port_fu_mask[i] |= 1ULL << units.size();
      units.push_back(std::move(u));
    }
  }
  Assert(static_cast<int>(units.size()) == TOTAL_FU_COUNT && TOTAL_FU_COUNT <= 64);
}

// S6a: pure-FF hybrid Hi pool reachable-free count -> Rename, and WB-stage Hi-pool overflow detection -> ROB flush_self.
void Exu::comb_hi_state() {
  const Regs &q = q_;
  out.prf2ren.hi_free_cnt = q.hi_free_cnt;
  out.prf2rob.hi_ovf_vio = {};
  if (q.rob_flush_q) return;

  const bool mispred = static_cast<bool>(in.dec_bcast->mispred);
  const uint32_t redir_idx = in.dec_bcast->redirect_rob_idx;
  const uint32_t redir_flag = in.dec_bcast->redirect_rob_flag;

  int loc_cap[PRF_BANK_NUM] = {};
  for (int b = 0; b < PRF_BANK_NUM; b++) {
    int fc = 0;
    for (int h = 0; h < PRF_HI_LOCAL_NUM; h++) fc += q.loc_free[b][h] ? 1 : 0;
    loc_cap[b] = (fc < PRF_HI_BWR_PORTS) ? fc : PRF_HI_BWR_PORTS;
  }
  int sh_fc = 0;
  for (int h = 0; h < PRF_HI_SHARED_NUM; h++) sh_fc += q.sh_free[h] ? 1 : 0;
  const int sh_cap = (sh_fc < PRF_HI_SWR_PORTS) ? sh_fc : PRF_HI_SWR_PORTS;

  bool wide_req[INT_WB_LANES] = {};
  bool loc_granted[INT_WB_LANES] = {};
  int loc_used[PRF_BANK_NUM] = {};
  for (int l = 0; l < INT_WB_LANES; l++) {
    const auto &w = q.wb_pipe_q[l];
    if (!w.wen || !w.is_wide || w.preg == 0 || w.preg >= PRF_NUM) continue;
    if (mispred && is_younger_rob(w.rob_idx, w.rob_flag, redir_idx, redir_flag)) continue;
    wide_req[l] = true;
    const int b = w.preg & (PRF_BANK_NUM - 1);
    if (loc_used[b] < loc_cap[b]) {
      loc_used[b]++;
      loc_granted[l] = true;
    }
  }

  int sh_used = 0;
  bool any_ovf = false;
  uint16_t best_idx = 0;
  bool best_flag = false;
  for (int l = 0; l < INT_WB_LANES; l++) {
    if (!wide_req[l] || loc_granted[l]) continue;
    if (sh_used < sh_cap) {
      sh_used++;
    } else {
      const auto &w = q.wb_pipe_q[l];
      if (!any_ovf || s6a_rob_older(w.rob_idx, w.rob_flag, best_idx, best_flag)) {
        any_ovf = true;
        best_idx = w.rob_idx;
        best_flag = w.rob_flag;
      }
    }
  }
  if (any_ovf) {
    out.prf2rob.hi_ovf_vio.valid = true;
    out.prf2rob.hi_ovf_vio.rob_idx = best_idx;
    out.prf2rob.hi_ovf_vio.rob_flag = best_flag;
  }
}

// Default (idle) outputs.
void Exu::begin_cycle() {
  for (int i = 0; i < ROB_WB_WIDTH; i++) out.exu2rob.entry[i].valid = false;
  for (int i = 0; i < LSU_STA_COUNT; i++) out.exu2rob.vio_req[i] = {};
  out.exe2iss.div_wb_in2 = false;
  out.exe2iss.div_wake_valid = false;
  out.exe2iss.div_wake_preg = 0;
  out.exe2iss.inflight_loads = 0;
  out.exe2iss.rf_cancel_mask = 0;
  for (auto &w : wb_exu_cur_) w = {};
  for (auto &w : wb_fp_exu_cur_) w = {};
  fdiv_byp_cur_ = {};
  for (int i = 0; i < LSU_AGU_COUNT; i++) out.exe2lsu.agu_req[i].valid = out.exe2lsu.agu_req[i].raw = false;
  for (int i = 0; i < LSU_SDU_COUNT; i++) out.exe2lsu.sdu_req[i].valid = false;
  out.exu2id.mispred = false;
  out.exu2id.redirect_pc = 0;
  out.exu2id.redirect_rob_idx = 0;
  out.exu2id.redirect_rob_flag = 0;
  out.exu2id.ftq_idx = 0;
  out.exu2id.ftq_off = 0;
  out.exu2id.br_type = 0;
  out.exu2id.br_taken = false;
}

// Reserve port 1 write-back two cycles before DIV finishes (ISS -> RR -> EX) and wake consumers one cycle before completion.
void Exu::ready() {
  out.exe2iss.div_wb_in2 = false;
  out.exe2iss.div_wake_valid = false;
  out.exe2iss.div_wake_preg = 0;
  if (!in.rob_bcast->flush && div_fu_idx >= 0) {
    const FuUnit &f = units[div_fu_idx];
    if (f.busy && f.done == sim_time + 1 && f.cur.dest_en) {
      out.exe2iss.div_wake_valid = true;
      out.exe2iss.div_wake_preg = f.cur->dest_preg;
    }
    if (f.busy && f.done == sim_time + 2) {
      out.exe2iss.div_wb_in2 = true;
    }
  }
  int inflight = 0;
  for (int p = IQ_AGU_PORT_BASE; p < IQ_AGU_PORT_BASE + LSU_AGU_COUNT; p++)
    if (q_.rr_q.iss_entry[p].valid && q_.rr_q.iss_entry[p].uop.op == UOP_LOAD) inflight++;
  for (int a = 0; a < LSU_AGU_COUNT; a++)
    if (out.exe2lsu.agu_req[a].valid && out.exe2lsu.agu_req[a].uop.op == UOP_LOAD) inflight++;
  out.exe2iss.inflight_loads = inflight;

  // RR-stage 4-Bank x 4R/bank INT PRF bank arbitration (pure FF inputs: rr_q + wb_pipe_q; Wave 4E Rec-F).
  // Fixed static priority order: Port 4/5 (BRU+ALU) first, then Port 0..3 (ALU), Port 6..10 (AGU), Port 11 (STD0), Port 12 (STD1 / STD0 AMO src1).
  // Low-depth dedup (17 comps total, max 4-way OR): same-uop src1==src2 on ALU/BRU (r=0..11, 0 cross-uop CAM),
  // plus intra-group dedup within AGU (r=12..16, 10 comps, max 4-way OR) and STD (r=17..18, 1 comp).
  uint32_t rf_cn = 0;
  if (!in.rob_bcast->flush) {
    struct RfReq {
      bool valid;
      int owner_port;
      uint16_t preg;
    };
    static constexpr int N_INT_RD = 19;
    static_assert(ALU_NUM == 6 && LSU_AGU_COUNT == 5 && LSU_SDU_COUNT == 2 && IQ_ALU_PORT_BASE == 0 &&
                  IQ_AGU_PORT_BASE == 6 && IQ_STD_PORT_BASE == 11,
                  "PRF bank arb requestor map expects 6 ALU + 5 AGU + 2 STD ports");
    static constexpr int kPrfWords = (PRF_NUM + 63) / 64;
    uint64_t wb_mask[kPrfWords] = {};
    for (int l = 0; l < INT_WB_LANES; l++) {
      if (q_.wb_pipe_q[l].wen && q_.wb_pipe_q[l].preg < PRF_NUM) {
        const uint16_t p = q_.wb_pipe_q[l].preg;
        wb_mask[p >> 6] |= 1ULL << (p & 63);
      }
    }
    auto wb_hits = [&](uint16_t preg) -> bool {
      return (wb_mask[preg >> 6] >> (preg & 63)) & 1ULL;
    };
    auto mk_req = [&](int p, int s) -> RfReq {
      const auto &re = q_.rr_q.iss_entry[p];
      if (!re.valid) return {false, p, 0};
      const UopS &us = *re.uop.operator->();
      const bool src_en = (s == 0) ? static_cast<bool>(us.src1_en) : static_cast<bool>(us.src2_en);
      if (!src_en) return {false, p, 0};
      const uint16_t preg = static_cast<uint16_t>((s == 0) ? us.src1_preg : us.src2_preg);
      const bool exu_byp = (s == 0) ? ((re.src_byp & 1u) != 0) : ((re.src_byp & 2u) != 0);
      const bool lsu_byp = (s == 0) ? ((re.src_byp & 4u) != 0) : ((re.src_byp & 8u) != 0);
      const bool req = preg != 0 && preg < PRF_NUM && !exu_byp && !lsu_byp && !wb_hits(preg);
      return {req, p, preg};
    };
    static constexpr int ALU_PRIO[ALU_NUM] = {4, 5, 0, 1, 2, 3};
    RfReq reqs[N_INT_RD];
    int n = 0;
    for (int k = 0; k < ALU_NUM; k++) {
      reqs[n++] = mk_req(ALU_PRIO[k], 0);
      reqs[n++] = mk_req(ALU_PRIO[k], 1);
    }
    for (int a = 0; a < LSU_AGU_COUNT; a++) reqs[n++] = mk_req(IQ_AGU_PORT_BASE + a, 0);
    reqs[n++] = mk_req(IQ_STD_PORT_BASE, 1);
    reqs[n++] = mk_req(IQ_STD_PORT_BASE + 1, 1);
    Assert(n == N_INT_RD);

    // Partitioned low-depth dedup groups:
    //   r = 0..11 (ALU/BRU): same-uop pairs {2k, 2k+1} only (0 cross-uop CAM)
    //   r = 12..16 (AGU 0..4): single 5-req group (10 comps, max 4-way OR; collapses sp/base reads)
    //   r = 17..18 (STD 0..1): single 2-req group (1 comp)
    auto dup_group = [](int r) -> int {
      if (r < 2 * ALU_NUM) return r / 2;
      if (r < 2 * ALU_NUM + LSU_AGU_COUNT) return ALU_NUM;
      return ALU_NUM + 1;
    };

    int n_granted[PRF_BANK_NUM] = {};
    bool granted[N_INT_RD] = {};
    for (int r = 0; r < N_INT_RD; r++) {
      if (!reqs[r].valid) continue;
      const int g = dup_group(r);
      bool is_dup = false;
      bool dup_granted = false;
      for (int j = 0; j < r; j++) {
        if (reqs[j].valid && dup_group(j) == g && reqs[j].preg == reqs[r].preg) {
          is_dup = true;
          dup_granted = granted[j];
          break;
        }
      }
      const int b = reqs[r].preg & (PRF_BANK_NUM - 1);
      bool hit = false;
      if (is_dup) {
        hit = dup_granted;
      } else if (n_granted[b] < PRF_BANK_RD_PORTS) {
        n_granted[b]++;
        hit = true;
      }
      granted[r] = hit;
      if (!hit) {
        Assert(q_.rr_q.iss_entry[reqs[r].owner_port].rf_park && "PRF bank cancel on non-parked uop");
        rf_cn |= (1u << reqs[r].owner_port);
      }
    }
    if (rf_cn != 0 && int_wbank_exp().stats) {
      g_int_wbank_stats.int_rf_cancel_cyc++;
      g_int_wbank_stats.int_rf_cancel_uops += static_cast<uint64_t>(__builtin_popcount(rf_cn));
    }

    // EXP-121 flagship: 2-Bank x 4R/bank FP PRF bank arbitration (10R: dead Port 15 fsrc3 pruned; zero collector
    // since K=4 >= 3). Cycle-equivalent to ISS pre-arbitration registered into iss_rr_reg:
    //   - Fixed static priority: FP0 (src1,src2,src3) > FP1 (src1,src2,src3) > FP2 (src1,src2) > STD0 (src2) > STD1 (src2)
    //   - Bypass-before-bank-arb: WB-stage (wb_fp_pipe_q) + L1-LSU live bypass (src_byp[4:2]) + FDIV live bypass
    //   - Same-uop dedup only (7 comparators total: 3 in FP0, 3 in FP1, 1 in FP2; zero cross-uop CAM)
    {
      struct FpRfReq {
        bool need_rf;
        int owner_port;
        int uop_grp;    // 0:FP0, 1:FP1, 2:FP2, 3:STD0, 4:STD1
        uint16_t preg;  // 0..FPRF_NUM-1 (offset from FP_TAG_BASE)
      };
      static constexpr int N_FP_RD = 10;
      static_assert(GLOBAL_IQ_CONFIG[IQ_FP].port_num == 3 && LSU_SDU_COUNT == 2 &&
                    IQ_FP_PORT_BASE == 13 && IQ_STD_PORT_BASE == 11,
                    "FP PRF 10R bank arb requestor map expects 3 FP (FP2 has no fsrc3) + 2 STD ports");
      Assert(!(q_.rr_q.iss_entry[IQ_FP_PORT_BASE + 2].valid && q_.rr_q.iss_entry[IQ_FP_PORT_BASE + 2].uop->src3_en) &&
             "Port 15 (FP2 = FDIV|FMISC) must never read fsrc3");
      static constexpr int kFprfWords = (FPRF_NUM + 63) / 64;
      uint64_t fp_wb_mask[kFprfWords] = {};
      for (int l = 0; l < FP_WB_LANES; l++) {
        if (q_.wb_fp_pipe_q[l].wen && q_.wb_fp_pipe_q[l].preg >= FP_TAG_BASE &&
            q_.wb_fp_pipe_q[l].preg < TAG_NUM) {
          const uint16_t fp = static_cast<uint16_t>(q_.wb_fp_pipe_q[l].preg - FP_TAG_BASE);
          fp_wb_mask[fp >> 6] |= 1ULL << (fp & 63);
        }
      }
      auto fp_wb_hits = [&](uint16_t fp_idx) -> bool {
        return ((fp_wb_mask[fp_idx >> 6] >> (fp_idx & 63)) & 1ULL) != 0;
      };
      const bool has_fdiv_byp = fdiv_byp_cur_.wen && fdiv_byp_cur_.preg >= FP_TAG_BASE && fdiv_byp_cur_.preg < TAG_NUM;
      const uint16_t fdiv_byp_fp = has_fdiv_byp ? static_cast<uint16_t>(fdiv_byp_cur_.preg - FP_TAG_BASE) : 0;

      auto mk_fp_req = [&](int p, int grp, int s) -> FpRfReq {
        const auto &re = q_.rr_q.iss_entry[p];
        if (!re.valid) return {false, p, grp, 0};
        const UopS &us = *re.uop.operator->();
        bool en = false;
        uint32_t raw_preg = 0;
        bool lsu_byp = false;
        if (s == 0) {
          en = static_cast<bool>(us.src1_en) && static_cast<bool>(us.src1_fp);
          raw_preg = us.src1_preg;
          lsu_byp = (re.src_byp & 4u) != 0;
        } else if (s == 1) {
          en = static_cast<bool>(us.src2_en) && static_cast<bool>(us.src2_fp);
          raw_preg = us.src2_preg;
          lsu_byp = (re.src_byp & 8u) != 0;
        } else {
          en = static_cast<bool>(us.src3_en);
          raw_preg = us.src3_preg;
          lsu_byp = (re.src_byp & 16u) != 0;
        }
        if (!en || raw_preg < FP_TAG_BASE || raw_preg >= TAG_NUM) return {false, p, grp, 0};
        const uint16_t fp = static_cast<uint16_t>(raw_preg - FP_TAG_BASE);
        const bool bypassed = fp_wb_hits(fp) || lsu_byp || (has_fdiv_byp && fp == fdiv_byp_fp);
        return {!bypassed, p, grp, fp};
      };

      FpRfReq fpreqs[N_FP_RD];
      int fn = 0;
      for (int fi = 0; fi < 2; fi++) {
        const int p = IQ_FP_PORT_BASE + fi;
        fpreqs[fn++] = mk_fp_req(p, fi, 0);
        fpreqs[fn++] = mk_fp_req(p, fi, 1);
        fpreqs[fn++] = mk_fp_req(p, fi, 2);
      }
      fpreqs[fn++] = mk_fp_req(IQ_FP_PORT_BASE + 2, 2, 0);
      fpreqs[fn++] = mk_fp_req(IQ_FP_PORT_BASE + 2, 2, 1);
      fpreqs[fn++] = mk_fp_req(IQ_STD_PORT_BASE, 3, 1);
      fpreqs[fn++] = mk_fp_req(IQ_STD_PORT_BASE + 1, 4, 1);
      Assert(fn == N_FP_RD);

      int fp_n_granted[FPRF_RD_BANK_NUM] = {};
      bool fp_granted[N_FP_RD] = {};
      for (int r = 0; r < N_FP_RD; r++) {
        if (!fpreqs[r].need_rf) continue;
        bool is_dup = false;
        bool dup_granted = false;
        for (int j = 0; j < r; j++) {
          if (fpreqs[j].need_rf && fpreqs[j].uop_grp == fpreqs[r].uop_grp && fpreqs[j].preg == fpreqs[r].preg) {
            is_dup = true;
            dup_granted = fp_granted[j];
            break;
          }
        }
        const int b = fpreqs[r].preg & (FPRF_RD_BANK_NUM - 1);
        bool hit = false;
        if (is_dup) {
          hit = dup_granted;
        } else if (fp_n_granted[b] < FPRF_RD_BANK_PORTS) {
          fp_n_granted[b]++;
          hit = true;
        }
        fp_granted[r] = hit;
        if (!hit) {
          Assert(q_.rr_q.iss_entry[fpreqs[r].owner_port].rf_park && "FP PRF bank cancel on non-parked uop");
          rf_cn |= (1u << fpreqs[r].owner_port);
        }
      }
      Assert((rf_cn & (1u << IQ_FP_PORT_BASE)) == 0 && "FP0 (r=0..2) must never suffer 2Bx4R bank cancel");
    }
  }
  out.exe2iss.rf_cancel_mask = rf_cn;
}

// The CSR uop sitting in port 0's issue slot drives the CSR file's read/write request.
// The clock edge: the load write-back register; RR advances into the per-port EX slots (dropping cancelled L1-spec ops),
// and newly issued ops enter RR; a flush empties both.
void Exu::seq() {
  // the write-back register: loads that complete this cycle and were not woken early by the LSU
  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++) {
    const auto &e = in.lsu2exe->wb_req[i];
    LoadWake &l = q_.lwake_r[i];
    l.valid = !in.rob_bcast->flush && e.valid && !is_br_killed(e.uop, (*in.dec_bcast)) && e.uop.dest_en &&
              !e.uop.early_woken;
    if (!l.valid) continue;
    l.preg = e.uop->dest_preg;
    l.rob_idx = e.uop->rob_idx;
    l.rob_flag = e.uop->rob_flag;
  }
  // 1-cycle register for LSU -> ROB completion reports (matches exu_ctrl_wb_rob)
  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++) {
    const auto &e = in.lsu2exe->wb_req[i];
    q_.lsu_ld_rob_q[i].valid = !in.rob_bcast->flush && e.valid && !is_br_killed(e.uop, (*in.dec_bcast));
    if (q_.lsu_ld_rob_q[i].valid) q_.lsu_ld_rob_q[i].uop = e.uop;
  }
  for (int i = 0; i < LSU_STA_COUNT; i++) {
    const auto &s = in.lsu2exe->sta_wb_req[i];
    q_.lsu_sta_rob_q[i].valid = !in.rob_bcast->flush && s.valid && !is_br_killed(s.uop, (*in.dec_bcast));
    if (q_.lsu_sta_rob_q[i].valid) q_.lsu_sta_rob_q[i].uop = s.uop;
    const auto &v = in.lsu2exe->vio_req[i];
    q_.lsu_vio_rob_q[i].valid = !in.rob_bcast->flush && v.valid &&
        !(in.dec_bcast->mispred && is_younger_rob(v.rob_idx, v.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag));
    q_.lsu_vio_rob_q[i].rob_idx = v.rob_idx;
    q_.lsu_vio_rob_q[i].rob_flag = v.rob_flag;
  }
  // S6a: update hybrid 4B x 20 Local + 12 Shared = 92-entry Hi pool state (exact 1-to-1 match with RTL prf_regfile):
  //   1) promote committed speculative slots via rob_head_tag_q;
  //   2) squash speculative slots on rob_flush_q (keeping committing flushing head if rob_flush_keep_head_q) or dec_bcast->mispred;
  //   3) free committed old_dest_preg Hi slots via Ren's pure-FF reclaim_q (in.ren2prf);
  //   4) allocate local slots (up to PRF_HI_BWR_PORTS/bank, low-lane priority), then spill remaining wide lanes into shared pool
  //      (up to PRF_HI_SWR_PORTS, low-lane priority), from pre-update free masks (disjoint from same-cycle frees).
  {
    const bool flush_q = q_.rob_flush_q;
    const bool mispred = static_cast<bool>(in.dec_bcast->mispred);
    const uint32_t redir_idx = in.dec_bcast->redirect_rob_idx;
    const uint32_t redir_flag = in.dec_bcast->redirect_rob_flag;
    const uint16_t rob_head_idx = static_cast<uint16_t>(rob->q().c_head);
    const bool rob_head_flag = rob->q().c_hflag;

    bool old_loc_free[PRF_BANK_NUM][PRF_HI_LOCAL_NUM];
    bool old_sh_free[PRF_HI_SHARED_NUM];
    std::memcpy(old_loc_free, q_.loc_free, sizeof(old_loc_free));
    std::memcpy(old_sh_free, q_.sh_free, sizeof(old_sh_free));

    auto step_slot = [&](bool old_f, bool &f_ref, bool &spec_ref, uint16_t ridx, bool rflag) {
      if (old_f || !spec_ref) return;
      if (flush_q) {
        const bool keep_head = q_.rob_flush_keep_head_q &&
                               (ridx == q_.rob_flush_head_idx_q) &&
                               (rflag == q_.rob_flush_head_flag_q);
        if (keep_head) {
          spec_ref = false;
        } else {
          f_ref = true;
          spec_ref = false;
        }
      } else if (mispred && is_younger_rob(ridx, rflag, redir_idx, redir_flag)) {
        f_ref = true;
        spec_ref = false;
      } else if (s6a_rob_older(ridx, rflag, rob_head_idx, rob_head_flag)) {
        spec_ref = false;
      }
    };

    // (1) & (2): commit promotion & mispred / global flush squash on speculative slots
    for (int b = 0; b < PRF_BANK_NUM; b++) {
      for (int h = 0; h < PRF_HI_LOCAL_NUM; h++) {
        step_slot(old_loc_free[b][h], q_.loc_free[b][h], q_.loc_spec[b][h], q_.loc_rob_idx[b][h], q_.loc_rob_flag[b][h]);
      }
    }
    for (int h = 0; h < PRF_HI_SHARED_NUM; h++) {
      step_slot(old_sh_free[h], q_.sh_free[h], q_.sh_spec[h], q_.sh_rob_idx[h], q_.sh_rob_flag[h]);
    }

    // (3): architectural old_dest_preg reclaim from Ren (runs even during flush_q, matching Ren::reclaim_q)
    for (int c = 0; c < COMMIT_WIDTH; c++) {
      if (!in.ren2prf->reclaim_valid[c]) continue;
      const uint32_t rp = in.ren2prf->reclaim_preg[c];
      if (rp == 0 || rp >= static_cast<uint32_t>(PRF_NUM)) continue;
      if (q_.hi_meta_valid[rp]) {
        const uint8_t idx = q_.hi_meta_idx[rp];
        const int bk = static_cast<int>(rp & (PRF_BANK_NUM - 1));
        if (idx < PRF_HI_LOCAL_NUM) {
          Assert(!old_loc_free[bk][idx] && !q_.loc_spec[bk][idx] && "S6a: invalid/double/spec local Hi reclaim");
          q_.loc_free[bk][idx] = true;
        } else {
          const int sh_i = idx - PRF_HI_LOCAL_NUM;
          Assert(sh_i < PRF_HI_SHARED_NUM && !old_sh_free[sh_i] && !q_.sh_spec[sh_i] && "S6a: invalid/double/spec shared Hi reclaim");
          q_.sh_free[sh_i] = true;
        }
      }
    }

    // (4): WB-stage allocation & narrow/overflow metadata update (from pre-update free masks)
    // Slot selection uses parallel LSB (k=0) + MSB (k=1) pick on free masks (0-XOR in RTL, identical free count).
    if (!flush_q) {
      bool surv[INT_WB_LANES] = {};
      bool loc_granted[INT_WB_LANES] = {};
      int loc_alloc_cnt[PRF_BANK_NUM] = {};
      int loc_lo[PRF_BANK_NUM] = {};
      int loc_hi[PRF_BANK_NUM];
      for (int b = 0; b < PRF_BANK_NUM; b++) loc_hi[b] = PRF_HI_LOCAL_NUM - 1;
      for (int l = 0; l < INT_WB_LANES; l++) {
        const auto &w = q_.wb_pipe_q[l];
        if (!w.wen || w.preg == 0 || w.preg >= PRF_NUM) continue;
        if (mispred && is_younger_rob(w.rob_idx, w.rob_flag, redir_idx, redir_flag)) continue;
        surv[l] = true;
        if (!w.is_wide) {
          q_.hi_meta_valid[w.preg] = false;
          q_.hi_meta_idx[w.preg] = 0;
          continue;
        }
        const int b = w.preg & (PRF_BANK_NUM - 1);
        int pick = -1;
        if (loc_alloc_cnt[b] == 0) {
          while (loc_lo[b] < PRF_HI_LOCAL_NUM && !old_loc_free[b][loc_lo[b]]) loc_lo[b]++;
          if (loc_lo[b] < PRF_HI_LOCAL_NUM) {
            pick = loc_lo[b]++;
            loc_alloc_cnt[b]++;
          }
        } else if (loc_alloc_cnt[b] < PRF_HI_BWR_PORTS) {
          while (loc_hi[b] >= loc_lo[b] && !old_loc_free[b][loc_hi[b]]) loc_hi[b]--;
          if (loc_hi[b] >= loc_lo[b]) {
            pick = loc_hi[b]--;
            loc_alloc_cnt[b]++;
          }
        }
        if (pick >= 0) {
          loc_granted[l] = true;
          q_.loc_free[b][pick] = false;
          q_.loc_spec[b][pick] = true;
          q_.loc_rob_idx[b][pick] = w.rob_idx;
          q_.loc_rob_flag[b][pick] = w.rob_flag;
          q_.hi_meta_valid[w.preg] = true;
          q_.hi_meta_idx[w.preg] = static_cast<uint8_t>(pick);
        }
      }

      int sh_alloc_cnt = 0;
      int sh_lo = 0;
      int sh_hi = PRF_HI_SHARED_NUM - 1;
      for (int l = 0; l < INT_WB_LANES; l++) {
        if (!surv[l] || !q_.wb_pipe_q[l].is_wide || loc_granted[l]) continue;
        const auto &w = q_.wb_pipe_q[l];
        int pick = -1;
        if (sh_alloc_cnt == 0) {
          while (sh_lo < PRF_HI_SHARED_NUM && !old_sh_free[sh_lo]) sh_lo++;
          if (sh_lo < PRF_HI_SHARED_NUM) {
            pick = sh_lo++;
            sh_alloc_cnt++;
          }
        } else if (sh_alloc_cnt < PRF_HI_SWR_PORTS) {
          while (sh_hi >= sh_lo && !old_sh_free[sh_hi]) sh_hi--;
          if (sh_hi >= sh_lo) {
            pick = sh_hi--;
            sh_alloc_cnt++;
          }
        }
        if (pick >= 0) {
          q_.sh_free[pick] = false;
          q_.sh_spec[pick] = true;
          q_.sh_rob_idx[pick] = w.rob_idx;
          q_.sh_rob_flag[pick] = w.rob_flag;
          q_.hi_meta_valid[w.preg] = true;
          q_.hi_meta_idx[w.preg] = static_cast<uint8_t>(PRF_HI_LOCAL_NUM + pick);
        } else {
          // Hi-pool overflowed: Lo-only sign-extended value stored; flush_self already sent via comb_hi_state.
          q_.hi_meta_valid[w.preg] = false;
          q_.hi_meta_idx[w.preg] = 0;
          const uint64_t trunc_v = s6a_sext_lo(w.val);
          if (trunc_v != w.val) {
            msd::set_taint(w.preg, true, static_cast<xlen_t>(trunc_v), 0, /*keep_clean=*/true);
            msd::taint[w.preg].pwhen = static_cast<long long>(sim_time) + 1;
          }
        }
      }
    }

    // Registered conservative throttle count from pre-update free masks (matches RTL hi_low_q/hi_ge_q from loc_free_q/sh_free_q)
    int min_loc_fc = PRF_HI_LOCAL_NUM;
    for (int b = 0; b < PRF_BANK_NUM; b++) {
      int fc = 0;
      for (int h = 0; h < PRF_HI_LOCAL_NUM; h++) fc += old_loc_free[b][h] ? 1 : 0;
      if (fc < min_loc_fc) min_loc_fc = fc;
    }
    int sh_fc = 0;
    for (int h = 0; h < PRF_HI_SHARED_NUM; h++) sh_fc += old_sh_free[h] ? 1 : 0;
    q_.hi_free_cnt = min_loc_fc + sh_fc;

    // Latch FLUSH_REG mirror for next cycle's comb_hi_state / seq (exact match to back_top FLUSH_REG)
    const auto &rbc = rob->out.rob_bcast;
    q_.rob_flush_q = static_cast<bool>(rbc.flush);
    q_.rob_flush_keep_head_q = rbc.flush && !rbc.exception && !rbc.interrupt && !rbc.flush_self;
    q_.rob_flush_head_idx_q = rob_head_idx;
    q_.rob_flush_head_flag_q = rob_head_flag;
  }

  // INT WB pipeline register (matches rtl prf_wb_pipe INT_WL = ALU_NUM + LSU_LOAD_WB_WIDTH + 1 lanes)
  for (int k = 0; k < ALU_NUM; k++) {
    q_.wb_pipe_q[k] = in.rob_bcast->flush ? WbPipeEntry{} : wb_exu_cur_[k];
  }
  for (int k = 0; k < LSU_LOAD_WB_WIDTH; k++) {
    const auto &e = in.lsu2exe->wb_req[k];
    const bool wen = !in.rob_bcast->flush && e.valid && e.uop.dest_en && !is_br_killed(e.uop, (*in.dec_bcast));
    const uint16_t preg = static_cast<uint16_t>(wen ? e.uop->dest_preg : 0);
    const uint64_t val = (wen && preg != 0 && preg < PRF_NUM) ? s6a_extract_int_wb_val(e.uop) : 0ULL;
    const bool wide = wen && preg != 0 && preg < PRF_NUM && !s6a_fits_sext(val);
    q_.wb_pipe_q[ALU_NUM + k] = {wen, preg, wide, static_cast<uint16_t>(e.uop->rob_idx), static_cast<bool>(e.uop->rob_flag), val};
  }
  q_.wb_pipe_q[ALU_NUM + LSU_LOAD_WB_WIDTH] = in.rob_bcast->flush ? WbPipeEntry{} : wb_exu_cur_[ALU_NUM];
  // INT write-bank instrumentation & invariant verification
  {
    const auto &wcfg = int_wbank_exp();
    if (wcfg.stats || wcfg.any_on()) {
      uint32_t exu_b[PRF_BANK_NUM] = {}, lsu_b[PRF_BANK_NUM] = {}, f2i_b[PRF_BANK_NUM] = {};
      for (int l = 0; l < INT_WB_LANES; l++) {
        const auto &w = q_.wb_pipe_q[l];
        if (!w.wen || w.preg == 0 || w.preg >= PRF_NUM) continue;
        const int b = w.preg & (PRF_BANK_NUM - 1);
        g_int_wbank_stats.bank_wr_tot[b]++;
        if (l < ALU_NUM) {
          exu_b[b]++;
          if (wcfg.ren_bal > 0) {
            if (wcfg.iq_mode == 1) {
              if (l == 0 || l == 1 || l == 4) Assert((b == 0 || b == 1) && "INT 2+2: IQ_INT wrote bank 2/3");
              else Assert((b == 2 || b == 3) && "INT 2+2: IQ_INT1 wrote bank 0/1");
            } else if (wcfg.iq_mode >= 2) {
              if (l < 4) Assert(b == l && "INT 1:1: ALU port wrote wrong bank");
              else if (l == 4) Assert((b == 0 || b == 1) && "INT 1:1: Port 4 wrote bank 2/3");
              else Assert((b == 2 || b == 3) && "INT 1:1: Port 5 wrote bank 0/1");
            }
          }
        } else if (l < ALU_NUM + LSU_LOAD_WB_WIDTH) {
          lsu_b[b]++;
        } else {
          f2i_b[b]++;
        }
      }
      uint32_t mx_exu = 0, mx_lsu = 0, mx_tot = 0;
      for (int b = 0; b < PRF_BANK_NUM; b++) {
        const uint32_t lsu_eff = lsu_b[b] + (wcfg.share_f2i ? f2i_b[b] : 0u);
        const uint32_t tot_b = exu_b[b] + lsu_b[b] + f2i_b[b];
        if (exu_b[b] > mx_exu) mx_exu = exu_b[b];
        if (lsu_eff > mx_lsu) mx_lsu = lsu_eff;
        if (tot_b > mx_tot) mx_tot = tot_b;
        if (wcfg.ren_bal > 0) {
          if (wcfg.iq_mode == 1) Assert(exu_b[b] <= 3 && "INT 2+2: EXU bank writes > 3");
          else if (wcfg.iq_mode == 2) Assert(exu_b[b] <= 2 && "INT 1:1: EXU bank writes > 2");
          else if (wcfg.iq_mode == 3) Assert(exu_b[b] <= 1 && "INT 1:1+1W: EXU bank writes > 1");
        }
        if (wcfg.lsu_cap > 0) {
          Assert(int(lsu_eff) <= wcfg.lsu_cap && "INT LSU per-bank write-port cap exceeded");
        }
      }
      g_int_wbank_stats.cycles++;
      g_int_wbank_stats.max_exu_w_hist[mx_exu < 7 ? mx_exu : 7]++;
      g_int_wbank_stats.max_lsu_w_hist[mx_lsu < 5 ? mx_lsu : 5]++;
      g_int_wbank_stats.max_tot_w_hist[mx_tot < 11 ? mx_tot : 11]++;
      if (mx_exu > g_int_wbank_stats.peak_exu_w) g_int_wbank_stats.peak_exu_w = mx_exu;
      if (mx_lsu > g_int_wbank_stats.peak_lsu_w) g_int_wbank_stats.peak_lsu_w = mx_lsu;
      if (mx_tot > g_int_wbank_stats.peak_tot_w) g_int_wbank_stats.peak_tot_w = mx_tot;
    }
  }
  // FP WB pipeline register (5 FPU/I2F ports + 4 LSU LD ports) + 4B x 2W_sh_2fpu write-port invariant checks
  int fp_wr_fpu = 0, fp_wr_ld = 0;
  int fp_wr_bank[FPRF_WR_BANK_NUM] = {};
  for (int k = 0; k < FP_EXU_WB_LANES; k++) {
    q_.wb_fp_pipe_q[k] = in.rob_bcast->flush ? WbPipeEntry{} : wb_fp_exu_cur_[k];
    if (q_.wb_fp_pipe_q[k].wen && q_.wb_fp_pipe_q[k].preg >= FP_TAG_BASE) {
      fp_wr_fpu++;
      fp_wr_bank[(q_.wb_fp_pipe_q[k].preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1)]++;
    }
  }
  for (int k = 0; k < LSU_LOAD_WB_WIDTH; k++) {
    const auto &e = in.lsu2exe->wb_req[k];
    const bool wen = !in.rob_bcast->flush && e.valid && e.uop.dest_en && !is_br_killed(e.uop, (*in.dec_bcast)) &&
                     e.uop->dest_preg >= FP_TAG_BASE;
    q_.wb_fp_pipe_q[FP_EXU_WB_LANES + k] = {wen, static_cast<uint16_t>(wen ? e.uop->dest_preg : 0)};
    if (wen) {
      fp_wr_ld++;
      fp_wr_bank[(e.uop->dest_preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1)]++;
    }
  }
  Assert(fp_wr_fpu <= FPRF_FPU_WR_PORTS && "FP PRF FPU write-port limit exceeded");
  Assert(fp_wr_ld <= LSU_LOAD_WB_WIDTH && "FP PRF LD write-port limit exceeded");
  for (int b = 0; b < FPRF_WR_BANK_NUM; b++) {
    Assert(fp_wr_bank[b] <= FPRF_WR_BANK_PORTS && "FP PRF per-bank write-port limit exceeded");
  }
  (void)fp_wr_fpu;
  (void)fp_wr_ld;
  (void)fp_wr_bank;
  if (in.rob_bcast->flush) {
    for (int p = 0; p < ISSUE_WIDTH; p++) port_slot_valid[p] = false;
    q_.rr_q = {};
    return;
  }
  uint8_t cn_mask = 0;
  for (int k = 0; k < LSU_LOAD_WB_WIDTH; k++)
    if (in.lsu_awake->cancel[k].valid) cn_mask |= static_cast<uint8_t>(1u << k);
  // Stage 1: RR -> EX per-port input register (dropping L1-spec cancelled, PRF bank-cancelled, or branch-killed ops)
  for (int p = 0; p < ISSUE_WIDTH; p++) {
    port_slot_valid[p] = false;
    const auto &re = q_.rr_q.iss_entry[p];
    if (!re.valid || (re.spec_mask & cn_mask) || (out.exe2iss.rf_cancel_mask & (1u << p))) continue;
    if (is_br_killed(re.uop, (*in.dec_bcast))) continue;
    if (sim_env().lsu_byp_chk) {
      struct LsuBypStat {
        uint64_t l3_hits = 0, wbp_hits = 0, fail_hits = 0;
        ~LsuBypStat() {
          std::fprintf(stderr, "[LSU_BYP_CHK] l3_hits=%llu wbp_sc_amo_hits=%llu l3_fail_hits=%llu\n",
                       (unsigned long long)l3_hits, (unsigned long long)wbp_hits, (unsigned long long)fail_hits);
        }
      };
      static LsuBypStat st;
      const UopS &us = *re.uop.operator->();
      auto chk_src = [&](bool en, uint32_t preg) {
        if (!en || preg == 0) return;
        for (int k = 0; k < LSU_LOAD_WB_WIDTH; k++) {
          const auto &w = in.lsu2exe->wb_req[k];
          if (w.valid && w.uop.dest_en && w.uop->dest_preg == preg) {
            if (w.from_l3) st.l3_hits++;
            else st.wbp_hits++;
          }
          if (in.lsu2exe->l3_busy_fail[k] && in.lsu2exe->l3_fail_preg[k] == preg) st.fail_hits++;
        }
      };
      chk_src(static_cast<bool>(us.src1_en), us.src1_preg);
      chk_src(static_cast<bool>(us.src2_en), us.src2_preg);
      chk_src(static_cast<bool>(us.src3_en), us.src3_preg);
    }
    port_slot_valid[p] = true;
    ExuInst &slot = port_slot[p];
    slot = ExuInst(re.uop);   // (there is no register file: the operand values are facts of the trace)
    if (needs_ftq_pc(p, slot)) {
      const FtqPc r = ftq->ftq_pc(slot->ftq_idx, slot->ftq_offset);
      slot->pc = r.pc;
      slot->ftq_pred_taken = r.pred_taken;
      slot->ftq_next_pc = r.next_pc;
    } else {
      slot->pc = 0;
      slot->ftq_pred_taken = false;
      slot->ftq_next_pc = 0;
    }
  }
  // Stage 2: ISS -> RR pipeline register (dropping branch-killed grants)
  for (int p = 0; p < ISSUE_WIDTH; p++) {
    const auto &e = in.iss2prf->iss_entry[p];
    q_.rr_q.iss_entry[p].valid = e.valid && !is_br_killed(e.uop, (*in.dec_bcast));
    if (q_.rr_q.iss_entry[p].valid) {
      q_.rr_q.iss_entry[p].uop = e.uop;
      q_.rr_q.iss_entry[p].spec_mask = e.spec_mask;
      q_.rr_q.iss_entry[p].src_byp = e.src_byp;
      q_.rr_q.iss_entry[p].rf_park = e.rf_park;
    } else {
      q_.rr_q.iss_entry[p].spec_mask = 0;
      q_.rr_q.iss_entry[p].src_byp = 0;
      q_.rr_q.iss_entry[p].rf_park = false;
    }
  }
}

// FUs take their input slots and evaluate (units that hold nothing are skipped); then results are collected. Every completing
// FU is broadcast for bypass; each port's first completing FU wins the port and, unless flushed/killed, completes in the ROB,
// sends its LSU request, writes back (ALU ports) or takes part in the branch arbitration (the oldest mispredicted branch
// redirects). LSU write-backs come in on their own ports.
void Exu::exec() {
  const bool flush_all = in.rob_bcast->flush, flush_br = !flush_all && in.dec_bcast->mispred;
  const bool flush_any = flush_all || flush_br, flush = flush_all;
  const int64_t now = sim_time;

  // flush applied to the instructions held inside PIPE / ITER units
  if (flush_any && active_pipe_iter_mask_) {
    for (uint64_t m = active_pipe_iter_mask_; m; m &= m - 1) {
      const int idx = __builtin_ctzll(m);
      FuUnit &f = units[idx];
      if (f.mode == FuMode::PIPE && f.count) {
        if (flush_all) {
          f.count = 0;
          active_pipe_iter_mask_ &= ~(1ULL << idx);
        } else {
          int kept = 0;
          for (int k = 0; k < f.count; k++) {
            const int s = f.head + k >= f.depth ? f.head + k - f.depth : f.head + k;
            if (is_br_killed(f.ring[s].uop, (*in.dec_bcast))) continue;
            if (kept != k) f.ring[f.head + kept >= f.depth ? f.head + kept - f.depth : f.head + kept] = f.ring[s];
            kept++;
          }
          f.count = kept;
          if (kept == 0) active_pipe_iter_mask_ &= ~(1ULL << idx);
        }
      } else if (f.mode == FuMode::ITER && f.busy && (flush_all || is_br_killed(f.cur, (*in.dec_bcast)))) {
        f.busy = false;
        f.done = 0;
        active_pipe_iter_mask_ &= ~(1ULL << idx);
      }
    }
  }

  uint64_t cmask = 0;  // completing units
  ExuInst *cinst[64];
  // per-port issue pipeline registers feed their target FU (non-stalling)
  for (int p = 0; p < ISSUE_WIDTH; p++) {
    if (!port_slot_valid[p]) continue;
    ExuInst slot = port_slot[p];
    port_slot_valid[p] = false;
    const uint64_t bit = 1ULL << slot.op;
    int target = -1;
    for (int fu : port_fus[p])
      if (units[fu].support_mask & bit) { target = fu; break; }
    Assert(target >= 0 && "EXU enqueue without supporting FU");
    FuUnit &f = units[target];
    if (f.lsu_agu_port >= 0 && (slot.op == UOP_LOAD || slot.op == UOP_STA)) {   // the AGU is occupied, killed or not
      out.exe2lsu.agu_req[f.lsu_agu_port].raw = true;
      out.exe2lsu.agu_req[f.lsu_agu_port].uop.op = slot.op;
    }
    if (flush_all || is_br_killed(slot, (*in.dec_bcast))) continue;
    switch (f.mode) {
    case FuMode::SINGLE:
      f.out = slot;
      fu::compute(f.kind, f.out);
      cinst[target] = &f.out;
      cmask |= 1ULL << target;
      break;
    case FuMode::PIPE: {
      Assert(f.count < f.depth && "PIPE unit overflow");
      FuUnit::PipeEntry e;
      e.uop = slot;
      fu::compute(f.kind, e.uop);
      e.done_cycle = now + f.depth - 1;
      f.push_back(e);
      active_pipe_iter_mask_ |= (1ULL << target);
      break;
    }
    case FuMode::ITER:
      Assert(!f.busy && "ITER unit occupied while busy");
      f.cur = slot;
      fu::compute(f.kind, f.cur);
      f.done = now + fu::iter_latency(f.kind, f.cur);
      f.busy = true;
      active_pipe_iter_mask_ |= (1ULL << target);
      break;
    }
  }

  // completing PIPE / ITER units (only walk currently active units)
  for (uint64_t m = active_pipe_iter_mask_; m; m &= m - 1) {
    const int i = __builtin_ctzll(m);
    FuUnit &f = units[i];
    if (f.mode == FuMode::PIPE && f.count && f.front().done_cycle <= now) {
      cinst[i] = &f.front().uop;
      cmask |= 1ULL << i;
    } else if (f.mode == FuMode::ITER && f.busy && f.done <= now) {
      cinst[i] = &f.cur;
      cmask |= 1ULL << i;
    }
  }

  auto rob_wb_ch_from_port = [](int p) -> int {
    if (p >= IQ_ALU_PORT_BASE && p < IQ_ALU_PORT_BASE + ALU_NUM) return ROB_WB_ALU_BASE + (p - IQ_ALU_PORT_BASE);
    if (p >= IQ_STD_PORT_BASE && p < IQ_STD_PORT_BASE + LSU_SDU_COUNT) return ROB_WB_STD_BASE + (p - IQ_STD_PORT_BASE);
    if (p >= IQ_FP_PORT_BASE && p < IQ_FP_PORT_BASE + GLOBAL_IQ_CONFIG[IQ_FP].port_num)
      return ROB_WB_FP_BASE + (p - IQ_FP_PORT_BASE);
    Assert(0 && "EXU: unexpected port for direct ROB completion");
    return 0;
  };

  ExuEntry br_res[BRU_NUM] = {};
  uint64_t consumed = 0;
  for (int p = 0; p < ISSUE_WIDTH && cmask; p++) {
    const uint64_t pm = cmask & port_fu_mask[p];
    if (!pm) continue;
    Assert(__builtin_popcountll(pm) == 1 && "EXU: multiple FUs completing on one port");
    const int fu = __builtin_ctzll(pm);
    FuUnit &winner = units[fu];
    ExuInst u = *cinst[fu];
    const bool dead = flush || is_br_killed(u, (*in.dec_bcast));

    if (u.op == UOP_CSR) {   // the read port (CSRRW / CSRRWI to x0 do not read)
      const bool rw_family = u->func3 == 0b001 || u->func3 == 0b101;
      if (!rw_family || u->dest_preg != 0) u.result = csr_state().read(u->csr_idx);
    }
    if (!dead) {
      if (u.dest_en) {
        const uint16_t dpreg = static_cast<uint16_t>(u->dest_preg);
        const bool is_int_dest = dpreg != 0 && dpreg < PRF_NUM && u.op != UOP_LOAD && u.op != UOP_STA;
        const uint64_t val = is_int_dest ? s6a_extract_int_wb_val(u) : 0ULL;
        const bool wide = is_int_dest && !s6a_fits_sext(val);
        if (p >= IQ_ALU_PORT_BASE && p < IQ_ALU_PORT_BASE + ALU_NUM) {
          wb_exu_cur_[p - IQ_ALU_PORT_BASE] = {true, dpreg, wide, static_cast<uint16_t>(u->rob_idx), static_cast<bool>(u->rob_flag), val};
          if ((p == IQ_ALU_PORT_BASE + 2 || p == IQ_ALU_PORT_BASE + 3) && u->dest_preg >= FP_TAG_BASE) {
            wb_fp_exu_cur_[p - (IQ_ALU_PORT_BASE + 2)] = {true, dpreg};
          }
        } else if (p == ISSUE_WIDTH - 1) {
          wb_exu_cur_[ALU_NUM] = {true, dpreg, wide, static_cast<uint16_t>(u->rob_idx), static_cast<bool>(u->rob_flag), val};
        }
        if (p >= IQ_FP_PORT_BASE && p < ISSUE_WIDTH && u->dest_preg >= FP_TAG_BASE) {
          wb_fp_exu_cur_[2 + (p - IQ_FP_PORT_BASE)] = {true, static_cast<uint16_t>(u->dest_preg)};
          if (winner.kind == FuKind::FDIV) {
            fdiv_byp_cur_ = {true, static_cast<uint16_t>(u->dest_preg)};
          }
        }
      }
      if (u.op != UOP_LOAD && u.op != UOP_STA) {  // loads/stores complete when the LSU writes back
        const int ch = rob_wb_ch_from_port(p);
        out.exu2rob.entry[ch].valid = true;
        out.exu2rob.entry[ch].uop = u;
      }
      if (u.op == UOP_STA || u.op == UOP_LOAD) {
        Assert(winner.lsu_agu_port >= 0 && winner.lsu_agu_port < LSU_AGU_COUNT);
        out.exe2lsu.agu_req[winner.lsu_agu_port].valid = true;
        out.exe2lsu.agu_req[winner.lsu_agu_port].uop = u;
      } else if (u.op == UOP_STD) {
        Assert(winner.lsu_sdu_port >= 0 && winner.lsu_sdu_port < LSU_SDU_COUNT);
        out.exe2lsu.sdu_req[winner.lsu_sdu_port].valid = true;
        out.exe2lsu.sdu_req[winner.lsu_sdu_port].uop = u;
      }
    }
    if (!dead && winner.kind == FuKind::BRU) {  // a squashed branch must not drive recovery
      br_res[p - IQ_BR_PORT_BASE].uop = u;
      br_res[p - IQ_BR_PORT_BASE].valid = true;
    }
    consumed |= 1ULL << fu;
  }

  // units pop what was consumed
  for (uint64_t m = consumed; m; m &= m - 1) {
    const int idx = __builtin_ctzll(m);
    FuUnit &f = units[idx];
    if (f.mode == FuMode::PIPE) {
      f.pop_front();
      if (f.count == 0) active_pipe_iter_mask_ &= ~(1ULL << idx);
    } else if (f.mode == FuMode::ITER) {
      f.busy = false;
      f.done = 0;
      active_pipe_iter_mask_ &= ~(1ULL << idx);
    }
  }

  // LSU write-backs (1-cycle registered): a load (or SC) and a store address complete in the ROB
  auto rob_complete = [&](int ch, const Uop &u) {
    if (!(flush || is_br_killed(u, (*in.dec_bcast)))) {
      out.exu2rob.entry[ch].valid = true;
      out.exu2rob.entry[ch].uop = u;
    }
  };
  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++) {
    if (!q_.lsu_ld_rob_q[i].valid) continue;
    rob_complete(ROB_WB_LD_BASE + i, q_.lsu_ld_rob_q[i].uop);
  }
  for (int i = 0; i < LSU_STA_COUNT; i++) {
    if (q_.lsu_sta_rob_q[i].valid) rob_complete(ROB_WB_STA_BASE + i, q_.lsu_sta_rob_q[i].uop);
    const auto &v = q_.lsu_vio_rob_q[i];
    if (v.valid && !flush &&
        !(in.dec_bcast->mispred && is_younger_rob(v.rob_idx, v.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) {
      out.exu2rob.vio_req[i] = v;
    }
  }

  // branch resolution: every resolved branch frees its mask bit, the oldest mispredict redirects
  bool mispred = false;
  const ExuInst *oldest = nullptr;
  for (int i = 0; i < BRU_NUM; i++) {
    if (!br_res[i].valid) continue;
    if (br_res[i].uop.mispred && (!mispred || cmp_inst_age(*oldest, br_res[i].uop))) {
      mispred = true;
      oldest = &br_res[i].uop;
    }
  }

  for (int p = 0; p < ROB_WB_WIDTH; p++) {
    if (!out.exu2rob.entry[p].valid) continue;
    const auto &u = out.exu2rob.entry[p].uop;
    const int op = (int)decode_uop_type(u.op);
    if (op != UOP_LOAD && op != UOP_CSR) continue;
    if (in.rob_bcast->flush_now) continue;   // a flush decided in this cycle (CFG_FLUSH_REG delays its effect): everything completing now is younger than the flush point, dead; its uid is about to be re-used by the refetch
    tbhook::on_exec({(uint32_t)u->rob_idx, op, (xlen_t)u.result, (bool)(u.page_fault_inst || u.page_fault_load || u.page_fault_store || u.misalign_load || u.misalign_store)});
  }

  out.exu2id.mispred = mispred;
  out.exu2id.redirect_pc = mispred ? oldest->diag_val : 0;
  out.exu2id.redirect_rob_idx = mispred ? (*oldest)->rob_idx : 0;
  out.exu2id.redirect_rob_flag = mispred ? (*oldest)->rob_flag : 0;
  out.exu2id.ftq_idx = mispred ? (*oldest)->ftq_idx : 0;
  out.exu2id.ftq_off = mispred ? (*oldest)->ftq_offset : 0;
  out.exu2id.br_taken = false;
  if (mispred) {   // type of the mispredicted branch in the BPU's encoding (0 cond, 1 call, 2 ret, 3 indirect, 5 jal, 6 indirect call)
    const auto &u = *oldest;
    int t = 0;
    if (u->type == JAL) t = (oldest->dest_en && u->dest_areg == 1) ? 1 : 5;
    else if (u->type == JALR) t = (u->src1_areg == 1 && u->dest_areg == 0 && u->imm == 0) ? 2 : (u->dest_areg == 1) ? 6 : 3;
    out.exu2id.br_type = t;
    out.exu2id.br_taken = (u->type == JAL || u->type == JALR) ? true : static_cast<bool>(u.br_taken);
  }
}


// Late load wakeup: the loads of the write-back register that survive this cycle's mispredict, in lane order, at most
// LSU_LOAD_WB_WIDTH of them.
void Exu::load_wake() {
  const Regs &q = q_;
  begin_cycle();   // the first phase of the cycle: default outputs, d starts equal to q
  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++) out.prf_awake.wake[i].valid = false;
  int n = 0;
  for (int i = 0; i < LSU_LOAD_WB_WIDTH; i++) {
    const LoadWake &l = q.lwake_r[i];
    if (!l.valid || (in.dec_bcast->mispred && is_younger_rob(l.rob_idx, l.rob_flag, in.dec_bcast->redirect_rob_idx, in.dec_bcast->redirect_rob_flag))) continue;
    out.prf_awake.wake[n].valid = true;
    out.prf_awake.wake[n].preg = l.preg;
    n++;
  }
}


// late load wakeup, the FUs, the port readiness for issue
void Exu::comb_exec() {
  load_wake();
  exec();
  ready();
}

void Exu::compute_fpu_wb_due(int64_t next_cyc, uint8_t bank_now[FPRF_WR_BANK_NUM],
                             uint8_t bank_next[FPRF_WR_BANK_NUM],
                             uint8_t f2i_now[PRF_BANK_NUM],
                             uint8_t f2i_next[PRF_BANK_NUM]) const {
  for (int b = 0; b < FPRF_WR_BANK_NUM; b++) {
    bank_now[b] = 0;
    bank_next[b] = 0;
  }
  if (f2i_now) for (int b = 0; b < PRF_BANK_NUM; b++) f2i_now[b] = 0;
  if (f2i_next) for (int b = 0; b < PRF_BANK_NUM; b++) f2i_next[b] = 0;
  auto add_due = [&](uint8_t bk[FPRF_WR_BANK_NUM], uint32_t preg) {
    if (preg < FP_TAG_BASE || preg >= TAG_NUM) return;
    bk[(preg - FP_TAG_BASE) & (FPRF_WR_BANK_NUM - 1)]++;
  };
  auto add_f2i = [&](uint8_t *bk, uint32_t preg) {
    if (!bk || preg == 0 || preg >= PRF_NUM) return;
    bk[preg & (PRF_BANK_NUM - 1)]++;
  };
  for (uint64_t m = active_pipe_iter_mask_; m; m &= m - 1) {
    const int idx = __builtin_ctzll(m);
    const FuUnit &f = units[idx];
    if (f.mode == FuMode::PIPE) {
      for (int k = 0; k < f.count; k++) {
        const int s = (f.head + k >= f.depth) ? (f.head + k - f.depth) : (f.head + k);
        const auto &e = f.ring[s];
        if (!e.uop.dest_en) continue;
        if (e.uop->dest_preg >= FP_TAG_BASE) {
          if (e.done_cycle <= next_cyc) add_due(bank_now, e.uop->dest_preg);
          else if (e.done_cycle == next_cyc + 1) add_due(bank_next, e.uop->dest_preg);
        } else if (f.port == ISSUE_WIDTH - 1 && e.uop->dest_preg != 0) {
          if (e.done_cycle <= next_cyc) add_f2i(f2i_now, e.uop->dest_preg);
          else if (e.done_cycle == next_cyc + 1) add_f2i(f2i_next, e.uop->dest_preg);
        }
      }
    } else if (f.mode == FuMode::ITER && f.busy && f.cur.dest_en && f.cur->dest_preg >= FP_TAG_BASE) {
      if (f.done <= next_cyc) add_due(bank_now, f.cur->dest_preg);
      else if (f.done == next_cyc + 1) add_due(bank_next, f.cur->dest_preg);
    }
  }
  // Depth-2 pipelined ops (FMISC / I2F) sitting in port_slot at end of cycle C will enter PIPE at C+1 (next_cyc)
  // and complete at next_cyc + 2 - 1 = next_cyc + 1.
  // Note: all FP-writeback FUs have latency >= 2 (static_assert on FP_*_LAT); FuMode::SINGLE units (e.g., AGU
  // carrying UOP_LOAD flw/fld) do NOT write back to FPRF on next_cyc and must not consume bank_now capacity.
  for (int p = 0; p < ISSUE_WIDTH; p++) {
    if (!port_slot_valid[p]) continue;
    const ExuInst &sl = port_slot[p];
    if (!sl.dest_en) continue;
    const uint64_t bit = 1ULL << sl.op;
    if (sl->dest_preg >= FP_TAG_BASE) {
      for (int fu : port_fus[p]) {
        const FuUnit &f = units[fu];
        if (!(f.support_mask & bit)) continue;
        if (f.mode == FuMode::PIPE && f.depth == 2) add_due(bank_next, sl->dest_preg);
        break;
      }
    } else if (p == ISSUE_WIDTH - 1 && sl->dest_preg != 0) {
      for (int fu : port_fus[p]) {
        const FuUnit &f = units[fu];
        if (!(f.support_mask & bit)) continue;
        if (f.mode == FuMode::PIPE && f.depth == 2) add_f2i(f2i_next, sl->dest_preg);
        break;
      }
    }
  }
}
