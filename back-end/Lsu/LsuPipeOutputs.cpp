// The staged LSU: outputs phase functions (see RealLsuPipe.cpp, docs/LSU_PIPE.md).
#include "LsuPipeInternal.h"
#include "DseCap.h"

void RealLsu::cal() {
  const lp::LsuPipeState &pcur = pcur_;
  pw = {};
  g_pmu_back.mdp_false_wait = 0;
  g_pmu_back.mdp_wait_cycles = 0;
  if (ctx->perf.pmu.enabled) {
    uint8_t mw = 0;
    for (uint32_t m = pcur.ldq_mask; m; m &= m - 1) {
      if (pq_.ldq.q(__builtin_ctz(m)).mdp_blk) mw++;
    }
    g_pmu_back.mdp_wait_cycles = mw;
  }
  mdp_.apply_pending();
  {  // single-port registered Store Set update (priority: violation train > confidence feedback); dead entries dropped
    static_assert(LSU_RQ_SIZE <= 64 && LSU_RAWQ_SIZE <= 64, "mdp bitmasks require <= 64 entries");
    for (uint64_t m = mdp_.fb_v; m; m &= m - 1) {
      const int i = __builtin_ctzll(m);
      if (pq_.ldq.q(i).st == L_EMPTY) mdp_.fb_v &= ~(1ULL << i);
    }
    for (uint64_t m = mdp_.rawq_trn; m; m &= m - 1) {
      const int r = __builtin_ctzll(m);
      if (!pq_.rawq.q(r).v) mdp_.rawq_trn &= ~(1ULL << r);
    }
    if (mdp_.rawq_trn) {
      const int r = __builtin_ctzll(mdp_.rawq_trn);
      mdp_.rawq_trn &= ~(1ULL << r);
      mdp_.pend_wr = {MemDepPred::PendKind::TRAIN, static_cast<uint16_t>(pq_.rawq.q(r).mdp),
                      static_cast<uint16_t>(pq_.rawq.q(r).vio_smdp), false};
    } else if (mdp_.fb_v) {
      const int i = __builtin_ctzll(mdp_.fb_v);
      mdp_.fb_v &= ~(1ULL << i);
      mdp_.pend_wr = {MemDepPred::PendKind::FB, static_cast<uint16_t>(pq_.ldq.q(i).mdp), 0,
                      static_cast<bool>(mdp_.fb_hit >> i & 1)};
    }
  }
  for (int k = 0; k < LD; k++) pnxt.l12[k] = {};  // L1/L2a/L2b/L3 registers are rewritten every cycle
  for (int k = 0; k < STA; k++) pnxt.s12[k] = {};
  for (int k = 0; k < LD; k++) pnxt.l2b[k] = {};
  for (int k = 0; k < LD; k++) pnxt.l3[k] = {};
  for (int k = 0; k < LD; k++) pnxt.s3_pend[k] = {};
  for (int k = 0; k < LD; k++) pnxt.c3_l3_act[k] = {};
  for (int k = 0; k < LD; k++) pnxt.c3_sp_act[k] = {};
  for (int k = 0; k < LD; k++) pnxt.c3_s3_act[k] = {};
  pnxt.wcb_drain_prev = {};
  for (int k = 0; k < LD; k++) pnxt.cn[k] = {};
  for (int k = 0; k < STA; k++) pnxt.sta_chk[k] = {};
  for (int k = 0; k < STA; k++) pnxt.vio_s1[k] = {};
  pnxt.vio_pending = 0;
  for (auto &w : out.lsu_awake.wake) w = {};
  out.lsu_awake.spec_l1_mask = 0;
  for (int k = 0; k < LD; k++) {
    out.lsu_awake.cancel[k].valid = pcur.cn[k].v;
    out.lsu_awake.cancel[k].preg = pcur.cn[k].preg;
  }
  out.lsu_awake.rq_active = __builtin_popcount(pcur.ldq_mask);
  ms_capture_stores();
}

void RealLsu::lsu2rob() {
  const lp::LsuPipeState &pcur = pcur_;
  out.lsu2rob.committed_store_pending = (pcur.stq_ccount != 0) || wcb_any_valid(pq_.wcb);
  out.lsu2rob.vio_pending = pcur.vio_pending;
  out.lsu2rob.tma.miss_mask.reset();
  for (uint32_t m = pcur.ldq_miss_mask; m; m &= m - 1) {
    out.lsu2rob.tma.miss_mask.set(pq_.ldq.q(__builtin_ctz(m)).uop().rob_idx);
  }
}

void RealLsu::lsu2dis() {
  const lp::LsuPipeState &pcur = pcur_;
  out.lsu2dis = {};
  const uint32_t head = pcur.stq_head, count = pcur.stq_count;
  out.lsu2dis.stq_tail = (head + count) % STQ_SIZE;
  out.lsu2dis.stq_tail_flag = stq_tail_flag(head, count, pcur.stq_head_flag);
  static_assert(LDQ_SIZE <= 64, "ldmeta_mask assumes LDQ_SIZE <= 64");
  constexpr uint64_t kAllLdmeta = (LDQ_SIZE == 64) ? ~0ULL : ((1ULL << LDQ_SIZE) - 1ULL);
  const uint64_t free_all = (~pcur.ldmeta_mask) & kAllLdmeta;
  const uint32_t empty = static_cast<uint32_t>(__builtin_popcountll(free_all));
  out.lsu2dis.ldq_free = dse_free(g_dse.ldq, LDQ_SIZE - int(empty));
  out.lsu2dis.stq_free = dse_free(g_dse.stq, count);
  const uint64_t dse_cap_mask = (g_dse.ldq >= 64) ? ~0ULL : ((1ULL << g_dse.ldq) - 1ULL);
  uint64_t free_dse = free_all & dse_cap_mask;
  uint32_t n = 0;
  while (free_dse && n < static_cast<uint32_t>(MAX_LDQ_DISPATCH_WIDTH)) {
    const int i = __builtin_ctzll(free_dse);
    free_dse &= free_dse - 1;
    out.lsu2dis.ldq_alloc_idx[n] = i;
    out.lsu2dis.ldq_alloc_valid[n++] = true;
  }
}

// LSU_MS_DATA: what the trace says the stores allocated in an earlier cycle write (the fact leaves the bridge when the store
// commits, so it is taken now).
void RealLsu::ms_capture_stores() {
  for (uint32_t k = 0; k < pnxt.stq_count; k++) {
    const uint32_t j = (pnxt.stq_head + k) % STQ_SIZE;
    MsStq &m = ms_stq_[j];
    if (m.init) continue;
    m.init = true;
    const tb::Fact *f = tbhook::fact_by_rob(pq_.stq.d(j).rob_idx);
    if (!f || !f->is_store || !f->has_mem_write || f->trapped || f->blocked != tb::Blocked::None) continue;
    m.v = true;
    m.amo = (f->inst & 0x7f) == 0x2f;
    m.w = f->mem_waddr;
    m.old_ = f->mem_old;
    m.new_ = f->mem_wdata;
    m.rs2 = f->rs2_value;
    m.off = f->vaddr & (XLEN / 8 - 1);
    m.sz = f->size;
  }
}
