#include REFCPU_RVC_H   // the function model's RVC table (Makefile: from the same tree as the librefcpu API header)
#include "fatal.h"
#include "trace_hook.h"
#include "BPU/BPU.h"
#include "BPU/BPU_pipe.h"
#include "Pmu.h"
#include "FtqIbuf.h"
#include "front_IO.h"
#include "front_core.h"
#include "front_module.h"
#include "predecode.h"
#include "predecode_checker.h"
#include "train_IO.h"
#include <RISCV.h>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <unordered_set>
#include <optional>
#include <vector>
#include <cstdlib>

static pc_t sequential_next_pc(pc_t fetch_pc, const wire<1> *inst_valid) {
  uint32_t valid_prefix = 0;
  while (valid_prefix < FETCH_WIDTH && inst_valid[valid_prefix]) {
    ++valid_prefix;
  }
  pc_t next_pc = fetch_pc + valid_prefix * SLOT_BYTES;   // RVC=1 (S2): next pc after the last valid instruction, gaps allowed
  const pc_t line_mask = ~static_cast<pc_t>(ICACHE_LINE_SIZE - 1u);
  if ((next_pc & line_mask) != (fetch_pc & line_mask)) {
    next_pc &= line_mask;
  }
  return next_pc;
}

// ---- RVC=1 head fix (C910-style carry); the RTL counterpart is rtl/frontend/front_head_fix.sv ----
// Slot / pc conventions of RVC=1: a slot is a 2-byte position (FETCH_WIDTH = 16 per 32-byte block), slot i of a group has pc base + 2 * i.  A 32-bit
// instruction that starts in the last slot of a group is not delivered by that group: its first halfword is carried (lh_data) and the next sequential
// group (pc[0] == lh_pc) assembles it in its slot 0, with pc = group pc - 2 (the only slot whose pc is not base + 2 * i) and is_rvc = 0; the instruction
// chain of that group then starts at slot 1 (start_b).  Slots that do not start an instruction are invalid (NON_BRANCH).
struct RvcHeadFix {
  bool carry_used = false;   // slot 0 was assembled from the carried halfword
  int n = 0;                 // slots of the group (valid prefix before the fix)
  bool straddle = false;     // the last slot starts a 32-bit instruction that this group cannot complete
  uint16_t low = 0;          // ... and this is its first halfword
};
[[maybe_unused]] static RvcHeadFix rvc_head_fix(InstFifoOut &head, PtabOut &ptab, bool lh_valid, pc_t lh_pc, uint16_t lh_data) {
  RvcHeadFix r;
  auto drop = [&](int i) { head.inst_valid[i] = false; head.predecode_type[i] = PREDECODE_NON_BRANCH; head.predecode_target_address[i] = 0; };
  r.carry_used = lh_valid && lh_pc == head.pc[0] && head.inst_valid[0];
  if (r.carry_used) {
    const pc_t ipc = head.pc[0] - SLOT_BYTES;
    const uint32_t word = (uint32_t(head.raw16[0]) << 16) | lh_data;
    head.instructions[0] = word;
    head.is_rvc[0] = false;
    head.pc[0] = ipc;
    ptab.predict_base_pc[0] = ipc;
    const PredecodeResult res = predecode(word, ipc);
    head.predecode_type[0] = res.type;
    head.predecode_target_address[0] = res.target_address;
  }
  const wire<1> *chain = r.carry_used ? head.start_b : head.start_a;
  while (r.n < FETCH_WIDTH && head.inst_valid[r.n]) r.n++;
  for (int i = 0; i < FETCH_WIDTH; i++) {
    if (!head.inst_valid[i] || chain[i] || (r.carry_used && i == 0)) continue;
    drop(i);
  }
  const int last = r.n - 1;   // the last slot of the group: a 32-bit start there lacks its upper half
  // a predicted-taken straddler whose upper half is in the same cache line is delivered complete: dropping it would lose the prediction (the fetch has
  // already moved to the target, nothing would ever complete the instruction) and cost a predecode flush
  if (last >= (r.carry_used ? 1 : 0) && head.inst_valid[last] && !head.is_rvc[last] && !head.page_fault_inst[last] && chain[last] &&
      ptab.predict_dir[last] && head.up_ok) {
    const uint32_t word = (uint32_t(head.up16) << 16) | head.raw16[last];
    head.instructions[last] = word;
    const PredecodeResult res = predecode(word, head.pc[last]);
    head.predecode_type[last] = res.type;
    head.predecode_target_address[last] = res.target_address;
    head.seq_next_pc = head.pc[last] + 2 * SLOT_BYTES;   // the instruction is complete now: the sequential continuation is behind it, not in the middle of it
  } else if (last >= (r.carry_used ? 1 : 0) && head.inst_valid[last] && !head.is_rvc[last] && !head.page_fault_inst[last] && chain[last]) {
    r.straddle = true;
    r.low = head.raw16[last];
    drop(last);
  }
  // Explicit 1-bit pf_inst_hi for cross-page 2nd-halfword instruction page fault (ROB stval = pc + 2)
  for (int i = 0; i < FETCH_WIDTH; i++) {
    head.pf_inst_hi[i] = head.inst_valid[i] && head.page_fault_inst[i] && (i == 0 && r.carry_used);
    if (head.inst_valid[i] && head.page_fault_inst[i]) head.instructions[i] = INST_NOP;
  }
  return r;
}

// ============================================================================
// Small combinational blocks
// ============================================================================


// Alignment fingerprint of a Unified FTQ S2 write (see BPU/fpr.h)
static void fpr_ptab(const FtqFrontS2Req &s2) {
  if (!fpr::on()) return;
  uint32_t m = 0;
  for (int i = 0; i < FETCH_WIDTH; i++) m |= uint32_t(s2.pred_dir[i]) << i;
  fpr::pt(static_cast<uint32_t>(s2.slot_pc[0]), static_cast<uint32_t>(s2.next_pc), m);
}

static void checker_input(const InstFifoOut &fifo_out, const PtabOut &ptab_out,
                                     PredecodeCheckerIn &checker_in) {
  checker_in = {};
  for (int i = 0; i < FETCH_WIDTH; i++) {
    checker_in.predict_dir[i] = ptab_out.predict_dir[i];
    checker_in.predecode_type[i] = fifo_out.predecode_type[i];
    checker_in.predecode_target_address[i] = fifo_out.predecode_target_address[i];
  }
  checker_in.seq_next_pc = fifo_out.seq_next_pc;
  checker_in.predict_next_fetch_address = ptab_out.predict_next_fetch_address;
}


// ---- the front end's control (front-end/front_ctrl.h) ----

// Flush / refetch of the cycle and the BPU pipeline's last-stage decision (from the registers).
void FrontControl::control() {
  out.front_state.valid = false;
  out.pipe_dec = {};
  out.global_reset = in.in->ctrl.reset;
  out.global_refetch = in.in->redirect.valid || in.rd->q.predecode_refetch;
  // BPU_PIPE (S2->S3 split): drop youngest squash_n (0..2) fetch addresses on S3 override;
  // ICache may pop ifu_ptr whenever fa_count() > bpu_pipe->hold_n() (0 extra refetch wait on post-refetch head!).
  bpu_pipe->decide(out.global_refetch, out.pipe_dec);
  const int eff_hold = static_cast<int>(bpu_pipe->eff_hold_n(out.pipe_dec));
  out.pipe_head_ok = ftq ? (static_cast<int>(ftq->fa_count()) > eff_hold) : true;
  if (ctx && ftq && !out.global_reset && !out.global_refetch &&
      !out.pipe_head_ok && (static_cast<int>(ftq->fa_count()) > static_cast<int>(bpu_pipe->hold_n()))) {
    ctx->perf.bpu_s3_stats.ic_hold++;
  }
}

// The read enables of the Unified FTQ / inst_fifo and the S2 write enable (no ptab_bypass, no front2back_fifo).
void FrontControl::enables() {
  const bpuf::OutputPayload &bpu_output = *in.bpu_output;

  const bool icache_ready = icache->read_ready(in.in->ctrl.itlb_flush || in.in->ctrl.fence_i, out.global_reset);
  const int f1_inflight = int(in.rd->q.ic_f1_v);   // the group in the ICache F1 register still needs an inst_fifo slot
  const bool inst_fifo_room = int(in.rd->fifo_rd_snapshot.size) + int(in.rd->q.pend_valid) + f1_inflight < INSTRUCTION_FIFO_SIZE;
  out.s2_wr_en = bpu_output.PTAB_write_enable && !out.global_reset && !out.global_refetch;
  out.fetch_addr_read_enable = icache_ready && ftq && !ftq->fa_empty() &&
                               !out.global_reset && !out.global_refetch && out.pipe_head_ok && inst_fifo_room;
  out.fetch_addr_head = {};
  if (out.fetch_addr_read_enable) {
    const FTQEntry &e = ftq->ifu_head();
    out.fetch_addr_head.read_valid = true;
    out.fetch_addr_head.fetch_address = e.fetch_addr;
  }
  {
    // S4a: pure-FF 3-way select for F0 synchronous 1RW Tag SRAM pre-launch (matches front_top.sv)
    const bool ifu_empty = !ftq || ftq->fa_empty();
    const uint8_t ifu_cnt = ftq ? ftq->fa_count() : 0;
    const bool ifu_pop = out.fetch_addr_read_enable;
    const bool use_bpu = (!ifu_pop && ifu_empty) || (ifu_pop && (ifu_cnt == 1));
    out.fetch_addr_head.pre_rd_valid =
        !out.global_reset && !out.global_refetch && (!use_bpu || !(ftq && ftq->ftq_full()));
    const pc_t pre_pc = use_bpu ? bpu_output.fetch_address
                      : (ifu_pop ? ftq->ifu_next_head().fetch_addr
                                 : (ftq ? ftq->ifu_head().fetch_addr : 0));
    out.fetch_addr_head.pre_rd_pc_lo = static_cast<uint16_t>((pre_pc >> 5) & 0x1FFu);
  }
  out.f2b_read_enable = in.in->ctrl.fifo_read_enable;
  const bool pd_hit_s3 = ftq && bpu_pipe->pd_must_wait(ftq->pd_idx(), ftq->s2_idx(), out.pipe_dec);
  if (pd_hit_s3 && ctx && out.f2b_read_enable && !in.rd->q.fifo_empty &&
      !ftq->s2_empty() && !out.global_reset && !out.global_refetch) {
    ctx->perf.bpu_s3_stats.pd_hold++;
  }
  out.fifo_read_enable = out.f2b_read_enable && !in.rd->q.fifo_empty && ftq && !ftq->s2_empty() &&
                         !out.global_reset && !out.global_refetch && !pd_hit_s3;
}

// The front end's registers of the next cycle, the Unified FTQ write requests, the output toward the back end, the PMU delivery split.
void FrontControl::finish() {
  const bpuf::OutputPayload &bpu_output = *in.bpu_output;
  const bool bpu_can_run = *in.bpu_can_run;
  const FetchAddrFifoOut &fetch_addr_head = out.fetch_addr_head;
  const InstFifoReadData &fifo_rd = *in.fifo_rd;
  const InstFifoOut &fifo_head = *in.fifo_head;
  const PtabOut &grp_ptab = *in.grp_ptab;
  const PredecodeCheckerOut &checker_out = *in.checker_out;
  const ICacheOut &ic_out = *in.ic_out;
  const ICacheOut &ic_k = *in.ic_k;
  const bool predecode_flush = *in.predecode_flush, lh_new_valid = *in.lh_new_valid, lh_updated = *in.lh_updated;
  const pc_t flush_address = *in.flush_address, lh_new_pc = *in.lh_new_pc;
  const uint16_t lh_new_data = *in.lh_new_data;
  const bpuf::PdInfo &pd_next = *in.pd_next;

  out.front_state.valid = true;
  const ICacheOut &ic_last = predecode_flush ? ic_k : ic_out;   // the I-cache's outputs of its last step
  {   // remember the ICache request that is still in flight (it still needs an inst_fifo slot)
    bool nv = in.rd->q.pend_valid; fetch_addr_t na = in.rd->q.pend_addr;
    const bool head_done = ic_last.icache_read_complete && fetch_addr_head.read_valid && fetch_addr_head.fetch_address == ic_last.fetch_pc;
    if (ic_last.icache_read_complete && nv && in.rd->q.pend_addr == ic_last.fetch_pc) nv = false;
    if (fetch_addr_head.read_valid && !head_done) { nv = true; na = fetch_addr_head.fetch_address; }
    if (out.global_refetch || out.global_reset) nv = false;
    out.front_state.d.pend_valid = nv; out.front_state.d.pend_addr = na;
  }
  {   // RVC=1 last-half state
    bool nv = lh_updated ? lh_new_valid : in.rd->q.lh_valid;
    // a back-end redirect (or reset) drops the carry; a predecode flush drops it unless the flushed group itself set it (sequential continuation),
    // and the refetch cycle that follows a predecode flush keeps it
    if (out.global_reset || in.in->redirect.valid) nv = false;
    else if (predecode_flush && !(lh_updated && lh_new_valid)) nv = false;
    out.front_state.d.lh_valid = nv; out.front_state.d.lh_pc = lh_updated ? lh_new_pc : in.rd->q.lh_pc; out.front_state.d.lh_data = lh_updated ? lh_new_data : in.rd->q.lh_data;
  }
  out.front_state.d.predecode_refetch = predecode_flush;
  out.front_state.d.pd = pd_next;
  out.front_state.d.predecode_refetch_address = predecode_flush ? flush_address : 0;
  out.front_state.d.fifo_full = (fifo_rd.size == INSTRUCTION_FIFO_SIZE);
  out.front_state.d.fifo_empty = (fifo_rd.size == 0);
  out.front_state.d.fdip_s2_en = out.global_reset ? false : bool(bpu_output.PTAB_write_enable);
  out.front_state.d.fdip_s2_va = out.global_reset ? 0 : bpu_output.predict_next_fetch_address;
  out.front_state.d.fdip_s2_clear = out.global_reset ? false : (out.global_refetch || out.pipe_dec.ovr);
  // ICache F0 -> F1 register: the group assembled in F0 is written into inst_fifo one cycle later
  out.front_state.d.ic_f1_v = !out.global_reset && !out.global_refetch && !predecode_flush && ic_out.icache_read_complete;
  out.front_state.d.ic_f1_entry = *in.f1_next_entry;

  FrontTopOut &fo = *out.out;
  fo = {};
  for (int i = 0; i < BACKEND_FETCH_WIDTH; ++i) {
    fo.instructions[i] = INST_NOP;
    fo.page_fault_inst[i] = false;
    fo.pf_inst_hi[i] = false;
    fo.inst_valid[i] = false;
  }

  // Unified FTQ-64 S0 allocate / S2-override tail drop / ICache issue pop
  fo.ftq_s0.drop_tail_n = (!out.global_reset && !out.global_refetch && out.pipe_dec.ovr) ? out.pipe_dec.squash_n : 0;
  if (bpu_output.icache_read_valid && bpu_can_run && !out.global_reset) {
    fo.ftq_s0.wr_en = true;
    fo.ftq_s0.addr = bpu_output.fetch_address;
  }
  fo.ftq_s0.ifu_pop = out.fetch_addr_read_enable;

  // Unified FTQ-64 S2 fill (prediction + blk_id written once at s2_ptr) & S3 pure-FF in-place patch / can_skip_mask
  if (bpu_output.s3_valid && !out.global_reset && !out.global_refetch) {
    fo.ftq_s2.s3_valid = true;
    fo.ftq_s2.s3_can_skip_mask = bpu_output.s3_can_skip_mask;
  }
  if (out.pipe_dec.sc_patch && !out.global_reset && !out.global_refetch) {
    fo.ftq_s2.sc_patch_en = true;
    fo.ftq_s2.sc_next_pc = out.pipe_dec.sc_out.next;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      fo.ftq_s2.sc_pred_dir[i] = out.pipe_dec.sc_out.dir[i];
    }
  }
  if (out.s2_wr_en) {
    fo.ftq_s2.wr_en = true;
    fo.ftq_s2.next_pc = bpu_output.predict_next_fetch_address;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      fo.ftq_s2.pred_dir[i] = bpu_output.out_pred_dir[i];
      fo.ftq_s2.slot_pc[i] = bpu_output.out_pred_base_pc + (i * SLOT_BYTES);
    }
    fo.ftq_s2.blk_id = bpu_output.out_blk_id;
    fpr_ptab(fo.ftq_s2);
  }

  // Unified FTQ-64 Predecode in-place update + direct delivery to Front2Back (no front2back_fifo)
  if (out.fifo_read_enable) {
    auto classify_slot_kind = [](inst_word_t inst, bool pf) -> uint8_t {
      if (pf) return BR_NONCTL;
      const uint32_t op = inst & 0x7fu;
      const uint32_t rd = (inst >> 7) & 0x1fu;
      const uint32_t rs1 = (inst >> 15) & 0x1fu;
      const uint32_t imm = (inst >> 20) & 0xfffu;
      if (op == 0x63u) return BR_DIRECT;
      if (op == 0x6fu) return (rd == 1u) ? BR_CALL : BR_JAL;
      if (op == 0x67u) return (rs1 == 1u && rd == 0u && imm == 0u) ? BR_RET : ((rd == 1u) ? BR_ICALL : BR_IDIRECT);
      return BR_NONCTL;
    };
    bool no_taken = true;
    int nslots = 0;
    uint16_t br_mask = 0;
    uint8_t end_off = 0;
    bool end_taken = false;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      const bool v = no_taken && fifo_head.inst_valid[i];
      const bool tk = v && checker_out.predict_dir_corrected[i];
      if (tk) { no_taken = false; end_taken = true; }
      const uint8_t sk = classify_slot_kind(fifo_head.instructions[i], fifo_head.page_fault_inst[i]);
      fo.inst_valid[i] = v;
      fo.instructions[i] = fifo_head.instructions[i];
      fo.pc[i] = grp_ptab.predict_base_pc[i];
      fo.is_rvc[i] = fifo_head.is_rvc[i];
      fo.page_fault_inst[i] = fifo_head.page_fault_inst[i];
      fo.pf_inst_hi[i] = fifo_head.pf_inst_hi[i];
      fo.predict_dir[i] = checker_out.predict_dir_corrected[i];
      fo.ftq_pd.slot_pc[i] = grp_ptab.predict_base_pc[i];
      fo.ftq_pd.is_rvc[i] = fifo_head.is_rvc[i];
      fo.ftq_pd.pred_dir[i] = tk;
      fo.ftq_pd.slot_kind[i] = sk;
      if (v && sk != BR_NONCTL) br_mask |= static_cast<uint16_t>(1u << i);
      if (v) { nslots = i + 1; end_off = static_cast<uint8_t>(i); }
    }
    fo.FIFO_valid = (nslots > 0);
    fo.ftq_idx = ftq ? ftq->pd_idx() : 0;
    fo.predict_next_fetch_address = checker_out.predict_next_fetch_address_corrected;
    fo.ftq_pd.fire = true;
    fo.ftq_pd.flush = predecode_flush;
    fo.ftq_pd.empty_blk = (nslots == 0);
    fo.ftq_pd.next_pc = checker_out.predict_next_fetch_address_corrected;
    fo.ftq_pd.br_mask = br_mask;
    fo.ftq_pd.end_off = end_off;
    fo.ftq_pd.end_taken = end_taken;
  }

  // PMU frontend delivery split (EXP-025): how many instructions of this cycle's fetch group the back end gets, and why the other slots are empty
  {
    const uint64_t cyc = ctx ? ctx->perf.cycle : 0;
    const uint64_t last_refetch = out.global_refetch ? cyc : in.rd->q.pmu_last_refetch;
    out.front_state.d.pmu_last_refetch = last_refetch;
    PmuFrontSignals &pf = g_pmu_front;
    pf.feo_ready = in.in->ctrl.fifo_read_enable;
    pf.feo_n = 0;
    pf.feo_cause = 0;
    if (pf.feo_ready) {
      int last = -1;
      for (int j = 0; j < FETCH_WIDTH; j++) {
        if (fo.FIFO_valid && fo.inst_valid[j]) { pf.feo_n++; last = j; }
      }
      if (pf.feo_n > 0) {
        if (pf.feo_n < FETCH_WIDTH) {
          const uint32_t line = ICACHE_LINE_SIZE;
          if (fo.predict_dir[last]) pf.feo_cause = PMU_FEO_LOSS_TAKEN;
          else if (((fo.pc[last] + 4u) & ~(line - 1u)) != (fo.pc[last] & ~(line - 1u))) pf.feo_cause = PMU_FEO_LOSS_LINE;
          else pf.feo_cause = PMU_FEO_LOSS_SHORTOTH;
        }
      } else if (out.global_refetch || cyc - last_refetch <= 6) pf.feo_cause = PMU_FEO_LOSS_REFETCH;
      else if (ic_last.perf_miss_busy) pf.feo_cause = PMU_FEO_LOSS_ICMISS;
      else if (predecode_flush) pf.feo_cause = PMU_FEO_LOSS_PDFLUSH;
      else if ((!ftq || ftq->fa_empty()) && !bpu_output.icache_read_valid) {
        if (out.pipe_dec.ovr) pf.feo_cause = PMU_FEO_LOSS_OVR_SD;
        else if (*in.pmu_l1_ovr) pf.feo_cause = PMU_FEO_LOSS_OVR_L1;
        else if ((ftq && ftq->ftq_full()) || *in.pmu_ptab_stall) pf.feo_cause = PMU_FEO_LOSS_PTABSTALL;
        else pf.feo_cause = PMU_FEO_LOSS_BPUOTHER;
      }
      else if (!ic_last.icache_read_ready) pf.feo_cause = PMU_FEO_LOSS_ICNOTRDY;
      else if (in.rd->q.fifo_empty) pf.feo_cause = PMU_FEO_LOSS_IFIFO;
      else if (!ftq || ftq->s2_empty()) pf.feo_cause = PMU_FEO_LOSS_PTABLAG;
      else pf.feo_cause = PMU_FEO_LOSS_F2B;
    }
  }
}

// A predecode flush: the I-cache's invalidate step K, whose outputs replace the fetch step's (ic_k).
void ICacheTop::comb_invalidate() {
  out.ic_k = {};
  if (*in.predecode_flush) invalidate_step(&out.ic_k);
}

// ---- the instruction FIFO port (front-end/front_fifo_ports.h) ----

// The head of the instruction FIFO as the checker sees it: only the slots that agree with the Unified FTQ pd_ptr entry
// are kept; RVC=1 joins the carried half of a straddling instruction (rvc_head_fix).
void InstPort::comb_read() {
  const bool global_reset = *in.global_reset, global_refetch = *in.global_refetch;
  out.fifo_in = {};
  out.fifo_rd = in.rd->fifo_rd_snapshot;
  out.fifo_head = {};
  out.fifo_req.clear_fifo = out.fifo_req.push_en = out.fifo_req.pop_en = false;
  out.rvc_n = 0;
  out.rvc_straddle = false;
  out.carry_low = 0;
  out.grp_ptab = {};
  if (ftq && !ftq->s2_empty()) {
    const FTQEntry &pe = ftq->pd_head();
    out.grp_ptab.predict_next_fetch_address = pe.next_pc;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      out.grp_ptab.predict_dir[i] = pe.pred_taken_mask[i];
      out.grp_ptab.predict_base_pc[i] = pe.slot_pc[i];
    }
  }
  out.fifo_in.reset = global_reset;
  out.fifo_in.refetch = global_refetch;
  out.fifo_in.read_enable = *in.fifo_read_enable;
  fifo->read(out.fifo_in, out.fifo_rd, out.fifo_head, out.fifo_req);
  if (*in.fifo_read_enable) {
    // Only the slots whose pc agrees with the PTAB entry are usable
    bool cut = false, dropped_valid = false;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      if (!cut && out.fifo_head.inst_valid[i] && out.fifo_head.pc[i] != out.grp_ptab.predict_base_pc[i]) cut = true;
      if (cut) {
        if (out.fifo_head.inst_valid[i]) dropped_valid = true;
        out.fifo_head.inst_valid[i] = false; out.fifo_head.predecode_type[i] = PREDECODE_NON_BRANCH; out.fifo_head.predecode_target_address[i] = 0;
      }
    }
    if (dropped_valid) {  // the group lost valid slots: restore up16 from the unmasked new last slot & fix seq_next_pc
      int last = -1;
      for (int i = 0; i < FETCH_WIDTH; i++) if (out.fifo_head.inst_valid[i]) last = i;
      if (last >= 0) {
        out.fifo_head.seq_next_pc = out.fifo_head.pc[last] + SLOT_BYTES;
        out.fifo_head.up16 = uint16_t(out.fifo_head.instructions[last] >> 16);
        out.fifo_head.up_ok = true;
      }
    }
    if constexpr (kRvc) {
      const RvcHeadFix hf = rvc_head_fix(out.fifo_head, out.grp_ptab, in.rd->q.lh_valid, in.rd->q.lh_pc, in.rd->q.lh_data);
      out.rvc_n = hf.n; out.rvc_straddle = hf.straddle; out.carry_low = hf.low;
    }

  }
}

void InstPort::comb_write() {
  const bool global_reset = *in.global_reset, global_refetch = *in.global_refetch;
  const ICacheOut &ic_out = *in.ic_out;

  // F1: write last cycle's group into inst_fifo; F0: assemble this cycle's group into the F1 register
  out.f1_next_entry = {};
  if (in.rd->q.ic_f1_v && !in.rd->q.fifo_full && !global_reset && !global_refetch) {
    out.fifo_in.wdata = in.rd->q.ic_f1_entry;
    fifo->write(out.fifo_in, out.fifo_rd, out.fifo_req);
  }
  if (!ic_out.icache_read_complete || global_reset || global_refetch) return;
  InstFifoEntry entry{};
  // Same-Page Line-Straddle 2-Fetch: when a 32B block crosses a 64B cache-line boundary within the same 4KB page,
  // read the next sequential 64B line (always a different ICache bank, same physical page -> zero 2nd ITLB lookup!).
  inst_word_t grp[FETCH_WIDTH]; pc_t gpc[FETCH_WIDTH]; wire<1> gv[FETCH_WIDTH], gpf[FETCH_WIDTH];
  for (int i = 0; i < FETCH_WIDTH; i++) { grp[i] = ic_out.fetch_group[i]; gpc[i] = ic_out.fetch_pc + (i * SLOT_BYTES); gv[i] = ic_out.inst_valid[i]; gpf[i] = ic_out.page_fault_inst[i]; }
  const uint32_t off6 = static_cast<uint32_t>(ic_out.fetch_pc & (ICACHE_LINE_SIZE - 1u));
  const bool same_page_next = (((ic_out.fetch_pc >> 6) & 0x3fu) != 0x3fu);
  const bool straddle = (off6 > FETCH_WIDTH * SLOT_BYTES) && same_page_next;
  const bool tail_next = (off6 == FETCH_WIDTH * SLOT_BYTES) && same_page_next;
  const int str_a_len = straddle ? static_cast<int>((ICACHE_LINE_SIZE - off6) >> SLOT_SHIFT) : 0;
  const int str_b_len = straddle ? (FETCH_WIDTH - str_a_len) : (tail_next ? 1 : 0);
  const pc_t str_addr2 = (ic_out.fetch_pc & ~static_cast<pc_t>(ICACHE_LINE_SIZE - 1u)) + ICACHE_LINE_SIZE;
  const bool want_pair = straddle && str_a_len > 0 && str_a_len < FETCH_WIDTH && !ic_out.page_fault_inst[0] && !ic_out.fetch_single_word && ic_out.inst_valid[str_a_len - 1];
  const bool want_tail = tail_next && !ic_out.page_fault_inst[0] && !ic_out.fetch_single_word && ic_out.inst_valid[FETCH_WIDTH - 1];
  bool tail_ok = false;
  uint16_t tail_up16 = 0;
  if (want_pair) {
    uint32_t w2[FETCH_WIDTH];
    int actual_b = 0;
    const bool ok = icache->fetch_second(ic_out.fetch_pc, ic_out.fetch_paddr, str_addr2, str_b_len, w2, actual_b);
    if (ok && actual_b > 0) {
      grp[str_a_len - 1] = (grp[str_a_len - 1] & 0xffffu) | ((w2[0] & 0xffffu) << 16);
    }
    for (int i = str_a_len; i < FETCH_WIDTH; i++) {
      const int j = i - str_a_len;
      gpc[i] = str_addr2 + SLOT_BYTES * j;
      gv[i] = ok && j < actual_b; gpf[i] = false; grp[i] = ok && j < actual_b ? w2[j] : INST_NOP;
    }
    if (!ok) for (int i = str_a_len; i < FETCH_WIDTH; i++) gv[i] = false;
  } else if (want_tail) {
    uint32_t w2[FETCH_WIDTH];
    int actual_b = 0;
    const bool ok = icache->fetch_second(ic_out.fetch_pc, ic_out.fetch_paddr, str_addr2, 1, w2, actual_b);
    if (ok && actual_b > 0) {
      tail_ok = true;
      tail_up16 = uint16_t(w2[0] & 0xffffu);
    }
  }
  uint16_t rvc_up16 = 0; bool rvc_up_ok = false;
  if constexpr (kRvc) {   // C910-style carry: the window of the last slot of a group has no upper half (a 32-bit instruction starting there is carried to the next group)
    int nv = 0;
    while (nv < FETCH_WIDTH && gv[nv]) nv++;
    if (nv > 0) {
      // the upper half of the last window is in the same cache line (or next same-page line for off6==32): the fetch can deliver it with the group
      if (tail_ok && nv == FETCH_WIDTH) {
        rvc_up16 = tail_up16;
        rvc_up_ok = true;
      } else {
        rvc_up16 = uint16_t(grp[nv - 1] >> 16);
        rvc_up_ok = !ic_out.fetch_single_word && ((gpc[nv - 1] + SLOT_BYTES) & (ICACHE_LINE_SIZE - 1u)) != 0;
      }
      grp[nv - 1] &= 0xffffu;
    }
  }
  entry.up16 = rvc_up16; entry.up_ok = rvc_up_ok;
  for (int i = 0; i < FETCH_WIDTH; i++) {
    entry.raw16[i] = uint16_t(grp[i] & 0xffffu);
    entry.instructions[i] = grp[i];
    entry.pc[i] = gpc[i];
    entry.page_fault_inst[i] = gpf[i];
    entry.inst_valid[i] = gv[i];
    if (gv[i]) {
      if constexpr (kRvc) {   // the window at this slot is a 16-bit instruction when its low bits are not 11: expand it (an illegal encoding keeps its original 16-bit bits for mtval/stval)
        if ((grp[i] & 3u) != 3u) {
          uint32_t ex = 0;
          const uint16_t h16 = static_cast<uint16_t>(grp[i] & 0xffffu);
          entry.is_rvc[i] = true;
          grp[i] = rvc::expand(h16, ex) ? ex : uint32_t(h16);
          entry.instructions[i] = grp[i];
        }
      }
      const PredecodeResult result = predecode(grp[i], gpc[i]);
      entry.predecode_type[i] = result.type;
      entry.predecode_target_address[i] = result.target_address;
    } else {
      entry.predecode_type[i] = PREDECODE_NON_BRANCH;
      entry.predecode_target_address[i] = 0;
    }
  }
  if constexpr (kRvc) {   // instruction starts: from slot 0 (start_a) or, when slot 0 is the second half of the previous block's last instruction, from slot 1 (start_b)
    int n = 0;
    while (n < FETCH_WIDTH && gv[n]) n++;
    for (int pass = 0; pass < 2; pass++) {
      wire<1> *st = pass ? entry.start_b : entry.start_a;
      int pos = pass;
      while (pos < n) {
        st[pos] = true;
        pos += entry.is_rvc[pos] ? 1 : 2;
      }
    }
  }
  if (want_pair) {   // line straddle: next pc after the last valid slot (the group continues into the next line)
    int last = -1;
    for (int i = 0; i < FETCH_WIDTH; i++) if (entry.inst_valid[i]) last = i;
    entry.seq_next_pc = entry.pc[last] + SLOT_BYTES;   // the position after the last slot (RVC=1: a straddling last instruction continues there)
  } else
  entry.seq_next_pc = sequential_next_pc(ic_out.fetch_pc, ic_out.inst_valid);

  out.f1_next_entry = entry;
}

// The front end's BPU phase (front-end/BPU/BPU_pipe.h).
void bpuf::BpuPipe::comb_front() {
  out = {};
  const bool global_reset = *in.global_reset, global_refetch = *in.global_refetch;
  const Decision &pipe_dec = *in.pipe_dec;

  fpr::set_cycle(ctx ? ctx->perf.cycle : 0);
  const bool bpu_stall = ftq ? ftq->ftq_full() : false;
  out.bpu_can_run = (!bpu_stall || global_reset || global_refetch);

  bpuf::InputPayload bpu_input{};
  bpu_input.refetch = global_refetch;
  bpu_input.refetch_pd = global_refetch && !in.in->redirect.valid;
  bpu_input.rf_valid = in.in->redirect.valid && in.in->redirect.rf_valid;
  bpu_input.rf_blk = in.in->redirect.rf_blk; bpu_input.rf_slot = in.in->redirect.rf_slot; bpu_input.rf_type = in.in->redirect.rf_type; bpu_input.rf_pc = in.in->redirect.rf_pc; bpu_input.rf_is_rvc = in.in->redirect.rf_is_rvc;
  bpu_input.pd = in.rd->q.pd;
  bpu_input.refetch_address = in.in->redirect.valid ? in.in->redirect.address : in.rd->q.predecode_refetch_address;
  bpu_input.icache_read_ready = !bpu_stall;
  bpu_input.train_valid = in.in->train.valid;
  bpu_input.train_pc = in.in->train.base_pc;
  bpu_input.train_is_rvc = in.in->train.is_rvc;
  bpu_input.train_actual_dir = in.in->train.actual_dir;
  bpu_input.train_br_type = in.in->train.br_type;
  bpu_input.train_target = in.in->train.target;
  bpu_input.train_pred_dir = in.in->train.pred_dir;
  bpu_input.train_blk_id = in.in->train.blk_id;
  bpu_input.arch_taken_valid = in.in->arch.taken_valid;
  bpu_input.arch_hsym = in.in->arch.hsym;
  bpu_input.arch_ras_op = in.in->arch.ras_op;
  bpu_input.arch_ras_val = in.in->arch.ras_val;

  out.bpu_seq_txn.valid = true;
  out.bpu_seq_txn.reset = in.in->ctrl.reset;
  if (in.in->ctrl.reset) {
    out.bpu_output.fetch_address = RESET_PC;
  } else {
    comb_cycle(bpu_input, pipe_dec, out.bpu_output);
  }
  out.pmu_l1_ovr = txn_d_.pmu_l1_ovr;
  out.pmu_ptab_stall = txn_d_.pmu_ptab_stall;
}

// The front end's fetch step (front-end/icache/icache_top.h).
void ICacheTop::comb_fetch() {
  out.ic_in = {};   // (its ports to the AXI interconnect, the D-cache probe and the walker stay bound)
  out.ic_out = {};
  out.ic_k = {};
  const bool global_reset = *in.global_reset, global_refetch = *in.global_refetch;
  const FetchAddrFifoOut &fetch_addr_head = *in.fetch_addr_head;

  out.ic_in.reset = global_reset;
  out.ic_in.refetch = global_refetch;
  out.ic_in.itlb_flush = in.in->ctrl.itlb_flush;
  out.ic_in.fence_i = in.in->ctrl.fence_i;
  out.ic_in.invalidate_req = false;
  out.ic_in.icache_read_valid = fetch_addr_head.read_valid;
  out.ic_in.fetch_address = fetch_addr_head.read_valid ? fetch_addr_head.fetch_address : 0;
  out.ic_in.pre_rd_valid = fetch_addr_head.pre_rd_valid;
  out.ic_in.pre_rd_pc_lo = fetch_addr_head.pre_rd_pc_lo;
  comb_calc(&out.ic_in, &out.ic_out);
  g_pmu_front.icache_req_fire = out.ic_out.perf_req_fire;
  g_pmu_front.icache_miss_issue = out.ic_out.perf_miss_event;
  g_pmu_front.icache_miss_busy = out.ic_out.perf_miss_busy;
  g_pmu_front.itlb_access = out.ic_out.perf_itlb_hit || out.ic_out.perf_itlb_miss || out.ic_out.perf_itlb_fault;
  g_pmu_front.itlb_miss = out.ic_out.perf_itlb_miss;
}

// The predecode check (front-end/front_checker.h).
void FrontChecker::comb() {
  out = {};
  const bool fifo_read_enable = *in.fifo_read_enable;
  const InstFifoOut &fifo_head = *in.fifo_head;
  const PtabOut &grp_ptab = *in.grp_ptab;
  const int rvc_n = *in.rvc_n;
  const bool rvc_straddle = *in.rvc_straddle;
  const uint16_t carry_low = *in.carry_low;

  if (!fifo_read_enable) return;
  PredecodeCheckerIn checker_in;
  checker_input(fifo_head, grp_ptab, checker_in);
  predecode_check(checker_in, out.checker_out);
  if (out.checker_out.predecode_flush_enable) {
    out.predecode_flush = true;
    out.flush_address = out.checker_out.predict_next_fetch_address_corrected;
  }
  if constexpr (kRvc) {   // the next group starts with the second half of this group's last instruction if it straddles and the fetch continues sequentially
    bool any_taken = false;
    for (int i = 0; i < FETCH_WIDTH; i++) if (fifo_head.inst_valid[i] && out.checker_out.predict_dir_corrected[i]) any_taken = true;
    out.lh_updated = true;
    out.lh_new_pc = fifo_head.pc[rvc_n > 0 ? rvc_n - 1 : 0] + (rvc_n > 0 ? SLOT_BYTES : 0);   // the position after the group's last slot
    // a predecode flush that continues sequentially (corrected target = the end of this group) keeps the carry: the refetched group still begins with the
    // second half of the straddling instruction
    out.lh_new_data = carry_low;
    out.lh_new_valid = rvc_straddle && !any_taken && (!out.checker_out.predecode_flush_enable || out.checker_out.predict_next_fetch_address_corrected == out.lh_new_pc);
  }
  {  // BPO_PDCKPT: report the check, and the history / RAS effect of the corrected block, to the BPU next cycle
    out.pd_next = bpuf::PdInfo{};
    out.pd_next.valid = true;
    out.pd_next.flush = out.predecode_flush;
    if (out.predecode_flush) {
      for (int i = 0; i < FETCH_WIDTH; i++) {   // a taken prediction on an instruction that is not a branch (a dropped slot is not one: the carried instruction may be)
        if (fifo_head.inst_valid[i] && grp_ptab.predict_dir[i] && fifo_head.predecode_type[i] == PREDECODE_NON_BRANCH) {
          out.pd_next.nb_valid = true; out.pd_next.nb_pc = fifo_head.pc[i]; break;
        }
      }
      for (int i = 0; i < FETCH_WIDTH; i++) {   // the first taken branch of the corrected block: its history symbol and RAS effect
        if (!fifo_head.inst_valid[i]) continue;
        const predecode_type_t ty = fifo_head.predecode_type[i];
        if (ty == PREDECODE_NON_BRANCH) continue;
        if (!out.checker_out.predict_dir_corrected[i]) continue;
        const pc_t pc = fifo_head.pc[i]; const uint32_t inst = fifo_head.instructions[i];
        const pc_t tgt = (ty == PREDECODE_JALR) ? pc_t(grp_ptab.predict_next_fetch_address) : pc_t(fifo_head.predecode_target_address[i]);
        out.pd_next.bits |= uint8_t(bpuf::hist_sym(pc, tgt)) << out.pd_next.nbits; out.pd_next.nbits += bpuf::HSYM_BITS;
        const uint32_t rd_ = (inst >> 7) & 31, rs1 = (inst >> 15) & 31;
        if (ty == PREDECODE_JAL && rd_ == 1) { out.pd_next.ras_op = 1; out.pd_next.ras_val = pc + ilen_of(fifo_head.is_rvc[i]); }
        else if (ty == PREDECODE_JALR && rd_ == 0 && rs1 == 1 && (inst >> 20) == 0) out.pd_next.ras_op = 2;
        break;
      }
    }
  }
}

// The modules' ports, bound once: each input at the output of the module that drives it (a port carries the name of
// its wire)
FrontCore::FrontCore() {
  inst_port.fifo = &inst_fifo;
  ctrl.bpu_pipe = &bpu_pipe;
  ctrl.icache = &icache;
  inst_port.icache = &icache;
  checker.in.fifo_read_enable = &ctrl.out.fifo_read_enable;
  checker.in.fifo_head = &inst_port.out.fifo_head;
  checker.in.grp_ptab = &inst_port.out.grp_ptab;
  checker.in.rvc_n = &inst_port.out.rvc_n;
  checker.in.rvc_straddle = &inst_port.out.rvc_straddle;
  checker.in.carry_low = &inst_port.out.carry_low;
  icache.in.global_reset = &ctrl.out.global_reset;
  icache.in.global_refetch = &ctrl.out.global_refetch;
  icache.in.fetch_addr_head = &ctrl.out.fetch_addr_head;
  icache.in.predecode_flush = &checker.out.predecode_flush;
  bpu_pipe.in.global_reset = &ctrl.out.global_reset;
  bpu_pipe.in.global_refetch = &ctrl.out.global_refetch;
  bpu_pipe.in.pipe_dec = &ctrl.out.pipe_dec;
  inst_port.in.global_reset = &ctrl.out.global_reset;
  inst_port.in.global_refetch = &ctrl.out.global_refetch;
  inst_port.in.fifo_read_enable = &ctrl.out.fifo_read_enable;
  inst_port.in.ic_out = &icache.out.ic_out;
  ctrl.in.bpu_output = &bpu_pipe.out.bpu_output;
  ctrl.in.bpu_can_run = &bpu_pipe.out.bpu_can_run;
  ctrl.in.fifo_rd = &inst_port.out.fifo_rd;
  ctrl.in.fifo_head = &inst_port.out.fifo_head;
  ctrl.in.grp_ptab = &inst_port.out.grp_ptab;
  ctrl.in.checker_out = &checker.out.checker_out;
  ctrl.in.ic_out = &icache.out.ic_out;
  ctrl.in.ic_k = &icache.out.ic_k;
  ctrl.in.predecode_flush = &checker.out.predecode_flush;
  ctrl.in.lh_new_valid = &checker.out.lh_new_valid;
  ctrl.in.lh_updated = &checker.out.lh_updated;
  ctrl.in.flush_address = &checker.out.flush_address;
  ctrl.in.lh_new_pc = &checker.out.lh_new_pc;
  ctrl.in.lh_new_data = &checker.out.lh_new_data;
  ctrl.in.pd_next = &checker.out.pd_next;
  ctrl.in.f1_next_entry = &inst_port.out.f1_next_entry;
  ctrl.in.pmu_l1_ovr = &bpu_pipe.out.pmu_l1_ovr;
  ctrl.in.pmu_ptab_stall = &bpu_pipe.out.pmu_ptab_stall;
}
FrontCore::~FrontCore() = default;

void FrontCore::set_ftq(const FtqIbuf *ftq) {
  ctrl.ftq = ftq;
  bpu_pipe.ftq = ftq;
  inst_port.ftq = ftq;
}

// The front end's inputs, registers and output (FrontTop's) and the context
void FrontCore::bind(const FrontTopIn *in, const FrontReadData *rd, FrontTopOut *out, SimContext *c) {
  ctx = c;
  bpu_pipe.ctx = c;
  ctrl.ctx = c;
  icache.in.in = in;
  bpu_pipe.in.in = in;
  ctrl.in.in = in;
  bpu_pipe.in.rd = rd;
  inst_port.in.rd = rd;
  ctrl.in.rd = rd;
  ctrl.out.out = out;
}


// All phases of one cycle (init / step_bpu)
void FrontCore::comb() {
  // BEGIN GENERATED by scripts/comb/gen_top_order.py from the module contracts: do not edit
  ctrl.control();
  bpu_pipe.comb_front();
  ctrl.enables();
  inst_port.comb_read();
  icache.comb_fetch();
  inst_port.comb_write();
  checker.comb();
  icache.comb_invalidate();
  ctrl.finish();
  // END GENERATED
}

void FrontCore::read_q(FrontReadData &rd) const {
  rd.q = q_;
  inst_fifo.read_q(rd.fifo_rd_snapshot);
}

void FrontCore::seq(const FrontTopIn &inp, bool next_rf_valid) {
  (void)inp;
  icache.seq();   // first: the I-cache edge comes before everything below that reads the arrays / ITLB (FE_IPF)
  if (bpu_pipe.out.bpu_seq_txn.valid) {
    if (bpu_pipe.out.bpu_seq_txn.reset) bpu_pipe.reset();
    else {
      bpu_pipe.seq(next_rf_valid);
      if (ctx) {
        const auto &sd = bpu_pipe.last_s3_delta();
        auto &st = ctx->perf.bpu_s3_stats;
        st.eval_blks  += sd.eval_blks;
        st.s3_ovr     += sd.s3_ovr;
        st.s2_ovr     += sd.s2_ovr;
        st.bt_flip    += sd.bt_flip;
        st.sc_flip    += sd.sc_flip;
        st.loop_flip  += sd.loop_flip;
        st.rmw_enq    += sd.rmw_enq;
        st.rmw_drop   += sd.rmw_drop;
        st.rmw_rd     += sd.rmw_rd;
        st.rmw_wr     += sd.rmw_wr;
        st.bt_wb_enq  += sd.bt_wb_enq;
        st.bt_wb_drop += sd.bt_wb_drop;
        st.bt_wb_wr   += sd.bt_wb_wr;
        st.s0_idle    += sd.s0_idle;
        st.s0_busy    += sd.s0_busy;
        st.s0_issued         += sd.s0_issued;
        st.s0_ah_v           += sd.s0_ah_v;
        st.s0_ah_cold        += sd.s0_ah_cold;
        st.s0_uftb_hit       += sd.s0_uftb_hit;
        st.s0_aftb_hit       += sd.s0_aftb_hit;
        st.s0_aftb_only      += sd.s0_aftb_only;
        st.s0_both_miss      += sd.s0_both_miss;
        st.s0_aftb_false_hit += sd.s0_aftb_false_hit;
        st.s1_ovr            += sd.s1_ovr;
        st.s2_ovr_miss       += sd.s2_ovr_miss;
        st.s2_ovr_hit        += sd.s2_ovr_hit;
        st.aftb_wr_enq       += sd.aftb_wr_enq;
        st.aftb_wr_done      += sd.aftb_wr_done;
        st.aftb_wr_conflict  += sd.aftb_wr_conflict;
        st.aftb_wr_drop      += sd.aftb_wr_drop;
        st.aftb_ff_enq       += sd.aftb_ff_enq;
        st.aftb_cm_enq       += sd.aftb_cm_enq;
      }
    }
    if (fpr::on() && fpr::in_dump()) bpu_pipe.dump_hist(static_cast<uint32_t>(fpr::cycle()));
  }
  inst_fifo.seq(inst_port.out.fifo_req);
  if (ctrl.out.front_state.valid) {
    pc_t s2c[1];
    int n = 0;
    if (q_.fdip_s2_en) s2c[n++] = q_.fdip_s2_va;
    icache.enqueue_fdip(s2c, n, q_.fdip_s2_clear);
    q_ = ctrl.out.front_state.d;
  }
}
