#include "BackPorts.h"
#include "FtqIbuf.h"
#include "types.h"

#include <cstring>
#include <cstdlib>


FtqPc FtqIbuf::ftq_pc(uint32_t idx, uint32_t off) const {
  const Regs &q = q_;
  const FTQEntry &entry = q.ftq_lookup_entries[idx];
  FtqPc r;
  r.pc = entry.slot_pc[off];
  r.is_rvc = entry.slot_rvc[off];
  r.pred_taken = entry.pred_taken_mask[off];
  r.next_pc = entry.next_pc;
  return r;
}

// Unified FTQ-64: single 64-entry ring shared by BPU S0 (bpu_ptr), ICache (ifu_ptr),
// BPU S2 (s2_ptr), Predecode (pd_ptr), and Commit (comm_ptr).

// Drop every block younger than the one holding the mispredicted branch.
void FtqIbuf::ftq_recover(int new_tail) {
  const uint32_t tail = static_cast<uint32_t>(new_tail) & (FTQ_SIZE - 1);
  const uint32_t discarded = (q_.bpu_ptr - tail) & (FTQ_SIZE - 1);
  for (uint32_t i = 0; i < discarded; i++) {
    const uint32_t idx = (tail + i) & (FTQ_SIZE - 1);
    q_.ftq_valid[idx] = false;
    q_.ftq_lookup_entries[idx].empty_blk = false;
  }
  q_.pd_ptr = q_.s2_ptr = q_.ifu_ptr = q_.bpu_ptr = tail;
  q_.fresh_v = false;
}

void FtqIbuf::ftq_flush() {
  // Preserve committed blocks [train_ptr .. comm_ptr-1] for in-place BPU training drain;
  // discard all speculative/uncommitted entries >= comm_ptr.
  const uint32_t tail = q_.comm_ptr;
  const uint32_t discarded = (q_.bpu_ptr - tail) & (FTQ_SIZE - 1);
  for (uint32_t i = 0; i < discarded; i++) {
    const uint32_t idx = (tail + i) & (FTQ_SIZE - 1);
    q_.ftq_valid[idx] = false;
    q_.ftq_lookup_entries[idx].empty_blk = false;
  }
  q_.pd_ptr = q_.s2_ptr = q_.ifu_ptr = q_.bpu_ptr = tail;
  q_.fresh_v = false;
  q_.fresh_slot = 0;
}

void FtqIbuf::ftq_reset_all() {
  q_.train_ptr = q_.comm_ptr = q_.pd_ptr = q_.s2_ptr = q_.ifu_ptr = q_.bpu_ptr = 0;
  q_.fresh_v = false;
  q_.fresh_slot = 0;
  for (int i = 0; i < FTQ_SIZE; i++) {
    q_.ftq_valid[i] = false;
    q_.ftq_lookup_entries[i].empty_blk = false;
  }
}

void FtqIbuf::init() {
  q_.ibuf.init();
  q_.flush_q = false;
  q_.train_ptr = q_.comm_ptr = q_.pd_ptr = q_.s2_ptr = q_.ifu_ptr = q_.bpu_ptr = 0;
  q_.fresh_v = false;
  q_.fresh_slot = 0;
  push_count = 0;
  push_bypass = false;
  for (int i = 0; i < FTQ_SIZE; i++) {
    q_.ftq_lookup_entries[i] = FTQEntry();
    q_.ftq_valid[i] = false;
  }
}

// Publish the oldest DECODE_WIDTH buffered instructions to decode.
void FtqIbuf::begin_cycle() {
  const Regs &q = q_;

  const int n = q.ibuf.count() < DECODE_WIDTH ? q.ibuf.count() : DECODE_WIDTH;
  for (int i = 0; i < DECODE_WIDTH; i++) out.pre_issue.entries[i] = i < n ? q.ibuf.peek(i) : InstructionBufferEntry{};

  out.pre2front.ready = false;
  for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) out.pre2front.fire[i] = false;
  push_count = 0;
  push_bypass = false;
}

// Accept one checked fetch block per cycle if the instruction buffer has room for all its instructions;
// its FTQ entry already lives at in.top_in->ftq_idx (allocated at BPU S0, filled at S2, updated at Predecode).
void FtqIbuf::comb_accept_front() {
  const Regs &q = q_;
  begin_cycle();   // the first phase of the cycle: default outputs
  if (in.idu_br_latch->mispred || q.flush_q) return;  // the cycle after a mispredict / flush: ready stays false

  int incoming = 0;
  for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) incoming += in.top_in->valid[i] ? 1 : 0;

  out.pre2front.ready = q.ibuf.can_accept(incoming);
  if (!out.pre2front.ready || incoming == 0) return;

  const uint32_t ftq_idx = in.top_in->ftq_idx;

  int last = -1;
  for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) {
    out.pre2front.fire[i] = in.top_in->valid[i];
    if (in.top_in->valid[i]) last = i;
  }
  for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) {
    if (!in.top_in->valid[i]) continue;
    InstructionBufferEntry &e = push_entries[push_count++];
    e.valid = true;
    e.inst = in.top_in->inst[i];
    e.pc = in.top_in->pc[i];
    e.is_rvc = in.top_in->is_rvc[i];
    e.page_fault_inst = in.top_in->page_fault_inst[i];
    e.pf_inst_hi = in.top_in->pf_inst_hi[i];
    e.ftq_idx = ftq_idx;
    e.ftq_offset = i;
    e.ftq_is_last = (i == last);
    e.uop_id = uop_alloc();
  }
  if (q.ibuf.count() == 0 && push_count > 0) {
    push_bypass = true;
    for (int i = 0; i < DECODE_WIDTH; i++) out.pre_issue.entries[i] = i < push_count ? push_entries[i] : InstructionBufferEntry{};
  }
}

// The clock edge: update Unified FTQ-64 pointers/arrays (train_ptr drain + flush > mispred > S0/IFU/S2/S3/PD/Commit) and ibuf.
void FtqIbuf::seq() {
  const bool flush = in.rob_bcast->flush, flush_now = in.rob_bcast->flush_now;
  const bool mispred = in.idu_br_latch->mispred;
  q_.flush_q = flush;   // the next cycle sees this cycle's ROB flush (accept_front stays closed)

  // ---- 0. In-place train_ptr drain (always runs on committed blocks [train_ptr .. comm_ptr-1]) ----
  if (q_.train_ptr != q_.comm_ptr) {
    const uint32_t tidx = q_.train_ptr;
    FTQEntry &te = q_.ftq_lookup_entries[tidx];
    const uint32_t lag = (q_.comm_ptr - q_.train_ptr) & (FTQ_SIZE - 1);
    const uint32_t tot_tr = (q_.bpu_ptr - q_.train_ptr) & (FTQ_SIZE - 1);
    const uint16_t mask = te.need_train_mask;
    const uint16_t rem = (mask != 0) ? static_cast<uint16_t>(mask & ~(1u << __builtin_ctz(mask))) : 0;
    const bool adv = (rem == 0) || (lag > FTQ_TRAIN_LAG) || (tot_tr >= (FTQ_SIZE - 2));
    if (adv) {
      q_.ftq_valid[tidx] = false;
      te.empty_blk = false;
      te.need_train_mask = 0;
      q_.train_ptr = (tidx + 1) & (FTQ_SIZE - 1);
    } else {
      te.need_train_mask = rem;
    }
  }

  if (flush) {
    ftq_flush();
    q_.ibuf.clear();
    return;
  }
  if (mispred && !flush_now) {
    const uint32_t midx = in.idu_br_latch->ftq_idx;
    const uint32_t moff = in.idu_br_latch->ftq_off;
    const uint16_t lower = (moff == 0) ? 0u : static_cast<uint16_t>((1u << moff) - 1u);
    FTQEntry &me = q_.ftq_lookup_entries[midx];
    me.next_pc = in.idu_br_latch->redirect_pc;
    me.end_off = static_cast<uint8_t>(moff);
    me.end_taken = in.idu_br_latch->br_taken;
    me.need_train_mask = static_cast<uint16_t>((me.need_train_mask & lower) | (1u << moff));
    ftq_recover((midx + 1) & (FTQ_SIZE - 1));
    q_.ibuf.clear();
    return;
  }

  // ---- 1. S0 allocate / S2-or-S3-override tail drop / ICache issue pop ----
  const FtqFrontS0Req &s0 = in.top_in->ftq_s0;
  if (s0.drop_tail_n > 0) {
    const uint32_t avail = (q_.bpu_ptr - q_.ifu_ptr) & (FTQ_SIZE - 1);
    Assert(s0.drop_tail_n <= avail && "Unified FTQ-64 drop_tail_n exceeded unfetched entries");
    const uint32_t n = s0.drop_tail_n < avail ? s0.drop_tail_n : avail;
    for (uint32_t i = 0; i < n; i++) {
      const uint32_t idx = (q_.bpu_ptr - 1 - i) & (FTQ_SIZE - 1);
      q_.ftq_valid[idx] = false;
      q_.ftq_lookup_entries[idx].empty_blk = false;
    }
    q_.bpu_ptr = (q_.bpu_ptr - n) & (FTQ_SIZE - 1);
  }
  if (s0.wr_en) {
    Assert(((q_.bpu_ptr - q_.comm_ptr) & (FTQ_SIZE - 1)) < (FTQ_SIZE - 1) && "Unified FTQ-64 overflow");
    const uint32_t idx = q_.bpu_ptr;
    FTQEntry &e = q_.ftq_lookup_entries[idx];
    e = FTQEntry();
    e.fetch_addr = s0.addr;
    e.empty_blk = false;
    q_.ftq_valid[idx] = true;
    q_.fresh_v = true;
    q_.fresh_slot = idx;
    q_.bpu_ptr = (idx + 1) & (FTQ_SIZE - 1);
  } else {
    q_.fresh_v = false;
  }
  if (s0.ifu_pop) {
    Assert(q_.ifu_ptr != q_.bpu_ptr && "Unified FTQ-64 ifu_ptr underflow");
    q_.ifu_ptr = (q_.ifu_ptr + 1) & (FTQ_SIZE - 1);
  }

  // ---- 2. BPU S2 fill (writes prediction + blk_id once at s2_ptr) & S3 in-place patch / can_skip_mask ----
  const FtqFrontS2Req &s2 = in.top_in->ftq_s2;
  const FtqFrontPdReq &pd = in.top_in->ftq_pd;
  const uint32_t s3_idx = (q_.s2_ptr - 1u) & (FTQ_SIZE - 1);
  if (s2.s3_valid && !(pd.fire && q_.pd_ptr == s3_idx)) {
    q_.ftq_lookup_entries[s3_idx].need_train_mask = s2.s3_can_skip_mask;
  }
  if (s2.sc_patch_en) {
    Assert(!(pd.fire && q_.pd_ptr == s3_idx) && "Unified FTQ-64 PD consumed unpatched S3 entry");
    Assert(!s2.wr_en && "Unified FTQ-64 simultaneous S2 write and S3 patch");
    FTQEntry &e = q_.ftq_lookup_entries[s3_idx];
    e.next_pc = s2.sc_next_pc;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      e.pred_taken_mask[i] = s2.sc_pred_dir[i];
    }
  }
  if (s2.wr_en) {
    const uint32_t idx = q_.s2_ptr;
    FTQEntry &e = q_.ftq_lookup_entries[idx];
    e.next_pc = s2.next_pc;
    e.blk_id = s2.blk_id;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      e.slot_pc[i] = s2.slot_pc[i];
      e.pred_taken_mask[i] = s2.pred_dir[i];
    }
    q_.s2_ptr = (idx + 1) & (FTQ_SIZE - 1);
  }

  // ---- 3. Predecode in-place update at pd_ptr (+ frontend-only rollback on predecode flush) ----
  if (pd.fire) {
    const uint32_t idx = q_.pd_ptr;
    FTQEntry &e = q_.ftq_lookup_entries[idx];
    const uint16_t cskip = pd.flush ? 0u : ((s2.s3_valid && idx == s3_idx) ? s2.s3_can_skip_mask : e.need_train_mask);
    e.next_pc = pd.next_pc;
    e.empty_blk = pd.empty_blk;
    e.need_train_mask = static_cast<uint16_t>(pd.br_mask & ~cskip);
    e.end_off = pd.end_off;
    e.end_taken = pd.end_taken;
    for (int i = 0; i < FETCH_WIDTH; i++) {
      e.slot_pc[i] = pd.slot_pc[i];
      e.slot_rvc[i] = pd.is_rvc[i];
      e.pred_taken_mask[i] = pd.pred_dir[i];
      e.slot_kind[i] = pd.slot_kind[i];
    }
    q_.pd_ptr = (idx + 1) & (FTQ_SIZE - 1);
    if (pd.flush) {
      // Frontend-only rollback: preserve entries < pd_ptr (already in ibuf / backend), squash >= pd_ptr
      const uint32_t disc = (q_.bpu_ptr - q_.pd_ptr) & (FTQ_SIZE - 1);
      for (uint32_t i = 0; i < disc; i++) {
        const uint32_t d = (q_.pd_ptr + i) & (FTQ_SIZE - 1);
        q_.ftq_valid[d] = false;
        q_.ftq_lookup_entries[d].empty_blk = false;
      }
      q_.bpu_ptr = q_.ifu_ptr = q_.s2_ptr = q_.pd_ptr;
      q_.fresh_v = false;
    }
  }

  // ---- 4. InstructionBuffer pop / push ----
  int pop_count = 0;
  while (pop_count < DECODE_WIDTH && in.idu_consume->fire[pop_count]) pop_count++;
  int first_push = 0;
  if (push_bypass) {  // the first pop_count pushed entries were consumed by decode in the cycle they arrived
    first_push = pop_count < push_count ? pop_count : push_count;
    pop_count = 0;
    push_bypass = false;
  }
  if (pop_count > 0) q_.ibuf.pop_front(pop_count);
  for (int i = first_push; i < push_count; i++) q_.ibuf.push_back(push_entries[i]);

  // ---- 5. ROB commit retire (flush_now truncates trapping block; normal jumps past highest ftq_is_last + empty_blk) ----
  if (flush_now) {
    if (in.rob_commit->commit_entry[0].valid) {
      const uint32_t tidx = in.rob_commit->commit_entry[0].uop->ftq_idx;
      const uint32_t toff = in.rob_commit->commit_entry[0].uop->ftq_offset;
      const uint16_t lower = (toff == 0) ? 0u : static_cast<uint16_t>((1u << toff) - 1u);
      q_.ftq_lookup_entries[tidx].need_train_mask &= lower;
      q_.ftq_lookup_entries[tidx].end_taken = false;
      const uint32_t next_comm = (toff > 0) ? ((tidx + 1) & (FTQ_SIZE - 1)) : tidx;
      while (q_.comm_ptr != next_comm) {
        q_.ftq_lookup_entries[q_.comm_ptr].empty_blk = false;
        q_.comm_ptr = (q_.comm_ptr + 1) & (FTQ_SIZE - 1);
      }
    }
  } else {
    int last_cm = -1;
    for (int i = 0; i < COMMIT_WIDTH; i++) {
      if (in.rob_commit->commit_entry[i].valid && in.rob_commit->commit_entry[i].uop.ftq_is_last) last_cm = i;
    }
    uint32_t next_comm = q_.comm_ptr;
    if (last_cm >= 0) {
      next_comm = (in.rob_commit->commit_entry[last_cm].uop->ftq_idx + 1) & (FTQ_SIZE - 1);
    }
    while (q_.comm_ptr != next_comm) {
      q_.ftq_lookup_entries[q_.comm_ptr].empty_blk = false;
      q_.comm_ptr = (q_.comm_ptr + 1) & (FTQ_SIZE - 1);
    }
    // Skip at most one leading empty_blk (two consecutive empty straddlers cannot exist)
    if (q_.comm_ptr != q_.pd_ptr && q_.ftq_lookup_entries[q_.comm_ptr].empty_blk) {
      q_.ftq_lookup_entries[q_.comm_ptr].empty_blk = false;
      q_.comm_ptr = (q_.comm_ptr + 1) & (FTQ_SIZE - 1);
    }
    Assert(!(q_.comm_ptr != q_.pd_ptr && q_.ftq_lookup_entries[q_.comm_ptr].empty_blk) &&
           "Two consecutive empty straddler FTQ blocks");
  }
}

// Single-read-port in-place train_ptr drain (EXP-109): pure registered read of q_.ftq_lookup_entries[train_ptr].
void FtqIbuf::comb_train() {
  const Regs &q = q_;
  FtqTrainIO &t = *out.ftq_train;
  t = {};
  if (q.train_ptr == q.comm_ptr) return;

  const uint32_t idx = q.train_ptr;
  const FTQEntry &e = q.ftq_lookup_entries[idx];
  const uint32_t lag = (q.comm_ptr - q.train_ptr) & (FTQ_SIZE - 1);
  const uint32_t tot_tr = (q.bpu_ptr - q.train_ptr) & (FTQ_SIZE - 1);
  const uint16_t mask = e.need_train_mask;

  uint16_t rem = 0;
  if (mask != 0) {
    const uint32_t off = static_cast<uint32_t>(__builtin_ctz(mask));
    rem = static_cast<uint16_t>(mask & ~(1u << off));
    const uint8_t ty = e.slot_kind[off];
    if (ty != BR_NONCTL) {
      const bool act_dir = static_cast<bool>(e.end_taken) && (off == e.end_off);
      const pc_t pc = e.slot_pc[off];
      const bool rvc = static_cast<bool>(e.slot_rvc[off]);
      t.valid = true;
      t.blk_id = e.blk_id;
      t.base_pc = pc;
      t.is_rvc = rvc;
      t.br_type = ty;
      t.pred_dir = e.pred_taken_mask[off];
      t.actual_dir = act_dir;
      t.target = act_dir ? e.next_pc : (pc + ilen_of(rvc));
    }
  }

  const bool adv = (rem == 0) || (lag > FTQ_TRAIN_LAG) || (tot_tr >= (FTQ_SIZE - 2));
  if (adv && e.end_taken) {
    const uint32_t eoff = e.end_off;
    const uint8_t ety = e.slot_kind[eoff];
    if (ety != BR_NONCTL) {
      const pc_t epc = e.slot_pc[eoff];
      const bool ervc = static_cast<bool>(e.slot_rvc[eoff]);
      t.arch_taken_valid = true;
      const uint32_t v = static_cast<uint32_t>(epc >> SLOT_SHIFT) ^
                         static_cast<uint32_t>(e.next_pc >> SLOT_SHIFT) ^
                         (static_cast<uint32_t>(epc >> SLOT_SHIFT) >> 7);
      uint32_t r = 0;
      for (int i = 0; i < 32; i += 3) r ^= (v >> i) & 7u;
      t.arch_hsym = static_cast<uint8_t>(r);
      if (ety == BR_CALL || ety == BR_ICALL) {
        t.arch_ras_op = 1;
        t.arch_ras_val = epc + ilen_of(ervc);
      } else if (ety == BR_RET) {
        t.arch_ras_op = 2;
      }
    }
  }
}

