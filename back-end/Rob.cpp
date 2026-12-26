#include <cstdio>
#include <cstdlib>
#include "Rob.h"
#include "trace_win.h"
#include "Csr.h"
#include "FtqIbuf.h"
#include "IO.h"
#include "RealLsu.h"
#include "SimCpu.h"
#include "BackPorts.h"
#include "config.h"
#include "DseCap.h"
#include "trace_hook.h"
#include "util.h"
#include "Pmu.h"
#include <cstdio>
#include <cstdlib>
#include <iostream>


namespace {
inline bool rob_is_store(const Uop &u) { return u->tma.mem_commit_is_store; }
inline bool rob_is_load(const Uop &u) { return u->tma.mem_commit_is_load; }
inline bool rob_is_page_fault(const Uop &u) { return u.page_fault_inst || u.page_fault_load || u.page_fault_store; }
inline bool rob_is_mem_fault(const Uop &u) { return rob_is_page_fault(u) || u.misalign_load || u.misalign_store; }
// RISC-V semihosting marker: slli x0,x0,0x1f ; ebreak ; srai x0,x0,7. OpenSBI's generic platform probes it and expects a breakpoint
// trap into M mode; every other ebreak still ends the simulation (the bare-metal tests' exit). Same rule as the function model.
inline bool is_semihost_marker(xlen_t pc) {
  return tbhook::mem_read(pc - 4) == 0x01f01013u && tbhook::mem_read(pc + 4) == 0x40705013u;
}
inline bool rob_is_complete(const Uop &u) { return u.cplt_mask == u->expect_mask; }
inline InstType rob_type(const Uop &u) { return decode_inst_type(u->type); }
inline bool rob_is_exception(const Uop &u) { return rob_is_mem_fault(u) || u.illegal_inst || rob_type(u) == ECALL; }
// D01/D02/D05/D07 + Sstc/Zicntr/Zihpm/Sscofpmf/Zawrs/Svinval: ROB-head commit-time privilege/RO/TVM/TW/TSR/counteren check
// against committed CSR status (mirrors RTL rob_pkg::rob_is_sys_priv_illegal / rob_is_csr_word_illegal).
inline bool rob_is_priv_illegal(const Uop &u, uint8_t priv, xlen_t mstatus,
                                bool menvcfg_stce, uint16_t mcounteren, uint16_t scounteren) {
  const InstType t = rob_type(u);
  const bool tvm = ((mstatus >> 20) & 1u) != 0;
  const bool tw  = ((mstatus >> 21) & 1u) != 0;
  const bool tsr = ((mstatus >> 22) & 1u) != 0;
  if (t == CSR) {
    const uint32_t csr_addr = static_cast<uint32_t>(u->csr_idx);
    const uint32_t min_priv = (csr_addr >> 8) & 3u;
    const bool rw_family = (u->func3 == 0b001) || (u->func3 == 0b101);
    const bool csr_we = rw_family || (u->imm != 0);
    const bool ro_we = (((csr_addr >> 10) & 3u) == 3u) && csr_we;
    const bool tvm_satp = (csr_addr == number_satp) && (priv == 1u) && tvm;
    const bool stimecmp_ill = (csr_addr == number_stimecmp) && (priv == 1u) &&
                              !(menvcfg_stce && ((mcounteren & 2u) != 0));
    bool cntr_ill = false;
    if (csr_addr >= number_cycle && csr_addr <= number_hpmcounter31) {
      const uint32_t cbit = csr_addr - number_cycle;
      if (priv == 1u) cntr_ill = (cbit >= 11u) || (((mcounteren >> cbit) & 1u) == 0);
      else if (priv == 0u) cntr_ill = (cbit >= 11u) || ((((mcounteren & scounteren) >> cbit) & 1u) == 0);
    }
    return (priv < min_priv) || ro_we || tvm_satp || stimecmp_ill || cntr_ill;
  }
  if (t == MRET) return priv != 3u;
  if (t == SRET) return (priv == 0u) || (priv == 1u && tsr);
  if (t == SFENCE_VMA) return (priv == 0u) || (priv == 1u && tvm);
  if (t == SFENCE_INVAL) return priv == 0u;
  if (t == WFI) return (priv == 0u) || (priv == 1u && tw);
  if (t == WRS_NTO) return (priv != 3u) && tw;
  return false;
}
inline bool rob_is_wfi(const Uop &u) {
  const InstType t = rob_type(u);
  return t == WFI || t == WRS_NTO;
}
inline bool rob_is_fence(const Uop &u) {
  const InstType t = rob_type(u);
  return t == FENCE || t == FENCE_I || t == SFENCE_VMA || t == SFENCE_INVAL;
}
// Instructions that must retire alone and redirect the front-end.
inline bool rob_is_flush_inst(const Uop &u) {
  const InstType t = rob_type(u);
  return t == CSR || t == ECALL || t == MRET || t == SRET || t == SFENCE_VMA || t == FENCE_I || t == EBREAK ||
         rob_is_exception(u) || u.flush_pipe || u.flush_self;
}
// ROBTR=<lo>:<hi> prints the ROB's dispatches and flushes of the cycles in the range (debug)
#define ROBTR_ON() trace_win::robtr_ok(ctx->perf.cycle)
// A completed load's address must be naturally aligned (only checked when the load did not fault).
inline void check_load_alignment(const Uop &u, const char *msg) {
  if (!rob_is_load(u) || !rob_is_complete(u) || rob_is_exception(u)) return;
  const uint32_t mask = (u->func3 & 3u) == 0 ? 0u : (u->func3 & 3u) == 1 ? 1u : 3u;
  Assert((u.diag_val & mask) == 0 && msg);
}
// Commit statistics and the checkpoint warm-up / measurement window.
void count_commit(SimContext *ctx, const Uop &u) {
  ctx->perf.commit_num++;
  if (is_load(u)) ctx->perf.commit_load_num++;
  if (is_store(u)) ctx->perf.commit_store_num++;
  if (!ctx->is_ckpt) return;
  if (ctx->front_door_pending) {
    // The restore program ends with mret: the measurement counts from the checkpoint's first instruction. The commit
    // counters restart; the cycle count is kept (the memory system uses it as a clock) and its baseline moves.
    if (decode_inst_type(u->type) == MRET) {
      ctx->front_door_pending = false;
      std::cout << "[front-door] restore program committed: " << std::dec << ctx->perf.commit_num << " instructions, "
                << ctx->perf.cycle << " cycles; measuring from here" << std::endl;
      ctx->perf.commit_num = ctx->perf.commit_load_num = ctx->perf.commit_store_num = 0;
      ctx->perf.pmu.reset();
      ctx->perf.cycle_base = ctx->perf.cycle;
      if (ctx->ckpt_warmup_commit_target == 0) ctx->perf.perf_start = true;
    }
    return;
  }
  if (g_dse_active && !g_dse_forked && ctx->perf.commit_num >= g_dse_fork_at) g_dse_fork_pending = true;  // the driver forks after this cycle
  if (!ctx->perf.perf_start && !(g_dse_active && !g_dse_forked) && ctx->perf.commit_num >= ctx->ckpt_warmup_commit_target) {
    std::cout << "[CKPT] O3 warmup done at commit " << std::dec << ctx->perf.commit_num << "/"
              << ctx->ckpt_warmup_commit_target << ". Resetting perf counters and starting measure phase." << std::endl;
    ctx->perf.perf_reset();
    ctx->perf.perf_start = true;
  }
  if (ctx->perf.perf_start && ctx->perf.commit_num >= ctx->ckpt_measure_commit_target)
    ctx->exit_reason = ExitReason::SIMPOINT;
}
}  // namespace

void Rob::init() {
  q_.stall_cycle = 0;
  for (int i = 0; i < ROB_LINE_NUM; i++)
    for (int j = 0; j < ROB_BANK_NUM; j++) q_.entry[j][i].valid = false;
  q_.c_head = q_.c_count = 0;
  q_.c_hflag = false;
  q_.head_inst_valid = false;
  q_.head_incomplete_valid_q = false;
  q_.head_incomplete_rob_idx_q = 0;
}

// Dispatch/CSR handshake: ready/empty, stall when a flush-type instruction heads the ROB, and the top-down
// attribution of the oldest incomplete instruction (core bound vs memory bound vs cache miss).
void Rob::ready() {
  const Regs &q = q_;
  // one scan of the head line (the ROB_BANK_NUM oldest entries): a flush-type instruction in it, its oldest incomplete entry
  bool flush_inst = false;
  head_incomplete_ = -1;
  for (int k = 0; k < ROB_BANK_NUM && k < q.c_count; k++) {
    const int idx = (q.c_head + k) % ROB_NUM;
    const Uop &u = q.cent(idx).uop;
    flush_inst = flush_inst || rob_is_flush_inst(u);
    if (head_incomplete_ < 0 && !rob_is_complete(u)) head_incomplete_ = idx;
  }
  out.rob2dis.stall = flush_inst;
  // top-down attribution: the oldest incomplete instruction is the bottleneck (memory, and a cache miss?)
  const bool mem = head_incomplete_ >= 0 && (rob_is_load(q.cent(head_incomplete_).uop) || rob_is_store(q.cent(head_incomplete_).uop));
  out.rob2dis.tma.head_is_memory = mem;
  out.rob2dis.tma.head_is_miss = mem && in.lsu2rob->tma.miss_mask.test(head_incomplete_);
  out.rob2dis.empty = is_empty();
  out.rob2dis.ready = !is_full();
}


// Commit: the longest completed prefix from the head (at most COMMIT_WIDTH entries), cut by the BPU commit
// credits (below). Flush-type instructions, fences, WFI and interrupts retire alone at
// the head; one of them inside the prefix ends it. Commit slot k is the k-th oldest entry.
void Rob::commit() {
  const Regs &q = q_;
  // the pc of the head (a trap / interrupt / flushing instruction redirects to it): the FTQ read port
  head_pc_ = is_empty() ? FtqPc{} : ftq->ftq_pc(q.cent(q.c_head).uop->ftq_idx, q.cent(q.c_head).uop->ftq_offset);
  auto &bc = out.rob_bcast;
  bc.flush = bc.exception = bc.mret = bc.sret = bc.ecall = bc.breakpoint = bc.fence = bc.fence_i = false;
  bc.interrupt = false;
  bc.flush_self = false;
  bc.page_fault_inst = bc.page_fault_load = bc.page_fault_store = bc.misalign_load = bc.misalign_store = bc.illegal_inst = false;
  out.rob2csr.commit = false;
  out.rob2csr.interrupt_resp = false;
  out.rob2csr.retire_cnt = 0;
  // BPU commit credits: the control-flow instructions of the prefix may not exceed the free BPU update-queue entries and the
  // fetch-block ends may not exceed the free uBTB train-queue entries (the BPU queues drop instead of back-pressuring). Both
  // come from registers only: the BPU occupancy at the start of the cycle minus what this ROB committed last cycle (those
  // commits reach the BPU queues this cycle); conservative, no cross-unit combinational path.

  bc.head_valid = q.c_count > 0;
  bc.head_rob_idx = q.c_count > 0 ? q.c_head : 0;
  bc.head_incomplete_valid = q.head_incomplete_valid_q;
  bc.head_incomplete_rob_idx = q.head_incomplete_rob_idx_q;

  for (int k = 0; k < COMMIT_WIDTH; k++) out.rob_commit.commit_entry[k].valid = false;   // (the uops are written for the committing slots only)

  const bool mispred = in.dec_bcast->mispred;
  const bool ren_walking = static_cast<bool>(in.ren2rob->walking);
  const bool vio_pend = static_cast<bool>(in.lsu2rob->vio_pending) || static_cast<bool>(in.prf2rob->hi_ovf_vio.valid);
  const bool intr = csr_state().interrupt_req();
  const uint8_t cur_priv = static_cast<uint8_t>(csr_state().status.privilege);
  const xlen_t cur_mstatus = csr_state().status.mstatus;
  const bool cur_stce = static_cast<bool>(csr_state().status.menvcfg_stce);
  const uint16_t cur_mcounteren = static_cast<uint16_t>(csr_state().status.mcounteren);
  const uint16_t cur_scounteren = static_cast<uint16_t>(csr_state().status.scounteren);
  int n = 0;
  bool single = false;
  bool h_priv_ill = false;
  if (q.c_count > 0 && !mispred && !ren_walking) {
    const Uop &h = q.cent(q.c_head).uop;
    const bool h_alone = rob_is_flush_inst(h) || rob_is_fence(h) || rob_is_wfi(h);
    h_priv_ill = rob_is_priv_illegal(h, cur_priv, cur_mstatus, cur_stce, cur_mcounteren, cur_scounteren);
    if (intr) {
      single = true;  // the interrupt is taken on the head instruction (it retires with it)
    } else if (vio_pend) {
      // W10A: pause commit 1 cycle while registered vio_req_q marks flush_self in ROB
    } else if (h_alone) {
      single = (h.flush_self || rob_is_complete(h)) && !(rob_is_fence(h) && in.lsu2rob->committed_store_pending) &&
               !((h.illegal_inst || h_priv_ill) && !q.head_inst_valid);
    } else {
      const uint32_t ftq_head = ftq->ftq_head();
      for (int k = 0; k < COMMIT_WIDTH && k < q.c_count; k++) {
        const Uop &u = q.cent((q.c_head + k) % ROB_NUM).uop;
        if (!rob_is_complete(u) || rob_is_flush_inst(u) || rob_is_fence(u) || rob_is_wfi(u)) break;
        if (k > 0 && (((u->ftq_idx - ftq_head) & (FTQ_SIZE - 1)) >= COMMIT_WIDTH)) break;
        n++;
      }
    }
  }
  if (single) n = 1;
  cw_.n = n;
  out.rob2csr.interrupt_resp = single && intr;
  bc.interrupt = single && intr;

  for (int k = 0; k < n; k++) {
    const int idx = (q.c_head + k) % ROB_NUM;
    const Uop &u = q.cent(idx).uop;
    if (!intr && !u.flush_self) check_load_alignment(u, "DUT: Load address misaligned at commit!");
    out.rob_commit.commit_entry[k].valid = true;
    out.rob_commit.commit_entry[k].uop = u;
    if (k == 0 && single && !intr && h_priv_ill) out.rob_commit.commit_entry[k].uop.illegal_inst = true;
  }
  if (single) single_actions(q.cent(q.c_head).uop, h_priv_ill);
  out.rob2csr.retire_cnt = (bc.exception || bc.flush_self) ? 0u : static_cast<uint8_t>(n);


  // the dispatch stage allocates from the tail of the registered state (entries freed this cycle are reused next cycle)
  const int tail = (q.c_head + q.c_count) % ROB_NUM;
  out.rob2dis.enq_idx = tail;
  out.rob2dis.rob_flag = q.c_hflag ^ (q.c_head + q.c_count >= ROB_NUM);
  out.rob2dis.free_cnt = dse_free(g_dse.rob, q.c_count);

  cw_.stall_cycle = (n > 0 ? 0 : q.stall_cycle) + 1;
  if (cw_.stall_cycle > 50000) {
    std::fprintf(stderr, "ROB deadlock at cycle %llu: count=%d head=%d n=%d single=%d\n",
                 (unsigned long long)ctx->perf.cycle, q.c_count, q.c_head, n, (int)single);
    for (int k = 0; k < q.c_count && k < 3; k++) {   // the oldest entries: what they wait for
      const Uop &h = q.cent((q.c_head + k) % ROB_NUM).uop;
      std::fprintf(stderr, "  rob[%d] idx=%d type=%d pc=%llx expect=%x cplt=%x flush_pipe=%d valid=%d\n", k, (q.c_head + k) % ROB_NUM, (int)rob_type(h),
                   (unsigned long long)h.diag_val, (unsigned)h->expect_mask, (unsigned)h.cplt_mask, (int)h.flush_pipe,
                   (int)q.entry[(q.c_head + k) % ROB_NUM % ROB_BANK_NUM][(q.c_head + k) % ROB_NUM / ROB_BANK_NUM].valid);
    }
    std::exit(1);   // (the watchdog: no commit for 50000 cycles)
  }
}

// What a single-retired instruction triggers: flush / trap / CSR / fence side effects.
void Rob::single_actions(const Uop &u, bool priv_illegal) {
  auto &bc = out.rob_bcast;
  const bool flush_inst = rob_is_flush_inst(u), wfi = rob_is_wfi(u), intr = out.rob2csr.interrupt_resp;
  if (flush_inst || intr || wfi || priv_illegal) {
    xlen_t pc = 0;
    if (flush_inst || intr || priv_illegal) {
      Assert(!is_empty());
      pc = head_pc_.pc;
      bc.is_rvc = head_pc_.is_rvc;
      bc.flush = true;
      bc.exception = rob_is_exception(u) || priv_illegal || intr || (!intr && rob_type(u) == EBREAK && is_semihost_marker(pc));
      bc.pc = pc;
    }
    const InstType t = rob_type(u);
    if (intr) {
      // an interrupt takes priority over whatever instruction retires with it
    } else if (t == ECALL) { bc.ecall = true; bc.pc = pc; }
    else if (t == MRET && !priv_illegal) bc.mret = true;
    else if (t == SRET && !priv_illegal) bc.sret = true;
    else if (u.page_fault_inst) { bc.page_fault_inst = true; bc.trap_val = pc + (u.pf_inst_hi ? 2u : 0u); }
    else if (u.illegal_inst || priv_illegal) { bc.illegal_inst = true; bc.trap_val = u.diag_val; }
    else if (u.misalign_store) { bc.misalign_store = true; bc.trap_val = u.diag_val; }
    else if (u.misalign_load) { bc.misalign_load = true; bc.trap_val = u.diag_val; }
    else if (u.page_fault_store) { bc.page_fault_store = true; bc.trap_val = u.diag_val; }
    else if (u.page_fault_load) { bc.page_fault_load = true; bc.trap_val = u.diag_val; }
    else if (t == EBREAK && is_semihost_marker(pc)) { bc.breakpoint = true; bc.trap_val = pc; }  // breakpoint exception, cause 3, tval = pc
    else if (t == EBREAK) ctx->exit_reason = ExitReason::EBREAK;
    else if (wfi) { /* retires without leaving the simulator */ }
    else if (u.flush_self) {  // LSU_RAWQ / S6a Hi-pool overflow: refetch from own pc without committing
      bc.flush_self = true;
      bc.pc = pc;
    }
    else if (t == CSR) {
      out.rob2csr.commit = true;
      const bool rw_family = u->func3 == 0b001 || u->func3 == 0b101;
      out.rob2csr.we = rw_family || u->imm != 0;
      out.rob2csr.idx = u->csr_idx;
      out.rob2csr.wcmd = u->func3 & 0b11;
      out.rob2csr.wdata = 0;
      if (const tb::Fact *f2 = tbhook::fact_by_rob(u->rob_idx)) out.rob2csr.wdata = f2->csr_wdata;
    }
    else if (t == SFENCE_VMA) bc.fence = true;
    else if (t == FENCE_I) bc.fence_i = true;
    else if (u.flush_pipe) {  // memory-order violator (EXP-018): no CSR/MMU action, refetch from pc+4
      bc.pc = pc;
    }
    else Assert(0 && "Rob: unexpected single-commit instruction");
  }
}

// Execution results mark their issue port's completion bit; load/store ports also record the address or the fault.
void Rob::complete() {
  for (int i = 0; i < ROB_WB_WIDTH; i++) {
    if (!in.exu2rob->entry[i].valid) continue;
    const Uop &wb = in.exu2rob->entry[i].uop;
    const int bank = get_rob_bank(wb->rob_idx), line = get_rob_line(wb->rob_idx);
    const auto bit = rob_cplt_mask_from_issue_port(i);
    Uop &u = q_.entry[bank][line].uop;
    if (wb.rob_defer) continue;  // speculative load write-back: the completion bit is set by its second write-back
    Assert((u.cplt_mask & bit) == 0 && "ROB: duplicate completion bit set");
    u.cplt_mask |= bit;
    Assert((u.cplt_mask & ~u->expect_mask) == 0 && "ROB: completion bit outside expected mask");
    Assert(rob_cplt_popcount(u.cplt_mask) <= rob_cplt_popcount(u->expect_mask) && "ROB: completion overflow");

    const bool fault = rob_is_mem_fault(wb);
    const bool load_port = i >= ROB_WB_LD_BASE && i < ROB_WB_LD_BASE + LSU_LDU_COUNT;
    const bool sta_port = i >= ROB_WB_STA_BASE && i < ROB_WB_STA_BASE + LSU_STA_COUNT;
    if (load_port || sta_port) {
      u.diag_val = wb.diag_val;  // resolved address, used by commit-time checks
      if (fault) {
        u.diag_val = wb.result;
        u.page_fault_load |= wb.page_fault_load;
        u.page_fault_store |= wb.page_fault_store;
        u.page_fault_inst |= wb.page_fault_inst;
        u.misalign_load |= wb.misalign_load;
        u.misalign_store |= wb.misalign_store;
      }
    }
    // an instruction can write back several uops (STA/STD): these flags only accumulate
    u.flush_pipe = u.flush_pipe || wb.flush_pipe;
    u.illegal_inst = u.illegal_inst || wb.illegal_inst;   // F/D: an FP uop found illegal at execute (FS = Off, reserved encoding)
    u.is_mmio = u.is_mmio || wb.is_mmio;
    if (is_branch_uop(wb.op)) {
      u.diag_val = wb.diag_val;
      u.mispred = wb.mispred;
      u.br_taken = wb.br_taken;
    }
  }
  for (int i = 0; i < LSU_STA_COUNT; i++) {
    const auto &v = in.exu2rob->vio_req[i];
    if (!v.valid) continue;
    const int bank = get_rob_bank(v.rob_idx), line = get_rob_line(v.rob_idx);
    auto &e = q_.entry[bank][line];
    if (e.valid && e.uop->rob_flag == v.rob_flag) e.uop.flush_self = true;
  }
  if (in.prf2rob->hi_ovf_vio.valid) {
    const auto &v = in.prf2rob->hi_ovf_vio;
    const int bank = get_rob_bank(v.rob_idx), line = get_rob_line(v.rob_idx);
    auto &e = q_.entry[bank][line];
    if (e.valid && e.uop->rob_flag == v.rob_flag) e.uop.flush_self = true;
  }
}

// Branch mispredict: the tail moves to the entry right after the branch; everything younger is invalidated (head /
// count: the registered ones).
void Rob::branch(int head, int count, int &c_count) {
  if (!in.dec_bcast->mispred || out.rob_bcast.flush || pend_.v) return;   // (a flush waits for its delivery: the ROB is empty, a stale mispredict must not recover it)
  tbhook::on_mispredict((uint64_t)q_.entry[get_rob_bank(in.dec_bcast->redirect_rob_idx)][get_rob_line(in.dec_bcast->redirect_rob_idx)].uop->dbg.inst_idx);
  const int bidx = static_cast<int>(in.dec_bcast->redirect_rob_idx);
  const int keep = (bidx - head + ROB_NUM) % ROB_NUM + 1;  // entries up to and including the branch
  Assert(keep <= count && "ROB: mispredicted branch outside the valid range");
  q_.cent(bidx).uop.ftq_is_last = true;   // everything after the branch in its fetch block is flushed
  for (int k = keep; k < count; k++) q_.cent((head + k) % ROB_NUM).valid = false;
  c_count = keep;  // commit is blocked in a mispredict cycle, so the head does not move
}

// Dispatch enqueues at the tail: the fired slots are the first m valid slots; Dispatch numbered them tail, tail+1, ...
void Rob::fire(int &c_count) {
  if (!out.rob2dis.ready) return;
  if (out.rob_bcast.flush) return;   // the flush of this cycle empties the ROB anyway; what dispatch fires now (CFG_FLUSH_REG delays the flush reaching it) must not register with the trace bridge, which has just rewound (flush() overrides the enqueue)
  int m = 0;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    if (!in.dis2rob->dis_fire[i]) continue;
    const int idx = (out.rob2dis.enq_idx + m) % ROB_NUM;
    Assert(static_cast<int>(in.dis2rob->uop[i]->rob_idx) == idx && "ROB: dispatch numbering mismatch");
    auto &e = q_.cent(idx);
    e.valid = true;
    e.uop = in.dis2rob->uop[i];
    e.uop.cplt_mask = 0;
    tbhook::on_dispatch((uint64_t)e.uop->dbg.inst_idx, e.uop->dbg.pc, e.uop->dbg.instruction, idx, ilen_of(e.uop->is_rvc));
    if (ROBTR_ON()) std::fprintf(stderr, "ROBTR %llu fire idx=%d type=%d pc=%llx\n", (unsigned long long)ctx->perf.cycle, idx, (int)rob_type(e.uop), (unsigned long long)e.uop->dbg.pc);
    m++;
  }
  c_count += m;
  Assert(c_count <= ROB_NUM && "ROB: overflow");
}

// A global flush empties the ROB and resets the pointers (overrides any recovery or enqueue above).
void Rob::flush(int &c_head, int &c_count, bool &c_hflag) {
  if (!out.rob_bcast.flush) return;
  if (ROBTR_ON()) std::fprintf(stderr, "ROBTR %llu FLUSH count=%d head=%d\n", (unsigned long long)ctx->perf.cycle, c_count, c_head);
  for (int i = 0; i < ROB_BANK_NUM; i++)
    for (int j = 0; j < ROB_LINE_NUM; j++) q_.entry[i][j].valid = false;
  c_head = c_count = 0;
  c_hflag = false;
}

// The clock edge: the commit decided by comb_commit, then the write-backs, the mispredict recovery, the enqueue and the
// flush of this cycle (the RTL's rob_entry always_ff and pointer registers).
void Rob::seq() {
  const int head = q_.c_head, count = q_.c_count;
  int c_head = head, c_count = count;
  bool c_hflag = q_.c_hflag;
  for (int k = 0; k < cw_.n; k++) q_.cent((head + k) % ROB_NUM).valid = false;
  if (cw_.n > 0) {
    c_head = (head + cw_.n) % ROB_NUM;
    if (head + cw_.n >= ROB_NUM) c_hflag = !c_hflag;
    c_count = count - cw_.n;
  }
  q_.stall_cycle = cw_.stall_cycle;
  complete();
  branch(head, count, c_count);
  fire(c_count);
  flush(c_head, c_count, c_hflag);
  q_.c_head = c_head; q_.c_count = c_count; q_.c_hflag = c_hflag;
  q_.head_inst_valid = (count > 0) && !out.rob_bcast.flush && (cw_.n == 0);
  if (out.rob_bcast.flush || (in.dec_bcast->mispred && !pend_.v)) {
    q_.head_incomplete_valid_q = false;
    q_.head_incomplete_rob_idx_q = 0;
  } else {
    q_.head_incomplete_valid_q = (head_incomplete_ >= 0);
    q_.head_incomplete_rob_idx_q = (head_incomplete_ >= 0) ? head_incomplete_ : 0;
  }
  bc_prev_ = out.rob_bcast;
  q_.hi_ovf_flush_q = out.rob_bcast.flush && out.rob_bcast.flush_self && q_.hi_ovf_seen_q;
  q_.hi_ovf_seen_q = out.rob_bcast.flush ? false : (q_.hi_ovf_seen_q || static_cast<bool>(in.prf2rob->hi_ovf_vio.valid));
  pend_ = pend_nxt_;
}

// PMU (EXP-013): same "oldest incomplete instruction" as ready(); also the number of valid entries.
const Uop *Rob::pmu_head_incomplete_ptr(int &occupied_entries) const {
  const Regs &q = q_;
  occupied_entries = q.c_count;
  if (head_incomplete_ < 0) return nullptr;   // (comb_commit's scan of this cycle)
  return &q.cent(head_incomplete_).uop;
}

bool Rob::pmu_head_incomplete(Uop &out, int &occupied_entries) const {
  const Uop *p = pmu_head_incomplete_ptr(occupied_entries);
  if (!p) return false;
  out = *p;
  return true;
}

// the head: commit and its broadcasts
uint64_t g_dbg_cycle = 0;   // (debug: the cycle number for the other modules' ROBTR traces)
void Rob::comb_commit() {
  g_dbg_cycle = ctx->perf.cycle;
  ready();
  commit();
  out.rob_bcast.flush_now = out.rob_bcast.flush;
  {   // Delayed global flush (EXP-044): flush / trap fields of the previous cycle, with the head information of this one
    RobBroadcastIO d = bc_prev_;
    const RobBroadcastIO &bc = out.rob_bcast;
    d.head_rob_idx = bc.head_rob_idx; d.head_valid = bc.head_valid;
    d.head_incomplete_rob_idx = bc.head_incomplete_rob_idx; d.head_incomplete_valid = bc.head_incomplete_valid;
    d.interrupt = bc.interrupt;   // (qualifies this cycle's commit: an instruction retiring with an interrupt does not commit)
    d.flush_self = bc.flush_self;
    d.flush_now = bc.flush;
    d.hi_ovf_flush = q_.hi_ovf_flush_q;
    out.rob_bcast_d = d;
  }
}

// Where the front end goes: a flush from the commit (a trap or xRET target from the CSR file, else the next instruction)
// or a branch mispredict from the IDU (with what the BPU needs to repair its history); the flush is reported to the
// trace bridge.
void Rob::redirect() {
  BackOut &o = *out.top_out;
  const auto &bc = out.rob_bcast;
  pend_nxt_ = {};
  if (pend_.v) {
    o.flush = true; o.fence_i = pend_.fence_i; o.itlb_flush = pend_.itlb; o.mispred = true; o.redirect_pc = pend_.pc;
    o.rf_valid = false;
    return;
  }
  o.flush = false; o.fence_i = false; o.itlb_flush = false;
  if (bc.flush) {
    int64_t committing = -1;
    for (int i = 0; i < COMMIT_WIDTH && committing < 0; i++)
      if (out.rob_commit.commit_entry[i].valid) committing = (int64_t)out.rob_commit.commit_entry[i].uop->dbg.inst_idx;
    if (bc.flush_self) tbhook::on_flush_self();
    else tbhook::on_flush(committing, bc.interrupt);   // (the trace bridge rewinds in the cycle of the decision)
    const Csr::TrapOut trap = csr_state().trap_out();
    pend_nxt_.v = true; pend_nxt_.fence_i = bc.fence_i; pend_nxt_.itlb = bc.fence;
    pend_nxt_.committing = committing; pend_nxt_.interrupt = bc.interrupt;
    pend_nxt_.pc = (bc.mret || bc.sret) ? trap.epc : bc.exception ? trap.trap_pc : bc.flush_self ? bc.pc : (bc.pc + ilen_of(bc.is_rvc));
    o.mispred = false; o.rf_valid = false; o.stall = !in.pre2front->ready; o.redirect_pc = 0;
    return;
  }
  o.flush = bc.flush;
  o.fence_i = bc.fence_i;
  o.itlb_flush = bc.fence;
  if (bc.flush) {
    int64_t committing = -1;
    for (int i = 0; i < COMMIT_WIDTH && committing < 0; i++)
      if (out.rob_commit.commit_entry[i].valid) committing = (int64_t)out.rob_commit.commit_entry[i].uop->dbg.inst_idx;
    tbhook::on_flush(committing, bc.interrupt);
    o.mispred = true;
    const Csr::TrapOut trap = csr_state().trap_out();   // (the CSR file: its registers and this cycle's commit)
    o.redirect_pc = (bc.mret || bc.sret) ? trap.epc : bc.exception ? trap.trap_pc : bc.pc + ilen_of(bc.is_rvc);
    return;
  }
  o.mispred = in.dec_bcast->mispred;
  o.stall = !in.pre2front->ready;
  o.redirect_pc = in.idu_br_latch->redirect_pc;
  { static const bool tr = std::getenv("MSD_TRACE") != nullptr;
    if (tr && trace_win::ok() && o.mispred) std::fprintf(stderr, "[MP] cyc=%lld redirect_pc=%llx\n", (long long)sim_time, (unsigned long long)o.redirect_pc); }
  o.rf_valid = in.dec_bcast->mispred;
  if (o.rf_valid) {
    const uint32_t fi = in.idu_br_latch->ftq_idx;
    o.rf_slot = in.idu_br_latch->ftq_off;
    o.rf_blk = ftq->ftq_blk_id(fi, o.rf_slot);
    o.rf_type = in.idu_br_latch->br_type;
    o.rf_pc = ftq->ftq_slot_pc(fi, o.rf_slot);
    o.rf_is_rvc = ftq->ftq_slot_rvc(fi, o.rf_slot);
  }
}

// The commit as the back end's output (the uops with their FTQ data: the BPU training; on a flush their next pc is the
// redirect target), the commits reported to the trace bridge (and FS-dirty from their facts), the commit statistics and
// an interrupt taken at commit.
void Rob::report_commit() {
  BackOut &o = *out.top_out;
  const bool interrupt = out.rob_bcast.interrupt;
  const bool no_commit = interrupt || out.rob_bcast.flush_self;
  for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) o.fire[i] = in.pre2front->fire[i];
  out.rob2csr.fs_dirty = false;
  for (int i = 0; i < COMMIT_WIDTH; i++) {
    const auto &c = out.rob_commit.commit_entry[i];
    // An instruction retiring with an interrupt or flush_self never committed; do not feed it to BPU training.
    o.commit_entry[i].valid = c.valid && !no_commit;
    if (!c.valid || no_commit) continue;
    o.commit_entry[i].uop = c.uop;
    if (o.flush) o.commit_entry[i].uop.diag_val = o.redirect_pc;
    if (no_commit) continue;
    if (tbhook::fs_dirty_at_commit((uint64_t)c.uop->dbg.inst_idx)) {
      out.rob2csr.fs_dirty = true;
      static const bool rw_tr = std::getenv("REWIND_TRACE") != nullptr;
      if (rw_tr) fprintf(stderr, "[FSC] pc=%llx uid=%llu\n", (unsigned long long)c.uop->dbg.pc, (unsigned long long)c.uop->dbg.inst_idx);
    }
    tbhook::on_commit((uint64_t)c.uop->dbg.inst_idx);
  }
  if (!no_commit)
    for (int i = 0; i < COMMIT_WIDTH; i++)
      if (out.rob_commit.commit_entry[i].valid) count_commit(ctx, out.rob_commit.commit_entry[i].uop);
  if (interrupt) ctx->run_interrupt_hook();   // (the trap of this cycle, to the trace bridge)
}

// the back end's outputs of the cycle: the redirect and the commit
void Rob::comb_redirect() {
  redirect();
  report_commit();
}
