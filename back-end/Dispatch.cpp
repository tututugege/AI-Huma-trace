#include "Dispatch.h"
#include "Rob.h"
#include "BackPorts.h"
#include "config.h"
#include "env.h"
#include "util.h"
#include <algorithm>

namespace {
inline bool is_br_inst(const Uop &inst) {
  const InstType t = decode_inst_type(inst->type);
  return t == BR || t == JAL || t == JALR;
}
inline bool is_int_steer_inst(const Uop &inst) {
  if (is_eliminated_move(inst)) return false;
  const InstType t = decode_inst_type(inst->type);
  return t == ADD || t == MUL || t == NOP || t == FENCE || t == ECALL ||
         t == MRET || t == SRET || t == SFENCE_VMA || t == FENCE_I ||
         t == EBREAK || t == WFI;
}
}  // namespace

// A source woken by this cycle's wake-up bus (it carries the load write-backs too) is no longer busy.
void Dispatch::apply_wakeup_to_uop(Uop &uop) const {
  const IssAwakeIO &w = *in.iss_awake;
  if (uop->src1_en && w.woken(uop->src1_preg)) uop.src1_busy = false;
  if (uop->src2_en && w.woken(uop->src2_preg)) uop.src2_busy = false;
  if (uop->src3_en && w.woken(uop->src3_preg)) uop.src3_busy = false;
}

void Dispatch::init() {
  for (int i = 0; i < DECODE_WIDTH; i++) {
    q_.inst_r[i] = {};
    q_.inst_valid[i] = false;
    fit_[i] = true;
  }
  for (int i = 0; i < Regs::DISBUF_SIZE; i++) q_.disbuf[i] = {};
  q_.disbuf_head = 0;
  q_.disbuf_tail = 0;
  q_.disbuf_cnt = 0;
  for (int &o : stq_port_owner) o = -1;
  for (int &o : ldq_port_owner) o = -1;
  std::memset(q_.busy_table, 0, sizeof(q_.busy_table));
  q_.br_tog = 0;
}

// The instructions of the stage go to the ROB's input (out.dis2rob.uop, also this cycle's working copy of each slot) with
// their ROB entry, and loads / stores take their LDQ / STQ entry and request port. A load records the STQ tail it must
// see (the stores before it); a load or store that finds no entry or port is not valid for the ROB.
void Dispatch::comb_alloc() {
  const Regs &q = q_;
  const LsuDisIO &lsu = *in.lsu2dis;
  int stores = 0, loads = 0, rob_k = 0;   // rob_k: position among the valid slots (the ROB entry is the tail + rob_k)
  for (int &o : stq_port_owner) o = -1;
  for (int &o : ldq_port_owner) o = -1;
  auto stq_slot = [&](Uop &u) {   // the STQ entry after the stores allocated before it in this group
    const int pos = lsu.stq_tail + stores;
    u->stq_idx = pos % STQ_SIZE;
    u->stq_flag = lsu.stq_tail_flag ^ ((pos / STQ_SIZE) & 1);
  };
  for (int i = 0; i < DECODE_WIDTH; i++) {
    iq_blk[i] = -1;
    iq_blk_width[i] = false;
    Uop &u = out.dis2rob.uop[i];
    u = q.inst_r[i];
    u.cplt_mask = 0;
    out.dis2rob.valid[i] = q.inst_valid[i];
    if (!q.inst_valid[i]) continue;   // (an invalid slot's handle names an instruction that has left: its pool entry is not written)
    const int pos = static_cast<int>(in.rob2dis->enq_idx) + rob_k++;
    u->rob_idx = pos % ROB_NUM;
    u->rob_flag = static_cast<bool>(in.rob2dis->rob_flag) ^ (pos >= ROB_NUM);
    u->expect_mask = 0;
    if (is_load(u)) {
      stq_slot(u);
      if (loads < lsu.ldq_free && loads < GLOBAL_IQ_CONFIG[IQ_MEM].dispatch_width && loads < MAX_LDQ_DISPATCH_WIDTH && lsu.ldq_alloc_valid[loads]) {
        u->ldq_idx = lsu.ldq_alloc_idx[loads];
        ldq_port_owner[loads++] = i;
      } else {
        if (loads < lsu.ldq_free && loads >= GLOBAL_IQ_CONFIG[IQ_MEM].dispatch_width) { iq_blk[i] = IQ_MEM; iq_blk_width[i] = true; }
        out.dis2rob.valid[i] = false;
      }
    }
    if (is_store(u)) {
      if (stores < lsu.stq_free && stores < MAX_STQ_DISPATCH_WIDTH) {
        stq_slot(u);
        stq_port_owner[stores++] = i;
      } else {
        out.dis2rob.valid[i] = false;
      }
    }
  }
}

// Source-operand busy bits of slot i: busy table, this cycle's wakeups, and a register written by an older slot of the
// same group stays busy (the older instruction has not issued yet).
void Dispatch::wake(int i) {
  const Regs &q = q_;
  Uop &u = out.dis2rob.uop[i];
  auto is_cn = [&](uint32_t preg) {
    for (int p = 0; p < LSU_LOAD_WB_WIDTH; p++)
      if (in.lsu_awake->cancel[p].valid && in.lsu_awake->cancel[p].preg == preg) return true;
    for (int a = 0; a < ALU_NUM; a++)
      if (in.iss_awake->cancel[a].valid && in.iss_awake->cancel[a].preg == preg) return true;
    return false;
  };
  u.src1_busy = u->src1_en ? (q.busy_table[u->src1_preg] || is_cn(u->src1_preg)) : false;
  u.src2_busy = u->src2_en ? (q.busy_table[u->src2_preg] || is_cn(u->src2_preg)) : false;
  u.src3_busy = u->src3_en ? (q.busy_table[u->src3_preg] || is_cn(u->src3_preg)) : false;
  apply_wakeup_to_uop(u);
  for (int j = 0; j < i; j++) {
    const Uop &o = out.dis2rob.uop[j];
    if (!out.dis2rob.valid[j] || !o.dest_en || (o->dest_areg == 0 && !o->dest_fp)) continue;
    if (is_eliminated_move(o)) continue;  // its register is its source's: no writer to wait for
    if (u->src1_en && u->src1_preg == o->dest_preg) u.src1_busy = true;
    if (u->src2_en && u->src2_preg == o->dest_preg) u.src2_busy = true;
    if (u->src3_en && u->src3_preg == o->dest_preg) u.src3_busy = true;
  }
}

// One pass in slot order: each slot's busy bits; then, up to the first slot that does not fire, its uops, whether they
// fit the issue queues, and whether it fires. A slot fires when it has its LSQ entry, its uops fit, the ROB has room and
// takes instructions, nothing flushes, and nothing older stalled; CSR and atomic instructions also need an empty ROB and
// nothing older firing; an atomic or WFI that fires is alone. Only fired slots place their uops (so nothing is taken back).
void Dispatch::comb_dispatch() {
  const Regs &q = q_;
  for (int i = 0; i < IQ_NUM; i++)
    for (int k = 0; k < MAX_IQ_DISPATCH_WIDTH; k++) out.dis2iss.req[i][k].valid = false;
  const bool global_flush = in.rob_bcast->flush || in.dec_bcast->mispred || in.rob2dis->stall;
  int usage[IQ_NUM] = {0};
  int rob_used = 0;  // ROB entries taken by the older slots of this group
  bool br_par[DECODE_WIDTH] = {};
  bool int_par[DECODE_WIDTH] = {};
  {
    bool bp = false, ip = false;
    for (int i = 0; i < DECODE_WIDTH; i++) {
      br_par[i] = bp;
      int_par[i] = ip;
      if (q.inst_valid[i]) {
        bp ^= is_br_inst(q.inst_r[i]);
        ip ^= is_int_steer_inst(q.inst_r[i]);
      }
    }
  }
  const int steer_mode = sim_env().int_steer_mode;
  const int free0 = static_cast<int>(in.iss2dis->ready_num[IQ_INT]);
  const int free1 = static_cast<int>(in.iss2dis->ready_num[IQ_INT1]);
  const int cap0 = std::min(GLOBAL_IQ_CONFIG[IQ_INT].dispatch_width, free0);
  const int cap1 = std::min(GLOBAL_IQ_CONFIG[IQ_INT1].dispatch_width, free1);
  bool stalled = false, fired = false;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    out.dis2rob.dis_fire[i] = false;
    fit_[i] = true;
    if (out.dis2rob.valid[i]) wake(i);   // (a slot that waits keeps them in the stage register)
    if (!q.inst_valid[i] || stalled) continue;
    Uop &u = out.dis2rob.uop[i];
    const InstType type = decode_inst_type(u->type);

    UopPacket uops[MAX_UOPS_PER_INST];
    const int cnt = decompose_inst(u, uops);
    wire<ROB_CPLT_MASK_WIDTH> expect = 0;
    for (int k = 0; k < cnt; k++) expect |= rob_cplt_mask_from_kind(uops[k].kind);
    // SC returns its 0/1 result through the load-like write-back and still completes an STD
    if (type == AMO && (u->func7 >> 2) == AmoOp::SC) expect = ROB_CPLT_G0 | ROB_CPLT_G2;
    auto steer_iq = [&](const UopPacket &pkt, const int (&lu)[IQ_NUM]) {
      if (steer_mode == 1) {
        // Registered occupancy-aware steering with overflow to the non-full cluster (preserving CSR/DIV->IQ_INT, I2F->IQ_INT1).
        const int u0 = usage[IQ_INT] + lu[IQ_INT];
        const int u1 = usage[IQ_INT1] + lu[IQ_INT1];
        const bool ok0 = (u0 < cap0);
        const bool ok1 = (u1 < cap1);
        bool to_int1 = false;
        if (ok0 && !ok1) {
          to_int1 = false;
        } else if (!ok0 && ok1) {
          to_int1 = true;
        } else {
          const int rem0 = free0 - u0;
          const int rem1 = free1 - u1;
          if (rem1 > rem0) to_int1 = true;
          else if (rem0 > rem1) to_int1 = false;
          else to_int1 = static_cast<bool>(q.br_tog);
        }
        return route_iq(pkt.kind, pkt.uop.op, to_int1);
      }
      const bool to_int1 = (pkt.kind == UK_BR) ? (static_cast<bool>(q.br_tog) ^ br_par[i])
                                               : ((!static_cast<bool>(q.br_tog)) ^ int_par[i]);
      return route_iq(pkt.kind, pkt.uop.op, to_int1);
    };
    int lane_use[IQ_NUM] = {0};   // uops of this instruction already counted for each queue (a memory queue can take two: LD + STA of an AMO)
    int chosen_iq[MAX_UOPS_PER_INST] = {0};
    for (int k = 0; k < cnt && fit_[i]; k++) {
      const int iq = steer_iq(uops[k], lane_use);
      chosen_iq[k] = iq;
      const int u_iq = usage[iq] + lane_use[iq]++;
      fit_[i] = u_iq < GLOBAL_IQ_CONFIG[iq].dispatch_width && u_iq < in.iss2dis->ready_num[iq];
      if (!fit_[i]) {
        iq_blk[i] = iq;
        iq_blk_width[i] = usage[iq] < in.iss2dis->ready_num[iq];  // room left: the enqueue width is what stopped it
      }
    }

    bool fire = out.dis2rob.valid[i] && fit_[i] && in.rob2dis->ready && !global_flush && rob_used < in.rob2dis->free_cnt;
    rob_used++;
    if ((is_CSR(type) || type == AMO) && (!in.rob2dis->empty || fired)) fire = false;   // serializing (CSR, xRET, ECALL, EBREAK, AMO)
    if (!fire) { stalled = true; continue; }

    out.dis2rob.dis_fire[i] = true;
    fired = true;
    u->expect_mask = expect;
    for (int k = 0; k < cnt; k++) {
      const int iq = chosen_iq[k];
      out.dis2iss.req[iq][usage[iq]].valid = true;
      out.dis2iss.req[iq][usage[iq]].uop = uops[k].uop;
      usage[iq]++;
    }
    if (type == AMO || type == WFI) stalled = true;  // exclusive issue slot
  }
  out.dis2ren.ready = sim_env().disbuf_en ? ((Regs::DISBUF_SIZE - q.disbuf_cnt) >= DECODE_WIDTH) : !stalled;

  // the LSQ allocation requests of the fired loads and stores (the LSU reads the rest from the pool by id)
  for (int k = 0; k < MAX_STQ_DISPATCH_WIDTH; k++) {
    const int i = stq_port_owner[k];
    out.dis2lsu.alloc_req[k] = i >= 0 && out.dis2rob.dis_fire[i];
    if (!out.dis2lsu.alloc_req[k]) continue;
    out.dis2lsu.id[k] = out.dis2rob.uop[i].id;
  }
  for (int k = 0; k < MAX_LDQ_DISPATCH_WIDTH; k++) {
    const int i = ldq_port_owner[k];
    out.dis2lsu.ldq_alloc_req[k] = i >= 0 && out.dis2rob.dis_fire[i];
    if (!out.dis2lsu.ldq_alloc_req[k]) continue;
    out.dis2lsu.ldq_id[k] = out.dis2rob.uop[i].id;
  }
}

// The clock edge. Busy table: this cycle's wakeups clear, the fired destinations set. Stage register: cleared by a flush or
// mispredict, refilled from rename when the stage is free, otherwise the instructions that did not fire stay (with busy
// bits refreshed by this cycle's wakeups).
extern uint64_t g_dbg_cycle;
static bool distr_on() {
  static long lo = -1, hi = -1; static bool init = false;
  if (!init) { init = true; if (const char *e = std::getenv("ROBTR")) std::sscanf(e, "%ld:%ld", &lo, &hi); }
  return lo >= 0 && (long)g_dbg_cycle >= lo && (long)g_dbg_cycle <= hi;
}
void Dispatch::seq() {
  Regs &d = q_;   // updated in place (each slot reads only its own old value first)
  for (int p = 0; p < LSU_LOAD_WB_WIDTH; p++)
    if (in.lsu_awake->cancel[p].valid) d.busy_table[in.lsu_awake->cancel[p].preg] = true;
  for (int a = 0; a < ALU_NUM; a++)
    if (in.iss_awake->cancel[a].valid) d.busy_table[in.iss_awake->cancel[a].preg] = true;
  for (int k = 0; k < WAKE_CH_ALL; k++) {
    if (in.iss_awake->wake[k].valid) d.busy_table[in.iss_awake->wake[k].preg] = false;
    if (distr_on() && in.iss_awake->wake[k].valid && in.iss_awake->wake[k].preg == 123) std::fprintf(stderr, "DISTR %llu WAKE123 ch=%d\n", (unsigned long long)g_dbg_cycle, k);
  }
  bool fired_br_par = false, fired_int_par = false;
  for (int i = 0; i < DECODE_WIDTH; i++) {
    if (out.dis2rob.dis_fire[i]) {
      fired_br_par ^= is_br_inst(d.inst_r[i]);
      fired_int_par ^= is_int_steer_inst(d.inst_r[i]);
    }
    if (out.dis2rob.dis_fire[i] && d.inst_r[i].dest_en && !is_eliminated_move(d.inst_r[i]))
      d.busy_table[d.inst_r[i]->dest_preg] = true;
    if (distr_on() && out.dis2rob.dis_fire[i] && d.inst_r[i].dest_en && d.inst_r[i]->dest_preg == 123)
      std::fprintf(stderr, "DISTR %llu SET123 lane=%d rob=%d pc=%llx elim=%d\n", (unsigned long long)g_dbg_cycle, i, (int)d.inst_r[i]->rob_idx, (unsigned long long)d.inst_r[i]->dbg.pc, (int)is_eliminated_move(d.inst_r[i]));
  }
  d.br_tog = static_cast<bool>(d.br_tog) ^ ((sim_env().int_steer_mode == 1) ? (fired_br_par ^ fired_int_par)
                                                                            : (fired_br_par || fired_int_par));
  const Regs &q = q_;
  const bool kill = in.rob_bcast->flush || in.dec_bcast->mispred;
  if (sim_env().disbuf_en) {
    // 16-entry ring DisBuf (head_q/tail_q/cnt_q) replacing inst_stage: 0 extra latency, pure FF dis2ren.ready, hole-free head window.
    // Every entry in DisBuf is strictly younger than any branch in ROB/EXU, so kill (flush_all || flush_br) clears all.
    if (kill) {
      d.disbuf_head = 0;
      d.disbuf_tail = 0;
      d.disbuf_cnt = 0;
    } else {
      int fired_cnt = 0;
      bool seen_unfired = false;
      for (int i = 0; i < DECODE_WIDTH; i++) {
        if (out.dis2rob.dis_fire[i]) {
          Assert(!seen_unfired && "DisBuf: non-contiguous dis_fire");
          fired_cnt++;
        } else if (i < d.disbuf_cnt) {
          seen_unfired = true;
        }
      }
      Assert(fired_cnt <= d.disbuf_cnt && "DisBuf: fired_cnt exceeds disbuf_cnt");
      d.disbuf_head = (d.disbuf_head + fired_cnt) & (Regs::DISBUF_SIZE - 1);
      int rem = d.disbuf_cnt - fired_cnt;
      if (out.dis2ren.ready) {
        for (int i = 0; i < DECODE_WIDTH; i++) {
          if (in.ren2dis->valid[i]) {
            Assert(rem < Regs::DISBUF_SIZE && "DisBuf: overflow on enqueue");
            d.disbuf[d.disbuf_tail] = in.ren2dis->uop[i];
            d.disbuf_tail = (d.disbuf_tail + 1) & (Regs::DISBUF_SIZE - 1);
            rem++;
          }
        }
      }
      d.disbuf_cnt = rem;
      Assert(((d.disbuf_head + d.disbuf_cnt) & (Regs::DISBUF_SIZE - 1)) == d.disbuf_tail && "DisBuf: ring ptr mismatch");
    }
    for (int i = 0; i < DECODE_WIDTH; i++) {
      const bool v = (i < d.disbuf_cnt);
      d.inst_valid[i] = v;
      d.inst_r[i] = v ? d.disbuf[(d.disbuf_head + i) & (Regs::DISBUF_SIZE - 1)] : Uop{};
    }
  } else {
    for (int i = 0; i < DECODE_WIDTH; i++) {
      if (kill) { d.inst_valid[i] = false; continue; }
      if (out.dis2ren.ready) {
        d.inst_valid[i] = in.ren2dis->valid[i];
        d.inst_r[i] = in.ren2dis->uop[i];
        continue;
      }
      d.inst_valid[i] = q.inst_valid[i] && !out.dis2rob.dis_fire[i];
      if (d.inst_valid[i]) {
        d.inst_r[i].src1_busy = out.dis2rob.uop[i].src1_busy;
        d.inst_r[i].src2_busy = out.dis2rob.uop[i].src2_busy;
        d.inst_r[i].src3_busy = out.dis2rob.uop[i].src3_busy;
        apply_wakeup_to_uop(d.inst_r[i]);
      }
    }
  }
}


// A uop of `inst`: its own pool slot (the instruction's block, UOP_BLOCK in types.h), a copy of the instruction's (the pieces override a few static fields below), and the
// instruction's per-copy bits.
Uop Dispatch::make_dis_iss_uop(const Uop &inst, int k) const {
  Uop uop;
  uop.id = static_cast<uint16_t>(inst.id + 1 + k);
  uop_pool[uop.id] = uop_pool[inst.id];
  uop.dest_en = inst.dest_en;
  uop.src1_busy = inst.src1_busy;
  uop.src2_busy = inst.src2_busy;
  uop.src3_busy = inst.src3_busy;
  return uop;
}

namespace {
// One uop of a decomposition: kind (UopKind), operation, and the fields it overrides (-1 = keep the instruction's value).
struct Piece {
  int kind, op;
  int src1_en, src2_en, dest_en;
  bool atomic;  // marks the STD of an atomic
};
}  // namespace

int Dispatch::decompose_inst(const Uop &inst, UopPacket *out) {
  const InstType type = decode_inst_type(inst->type);
  const int amo = inst->func7 >> 2;
  Piece pieces[MAX_UOPS_PER_INST];
  int n = 0;
  if (is_eliminated_move(inst)) return 0;  // renamed away by move elimination: completes in the ROB at dispatch
  auto add = [&](int kind, int op, int s1 = -1, int s2 = -1, int dst = -1, bool atomic = false) {
    pieces[n++] = {kind, op, s1, s2, dst, atomic};
  };
  switch (type) {
  case ADD:   add(UK_INT, UOP_ADD); break;
  case MUL:   add(UK_INT, UOP_MUL); break;
  case DIV:   add(UK_INT, UOP_DIV); break;
  case FPOP:
    switch (inst->fp_cls) {
    case FP_C_FMA:  add(UK_FP, UOP_FMA); break;
    case FP_C_FDIV: add(UK_FP, UOP_FDIV); break;
    case FP_C_MISC: add(UK_FP, UOP_FMISC); break;
    case FP_C_I2F:  add(UK_INT, UOP_I2F); break;
    default: Assert(0 && "FP instruction without a unit class");
    }
    break;
  case BR:    add(UK_BR, UOP_BR); break;
  case LOAD:  add(UK_LD, UOP_LOAD); break;
  case STORE:  // STA uses the base register, STD the data register
    add(UK_STA, UOP_STA, -1, 0);
    add(UK_STD, UOP_STD, 0, 1);
    break;
  case JALR:  // single uop on BRU (Port 4/5): computes jump target and link value pc + ilen
    add(UK_BR, UOP_JUMP, 1, 0, -1);
    break;
  case JAL:
    add(UK_BR, UOP_JUMP, 0, 0, -1);
    break;
  case AMO:
    if (amo == AmoOp::LR) {
      add(UK_LD, UOP_LOAD, -1, 0);
    } else if (amo == AmoOp::SC) {  // the 0/1 result comes back through the STA write-back port
      add(UK_STA, UOP_STA, -1, 0, 1);
      add(UK_STD, UOP_STD, 0, -1, 0, true);
    } else {  // read-modify-write: load, store address, store data (data source patched below)
      add(UK_LD, UOP_LOAD, -1, 0);
      add(UK_STA, UOP_STA, -1, 0, 0);
      add(UK_STD, UOP_STD, -1, -1, 0, true);
    }
    break;
  case NOP:        add(UK_INT, UOP_ADD); break;
  case CSR:        add(UK_INT, UOP_CSR); break;
  case FENCE:      add(UK_INT, UOP_FENCE); break;
  case ECALL:      add(UK_INT, UOP_ECALL); break;
  case MRET:       add(UK_INT, UOP_MRET); break;
  case SRET:       add(UK_INT, UOP_SRET); break;
  case SFENCE_VMA: add(UK_INT, UOP_SFENCE_VMA); break;
  case FENCE_I:    add(UK_INT, UOP_FENCE_I); break;
  case EBREAK:     add(UK_INT, UOP_EBREAK); break;
  case WFI:        add(UK_INT, UOP_WFI); break;
  default: Assert(0 && "unknown instruction");
  }

  for (int k = 0; k < n; k++) {
    const Piece &p = pieces[k];
    out[k].kind = p.kind;
    Uop &u = out[k].uop;
    u = make_dis_iss_uop(inst, k);
    u.op = static_cast<UopType>(p.op);
    if (p.src1_en >= 0) u->src1_en = p.src1_en;
    if (p.src2_en >= 0) u->src2_en = p.src2_en;
    if (p.dest_en >= 0) u.dest_en = p.dest_en;
    if (p.atomic) u->is_atomic = true;
  }
  if (type == AMO && amo != AmoOp::LR && amo != AmoOp::SC) {
    // the store data of an AMO comes from the loaded value (the load's destination), except for SWAP
    out[2].uop->src1_preg = inst->dest_preg;
    out[2].uop.src1_busy = amo != AmoOp::SWAP;
  }
  return n;
}

