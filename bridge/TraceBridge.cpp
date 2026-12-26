#include "TraceBridge.h"
#include "trace_win.h"
#include "InstDecode.h"
#include "refcpu_api.h"
#include REFCPU_RVC_H
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

extern long long sim_time;   // timing-model cycle counter (main.cpp)

namespace tb {

// Undo log of one dispatched instruction (~60 bytes, no full register/CSR copy):
//   pc / privilege / reservation before it, the old value of its destination register,
//   the CSRs a trap writes, the whole CSR file only for SYSTEM instructions,
//   and the old memory word of a store/AMO.
// Indices into RefCpuState::csr (enum_csr in function-model/include/CSR.h).
static constexpr int kTrapCsr[8] = {7 /*mstatus*/, 15 /*sstatus*/, 1 /*mepc*/, 2 /*mcause*/,
                                    5 /*mtval*/,   10 /*sepc*/,    12 /*scause*/, 14 /*stval*/};

struct Bridge::Entry {
  Fact f;
  xlen_t pc_before = 0;
  uint8_t priv_before = 0;
  bool resv_valid_before = false;
  uint64_t resv_addr_before = 0;
  uint8_t rd = 0;  // destination register (0: none)
  xlen_t rd_old = 0;
  bool fp_rd = false;            // an FP register is written: undo it
  uint8_t frd = 0;
  uint64_t frd_old = 0;
  bool fcsr_saved = false;       // fflags/frm may change (OP-FP, fused multiply-add, SYSTEM)
  uint32_t fcsr_old = 0;
  xlen_t trap_csr[8] = {};
  xlen_t minstret_before = 0;
  bool full_csr = false;
  std::vector<xlen_t> csr_full;  // only for SYSTEM instructions
  xlen_t ext_csr_full[8] = {};   // extended CSRs [21..28] for SYSTEM instructions
  bool hpm_saved = false;        // non-SYSTEM instruction while any HPM event selector is active
  xlen_t mip_before = 0;         // csr_mip before step (LCOFIP may be set on HPM overflow)
  xlen_t sip_before = 0;         // csr_sip before step (delegated LCOFIP view)
  xlen_t hpm_csr_full[16] = {};  // HPM CSRs [29..44] (hpm_event[0..7], hpm_counter[0..7])
  bool has_undo = false;
  uint64_t undo_addr = 0;
  uint32_t undo_old = 0, undo_old_hi = 0;
  uint8_t undo_words = 1;        // an 8-byte store (rv64 sd, amo*.d) changes two words
  std::unique_ptr<RefCpuState> trap_after;  // state the core reached by trapping (undone speculatively)

  void reset() {
    f = Fact{};
    pc_before = 0;
    priv_before = 0;
    resv_valid_before = false;
    resv_addr_before = 0;
    rd = 0;
    rd_old = 0;
    fp_rd = false;
    frd = 0;
    frd_old = 0;
    fcsr_saved = false;
    fcsr_old = 0;
    minstret_before = 0;
    if (full_csr) {
      full_csr = false;
      csr_full.clear();
    }
    hpm_saved = false;
    mip_before = 0;
    sip_before = 0;
    has_undo = false;
    undo_addr = 0;
    undo_old = 0;
    undo_old_hi = 0;
    undo_words = 1;
    if (trap_after) trap_after.reset();
  }
};

namespace {
// access size of a load/store from funct3[1:0]: 8 bytes (ld, sd) exist on rv64 only
inline uint8_t access_bytes(uint32_t f3_low) { return f3_low == 3 ? 8 : (uint8_t)(1u << f3_low); }   // 8 bytes: ld / sd (rv64), fld / fsd (F/D)
inline uint8_t amo_bytes(uint32_t funct3) { return (funct3 == 3) ? 8 : 4; }
inline uint32_t bits(uint32_t v, int hi, int lo) { return (v >> lo) & ((1u << (hi - lo + 1)) - 1); }
inline int32_t sext(uint32_t v, int n) { return (int32_t)(v << (32 - n)) >> (32 - n); }
// immediates sign-extended to the register width (xlen_t)
inline xlen_t xs(int32_t v) { return static_cast<xlen_t>(static_cast<sxlen_t>(v)); }
inline xlen_t immI(uint32_t i) { return xs(sext(bits(i, 31, 20), 12)); }
inline xlen_t immB(uint32_t i) {
  return xs(sext((bits(i, 31, 31) << 12) | (bits(i, 7, 7) << 11) | (bits(i, 30, 25) << 5) | (bits(i, 11, 8) << 1), 13));
}
inline xlen_t immJ(uint32_t i) {
  return xs(sext((bits(i, 31, 31) << 20) | (bits(i, 19, 12) << 12) | (bits(i, 20, 20) << 11) | (bits(i, 30, 21) << 1), 21));
}
inline xlen_t immS(uint32_t i) { return xs(sext((bits(i, 31, 25) << 5) | bits(i, 11, 7), 12)); }

// Undo one entry on a state copy (CSR/regs/pc/priv/reservation). Memory is the caller's job.
void undo_into(RefCpuState &st, const xlen_t *trap_csr, bool full_csr,
               const xlen_t *csr_full, const xlen_t *ext_csr_full, const xlen_t *hpm_csr_full,
               bool hpm_saved, xlen_t mip_before, xlen_t sip_before,
               xlen_t minstret_before,
               xlen_t pc_before, uint8_t priv_before, bool rv,
               uint64_t ra, uint8_t rd, xlen_t rd_old) {
  if (full_csr) {
    std::memcpy(st.csr, csr_full, sizeof st.csr);
    std::memcpy(st.ext_csr, ext_csr_full, sizeof st.ext_csr);
    std::memcpy(st.hpm_event, hpm_csr_full, sizeof st.hpm_event);
    std::memcpy(st.hpm_counter, hpm_csr_full + 8, sizeof st.hpm_counter);
  } else {
    for (int i = 0; i < 8; i++) st.csr[kTrapCsr[i]] = trap_csr[i];
    st.ext_csr[7] = minstret_before;
    if (hpm_saved) {
      constexpr xlen_t kMipLcofip = xlen_t(1) << 13;
      st.csr[4] = (st.csr[4] & ~kMipLcofip) | (mip_before & kMipLcofip);
      st.csr[17] = (st.csr[17] & ~kMipLcofip) | (sip_before & kMipLcofip);
      std::memcpy(st.hpm_event, hpm_csr_full, sizeof st.hpm_event);
      std::memcpy(st.hpm_counter, hpm_csr_full + 8, sizeof st.hpm_counter);
    }
  }
  if (rd) st.gpr[rd] = rd_old;
  st.pc = pc_before;
  st.privilege = priv_before;
  st.reserve_valid = rv;
  st.reserve_addr = ra;
}
// F/D: does the instruction write an FP register?  LOAD-FP, the four fused multiply-adds, and OP-FP except the compares
// (funct5 0x14), the conversions to integer (0x18) and fmv.x / fclass (0x1c).
} // namespace

// Control-flow outcome computed from the register file, independent of the core's execution
// (used when the instruction was not executed: blocked fetch, undone trap).
static bool eval_control(xlen_t pc, uint32_t inst, const xlen_t *gpr, bool &taken, xlen_t &next, uint32_t len) {
  const uint32_t op = bits(inst, 6, 0), f3 = bits(inst, 14, 12);
  const xlen_t a = gpr[bits(inst, 19, 15)], b = gpr[bits(inst, 24, 20)];
  if (op == 0x6f) { taken = true; next = pc + immJ(inst); return true; }
  if (op == 0x67) { taken = true; next = (a + immI(inst)) & ~xlen_t(1); return true; }
  if (op != 0x63) return false;
  switch (f3) {
  case 0: taken = a == b; break;
  case 1: taken = a != b; break;
  case 4: taken = (sxlen_t)a < (sxlen_t)b; break;
  case 5: taken = (sxlen_t)a >= (sxlen_t)b; break;
  case 6: taken = a < b; break;
  case 7: taken = a >= b; break;
  default: taken = false; break;
  }
  next = taken ? pc + immB(inst) : pc + len;
  return true;
}

Bridge::Bridge(RefCpuContext *ctx, uint64_t ram_base, uint64_t ram_bytes)
    : ctx_(ctx), ram_base_(ram_base), ram_bytes_(ram_bytes) {
  refresh_hpm_active();
}

bool Bridge::refresh_hpm_active() {
  bool active = false;
  for (int i = 0; i < 8; i++) {
    if ((refcpu_csr(ctx_, 29 + i) & 0xFFu) != 0) { active = true; break; }
  }
  hpm_active_ = active;
  return active;
}

void Bridge::refresh_hpm_active_from(const xlen_t *hpm_event) {
  bool active = false;
  for (int i = 0; i < 8; i++) {
    if ((hpm_event[i] & 0xFFu) != 0) { active = true; break; }
  }
  hpm_active_ = active;
}

bool Bridge::in_ram(uint64_t addr, uint32_t size) const {
  return addr >= ram_base_ && addr <= ram_base_ + ram_bytes_ && size <= (ram_base_ + ram_bytes_) - addr;
}

bool Bridge::read_word(uint64_t paddr, uint32_t &word) const {
  const uint64_t a = paddr & ~3ULL;
  if (in_ram(a, 4)) {
    word = refcpu_load_word(ctx_, a);
    return true;
  }
  if (boot_bytes_ && a >= boot_base_ && a + 4 <= boot_base_ + boot_bytes_) {
    word = refcpu_get_io_word(ctx_, static_cast<uint32_t>(a));
    return true;
  }
  return false;
}

bool Bridge::read_committed_word(uint64_t paddr, uint32_t &word) const {
  const uint64_t a = paddr & ~3ULL;
  for (const Entry *e : chain_) {
    if (!e->has_undo) continue;
    if (e->undo_addr == a) { word = e->undo_old; return true; }
    if (e->undo_words == 2 && e->undo_addr + 4u == a) { word = e->undo_old_hi; return true; }
  }
  return read_word(paddr, word);
}

// The chain is in dispatch order, which is ascending uid (a uid is dispatched once): binary search.
const Fact *Bridge::find_slow(uint64_t uid) const {
  size_t lo = 0, hi = chain_.size();
  while (lo < hi) {
    const size_t mid = (lo + hi) / 2;
    if (chain_[mid]->f.uid < uid) lo = mid + 1; else hi = mid;
  }
  const Fact *r = lo < chain_.size() && chain_[lo]->f.uid == uid ? &chain_[lo]->f : nullptr;
  // The chain is not always sorted by uid (an instruction can be dispatched again out of order after a rewind / replay): a miss of the binary search
  // is confirmed by a linear scan (a hit is always right).  Without this, Linux lost facts and the kernel oopsed (EXP-036 regression, fixed 2026-11-13).
  if (!r) for (auto *e : chain_) if (e->f.uid == uid) { r = &e->f; break; }
  return r;
}

// Entries come from a free list: an entry lives from dispatch to commit / rewind, so the list stays as long as the window.
Bridge::Entry *Bridge::alloc_entry() {
  if (pool_.empty()) return new Entry();
  Entry *e = pool_.back();
  pool_.pop_back();
  e->reset();
  return e;
}

void Bridge::free_entry(Entry *e) {
  Entry *&s = slot_[e->f.uid & kSlotMask];
  if (s == e) s = nullptr;
  pool_.push_back(e);
}

void Bridge::push(Entry *e) {
  slot_[e->f.uid & kSlotMask] = e;
  chain_.push_back(e);
}

const Fact *Bridge::find(uint64_t uid) const {
  const Entry *s = slot_[uid & kSlotMask];
  return s && s->f.uid == uid ? &s->f : find_slow(uid);
}

const Fact &Bridge::dispatch(uint64_t uid, xlen_t pc, uint32_t inst, uint32_t len) {
  { static const bool on = std::getenv("BRIDGE_CHECK") != nullptr; check_on_ = on; }
  if (check_on_) check_dispatch(uid, pc);
  Entry *e = alloc_entry();
  e->f.uid = uid;
  e->f.pc = pc;
  e->f.inst = inst;
  e->f.len = static_cast<uint8_t>(len);
  // The function model's fields are read one by one (no copy of its state); gpr / fpr are its register arrays.
  const xlen_t *gpr = refcpu_gpr(ctx_);
  const uint64_t *fpr = refcpu_fpr(ctx_);
  const xlen_t mstatus_before = refcpu_csr(ctx_, 7);   // (csr index 7 = mstatus)
  // The undo log restores pc to what it was before this dispatch, forced jump included.
  e->pc_before = refcpu_pc(ctx_);
  e->priv_before = refcpu_privilege(ctx_);
  refcpu_reservation(ctx_, &e->resv_valid_before, &e->resv_addr_before);
  for (int i = 0; i < 8; i++) e->trap_csr[i] = refcpu_csr(ctx_, kTrapCsr[i]);
  e->minstret_before = refcpu_csr(ctx_, 28);

  if (e->pc_before != pc) {
    e->f.forced_jump = true;
    refcpu_set_pc(ctx_, pc);
  }

  const uint32_t opcode = bits(inst, 6, 0);
  const uint32_t rd = bits(inst, 11, 7), rs1 = bits(inst, 19, 15), rs2 = bits(inst, 24, 20);
  const uint32_t funct3 = bits(inst, 14, 12);
  const DecodedInst di = decode_inst(inst);   // the shared decoder (InstDecode.h)
  e->f.is_br = (opcode == 0x63);
  e->f.rs2_value = gpr[rs2];
  e->f.rs1_value = gpr[rs1];
  if (opcode == 0x73) {  // SYSTEM: save the whole CSR file (base + extended + HPM)
    e->full_csr = true;
    e->csr_full.resize(21);
    for (int i = 0; i < 21; i++) e->csr_full[i] = refcpu_csr(ctx_, i);
    for (int i = 0; i < 8; i++) e->ext_csr_full[i] = refcpu_csr(ctx_, 21 + i);
    for (int i = 0; i < 16; i++) e->hpm_csr_full[i] = refcpu_csr(ctx_, 29 + i);
    e->f.csr_wdata = (funct3 & 4) ? rs1 : gpr[rs1];  // csrr*i: zimm in the rs1 field
  } else if (hpm_active_) {  // Any active HPM counter may tick/overflow (OF + mip/sip.LCOFIP) on non-SYSTEM insts
    e->hpm_saved = true;
    e->mip_before = refcpu_csr(ctx_, 4);
    e->sip_before = refcpu_csr(ctx_, 17);
    for (int i = 0; i < 16; i++) e->hpm_csr_full[i] = refcpu_csr(ctx_, 29 + i);
  }
  // Destination register undo (x0 never changes)
  const bool fp_dest = di.writes_fpr;
  if (fp_dest) {
    e->fp_rd = true;
    e->frd = (uint8_t)rd;
    e->frd_old = fpr[rd];
  }
  if (di.touches_fcsr) { e->fcsr_saved = true; e->fcsr_old = refcpu_fcsr(ctx_); }
  const bool writes_rd = di.writes_xreg;
  if (writes_rd && rd != 0) {
    e->rd = (uint8_t)rd;
    e->rd_old = gpr[rd];
  }

  const bool fp_ld = opcode == 0x07, fp_st = opcode == 0x27;   // flw/fld, fsw/fsd: funct3 2 / 3 as lw / ld
  if (fp_st) e->f.rs2_value = fpr[rs2];
  if (di.mem_load) {
    e->f.is_load = true;
    e->f.vaddr = (opcode == 0x03 || fp_ld) ? gpr[rs1] + immI(inst) : gpr[rs1];
    e->f.size = (opcode == 0x03 || fp_ld) ? access_bytes(funct3 & 3) : amo_bytes(funct3);
  } else if (di.mem_store) {
    e->f.is_store = true;
    e->f.vaddr = (opcode == 0x23 || fp_st) ? gpr[rs1] + immS(inst) : gpr[rs1];
    e->f.size = (opcode == 0x23 || fp_st) ? (funct3 <= 3 ? access_bytes(funct3) : 4) : amo_bytes(funct3);
    e->f.store_data = fp_st ? fpr[rs2] : gpr[rs2];
    if (e->f.size == 1) e->f.store_data &= 0xFF;
    if (e->f.size == 2) e->f.store_data &= 0xFFFF;
    if (e->f.size == 4) e->f.store_data &= 0xFFFFFFFFu;
  }

  Blocked blk = Blocked::None;
  bool fp_mem_fs_off = false;   // an FP load / store with mstatus.FS = Off: it is not blocked, it traps in the function model (see below)
  bool mem_misalign = false;    // a misaligned load / store / AMO: it is not blocked, it traps cause=4/6 in the function model before translation/RAM check
  // Virtual -> physical for the checks below (identity when translation is off). A page fault
  // is not "blocked": the core executes the access and raises the exception itself.
  uint64_t pc_pa = pc;
  const bool pc_xlate_ok = refcpu_translate_data(ctx_, pc, 0, &pc_pa);
  uint64_t data_pa = e->f.vaddr;
  bool data_xlate_ok = true;
  if (e->f.is_load || e->f.is_store)
    data_xlate_ok = refcpu_translate_data(ctx_, e->f.vaddr, e->f.is_store ? 2 : 1, &data_pa);
  const bool in_boot = boot_bytes_ && pc >= boot_base_ && pc + len <= boot_base_ + boot_bytes_;
  bool stale_icache = false;
  if (pc_xlate_ok && (in_ram(pc_pa, 4) || in_boot)) {
    uint32_t w0 = 0;
    if (read_word(pc_pa & ~3ULL, w0)) {
      const uint16_t h0 = (pc_pa & 2u) ? static_cast<uint16_t>(w0 >> 16) : static_cast<uint16_t>(w0 & 0xffffu);
      if ((h0 & 3u) != 3u) {
        uint32_t ex = 0;
        const uint32_t ram_inst = rvc::expand(h0, ex) ? ex : uint32_t(h0);
        if (len != 2 || ram_inst != inst) stale_icache = true;
      } else if ((pc_pa & 0xfffu) <= 0xffcu) {
        uint32_t ram32 = w0;
        if (pc_pa & 2u) {
          uint32_t w1 = 0;
          read_word((pc_pa & ~3ULL) + 4u, w1);
          ram32 = static_cast<uint32_t>(h0) | (w1 << 16);
        }
        if (len != 4 || ram32 != inst) stale_icache = true;
      }
    }
  }
  if (pc_xlate_ok && !in_ram(pc_pa, 4) && !in_boot) blk = Blocked::PcOutOfRam;
  else if (stale_icache) blk = Blocked::StaleIcache;
  else if (inst == 0x00100073) blk = Blocked::Ebreak;
  else if (e->f.is_load || e->f.is_store) {
    const xlen_t a = e->f.vaddr;
    const uint32_t sz = e->f.size;
    // An FP load / store with mstatus.FS = Off is an illegal instruction before its address is looked at (the RTL flags it at completion, which stalls the
    // dispatch while it sits in the ROB window): it must reach the function model to trap, not be "blocked" for a misaligned / out-of-RAM address.
    { const uint32_t opc = inst & 0x7f; fp_mem_fs_off = (opc == 0x07 || opc == 0x27) && ((mstatus_before >> 13) & 3) == 0; }   // (csr index 7 = mstatus)
    mem_misalign = (sz == 2 && (a & 1)) || (sz == 4 && (a & 3)) || (sz == 8 && (a & 7));
    if (fp_mem_fs_off || mem_misalign) { /* executed: traps cause=2 (FS==0) or cause=4/6 (misaligned) */ }
    else if (data_xlate_ok && !in_ram(data_pa, sz)) blk = Blocked::MemOutOfRam;
  }
  // StaleIcache on a plain integer ALU instruction (OP-IMM / OP / LUI / AUIPC / OP-IMM-32 / OP-32): the RTL executes the word it fetched (its speculative
  // stores never reach memory), so its destination changes and later wrong-path branches see that value.  Run the fetched word in the function model:
  // write it at pc for this one step, then restore the RAM and continue at pc + len (inst is the expanded form of a compressed instruction).
  // (Linux s08: a wrong-path memset over its own loop overwrote `addi t0, t0, 0x100` in the function model's RAM; blocking it left t0 stale and the
  // following bltu resolved taken while the RTL's resolved not taken.)
  bool stale_exec = false;
  uint64_t stale_wa = 0;
  uint32_t stale_w0 = 0, stale_w1 = 0;
  if (blk == Blocked::StaleIcache && (opcode == 0x13 || opcode == 0x33 || opcode == 0x37 || opcode == 0x17 || opcode == 0x1b || opcode == 0x3b) &&
      (pc_pa & 0xfffu) <= 0xff8u && in_ram(pc_pa & ~3ULL, 8)) {
    blk = Blocked::None;
    stale_exec = true;
    stale_wa = pc_pa & ~3ULL;
    stale_w0 = refcpu_load_word(ctx_, stale_wa);
    stale_w1 = refcpu_load_word(ctx_, stale_wa + 4);
    if (pc_pa & 2u) {
      refcpu_store_word(ctx_, stale_wa, (stale_w0 & 0xffffu) | (inst << 16));
      refcpu_store_word(ctx_, stale_wa + 4, (stale_w1 & 0xffff0000u) | (inst >> 16));
    } else {
      refcpu_store_word(ctx_, stale_wa, inst);
    }
  }
  e->f.blocked = blk;

  if (blk != Blocked::None) {
    // Not executed. The state stays as before (pc nominal +4); the next dispatch forces
    // a jump if the window continues elsewhere. rd keeps its old value: wrong-path only.
    e->rd = 0;
    bool tk; xlen_t nx;
    xlen_t npc = pc + len;
    if (eval_control(pc, inst, gpr, tk, nx, len)) { e->f.br_taken = tk; e->f.control_valid = true; npc = nx; }
    // A misaligned integer load (wrong path only: the function model would exit): the RTL does not trap it, it extracts from the aligned dword
    // (lsu_pkg::extract_data: dword >> 8 * offset, zero / sign extended by funct3, no merge with the next dword).  The destination gets that value so the
    // dependent branches resolve like the RTL's (a wrong-path load that left its register unchanged made a later branch go the other way).
    if (blk == Blocked::MemMisalign && opcode == 0x03 && rd != 0 && data_xlate_ok && in_ram(data_pa & ~7ULL, 8)) {
      const uint64_t dw = (uint64_t)refcpu_load_word(ctx_, data_pa & ~7ULL) | ((uint64_t)refcpu_load_word(ctx_, (data_pa & ~7ULL) + 4) << 32);
      const uint64_t sh = dw >> (8 * (data_pa & 7));
      xlen_t val;
      switch (funct3) {
      case 0: val = xs(sext((uint32_t)sh & 0xff, 8)); break;
      case 1: val = xs(sext((uint32_t)sh & 0xffff, 16)); break;
      case 2: val = xs((int32_t)(uint32_t)sh); break;
      case 4: val = (xlen_t)(sh & 0xff); break;
      case 5: val = (xlen_t)(sh & 0xffff); break;
      case 6: val = (xlen_t)(sh & 0xffffffffu); break;
      default: val = (xlen_t)sh; break;
      }
      RefCpuState st;
      refcpu_get_state(ctx_, &st);
      e->rd = (uint8_t)rd;
      e->rd_old = st.gpr[rd];
      st.gpr[rd] = val;
      st.pc = npc;
      refcpu_set_state(ctx_, &st);
      e->f.rd_valid = true;
      e->f.rd = (uint8_t)rd;
      e->f.rd_value = val;
      e->f.next_pc = npc;
      push(e);
      return e->f;
    }
    refcpu_set_pc(ctx_, npc);
    if (blk == Blocked::MemOutOfRam && ((refcpu_csr(ctx_, 26) & 4u) == 0)) {
      refcpu_set_ext_csr(ctx_, 7, e->minstret_before + 1);  // MMIO load/store still retires & increments minstret
    }
    e->f.next_pc = npc;
    push(e);
    { static const bool tr = std::getenv("BRIDGE_TRACE") != nullptr;
      if (tr && trace_win::ok()) std::fprintf(stderr, "[DISP-BLOCKED] cyc=%lld uid=%llu pc=%llx inst=%08x forced=%d reason=%d vaddr=%llx rs1=%llx data_xlate_ok=%d pc_pa=%llx data_pa=%llx\n", (long long)sim_time, (unsigned long long)uid, (unsigned long long)pc, inst,
                   (int)e->f.forced_jump, (int)blk, (unsigned long long)e->f.vaddr, (unsigned long long)e->f.rs1_value, (int)data_xlate_ok, (unsigned long long)pc_pa, (unsigned long long)data_pa); }
    return e->f;
  }

  // (an FP store that traps because FS = Off or a misaligned store writes nothing: nothing to undo, and its address may be anywhere)
  if (e->f.is_store && data_xlate_ok && !fp_mem_fs_off && !mem_misalign) {
    const uint64_t wa = data_pa & ~3ULL;
    e->has_undo = true;
    e->undo_addr = wa;
    e->undo_old = refcpu_load_word(ctx_, wa);
    if (e->f.size == 8) {   // sd / amo*.d: two aligned words
      e->undo_words = 2;
      e->undo_old_hi = refcpu_load_word(ctx_, wa + 4);
    }
  }

  refcpu_set_sim_end(ctx_, false);
  refcpu_set_sim_time(ctx_, static_cast<uint64_t>(sim_time));   // mtime/rdtime follow the timing model, otherwise machine time stays 0 and Linux never sees a tick
  refcpu_step(ctx_, 1);
  if (stale_exec) {   // put the RAM back and continue after the fetched (possibly compressed) instruction
    refcpu_store_word(ctx_, stale_wa, stale_w0);
    refcpu_store_word(ctx_, stale_wa + 4, stale_w1);
    refcpu_set_pc(ctx_, pc + len);
  }
  RefCpuStepInfo info{};
  refcpu_get_step_info(ctx_, &info);
  const xlen_t mstatus_after = refcpu_csr(ctx_, 7);
  e->f.fs_dirty = ((mstatus_after >> 13) & 3) == 3 && ((mstatus_before >> 13) & 3) != 3;
  { static const bool tr = std::getenv("REWIND_TRACE") != nullptr; if (tr && e->f.fs_dirty) std::fprintf(stderr, "[FSD] cyc=%lld uid=%llu pc=%llx inst=%08x\n", (long long)sim_time, (unsigned long long)uid, (unsigned long long)pc, inst); }

  if (info.is_exception) {
    RefCpuState after{};   // (rare: the whole state, kept as the trap's result)
    refcpu_get_state(ctx_, &after);
    // Speculative trap: undo at once (state and store), continue at pc+4.
    e->f.trapped = true;
    e->trap_after.reset(new RefCpuState(after));
    e->f.trap_cause = (uint8_t)(((after.csr[1] == pc) ? after.csr[2] : after.csr[12]) & 0x3f);   // mcause if the trap went to M (mepc = pc), else scause
    if (e->has_undo) { refcpu_store_word(ctx_, e->undo_addr, e->undo_old); if (e->undo_words == 2) refcpu_store_word(ctx_, e->undo_addr + 4, e->undo_old_hi); }
    e->has_undo = false;
    // A trap writes only pc, privilege and the trap CSRs; rd is untouched.
    undo_into(after, e->trap_csr, e->full_csr, e->csr_full.data(), e->ext_csr_full, e->hpm_csr_full,
              e->hpm_saved, e->mip_before, e->sip_before, e->minstret_before,
              e->pc_before, e->priv_before, e->resv_valid_before, e->resv_addr_before, 0, 0);
    after.pc = pc + len;
    { bool tk; xlen_t nx;
      if (eval_control(pc, inst, after.gpr, tk, nx, len)) { e->f.br_taken = tk; e->f.control_valid = true; after.pc = nx; } }
    refcpu_set_state(ctx_, &after);
    if (e->full_csr) refresh_hpm_active_from(after.hpm_event);
    e->rd = 0;
    e->f.next_pc = after.pc;
    push(e);
    return e->f;
  }

  if (e->full_csr) refresh_hpm_active();

  bool did_store = false;
  uint64_t store_addr = 0;
  refcpu_store_info(ctx_, &did_store, &store_addr);
  e->f.next_pc = refcpu_pc(ctx_);
  e->f.control_valid = true;  // executed: the core's outcome
  if (e->rd != 0 || (writes_rd && rd != 0)) {
    e->f.rd_valid = true;
    e->f.rd = rd;
    e->f.rd_value = gpr[rd];
  }
  if (fp_dest) {
    e->f.rd_valid = true;
    e->f.rd_is_fp = true;
    e->f.rd = rd;
    e->f.rd_value = fpr[rd];
  }
  if (e->f.is_br) e->f.br_taken = info.br_taken;
  if (did_store && e->f.is_store) {  // plain stores and AMOs; a failed SC does not set store
    e->f.has_mem_write = true;
    constexpr uint64_t XB = XLEN / 8;   // the unit of the stale-value model (EXP-020): one word on rv32, one aligned dword on rv64
    e->f.mem_waddr = store_addr & ~(XB - 1);
    auto unit = [&](uint64_t a) { xlen_t v = refcpu_load_word(ctx_, a); v |= xlen_t(refcpu_load_word(ctx_, a + 4)) << 32; return v; };
    e->f.mem_wdata = unit(e->f.mem_waddr);
    e->f.mem_old = e->f.mem_wdata;   // the words the store undid hold the value before it
    if (e->has_undo) {
      for (uint32_t k = 0; k < XB; k += 4) {
        const uint64_t wa = e->f.mem_waddr + k;
        uint32_t old = 0; bool hit = false;
        if (e->undo_addr == wa) { old = e->undo_old; hit = true; }
        else if (e->undo_words == 2 && e->undo_addr + 4 == wa) { old = e->undo_old_hi; hit = true; }
        if (hit) e->f.mem_old = (e->f.mem_old & ~(xlen_t(0xffffffffu) << (8 * k))) | (xlen_t(old) << (8 * k));
      }
    }
  }
  push(e);
  { static const bool tr = std::getenv("BRIDGE_TRACE") != nullptr;
    if (tr && trace_win::ok()) std::fprintf(stderr, "[DISP] cyc=%lld uid=%llu pc=%llx inst=%08x forced=%d rd=%d v=%llx br_taken=%d rs1=%llx rs2=%llx next=%llx\n", (long long)sim_time, (unsigned long long)uid, (unsigned long long)pc, inst,
                 (int)e->f.forced_jump, e->f.rd_valid ? (int)e->f.rd : -1, (unsigned long long)e->f.rd_value, (int)e->f.br_taken, (unsigned long long)e->f.rs1_value, (unsigned long long)e->f.rs2_value, (unsigned long long)e->f.next_pc); }
  return e->f;
}

void Bridge::rewind_after(int64_t uid) {
  // Position, not uid order: some wrong-path entries carry uid 0, so uids are not monotonic along the chain.
  size_t keep = 0;  // number of entries kept (the oldest ones, up to and including `uid`)
  if (uid >= 0) {
    keep = chain_.size();
    for (size_t i = 0; i < chain_.size(); i++)
      if ((int64_t)chain_[i]->f.uid == uid) { keep = i + 1; break; }
    if (keep == chain_.size() && (chain_.empty() || (int64_t)chain_.back()->f.uid <= uid)) return;
    if (keep == chain_.size() && chain_[keep - 1]->f.uid != (uint64_t)uid) {
      // not in the chain (already retired): keep the entries that are older by uid
      keep = 0;
      while (keep < chain_.size() && (int64_t)chain_[keep]->f.uid <= uid) keep++;
    }
  }
  if (chain_.size() <= keep) return;
  { static const bool tr = std::getenv("REWIND_TRACE") != nullptr; if (tr) std::fprintf(stderr, "[REWIND] cyc=%lld uid=%lld keep=%zu size=%zu s1=%llx\n", (long long)sim_time, (long long)uid, keep, chain_.size(), (unsigned long long)refcpu_gpr(ctx_)[9]); }
  RefCpuState st;
  refcpu_get_state(ctx_, &st);
  // youngest first
  while (chain_.size() > keep) {
    Entry *e = chain_.back();
    chain_.pop_back();
    if (e->has_undo) { refcpu_store_word(ctx_, e->undo_addr, e->undo_old); if (e->undo_words == 2) refcpu_store_word(ctx_, e->undo_addr + 4, e->undo_old_hi); }
    undo_into(st, e->trap_csr, e->full_csr, e->csr_full.data(), e->ext_csr_full, e->hpm_csr_full,
              e->hpm_saved, e->mip_before, e->sip_before, e->minstret_before,
              e->pc_before, e->priv_before, e->resv_valid_before, e->resv_addr_before, e->rd, e->rd_old);
    if (e->fp_rd) st.fpr[e->frd] = e->frd_old;
    if (e->fcsr_saved) st.fcsr = e->fcsr_old;
    free_entry(e);
  }
  refcpu_set_state(ctx_, &st);
  refresh_hpm_active_from(st.hpm_event);
}

void Bridge::retire_entry(Entry *e) {   // the committed register shadow follows the retiring entry
  if (check_on_ && e->f.rd_valid && !e->f.rd_is_fp && e->f.rd != 0) cgpr_[e->f.rd] = e->f.rd_value;
}

void Bridge::check_dispatch(uint64_t uid, xlen_t pc) {
  const xlen_t *gpr = refcpu_gpr(ctx_);
  { static unsigned long long calls = 0; if ((++calls & 0xfffff) == 1) std::fprintf(stderr, "[BRIDGE-CHECK] running: %llu dispatches checked, chain=%zu\n", calls, chain_.size()); }
  if (!check_init_) { for (int i = 0; i < 32; i++) cgpr_[i] = gpr[i]; check_init_ = true; }
  xlen_t exp[32]; const Entry *last[32];
  for (int i = 0; i < 32; i++) { exp[i] = cgpr_[i]; last[i] = nullptr; }
  for (const Entry *e : chain_)
    if (e->f.rd_valid && !e->f.rd_is_fp && e->f.rd != 0) { exp[e->f.rd] = e->f.rd_value; last[e->f.rd] = e; }
  for (int i = 1; i < 32 && check_reports_ < 40; i++) {
    if (gpr[i] == exp[i]) continue;
    check_reports_++;
    std::fprintf(stderr, "[BRIDGE-CHECK] cyc=%lld dispatching uid=%llu pc=%llx: x%d fm=%llx expected=%llx chain=%zu last_writer=", (long long)sim_time, (unsigned long long)uid,
                 (unsigned long long)pc, i, (unsigned long long)gpr[i], (unsigned long long)exp[i], chain_.size());
    if (last[i]) std::fprintf(stderr, "uid=%llu pc=%llx", (unsigned long long)last[i]->f.uid, (unsigned long long)last[i]->f.pc);
    else std::fprintf(stderr, "committed");
    std::fprintf(stderr, "\n");
    cgpr_[i] = gpr[i];   // report each divergence once (resync the shadow)
    if (last[i]) {}      // (the chain entry keeps its own value: the next dispatch will compare again)
  }
}

void Bridge::commit(uint64_t uid) {
  if (chain_.empty() || chain_.front()->f.uid != uid) return;
  retire_entry(chain_.front());
  free_entry(chain_.front());
  chain_.pop_front();
}

bool Bridge::patch_rd(uint64_t uid, xlen_t value) {
  Entry *t = nullptr;
  for (auto *e : chain_) if (e->f.uid == uid) { t = e; break; }
  if (!t) return false;
  const uint32_t rd = bits(t->f.inst, 11, 7);
  if (rd == 0) return false;
  { static const bool tr = std::getenv("REWIND_TRACE") != nullptr; if (tr) std::fprintf(stderr, "[PATCH] cyc=%lld uid=%llu pc=%llx rd=%u value=%llx\n", (long long)sim_time, (unsigned long long)uid, (unsigned long long)t->f.pc, rd, (unsigned long long)value); }
  struct Re { uint64_t uid; xlen_t pc; uint32_t inst; uint32_t len; };
  std::vector<Re> younger;
  for (auto *e : chain_) if (e->f.uid > uid) younger.push_back({e->f.uid, e->f.pc, e->f.inst, e->f.len});
  rewind_after((int64_t)uid);
  RefCpuState st;
  refcpu_get_state(ctx_, &st);
  if (t->rd == 0) {  // not executed (blocked): make the write undoable
    t->rd = (uint8_t)rd;
    t->rd_old = st.gpr[rd];
  }
  st.gpr[rd] = value;
  refcpu_set_state(ctx_, &st);
  t->f.rd_valid = true;
  t->f.rd = (uint8_t)rd;
  t->f.rd_value = value;
  for (const auto &r : younger) dispatch(r.uid, r.pc, r.inst, r.len);
  return true;
}

void Bridge::commit_flush(uint64_t uid) {
  rewind_after((int64_t)uid);
  if (chain_.empty() || chain_.back()->f.uid != uid) return;
  Entry *x = chain_.back();
  if (x->trap_after) {
    refcpu_set_state(ctx_, x->trap_after.get());
    refresh_hpm_active_from(x->trap_after->hpm_event);
  }
  // X retires: every older entry has already retired, so it is the only one left.
  while (!chain_.empty()) { retire_entry(chain_.front()); free_entry(chain_.front()); chain_.pop_front(); }
}

bool Bridge::take_interrupt(xlen_t cause, uint8_t target_priv, uint32_t pending_snapshot) {
  rewind_after(-1);
  { static const bool tr = std::getenv("IRQ_TRACE") != nullptr;   // the instruction the interrupt takes place before (the first one that did not commit)
    if (tr) std::fprintf(stderr, "[IRQ] c=%llu sim=%lld cause=%llx priv=%u pending=%x pc=%llx\n", (unsigned long long)trace_win::cycle, (long long)sim_time, (unsigned long long)cause, (unsigned)target_priv, pending_snapshot, (unsigned long long)refcpu_pc(ctx_)); }
  return refcpu_take_forced_interrupt(ctx_, cause, target_priv, pending_snapshot);
}

size_t Bridge::kill_older_than(uint64_t uid) {
  size_t killed = 0;
  while (killed < chain_.size() && chain_[killed]->f.uid != uid) killed++;  // entries before the committing one
  if (killed == chain_.size()) return 0;  // not in the chain
  if (!killed) return 0;
  struct Re { uint64_t uid; xlen_t pc; uint32_t inst; uint32_t len; };
  std::vector<Re> younger;
  for (size_t i = killed; i < chain_.size(); i++) younger.push_back({chain_[i]->f.uid, chain_[i]->f.pc, chain_[i]->f.inst, chain_[i]->f.len});
  rewind_after(-1);  // undoes the killed entries and everything younger (the chain starts with the killed ones)
  for (const auto &r : younger) dispatch(r.uid, r.pc, r.inst, r.len);
  return killed;
}

} // namespace tb
