#include "BackPorts.h"
#include "Csr.h"
#include "config.h"
#include "ref.h"
#include <cstdio>
#include <cstdlib>

namespace {
// TB_TRACE_TRAP=1 prints every trap the CSR model takes (cause, epc, tval, target)
// mstatus / sstatus masks aligned with native Spike RV64GC+Sv39 (D13: strip XS[16:15], UPIE, UIE; SD follows FS)
constexpr xlen_t kSstatusMask = 0x80000003000c6122ull;       // SD + UXL + MXR|SUM|FS|SPP|SPIE|SIE
constexpr xlen_t kSstatusWriteMask = 0x00000000000c6122ull;  // MXR|SUM|FS|SPP|SPIE|SIE
constexpr xlen_t kMstatusWriteMask = 0x00000000007e79aaull;  // TSR|TW|TVM|MXR|SUM|MPRV|FS|MPP|SPP|MPIE|SPIE|MIE|SIE
constexpr xlen_t kMstatusReset = 0x0000000A00000000ull;
constexpr xlen_t kMedelegWriteMask = 0x000000000000b3feull;  // D10: Spike RV64GC+Sv39 WARL mask
constexpr xlen_t kMenvcfgWriteMask = 0x8000000000000001ull;  // RVA22/23: STCE (bit 63) | FIOM (bit 0)
constexpr xlen_t kSenvcfgWriteMask = 0x0000000000000001ull;  // RVA22/23: FIOM (bit 0)
constexpr xlen_t kCounterenWriteMask = 0x00000000000007ffull;     // Zicntr + 8 Zihpm counters (bits 0..10)
constexpr xlen_t kMcountinhibitWriteMask = 0x00000000000007fdull; // Zicntr + 8 Zihpm counters (bit 1 hardwired 0)
constexpr xlen_t kMhpmeventWriteMask = 0xf0000000000000ffull;     // Sscofpmf: OF[63]|MINH[62]|SINH[61]|UINH[60]|EV_SEL[7:0]
constexpr xlen_t kMenvcfgStce = xlen_t(1) << 63;
// Interrupt CSRs per the privileged spec + Sscofpmf (no N extension, same as the function model):
// mie holds SSIE/MSIE/STIE/MTIE/SEIE/MEIE/LCOFIE (0x2aaa); mip SW-writable bits are SSIP/STIP/SEIP/LCOFIP (0x2222);
// mideleg holds SSI/STI/SEI/LCOFI (0x2222); sip can write SSIP and LCOFIP (0x2002) when delegated.
constexpr uint32_t kMipWriteMask = 0x00002222u, kMieMask = 0x00002aaau, kDelegBits = 0x00002222u, kSipWriteMask = 0x00002002u;

inline xlen_t eff_mip(const Csr::Regs &q) {
  xlen_t m = q.CSR_RegFile[csr_mip] | (q.seip_ext ? xlen_t(MIP_SEIP) : xlen_t(0));
  if ((q.CSR_RegFile[csr_menvcfg] & kMenvcfgStce) != 0) {
    m = (m & ~xlen_t(MIP_STIP)) | (q.stip_hw_q ? xlen_t(MIP_STIP) : xlen_t(0));
  }
  return m;
}

// Interrupts that can be taken now, split by the privilege level that handles them (D16 + Sscofpmf).
struct IrqState {
  bool m_ext, m_sw, m_timer;
  bool m_s_ext, m_s_sw, m_s_timer, m_lcof;  // undelegated S/LCOFI IRQs handled in M-mode
  bool s_ext, s_sw, s_timer, s_lcof;        // delegated S/LCOFI IRQs handled in S-mode
  bool to_m() const { return m_ext || m_sw || m_timer || m_s_ext || m_s_sw || m_s_timer || m_lcof; }
  bool to_s() const { return s_ext || s_sw || s_timer || s_lcof; }
};

IrqState eval_interrupts(xlen_t mstatus, xlen_t mie, xlen_t mip, xlen_t mideleg, uint32_t priv) {
  const bool m_enable = priv < 3 || ((mstatus & MSTATUS_MIE) != 0);
  const bool s_enable = priv == 0 || (priv == 1 && ((mstatus & MSTATUS_SIE) != 0));
  const xlen_t pending = mip & mie;
  return {
      ((pending & MIP_MEIP) != 0) && m_enable,
      ((pending & MIP_MSIP) != 0) && m_enable,
      ((pending & MIP_MTIP) != 0) && m_enable,
      ((pending & MIP_SEIP) != 0) && !(mideleg & MIP_SEIP) && m_enable,
      ((pending & MIP_SSIP) != 0) && !(mideleg & MIP_SSIP) && m_enable,
      ((pending & MIP_STIP) != 0) && !(mideleg & MIP_STIP) && m_enable,
      ((pending & MIP_LCOFIP) != 0) && !(mideleg & MIP_LCOFIP) && m_enable,
      ((pending & MIP_SEIP) != 0) && ((mideleg & MIP_SEIP) != 0) && s_enable,
      ((pending & MIP_SSIP) != 0) && ((mideleg & MIP_SSIP) != 0) && s_enable,
      ((pending & MIP_STIP) != 0) && ((mideleg & MIP_STIP) != 0) && s_enable,
      ((pending & MIP_LCOFIP) != 0) && ((mideleg & MIP_LCOFIP) != 0) && s_enable,
  };
}
}  // namespace

void Csr::init() {
  for (int i = 0; i < CSR_NUM; i++) q_.CSR_RegFile[i] = 0;
  for (int i = 0; i < HPM_NUM; i++) { q_.hpm_event[i] = 0; q_.hpm_counter[i] = 0; }
  q_.CSR_RegFile[csr_misa] = (xlen_t(2) << 62) | (0x14112B | (kRvc ? 4 : 0));   // MXL = 2: U/S/M, RV64 I/A/M/B/F/D
  q_.CSR_RegFile[csr_mstatus] = kMstatusReset;
  q_.CSR_RegFile[csr_sstatus] = kMstatusReset & kSstatusMask;
  q_.privilege = 0b11;
  q_.seip_ext = false;
  q_.mtime_q = 0;
  q_.stip_hw_q = false;
  refresh();
}

// What the rest of the CPU reads, derived from the registers: the status view and the pending interrupt.
void Csr::refresh() {
  const Regs &q = q_;
  status.mstatus = q.CSR_RegFile[csr_mstatus];
  status.sstatus = q.CSR_RegFile[csr_sstatus];
  status.satp = q.CSR_RegFile[csr_satp];
  status.privilege = q.privilege;
  status.menvcfg_stce = (q.CSR_RegFile[csr_menvcfg] & kMenvcfgStce) != 0;
  status.mcounteren = static_cast<uint16_t>(q.CSR_RegFile[csr_mcounteren] & 0x7ffu);
  status.scounteren = static_cast<uint16_t>(q.CSR_RegFile[csr_scounteren] & 0x7ffu);
  const IrqState irq = eval_interrupts(q.CSR_RegFile[csr_mstatus], q.CSR_RegFile[csr_mie], eff_mip(q),
                                       q.CSR_RegFile[csr_mideleg], q.privilege);
  irq_req_ = irq.to_m() || irq.to_s();
}

// External interrupt lines set/clear their mip bit; SEIP external line updates seip_ext separately from seip_sw (D12).
void Csr::interrupt_inject() {
  Regs &d = q_;
  const CsrInterruptInjectIO &io = (*in.csr_interrupt_inject_io);
  bool changed = false;
  if (io.external_irq_pending_valid) {
    d.CSR_RegFile[csr_mip] = io.external_irq_pending ? (d.CSR_RegFile[csr_mip] | MIP_MEIP)
                                                     : (d.CSR_RegFile[csr_mip] & ~xlen_t(MIP_MEIP));
    changed = true;
  }
  if (io.supervisor_external_irq_pending_valid) {
    d.seip_ext = io.supervisor_external_irq_pending;
    changed = true;
  }
  if (io.timer_irq_pending_valid) {
    d.CSR_RegFile[csr_mip] = io.timer_irq_pending ? (d.CSR_RegFile[csr_mip] | MIP_MTIP)
                                                  : (d.CSR_RegFile[csr_mip] & ~xlen_t(MIP_MTIP));
    changed = true;
  }
  if (changed) {
    d.CSR_RegFile[csr_sip] = eff_mip(d) & (d.CSR_RegFile[csr_mideleg] & kDelegBits);
  }
  // FS = Dirty, SD (an FP instruction committed: rob2csr.fs_dirty): on top of whatever else changed mstatus this cycle
  if (in.rob2csr->fs_dirty) {
    d.CSR_RegFile[csr_mstatus] |= (xlen_t(3) << 13) | (xlen_t(1) << (XLEN - 1));
    d.CSR_RegFile[csr_sstatus] = d.CSR_RegFile[csr_mstatus] & kSstatusMask;
  }
}

// Trap entry / xRET of this cycle's commit: its target, mode and cause (trap_out), and with d the next status, privilege,
// cause and tval (seq). Machine traps take priority
// over supervisor traps; a trap is delegated to S according to medeleg (interrupts: mideleg inside eval_interrupts).
Csr::TrapOut Csr::exception(const Regs &q, Regs *d) const {
  TrapOut t{};
  const RobBroadcastIO &rb = (*in.rob_bcast);
  xlen_t mstatus = q.CSR_RegFile[csr_mstatus];
  xlen_t sstatus = q.CSR_RegFile[csr_sstatus];
  const xlen_t medeleg = q.CSR_RegFile[csr_medeleg];
  const xlen_t mtvec = q.CSR_RegFile[csr_mtvec], stvec = q.CSR_RegFile[csr_stvec];

  const bool bp = rb.breakpoint, ecall = rb.ecall, pf_inst = rb.page_fault_inst, pf_load = rb.page_fault_load,
             pf_store = rb.page_fault_store, ma_load = rb.misalign_load, ma_store = rb.misalign_store,
             illegal = rb.illegal_inst;
  const bool pf = pf_inst || pf_load || pf_store || ma_load || ma_store;
  // D19: synchronous exceptions taken in M-mode are NEVER delegated to S-mode
  auto deleg = [&](int bit) { return q.privilege != RISCV_MODE_M && (((medeleg >> bit) & 1) != 0); };
  const bool d_uecall = deleg(8), d_secall = deleg(9), d_pf_inst = deleg(12), d_pf_load = deleg(13),
             d_pf_store = deleg(15), d_ma_load = deleg(4), d_ma_store = deleg(6), d_illegal = deleg(2), d_bp = deleg(3);

  const IrqState irq = eval_interrupts(mstatus, q.CSR_RegFile[csr_mie], eff_mip(q), q.CSR_RegFile[csr_mideleg], q.privilege);
  const bool resp = in.rob2csr->interrupt_resp;
  const bool m_irq = irq.to_m() && resp, s_irq = irq.to_s() && resp;

  const bool u_ecall = ecall && q.privilege == 0, s_ecall = ecall && q.privilege == 1, m_ecall = ecall && q.privilege == 3;
  const bool m_trap = m_irq || (u_ecall && !d_uecall) || (s_ecall && !d_secall) || m_ecall ||
                      (pf_inst && !d_pf_inst) || (ma_load && !d_ma_load) || (ma_store && !d_ma_store) ||
                      (pf_load && !d_pf_load) || (pf_store && !d_pf_store) ||
                      (illegal && !d_illegal) || (bp && !d_bp);
  const bool s_trap = s_irq || (u_ecall && d_uecall) || (s_ecall && d_secall) || (pf_inst && d_pf_inst) ||
                      (ma_load && d_ma_load) || (ma_store && d_ma_store) ||
                      (pf_load && d_pf_load) || (pf_store && d_pf_store) || (illegal && d_illegal) || (bp && d_bp);

  // D15: Vectored mode interrupts jump to (tvec & ~3) + 4 * cause; non-vectored / sync traps jump to (tvec & ~3).
  auto trap_target = [&](xlen_t tvec, xlen_t cause) -> xlen_t {
    const xlen_t msb = xlen_t(1) << (XLEN - 1);   // interrupt flag of mcause / scause
    const xlen_t base = tvec & ~xlen_t(3);
    if ((tvec & 1) && (cause & msb)) return base + 4 * (cause & ~msb);
    return base;
  };

  if (m_trap) {
    if (d) d->CSR_RegFile[csr_mepc] = rb.pc;
    const bool is_irq = m_irq;
    xlen_t cause = is_irq ? (xlen_t(1) << (XLEN - 1)) : xlen_t(0);
    // D16/D17/D18 + Sscofpmf: strict priority MEI(11)>MSI(3)>MTI(7)>SEI_M(9)>SSI_M(1)>STI_M(5)>LCOFI_M(13)
    cause += (resp && irq.m_ext) ? 11
             : (resp && irq.m_sw) ? 3
             : (resp && irq.m_timer) ? 7
             : (resp && irq.m_s_ext) ? 9
             : (resp && irq.m_s_sw) ? 1
             : (resp && irq.m_s_timer) ? 5
             : (resp && irq.m_lcof) ? 13
             : m_ecall ? 11
             : (u_ecall && !d_uecall) ? 8
             : (s_ecall && !d_secall) ? 9
             : (pf_inst && !d_pf_inst) ? 12
             : (ma_load && !d_ma_load) ? 4
             : (ma_store && !d_ma_store) ? 6
             : (pf_load && !d_pf_load) ? 13
             : (pf_store && !d_pf_store) ? 15
             : (bp && !d_bp) ? 3
             : (illegal && !d_illegal) ? 2
                                       : 0;
    if (d) d->CSR_RegFile[csr_mcause] = cause;
    t.privilege = RISCV_MODE_M; t.cause = cause;
    t.trap_pc = trap_target(mtvec, cause);

    mstatus = (mstatus & ~MSTATUS_MPP) | ((q.privilege & 0x3) << 11);  // MPP = q.privilege
    mstatus = (mstatus & MSTATUS_MIE) ? (mstatus | MSTATUS_MPIE) : (mstatus & ~MSTATUS_MPIE);  // MPIE = MIE
    mstatus &= ~MSTATUS_MIE;
    if (d) d->CSR_RegFile[csr_mstatus] = mstatus;
    if (d) d->CSR_RegFile[csr_sstatus] = mstatus & kSstatusMask;
    if (d) d->privilege = RISCV_MODE_M;
    if (d) d->CSR_RegFile[csr_mtval] = (!is_irq && (pf || illegal || bp)) ? rb.trap_val : 0;
  } else if (s_trap) {
    if (d) d->CSR_RegFile[csr_sepc] = rb.pc;
    const bool is_irq = s_irq;
    xlen_t cause = is_irq ? (xlen_t(1) << (XLEN - 1)) : xlen_t(0);
    // D17 + Sscofpmf: strict S-mode interrupt priority SEI(9)>SSI(1)>STI(5)>LCOFI(13)
    cause += (resp && irq.s_ext) ? 9
             : (resp && irq.s_sw) ? 1
             : (resp && irq.s_timer) ? 5
             : (resp && irq.s_lcof) ? 13
             : (s_ecall && d_secall) ? 9
             : (u_ecall && d_uecall) ? 8
             : (pf_inst && d_pf_inst) ? 12
             : (ma_load && d_ma_load) ? 4
             : (ma_store && d_ma_store) ? 6
             : (pf_load && d_pf_load) ? 13
             : (pf_store && d_pf_store) ? 15
             : (bp && d_bp) ? 3
             : (illegal && d_illegal) ? 2
                                      : 0;
    if (d) d->CSR_RegFile[csr_scause] = cause;
    t.privilege = 1; t.cause = cause;
    t.trap_pc = trap_target(stvec, cause);

    sstatus = q.privilege == 1 ? (sstatus | MSTATUS_SPP) : (sstatus & ~MSTATUS_SPP);  // SPP = q.privilege
    sstatus = (sstatus & MSTATUS_SIE) ? (sstatus | MSTATUS_SPIE) : (sstatus & ~MSTATUS_SPIE);  // SPIE = SIE
    sstatus &= ~MSTATUS_SIE;
    if (d) d->CSR_RegFile[csr_sstatus] = sstatus;
    if (d) d->CSR_RegFile[csr_mstatus] = (q.CSR_RegFile[csr_mstatus] & ~kSstatusWriteMask) | (sstatus & kSstatusWriteMask);
    if (d) d->privilege = 1;
    if (d) d->CSR_RegFile[csr_stval] = (!is_irq && (pf || illegal || bp)) ? rb.trap_val : 0;
  } else if (rb.mret) {
    mstatus = (mstatus & MSTATUS_MPIE) ? (mstatus | MSTATUS_MIE) : (mstatus & ~MSTATUS_MIE);  // MIE = MPIE
    const uint8_t target_priv = GET_MPP(mstatus);
    if (d) d->privilege = target_priv;
    // D06: MRET clears MPRV when returning to a privilege mode < M
    if (target_priv != RISCV_MODE_M) mstatus &= ~xlen_t(MSTATUS_MPRV);
    mstatus |= MSTATUS_MPIE;
    mstatus &= ~MSTATUS_MPP;  // MPP = U
    if (d) d->CSR_RegFile[csr_mstatus] = mstatus;
    if (d) d->CSR_RegFile[csr_sstatus] = mstatus & kSstatusMask;
    t.epc = q.CSR_RegFile[csr_mepc];
  } else if (rb.sret) {
    sstatus = (sstatus & MSTATUS_SPIE) ? (sstatus | MSTATUS_SIE) : (sstatus & ~MSTATUS_SIE);  // SIE = SPIE
    if (d) d->privilege = GET_SPP(sstatus);
    sstatus |= MSTATUS_SPIE;
    sstatus &= ~MSTATUS_SPP;  // SPP = U
    if (d) d->CSR_RegFile[csr_sstatus] = sstatus;
    // D06: SRET unconditionally clears mstatus.MPRV (bit 17)
    if (d) d->CSR_RegFile[csr_mstatus] =
        ((q.CSR_RegFile[csr_mstatus] & ~kSstatusWriteMask) | (sstatus & kSstatusWriteMask)) & ~xlen_t(MSTATUS_MPRV);
    t.epc = q.CSR_RegFile[csr_sepc];
  }
  return t;
}

// The committing CSR instruction's write (the ROB gives its CSR, command and the value of its fact). The aliases
// (sie/sip/sstatus) update the machine register and the derived supervisor view.
void Csr::csr_write(const Regs &q, Regs &d) {
  const RobCsrIO &w = *in.rob2csr;
  if (!(w.commit && w.we)) return;

  const int csr_idx = w.idx;
  // D02/D03: mhartid and misa (plus mandatory RO-0 Machine Info CSRs and RO Zicntr/Zihpm/Sscofpmf aliases) are read-only
  if (csr_idx == number_mhartid || csr_idx == number_misa) return;
  if (csr_idx == number_mvendorid || csr_idx == number_marchid ||
      csr_idx == number_mimpid || csr_idx == number_mconfigptr) return;
  if (csr_idx == number_cycle || csr_idx == number_time || csr_idx == number_instret ||
      csr_idx == number_scountovf || (csr_idx >= number_hpmcounter3 && csr_idx <= number_hpmcounter31)) return;

  // Zihpm + Sscofpmf: mhpmevent3..31 and mhpmcounter3..31 (3..10 physical, 11..31 WARL-0)
  if (csr_idx >= number_mhpmevent3 && csr_idx <= number_mhpmevent31) {
    const int k = csr_idx - number_mhpmevent3;
    if (k >= HPM_NUM) return;
    const xlen_t old_val = q.hpm_event[k];
    xlen_t wdata = w.wdata;
    if (w.wcmd == CSR_S) wdata = (wdata | old_val);
    else if (w.wcmd == CSR_C) wdata = (~wdata & old_val);
    d.hpm_event[k] = wdata & kMhpmeventWriteMask;
    return;
  }
  if (csr_idx >= number_mhpmcounter3 && csr_idx <= number_mhpmcounter31) {
    const int k = csr_idx - number_mhpmcounter3;
    if (k >= HPM_NUM) return;
    const xlen_t old_val = q.hpm_counter[k];
    xlen_t wdata = w.wdata;
    if (w.wcmd == CSR_S) wdata = (wdata | old_val);
    else if (w.wcmd == CSR_C) wdata = (~wdata & old_val);
    d.hpm_counter[k] = wdata;
    return;
  }

  // D12: for mip/sip RMW, old_val reads stored software bits (seip_sw only, NOT seip_ext).
  const xlen_t deleg = q.CSR_RegFile[csr_mideleg] & kDelegBits;
  const xlen_t old_val = (csr_idx == number_sip)
                             ? (q.CSR_RegFile[csr_mip] & deleg)
                             : q.CSR_RegFile[cvt_number_to_csr(csr_idx)];
  xlen_t wdata = w.wdata;   // the value written (CSRRS / CSRRC: combined with the old value)
  if (w.wcmd == CSR_S) wdata = (wdata | old_val);
  else if (w.wcmd == CSR_C) wdata = (~wdata & old_val);

  // machine register `m`, written through its supervisor alias with `s_mask` or directly with `m_mask`
  auto write_pair = [&](int m, int s, bool via_s, xlen_t m_mask, xlen_t s_mask, xlen_t s_view) {
    d.CSR_RegFile[m] = via_s ? (q.CSR_RegFile[m] & ~s_mask) | (wdata & s_mask)
                             : (m == csr_mstatus || m == csr_mip
                                    ? (q.CSR_RegFile[m] & ~m_mask) | (wdata & m_mask)
                                    : (wdata & m_mask));
    d.CSR_RegFile[s] = d.CSR_RegFile[m] & s_view;   // the supervisor view: sstatus shows UXL (read-only) that a write cannot change
  };
  if (csr_idx == number_mie || csr_idx == number_sie) {
    write_pair(csr_mie, csr_sie, csr_idx == number_sie, kMieMask, deleg, deleg);
  } else if (csr_idx == number_mip || csr_idx == number_sip) {
    // D11 + Sstc + Sscofpmf: mip SW write mask is 0x2222 (0x2202 when menvcfg.STCE == 1); sip writes SSIP|LCOFIP (0x2002) & deleg
    const xlen_t mip_wmask = ((q.CSR_RegFile[csr_menvcfg] & kMenvcfgStce) != 0)
                                 ? (xlen_t(kMipWriteMask) & ~xlen_t(MIP_STIP))
                                 : xlen_t(kMipWriteMask);
    write_pair(csr_mip, csr_sip, csr_idx == number_sip, mip_wmask, xlen_t(kSipWriteMask) & deleg, deleg);
    d.CSR_RegFile[csr_sip] = eff_mip(d) & deleg;
  } else if (csr_idx == number_mideleg) {
    d.CSR_RegFile[csr_mideleg] = wdata & kDelegBits;
    d.CSR_RegFile[csr_sie] = q.CSR_RegFile[csr_mie] & d.CSR_RegFile[csr_mideleg];
    d.CSR_RegFile[csr_sip] = eff_mip(q) & d.CSR_RegFile[csr_mideleg];
  } else if (csr_idx == number_mstatus || csr_idx == number_sstatus) {
    write_pair(csr_mstatus, csr_sstatus, csr_idx == number_sstatus, kMstatusWriteMask, kSstatusWriteMask, kSstatusMask);
    // D14: mstatus.MPP == 2'b10 (reserved) always legalizes to 2'b00 (U)
    if (csr_idx == number_mstatus && (((d.CSR_RegFile[csr_mstatus] >> MSTATUS_MPP_SHIFT) & 3u) == 2u)) {
      d.CSR_RegFile[csr_mstatus] &= ~xlen_t(MSTATUS_MPP);
    }
    {  // SD follows FS
      const xlen_t sd = xlen_t(1) << (XLEN - 1);
      if (((d.CSR_RegFile[csr_mstatus] >> 13) & 3) == 3) d.CSR_RegFile[csr_mstatus] |= sd; else d.CSR_RegFile[csr_mstatus] &= ~sd;
      d.CSR_RegFile[csr_sstatus] = d.CSR_RegFile[csr_mstatus] & kSstatusMask;
    }
  } else if (csr_idx == number_medeleg) {
    // D10: medeleg WARL write mask == 0xb3fe
    d.CSR_RegFile[csr_medeleg] = wdata & kMedelegWriteMask;
  } else if (csr_idx == number_mepc || csr_idx == number_sepc) {
    // D04: RVC=1 clears bit 0; RVC=0 clears bits [1:0]
    d.CSR_RegFile[cvt_number_to_csr(csr_idx)] = wdata & ~(kRvc ? xlen_t(1) : xlen_t(3));
  } else if (csr_idx == number_mtvec || csr_idx == number_stvec) {
    // D15: mtvec/stvec WARL: clear bit 1 (MODE 2->0, 3->1), preserve base [63:2]
    d.CSR_RegFile[cvt_number_to_csr(csr_idx)] = wdata & ~xlen_t(2);
  } else if (csr_idx == number_satp) {
    // rv64: only Bare (0) and Sv39 (8) are implemented; any other mode leaves satp unchanged (as in the function model)
    if (!((wdata >> 60) != 0 && (wdata >> 60) != 8)) d.CSR_RegFile[csr_satp] = wdata;
  } else if (csr_idx == number_menvcfg) {
    d.CSR_RegFile[csr_menvcfg] = wdata & kMenvcfgWriteMask;
    if ((d.CSR_RegFile[csr_menvcfg] & kMenvcfgStce) != 0) {
      d.CSR_RegFile[csr_mip] &= ~xlen_t(MIP_STIP);  // Sstc: clear sw stip when STCE=1
    }
    d.CSR_RegFile[csr_sip] = eff_mip(d) & deleg;
  } else if (csr_idx == number_senvcfg) {
    d.CSR_RegFile[csr_senvcfg] = wdata & kSenvcfgWriteMask;
  } else if (csr_idx == number_mcounteren || csr_idx == number_scounteren) {
    d.CSR_RegFile[cvt_number_to_csr(csr_idx)] = wdata & kCounterenWriteMask;
  } else if (csr_idx == number_mcountinhibit) {
    d.CSR_RegFile[csr_mcountinhibit] = wdata & kMcountinhibitWriteMask;
  } else {
    d.CSR_RegFile[cvt_number_to_csr(csr_idx)] = wdata;
  }
}

// The clock edge: the trap / xRET state, the committed CSR write (and the latch of an executed one), the interrupt lines;
// then the views the rest of the CPU reads.
void Csr::seq() {
  const Regs q = q_;   // the registers of this cycle
  exception(q, &q_);
  csr_write(q, q_);
  interrupt_inject();
  // Sstc & Zicntr: 1-cycle registered mtime_q / stip_hw_q and cycle/instret counters (matches RTL csr_regfile.sv)
  q_.mtime_q = in.csr_interrupt_inject_io->mtime;
  q_.stip_hw_q = (q.mtime_q >= q.CSR_RegFile[csr_stimecmp]);
  const bool mcycle_wr = in.rob2csr->commit && in.rob2csr->we && (in.rob2csr->idx == number_mcycle);
  const bool minstret_wr = in.rob2csr->commit && in.rob2csr->we && (in.rob2csr->idx == number_minstret);
  if (!mcycle_wr && ((q.CSR_RegFile[csr_mcountinhibit] & 1u) == 0)) {
    q_.CSR_RegFile[csr_mcycle] = q.CSR_RegFile[csr_mcycle] + 1;
  }
  if (!minstret_wr && ((q.CSR_RegFile[csr_mcountinhibit] & 4u) == 0) && in.rob2csr->retire_cnt != 0) {
    q_.CSR_RegFile[csr_minstret] = q.CSR_RegFile[csr_minstret] + in.rob2csr->retire_cnt;
  }
  // Zihpm + Sscofpmf: 8 physical 64-bit counters (hpmcounter3..10), OF[63], LCOFI IRQ #13 pulse into mip[13]
  if (in.hpm_ev != nullptr) {
    const xlen_t inh_reg = q.CSR_RegFile[csr_mcountinhibit];
    bool any_lcofi = false;
    for (int i = 0; i < HPM_NUM; i++) {
      const bool wr_cnt = in.rob2csr->commit && in.rob2csr->we && (in.rob2csr->idx == (number_mhpmcounter3 + i));
      const bool wr_ev  = in.rob2csr->commit && in.rob2csr->we && (in.rob2csr->idx == (number_mhpmevent3 + i));
      const xlen_t ev   = q.hpm_event[i];
      const uint32_t sel = static_cast<uint32_t>(ev & 0xFFu);
      const bool inh_cnt = ((inh_reg >> (3 + i)) & 1u) != 0;
      const bool inh_priv = (q.privilege == 3u && ((ev >> 62) & 1u)) ||
                            (q.privilege == 1u && ((ev >> 61) & 1u)) ||
                            (q.privilege == 0u && ((ev >> 60) & 1u));
      const uint64_t inc = (sel >= 1u && sel <= static_cast<uint32_t>(HpmBus::kMaxEv))
                               ? static_cast<uint64_t>(in.hpm_ev->ev[sel - 1u])
                               : 0ull;
      if (!wr_cnt && !inh_cnt && !inh_priv && inc != 0ull) {
        const uint64_t old_v = q.hpm_counter[i];
        const uint64_t new_v = old_v + inc;
        q_.hpm_counter[i] = new_v;
        if (new_v < old_v && !wr_ev && (((ev >> 63) & 1u) == 0)) {
          q_.hpm_event[i] |= (xlen_t(1) << 63);
          any_lcofi = true;
        }
      }
    }
    if (any_lcofi) {
      q_.CSR_RegFile[csr_mip] |= xlen_t(MIP_LCOFIP);
    }
  }
  q_.CSR_RegFile[csr_sip] = eff_mip(q_) & (q_.CSR_RegFile[csr_mideleg] & kDelegBits);
  refresh();
}
