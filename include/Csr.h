#pragma once
#include "IO.h"
#include "config.h"
#include <cstdlib>
#include <cstdio>

#define CSR_S 0b10
#define CSR_C 0b11

enum enum_number_csr_code {
  number_fflags = 0x001,   // F/D: fflags / frm / fcsr are three views of one register (value-free here)
  number_frm = 0x002,
  number_fcsr = 0x003,
  number_mtvec = 0x305,
  number_mepc = 0x341,
  number_mcause = 0x342,
  number_mie = 0x304,
  number_mip = 0x344,
  number_mtval = 0x343,
  number_mscratch = 0x340,
  number_mstatus = 0x300,
  number_mideleg = 0x303,
  number_medeleg = 0x302,
  number_sepc = 0x141,
  number_stvec = 0x105,
  number_scause = 0x142,
  number_sscratch = 0x140,
  number_stval = 0x143,
  number_sstatus = 0x100,
  number_sie = 0x104,
  number_sip = 0x144,
  number_satp = 0x180,
  number_mvendorid = 0xf11,
  number_marchid = 0xf12,
  number_mimpid = 0xf13,
  number_mhartid = 0xf14,
  number_mconfigptr = 0xf15,
  number_misa = 0x301,
  number_menvcfg = 0x30a,
  number_senvcfg = 0x10a,
  number_stimecmp = 0x14d,
  number_mcounteren = 0x306,
  number_scounteren = 0x106,
  number_mcountinhibit = 0x320,
  number_mcycle = 0xb00,
  number_minstret = 0xb02,
  number_cycle = 0xc00,
  number_time = 0xc01,
  number_instret = 0xc02,
  number_timeh = 0xc81,
  number_mhpmevent3 = 0x323,
  number_mhpmevent31 = 0x33f,
  number_mhpmcounter3 = 0xb03,
  number_mhpmcounter31 = 0xb1f,
  number_hpmcounter3 = 0xc03,
  number_hpmcounter31 = 0xc1f,
  number_scountovf = 0xda0,
};

enum enum_csr {
  csr_mtvec,
  csr_mepc,
  csr_mcause,
  csr_mie,
  csr_mip,
  csr_mtval,
  csr_mscratch,
  csr_mstatus,
  csr_mideleg,
  csr_medeleg,
  csr_sepc,
  csr_stvec,
  csr_scause,
  csr_sscratch,
  csr_stval,
  csr_sstatus,
  csr_sie,
  csr_sip,
  csr_satp,
  csr_mhartid,
  csr_misa,
  csr_fcsr,          // F/D
  csr_menvcfg,       // RVA22/23 light CSRs (CSR_NUM = 30)
  csr_senvcfg,
  csr_stimecmp,
  csr_mcounteren,
  csr_scounteren,
  csr_mcountinhibit,
  csr_mcycle,
  csr_minstret,
};

inline int cvt_number_to_csr(int csr_idx) {
  switch (csr_idx) {
  case number_mtvec:
    return csr_mtvec;
  case number_mepc:
    return csr_mepc;
  case number_mcause:
    return csr_mcause;
  case number_mie:
    return csr_mie;
  case number_mip:
    return csr_mip;
  case number_mtval:
    return csr_mtval;
  case number_mscratch:
    return csr_mscratch;
  case number_mstatus:
    return csr_mstatus;
  case number_mideleg:
    return csr_mideleg;
  case number_medeleg:
    return csr_medeleg;
  case number_sepc:
    return csr_sepc;
  case number_stvec:
    return csr_stvec;
  case number_scause:
    return csr_scause;
  case number_sscratch:
    return csr_sscratch;
  case number_stval:
    return csr_stval;
  case number_sstatus:
    return csr_sstatus;
  case number_sie:
    return csr_sie;
  case number_sip:
    return csr_sip;
  case number_satp:
    return csr_satp;
  case number_mvendorid:
  case number_marchid:
  case number_mimpid:
  case number_mhartid:
  case number_mconfigptr:
    return csr_mhartid;
  case number_misa:
    return csr_misa;
  case number_fflags:
  case number_frm:
  case number_fcsr:
    return csr_fcsr;
  case number_menvcfg:
    return csr_menvcfg;
  case number_senvcfg:
    return csr_senvcfg;
  case number_stimecmp:
    return csr_stimecmp;
  case number_mcounteren:
    return csr_mcounteren;
  case number_scounteren:
    return csr_scounteren;
  case number_mcountinhibit:
    return csr_mcountinhibit;
  case number_mcycle:
  case number_cycle:
    return csr_mcycle;
  case number_minstret:
  case number_instret:
    return csr_minstret;
  case number_time:
  case number_timeh:
    std::fprintf(stderr,
                 "Fatal: CSR 0x%x (time/timeh) is not stored in CSR_RegFile (read via Csr::read)\n",
                 csr_idx);
    std::abort();
  default:
    std::fprintf(stderr, "Fatal: unknown CSR index 0x%x\n", csr_idx);
    std::abort();
  }
}

// The CSR file: CPU-wide architectural state (SimCpu::csr). Every module reads it through csr_state(); only SimCpu writes
// it (seq at the clock edge, a checkpoint restore). It has no comb phase and no ports out. The status view (status:
// mstatus, sstatus, satp, privilege), the pending interrupt and the CSR read port are functions of its registers; the
// trap / xRET of this cycle's commit (trap_out: its target, mode, cause) is a function of the registers and the ROB's
// commit broadcast. seq applies the commit's trap / xRET, the committed CSR write and the interrupt lines.
class Csr {
public:
  // Per-cycle architectural/microarchitectural PMU increments wired unconditionally into Zihpm/Sscofpmf
  // (indexed by PmuEvent id 0..42; mhpmevent selector = id + 1, 0 = disabled).
  struct HpmBus {
    static constexpr int kMaxEv = 48;
    uint8_t ev[kMaxEv] = {};
  };

  // Registers: read by the comb phases, updated only by seq (from the registers and this cycle's wires).
  struct Regs {
    reg<XLEN> CSR_RegFile[CSR_NUM];
    reg<XLEN> hpm_event[HPM_NUM] = {};    // mhpmevent3..10 (OF|MINH|SINH|UINH|EV_SEL[7:0])
    reg<XLEN> hpm_counter[HPM_NUM] = {};  // mhpmcounter3..10 (64-bit physical counters)
    reg<2> privilege  = 0b11;
    bool seip_ext     = false;   // D12: external SEIP line (PLIC/XPS_INTC), OR'd with seip_sw in CSR_RegFile[csr_mip]
    uint64_t mtime_q  = 0;       // 1-cycle registered CLINT mtime (matches RTL csr_regfile::regs_q[R_MTIME])
    bool stip_hw_q    = false;   // 1-cycle registered (mtime_q >= stimecmp_q) (matches RTL stip_hw_q)
  };
  const Regs &q() const { return q_; }
  Regs &q_mut() { return q_; }   // checkpoint restore only (then refresh())
  CsrStatusIO status{};          // the status view of the registers (the front end, the LSU and the TLBs read it)
  bool interrupt_req() const { return irq_req_; }   // an enabled interrupt is pending
  struct TrapOut {               // the trap / xRET of this cycle's commit
    uint8_t privilege = 0;       // a trap: the mode it enters, its cause
    uint64_t cause = 0;
    wire<XLEN> trap_pc = 0, epc = 0;   // the redirect target of a trap / of an xRET
  };
  TrapOut trap_out() const { return exception(q_, nullptr); }
  // What seq reads (the commit's broadcast, the executed CSR write, the interrupt lines), bound by BackTop::init.
  struct In {
    const CsrInterruptInjectIO *csr_interrupt_inject_io = nullptr;
    const RobCsrIO *rob2csr = nullptr;
    const RobBroadcastIO *rob_bcast = nullptr;
    const HpmBus *hpm_ev = nullptr;
  } in;

  void init();

  void refresh();   // the views after the registers changed (seq, checkpoint restore)
  void seq();
  // D12 + Sstc: effective mip/sip ORs seip_ext with seip_sw, and replaces STIP with stip_hw_q when menvcfg.STCE == 1.
  reg<XLEN> effective_mip() const {
    reg<XLEN> m = q_.CSR_RegFile[csr_mip] | (q_.seip_ext ? reg<XLEN>(1u << 9) : reg<XLEN>(0));
    if ((q_.CSR_RegFile[csr_menvcfg] & (reg<XLEN>(1) << 63)) != 0) {
      m = (m & ~reg<XLEN>(1u << 5)) | (q_.stip_hw_q ? reg<XLEN>(1u << 5) : reg<XLEN>(0));
    }
    return m;
  }
  reg<XLEN> read(int idx) const {
    if (idx == number_mip) return effective_mip();
    if (idx == number_sip) return effective_mip() & (q_.CSR_RegFile[csr_mideleg] & reg<XLEN>(0x2222u));
    if (idx == number_time) return q_.mtime_q;
    if (idx == number_scountovf) {
      reg<XLEN> ovf = 0;
      for (int i = 0; i < HPM_NUM; i++) {
        if ((q_.hpm_event[i] >> 63) & 1u) ovf |= (reg<XLEN>(1) << (3 + i));
      }
      return (q_.privilege == 3u) ? ovf : (ovf & q_.CSR_RegFile[csr_mcounteren]);
    }
    if (idx >= number_mhpmevent3 && idx <= number_mhpmevent31) {
      const int k = idx - number_mhpmevent3;
      return (k < HPM_NUM) ? q_.hpm_event[k] : reg<XLEN>(0);
    }
    if (idx >= number_mhpmcounter3 && idx <= number_mhpmcounter31) {
      const int k = idx - number_mhpmcounter3;
      return (k < HPM_NUM) ? q_.hpm_counter[k] : reg<XLEN>(0);
    }
    if (idx >= number_hpmcounter3 && idx <= number_hpmcounter31) {
      const int k = idx - number_hpmcounter3;
      return (k < HPM_NUM) ? q_.hpm_counter[k] : reg<XLEN>(0);
    }
    return q_.CSR_RegFile[cvt_number_to_csr(idx)];
  }   // the read port (a combinational read of the register file)




private:
  // phases of one cycle, run in the order of the methods above
  bool irq_req_ = false;
  TrapOut exception(const Regs &q, Regs *d) const;   // d: also apply the state (seq)
  void csr_write(const Regs &q, Regs &d);
  void interrupt_inject();
  Regs q_;
};

// The CPU's CSR file (SimCpu::csr), read-only.
const Csr &csr_state();
