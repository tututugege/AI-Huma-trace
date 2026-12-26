    .section .text
    .option push
    .option norelax

    .section .bss
    .align 3
    .globl g_lcofi_s_cnt
g_lcofi_s_cnt:
    .dword 0
    .globl g_lcofi_s_scause
g_lcofi_s_scause:
    .dword 0
    .globl g_lcofi_s_scountovf
g_lcofi_s_scountovf:
    .dword 0
    .globl g_lcofi_s_sip_after
g_lcofi_s_sip_after:
    .dword 0

    .section .text

/* Dedicated S-mode LCOFI handler: logs scause, scountovf, clears sip.LCOFIP, verifies sip cleared, exits via ecall */
    .align 4
    .globl lcofi_s_handler
lcofi_s_handler:
    la   t0, g_lcofi_s_cnt
    ld   t1, 0(t0)
    addi t1, t1, 1
    sd   t1, 0(t0)

    csrr t1, scause
    la   t0, g_lcofi_s_scause
    sd   t1, 0(t0)

    csrr t1, 0xda0           /* scountovf */
    la   t0, g_lcofi_s_scountovf
    sd   t1, 0(t0)

    /* Clear LCOFIP (bit 13) in sip directly from S-mode */
    li   t0, (1 << 13)
    csrc sip, t0
    csrr t1, sip
    la   t0, g_lcofi_s_sip_after
    sd   t1, 0(t0)

    /* Clear SIE and return to M-mode harness via S-ecall */
    li   t0, (1 << 1)
    csrc sstatus, t0
    ecall
1:  j    1b

/* CSR access probes for privilege / RO trap tests */
    .align 2
    .globl fn_read_scountovf_ret_a0
fn_read_scountovf_ret_a0:
    csrr t0, 0xda0
    la   t1, g_lcofi_s_scountovf
    sd   t0, 0(t1)
    ecall

    .align 2
    .globl fn_write_scountovf
fn_write_scountovf:
    csrw 0xda0, zero
    ret

    .align 2
    .globl fn_write_hpm3_ro
fn_write_hpm3_ro:
    csrw 0xc03, zero
    ret

    .align 2
    .globl fn_write_hpm10_ro
fn_write_hpm10_ro:
    csrw 0xc0a, zero
    ret

    .align 2
    .globl fn_write_hpm11_ro
fn_write_hpm11_ro:
    csrw 0xc0b, zero
    ret

    .align 2
    .globl fn_read_hpm3
fn_read_hpm3:
    csrr t0, 0xc03
    ecall

    .align 2
    .globl fn_read_hpm10
fn_read_hpm10:
    csrr t0, 0xc0a
    ecall

    .align 2
    .globl fn_read_hpm11
fn_read_hpm11:
    csrr t0, 0xc0b
    ecall

    .align 2
    .globl fn_read_mhpmevent3
fn_read_mhpmevent3:
    csrr t0, 0x323
    ecall

    .align 2
    .globl fn_read_mhpmcounter3
fn_read_mhpmcounter3:
    csrr t0, 0xb03
    ecall

/* Execute 16 NOPs then ecall (for S/U privilege filtering tests) */
    .align 2
    .globl fn_run_16_nops
fn_run_16_nops:
    nop; nop; nop; nop; nop; nop; nop; nop
    nop; nop; nop; nop; nop; nop; nop; nop
    ecall

/* Spin in M-mode with MIE=1 until LCOFI fires (catchable via run_in_mmode_catch) */
    .align 2
    .globl fn_mmode_wait_lcofi
fn_mmode_wait_lcofi:
    li   t0, (1 << 3)        /* MSTATUS_MIE */
    csrs mstatus, t0
    li   t1, 64
1:
    addi t1, t1, -1
    bnez t1, 1b
    ret

/* Spin in S-mode with SIE=1 until delegated LCOFI fires */
    .align 2
    .globl fn_smode_wait_lcofi
fn_smode_wait_lcofi:
    li   t0, (1 << 1)        /* SSTATUS_SIE */
    csrs sstatus, t0
    li   t1, 64
1:
    addi t1, t1, -1
    bnez t1, 1b
    ecall

/* Immediately take pending S-mode IRQ with SIE=1 (for priority check SSI > LCOFI) */
    .align 2
    .globl fn_smode_enable_sie
fn_smode_enable_sie:
    li   t0, (1 << 1)
    csrs sstatus, t0
    nop
    nop
    nop
    nop
    ecall

/* =========================================================================
 * Exact cycle-boundary HPM semantics tests (norvc, exact architectural counts)
 * ========================================================================= */

/* 1) Enable (0 -> EV_INSTRET) & Disable (EV_INSTRET -> 0) exact same-cycle test:
 * Pre: mcountinhibit=0, mhpmevent3=0
 *   csrw mhpmcounter3, 100
 *   csrw mhpmevent3, EV_INSTRET  (old sel=0 -> MUST NOT count self -> cnt stays 100)
 *   csrr a0, mhpmcounter3        (reads 100! retires with EV_INSTRET -> cnt=101)
 *   3x addi                      (cnt=104)
 *   csrw mhpmevent3, 0           (old sel=EV_INSTRET -> MUST count self -> cnt=105)
 *   2x addi                      (sel=0 -> cnt stays 105)
 *   csrr a1, mhpmcounter3        (reads 105! sel=0 -> cnt stays 105)
 * Writes out[0]=a0 (expected 100), out[1]=a1 (expected 105).
 */
    .align 2
    .globl fn_hpm_en_dis_exact
fn_hpm_en_dis_exact:
    .option push
    .option norvc
    li   t0, 100
    li   t1, 2               /* EV_INSTRET */
    csrw 0x320, zero         /* mcountinhibit = 0 */
    csrw 0x323, zero         /* mhpmevent3 = 0 */
    csrw 0xb03, t0           /* mhpmcounter3 = 100 */
    csrw 0x323, t1           /* 0 -> EV_INSTRET: old sel=0 -> stays 100 */
    csrr t2, 0xb03           /* reads 100, then +1 -> 101 */
    addi t3, zero, 1         /* 102 */
    addi t4, zero, 2         /* 103 */
    addi t5, zero, 3         /* 104 */
    csrw 0x323, zero         /* EV_INSTRET -> 0: old sel=2 -> +1 -> 105 */
    addi t3, t3, 1           /* sel=0 -> stays 105 */
    addi t4, t4, 1           /* sel=0 -> stays 105 */
    csrr t6, 0xb03           /* reads 105 */
    sd   t2, 0(a0)
    sd   t6, 8(a0)
    ret
    .option pop

/* 2) mcountinhibit[3] transition (0 -> 1 & 1 -> 0) exact same-cycle test:
 *   csrw mhpmcounter3, 200       (wr_cnt wins -> stays 200)
 *   csrw mcountinhibit, 1<<3     (old inh=0 -> counts self -> 201)
 *   3x addi                      (inh=1 -> stays 201)
 *   csrr t2, mhpmcounter3        (reads 201, inh=1 -> stays 201)
 *   csrw mcountinhibit, 0        (old inh=1 -> MUST NOT count self -> stays 201)
 *   csrr t3, mhpmcounter3        (reads 201, inh=0 -> counts self -> 202)
 *   addi                         (203)
 *   csrr t4, mhpmcounter3        (reads 203)
 * Writes out[0..2] = (201, 201, 203).
 */
    .align 2
    .globl fn_hpm_inhibit_exact
fn_hpm_inhibit_exact:
    .option push
    .option norvc
    li   t0, 200
    li   t1, 2               /* EV_INSTRET */
    li   t5, 8               /* 1 << 3 */
    csrw 0x320, zero         /* mcountinhibit = 0 */
    csrw 0x323, t1           /* mhpmevent3 = EV_INSTRET */
    csrw 0xb03, t0           /* mhpmcounter3 = 200 (wr_cnt suppresses +1) */
    csrw 0x320, t5           /* inhibit 0->1: old inh=0 -> +1 -> 201 */
    addi t6, zero, 1         /* inh=1 -> stays 201 */
    addi t6, t6, 1           /* inh=1 -> stays 201 */
    addi t6, t6, 1           /* inh=1 -> stays 201 */
    csrr t2, 0xb03           /* reads 201 */
    csrw 0x320, zero         /* inhibit 1->0: old inh=1 -> stays 201 */
    csrr t3, 0xb03           /* reads 201, then +1 -> 202 */
    addi t6, t6, 1           /* 203 */
    csrr t4, 0xb03           /* reads 203 */
    csrw 0x323, zero
    sd   t2, 0(a0)
    sd   t3, 8(a0)
    sd   t4, 16(a0)
    ret
    .option pop

/* 3) Privilege filter MINH flip (0 -> 1 & 1 -> 0) in M-mode exact same-cycle test:
 *   csrw mhpmevent3, EV_INSTRET  (MINH=0)
 *   csrw mhpmcounter3, 300       (wr_cnt wins -> stays 300)
 *   csrw mhpmevent3, MINH|INST   (old MINH=0 -> counts self -> 301)
 *   2x addi                      (MINH=1 -> stays 301)
 *   csrr t2, mhpmcounter3        (reads 301, MINH=1 -> stays 301)
 *   csrw mhpmevent3, EV_INSTRET  (old MINH=1 -> MUST NOT count self -> stays 301)
 *   csrr t3, mhpmcounter3        (reads 301, MINH=0 -> counts self -> 302)
 *   addi                         (303)
 *   csrr t4, mhpmcounter3        (reads 303)
 * Writes out[0..2] = (301, 301, 303).
 */
    .align 2
    .globl fn_hpm_minh_flip_exact
fn_hpm_minh_flip_exact:
    .option push
    .option norvc
    li   t0, 300
    li   t1, 2               /* EV_INSTRET */
    li   t5, 1
    slli t5, t5, 62
    or   t5, t5, t1          /* HPM_MINH | EV_INSTRET */
    csrw 0x320, zero
    csrw 0x323, t1           /* MINH=0, EV_INSTRET */
    csrw 0xb03, t0           /* mhpmcounter3 = 300 */
    csrw 0x323, t5           /* MINH 0->1: old MINH=0 -> +1 -> 301 */
    addi t6, zero, 1         /* MINH=1 -> stays 301 */
    addi t6, t6, 1           /* MINH=1 -> stays 301 */
    csrr t2, 0xb03           /* reads 301 */
    csrw 0x323, t1           /* MINH 1->0: old MINH=1 -> stays 301 */
    csrr t3, 0xb03           /* reads 301, then +1 -> 302 */
    addi t6, t6, 1           /* 303 */
    csrr t4, 0xb03           /* reads 303 */
    csrw 0x323, zero
    sd   t2, 0(a0)
    sd   t3, 8(a0)
    sd   t4, 16(a0)
    ret
    .option pop

/* 4a) Critical overflow exact boundary (0xFFFF_FFFF_FFFF_FFFF + 1 -> 0):
 *   csrw mhpmcounter3, -1        (wr_cnt wins -> cnt=~0, OF=0, mip.LCOFIP=0)
 *   csrr t1, mhpmevent3          (reads OF=0; THIS csrr wraps ~0+1->0, sets OF=1, scountovf[3]=1, mip.LCOFIP=1!)
 *   csrr t2, mhpmcounter3        (reads 0! then +1 -> 1)
 *   csrr t3, mhpmevent3          (reads HPM_OF|EV_INSTRET! then +1 -> 2)
 *   csrr t4, scountovf           (reads 1<<3! then +1 -> 3)
 *   csrr t5, mip                 (reads mip with LCOFIP=1! then +1 -> 4)
 *   csrr t6, mhpmcounter3        (reads 4!)
 * Writes out[0..5] = (t1, t2, t3, t4, t5, t6).
 */
    .align 2
    .globl fn_hpm_ovf_exact
fn_hpm_ovf_exact:
    .option push
    .option norvc
    li   t0, 2               /* EV_INSTRET */
    csrw 0x320, zero
    csrw mip, zero
    csrw 0x323, t0           /* mhpmevent3 = EV_INSTRET (OF=0) */
    li   t0, -1
    csrw 0xb03, t0           /* mhpmcounter3 = ~0ULL (wr_cnt wins -> no wrap!) */
    csrr t1, 0x323           /* reads EV_INSTRET (OF=0); wraps ~0+1 -> 0, sets OF=1 & LCOFIP=1 */
    csrr t2, 0xb03           /* reads 0, -> 1 */
    csrr t3, 0x323           /* reads HPM_OF|EV_INSTRET, -> 2 */
    csrr t4, 0xda0           /* reads 1<<3, -> 3 */
    csrr t5, mip             /* reads mip (bit 13 set), -> 4 */
    csrr t6, 0xb03           /* reads 4 */
    csrw 0x323, zero
    sd   t1, 0(a0)
    sd   t2, 8(a0)
    sd   t3, 16(a0)
    sd   t4, 24(a0)
    sd   t5, 32(a0)
    sd   t6, 40(a0)
    ret
    .option pop

/* 4b) Same-cycle write-counter priority when cnt == ~0ULL & EV_INSTRET active:
 *   csrw mhpmcounter3, -1        (cnt=~0, wr_cnt wins -> no wrap)
 *   csrw mhpmcounter3, 0x1234    (cnt WAS ~0, EV_INSTRET active, BUT wr_cnt wins -> cnt=0x1234, NO wrap, OF=0, mip=0!)
 *   csrw mcountinhibit, 1<<3     (old inh=0 -> cnt=0x1235, no wrap)
 * Writes out[0..3] = (cnt=0x1235, ev=EV_INSTRET, scountovf=0, mip&LCOFIP=0).
 */
    .align 2
    .globl fn_hpm_wr_cnt_no_ovf
fn_hpm_wr_cnt_no_ovf:
    .option push
    .option norvc
    li   t0, 2               /* EV_INSTRET */
    li   t1, -1
    li   t2, 0x1234
    li   t3, 8               /* 1 << 3 */
    csrw 0x320, zero
    csrw mip, zero
    csrw 0x323, t0
    csrw 0xb03, t1           /* cnt = ~0ULL */
    csrw 0xb03, t2           /* wr_cnt overrides ~0+1 wrap -> cnt = 0x1234, OF=0 */
    csrw 0x320, t3           /* old inh=0 -> cnt = 0x1235, then inhibited */
    csrr t4, 0xb03           /* 0x1235 */
    csrr t5, 0x323           /* EV_INSTRET (OF=0) */
    csrr t6, 0xda0           /* 0 */
    csrr t1, mip             /* LCOFIP=0 */
    csrw 0x320, zero
    csrw 0x323, zero
    sd   t4, 0(a0)
    sd   t5, 8(a0)
    sd   t6, 16(a0)
    sd   t1, 24(a0)
    ret
    .option pop

/* 4c) Same-cycle write-event priority when cnt == ~0ULL & EV_INSTRET active:
 *   csrw mhpmcounter3, -1        (cnt=~0, wr_cnt wins -> no wrap)
 *   csrw mhpmevent3, 0           (old sel=EV_INSTRET -> cnt wraps ~0+1->0, BUT wr_ev wins -> ev=0 (OF=0), mip.LCOFIP=0!)
 * Writes out[0..3] = (cnt=0, ev=0, scountovf=0, mip&LCOFIP=0).
 */
    .align 2
    .globl fn_hpm_wr_ev_no_ovf
fn_hpm_wr_ev_no_ovf:
    .option push
    .option norvc
    li   t0, 2               /* EV_INSTRET */
    li   t1, -1
    csrw 0x320, zero
    csrw mip, zero
    csrw 0x323, t0
    csrw 0xb03, t1           /* cnt = ~0ULL */
    csrw 0x323, zero         /* old sel=2 wraps cnt->0, wr_ev wins -> ev=0 (OF=0), no LCOFI */
    csrr t4, 0xb03           /* 0 */
    csrr t5, 0x323           /* 0 */
    csrr t6, 0xda0           /* 0 */
    csrr t1, mip             /* LCOFIP=0 */
    sd   t4, 0(a0)
    sd   t5, 8(a0)
    sd   t6, 16(a0)
    sd   t1, 24(a0)
    ret
    .option pop

/* 4d) Wide multi-commit exact EV_INSTRET count (16 independent addi's -> exact delta 17) */
    .align 2
    .globl fn_hpm_wide16_exact
fn_hpm_wide16_exact:
    .option push
    .option norvc
    li   t0, 2               /* EV_INSTRET */
    csrw 0x320, zero
    csrw 0x323, zero
    csrw 0xb03, zero
    csrw 0x323, t0           /* old sel=0 -> cnt stays 0 */
    csrr a0, 0xb03           /* reads 0, retires -> +1 */
    addi t0, zero, 1         /* 2 */
    addi t1, zero, 2         /* 3 */
    addi t2, zero, 3         /* 4 */
    addi t3, zero, 4         /* 5 */
    addi t4, zero, 5         /* 6 */
    addi t5, zero, 6         /* 7 */
    addi t6, zero, 7         /* 8 */
    addi a2, zero, 8         /* 9 */
    addi a3, zero, 9         /* 10 */
    addi a4, zero, 10        /* 11 */
    addi a5, zero, 11        /* 12 */
    addi a6, zero, 12        /* 13 */
    addi a7, zero, 13        /* 14 */
    addi t0, t0, 1           /* 15 */
    addi t1, t1, 1           /* 16 */
    addi t2, t2, 1           /* 17 */
    csrr a1, 0xb03           /* reads 17 */
    csrw 0x323, zero
    sub  a0, a1, a0
    ret
    .option pop

/* =========================================================================
 * T07: Speculative wrong-path HPM rewind (counter drift & phantom overflow)
 * ========================================================================= */

/* 7a) Unpredictable 32-iter LFSR branch loop with asymmetric arm lengths (2 vs 9 insts)
 *     under active EV_INSTRET. Wrong-path dispatches execute 8x addi before rewind.
 *     Exact arch instret = 32*(12+2) + taken_cnt*2 + (32-taken_cnt)*9 + 1 = 737 - 7*taken_cnt.
 *     Writes out[0]=mhpmcounter3, out[1]=taken_cnt, out[2]=acc.
 */
    .align 2
    .globl fn_hpm_spec_rewind_lfsr
fn_hpm_spec_rewind_lfsr:
    .option push
    .option norvc
    li   t0, 0xace1          /* 16-bit LFSR */
    li   t1, 32              /* iteration counter */
    li   t2, 0               /* taken_cnt */
    li   t6, 0               /* acc */
    li   a1, 2               /* EV_INSTRET */
    li   a2, 8               /* 1 << 3 */
    csrw 0x320, zero         /* mcountinhibit = 0 */
    csrw 0x323, a1           /* mhpmevent3 = EV_INSTRET */
    csrw 0xb03, zero         /* mhpmcounter3 = 0 (wr_cnt wins -> 0) */
.L_lfsr_loop:
    srli t3, t0, 2           /* 1 */
    xor  t3, t3, t0          /* 2 */
    srli t4, t0, 3           /* 3 */
    xor  t3, t3, t4          /* 4 */
    srli t4, t0, 5           /* 5 */
    xor  t3, t3, t4          /* 6 */
    andi t3, t3, 1           /* 7 */
    srli t0, t0, 1           /* 8 */
    slli t4, t3, 15          /* 9 */
    or   t0, t0, t4          /* 10 */
    andi t5, t0, 1           /* 11 */
    bnez t5, .L_lfsr_taken   /* 12: unpredictable branch */
    /* Not-taken arm: 9 insts (8x addi + j) */
    addi t6, t6, 1           /* 13 */
    addi t6, t6, 2           /* 14 */
    addi t6, t6, 3           /* 15 */
    addi t6, t6, 4           /* 16 */
    addi t6, t6, 5           /* 17 */
    addi t6, t6, 6           /* 18 */
    addi t6, t6, 7           /* 19 */
    addi t6, t6, 8           /* 20 */
    j    .L_lfsr_join        /* 21 */
.L_lfsr_taken:
    /* Taken arm: 2 insts */
    addi t2, t2, 1           /* 13 */
    addi t6, t6, -1          /* 14 */
.L_lfsr_join:
    addi t1, t1, -1          /* +1 */
    bnez t1, .L_lfsr_loop    /* +2 */
    csrw 0x320, a2           /* +1 (old inh=0 -> counts self, then inhibited) */
    csrr a3, 0xb03
    csrw 0x320, zero
    csrw 0x323, zero
    sd   a3, 0(a0)
    sd   t2, 8(a0)
    sd   t6, 16(a0)
    ret
    .option pop

/* 7b/7c) Speculative overflow boundary rewind (mhpmcounter3 reaches 0xFFFF_FFFF_FFFF_FFFE at branch):
 *   a0 = out[10], a1 = is_test (0 = BPU warmup NOT-TAKEN, 1 = test mispredict TAKEN).
 *   Caller sets mideleg = IRQ_LCOFIP so phantom overflow would also pollute sip.LCOFIP.
 *   During warmup (a1=0): mhpmevent3=0, bnez is NOT-TAKEN -> trains BPU strongly NOT-TAKEN.
 *   During test (a1=1): mhpmevent3=EV_INSTRET, mhpmcounter3=-6 (~0ULL - 5):
 *     #1 divu t0, t2, t3      -> cnt = -5 (multi-cycle latency forces deep wrong-path speculation!)
 *     #2 addi t0, t0, -142    -> cnt = -4
 *     #3 add  t0, t0, a1      -> cnt = -3 (t0 = 1)
 *     #4 bnez t0, .L_ovf_r    -> cnt = -2 (0xFFFF_FFFF_FFFF_FFFE; TAKEN, mispredicted NOT-TAKEN!)
 *     [Wrong path fall-through: 16x addi wraps -2 -> -1 -> 0 -> 14, firing phantom OF & mip/sip.LCOFIP!]
 *     .L_ovf_r:
 *     #5 csrw mcountinhibit, 1<<3 -> old inh=0 counts self -> cnt = -1 (0xFFFF_FFFF_FFFF_FFFF), NO overflow!
 *     Read out[0..4] = (cnt=-1, ev=EV_INSTRET [OF=0], scountovf=0, mip [LCOFIP=0], sip [LCOFIP=0]).
 *     Then uninhibit (old inh=1 -> no self-count), execute 1 nop -> legitimate wrap -1 -> 0 (OF=1, LCOFIP=1),
 *     inhibit (old inh=0 -> cnt=1), read out[5..9] = (cnt=1, ev=OF|EV_INSTRET, scountovf=1<<3, mip, sip).
 */
    .align 2
    .globl fn_hpm_spec_rewind_ovf
fn_hpm_spec_rewind_ovf:
    .option push
    .option norvc
    slli t1, a1, 1           /* 0 for warmup, 2 (EV_INSTRET) for test (branchless) */
    li   t2, 1000
    li   t3, 7
    li   t4, -6              /* 0xFFFF_FFFF_FFFF_FFFA */
    li   t5, 8               /* 1 << 3 */
    li   t6, 0
    csrw 0x320, zero         /* mcountinhibit = 0 */
    csrw mip, zero
    csrw 0x323, t1           /* mhpmevent3 = 0 (warmup) or EV_INSTRET (test) */
    csrw 0xb03, t4           /* mhpmcounter3 = -6 (wr_cnt wins -> -6) */
    /* 4 right-path instructions up to mispredicted branch -> cnt = -2 (0xFFFF_FFFF_FFFF_FFFE) */
    divu t0, t2, t3          /* #1 -> -5 (slow divide opens deep speculative window) */
    addi t0, t0, -142        /* #2 -> -4 (0) */
    add  t0, t0, a1          /* #3 -> -3 (0 in warmup, 1 in test) */
    bnez t0, .L_ovf_right    /* #4 -> -2 (0xFFFF_FFFF_FFFF_FFFE) */
    /* Wrong path when a1==1 (executed architecturally only when a1==0 during warmup) */
    addi t6, t6, 1           /* spec -> -1 */
    addi t6, t6, 1           /* spec -> 0 (phantom overflow: OF=1, mip/sip.LCOFIP=1!) */
    addi t6, t6, 1           /* spec -> 1 */
    addi t6, t6, 1           /* spec -> 2 */
    addi t6, t6, 1           /* spec -> 3 */
    addi t6, t6, 1           /* spec -> 4 */
    addi t6, t6, 1           /* spec -> 5 */
    addi t6, t6, 1           /* spec -> 6 */
    addi t6, t6, 1           /* spec -> 7 */
    addi t6, t6, 1           /* spec -> 8 */
    addi t6, t6, 1           /* spec -> 9 */
    addi t6, t6, 1           /* spec -> 10 */
    addi t6, t6, 1           /* spec -> 11 */
    addi t6, t6, 1           /* spec -> 12 */
    addi t6, t6, 1           /* spec -> 13 */
    addi t6, t6, 1           /* spec -> 14 */
    beqz a1, .L_ovf_done
.L_ovf_right:
    csrw 0x320, t5           /* #5 old inh=0 -> counts self -> cnt = -1 (0xFFFF_FFFF_FFFF_FFFF), NO overflow */
    csrr t1, 0xb03           /* mhpmcounter3 == -1 */
    csrr t2, 0x323           /* mhpmevent3 == EV_INSTRET (OF=0) */
    csrr t3, 0xda0           /* scountovf == 0 */
    csrr t4, mip             /* mip.LCOFIP == 0 */
    csrr t6, sip             /* sip.LCOFIP == 0 */
    sd   t1, 0(a0)
    sd   t2, 8(a0)
    sd   t3, 16(a0)
    sd   t4, 24(a0)
    sd   t6, 32(a0)
    /* 7c: Legitimate architectural wrap on the very next instruction after uninhibit */
    csrw 0x320, zero         /* old inh=1 -> does NOT count self (cnt stays -1) */
    nop                      /* wraps -1 -> 0, sets OF=1, scountovf[3]=1, mip/sip.LCOFIP=1 */
    csrw 0x320, t5           /* old inh=0 -> counts self -> cnt = 1, now inhibited */
    csrr t1, 0xb03           /* mhpmcounter3 == 1 */
    csrr t2, 0x323           /* mhpmevent3 == HPM_OF | EV_INSTRET */
    csrr t3, 0xda0           /* scountovf == 1<<3 */
    csrr t4, mip             /* mip.LCOFIP == 1 */
    csrr t6, sip             /* sip.LCOFIP == 1 */
    sd   t1, 40(a0)
    sd   t2, 48(a0)
    sd   t3, 56(a0)
    sd   t4, 64(a0)
    sd   t6, 72(a0)
    csrw 0x320, zero
    csrw 0x323, zero
    csrw mip, zero
.L_ovf_done:
    ret
    .option pop

    .option pop
