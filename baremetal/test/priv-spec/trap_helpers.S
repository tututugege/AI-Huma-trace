    .section .text
    .option push
    .option norelax

/* Global trap capture variables (defined here, extern in C) */
    .section .bss
    .align 3
    .globl g_saved_ctx
g_saved_ctx:
    .space 16 * 8          /* ra, sp, s0..s11 */

    .globl g_in_subtest
g_in_subtest:
    .dword 0

    .globl g_mtrap_cnt
g_mtrap_cnt:
    .dword 0
    .globl g_mcause
g_mcause:
    .dword 0
    .globl g_mepc
g_mepc:
    .dword 0
    .globl g_mtval
g_mtval:
    .dword 0
    .globl g_mstatus_trap
g_mstatus_trap:
    .dword 0

    .globl g_strap_cnt
g_strap_cnt:
    .dword 0
    .globl g_scause
g_scause:
    .dword 0
    .globl g_sepc
g_sepc:
    .dword 0
    .globl g_stval
g_stval:
    .dword 0
    .globl g_sstatus_trap
g_sstatus_trap:
    .dword 0

    .globl g_d05_leaked
g_d05_leaked:
    .dword 0

    .section .text
    .align 4
    .globl m_trap_handler
m_trap_handler:
    /* Use t0/t1 only; we either return via g_saved_ctx or spin */
    la   t0, g_mtrap_cnt
    ld   t1, 0(t0)
    addi t1, t1, 1
    sd   t1, 0(t0)

    csrr t1, mcause
    la   t0, g_mcause
    sd   t1, 0(t0)

    csrr t1, mepc
    la   t0, g_mepc
    sd   t1, 0(t0)

    csrr t1, mtval
    la   t0, g_mtval
    sd   t1, 0(t0)

    csrr t1, mstatus
    la   t0, g_mstatus_trap
    sd   t1, 0(t0)

    /* Ensure MIE=0, TVM=0, TSR=0, MPRV=0 when returning to M-mode harness */
    li   t0, (1 << 3) | (1 << 17) | (1 << 20) | (1 << 22)
    csrc mstatus, t0

    la   t0, g_in_subtest
    ld   t1, 0(t0)
    beqz t1, 1f
    sd   zero, 0(t0)

    /* Restore M-mode caller context and return directly in M-mode */
    la   t0, g_saved_ctx
    ld   ra,   0(t0)
    ld   sp,   8(t0)
    ld   s0,  16(t0)
    ld   s1,  24(t0)
    ld   s2,  32(t0)
    ld   s3,  40(t0)
    ld   s4,  48(t0)
    ld   s5,  56(t0)
    ld   s6,  64(t0)
    ld   s7,  72(t0)
    ld   s8,  80(t0)
    ld   s9,  88(t0)
    ld   s10, 96(t0)
    ld   s11, 104(t0)
    ret

1:
    /* Unexpected trap outside subtest: halt with error */
    li   a0, 99
    ebreak
    j    1b

    .align 4
    .globl s_trap_handler
s_trap_handler:
    la   t0, g_strap_cnt
    ld   t1, 0(t0)
    addi t1, t1, 1
    sd   t1, 0(t0)

    csrr t1, scause
    la   t0, g_scause
    sd   t1, 0(t0)

    csrr t1, sepc
    la   t0, g_sepc
    sd   t1, 0(t0)

    csrr t1, stval
    la   t0, g_stval
    sd   t1, 0(t0)

    csrr t1, sstatus
    la   t0, g_sstatus_trap
    sd   t1, 0(t0)

    /* Disable SIE and bounce back to M-mode harness via S-ecall (medeleg[9]==0) */
    li   t0, (1 << 1)
    csrc sstatus, t0
    ecall
1:  j    1b

/*
 * void run_in_mode(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(void))
 *   a0 = priv_mode (0=U, 1=S)
 *   a1 = extra bits to OR into mstatus before mret (e.g. TVM, TSR, MPRV, SPIE)
 *   a2 = target function PC
 */
    .align 2
    .globl run_in_mode
run_in_mode:
    la   t0, g_saved_ctx
    sd   ra,   0(t0)
    sd   sp,   8(t0)
    sd   s0,  16(t0)
    sd   s1,  24(t0)
    sd   s2,  32(t0)
    sd   s3,  40(t0)
    sd   s4,  48(t0)
    sd   s5,  56(t0)
    sd   s6,  64(t0)
    sd   s7,  72(t0)
    sd   s8,  80(t0)
    sd   s9,  88(t0)
    sd   s10, 96(t0)
    sd   s11, 104(t0)

    la   t0, g_in_subtest
    li   t1, 1
    sd   t1, 0(t0)

    /* Set mepc = fn */
    csrw mepc, a2

    /* Configure mstatus: clear MPP, MIE, MPIE, MPRV, TVM, TSR; set MPP=a0 and extra bits a1 */
    csrr t0, mstatus
    li   t1, (3 << 11) | (1 << 3) | (1 << 7) | (1 << 17) | (1 << 20) | (1 << 22)
    not  t1, t1
    and  t0, t0, t1
    slli t2, a0, 11
    or   t0, t0, t2
    or   t0, t0, a1
    csrw mstatus, t0
    mret

/*
 * void run_in_mode_via_sret(uint64_t spp, void (*fn)(void), void (*mepc_trap_pad)(void))
 *   Enters U(spp=0) or S(spp=1) via sret so mepc remains set to mepc_trap_pad!
 *   Essential for testing illegal MRET in U/S mode without infinite loop on buggy CPUs.
 */
    .align 2
    .globl run_in_mode_via_sret
run_in_mode_via_sret:
    la   t0, g_saved_ctx
    sd   ra,   0(t0)
    sd   sp,   8(t0)
    sd   s0,  16(t0)
    sd   s1,  24(t0)
    sd   s2,  32(t0)
    sd   s3,  40(t0)
    sd   s4,  48(t0)
    sd   s5,  56(t0)
    sd   s6,  64(t0)
    sd   s7,  72(t0)
    sd   s8,  80(t0)
    sd   s9,  88(t0)
    sd   s10, 96(t0)
    sd   s11, 104(t0)

    la   t0, g_in_subtest
    li   t1, 1
    sd   t1, 0(t0)

    /* Set mepc = mepc_trap_pad, sepc = fn */
    csrw mepc, a2
    csrw sepc, a1

    /* Clear MIE, SIE, SPIE, TSR; set MPP=S(1) so leaked mret lands safely in S, SPP=a0 */
    csrr t0, mstatus
    li   t1, (3 << 11) | (1 << 8) | (1 << 5) | (1 << 3) | (1 << 1) | (1 << 22)
    not  t1, t1
    and  t0, t0, t1
    li   t2, (1 << 11)
    or   t0, t0, t2
    slli t2, a0, 8
    or   t0, t0, t2
    csrw mstatus, t0
    sret

/*
 * void run_in_mmode_catch(void (*fn)(void))
 *   Runs fn() in M-mode; if fn() traps (to M or S->M), returns cleanly to caller.
 */
    .align 2
    .globl run_in_mmode_catch
run_in_mmode_catch:
    la   t0, g_saved_ctx
    sd   ra,   0(t0)
    sd   sp,   8(t0)
    sd   s0,  16(t0)
    sd   s1,  24(t0)
    sd   s2,  32(t0)
    sd   s3,  40(t0)
    sd   s4,  48(t0)
    sd   s5,  56(t0)
    sd   s6,  64(t0)
    sd   s7,  72(t0)
    sd   s8,  80(t0)
    sd   s9,  88(t0)
    sd   s10, 96(t0)
    sd   s11, 104(t0)

    la   t0, g_in_subtest
    li   t1, 1
    sd   t1, 0(t0)

    jalr ra, a0, 0

    /* Clear MPRV before touching memory to restore harness state */
    li   t0, (1 << 17)
    csrc mstatus, t0

    la   t0, g_in_subtest
    sd   zero, 0(t0)

    la   t0, g_saved_ctx
    ld   ra,   0(t0)
    ld   sp,   8(t0)
    ld   s0,  16(t0)
    ld   s1,  24(t0)
    ld   s2,  32(t0)
    ld   s3,  40(t0)
    ld   s4,  48(t0)
    ld   s5,  56(t0)
    ld   s6,  64(t0)
    ld   s7,  72(t0)
    ld   s8,  80(t0)
    ld   s9,  88(t0)
    ld   s10, 96(t0)
    ld   s11, 104(t0)
    ret

/* ---- Tiny assembly payloads for privilege/trap subtests ---- */

    .align 2
    .globl fn_read_mscratch
fn_read_mscratch:
    csrr t0, mscratch
    ecall
1:  j 1b

    .align 2
    .globl fn_write_mscratch
fn_write_mscratch:
    li   t0, 0x1234
    csrw mscratch, t0
    ecall
1:  j 1b

    .align 2
    .globl fn_read_sscratch
fn_read_sscratch:
    csrr t0, sscratch
    ecall
1:  j 1b

    .align 2
    .globl fn_read_satp
fn_read_satp:
    csrr t0, satp
    ecall
1:  j 1b

    .align 2
    .globl fn_write_satp_zero
fn_write_satp_zero:
    csrw satp, zero
    ecall
1:  j 1b

    .align 2
    .globl fn_write_mhartid
fn_write_mhartid:
    li   t0, 0x55
    csrw mhartid, t0
    ret

    .align 2
    .globl fn_csrrs_mhartid
fn_csrrs_mhartid:
    li   t0, 1
    csrrs t1, mhartid, t0
    ret

    .align 2
    .globl fn_exec_mret
fn_exec_mret:
    mret
    ecall
1:  j 1b

    .align 2
    .globl fn_exec_sret
fn_exec_sret:
    sret
    ecall
1:  j 1b

/* Landing pad if buggy CPU illegally executes mret/sret in U/S mode */
    .align 2
    .globl fn_d05_leak_landing
fn_d05_leak_landing:
    la   t0, g_d05_leaked
    li   t1, 1
    sd   t1, 0(t0)
    ecall
1:  j 1b

/* Landing pad for legal SRET from S->U */
    .align 2
    .globl fn_d05_legal_u_landing
fn_d05_legal_u_landing:
    ecall
1:  j 1b

/* Minimal ecall return-to-M stub */
    .align 2
    .globl fn_just_ecall
fn_just_ecall:
    ecall
1:  j 1b

/* M-mode sret test: executes sret to fn_just_ecall */
    .align 2
    .globl fn_mmode_sret
fn_mmode_sret:
    sret
1:  j 1b

/* SFENCE.VMA payload */
    .align 2
    .globl fn_sfence_vma
fn_sfence_vma:
    sfence.vma
    ecall
1:  j 1b

/* M-mode illegal instruction (32-bit encoding 0xffffffff) */
    .align 2
    .globl fn_mmode_illegal
fn_mmode_illegal:
    .word 0xffffffff
    ret

/* M-mode ecall */
    .align 2
    .globl fn_mmode_ecall
fn_mmode_ecall:
    ecall
    ret

/* S-mode wait for delegated interrupt (bounded spin, then ecall) */
    .align 2
    .globl fn_smode_wait_irq
fn_smode_wait_irq:
    li   t0, (1 << 1)
    csrs sstatus, t0       /* enable SIE */
    li   t1, 128
1:
    addi t1, t1, -1
    bnez t1, 1b
    csrc sstatus, t0
    ecall
2:  j 2b

/* D08: 2-byte aligned jump target (RVC=1 -> IALIGN=16, must NOT trap) */
    .align 2
    .globl fn_rvc_2b_jump
fn_rvc_2b_jump:
    .option push
    .option rvc
    .balign 4
    la   t0, rvc_target_2b
    jalr zero, t0, 0
    .balign 4
    c.nop                  /* offset +0 (2 bytes) */
rvc_target_2b:             /* offset +2 (2B-aligned, NOT 4B-aligned!) */
    li   a0, 0x2b
    ret
    .option pop

/* D06: set MPP=a2, MPRV=1, execute single ld from a1, clear MPRV, return.
 * Called via run_in_mmode_catch so g_saved_ctx/g_in_subtest are already saved with MPRV=0! */
    .section .text
    .align 2
    .globl fn_d06_mprv_load
fn_d06_mprv_load:
    csrr t0, mstatus
    li   t1, (3 << 11) | (1 << 17)
    not  t1, t1
    and  t0, t0, t1
    slli t2, a2, 11
    or   t0, t0, t2
    li   t2, (1 << 17)
    or   t0, t0, t2
    csrw mstatus, t0
    ld   t1, 0(a1)
    li   t2, (1 << 17)
    csrc mstatus, t2
    ret

/* D20: Mandatory Machine Info CSRs (0xf11 mvendorid, 0xf12 marchid, 0xf13 mimpid, 0xf15 mconfigptr) */
    .align 2
    .globl fn_write_mvendorid
fn_write_mvendorid:
    li   t0, 1
    csrw 0xf11, t0
    ret

    .align 2
    .globl fn_write_marchid
fn_write_marchid:
    li   t0, 1
    csrw 0xf12, t0
    ret

    .align 2
    .globl fn_write_mimpid
fn_write_mimpid:
    li   t0, 1
    csrw 0xf13, t0
    ret

    .align 2
    .globl fn_write_mconfigptr
fn_write_mconfigptr:
    li   t0, 1
    csrw 0xf15, t0
    ret

    .align 2
    .globl fn_read_mvendorid_lower
fn_read_mvendorid_lower:
    csrr t0, 0xf11
    ecall
1:  j 1b

    .align 2
    .globl fn_read_mconfigptr_lower
fn_read_mconfigptr_lower:
    csrr t0, 0xf15
    ecall
1:  j 1b

/* D21: WFI in lower privilege modes (U-mode / S-mode TW=1 must trap illegal_inst) */
    .align 2
    .globl fn_exec_wfi
fn_exec_wfi:
    wfi
    ecall
1:  j 1b

    .option pop
