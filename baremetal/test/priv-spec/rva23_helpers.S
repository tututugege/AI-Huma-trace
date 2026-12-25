    .section .bss
    .align 3
    .globl g_sstc_s_irq_cnt
g_sstc_s_irq_cnt:
    .dword 0
    .globl g_sstc_last_scause
g_sstc_last_scause:
    .dword 0

    .section .text
    .option push
    .option norelax

/*
 * Direct S-mode Sstc timer interrupt handler:
 * - Verifies scause == (1<<63)|5 (STIP), disarms stimecmp = -1 directly in S-mode,
 *   increments g_sstc_s_irq_cnt, and returns to S-mode via sret (NEVER touches M-mode!).
 * - Any unexpected trap disables SIE and bounces to M-mode via ecall.
 */
    .align 4
    .globl rva23_s_timer_handler
rva23_s_timer_handler:
    addi sp, sp, -32
    sd   t0, 0(sp)
    sd   t1, 8(sp)
    sd   t2, 16(sp)

    csrr t0, scause
    la   t1, g_sstc_last_scause
    sd   t0, 0(t1)

    li   t1, 1
    slli t1, t1, 63
    ori  t1, t1, 5
    bne  t0, t1, 1f

    /* Disarm stimecmp directly from S-mode (CSR 0x14D) */
    li   t0, -1
    csrw 0x14d, t0

    /* Increment S-mode IRQ counter */
    la   t1, g_sstc_s_irq_cnt
    ld   t2, 0(t1)
    addi t2, t2, 1
    sd   t2, 0(t1)

    ld   t0, 0(sp)
    ld   t1, 8(sp)
    ld   t2, 16(sp)
    addi sp, sp, 32
    sret

1:
    ld   t0, 0(sp)
    ld   t1, 8(sp)
    ld   t2, 16(sp)
    addi sp, sp, 32
    li   t0, (1 << 1)
    csrc sstatus, t0
    ecall
2:  j    2b

/* S-mode direct Sstc timer test payload:
 * 1) Arm stimecmp = 0 -> immediate STIP handled in S-mode handler -> sret back
 * 2) Read time (CSR 0xC01), arm stimecmp = time + 4 -> spin until 2nd STIP fires -> sret back
 * 3) Exit to M-mode via ecall (g_mtrap_cnt must be 1, cause == 9!)
 */
    .align 2
    .globl fn_smode_sstc_direct_irq
fn_smode_sstc_direct_irq:
    /* Enable sstatus.SIE = 1 */
    li   t0, (1 << 1)
    csrs sstatus, t0

    /* Fire #1: stimecmp = 0 (mtime >= 0 immediately triggers STIP) */
    csrw 0x14d, zero
    li   t1, 2000
1:
    la   t2, g_sstc_s_irq_cnt
    ld   t2, 0(t2)
    bnez t2, 2f
    addi t1, t1, -1
    bnez t1, 1b
    j    4f

2:
    /* Fire #2: stimecmp = time + 4 (delayed hardware compare match) */
    csrr t0, 0xc01
    addi t0, t0, 4
    csrw 0x14d, t0
    li   t1, 50000
3:
    la   t2, g_sstc_s_irq_cnt
    ld   t2, 0(t2)
    li   t0, 2
    bgeu t2, t0, 4f
    addi t1, t1, -1
    bnez t1, 3b

4:
    li   t0, (1 << 1)
    csrc sstatus, t0
    ecall
5:  j    5b

/* S-mode undelegated Sstc timer spin (M-mode must catch mcause = (1<<63)|5) */
    .align 2
    .globl fn_smode_spin_for_mirq
fn_smode_spin_for_mirq:
    li   t1, 500
1:
    addi t1, t1, -1
    bnez t1, 1b
    ecall
2:  j    2b

/* ---- CSR privilege & RO trap payloads ---- */
    .align 2
    .globl fn_read_menvcfg
fn_read_menvcfg:
    csrr t0, 0x30a
    ecall
1:  j    1b

    .align 2
    .globl fn_read_senvcfg
fn_read_senvcfg:
    csrr t0, 0x10a
    ecall
1:  j    1b

    .align 2
    .globl fn_write_senvcfg_one
fn_write_senvcfg_one:
    li   t0, 1
    csrw 0x10a, t0
    ecall
1:  j    1b

    .align 2
    .globl fn_read_stimecmp
fn_read_stimecmp:
    csrr t0, 0x14d
    ecall
1:  j    1b

    .align 2
    .globl fn_write_stimecmp
fn_write_stimecmp:
    li   t0, -1
    csrw 0x14d, t0
    ecall
1:  j    1b

    .align 2
    .globl fn_read_mcounteren
fn_read_mcounteren:
    csrr t0, 0x306
    ecall
1:  j    1b

    .align 2
    .globl fn_read_scounteren
fn_read_scounteren:
    csrr t0, 0x106
    ecall
1:  j    1b

    .align 2
    .globl fn_read_mcountinhibit
fn_read_mcountinhibit:
    csrr t0, 0x320
    ecall
1:  j    1b

    .align 2
    .globl fn_read_mcycle
fn_read_mcycle:
    csrr t0, 0xb00
    ecall
1:  j    1b

    .align 2
    .globl fn_read_minstret
fn_read_minstret:
    csrr t0, 0xb02
    ecall
1:  j    1b

    .align 2
    .globl fn_read_cycle
fn_read_cycle:
    csrr t0, 0xc00
    ecall
1:  j    1b

    .align 2
    .globl fn_read_time
fn_read_time:
    csrr t0, 0xc01
    ecall
1:  j    1b

    .align 2
    .globl fn_read_instret
fn_read_instret:
    csrr t0, 0xc02
    ecall
1:  j    1b

    .align 2
    .globl fn_write_cycle_ro
fn_write_cycle_ro:
    li   t0, 1
    csrw 0xc00, t0
    ret

    .align 2
    .globl fn_write_time_ro
fn_write_time_ro:
    li   t0, 1
    csrw 0xc01, t0
    ret

    .align 2
    .globl fn_write_instret_ro
fn_write_instret_ro:
    li   t0, 1
    csrw 0xc02, t0
    ret

    .align 2
    .globl fn_write_cycle_ro_lower
fn_write_cycle_ro_lower:
    li   t0, 1
    csrw 0xc00, t0
    ecall
1:  j    1b

/* ---- Exact multi-wide minstret measurement (16 independent addi's -> tests wide commit!) ---- */
    .align 2
    .globl fn_measure_minstret_16
fn_measure_minstret_16:
    .option push
    .option norvc
    csrr a0, 0xb02         /* start = minstret (this csrr retires -> +1) */
    addi t0, zero, 1       /* +1 (2) */
    addi t1, zero, 2       /* +1 (3) */
    addi t2, zero, 3       /* +1 (4) */
    addi t3, zero, 4       /* +1 (5) */
    addi t4, zero, 5       /* +1 (6) */
    addi t5, zero, 6       /* +1 (7) */
    addi t6, zero, 7       /* +1 (8) */
    addi a2, zero, 8       /* +1 (9) */
    addi a3, zero, 9       /* +1 (10) */
    addi a4, zero, 10      /* +1 (11) */
    addi a5, zero, 11      /* +1 (12) */
    addi a6, zero, 12      /* +1 (13) */
    addi a7, zero, 13      /* +1 (14) */
    addi t0, t0, 1         /* +1 (15) */
    addi t1, t1, 1         /* +1 (16) */
    addi t2, t2, 1         /* +1 (17) */
    csrr a1, 0xb02         /* end = minstret (reads start + 17) */
    sub  a0, a1, a0
    ret
    .option pop

/* Exact mcountinhibit.IR transition test:
 * 1) csrw minstret, 100
 * 2) csrw mcountinhibit, 4   (IR was 0 before this insn -> increments minstret to 101!)
 * 3) 4x addi (IR == 1 -> minstret stays 101!)
 * 4) csrr a0, minstret       (returns 101, IR == 1 -> stays 101!)
 * 5) csrw mcountinhibit, 0   (IR was 1 before this insn -> stays 101!)
 * 6) addi t0, zero, 1        (IR == 0 -> increments minstret to 102!)
 * 7) csrr a1, minstret       (returns 102!)
 * Returns (a0 << 32) | (a1 & 0xffffffff) -> expected (101 << 32) | 102!
 */
    .align 2
    .globl fn_test_minstret_inhibit
fn_test_minstret_inhibit:
    .option push
    .option norvc
    li   t0, 100
    li   t5, 4
    csrw 0xb02, t0         /* minstret = 100 (write suppresses +1) */
    csrw 0x320, t5         /* mcountinhibit = IR (old IR=0 -> minstret becomes 101) */
    addi t1, zero, 1
    addi t2, zero, 2
    addi t3, zero, 3
    addi t4, zero, 4
    csrr a0, 0xb02         /* expected 101 */
    csrw 0x320, zero       /* mcountinhibit = 0 (old IR=1 -> minstret stays 101) */
    addi t1, t1, 1         /* IR=0 -> minstret becomes 102 */
    csrr a1, 0xb02         /* expected 102 */
    slli a0, a0, 32
    or   a0, a0, a1
    ret
    .option pop

/* ---- Zcb functional test helpers (a0 = base / arg0, a1 = arg1) ---- */
    .align 2
    .globl fn_zcb_lbu_0
fn_zcb_lbu_0:
    .half 0x810c           /* c.lbu a1, 0(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lbu_1
fn_zcb_lbu_1:
    .half 0x814c           /* c.lbu a1, 1(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lbu_2
fn_zcb_lbu_2:
    .half 0x812c           /* c.lbu a1, 2(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lbu_3
fn_zcb_lbu_3:
    .half 0x816c           /* c.lbu a1, 3(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lhu_0
fn_zcb_lhu_0:
    .half 0x850c           /* c.lhu a1, 0(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lhu_2
fn_zcb_lhu_2:
    .half 0x852c           /* c.lhu a1, 2(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lh_0
fn_zcb_lh_0:
    .half 0x854c           /* c.lh a1, 0(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_lh_2
fn_zcb_lh_2:
    .half 0x856c           /* c.lh a1, 2(a0) */
    mv   a0, a1
    ret

    .align 2
    .globl fn_zcb_sb_0
fn_zcb_sb_0:
    .half 0x890c           /* c.sb a1, 0(a0) */
    ret

    .align 2
    .globl fn_zcb_sb_1
fn_zcb_sb_1:
    .half 0x894c           /* c.sb a1, 1(a0) */
    ret

    .align 2
    .globl fn_zcb_sb_2
fn_zcb_sb_2:
    .half 0x892c           /* c.sb a1, 2(a0) */
    ret

    .align 2
    .globl fn_zcb_sb_3
fn_zcb_sb_3:
    .half 0x896c           /* c.sb a1, 3(a0) */
    ret

    .align 2
    .globl fn_zcb_sh_0
fn_zcb_sh_0:
    .half 0x8d0c           /* c.sh a1, 0(a0) */
    ret

    .align 2
    .globl fn_zcb_sh_2
fn_zcb_sh_2:
    .half 0x8d2c           /* c.sh a1, 2(a0) */
    ret

    .align 2
    .globl fn_zcb_zext_b
fn_zcb_zext_b:
    .half 0x9d61           /* c.zext.b a0 */
    ret

    .align 2
    .globl fn_zcb_sext_b
fn_zcb_sext_b:
    .half 0x9d65           /* c.sext.b a0 */
    ret

    .align 2
    .globl fn_zcb_zext_h
fn_zcb_zext_h:
    .half 0x9d69           /* c.zext.h a0 */
    ret

    .align 2
    .globl fn_zcb_sext_h
fn_zcb_sext_h:
    .half 0x9d6d           /* c.sext.h a0 */
    ret

    .align 2
    .globl fn_zcb_zext_w
fn_zcb_zext_w:
    .half 0x9d71           /* c.zext.w a0 */
    ret

    .align 2
    .globl fn_zcb_not
fn_zcb_not:
    .half 0x9d75           /* c.not a0 */
    ret

    .align 2
    .globl fn_zcb_mul
fn_zcb_mul:
    .half 0x9d4d           /* c.mul a0, a1 */
    ret

/* ---- Zcb reserved illegal encodings ---- */
    .align 2
    .globl fn_zcb_ill_sh_bit6
fn_zcb_ill_sh_bit6:
    .half 0x8d4c           /* c.sh with h[6]=1 (reserved) */
    ret

    .align 2
    .globl fn_zcb_ill_q0_b12
fn_zcb_ill_q0_b12:
    .half 0x910c           /* Q0 funct3=4, h[12]=1 (reserved) */
    ret

    .align 2
    .globl fn_zcb_ill_unary6
fn_zcb_ill_unary6:
    .half 0x9d79           /* Q1 unary sub=6 (reserved) */
    ret

    .align 2
    .globl fn_zcb_ill_unary7
fn_zcb_ill_unary7:
    .half 0x9d7d           /* Q1 unary sub=7 (reserved) */
    ret

/* ---- Zimop functional & non-MOP illegal helpers ---- */
    .align 2
    .globl fn_zimop_exec
fn_zimop_exec:
    /* Preload a0..a5 with sentinels, execute mop.r.{0,15,31}, mop.r.0 x0, mop.rr.{0,7}.
     * Return bitwise OR of all written rd values (must be 0) plus check rs1/rs2 untouched! */
    li   a1, 0x12345678
    li   a2, 0x87654321
    li   a0, -1
    .word 0x81c5c573       /* mop.r.0  a0, a1  -> a0 = 0 */
    mv   t0, a0

    li   a0, -1
    .word 0x8df5c573       /* mop.r.15 a0, a1  -> a0 = 0 */
    or   t0, t0, a0

    li   a0, -1
    .word 0xcdf5c573       /* mop.r.31 a0, a1  -> a0 = 0 */
    or   t0, t0, a0

    .word 0x81c5c073       /* mop.r.0  x0, a1  -> NOP */

    li   a0, -1
    .word 0x82c5c573       /* mop.rr.0 a0, a1, a2 -> a0 = 0 */
    or   t0, t0, a0

    li   a0, -1
    .word 0xcec5c573       /* mop.rr.7 a0, a1, a2 -> a0 = 0 */
    or   t0, t0, a0

    /* Verify a1 and a2 untouched */
    li   t1, 0x12345678
    xor  t1, t1, a1
    or   t0, t0, t1
    li   t2, 0x87654321
    xor  t2, t2, a2
    or   a0, t0, t2
    ret

    .align 2
    .globl fn_zimop_ill_0
fn_zimop_ill_0:
    .word 0x00004573       /* SYSTEM funct3=4, bit31=0 -> illegal */
    ret

    .align 2
    .globl fn_zimop_ill_1
fn_zimop_ill_1:
    .word 0x80004573       /* SYSTEM funct3=4, non-MOP -> illegal */
    ret

    .align 2
    .globl fn_zimop_ill_2
fn_zimop_ill_2:
    .word 0x91c04573       /* SYSTEM funct3=4, [29:28]!=00 -> illegal */
    ret

/* ---- Zcmop functional & reserved illegal helpers ---- */
    .align 2
    .globl fn_zcmop_exec
fn_zcmop_exec:
    /* Preserve a0/a1 across all 8 c.mop.{1,3,5,7,9,11,13,15} */
    li   a0, 0x5a5a1234
    li   a1, 0xa5a55678
    .half 0x6081           /* c.mop.1  */
    .half 0x6181           /* c.mop.3  */
    .half 0x6281           /* c.mop.5  */
    .half 0x6381           /* c.mop.7  */
    .half 0x6481           /* c.mop.9  */
    .half 0x6581           /* c.mop.11 */
    .half 0x6681           /* c.mop.13 */
    .half 0x6781           /* c.mop.15 */
    xor  a0, a0, a1        /* expected 0xffff444c */
    ret

    .align 2
    .globl fn_zcmop_ill_6001
fn_zcmop_ill_6001:
    .half 0x6001           /* c.lui x0, 0 (reserved) */
    ret

    .align 2
    .globl fn_zcmop_ill_6101
fn_zcmop_ill_6101:
    .half 0x6101           /* c.addi16sp 0 (reserved) */
    ret

    .align 2
    .globl fn_zcmop_ill_6201
fn_zcmop_ill_6201:
    .half 0x6201           /* c.lui x4, 0 (reserved even rd!=0, nzimm=0) */
    ret

/* ---- Zawrs payloads ---- */
    .align 2
    .globl fn_exec_wrs_nto
fn_exec_wrs_nto:
    .word 0x00d00073       /* wrs.nto */
    ecall
1:  j    1b

    .align 2
    .globl fn_exec_wrs_sto
fn_exec_wrs_sto:
    .word 0x01d00073       /* wrs.sto */
    ecall
1:  j    1b

/* ---- Svinval payloads ---- */
    .align 2
    .globl fn_exec_sinval_vma
fn_exec_sinval_vma:
    .word 0x16000073       /* sinval.vma zero, zero */
    ecall
1:  j    1b

    .align 2
    .globl fn_exec_sfence_w_inval
fn_exec_sfence_w_inval:
    .word 0x18000073       /* sfence.w.inval */
    ecall
1:  j    1b

    .align 2
    .globl fn_exec_sfence_inval_ir
fn_exec_sfence_inval_ir:
    .word 0x18100073       /* sfence.inval.ir */
    ecall
1:  j    1b

/* M-mode MPRV=1 S-mode load helper returning loaded value in a0 (a0=va) */
    .align 2
    .globl fn_svinval_mprv_load
fn_svinval_mprv_load:
    csrr t0, mstatus
    li   t1, (3 << 11) | (1 << 17)
    not  t1, t1
    and  t0, t0, t1
    li   t2, (1 << 11) | (1 << 17)  /* MPP=S(1), MPRV=1 */
    or   t0, t0, t2
    csrw mstatus, t0
    ld   a0, 0(a0)
    li   t2, (1 << 17)
    csrc mstatus, t2
    ret

    .align 2
    .globl fn_svinval_flush_seq
fn_svinval_flush_seq:
    .word 0x18000073       /* sfence.w.inval */
    .word 0x16050073       /* sinval.vma a0, zero */
    .word 0x18100073       /* sfence.inval.ir */
    ret

    .option pop
