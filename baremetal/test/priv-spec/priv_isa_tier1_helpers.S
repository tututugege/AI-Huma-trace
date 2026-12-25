    .section .text
    .option push
    .option norelax

/*
 * void run_in_mmode_catch_arg(void (*fn)(uint64_t), uint64_t arg)
 *   Runs fn(arg) in M-mode; if fn traps (directly to M or S->M), returns cleanly.
 */
    .align 2
    .globl run_in_mmode_catch_arg
run_in_mmode_catch_arg:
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

    mv   t3, a0
    mv   a0, a1
    jalr ra, t3, 0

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

/*
 * void run_in_mode_arg(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(uint64_t), uint64_t arg)
 */
    .align 2
    .globl run_in_mode_arg
run_in_mode_arg:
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

    csrw mepc, a2

    csrr t0, mstatus
    li   t1, (3 << 11) | (1 << 3) | (1 << 7) | (1 << 17) | (1 << 20) | (1 << 22)
    not  t1, t1
    and  t0, t0, t1
    slli t2, a0, 11
    or   t0, t0, t2
    or   t0, t0, a1
    csrw mstatus, t0

    mv   a0, a3
    mret

/* ---- Macro for a single 32-bit raw-word test stub (returns/ecalls if not trapped) ---- */
.macro RAW32_STUB name, wordval
    .option push
    .option norvc
    .balign 4
    .globl \name
\name:
    .word \wordval
    ret
    .option pop
.endm

.macro RAW32_STUB_MODE name, wordval
    .option push
    .option norvc
    .balign 4
    .globl \name
\name:
    .word \wordval
    ecall
1:  j 1b
    .option pop
.endm

/* ---- T01: Reserved 32-bit instruction encodings ---- */
RAW32_STUB stub_jalr_f3_1,       0x00051067  /* jalr x0, 0(a0) with f3=1 */
RAW32_STUB stub_jalr_f3_7,       0x00057067  /* jalr x0, 0(a0) with f3=7 */
RAW32_STUB stub_br_f3_2,         0x00002063  /* branch f3=2 */
RAW32_STUB stub_br_f3_3,         0x00003063  /* branch f3=3 */
RAW32_STUB stub_ld_f3_7,         0x00057283  /* load f3=7 from 0(a0) */
RAW32_STUB stub_st_f3_4,         0x00054023  /* store f3=4 to 0(a0) */
RAW32_STUB stub_st_f3_5,         0x00055023  /* store f3=5 to 0(a0) */
RAW32_STUB stub_st_f3_6,         0x00056023  /* store f3=6 to 0(a0) */
RAW32_STUB stub_st_f3_7,         0x00057023  /* store f3=7 to 0(a0) */
RAW32_STUB stub_fence_f3_2,      0x0000200f  /* misc-mem f3=2 */
RAW32_STUB stub_fence_f3_3,      0x0000300f  /* misc-mem f3=3 */
RAW32_STUB stub_fence_f3_7,      0x0000700f  /* misc-mem f3=7 */
RAW32_STUB stub_sys_f3_4,        0x00004073  /* SYSTEM f3=4 (was CLS_SYS_NOP) */
RAW32_STUB stub_sys_f3_0_unk1,   0x00300073  /* SYSTEM f3=0 imm=3 */
RAW32_STUB stub_sys_f3_0_unk2,   0x10400073  /* SYSTEM f3=0 f7=0x08 rs2=4 */
RAW32_STUB stub_sys_sfence_rd1,  0x120000f3  /* sfence.vma with rd=x1 != 0 */
RAW32_STUB stub_orcb_bit25_1,    0x2a755293  /* orc.b with bit25=1 (f7=0x15, rs2=7, f3=5) */
RAW32_STUB stub_slli_resv_f7,    0x04051293  /* OP-IMM f3=1 f7=0x02 */
RAW32_STUB stub_srli_resv_f7,    0x44055293  /* OP-IMM f3=5 f7=0x22 */
RAW32_STUB stub_zbb_resv_rs2,    0x60351293  /* OP-IMM f7=0x30 rs2=3 f3=1 */
RAW32_STUB stub_rev8_resv_rs2,   0x69955293  /* OP-IMM f7=0x34 rs2=0x19 f3=5 */
RAW32_STUB stub_opimm32_f3_2,    0x0005229b  /* OP-IMM-32 f3=2 */
RAW32_STUB stub_opimm32_f3_4,    0x0005429b  /* OP-IMM-32 f3=4 */
RAW32_STUB stub_slliw_bit25_1,   0x0205129b  /* OP-IMM-32 slliw with bit25=1 */
RAW32_STUB stub_op_resv_f7,      0x04a502b3  /* OP f7=0x02 f3=0 */
RAW32_STUB stub_op_f7_20_f3_1,   0x40a512b3  /* OP f7=0x20 f3=1 */
RAW32_STUB stub_op_czero_f3_0,   0x0ea502b3  /* OP f7=0x07 f3=0 (invalid czero) */
RAW32_STUB stub_op_pack_f3_0,    0x08a502b3  /* OP f7=0x04 f3=0 */
RAW32_STUB stub_op32_f3_2,       0x00a522bb  /* OP-32 f3=2 */
RAW32_STUB stub_op32_f3_6,       0x00a562bb  /* OP-32 f3=6 */
RAW32_STUB stub_op32_pack_f3_1,  0x08a512bb  /* OP-32 f7=0x04 f3=1 (reserved; f3=0 is add.uw) */
RAW32_STUB stub_amo_f3_0,        0x000502af  /* AMO f3=0 on (a0) */
RAW32_STUB stub_amo_f3_1,        0x000512af  /* AMO f3=1 on (a0) */
RAW32_STUB stub_amo_f3_4,        0x000542af  /* AMO f3=4 on (a0) */
RAW32_STUB stub_amo_f5_5,        0x280522af  /* AMO invalid funct5=5 on (a0) */
RAW32_STUB stub_amo_f5_31,       0xf80522af  /* AMO invalid funct5=31 on (a0) */
RAW32_STUB stub_lr_w_rs2_1,      0x101522af  /* lr.w t0, (a0) with rs2=1 (illegal!) */
RAW32_STUB stub_lr_d_rs2_1,      0x101532af  /* lr.d t0, (a0) with rs2=1 (illegal!) */

/* S-mode Sv39 versions of AMO illegal encodings (targeting unmapped VA in a0 -> must trap cause=2 before PF!) */
RAW32_STUB_MODE stub_mode_lr_w_rs2_1,  0x101522af
RAW32_STUB_MODE stub_mode_lr_d_rs2_1,  0x101532af
RAW32_STUB_MODE stub_mode_amo_f5_5,    0x280522af

/* Valid Zbb/Zbkb checks: orc.b and packw (rs2 != 0) */
    .option push
    .option norvc
    .balign 4
    .globl fn_valid_orcb
fn_valid_orcb:
    .word 0x28755513  /* orc.b a0, a0 (f7=0x14, rs2=7, rs1=a0, f3=5, rd=a0) */
    ret

    .balign 4
    .globl fn_valid_packw
fn_valid_packw:
    .word 0x08b5453b  /* packw a0, a0, a1 (f7=0x04, rs2=a1(11), rs1=a0(10), f3=4, rd=a0(10)) */
    ret
    .option pop

/* ---- T02: mstatus.FS == 0 FP load/store priority (32-bit + 16-bit RVC) ---- */
/* Each stub exposes an exact *_insn label pointing directly to the trapping FP load/store encoding */
    .option push
    .option norvc
    .balign 4
    .globl stub_fs0_flw, stub_fs0_flw_insn
stub_fs0_flw:
stub_fs0_flw_insn:
    flw  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_fs0_fld, stub_fs0_fld_insn
stub_fs0_fld:
stub_fs0_fld_insn:
    fld  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_fs0_fsw, stub_fs0_fsw_insn
stub_fs0_fsw:
stub_fs0_fsw_insn:
    fsw  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_fs0_fsd, stub_fs0_fsd_insn
stub_fs0_fsd:
stub_fs0_fsd_insn:
    fsd  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_mode_fs0_fld, stub_mode_fs0_fld_insn
stub_mode_fs0_fld:
stub_mode_fs0_fld_insn:
    fld  fa0, 0(a0)
    ecall
1:  j 1b

    .balign 4
    .globl stub_mode_fs0_fsd, stub_mode_fs0_fsd_insn
stub_mode_fs0_fsd:
stub_mode_fs0_fsd_insn:
    fsd  fa0, 0(a0)
    ecall
1:  j 1b
    .option pop

    /* 16-bit RVC FP load/store with non-zero offsets & high FP reg for c.fldsp/c.fsdsp */
    .option push
    .option rvc
    .balign 4
    .globl stub_fs0_cfld, stub_fs0_cfld_insn
stub_fs0_cfld:
stub_fs0_cfld_insn:
    c.fld fa0, 72(a0)
    ret

    .balign 4
    .globl stub_fs0_cfsd, stub_fs0_cfsd_insn
stub_fs0_cfsd:
stub_fs0_cfsd_insn:
    c.fsd fa0, 72(a0)
    ret

    .balign 4
    .globl stub_fs0_cfldsp, stub_fs0_cfldsp_insn
stub_fs0_cfldsp:
    mv   t2, sp
    mv   sp, a0
stub_fs0_cfldsp_insn:
    c.fldsp fs4, 72(sp)
    mv   sp, t2
    ret

    .balign 4
    .globl stub_fs0_cfsdsp, stub_fs0_cfsdsp_insn
stub_fs0_cfsdsp:
    mv   t2, sp
    mv   sp, a0
stub_fs0_cfsdsp_insn:
    c.fsdsp fs4, 72(sp)
    mv   sp, t2
    ret

    .balign 4
    .globl stub_mode_fs0_cfld, stub_mode_fs0_cfld_insn
stub_mode_fs0_cfld:
stub_mode_fs0_cfld_insn:
    c.fld fa0, 72(a0)
    ecall
1:  j 1b

    .balign 4
    .globl stub_mode_fs0_cfsdsp, stub_mode_fs0_cfsdsp_insn
stub_mode_fs0_cfsdsp:
    mv   t2, sp
    mv   sp, a0
stub_mode_fs0_cfsdsp_insn:
    c.fsdsp fs4, 72(sp)
    mv   sp, t2
    ecall
1:  j 1b
    .option pop

/* ---- T03: Illegal 16-bit RVC encodings (at both 4B-aligned and +2B-aligned PCs) ---- */
.macro RAW16_STUB name, halfval, pad_nop
    .option push
    .option rvc
    .balign 4
    .globl \name
\name:
.if \pad_nop
    c.nop
.endif
    .half \halfval
    ret
    .option pop
.endm

.macro RAW16_STUB_MODE name, halfval, pad_nop
    .option push
    .option rvc
    .balign 4
    .globl \name
\name:
.if \pad_nop
    c.nop
.endif
    .half \halfval
    ecall
1:  j 1b
    .option pop
.endm

RAW16_STUB stub_rvc_0000_a4,     0x0000, 0   /* all-zero illegal, 4B aligned */
RAW16_STUB stub_rvc_0000_a2,     0x0000, 1   /* all-zero illegal, +2B aligned */
RAW16_STUB stub_rvc_6101_a4,     0x6101, 0   /* c.addi16sp nzimm==0 illegal */
RAW16_STUB stub_rvc_6201_a2,     0x6201, 1   /* c.lui x4, 0 reserved (even rd != Zcmop), +2B aligned */
RAW16_STUB stub_rvc_8002_a4,     0x8002, 0   /* c.jr x0 illegal */
RAW16_STUB stub_rvc_8c40_a2,     0x8c40, 1   /* Q0 f3=4 c.sh h[6]=1 reserved illegal (Zcb-safe), +2B aligned */
RAW16_STUB_MODE stub_mode_rvc_8002, 0x8002, 1 /* S-mode delegated stval check */
RAW16_STUB_MODE stub_mode_rvc_8c40, 0x8c40, 0 /* S-mode delegated stval check */

/* ---- T04: Misaligned load/store/AMO stubs (a0 = VA) ---- */
    .option push
    .option norvc
    .balign 4
    .globl stub_ma_lh
stub_ma_lh:
    lh   t0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_lhu
stub_ma_lhu:
    lhu  t0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_lw
stub_ma_lw:
    lw   t0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_lwu
stub_ma_lwu:
    lwu  t0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_ld
stub_ma_ld:
    ld   t0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_flw
stub_ma_flw:
    flw  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_fld
stub_ma_fld:
    fld  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_lr_w
stub_ma_lr_w:
    lr.w t0, (a0)
    ret

    .balign 4
    .globl stub_ma_lr_d
stub_ma_lr_d:
    lr.d t0, (a0)
    ret

    .balign 4
    .globl stub_ma_sh
stub_ma_sh:
    li   t1, 0x5a5a
    sh   t1, 0(a0)
    ret

    .balign 4
    .globl stub_ma_sw
stub_ma_sw:
    li   t1, 0x12345678
    sw   t1, 0(a0)
    ret

    .balign 4
    .globl stub_ma_sd
stub_ma_sd:
    li   t1, -1
    sd   t1, 0(a0)
    ret

    .balign 4
    .globl stub_ma_fsw
stub_ma_fsw:
    fsw  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_fsd
stub_ma_fsd:
    fsd  fa0, 0(a0)
    ret

    .balign 4
    .globl stub_ma_sc_w
stub_ma_sc_w:
    li   t1, 0x11223344
    sc.w t0, t1, (a0)
    ret

    .balign 4
    .globl stub_ma_sc_d
stub_ma_sc_d:
    li   t1, 0x11223344
    sc.d t0, t1, (a0)
    ret

    .balign 4
    .globl stub_ma_amoadd_w
stub_ma_amoadd_w:
    li   t1, 1
    amoadd.w t0, t1, (a0)
    ret

    .balign 4
    .globl stub_ma_amoadd_d
stub_ma_amoadd_d:
    li   t1, 1
    amoadd.d t0, t1, (a0)
    ret

/* Mode stubs (for S/U mode misaligned delegation & Sv39 unmapped priority) */
    .balign 4
    .globl stub_mode_ma_lw
stub_mode_ma_lw:
    lw   t0, 0(a0)
    ecall
1:  j 1b

    .balign 4
    .globl stub_mode_ma_sw
stub_mode_ma_sw:
    li   t1, 0xdead
    sw   t1, 0(a0)
    ecall
1:  j 1b

    .balign 4
    .globl stub_mode_ma_amoadd_w
stub_mode_ma_amoadd_w:
    li   t1, 1
    amoadd.w t0, t1, (a0)
    ecall
1:  j 1b

    .option pop
    .option pop
