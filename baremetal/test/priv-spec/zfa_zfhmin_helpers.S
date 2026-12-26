    .section .text
    .option push
    .option norvc
    .option norelax

/* Helper macro: read raw 64-bit FPR into a0, and fflags into *a1 (if needed) */

/* uint64_t exec_fli_s(uint64_t idx_ignored, uint64_t *fflags_out) -- generated per index via jump table */
    .globl run_fli_s_all
run_fli_s_all:
    /* a0 = uint64_t out[32], a1 = uint64_t *fflags_or */
    fsflags zero
    li   t0, 0
    .set _i, 0
    .rept 32
      .word (0x78 << 25) | (1 << 20) | (_i << 15) | (0 << 12) | (1 << 7) | 0x53
      fmv.x.d t1, f1
      sd   t1, (_i * 8)(a0)
      .set _i, _i + 1
    .endr
    frflags t0
    sd   t0, 0(a1)
    ret

    .globl run_fli_d_all
run_fli_d_all:
    /* a0 = uint64_t out[32], a1 = uint64_t *fflags_or */
    fsflags zero
    .set _i, 0
    .rept 32
      .word (0x79 << 25) | (1 << 20) | (_i << 15) | (0 << 12) | (1 << 7) | 0x53
      fmv.x.d t1, f1
      sd   t1, (_i * 8)(a0)
      .set _i, _i + 1
    .endr
    frflags t0
    sd   t0, 0(a1)
    ret

/* Test fli.s/d with non-zero rs1 (x12=a2) to ensure no false integer reg hazard & FS Clean->Dirty */
    .globl exec_fli_s_idx12_mstatus
exec_fli_s_idx12_mstatus:
    /* a0 = out_fpr*, a1 = out_mstatus* */
    li   a2, 0xdeadbeef
    .word (0x78 << 25) | (1 << 20) | (12 << 15) | (0 << 12) | (1 << 7) | 0x53  /* fli.s f1, 0.5 */
    fmv.x.d t0, f1
    sd   t0, 0(a0)
    csrr t1, mstatus
    sd   t1, 0(a1)
    ret

/* Binary FP->FP helper macro: fn(uint64_t a_bits, uint64_t b_bits, uint64_t *fflags) -> uint64_t res_bits */
    .macro FP_BIN_OP name, word_enc
    .globl \name
\name:
    fmv.d.x f1, a0
    fmv.d.x f2, a1
    fsflags zero
    .word \word_enc
    frflags t0
    sd   t0, 0(a2)
    fmv.x.d a0, f3
    ret
    .endm

/* Binary FP->X helper macro: fn(uint64_t a_bits, uint64_t b_bits, uint64_t *fflags) -> uint64_t rd */
    .macro FP_CMP_OP name, word_enc
    .globl \name
\name:
    fmv.d.x f1, a0
    fmv.d.x f2, a1
    fsflags zero
    .word \word_enc
    frflags t0
    sd   t0, 0(a2)
    ret
    .endm

/* fminm/fmaxm: f3 = op(f1, f2): rs1=1, rs2=2, rd=3 */
    FP_BIN_OP op_fminm_s, ((0x14 << 25) | (2 << 20) | (1 << 15) | (2 << 12) | (3 << 7) | 0x53)
    FP_BIN_OP op_fmaxm_s, ((0x14 << 25) | (2 << 20) | (1 << 15) | (3 << 12) | (3 << 7) | 0x53)
    FP_BIN_OP op_fminm_d, ((0x15 << 25) | (2 << 20) | (1 << 15) | (2 << 12) | (3 << 7) | 0x53)
    FP_BIN_OP op_fmaxm_d, ((0x15 << 25) | (2 << 20) | (1 << 15) | (3 << 12) | (3 << 7) | 0x53)

/* fleq/fltq: a0(x10) = cmp(f1, f2): rs1=1, rs2=2, rd=10 */
    FP_CMP_OP op_fleq_s,  ((0x50 << 25) | (2 << 20) | (1 << 15) | (4 << 12) | (10 << 7) | 0x53)
    FP_CMP_OP op_fltq_s,  ((0x50 << 25) | (2 << 20) | (1 << 15) | (5 << 12) | (10 << 7) | 0x53)
    FP_CMP_OP op_fleq_d,  ((0x51 << 25) | (2 << 20) | (1 << 15) | (4 << 12) | (10 << 7) | 0x53)
    FP_CMP_OP op_fltq_d,  ((0x51 << 25) | (2 << 20) | (1 << 15) | (5 << 12) | (10 << 7) | 0x53)

/* fcvtmod.w.d a0(x10), f1, rtz: f7=0x61, rs2=8, rs1=1, f3=1, rd=10 */
    .globl op_fcvtmod_w_d
op_fcvtmod_w_d:
    /* a0 = f64_bits, a1 = *fflags */
    fmv.d.x f1, a0
    fsflags zero
    .word (0x61 << 25) | (8 << 20) | (1 << 15) | (1 << 12) | (10 << 7) | 0x53
    frflags t0
    sd   t0, 0(a1)
    ret

/* Unary FP->FP op with dynamic rm (caller sets frm or passes rm in a1 0..4, or 7 for DYN):
 * uint64_t op_unary_rm(uint64_t a_bits, uint64_t rm_mode, uint64_t *fflags)
 * Uses static rm for 0..4 and DYN (7) for 7. */
    .macro FP_UNARY_RM name, f7, rs2_enc
    .globl \name
\name:
    fmv.d.x f1, a0
    fsflags zero
    li   t0, 0; beq a1, t0, 10f
    li   t0, 1; beq a1, t0, 11f
    li   t0, 2; beq a1, t0, 12f
    li   t0, 3; beq a1, t0, 13f
    li   t0, 4; beq a1, t0, 14f
    /* else rm = 7 (DYN) */
    .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (7 << 12) | (2 << 7) | 0x53
    j 19f
10: .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53
    j 19f
11: .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (1 << 12) | (2 << 7) | 0x53
    j 19f
12: .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (2 << 12) | (2 << 7) | 0x53
    j 19f
13: .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (3 << 12) | (2 << 7) | 0x53
    j 19f
14: .word (\f7 << 25) | (\rs2_enc << 20) | (1 << 15) | (4 << 12) | (2 << 7) | 0x53
19:
    frflags t0
    sd   t0, 0(a2)
    fmv.x.d a0, f2
    ret
    .endm

    FP_UNARY_RM op_fround_s,   0x20, 4
    FP_UNARY_RM op_froundnx_s, 0x20, 5
    FP_UNARY_RM op_fround_d,   0x21, 4
    FP_UNARY_RM op_froundnx_d, 0x21, 5
    FP_UNARY_RM op_fcvt_s_h,   0x20, 2
    FP_UNARY_RM op_fcvt_d_h,   0x21, 2
    FP_UNARY_RM op_fcvt_h_s,   0x22, 0
    FP_UNARY_RM op_fcvt_h_d,   0x22, 1

/* Zfhmin moves & memory ops */
    .globl op_fmv_x_h
op_fmv_x_h:
    /* a0 = raw 64-bit FPR bits -> returns sign-extended x10 */
    fmv.d.x f1, a0
    .word (0x72 << 25) | (0 << 20) | (1 << 15) | (0 << 12) | (10 << 7) | 0x53  /* fmv.x.h a0, f1 */
    ret

    .globl op_fmv_h_x
op_fmv_h_x:
    /* a0 = 64-bit int -> returns raw 64-bit NaN-boxed FPR bits */
    .word (0x7a << 25) | (0 << 20) | (10 << 15) | (0 << 12) | (1 << 7) | 0x53  /* fmv.h.x f1, a0 */
    fmv.x.d a0, f1
    ret

    .globl op_flh_raw
op_flh_raw:
    /* a0 = addr -> returns raw 64-bit NaN-boxed FPR bits */
    .word (0 << 20) | (10 << 15) | (1 << 12) | (1 << 7) | 0x07  /* flh f1, 0(a0) */
    fmv.x.d a0, f1
    ret

    .globl op_fsh_raw
op_fsh_raw:
    /* a0 = addr, a1 = raw 64-bit FPR bits */
    fmv.d.x f1, a1
    .word (0 << 25) | (1 << 20) | (10 << 15) | (1 << 12) | (0 << 7) | 0x27  /* fsh f1, 0(a0) */
    ret

/* Back-to-back STLF: fsh then flh to same addr, plus sw->flh & fsh->lhu */
    .globl op_stlf_fsh_flh
op_stlf_fsh_flh:
    /* a0 = addr, a1 = raw64 fpr to store -> returns raw64 loaded by flh */
    fmv.d.x f1, a1
    .word (0 << 25) | (1 << 20) | (10 << 15) | (1 << 12) | (0 << 7) | 0x27  /* fsh f1, 0(a0) */
    .word (0 << 20) | (10 << 15) | (1 << 12) | (2 << 7) | 0x07              /* flh f2, 0(a0) */
    fmv.x.d a0, f2
    ret

    .globl op_stlf_sw_flh
op_stlf_sw_flh:
    /* a0 = aligned4 addr, a1 = word32 -> returns {flh(addr+2), flh(addr+0)} via a2[0..1] */
    sw   a1, 0(a0)
    .word (0 << 20) | (10 << 15) | (1 << 12) | (1 << 7) | 0x07              /* flh f1, 0(a0) */
    .word (2 << 20) | (10 << 15) | (1 << 12) | (2 << 7) | 0x07              /* flh f2, 2(a0) */
    fmv.x.d t0, f1
    fmv.x.d t1, f2
    sd   t0, 0(a2)
    sd   t1, 8(a2)
    ret

    .globl op_stlf_fsh_lhu
op_stlf_fsh_lhu:
    /* a0 = addr, a1 = raw64 fpr -> fsh then lhu same addr */
    fmv.d.x f1, a1
    .word (0 << 25) | (1 << 20) | (10 << 15) | (1 << 12) | (0 << 7) | 0x27  /* fsh f1, 0(a0) */
    lhu  a0, 0(a0)
    ret

/* mstatus.FS Clean preservation checks (caller sets FS=Clean before calling) */
    .globl op_fsh_check_fs
op_fsh_check_fs:
    /* a0 = addr; returns mstatus after fsh f0, 0(a0) */
    .word (0 << 25) | (0 << 20) | (10 << 15) | (1 << 12) | (0 << 7) | 0x27
    csrr a0, mstatus
    ret

    .globl op_fmv_x_h_check_fs
op_fmv_x_h_check_fs:
    .word (0x72 << 25) | (0 << 20) | (0 << 15) | (0 << 12) | (5 << 7) | 0x53  /* fmv.x.h t0, f0 */
    csrr a0, mstatus
    ret

    .globl op_flh_check_fs
op_flh_check_fs:
    .word (0 << 20) | (10 << 15) | (1 << 12) | (1 << 7) | 0x07
    csrr a0, mstatus
    ret

    .globl op_fmv_h_x_check_fs
op_fmv_h_x_check_fs:
    .word (0x7a << 25) | (0 << 20) | (10 << 15) | (0 << 12) | (1 << 7) | 0x53
    csrr a0, mstatus
    ret

    .globl op_fleq_s_check_fs
op_fleq_s_check_fs:
    /* f1, f2 preloaded by caller; sets FS=Clean then executes fleq.s t0, f1, f2 and returns mstatus */
    li   t1, 0x6000; csrc mstatus, t1
    li   t1, 0x4000; csrs mstatus, t1
    .word (0x50 << 25) | (2 << 20) | (1 << 15) | (4 << 12) | (5 << 7) | 0x53
    csrr a0, mstatus
    ret

    .globl op_load_f1_f2
op_load_f1_f2:
    fmv.d.x f1, a0
    fmv.d.x f2, a1
    ret

/* Trap test payloads (called via run_in_mmode_catch) */
    .macro TRAP_WORD name, enc
    .align 2
    .globl \name
\name:
    .word \enc
    ret
    .endm

    /* Valid instructions tested under FS == 0 (must trap cause=2) */
    TRAP_WORD trap_fli_s,      ((0x78 << 25) | (1 << 20) | (12 << 15) | (0 << 12) | (1 << 7) | 0x53)
    TRAP_WORD trap_fli_d,      ((0x79 << 25) | (1 << 20) | (16 << 15) | (0 << 12) | (1 << 7) | 0x53)
    TRAP_WORD trap_fminm_s,    ((0x14 << 25) | (2 << 20) | (1 << 15) | (2 << 12) | (3 << 7) | 0x53)
    TRAP_WORD trap_fmaxm_d,    ((0x15 << 25) | (2 << 20) | (1 << 15) | (3 << 12) | (3 << 7) | 0x53)
    TRAP_WORD trap_fround_s,   ((0x20 << 25) | (4 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD trap_froundnx_d, ((0x21 << 25) | (5 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD trap_fcvtmod_wd, ((0x61 << 25) | (8 << 20) | (1 << 15) | (1 << 12) | (10 << 7) | 0x53)
    TRAP_WORD trap_fleq_s,     ((0x50 << 25) | (2 << 20) | (1 << 15) | (4 << 12) | (10 << 7) | 0x53)
    TRAP_WORD trap_fltq_d,     ((0x51 << 25) | (2 << 20) | (1 << 15) | (5 << 12) | (10 << 7) | 0x53)
    TRAP_WORD trap_fmv_x_h,    ((0x72 << 25) | (0 << 20) | (1 << 15) | (0 << 12) | (10 << 7) | 0x53)
    TRAP_WORD trap_fmv_h_x,    ((0x7a << 25) | (0 << 20) | (10 << 15) | (0 << 12) | (1 << 7) | 0x53)
    TRAP_WORD trap_fcvt_s_h,   ((0x20 << 25) | (2 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD trap_fcvt_h_s,   ((0x22 << 25) | (0 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD trap_fcvt_d_h,   ((0x21 << 25) | (2 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD trap_fcvt_h_d,   ((0x22 << 25) | (1 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)

    /* flh / fsh using global g_mem_addr (tests both FS==0 priority over misalign and actual misalign traps) */
    .section .bss
    .align 3
    .globl g_mem_addr
g_mem_addr:
    .dword 0

    .section .text
    .align 2
    .globl trap_flh_addr
trap_flh_addr:
    la   t0, g_mem_addr
    ld   t0, 0(t0)
    .word (0 << 20) | (5 << 15) | (1 << 12) | (1 << 7) | 0x07  /* flh f1, 0(t0) */
    ret

    .align 2
    .globl trap_fsh_addr
trap_fsh_addr:
    la   t0, g_mem_addr
    ld   t0, 0(t0)
    .word (0 << 25) | (1 << 20) | (5 << 15) | (1 << 12) | (0 << 7) | 0x27  /* fsh f1, 0(t0) */
    ret

    /* Statically/dynamically illegal encodings under Zfa+Zfhmin (tested with FS=Dirty) */
    TRAP_WORD ill_fli_h,          ((0x7a << 25) | (1 << 20) | (0 << 15) | (0 << 12) | (1 << 7) | 0x53)
    TRAP_WORD ill_fli_s_f3,       ((0x78 << 25) | (1 << 20) | (12 << 15) | (1 << 12) | (1 << 7) | 0x53)
    TRAP_WORD ill_fli_d_f3,       ((0x79 << 25) | (1 << 20) | (12 << 15) | (7 << 12) | (1 << 7) | 0x53)
    TRAP_WORD ill_fminm_h,        ((0x16 << 25) | (2 << 20) | (1 << 15) | (2 << 12) | (3 << 7) | 0x53)
    TRAP_WORD ill_fround_h,       ((0x22 << 25) | (4 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD ill_fleq_h,         ((0x52 << 25) | (2 << 20) | (1 << 15) | (4 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fclass_h,       ((0x72 << 25) | (0 << 20) | (1 << 15) | (1 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fcvt_h_h,       ((0x22 << 25) | (2 << 20) | (1 << 15) | (0 << 12) | (2 << 7) | 0x53)
    TRAP_WORD ill_fcvt_w_h,       ((0x62 << 25) | (0 << 20) | (1 << 15) | (0 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fcvt_h_w,       ((0x6a << 25) | (0 << 20) | (10 << 15) | (0 << 12) | (1 << 7) | 0x53)
    TRAP_WORD ill_fadd_h,         ((0x02 << 25) | (2 << 20) | (1 << 15) | (0 << 12) | (3 << 7) | 0x53)
    TRAP_WORD ill_fcvtmod_rne,    ((0x61 << 25) | (8 << 20) | (1 << 15) | (0 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fcvtmod_dyn,    ((0x61 << 25) | (8 << 20) | (1 << 15) | (7 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fcvtmod_w_s,    ((0x60 << 25) | (8 << 20) | (1 << 15) | (1 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fcvt_s_h_rm5,   ((0x20 << 25) | (2 << 20) | (1 << 15) | (5 << 12) | (2 << 7) | 0x53)
    TRAP_WORD ill_fcvt_h_d_rm6,   ((0x22 << 25) | (1 << 20) | (1 << 15) | (6 << 12) | (2 << 7) | 0x53)
    TRAP_WORD ill_fround_s_dyn5,  ((0x20 << 25) | (4 << 20) | (1 << 15) | (7 << 12) | (2 << 7) | 0x53)
    TRAP_WORD ill_fleq_s_f3_3,    ((0x50 << 25) | (2 << 20) | (1 << 15) | (3 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fmvh_x_d_rv32,  ((0x71 << 25) | (1 << 20) | (1 << 15) | (0 << 12) | (10 << 7) | 0x53)
    TRAP_WORD ill_fmvp_d_x_rv32,  ((0x59 << 25) | (2 << 20) | (1 << 15) | (0 << 12) | (3 << 7) | 0x53)

    .option pop
