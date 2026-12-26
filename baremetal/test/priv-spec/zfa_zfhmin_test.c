/* Comprehensive baremetal test for RVA23 Zfa + Zfhmin scalar FP extensions.
 * Verified 3-way: Native Spike (rv64gc_..._zfa_zfhmin) <-> FM <-> TM <-> RTL.
 */
#include "priv_common.h"

extern void m_trap_handler(void);
extern void run_in_mmode_catch(void (*fn)(void));
extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval;
extern volatile uint64_t g_mem_addr;

extern void run_fli_s_all(uint64_t out[32], uint64_t *fflags_out);
extern void run_fli_d_all(uint64_t out[32], uint64_t *fflags_out);
extern void exec_fli_s_idx12_mstatus(uint64_t *out_fpr, uint64_t *out_mstatus);

extern uint64_t op_fminm_s(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fmaxm_s(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fminm_d(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fmaxm_d(uint64_t a, uint64_t b, uint64_t *fflags);

extern uint64_t op_fleq_s(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fltq_s(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fleq_d(uint64_t a, uint64_t b, uint64_t *fflags);
extern uint64_t op_fltq_d(uint64_t a, uint64_t b, uint64_t *fflags);

extern uint64_t op_fcvtmod_w_d(uint64_t a, uint64_t *fflags);

extern uint64_t op_fround_s(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_froundnx_s(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_fround_d(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_froundnx_d(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_fcvt_s_h(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_fcvt_d_h(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_fcvt_h_s(uint64_t a, uint64_t rm, uint64_t *fflags);
extern uint64_t op_fcvt_h_d(uint64_t a, uint64_t rm, uint64_t *fflags);

extern uint64_t op_fmv_x_h(uint64_t fpr_raw);
extern uint64_t op_fmv_h_x(uint64_t xval);
extern uint64_t op_flh_raw(const void *addr);
extern void     op_fsh_raw(void *addr, uint64_t fpr_raw);
extern uint64_t op_stlf_fsh_flh(void *addr, uint64_t fpr_raw);
extern void     op_stlf_sw_flh(void *addr, uint32_t w, uint64_t out[2]);
extern uint64_t op_stlf_fsh_lhu(void *addr, uint64_t fpr_raw);

extern uint64_t op_fsh_check_fs(void *addr);
extern uint64_t op_fmv_x_h_check_fs(void);
extern uint64_t op_flh_check_fs(const void *addr);
extern uint64_t op_fmv_h_x_check_fs(uint64_t xval);
extern void     op_load_f1_f2(uint64_t a, uint64_t b);
extern uint64_t op_fleq_s_check_fs(void);

extern void trap_fli_s(void);
extern void trap_fli_d(void);
extern void trap_fminm_s(void);
extern void trap_fmaxm_d(void);
extern void trap_fround_s(void);
extern void trap_froundnx_d(void);
extern void trap_fcvtmod_wd(void);
extern void trap_fleq_s(void);
extern void trap_fltq_d(void);
extern void trap_fmv_x_h(void);
extern void trap_fmv_h_x(void);
extern void trap_fcvt_s_h(void);
extern void trap_fcvt_h_s(void);
extern void trap_fcvt_d_h(void);
extern void trap_fcvt_h_d(void);
extern void trap_flh_addr(void);
extern void trap_fsh_addr(void);

extern void ill_fli_h(void);
extern void ill_fli_s_f3(void);
extern void ill_fli_d_f3(void);
extern void ill_fminm_h(void);
extern void ill_fround_h(void);
extern void ill_fleq_h(void);
extern void ill_fclass_h(void);
extern void ill_fcvt_h_h(void);
extern void ill_fcvt_w_h(void);
extern void ill_fcvt_h_w(void);
extern void ill_fadd_h(void);
extern void ill_fcvtmod_rne(void);
extern void ill_fcvtmod_dyn(void);
extern void ill_fcvtmod_w_s(void);
extern void ill_fcvt_s_h_rm5(void);
extern void ill_fcvt_h_d_rm6(void);
extern void ill_fround_s_dyn5(void);
extern void ill_fleq_s_f3_3(void);
extern void ill_fmvh_x_d_rv32(void);
extern void ill_fmvp_d_x_rv32(void);

#define FLG_NX 0x01ULL
#define FLG_UF 0x02ULL
#define FLG_OF 0x04ULL
#define FLG_DZ 0x08ULL
#define FLG_NV 0x10ULL

#define BOX32(v) (0xffffffff00000000ULL | (uint32_t)(v))
#define BOX16(v) (0xffffffffffff0000ULL | (uint16_t)(v))

static inline void set_fs(uint64_t fs_val) {
    CSRC(mstatus, MSTATUS_FS_MASK);
    CSRS(mstatus, (fs_val & 3ULL) << MSTATUS_FS_SHIFT);
}
static inline uint64_t get_fs(uint64_t ms) {
    return (ms >> MSTATUS_FS_SHIFT) & 3ULL;
}
static inline void set_frm(uint64_t rm) {
    asm volatile("fsrm %0" :: "r"(rm));
}

static int check_eq(const char *tag, uint64_t got, uint64_t exp) {
    if (got != exp) {
        puts_uart("  MISMATCH ");
        puts_uart(tag);
        puts_uart(" got="); put_hex64(got);
        puts_uart(" exp="); put_hex64(exp);
        puts_uart("\n");
        return 1;
    }
    return 0;
}

static void test_t1_fli(void) {
    static const uint32_t exp_s[32] = {
        0xbf800000u, 0x00800000u, 0x37800000u, 0x38000000u, 0x3b800000u, 0x3c000000u, 0x3d800000u, 0x3e000000u,
        0x3e800000u, 0x3ea00000u, 0x3ec00000u, 0x3ee00000u, 0x3f000000u, 0x3f200000u, 0x3f400000u, 0x3f600000u,
        0x3f800000u, 0x3fa00000u, 0x3fc00000u, 0x3fe00000u, 0x40000000u, 0x40200000u, 0x40400000u, 0x40800000u,
        0x41000000u, 0x41800000u, 0x43000000u, 0x43800000u, 0x47000000u, 0x47800000u, 0x7f800000u, 0x7fc00000u
    };
    static const uint64_t exp_d[32] = {
        0xbff0000000000000ULL, 0x0010000000000000ULL, 0x3ef0000000000000ULL, 0x3f00000000000000ULL,
        0x3f70000000000000ULL, 0x3f80000000000000ULL, 0x3fb0000000000000ULL, 0x3fc0000000000000ULL,
        0x3fd0000000000000ULL, 0x3fd4000000000000ULL, 0x3fd8000000000000ULL, 0x3fdc000000000000ULL,
        0x3fe0000000000000ULL, 0x3fe4000000000000ULL, 0x3fe8000000000000ULL, 0x3fec000000000000ULL,
        0x3ff0000000000000ULL, 0x3ff4000000000000ULL, 0x3ff8000000000000ULL, 0x3ffc000000000000ULL,
        0x4000000000000000ULL, 0x4004000000000000ULL, 0x4008000000000000ULL, 0x4010000000000000ULL,
        0x4020000000000000ULL, 0x4030000000000000ULL, 0x4060000000000000ULL, 0x4070000000000000ULL,
        0x40e0000000000000ULL, 0x40f0000000000000ULL, 0x7ff0000000000000ULL, 0x7ff8000000000000ULL
    };
    uint64_t out[32], flg = 99;
    int err = 0;

    run_fli_s_all(out, &flg);
    err += check_eq("fli.s fflags", flg, 0);
    for (int i = 0; i < 32; i++) err += check_eq("fli.s", out[i], BOX32(exp_s[i]));

    run_fli_d_all(out, &flg);
    err += check_eq("fli.d fflags", flg, 0);
    for (int i = 0; i < 32; i++) err += check_eq("fli.d", out[i], exp_d[i]);

    set_fs(2); /* Clean */
    uint64_t fpr = 0, ms = 0;
    exec_fli_s_idx12_mstatus(&fpr, &ms);
    err += check_eq("fli.s idx12", fpr, BOX32(0x3f000000u));
    err += check_eq("fli.s dirty FS", get_fs(ms), 3);

    if (err == 0) report_pass("T1_FLI", "fli.s(32) + fli.d(32) + FS dirty");
    else report_fail("T1_FLI", "mismatch");
}

static void test_t2_fminm_fmaxm(void) {
    int err = 0;
    uint64_t flg = 0;
    const uint64_t s_p0 = BOX32(0x00000000u), s_n0 = BOX32(0x80000000u);
    const uint64_t s_1  = BOX32(0x3f800000u), s_n2 = BOX32(0xc0000000u);
    const uint64_t s_qn = BOX32(0x7fc00123u), s_sn = BOX32(0x7f800001u);
    const uint64_t s_cn = BOX32(0x7fc00000u), s_unbox = 0x123456783f800000ULL;

    err += check_eq("fminm.s normal", op_fminm_s(s_1, s_n2, &flg), s_n2); err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.s normal", op_fmaxm_s(s_1, s_n2, &flg), s_1);  err += check_eq("flg", flg, 0);
    err += check_eq("fminm.s +-0",    op_fminm_s(s_p0, s_n0, &flg), s_n0); err += check_eq("flg", flg, 0);
    err += check_eq("fminm.s -+0",    op_fminm_s(s_n0, s_p0, &flg), s_n0); err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.s +-0",    op_fmaxm_s(s_p0, s_n0, &flg), s_p0); err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.s -+0",    op_fmaxm_s(s_n0, s_p0, &flg), s_p0); err += check_eq("flg", flg, 0);
    /* NaN propagation (differs from fmin/fmax!) */
    err += check_eq("fminm.s qn,1",   op_fminm_s(s_qn, s_1, &flg), s_cn); err += check_eq("flg", flg, 0);
    err += check_eq("fminm.s 1,qn",   op_fminm_s(s_1, s_qn, &flg), s_cn); err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.s qn,1",   op_fmaxm_s(s_qn, s_1, &flg), s_cn); err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.s 1,qn",   op_fmaxm_s(s_1, s_qn, &flg), s_cn); err += check_eq("flg", flg, 0);
    err += check_eq("fminm.s sn,1",   op_fminm_s(s_sn, s_1, &flg), s_cn); err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fmaxm.s qn,sn",  op_fmaxm_s(s_qn, s_sn, &flg), s_cn); err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fminm.s unbox",  op_fminm_s(s_unbox, s_1, &flg), s_cn); err += check_eq("flg", flg, 0);

    const uint64_t d_p0 = 0x0000000000000000ULL, d_n0 = 0x8000000000000000ULL;
    const uint64_t d_1  = 0x3ff0000000000000ULL, d_inf = 0x7ff0000000000000ULL;
    const uint64_t d_qn = 0xfff8000000000123ULL, d_sn = 0x7ff0000000000001ULL;
    const uint64_t d_cn = 0x7ff8000000000000ULL;

    err += check_eq("fminm.d 1,inf",  op_fminm_d(d_1, d_inf, &flg), d_1);   err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.d 1,inf",  op_fmaxm_d(d_1, d_inf, &flg), d_inf); err += check_eq("flg", flg, 0);
    err += check_eq("fminm.d +-0",    op_fminm_d(d_p0, d_n0, &flg), d_n0);  err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.d -+0",    op_fmaxm_d(d_n0, d_p0, &flg), d_p0);  err += check_eq("flg", flg, 0);
    err += check_eq("fminm.d qn,1",   op_fminm_d(d_qn, d_1, &flg), d_cn);   err += check_eq("flg", flg, 0);
    err += check_eq("fmaxm.d 1,qn",   op_fmaxm_d(d_1, d_qn, &flg), d_cn);   err += check_eq("flg", flg, 0);
    err += check_eq("fminm.d 1,sn",   op_fminm_d(d_1, d_sn, &flg), d_cn);   err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fmaxm.d sn,qn",  op_fmaxm_d(d_sn, d_qn, &flg), d_cn);  err += check_eq("flg", flg, FLG_NV);

    if (err == 0) report_pass("T2_MINM_MAXM", "fminm/fmaxm.{s,d} NaN-prop + sNaN + +-0 + unbox");
    else report_fail("T2_MINM_MAXM", "mismatch");
}

static void test_t3_fround(void) {
    int err = 0;
    uint64_t flg = 0;
    /* Single-precision cases: {input, RNE, RTZ, RDN, RUP, RMM, is_inexact_for_nx} */
    struct { uint32_t in, r[5]; uint64_t flg_r, flg_nx; } sc[] = {
        { 0x00000000u, {0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u}, 0, 0 },
        { 0x80000000u, {0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u}, 0, 0 },
        { 0x00000001u, {0x00000000u, 0x00000000u, 0x00000000u, 0x3f800000u, 0x00000000u}, 0, FLG_NX }, /* +min sub */
        { 0x80000001u, {0x80000000u, 0x80000000u, 0xbf800000u, 0x80000000u, 0x80000000u}, 0, FLG_NX }, /* -min sub */
        { 0x3e800000u, {0x00000000u, 0x00000000u, 0x00000000u, 0x3f800000u, 0x00000000u}, 0, FLG_NX }, /* +0.25 */
        { 0xbe800000u, {0x80000000u, 0x80000000u, 0xbf800000u, 0x80000000u, 0x80000000u}, 0, FLG_NX }, /* -0.25 */
        { 0x3f000000u, {0x00000000u, 0x00000000u, 0x00000000u, 0x3f800000u, 0x3f800000u}, 0, FLG_NX }, /* +0.5 */
        { 0xbf000000u, {0x80000000u, 0x80000000u, 0xbf800000u, 0x80000000u, 0xbf800000u}, 0, FLG_NX }, /* -0.5 */
        { 0x3fc00000u, {0x40000000u, 0x3f800000u, 0x3f800000u, 0x40000000u, 0x40000000u}, 0, FLG_NX }, /* +1.5 */
        { 0xbfc00000u, {0xc0000000u, 0xbf800000u, 0xc0000000u, 0xbf800000u, 0xc0000000u}, 0, FLG_NX }, /* -1.5 */
        { 0x40200000u, {0x40000000u, 0x40000000u, 0x40000000u, 0x40400000u, 0x40400000u}, 0, FLG_NX }, /* +2.5 */
        { 0x4affffffu, {0x4b000000u, 0x4afffffeu, 0x4afffffeu, 0x4b000000u, 0x4b000000u}, 0, FLG_NX }, /* 2^23-0.5 -> carry out to exp+1! */
        { 0x4b000000u, {0x4b000000u, 0x4b000000u, 0x4b000000u, 0x4b000000u, 0x4b000000u}, 0, 0 },      /* 2^23 exact */
        { 0x7f800000u, {0x7f800000u, 0x7f800000u, 0x7f800000u, 0x7f800000u, 0x7f800000u}, 0, 0 },      /* +inf */
        { 0xff800000u, {0xff800000u, 0xff800000u, 0xff800000u, 0xff800000u, 0xff800000u}, 0, 0 },      /* -inf */
        { 0x7fc00123u, {0x7fc00000u, 0x7fc00000u, 0x7fc00000u, 0x7fc00000u, 0x7fc00000u}, 0, 0 },      /* qNaN */
        { 0x7f800001u, {0x7fc00000u, 0x7fc00000u, 0x7fc00000u, 0x7fc00000u, 0x7fc00000u}, FLG_NV, FLG_NV }, /* sNaN */
    };
    for (unsigned i = 0; i < sizeof(sc) / sizeof(sc[0]); i++) {
        for (uint64_t rm = 0; rm < 5; rm++) {
            err += check_eq("fround.s",   op_fround_s(BOX32(sc[i].in), rm, &flg), BOX32(sc[i].r[rm]));
            err += check_eq("fround.s f", flg, sc[i].flg_r);
            err += check_eq("froundnx.s", op_froundnx_s(BOX32(sc[i].in), rm, &flg), BOX32(sc[i].r[rm]));
            err += check_eq("froundnx.s f", flg, sc[i].flg_nx);
        }
    }
    /* Dynamic rm via frm + unboxed f32 */
    set_frm(3); /* RUP */
    err += check_eq("fround.s dyn", op_fround_s(BOX32(0x3e800000u), 7, &flg), BOX32(0x3f800000u));
    err += check_eq("fround.s dyn f", flg, 0);
    err += check_eq("froundnx.s unbox", op_froundnx_s(0x000011113f800000ULL, 0, &flg), BOX32(0x7fc00000u));
    err += check_eq("froundnx.s unbox f", flg, 0);

    /* Double-precision cases */
    struct { uint64_t in, r[5]; uint64_t flg_r, flg_nx; } dc[] = {
        { 0x8000000000000001ULL, {0x8000000000000000ULL, 0x8000000000000000ULL, 0xbff0000000000000ULL, 0x8000000000000000ULL, 0x8000000000000000ULL}, 0, FLG_NX },
        { 0x3fe0000000000000ULL, {0x0000000000000000ULL, 0x0000000000000000ULL, 0x0000000000000000ULL, 0x3ff0000000000000ULL, 0x3ff0000000000000ULL}, 0, FLG_NX }, /* +0.5 */
        { 0xbff8000000000000ULL, {0xc000000000000000ULL, 0xbff0000000000000ULL, 0xc000000000000000ULL, 0xbff0000000000000ULL, 0xc000000000000000ULL}, 0, FLG_NX }, /* -1.5 */
        { 0x432fffffffffffffULL, {0x4330000000000000ULL, 0x432ffffffffffffeULL, 0x432ffffffffffffeULL, 0x4330000000000000ULL, 0x4330000000000000ULL}, 0, FLG_NX }, /* 2^52-0.5 -> carry out */
        { 0x4330000000000000ULL, {0x4330000000000000ULL, 0x4330000000000000ULL, 0x4330000000000000ULL, 0x4330000000000000ULL, 0x4330000000000000ULL}, 0, 0 },
        { 0x7ff0000000000001ULL, {0x7ff8000000000000ULL, 0x7ff8000000000000ULL, 0x7ff8000000000000ULL, 0x7ff8000000000000ULL, 0x7ff8000000000000ULL}, FLG_NV, FLG_NV },
    };
    for (unsigned i = 0; i < sizeof(dc) / sizeof(dc[0]); i++) {
        for (uint64_t rm = 0; rm < 5; rm++) {
            err += check_eq("fround.d",   op_fround_d(dc[i].in, rm, &flg), dc[i].r[rm]);
            err += check_eq("fround.d f", flg, dc[i].flg_r);
            err += check_eq("froundnx.d", op_froundnx_d(dc[i].in, rm, &flg), dc[i].r[rm]);
            err += check_eq("froundnx.d f", flg, dc[i].flg_nx);
        }
    }
    set_frm(0);

    if (err == 0) report_pass("T3_FROUND", "fround/froundnx.{s,d} all 5 RMs + DYN + carry-out + sNaN");
    else report_fail("T3_FROUND", "mismatch");
}

static void test_t4_fcvtmod(void) {
    struct { uint64_t in, res, flg; } tc[] = {
        { 0x0000000000000000ULL, 0x0000000000000000ULL, 0 },
        { 0x8000000000000000ULL, 0x0000000000000000ULL, 0 },
        { 0x0000000000000001ULL, 0x0000000000000000ULL, FLG_NX },
        { 0x8000000000000001ULL, 0x0000000000000000ULL, FLG_NX },
        { 0x3fe0000000000000ULL, 0x0000000000000000ULL, FLG_NX },
        { 0xbfe0000000000000ULL, 0x0000000000000000ULL, FLG_NX },
        { 0x3ff0000000000000ULL, 0x0000000000000001ULL, 0 },
        { 0xbff0000000000000ULL, 0xffffffffffffffffULL, 0 },
        { 0x3ff8000000000000ULL, 0x0000000000000001ULL, FLG_NX },
        { 0xbff8000000000000ULL, 0xffffffffffffffffULL, FLG_NX },
        { 0x41dfffffffc00000ULL, 0x000000007fffffffULL, 0 },      /* 2^31 - 1 */
        { 0x41dfffffffe00000ULL, 0x000000007fffffffULL, FLG_NX }, /* 2^31 - 0.5 */
        { 0x41e0000000000000ULL, 0xffffffff80000000ULL, FLG_NV }, /* 2^31 */
        { 0x41e0000000100000ULL, 0xffffffff80000000ULL, FLG_NV }, /* 2^31 + 0.5: NV only */
        { 0xc1e0000000000000ULL, 0xffffffff80000000ULL, 0 },      /* -2^31 */
        { 0xc1e0000000100000ULL, 0xffffffff80000000ULL, FLG_NX }, /* -2^31 - 0.5: NX only */
        { 0xc1e0000000200000ULL, 0x000000007fffffffULL, FLG_NV }, /* -2^31 - 1 */
        { 0xc1e0000000300000ULL, 0x000000007fffffffULL, FLG_NV }, /* -2^31 - 1.5: NV only */
        { 0x41efffffffe00000ULL, 0xffffffffffffffffULL, FLG_NV }, /* 2^32 - 1 */
        { 0x41f0000000000000ULL, 0x0000000000000000ULL, FLG_NV }, /* 2^32 */
        { 0x41f0000000100000ULL, 0x0000000000000001ULL, FLG_NV }, /* 2^32 + 1 */
        { 0x4330000000000001ULL, 0x0000000000000001ULL, FLG_NV }, /* 2^52 + 1 */
        { 0xc330000000000001ULL, 0xffffffffffffffffULL, FLG_NV }, /* -(2^52 + 1) */
        { 0x4340000000000001ULL, 0x0000000000000002ULL, FLG_NV }, /* 2^53 + 2 */
        { 0x4520000000000001ULL, 0xffffffff80000000ULL, FLG_NV }, /* 2^83 + 2^31 */
        { 0xc520000000000001ULL, 0xffffffff80000000ULL, FLG_NV }, /* -(2^83 + 2^31) */
        { 0x4530000000000000ULL, 0x0000000000000000ULL, FLG_NV }, /* 2^84 */
        { 0x7fefffffffffffffULL, 0x0000000000000000ULL, FLG_NV }, /* max finite */
        { 0x7ff0000000000000ULL, 0x0000000000000000ULL, FLG_NV }, /* +inf */
        { 0xfff0000000000000ULL, 0x0000000000000000ULL, FLG_NV }, /* -inf */
        { 0x7ff8000000000000ULL, 0x0000000000000000ULL, FLG_NV }, /* qNaN */
        { 0x7ff0000000000001ULL, 0x0000000000000000ULL, FLG_NV }, /* sNaN */
    };
    int err = 0;
    uint64_t flg = 0;
    for (unsigned i = 0; i < sizeof(tc) / sizeof(tc[0]); i++) {
        err += check_eq("fcvtmod res", op_fcvtmod_w_d(tc[i].in, &flg), tc[i].res);
        err += check_eq("fcvtmod flg", flg, tc[i].flg);
    }
    if (err == 0) report_pass("T4_FCVTMOD", "fcvtmod.w.d (32 corner cases)");
    else report_fail("T4_FCVTMOD", "mismatch");
}

static void test_t5_fleq_fltq(void) {
    int err = 0;
    uint64_t flg = 0;
    const uint64_t s_p0 = BOX32(0x00000000u), s_n0 = BOX32(0x80000000u);
    const uint64_t s_1  = BOX32(0x3f800000u), s_2  = BOX32(0x40000000u);
    const uint64_t s_qn = BOX32(0x7fc00000u), s_sn = BOX32(0x7f800001u);
    const uint64_t s_un = 0x000000003f800000ULL;

    err += check_eq("fleq.s 1<=2",  op_fleq_s(s_1, s_2, &flg), 1);  err += check_eq("flg", flg, 0);
    err += check_eq("fleq.s 2<=1",  op_fleq_s(s_2, s_1, &flg), 0);  err += check_eq("flg", flg, 0);
    err += check_eq("fleq.s +-0",   op_fleq_s(s_p0, s_n0, &flg), 1); err += check_eq("flg", flg, 0);
    err += check_eq("fltq.s +-0",   op_fltq_s(s_n0, s_p0, &flg), 0); err += check_eq("flg", flg, 0);
    err += check_eq("fltq.s 1<2",   op_fltq_s(s_1, s_2, &flg), 1);  err += check_eq("flg", flg, 0);
    err += check_eq("fleq.s qn,1",  op_fleq_s(s_qn, s_1, &flg), 0); err += check_eq("flg", flg, 0);
    err += check_eq("fltq.s 1,qn",  op_fltq_s(s_1, s_qn, &flg), 0); err += check_eq("flg", flg, 0);
    err += check_eq("fleq.s sn,1",  op_fleq_s(s_sn, s_1, &flg), 0); err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fltq.s qn,sn", op_fltq_s(s_qn, s_sn, &flg), 0); err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fleq.s unbox", op_fleq_s(s_un, s_1, &flg), 0); err += check_eq("flg", flg, 0);

    /* FS=Clean preservation on qNaN (no NV!) vs sNaN (NV -> Dirty!) */
    op_load_f1_f2(s_qn, s_1);
    err += check_eq("fleq.s qn FS clean", get_fs(op_fleq_s_check_fs()), 2);
    op_load_f1_f2(s_sn, s_1);
    err += check_eq("fleq.s sn FS dirty", get_fs(op_fleq_s_check_fs()), 3);

    const uint64_t d_1  = 0x3ff0000000000000ULL, d_2  = 0x4000000000000000ULL;
    const uint64_t d_qn = 0x7ff8000000000000ULL, d_sn = 0x7ff0000000000001ULL;
    err += check_eq("fleq.d 1<=1",  op_fleq_d(d_1, d_1, &flg), 1);  err += check_eq("flg", flg, 0);
    err += check_eq("fltq.d 1<2",   op_fltq_d(d_1, d_2, &flg), 1);  err += check_eq("flg", flg, 0);
    err += check_eq("fleq.d qn,1",  op_fleq_d(d_qn, d_1, &flg), 0); err += check_eq("flg", flg, 0);
    err += check_eq("fltq.d 1,qn",  op_fltq_d(d_1, d_qn, &flg), 0); err += check_eq("flg", flg, 0);
    err += check_eq("fleq.d sn,1",  op_fleq_d(d_sn, d_1, &flg), 0); err += check_eq("flg", flg, FLG_NV);
    err += check_eq("fltq.d 1,sn",  op_fltq_d(d_1, d_sn, &flg), 0); err += check_eq("flg", flg, FLG_NV);

    if (err == 0) report_pass("T5_FLEQ_FLTQ", "fleq/fltq.{s,d} quiet qNaN + sNaN NV + FS Clean/Dirty");
    else report_fail("T5_FLEQ_FLTQ", "mismatch");
}

static volatile uint16_t g_hbuf[8] __attribute__((aligned(16)));

static void test_t6_zfhmin_mem_mv(void) {
    int err = 0;
    /* 1. flh at all halfword offsets + NaN-boxing */
    g_hbuf[0] = 0x3c00; g_hbuf[1] = 0xbc00; g_hbuf[2] = 0x7bff; g_hbuf[3] = 0x8001;
    err += check_eq("flh +0", op_flh_raw((const void *)&g_hbuf[0]), BOX16(0x3c00));
    err += check_eq("flh +2", op_flh_raw((const void *)&g_hbuf[1]), BOX16(0xbc00));
    err += check_eq("flh +4", op_flh_raw((const void *)&g_hbuf[2]), BOX16(0x7bff));
    err += check_eq("flh +6", op_flh_raw((const void *)&g_hbuf[3]), BOX16(0x8001));

    /* 2. fsh at all offsets, preserving neighbors, even from unboxed FPR */
    g_hbuf[4] = 0xaaaa; g_hbuf[5] = 0xbbbb; g_hbuf[6] = 0xcccc; g_hbuf[7] = 0xdddd;
    op_fsh_raw((void *)&g_hbuf[5], 0x123456789abc4200ULL);
    err += check_eq("fsh keep[4]", g_hbuf[4], 0xaaaa);
    err += check_eq("fsh wr[5]",   g_hbuf[5], 0x4200);
    err += check_eq("fsh keep[6]", g_hbuf[6], 0xcccc);
    op_fsh_raw((void *)&g_hbuf[7], BOX16(0xfc00));
    err += check_eq("fsh wr[7]",   g_hbuf[7], 0xfc00);

    /* 3. Back-to-back STLF: fsh->flh, sw->flh, fsh->lhu */
    err += check_eq("stlf fsh->flh", op_stlf_fsh_flh((void *)&g_hbuf[4], 0x001122334455cafeULL), BOX16(0xcafe));
    uint64_t two[2] = {0, 0};
    op_stlf_sw_flh((void *)&g_hbuf[4], 0xbeef1234u, two);
    err += check_eq("stlf sw->flh[0]", two[0], BOX16(0x1234));
    err += check_eq("stlf sw->flh[2]", two[1], BOX16(0xbeef));
    err += check_eq("stlf fsh->lhu",   op_stlf_fsh_lhu((void *)&g_hbuf[6], 0x11223344556689abULL), 0x89abULL);

    /* 4. fmv.h.x / fmv.x.h (raw unboxed sign-extension!) */
    err += check_eq("fmv.h.x", op_fmv_h_x(0xdeadbeef00003c00ULL), BOX16(0x3c00));
    err += check_eq("fmv.x.h pos", op_fmv_x_h(0x0000000000007fffULL), 0x0000000000007fffULL);
    err += check_eq("fmv.x.h neg unbox", op_fmv_x_h(0x0000123456788001ULL), 0xffffffffffff8001ULL);
    err += check_eq("fmv.x.h neg boxed", op_fmv_x_h(BOX16(0xbc00)), 0xffffffffffffbc00ULL);

    /* 5. mstatus.FS Clean preservation vs dirtying */
    set_fs(2); err += check_eq("fsh FS clean",     get_fs(op_fsh_check_fs((void *)&g_hbuf[4])), 2);
    set_fs(2); err += check_eq("fmv.x.h FS clean", get_fs(op_fmv_x_h_check_fs()), 2);
    set_fs(2); err += check_eq("flh FS dirty",     get_fs(op_flh_check_fs((const void *)&g_hbuf[0])), 3);
    set_fs(2); err += check_eq("fmv.h.x FS dirty", get_fs(op_fmv_h_x_check_fs(0x3c00)), 3);

    if (err == 0) report_pass("T6_ZFHMIN_MEM_MV", "flh/fsh + STLF + fmv.x.h/fmv.h.x + FS Clean/Dirty");
    else report_fail("T6_ZFHMIN_MEM_MV", "mismatch");
}

static void test_t7_zfhmin_fcvt(void) {
    int err = 0;
    uint64_t flg = 0;

    /* 1. Widening fcvt.s.h & fcvt.d.h */
    struct { uint64_t in; uint32_t exp_s; uint64_t exp_d; uint64_t flg; } wtc[] = {
        { BOX16(0x0000), 0x00000000u, 0x0000000000000000ULL, 0 },      /* +0 */
        { BOX16(0x8000), 0x80000000u, 0x8000000000000000ULL, 0 },      /* -0 */
        { BOX16(0x0001), 0x33800000u, 0x3e70000000000000ULL, 0 },      /* +2^-24 (min subnormal) */
        { BOX16(0x8001), 0xb3800000u, 0xbe70000000000000ULL, 0 },      /* -2^-24 */
        { BOX16(0x03ff), 0x387fc000u, 0x3f0ff80000000000ULL, 0 },      /* max subnormal */
        { BOX16(0x0400), 0x38800000u, 0x3f10000000000000ULL, 0 },      /* min normal 2^-14 */
        { BOX16(0x3c00), 0x3f800000u, 0x3ff0000000000000ULL, 0 },      /* 1.0 */
        { BOX16(0xbc00), 0xbf800000u, 0xbff0000000000000ULL, 0 },      /* -1.0 */
        { BOX16(0x7bff), 0x477fe000u, 0x40effc0000000000ULL, 0 },      /* 65504.0 */
        { BOX16(0x7c00), 0x7f800000u, 0x7ff0000000000000ULL, 0 },      /* +inf */
        { BOX16(0xfc00), 0xff800000u, 0xfff0000000000000ULL, 0 },      /* -inf */
        { BOX16(0x7e01), 0x7fc00000u, 0x7ff8000000000000ULL, 0 },      /* qNaN */
        { BOX16(0x7c01), 0x7fc00000u, 0x7ff8000000000000ULL, FLG_NV }, /* sNaN */
        { 0x0000ffff00003c00ULL, 0x7fc00000u, 0x7ff8000000000000ULL, 0 }, /* unboxed f16 -> qNaN, NO NV */
    };
    for (unsigned i = 0; i < sizeof(wtc) / sizeof(wtc[0]); i++) {
        err += check_eq("fcvt.s.h",   op_fcvt_s_h(wtc[i].in, 0, &flg), BOX32(wtc[i].exp_s));
        err += check_eq("fcvt.s.h f", flg, wtc[i].flg);
        err += check_eq("fcvt.d.h",   op_fcvt_d_h(wtc[i].in, 0, &flg), wtc[i].exp_d);
        err += check_eq("fcvt.d.h f", flg, wtc[i].flg);
    }

    /* 2. Narrowing fcvt.h.s across RMs, overflow, subnormals & tininess-after-rounding */
    struct { uint64_t in; uint64_t rm; uint16_t exp; uint64_t flg; } hsc[] = {
        { BOX32(0x00000000u), 0, 0x0000, 0 },
        { BOX32(0x80000000u), 0, 0x8000, 0 },
        { BOX32(0x3f800000u), 0, 0x3c00, 0 },
        { BOX32(0x477fe000u), 0, 0x7bff, 0 },                    /* 65504.0 exact */
        { BOX32(0x477ff000u), 0, 0x7c00, FLG_OF | FLG_NX },      /* 65520.0 -> +inf in RNE (rounded >= 2^16) */
        { BOX32(0x477ff000u), 1, 0x7bff, FLG_NX },               /* 65520.0 -> 65504 in RTZ (< 2^16: NX only!) */
        { BOX32(0x477ff000u), 2, 0x7bff, FLG_NX },               /* 65520.0 -> 65504 in RDN (< 2^16: NX only!) */
        { BOX32(0xc77ff000u), 3, 0xfbff, FLG_NX },               /* -65520.0 -> -65504 in RUP (NX only!) */
        { BOX32(0x47800000u), 1, 0x7bff, FLG_OF | FLG_NX },      /* 65536.0 -> max_fin in RTZ (OF|NX!) */
        { BOX32(0x47800000u), 2, 0x7bff, FLG_OF | FLG_NX },      /* 65536.0 -> max_fin in RDN (OF|NX!) */
        { BOX32(0xc7800000u), 3, 0xfbff, FLG_OF | FLG_NX },      /* -65536.0 -> -max_fin in RUP (OF|NX!) */
        { BOX32(0x477fefffu), 0, 0x7bff, FLG_NX },               /* < 65520 -> 65504 in RNE */
        { BOX32(0x477fefffu), 3, 0x7c00, FLG_OF | FLG_NX },      /* < 65520 -> +inf in RUP */
        /* Tininess after rounding boundaries around 2^-14 (0x38800000) */
        { BOX32(0x38800000u), 0, 0x0400, 0 },                    /* 2^-14 exact */
        { BOX32(0x387ff000u), 0, 0x0400, FLG_NX },               /* 2^-14 - 2^-26: NOT tiny after rounding in RNE! */
        { BOX32(0x387ff000u), 1, 0x03ff, FLG_UF | FLG_NX },      /* tiny in RTZ */
        { BOX32(0x387fefffu), 0, 0x0400, FLG_UF | FLG_NX },      /* FAMOUS: rounds to 0x0400 in RNE, STILL UF=1! */
        { BOX32(0x387fefffu), 3, 0x0400, FLG_NX },               /* in RUP: NOT tiny after rounding (UF=0)! */
        { BOX32(0x33800000u), 0, 0x0001, 0 },                    /* 2^-24 exact min subnormal */
        { BOX32(0x33000000u), 0, 0x0000, FLG_UF | FLG_NX },      /* 2^-25 tie -> 0 in RNE */
        { BOX32(0x33000000u), 4, 0x0001, FLG_UF | FLG_NX },      /* 2^-25 tie -> 2^-24 in RMM */
        { BOX32(0x00000001u), 3, 0x0001, FLG_UF | FLG_NX },      /* +min_f32_sub -> +min_f16_sub in RUP */
        { BOX32(0x80000001u), 2, 0x8001, FLG_UF | FLG_NX },      /* -min_f32_sub -> -min_f16_sub in RDN */
        { BOX32(0x7f800000u), 0, 0x7c00, 0 },                    /* +inf */
        { BOX32(0x7fc00123u), 0, 0x7e00, 0 },                    /* qNaN */
        { BOX32(0x7f800001u), 0, 0x7e00, FLG_NV },               /* sNaN */
        { 0x123400003f800000ULL, 0, 0x7e00, 0 },                 /* unboxed f32 -> qNaN, NO NV */
    };
    for (unsigned i = 0; i < sizeof(hsc) / sizeof(hsc[0]); i++) {
        err += check_eq("fcvt.h.s",   op_fcvt_h_s(hsc[i].in, hsc[i].rm, &flg), BOX16(hsc[i].exp));
        err += check_eq("fcvt.h.s f", flg, hsc[i].flg);
    }

    /* 3. Narrowing fcvt.h.d (including no-double-rounding & tininess-after-rounding!) */
    struct { uint64_t in; uint64_t rm; uint16_t exp; uint64_t flg; } hdc[] = {
        { 0x3ff0000000000000ULL, 0, 0x3c00, 0 },
        { 0x40effc0000000000ULL, 0, 0x7bff, 0 },                 /* 65504.0 exact */
        { 0x40effe0000000000ULL, 0, 0x7c00, FLG_OF | FLG_NX },   /* 65520.0 -> +inf in RNE */
        { 0x40effe0000000000ULL, 1, 0x7bff, FLG_NX },            /* 65520.0 -> 65504 in RTZ (NX only!) */
        { 0x40f0000000000000ULL, 1, 0x7bff, FLG_OF | FLG_NX },   /* 65536.0 -> max_fin in RTZ (OF|NX!) */
        /* Double-rounding guard: 1.0 + 2^-11 + 2^-52 (above halfway by 1 f64 ULP -> rounds UP to 0x3c01 in RNE!) */
        { 0x3ff0020000000001ULL, 0, 0x3c01, FLG_NX },
        /* Exact halfway: 1.0 + 2^-11 (lsb=0 -> rounds to even 0x3c00 in RNE, 0x3c01 in RMM) */
        { 0x3ff0020000000000ULL, 0, 0x3c00, FLG_NX },
        { 0x3ff0020000000000ULL, 4, 0x3c01, FLG_NX },
        /* Tininess after rounding in f64->f16 around 2^-14 (0x3f10000000000000) */
        { 0x3f0ffe0000000000ULL, 0, 0x0400, FLG_NX },            /* 2^-14 - 2^-26: UF=0 in RNE */
        { 0x3f0ffdffffffffffULL, 0, 0x0400, FLG_UF | FLG_NX },   /* just below: rounds to 0x0400, STILL UF=1! */
        { 0x3f0ffdffffffffffULL, 3, 0x0400, FLG_NX },            /* in RUP: UF=0! */
        { 0x3e70000000000000ULL, 0, 0x0001, 0 },                 /* 2^-24 exact */
        { 0x0000000000000001ULL, 3, 0x0001, FLG_UF | FLG_NX },   /* +min_f64_sub -> +min_f16_sub in RUP */
        { 0x7ff0000000000001ULL, 0, 0x7e00, FLG_NV },            /* sNaN */
    };
    for (unsigned i = 0; i < sizeof(hdc) / sizeof(hdc[0]); i++) {
        err += check_eq("fcvt.h.d",   op_fcvt_h_d(hdc[i].in, hdc[i].rm, &flg), BOX16(hdc[i].exp));
        err += check_eq("fcvt.h.d f", flg, hdc[i].flg);
    }

    if (err == 0) report_pass("T7_ZFHMIN_FCVT", "fcvt.{s,d,h}.{h,s,d} tininess + overflow + no-dbl-round");
    else report_fail("T7_ZFHMIN_FCVT", "mismatch");
}

static int expect_trap(const char *tag, void (*fn)(void), uint64_t exp_cause, uint64_t exp_tval, int check_tval) {
    uint64_t before = g_mtrap_cnt;
    g_mcause = ~0ULL;
    g_mtval  = ~0ULL;
    run_in_mmode_catch(fn);
    int err = 0;
    if (g_mtrap_cnt != before + 1) {
        puts_uart("  NO TRAP "); puts_uart(tag); puts_uart("\n");
        return 1;
    }
    err += check_eq(tag, g_mcause, exp_cause);
    if (check_tval) err += check_eq(tag, g_mtval, exp_tval);
    return err;
}

static void test_t8_traps(void) {
    int err = 0;
    CSRW(mtvec, (uint64_t)m_trap_handler);

    /* 1. mstatus.FS == 0: ALL Zfa + Zfhmin instructions must trap cause=2 (incl. misaligned flh/fsh!) */
    g_mem_addr = (uint64_t)&g_hbuf[0] + 1; /* odd address! FS==0 must take priority over misalign! */
    void (*fs0_fns[])(void) = {
        trap_fli_s, trap_fli_d, trap_fminm_s, trap_fmaxm_d, trap_fround_s, trap_froundnx_d,
        trap_fcvtmod_wd, trap_fleq_s, trap_fltq_d, trap_fmv_x_h, trap_fmv_h_x,
        trap_fcvt_s_h, trap_fcvt_h_s, trap_fcvt_d_h, trap_fcvt_h_d, trap_flh_addr, trap_fsh_addr
    };
    for (unsigned i = 0; i < sizeof(fs0_fns) / sizeof(fs0_fns[0]); i++) {
        set_fs(0);
        err += expect_trap("FS=0 illegal", fs0_fns[i], 2, 0, 0);
    }

    /* 2. FS=Dirty: misaligned flh (cause=4) and misaligned fsh (cause=6) with exact mtval = addr */
    set_fs(3);
    uint64_t odd_addr = (uint64_t)&g_hbuf[0] + 1;
    g_mem_addr = odd_addr;
    err += expect_trap("flh misalign", trap_flh_addr, 4, odd_addr, 1);
    err += expect_trap("fsh misalign", trap_fsh_addr, 6, odd_addr, 1);

    /* 3. Illegal encodings under Zfa+Zfhmin (FS=Dirty) */
    set_frm(1); /* RTZ in frm: fcvtmod.w.d with rm=DYN(7) MUST STILL trap! */
    err += expect_trap("ill fcvtmod dyn", ill_fcvtmod_dyn, 2, 0xc280f553ULL, 1);
    set_frm(5); /* Invalid dynamic frm for fround.s DYN */
    err += expect_trap("ill fround dyn5", ill_fround_s_dyn5, 2, 0x4040f153ULL, 1);
    set_frm(0);

    struct { const char *name; void (*fn)(void); uint64_t tval; } ills[] = {
        { "ill fli.h",        ill_fli_h,        0xf41000d3ULL },
        { "ill fli.s f3",     ill_fli_s_f3,     0xf01610d3ULL },
        { "ill fli.d f3",     ill_fli_d_f3,     0xf21670d3ULL },
        { "ill fminm.h",      ill_fminm_h,      0x2c20a1d3ULL },
        { "ill fround.h",     ill_fround_h,     0x44408153ULL },
        { "ill fleq.h",       ill_fleq_h,       0xa420c553ULL },
        { "ill fclass.h",     ill_fclass_h,     0xe4009553ULL },
        { "ill fcvt.h.h",     ill_fcvt_h_h,     0x44208153ULL },
        { "ill fcvt.w.h",     ill_fcvt_w_h,     0xc4008553ULL },
        { "ill fcvt.h.w",     ill_fcvt_h_w,     0xd40500d3ULL },
        { "ill fadd.h",       ill_fadd_h,       0x042081d3ULL },
        { "ill fcvtmod rne",  ill_fcvtmod_rne,  0xc2808553ULL },
        { "ill fcvtmod.w.s",  ill_fcvtmod_w_s,  0xc0809553ULL },
        { "ill fcvt.s.h rm5", ill_fcvt_s_h_rm5, 0x4020d153ULL },
        { "ill fcvt.h.d rm6", ill_fcvt_h_d_rm6, 0x4410e153ULL },
        { "ill fleq.s f3=3",  ill_fleq_s_f3_3,  0xa020b553ULL },
        { "ill fmvh.x.d",     ill_fmvh_x_d_rv32,0xe2108553ULL },
        { "ill fmvp.d.x",     ill_fmvp_d_x_rv32,0xb22081d3ULL },
    };
    for (unsigned i = 0; i < sizeof(ills) / sizeof(ills[0]); i++) {
        err += expect_trap(ills[i].name, ills[i].fn, 2, ills[i].tval, 1);
    }

    if (err == 0) report_pass("T8_TRAPS", "FS==0 (17 ops) + flh/fsh misalign + 20 illegal encodings");
    else report_fail("T8_TRAPS", "mismatch");
}

int main(void) {
    park_platform_timer();
    set_fs(3);
    set_frm(0);

    test_t1_fli();
    test_t2_fminm_fmaxm();
    test_t3_fround();
    test_t4_fcvtmod();
    test_t5_fleq_fltq();
    test_t6_zfhmin_mem_mv();
    test_t7_zfhmin_fcvt();
    test_t8_traps();

    puts_uart("SUMMARY pass="); put_dec((uint64_t)g_pass_cnt);
    puts_uart(" fail="); put_dec((uint64_t)g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
