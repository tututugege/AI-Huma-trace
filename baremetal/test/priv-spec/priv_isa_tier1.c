#include "priv_common.h"

extern void m_trap_handler(void);
extern void s_trap_handler(void);
extern void run_in_mmode_catch(void (*fn)(void));
extern void run_in_mmode_catch_arg(void (*fn)(uint64_t), uint64_t arg);
extern void run_in_mode_arg(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(uint64_t), uint64_t arg);

extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval, g_mstatus_trap;
extern volatile uint64_t g_strap_cnt, g_scause, g_sepc, g_stval, g_sstatus_trap;

/* T01 stubs */
extern void stub_jalr_f3_1(uint64_t);
extern void stub_jalr_f3_7(uint64_t);
extern void stub_br_f3_2(uint64_t);
extern void stub_br_f3_3(uint64_t);
extern void stub_ld_f3_7(uint64_t);
extern void stub_st_f3_4(uint64_t);
extern void stub_st_f3_5(uint64_t);
extern void stub_st_f3_6(uint64_t);
extern void stub_st_f3_7(uint64_t);
extern void stub_fence_f3_2(uint64_t);
extern void stub_fence_f3_3(uint64_t);
extern void stub_fence_f3_7(uint64_t);
extern void stub_sys_f3_4(uint64_t);
extern void stub_sys_f3_0_unk1(uint64_t);
extern void stub_sys_f3_0_unk2(uint64_t);
extern void stub_sys_sfence_rd1(uint64_t);
extern void stub_orcb_bit25_1(uint64_t);
extern void stub_slli_resv_f7(uint64_t);
extern void stub_srli_resv_f7(uint64_t);
extern void stub_zbb_resv_rs2(uint64_t);
extern void stub_rev8_resv_rs2(uint64_t);
extern void stub_opimm32_f3_2(uint64_t);
extern void stub_opimm32_f3_4(uint64_t);
extern void stub_slliw_bit25_1(uint64_t);
extern void stub_op_resv_f7(uint64_t);
extern void stub_op_f7_20_f3_1(uint64_t);
extern void stub_op_czero_f3_0(uint64_t);
extern void stub_op_pack_f3_0(uint64_t);
extern void stub_op32_f3_2(uint64_t);
extern void stub_op32_f3_6(uint64_t);
extern void stub_op32_pack_f3_1(uint64_t);
extern void stub_amo_f3_0(uint64_t);
extern void stub_amo_f3_1(uint64_t);
extern void stub_amo_f3_4(uint64_t);
extern void stub_amo_f5_5(uint64_t);
extern void stub_amo_f5_31(uint64_t);
extern void stub_lr_w_rs2_1(uint64_t);
extern void stub_lr_d_rs2_1(uint64_t);
extern void stub_mode_lr_w_rs2_1(uint64_t);
extern void stub_mode_lr_d_rs2_1(uint64_t);
extern void stub_mode_amo_f5_5(uint64_t);
extern uint64_t fn_valid_orcb(uint64_t);
extern uint64_t fn_valid_packw(uint64_t, uint64_t);

/* T02 stubs & exact instruction labels */
extern void stub_fs0_flw(uint64_t);      extern uint32_t stub_fs0_flw_insn;
extern void stub_fs0_fld(uint64_t);      extern uint32_t stub_fs0_fld_insn;
extern void stub_fs0_fsw(uint64_t);      extern uint32_t stub_fs0_fsw_insn;
extern void stub_fs0_fsd(uint64_t);      extern uint32_t stub_fs0_fsd_insn;
extern void stub_mode_fs0_fld(uint64_t); extern uint32_t stub_mode_fs0_fld_insn;
extern void stub_mode_fs0_fsd(uint64_t); extern uint32_t stub_mode_fs0_fsd_insn;
extern void stub_fs0_cfld(uint64_t);     extern uint16_t stub_fs0_cfld_insn;
extern void stub_fs0_cfsd(uint64_t);     extern uint16_t stub_fs0_cfsd_insn;
extern void stub_fs0_cfldsp(uint64_t);   extern uint16_t stub_fs0_cfldsp_insn;
extern void stub_fs0_cfsdsp(uint64_t);   extern uint16_t stub_fs0_cfsdsp_insn;
extern void stub_mode_fs0_cfld(uint64_t);   extern uint16_t stub_mode_fs0_cfld_insn;
extern void stub_mode_fs0_cfsdsp(uint64_t); extern uint16_t stub_mode_fs0_cfsdsp_insn;

/* T03 stubs */
extern void stub_rvc_0000_a4(uint64_t);
extern void stub_rvc_0000_a2(uint64_t);
extern void stub_rvc_6101_a4(uint64_t);
extern void stub_rvc_6181_a2(uint64_t);
extern void stub_rvc_8002_a4(uint64_t);
extern void stub_rvc_8000_a2(uint64_t);
extern void stub_mode_rvc_8002(uint64_t);
extern void stub_mode_rvc_8000(uint64_t);

/* T04 stubs */
extern void stub_ma_lh(uint64_t);
extern void stub_ma_lhu(uint64_t);
extern void stub_ma_lw(uint64_t);
extern void stub_ma_lwu(uint64_t);
extern void stub_ma_ld(uint64_t);
extern void stub_ma_flw(uint64_t);
extern void stub_ma_fld(uint64_t);
extern void stub_ma_lr_w(uint64_t);
extern void stub_ma_lr_d(uint64_t);
extern void stub_ma_sh(uint64_t);
extern void stub_ma_sw(uint64_t);
extern void stub_ma_sd(uint64_t);
extern void stub_ma_fsw(uint64_t);
extern void stub_ma_fsd(uint64_t);
extern void stub_ma_sc_w(uint64_t);
extern void stub_ma_sc_d(uint64_t);
extern void stub_ma_amoadd_w(uint64_t);
extern void stub_ma_amoadd_d(uint64_t);
extern void stub_mode_ma_lw(uint64_t);
extern void stub_mode_ma_sw(uint64_t);
extern void stub_mode_ma_amoadd_w(uint64_t);

static uint64_t g_sv39_l2[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static volatile uint64_t g_buf[32] __attribute__((aligned(64)));

static void clear_trap_logs(void) {
    g_mtrap_cnt = 0; g_mcause = ~0ULL; g_mepc = 0; g_mtval = 0; g_mstatus_trap = 0;
    g_strap_cnt = 0; g_scause = ~0ULL; g_sepc = 0; g_stval = 0; g_sstatus_trap = 0;
}

static void reset_env(void) {
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");
    CSRW(mtvec, (uint64_t)m_trap_handler);
    CSRW(stvec, (uint64_t)s_trap_handler);
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE | MSTATUS_MPRV | MSTATUS_TVM | MSTATUS_TW | MSTATUS_TSR | MSTATUS_FS_MASK);
    /* Default FS = Initial (1) unless a test explicitly clears FS */
    CSRS(mstatus, 1ULL << MSTATUS_FS_SHIFT);
}

static void setup_sv39_smode(void) {
    for (int i = 0; i < 512; i++) g_sv39_l2[i] = 0;
    /* L2[2]: 0x8000_0000 .. 0xbfff_ffff identity 1GiB gigapage (S-mode RWX, U=0). L2[3] (0xc000_0000) is unmapped! */
    g_sv39_l2[2] = ((0x80000000ULL >> 12) << 10) | 0xCFULL;
    uint64_t satp_val = (8ULL << 60) | (((uint64_t)g_sv39_l2) >> 12);
    CSRW(satp, satp_val);
    asm volatile("sfence.vma" ::: "memory");
}

static void disable_sv39(void) {
    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");
}

static int check_ill32(const char *tag, void (*fn)(uint64_t), uint64_t arg, uint32_t expect_word) {
    clear_trap_logs();
    run_in_mmode_catch_arg(fn, arg);
    if (g_mtrap_cnt != 1 || g_mcause != 2 || g_mtval != (uint64_t)expect_word) {
        puts_uart("  [ERR "); puts_uart(tag); puts_uart("] cnt="); put_dec(g_mtrap_cnt);
        puts_uart(" cause="); put_dec(g_mcause); puts_uart(" tval="); put_hex64(g_mtval);
        puts_uart(" exp="); put_hex64(expect_word); puts_uart("\n");
        return 0;
    }
    return 1;
}

/* ---- T01: Tightened Reserved-Encoding Illegal Instruction Decode (Ssstrict) ---- */
static void test_t01_reserved_decode(void) {
    int ok = 1;
    reset_env();
    uint64_t valid_addr = (uint64_t)&g_buf[0];
    const uint64_t unmapped_va = 0xc0000000ULL;

    struct { const char *name; void (*fn)(uint64_t); uint32_t word; } cases[] = {
        {"jalr_f3_1",      stub_jalr_f3_1,      0x00051067u},
        {"jalr_f3_7",      stub_jalr_f3_7,      0x00057067u},
        {"br_f3_2",        stub_br_f3_2,        0x00002063u},
        {"br_f3_3",        stub_br_f3_3,        0x00003063u},
        {"ld_f3_7",        stub_ld_f3_7,        0x00057283u},
        {"st_f3_4",        stub_st_f3_4,        0x00054023u},
        {"st_f3_5",        stub_st_f3_5,        0x00055023u},
        {"st_f3_6",        stub_st_f3_6,        0x00056023u},
        {"st_f3_7",        stub_st_f3_7,        0x00057023u},
        {"fence_f3_2",     stub_fence_f3_2,     0x0000200fu},
        {"fence_f3_3",     stub_fence_f3_3,     0x0000300fu},
        {"fence_f3_7",     stub_fence_f3_7,     0x0000700fu},
        {"sys_f3_4",       stub_sys_f3_4,       0x00004073u},
        {"sys_f3_0_unk1",  stub_sys_f3_0_unk1,  0x00300073u},
        {"sys_f3_0_unk2",  stub_sys_f3_0_unk2,  0x10400073u},
        {"sys_sfence_rd1", stub_sys_sfence_rd1, 0x120000f3u},
        {"orcb_bit25_1",   stub_orcb_bit25_1,   0x2a755293u},
        {"slli_resv_f7",   stub_slli_resv_f7,   0x04051293u},
        {"srli_resv_f7",   stub_srli_resv_f7,   0x44055293u},
        {"zbb_resv_rs2",   stub_zbb_resv_rs2,   0x60351293u},
        {"rev8_resv_rs2",  stub_rev8_resv_rs2,  0x69955293u},
        {"opimm32_f3_2",   stub_opimm32_f3_2,   0x0005229bu},
        {"opimm32_f3_4",   stub_opimm32_f3_4,   0x0005429bu},
        {"slliw_bit25_1",  stub_slliw_bit25_1,  0x0205129bu},
        {"op_resv_f7",     stub_op_resv_f7,     0x04a502b3u},
        {"op_f7_20_f3_1",  stub_op_f7_20_f3_1,  0x40a512b3u},
        {"op_czero_f3_0",  stub_op_czero_f3_0,  0x0ea502b3u},
        {"op_pack_f3_0",   stub_op_pack_f3_0,   0x08a502b3u},
        {"op32_f3_2",      stub_op32_f3_2,      0x00a522bbu},
        {"op32_f3_6",      stub_op32_f3_6,      0x00a562bbu},
        {"op32_pack_f3_1", stub_op32_pack_f3_1, 0x08a512bbu},
        {"amo_f3_0",       stub_amo_f3_0,       0x000502afu},
        {"amo_f3_1",       stub_amo_f3_1,       0x000512afu},
        {"amo_f3_4",       stub_amo_f3_4,       0x000542afu},
        {"amo_f5_5",       stub_amo_f5_5,       0x280522afu},
        {"amo_f5_31",      stub_amo_f5_31,      0xf80522afu},
        {"lr_w_rs2_1",     stub_lr_w_rs2_1,     0x101522afu},
        {"lr_d_rs2_1",     stub_lr_d_rs2_1,     0x101532afu},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        ok &= check_ill32(cases[i].name, cases[i].fn, valid_addr, cases[i].word);
    }

    /* LR rs2!=0 & illegal AMO targeting MISALIGNED addr -> must trap cause=2, not cause=4/6 */
    ok &= check_ill32("lr_w_rs2_1_ma", stub_lr_w_rs2_1, valid_addr + 1, 0x101522afu);
    ok &= check_ill32("lr_d_rs2_1_ma", stub_lr_d_rs2_1, valid_addr + 3, 0x101532afu);
    ok &= check_ill32("amo_f5_5_ma",   stub_amo_f5_5,   valid_addr + 2, 0x280522afu);

    /* LR rs2!=0 & illegal AMO in S-mode Sv39 targeting UNMAPPED VA -> must trap cause=2 BEFORE TLB/PF! */
    setup_sv39_smode();
    struct { const char *name; void (*fn)(uint64_t); uint32_t word; } mode_cases[] = {
        {"sv39_lr_w_rs2_1", stub_mode_lr_w_rs2_1, 0x101522afu},
        {"sv39_lr_d_rs2_1", stub_mode_lr_d_rs2_1, 0x101532afu},
        {"sv39_amo_f5_5",   stub_mode_amo_f5_5,   0x280522afu},
    };
    for (unsigned i = 0; i < sizeof(mode_cases) / sizeof(mode_cases[0]); i++) {
        clear_trap_logs();
        run_in_mode_arg(1, 0, mode_cases[i].fn, unmapped_va);
        if (g_mtrap_cnt != 1 || g_mcause != 2 || g_mtval != (uint64_t)mode_cases[i].word) {
            puts_uart("  [ERR "); puts_uart(mode_cases[i].name); puts_uart("] cause="); put_dec(g_mcause);
            puts_uart(" tval="); put_hex64(g_mtval); puts_uart("\n");
            ok = 0;
        }
    }
    disable_sv39();

    /* Valid orc.b and packw (Zbkb, rs2 != 0) must still execute cleanly */
    uint64_t orcb_r = fn_valid_orcb(0x000100800000ff00ULL);
    if (orcb_r != 0x00ff00ff0000ff00ULL) {
        puts_uart("  [ERR valid_orcb] got="); put_hex64(orcb_r); puts_uart("\n");
        ok = 0;
    }
    uint64_t packw_r = fn_valid_packw(0x111122223333abcdULL, 0x4444555566668012ULL);
    if (packw_r != 0xffffffff8012abcdULL) {
        puts_uart("  [ERR valid_packw] got="); put_hex64(packw_r); puts_uart("\n");
        ok = 0;
    }

    if (ok) report_pass("T01", "Reserved-encoding Ssstrict decode & AMO/LR-rs2 pre-TLB");
    else    report_fail("T01", "Reserved-encoding decode mismatch");
}

/* ---- T02: mstatus.FS == 0 Priority & RVC FP 16-bit mtval ---- */
static void test_t02_fs0_priority(void) {
    int ok = 1;
    reset_env();
    /* Turn mstatus.FS = Off (0) */
    CSRC(mstatus, MSTATUS_FS_MASK);

    /* M-mode: target misaligned & MMIO/OOB address 0x10000001 (must trap cause=2 BEFORE misalign/MMIO!) */
    const uint64_t bad_addr = 0x10000001ULL;
    struct { const char *name; void (*fn)(uint64_t); uint64_t exp_tval; } m_cases[] = {
        {"fs0_flw",    stub_fs0_flw,    (uint64_t)stub_fs0_flw_insn},
        {"fs0_fld",    stub_fs0_fld,    (uint64_t)stub_fs0_fld_insn},
        {"fs0_fsw",    stub_fs0_fsw,    (uint64_t)stub_fs0_fsw_insn},
        {"fs0_fsd",    stub_fs0_fsd,    (uint64_t)stub_fs0_fsd_insn},
        {"fs0_cfld",   stub_fs0_cfld,   (uint64_t)stub_fs0_cfld_insn},
        {"fs0_cfsd",   stub_fs0_cfsd,   (uint64_t)stub_fs0_cfsd_insn},
        {"fs0_cfldsp", stub_fs0_cfldsp, (uint64_t)stub_fs0_cfldsp_insn},
        {"fs0_cfsdsp", stub_fs0_cfsdsp, (uint64_t)stub_fs0_cfsdsp_insn},
    };
    for (unsigned i = 0; i < sizeof(m_cases) / sizeof(m_cases[0]); i++) {
        clear_trap_logs();
        run_in_mmode_catch_arg(m_cases[i].fn, bad_addr);
        if (g_mtrap_cnt != 1 || g_mcause != 2 || g_mtval != m_cases[i].exp_tval) {
            puts_uart("  [ERR "); puts_uart(m_cases[i].name); puts_uart("] cause="); put_dec(g_mcause);
            puts_uart(" tval="); put_hex64(g_mtval); puts_uart(" exp="); put_hex64(m_cases[i].exp_tval); puts_uart("\n");
            ok = 0;
        }
    }

    /* S-mode Sv39: target UNMAPPED VA 0xc0000000 (must trap cause=2 BEFORE DTLB Page Fault cause=13/15!) */
    setup_sv39_smode();
    const uint64_t unmapped_va = 0xc0000000ULL;
    struct { const char *name; void (*fn)(uint64_t); uint64_t exp_tval; } s_cases[] = {
        {"sv39_fs0_fld",    stub_mode_fs0_fld,    (uint64_t)stub_mode_fs0_fld_insn},
        {"sv39_fs0_fsd",    stub_mode_fs0_fsd,    (uint64_t)stub_mode_fs0_fsd_insn},
        {"sv39_fs0_cfld",   stub_mode_fs0_cfld,   (uint64_t)stub_mode_fs0_cfld_insn},
        {"sv39_fs0_cfsdsp", stub_mode_fs0_cfsdsp, (uint64_t)stub_mode_fs0_cfsdsp_insn},
    };
    for (unsigned i = 0; i < sizeof(s_cases) / sizeof(s_cases[0]); i++) {
        clear_trap_logs();
        run_in_mode_arg(1, 0, s_cases[i].fn, unmapped_va);
        if (g_mtrap_cnt != 1 || g_mcause != 2 || g_mtval != s_cases[i].exp_tval) {
            puts_uart("  [ERR "); puts_uart(s_cases[i].name); puts_uart("] cause="); put_dec(g_mcause);
            puts_uart(" tval="); put_hex64(g_mtval); puts_uart(" exp="); put_hex64(s_cases[i].exp_tval); puts_uart("\n");
            ok = 0;
        }
    }
    disable_sv39();

    /* Re-enable FS = Initial (1) and confirm c.fld/c.fsd/c.fldsp/c.fsdsp succeed cleanly */
    CSRS(mstatus, 1ULL << MSTATUS_FS_SHIFT);
    g_buf[9] = 0x3ff8000000000000ULL; /* offset 72 bytes = g_buf[9] */
    clear_trap_logs();
    run_in_mmode_catch_arg(stub_fs0_cfld, (uint64_t)&g_buf[0]);
    if (g_mtrap_cnt != 0) ok = 0;
    g_buf[9] = 0;
    clear_trap_logs();
    run_in_mmode_catch_arg(stub_fs0_cfsd, (uint64_t)&g_buf[0]);
    if (g_mtrap_cnt != 0 || g_buf[9] != 0x3ff8000000000000ULL) ok = 0;

    if (ok) report_pass("T02", "mstatus.FS==0 pre-TLB/MMIO trap & RVC FP 16b mtval");
    else    report_fail("T02", "mstatus.FS==0 priority or RVC FP mtval failed");
}

/* ---- T03: Illegal 16-bit RVC Original Encoding in mtval / stval ---- */
static void test_t03_rvc_illegal_mtval(void) {
    int ok = 1;
    reset_env();

    struct { const char *name; void (*fn)(uint64_t); uint16_t exp; } m_cases[] = {
        {"rvc_0000_a4", stub_rvc_0000_a4, 0x0000u},
        {"rvc_0000_a2", stub_rvc_0000_a2, 0x0000u},
        {"rvc_6101_a4", stub_rvc_6101_a4, 0x6101u},
        {"rvc_6181_a2", stub_rvc_6181_a2, 0x6181u},
        {"rvc_8002_a4", stub_rvc_8002_a4, 0x8002u},
        {"rvc_8000_a2", stub_rvc_8000_a2, 0x8000u},
    };
    for (unsigned i = 0; i < sizeof(m_cases) / sizeof(m_cases[0]); i++) {
        clear_trap_logs();
        run_in_mmode_catch_arg(m_cases[i].fn, 0);
        if (g_mtrap_cnt != 1 || g_mcause != 2 || g_mtval != (uint64_t)m_cases[i].exp) {
            puts_uart("  [ERR "); puts_uart(m_cases[i].name); puts_uart("] cause="); put_dec(g_mcause);
            puts_uart(" mtval="); put_hex64(g_mtval); puts_uart(" exp="); put_hex64(m_cases[i].exp); puts_uart("\n");
            ok = 0;
        }
    }

    /* S-mode delegation of illegal instruction (medeleg[2]=1) -> stval must preserve 16-bit RVC encoding */
    CSRW(medeleg, 1ULL << 2);
    struct { const char *name; void (*fn)(uint64_t); uint16_t exp; } s_cases[] = {
        {"s_rvc_8002", stub_mode_rvc_8002, 0x8002u},
        {"s_rvc_8000", stub_mode_rvc_8000, 0x8000u},
    };
    for (unsigned i = 0; i < sizeof(s_cases) / sizeof(s_cases[0]); i++) {
        clear_trap_logs();
        run_in_mode_arg(1, 0, s_cases[i].fn, 0);
        if (g_strap_cnt != 1 || g_scause != 2 || g_stval != (uint64_t)s_cases[i].exp) {
            puts_uart("  [ERR "); puts_uart(s_cases[i].name); puts_uart("] scause="); put_dec(g_scause);
            puts_uart(" stval="); put_hex64(g_stval); puts_uart(" exp="); put_hex64(s_cases[i].exp); puts_uart("\n");
            ok = 0;
        }
    }

    if (ok) report_pass("T03", "Illegal 16-bit RVC mtval/stval preserved (4B & +2B)");
    else    report_fail("T03", "Illegal RVC mtval/stval mismatch");
}

/* ---- T04: Load/Store/AMO Address Misaligned Trap (cause=4/6) & Priority/Delegation ---- */
static void test_t04_misaligned_trap(void) {
    int ok = 1;
    reset_env();

    for (int i = 0; i < 8; i++) g_buf[i] = 0xa5a5a5a55a5a5a5aULL;
    const uint64_t base = (uint64_t)&g_buf[0];

    struct { const char *name; void (*fn)(uint64_t); uint64_t off; uint64_t exp_cause; } m_cases[] = {
        {"lh+1",      stub_ma_lh,       1, 4},
        {"lhu+1",     stub_ma_lhu,      1, 4},
        {"lw+1",      stub_ma_lw,       1, 4},
        {"lw+2",      stub_ma_lw,       2, 4},
        {"lw+3",      stub_ma_lw,       3, 4},
        {"lwu+2",     stub_ma_lwu,      2, 4},
        {"ld+1",      stub_ma_ld,       1, 4},
        {"ld+2",      stub_ma_ld,       2, 4},
        {"ld+4",      stub_ma_ld,       4, 4},
        {"flw+2",     stub_ma_flw,      2, 4},
        {"fld+4",     stub_ma_fld,      4, 4},
        {"lr.w+2",    stub_ma_lr_w,     2, 4},
        {"lr.d+4",    stub_ma_lr_d,     4, 4},
        {"sh+1",      stub_ma_sh,       1, 6},
        {"sw+1",      stub_ma_sw,       1, 6},
        {"sw+2",      stub_ma_sw,       2, 6},
        {"sw+3",      stub_ma_sw,       3, 6},
        {"sd+1",      stub_ma_sd,       1, 6},
        {"sd+2",      stub_ma_sd,       2, 6},
        {"sd+4",      stub_ma_sd,       4, 6},
        {"fsw+2",     stub_ma_fsw,      2, 6},
        {"fsd+4",     stub_ma_fsd,      4, 6},
        {"sc.w+2",    stub_ma_sc_w,     2, 6},
        {"sc.d+4",    stub_ma_sc_d,     4, 6},
        {"amoadd.w+2",stub_ma_amoadd_w, 2, 6},
        {"amoadd.d+4",stub_ma_amoadd_d, 4, 6},
    };
    for (unsigned i = 0; i < sizeof(m_cases) / sizeof(m_cases[0]); i++) {
        uint64_t va = base + m_cases[i].off;
        clear_trap_logs();
        run_in_mmode_catch_arg(m_cases[i].fn, va);
        if (g_mtrap_cnt != 1 || g_mcause != m_cases[i].exp_cause || g_mtval != va) {
            puts_uart("  [ERR ma_"); puts_uart(m_cases[i].name); puts_uart("] cause="); put_dec(g_mcause);
            puts_uart(" tval="); put_hex64(g_mtval); puts_uart(" exp_va="); put_hex64(va); puts_uart("\n");
            ok = 0;
        }
    }
    /* Verify trapping stores/AMOs left g_buf completely untouched */
    for (int i = 0; i < 8; i++) {
        if (g_buf[i] != 0xa5a5a5a55a5a5a5aULL) ok = 0;
    }

    /* Priority: in S-mode Sv39, misaligned load/store/AMO to UNMAPPED VA traps cause=4/6 BEFORE Page Fault (13/15)! */
    setup_sv39_smode();
    const uint64_t unmapped_ma = 0xc0000002ULL;
    clear_trap_logs();
    run_in_mode_arg(1, 0, stub_mode_ma_lw, unmapped_ma);
    if (g_mtrap_cnt != 1 || g_mcause != 4 || g_mtval != unmapped_ma) ok = 0;

    clear_trap_logs();
    run_in_mode_arg(1, 0, stub_mode_ma_sw, unmapped_ma);
    if (g_mtrap_cnt != 1 || g_mcause != 6 || g_mtval != unmapped_ma) ok = 0;

    clear_trap_logs();
    run_in_mode_arg(1, 0, stub_mode_ma_amoadd_w, unmapped_ma);
    if (g_mtrap_cnt != 1 || g_mcause != 6 || g_mtval != unmapped_ma) ok = 0;
    disable_sv39();

    /* Delegation: medeleg[4] & medeleg[6] delegate from S/U mode, NEVER from M-mode (D19) */
    CSRW(medeleg, (1ULL << 4) | (1ULL << 6));
    clear_trap_logs();
    run_in_mode_arg(1, 0, stub_mode_ma_lw, base + 2);
    if (g_strap_cnt != 1 || g_scause != 4 || g_stval != base + 2) ok = 0;

    clear_trap_logs();
    run_in_mode_arg(0, 0, stub_mode_ma_sw, base + 2);
    if (g_strap_cnt != 1 || g_scause != 6 || g_stval != base + 2) ok = 0;

    clear_trap_logs();
    run_in_mmode_catch_arg(stub_ma_lw, base + 2);
    if (g_mtrap_cnt != 1 || g_strap_cnt != 0 || g_mcause != 4 || g_mtval != base + 2) ok = 0;

    clear_trap_logs();
    run_in_mmode_catch_arg(stub_ma_sw, base + 2);
    if (g_mtrap_cnt != 1 || g_strap_cnt != 0 || g_mcause != 6 || g_mtval != base + 2) ok = 0;

    if (ok) report_pass("T04", "Misaligned cause=4/6 traps, pre-PF priority & medeleg");
    else    report_fail("T04", "Misaligned trap or delegation failed");
}

/* ---- T05: Full AMO .w / .d + LR/SC Matrix (exercises V-12 fm_check.h AMO store compare) ---- */
static void test_t05_amo_matrix(void) {
    int ok = 1;
    reset_env();

    volatile uint32_t *pw = (volatile uint32_t *)&g_buf[16];
    volatile uint64_t *pd = (volatile uint64_t *)&g_buf[20];
    uint64_t oldv = 0, sc_res = 0;

    /* 32-bit word AMOs */
    *pw = 0x7ffffff0u;
    asm volatile("amoadd.w  %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x20u) : "memory");
    if (oldv != 0x7ffffff0ULL || *pw != 0x80000010u) ok = 0;

    asm volatile("amoswap.w %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x12345678u) : "memory");
    if (oldv != 0xffffffff80000010ULL || *pw != 0x12345678u) ok = 0;

    asm volatile("amoxor.w  %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x0f0f0f0fu) : "memory");
    if (oldv != 0x12345678ULL || *pw != 0x1d3b5977u) ok = 0;

    asm volatile("amoand.w  %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0xffff00ffu) : "memory");
    if (oldv != 0x1d3b5977ULL || *pw != 0x1d3b0077u) ok = 0;

    asm volatile("amoor.w   %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x8000aa00u) : "memory");
    if (oldv != 0x1d3b0077ULL || *pw != 0x9d3baa77u) ok = 0;

    asm volatile("amomin.w  %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x00000001u) : "memory");
    if (oldv != 0xffffffff9d3baa77ULL || *pw != 0x9d3baa77u) ok = 0; /* signed: negative < +1 */

    asm volatile("amomax.w  %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x00000001u) : "memory");
    if (oldv != 0xffffffff9d3baa77ULL || *pw != 0x00000001u) ok = 0;

    asm volatile("amominu.w %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x80000000u) : "memory");
    if (oldv != 0x1ULL || *pw != 0x00000001u) ok = 0;

    asm volatile("amomaxu.w %0, %2, (%1)" : "=r"(oldv) : "r"(pw), "r"(0x80000000u) : "memory");
    if (oldv != 0x1ULL || *pw != 0x80000000u) ok = 0;

    /* AMO with rd == x0 (pseudo destination in ROB) */
    asm volatile("amoadd.w  zero, %1, (%0)" :: "r"(pw), "r"(0x15u) : "memory");
    if (*pw != 0x80000015u) ok = 0;

    /* LR.W / SC.W pass & fail */
    asm volatile("lr.w %0, (%1)" : "=r"(oldv) : "r"(pw) : "memory");
    asm volatile("sc.w %0, %2, (%1)" : "=r"(sc_res) : "r"(pw), "r"(0xcafebabeu) : "memory");
    if (oldv != 0xffffffff80000015ULL || sc_res != 0 || *pw != 0xcafebabeu) ok = 0;
    asm volatile("sc.w %0, %2, (%1)" : "=r"(sc_res) : "r"(pw), "r"(0xdeadbeefu) : "memory");
    if (sc_res == 0 || *pw != 0xcafebabeu) ok = 0;

    /* 64-bit doubleword AMOs */
    *pd = 0x7ffffffffffffff0ULL;
    asm volatile("amoadd.d  %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0x20ULL) : "memory");
    if (oldv != 0x7ffffffffffffff0ULL || *pd != 0x8000000000000010ULL) ok = 0;

    asm volatile("amoswap.d %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0x0123456789abcdefULL) : "memory");
    if (oldv != 0x8000000000000010ULL || *pd != 0x0123456789abcdefULL) ok = 0;

    asm volatile("amoxor.d  %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0xff00ff00ff00ff00ULL) : "memory");
    if (oldv != 0x0123456789abcdefULL || *pd != 0xfe23ba6776ab32efULL) ok = 0;

    asm volatile("amoand.d  %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0xffffffff0000ffffULL) : "memory");
    if (oldv != 0xfe23ba6776ab32efULL || *pd != 0xfe23ba67000032efULL) ok = 0;

    asm volatile("amoor.d   %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0x0000000055550000ULL) : "memory");
    if (oldv != 0xfe23ba67000032efULL || *pd != 0xfe23ba67555532efULL) ok = 0;

    asm volatile("amomin.d  %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0x1ULL) : "memory");
    if (oldv != 0xfe23ba67555532efULL || *pd != 0xfe23ba67555532efULL) ok = 0;

    asm volatile("amomax.d  %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0x1ULL) : "memory");
    if (oldv != 0xfe23ba67555532efULL || *pd != 0x1ULL) ok = 0;

    asm volatile("amominu.d %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0xf000000000000000ULL) : "memory");
    if (oldv != 0x1ULL || *pd != 0x1ULL) ok = 0;

    asm volatile("amomaxu.d %0, %2, (%1)" : "=r"(oldv) : "r"(pd), "r"(0xf000000000000000ULL) : "memory");
    if (oldv != 0x1ULL || *pd != 0xf000000000000000ULL) ok = 0;

    /* LR.D / SC.D pass & fail (mismatched addr) */
    asm volatile("lr.d %0, (%1)" : "=r"(oldv) : "r"(pd) : "memory");
    asm volatile("sc.d %0, %2, (%1)" : "=r"(sc_res) : "r"(pd), "r"(0x1122334455667788ULL) : "memory");
    if (oldv != 0xf000000000000000ULL || sc_res != 0 || *pd != 0x1122334455667788ULL) ok = 0;
    asm volatile("lr.d %0, (%1)" : "=r"(oldv) : "r"(pd) : "memory");
    asm volatile("sc.d %0, %2, (%1)" : "=r"(sc_res) : "r"(pd + 1), "r"(0x9988776655443322ULL) : "memory");
    if (sc_res == 0) ok = 0;

    if (ok) report_pass("T05", "AMO .w/.d full matrix + LR/SC pass/fail");
    else    report_fail("T05", "AMO .w/.d or LR/SC mismatch");
}

int main(void) {
    park_platform_timer();
    puts_uart("=== priv_isa_tier1 (Ssstrict, FS==0, RVC mtval, Misalign 4/6, AMO) ===\n");

    test_t01_reserved_decode();
    test_t02_fs0_priority();
    test_t03_rvc_illegal_mtval();
    test_t04_misaligned_trap();
    test_t05_amo_matrix();

    puts_uart("SUMMARY priv_isa_tier1: pass=");
    put_dec(g_pass_cnt);
    puts_uart(" fail=");
    put_dec(g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
