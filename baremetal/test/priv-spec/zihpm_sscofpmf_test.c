#include "priv_common.h"

extern void m_trap_handler(void);
extern void s_trap_handler(void);
extern void lcofi_s_handler(void);
extern void run_in_mode(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(void));
extern void run_in_mmode_catch(void (*fn)(void));
extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval, g_mstatus_trap;
extern volatile uint64_t g_strap_cnt, g_scause, g_sepc, g_stval, g_sstatus_trap;

extern volatile uint64_t g_lcofi_s_cnt, g_lcofi_s_scause, g_lcofi_s_scountovf, g_lcofi_s_sip_after;
extern void fn_read_scountovf_ret_a0(void);
extern void fn_write_scountovf(void);
extern void fn_write_hpm3_ro(void);
extern void fn_write_hpm10_ro(void);
extern void fn_write_hpm11_ro(void);
extern void fn_read_hpm3(void);
extern void fn_read_hpm10(void);
extern void fn_read_hpm11(void);
extern void fn_read_mhpmevent3(void);
extern void fn_read_mhpmcounter3(void);
extern void fn_run_16_nops(void);
extern void fn_mmode_wait_lcofi(void);
extern void fn_smode_wait_lcofi(void);
extern void fn_smode_enable_sie(void);
extern void fn_hpm_en_dis_exact(uint64_t *out);
extern void fn_hpm_inhibit_exact(uint64_t *out);
extern void fn_hpm_minh_flip_exact(uint64_t *out);
extern void fn_hpm_ovf_exact(uint64_t *out);
extern void fn_hpm_wr_cnt_no_ovf(uint64_t *out);
extern void fn_hpm_wr_ev_no_ovf(uint64_t *out);
extern uint64_t fn_hpm_wide16_exact(void);
extern void fn_hpm_spec_rewind_lfsr(uint64_t *out);
extern void fn_hpm_spec_rewind_ovf(uint64_t *out, uint64_t is_test);

#define HPM_OF   (1ULL << 63)
#define HPM_MINH (1ULL << 62)
#define HPM_SINH (1ULL << 61)
#define HPM_UINH (1ULL << 60)

/* Event selectors = PMU_EV_* + 1 (0 = disabled) */
#define EV_CYCLES        1ULL
#define EV_INSTRET       2ULL
#define EV_COMMIT_LOAD   3ULL
#define EV_COMMIT_STORE  4ULL
#define EV_COMMIT_BRANCH 5ULL
#define EV_COMMIT_JUMP   6ULL
#define EV_BR_MISPRED    32ULL
#define EV_DC_LD_HIT     42ULL
#define EV_DC_LD_MISS    43ULL

/* 128 KiB scratch array (2x L1D size) for L1D miss + hit event generation */
static volatile uint64_t g_arr[16384] __attribute__((aligned(64)));

static void clear_trap_logs(void) {
    g_mtrap_cnt = 0; g_mcause = ~0ULL; g_mepc = 0; g_mtval = 0; g_mstatus_trap = 0;
    g_strap_cnt = 0; g_scause = ~0ULL; g_sepc = 0; g_stval = 0; g_sstatus_trap = 0;
    g_lcofi_s_cnt = 0; g_lcofi_s_scause = ~0ULL; g_lcofi_s_scountovf = ~0ULL; g_lcofi_s_sip_after = ~0ULL;
}

static void reset_hpm(void) {
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(0x306, 0ULL); /* mcounteren */
    CSRW(0x106, 0ULL); /* scounteren */
    CSRW(0x320, 0ULL); /* mcountinhibit */
    CSRW(0x323, 0ULL); CSRW(0x324, 0ULL); CSRW(0x325, 0ULL); CSRW(0x326, 0ULL);
    CSRW(0x327, 0ULL); CSRW(0x328, 0ULL); CSRW(0x329, 0ULL); CSRW(0x32a, 0ULL);
    CSRW(0xb03, 0ULL); CSRW(0xb04, 0ULL); CSRW(0xb05, 0ULL); CSRW(0xb06, 0ULL);
    CSRW(0xb07, 0ULL); CSRW(0xb08, 0ULL); CSRW(0xb09, 0ULL); CSRW(0xb0a, 0ULL);
    CSRW(mtvec, (uint64_t)m_trap_handler);
    CSRW(stvec, (uint64_t)s_trap_handler);
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE | MSTATUS_MPRV | MSTATUS_TVM | MSTATUS_TW | MSTATUS_TSR);
}

/* ---- T01: WARL masks, WARL-0 upper counters (11..31), RO traps, scountovf ---- */
static void test_warl_and_ro(void) {
    int ok = 1;
    reset_hpm();

    /* mcounteren / scounteren = 0x7ff (bits 0..10); mcountinhibit = 0x7fd (bit 1 hardwired 0) */
    CSRW(0x306, ~0ULL); if (CSRR(0x306) != 0x7ffULL) ok = 0;
    CSRW(0x106, ~0ULL); if (CSRR(0x106) != 0x7ffULL) ok = 0;
    CSRW(0x320, ~0ULL); if (CSRR(0x320) != 0x7fdULL) ok = 0;
    CSRW(0x306, 0ULL); CSRW(0x106, 0ULL); CSRW(0x320, 0ULL);

    /* mhpmevent3 & mhpmevent10 WARL = 0xf0000000000000ff; mhpmevent11 & 31 WARL-0 */
    CSRW(0x323, ~0ULL); if (CSRR(0x323) != 0xf0000000000000ffULL) ok = 0;
    CSRW(0x32a, ~0ULL); if (CSRR(0x32a) != 0xf0000000000000ffULL) ok = 0;
    CSRW(0x32b, ~0ULL); if (CSRR(0x32b) != 0ULL) ok = 0;
    CSRW(0x33f, ~0ULL); if (CSRR(0x33f) != 0ULL) ok = 0;

    /* scountovf in M-mode reads raw OF bits [10:3] even with mcounteren == 0 */
    if (CSRR(0xda0) != ((1ULL << 3) | (1ULL << 10))) ok = 0;

    /* scountovf in S-mode is gated by mcounteren[10:3] */
    CSRW(0x306, (1ULL << 3));
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_scountovf_ret_a0);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL || g_lcofi_s_scountovf != (1ULL << 3)) ok = 0;

    CSRW(0x306, (1ULL << 10));
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_scountovf_ret_a0);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL || g_lcofi_s_scountovf != (1ULL << 10)) ok = 0;

    /* scountovf in U-mode traps illegal(2) */
    CSRW(0x306, 0x7ffULL);
    CSRW(0x106, 0x7ffULL);
    clear_trap_logs();
    run_in_mode(0, 0, fn_read_scountovf_ret_a0);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    CSRW(0x323, 0ULL); CSRW(0x32a, 0ULL);
    if (CSRR(0xda0) != 0ULL) ok = 0;

    /* mhpmcounter3/10 64-bit RW; mhpmcounter11/31 WARL-0 */
    CSRW(0xb03, 0x123456789abcdef0ULL);
    if (CSRR(0xb03) != 0x123456789abcdef0ULL) ok = 0;
    if (CSRR(0xc03) != 0x123456789abcdef0ULL) ok = 0;
    CSRW(0xb0a, 0xfedcba9876543210ULL);
    if (CSRR(0xb0a) != 0xfedcba9876543210ULL) ok = 0;
    CSRW(0xb0b, ~0ULL); if (CSRR(0xb0b) != 0ULL) ok = 0;
    CSRW(0xb1f, ~0ULL); if (CSRR(0xb1f) != 0ULL) ok = 0;
    if (CSRR(0xc0b) != 0ULL || CSRR(0xc1f) != 0ULL) ok = 0;

    /* RO traps in M-mode: scountovf, hpmcounter3, hpmcounter10, hpmcounter11 */
    void (*ro_fns[4])(void) = { fn_write_scountovf, fn_write_hpm3_ro, fn_write_hpm10_ro, fn_write_hpm11_ro };
    for (int i = 0; i < 4; i++) {
        clear_trap_logs();
        run_in_mmode_catch(ro_fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    }

    if (ok) report_pass("T01_HPM_WARL", "mhpmevent/mhpmcounter/hpmcounter WARL, RO traps & scountovf");
    else    report_fail("T01_HPM_WARL", "HPM WARL, RO trap or scountovf check failed");
}

/* ---- T02: Privilege gating (mcounteren / scounteren / M-only CSRs) ---- */
static void test_priv_gating(void) {
    int ok = 1;
    reset_hpm();

    /* mhpmevent3 / mhpmcounter3 are M-only (trap 2 in S & U) */
    for (int p = 0; p < 2; p++) {
        clear_trap_logs(); run_in_mode(p, 0, fn_read_mhpmevent3);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
        clear_trap_logs(); run_in_mode(p, 0, fn_read_mhpmcounter3);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    }

    /* hpmcounter3 (bit 3) & hpmcounter10 (bit 10) gating in S and U */
    uint64_t bits[2] = { 1ULL << 3, 1ULL << 10 };
    void (*fns[2])(void) = { fn_read_hpm3, fn_read_hpm10 };
    for (int i = 0; i < 2; i++) {
        CSRW(0x306, 0ULL); CSRW(0x106, 0ULL);
        clear_trap_logs(); run_in_mode(1, 0, fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        CSRW(0x306, bits[i]); CSRW(0x106, 0ULL);
        clear_trap_logs(); run_in_mode(1, 0, fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;
        clear_trap_logs(); run_in_mode(0, 0, fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        CSRW(0x306, 0ULL); CSRW(0x106, bits[i]);
        clear_trap_logs(); run_in_mode(0, 0, fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        CSRW(0x306, bits[i]); CSRW(0x106, bits[i]);
        clear_trap_logs(); run_in_mode(0, 0, fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;
    }

    /* hpmcounter11 (unimplemented WARL-0): mcounteren[11]==0 -> traps 2 in S & U */
    CSRW(0x306, ~0ULL); CSRW(0x106, ~0ULL);
    clear_trap_logs(); run_in_mode(1, 0, fn_read_hpm11);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    clear_trap_logs(); run_in_mode(0, 0, fn_read_hpm11);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    if (ok) report_pass("T02_HPM_GATING", "mcounteren/scounteren M/S/U privilege gating");
    else    report_fail("T02_HPM_GATING", "HPM privilege gating mismatch");
}

/* ---- T03: Real architectural event counting, mcountinhibit & MINH/SINH/UINH ---- */
static void test_count_and_filter(void) {
    int ok = 1;
    reset_hpm();

    /* Arm counters 3..6: INSTRET, COMMIT_BRANCH, COMMIT_LOAD, COMMIT_STORE */
    CSRW(0x323, EV_INSTRET);
    CSRW(0x324, EV_COMMIT_BRANCH);
    CSRW(0x325, EV_COMMIT_LOAD);
    CSRW(0x326, EV_COMMIT_STORE);

    volatile uint64_t sink = 0;
    for (int i = 0; i < 32; i++) {
        g_arr[i] = (uint64_t)i;
        sink += g_arr[i];
    }
    (void)sink;

    uint64_t c_inst = CSRR(0xb03);
    uint64_t c_br   = CSRR(0xb04);
    uint64_t c_ld   = CSRR(0xb05);
    uint64_t c_st   = CSRR(0xb06);
    if (c_inst < 64 || c_br < 32 || c_ld < 32 || c_st < 32) ok = 0;

    /* mcountinhibit[3] freezes counter 3 while counter 4 continues counting */
    CSRW(0x320, (1ULL << 3));
    uint64_t c3_before = CSRR(0xb03);
    uint64_t c4_before = CSRR(0xb04);
    for (volatile int i = 0; i < 16; i++) {}
    uint64_t c3_after = CSRR(0xb03);
    uint64_t c4_after = CSRR(0xb04);
    if (c3_after != c3_before || c4_after <= c4_before) ok = 0;
    CSRW(0x320, 0ULL);

    /* Privilege filtering: MINH / SINH / UINH */
    /* Counter 3: count ONLY in S-mode (MINH=1, SINH=0, UINH=1)
     * Counter 4: count ONLY in U-mode (MINH=1, SINH=1, UINH=0) */
    CSRW(0x323, HPM_MINH | HPM_UINH | EV_INSTRET);
    CSRW(0x324, HPM_MINH | HPM_SINH | EV_INSTRET);
    CSRW(0xb03, 0ULL);
    CSRW(0xb04, 0ULL);

    /* In M-mode: both stay 0 */
    for (volatile int i = 0; i < 8; i++) {}
    if (CSRR(0xb03) != 0ULL || CSRR(0xb04) != 0ULL) ok = 0;

    /* Run 16 nops in S-mode: counter 3 increments by EXACTLY 16 (mret uses priv_before=M, ecall traps), counter 4 stays 0 */
    clear_trap_logs();
    run_in_mode(1, 0, fn_run_16_nops);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;
    uint64_t s_c3 = CSRR(0xb03), s_c4 = CSRR(0xb04);
    if (s_c3 != 16ULL || s_c4 != 0ULL) ok = 0;

    /* Run 16 nops in U-mode: counter 3 unchanged (16), counter 4 increments by EXACTLY 16 */
    clear_trap_logs();
    run_in_mode(0, 0, fn_run_16_nops);
    if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;
    uint64_t u_c3 = CSRR(0xb03), u_c4 = CSRR(0xb04);
    if (u_c3 != 16ULL || u_c4 != 16ULL) ok = 0;

    if (ok) report_pass("T03_HPM_COUNT", "Event counting, mcountinhibit & MINH/SINH/UINH filtering");
    else    report_fail("T03_HPM_COUNT", "HPM counting or privilege filter mismatch");
}

/* ---- T04: Microarchitectural events (BR_MISPRED, DC_LD_HIT, DC_LD_MISS, CYCLES) ---- */
static void test_microarch_events(void) {
    int ok = 1;
    reset_hpm();

    CSRW(0x323, EV_CYCLES);
    CSRW(0x324, EV_INSTRET);
    CSRW(0x327, EV_BR_MISPRED);
    CSRW(0x328, EV_DC_LD_HIT);
    CSRW(0x329, EV_DC_LD_MISS);

    /* LFSR-driven unpredictable branches -> guaranteed branch mispredicts on OoO core */
    uint64_t lfsr = 0xace1u;
    uint64_t acc = 0;
    for (int i = 0; i < 64; i++) {
        uint64_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1ULL;
        lfsr = (lfsr >> 1) | (bit << 15);
        if (lfsr & 1ULL) acc += (uint64_t)i * 3ULL;
        else             acc ^= (uint64_t)i * 7ULL;
    }

    /* Stride 64B over 96 KiB (> 64 KiB L1D) to generate L1D misses, then re-read first 2 KiB for L1D hits */
    for (int idx = 0; idx < 12288; idx += 8) {
        acc += g_arr[idx];
    }
    for (int idx = 0; idx < 256; idx += 8) {
        acc += g_arr[idx];
    }
    g_arr[0] = acc;

    uint64_t cyc   = CSRR(0xb03);
    uint64_t ins   = CSRR(0xb04);
    uint64_t misp  = CSRR(0xb07);
    uint64_t dchit = CSRR(0xb08);
    uint64_t dcmis = CSRR(0xb09);

    /* On OoO hardware/TM (cycles significantly exceed instret due to L1D misses & branch mispredicts),
     * microarchitectural PMU counters must be strictly > 0. On IPC=1 FM, cyc == ins + 1. */
    if (cyc == 0 || ins == 0) ok = 0;
    if (cyc > ins + 64ULL) {
        if (misp == 0 || dchit == 0 || dcmis == 0) ok = 0;
    }

    if (ok) report_pass("T04_HPM_UARCH", "CYCLES/BR_MISPRED/DC_LD_HIT/DC_LD_MISS wired & counting");
    else    report_fail("T04_HPM_UARCH", "Microarchitectural PMU event counter returned 0");
}

/* ---- T05: Sscofpmf overflow -> OF=1 -> scountovf -> LCOFI IRQ #13 in M-mode & delegated S-mode ---- */
static void test_sscofpmf_overflow_and_lcofi(void) {
    int ok = 1;
    reset_hpm();

    /* 5a: 64-bit wrap sets OF=1, scountovf[3]=1, mip.LCOFIP=1 */
    CSRW(0x320, (1ULL << 3));               /* inhibit counter 3 while loading */
    CSRW(0x323, EV_INSTRET);                /* OF=0, count INSTRET */
    CSRW(0xb03, ~0ULL - 2ULL);              /* 3 retired insts -> wrap */
    CSRW(0x320, 0ULL);                      /* uninhibit */
    asm volatile("nop; nop; nop; nop; nop; nop" ::: "memory");
    CSRW(0x320, (1ULL << 3));

    uint64_t ev3 = CSRR(0x323);
    uint64_t ovf = CSRR(0xda0);
    uint64_t mip = CSRR(mip);
    uint64_t cnt = CSRR(0xb03);
    if ((ev3 & HPM_OF) == 0 || ovf != (1ULL << 3) || (mip & IRQ_LCOFIP) == 0 || cnt > 64ULL) ok = 0;

    /* 5b: While OF==1, a second wrap must NOT re-assert mip.LCOFIP */
    CSRC(mip, IRQ_LCOFIP);
    if ((CSRR(mip) & IRQ_LCOFIP) != 0) ok = 0;
    CSRW(0xb03, ~0ULL - 1ULL);
    CSRW(0x320, 0ULL);
    asm volatile("nop; nop; nop; nop" ::: "memory");
    CSRW(0x320, (1ULL << 3));
    if ((CSRR(mip) & IRQ_LCOFIP) != 0) ok = 0;

    /* 5c: Undelegated M-mode LCOFI IRQ #13 taken with mcause = 0x800000000000000d */
    reset_hpm();
    CSRW(mie, IRQ_LCOFIP);
    CSRW(0x320, (1ULL << 3));
    CSRW(0x323, EV_INSTRET);
    CSRW(0xb03, ~0ULL - 3ULL);
    CSRW(0x320, 0ULL);
    clear_trap_logs();
    run_in_mmode_catch(fn_mmode_wait_lcofi);
    if (g_mtrap_cnt != 1 || g_mcause != (CAUSE_IRQ_BIT | 13ULL) ||
        (CSRR(0x323) & HPM_OF) == 0 || CSRR(0xda0) != (1ULL << 3)) ok = 0;

    /* 5d: Delegated S-mode LCOFI IRQ #13 taken, scountovf visible, cleared via sip */
    reset_hpm();
    CSRW(stvec, (uint64_t)lcofi_s_handler);
    CSRW(mideleg, IRQ_LCOFIP);
    CSRW(mie, IRQ_LCOFIP);
    CSRW(0x306, (1ULL << 3));                /* mcounteren[3] = 1 so S-mode sees scountovf[3] */
    CSRW(0x320, (1ULL << 3));
    CSRW(0x323, HPM_MINH | EV_INSTRET);      /* count only in S-mode */
    CSRW(0xb03, ~0ULL - 3ULL);
    CSRW(0x320, 0ULL);
    clear_trap_logs();
    run_in_mode(1, 0, fn_smode_wait_lcofi);
    if (g_lcofi_s_cnt != 1 || g_lcofi_s_scause != (CAUSE_IRQ_BIT | 13ULL) ||
        g_lcofi_s_scountovf != (1ULL << 3) || (g_lcofi_s_sip_after & IRQ_LCOFIP) != 0 ||
        (CSRR(mip) & IRQ_LCOFIP) != 0) ok = 0;

    /* 5e: Interrupt priority: SSI (1) beats LCOFI (13) when both pending & delegated to S-mode */
    reset_hpm();
    CSRW(stvec, (uint64_t)s_trap_handler);
    CSRW(mideleg, IRQ_SSIP | IRQ_LCOFIP);
    CSRW(mie, IRQ_SSIP | IRQ_LCOFIP);
    CSRW(mip, IRQ_SSIP | IRQ_LCOFIP);
    clear_trap_logs();
    run_in_mode(1, 0, fn_smode_enable_sie);
    if (g_strap_cnt != 1 || g_scause != (CAUSE_IRQ_BIT | 1ULL)) ok = 0;

    reset_hpm();
    if (ok) report_pass("T05_SSCOFPMF", "Overflow OF=1, scountovf, OF suppress, M/S LCOFI #13 & priority");
    else    report_fail("T05_SSCOFPMF", "Sscofpmf overflow or LCOFI IRQ #13 check failed");
}

/* ---- T06: Exact same-cycle semantics (0->EV, EV->0, inhibit, MINH/SINH/UINH, ~0+1 overflow & write priority) ---- */
static void test_exact_cycle_semantics(void) {
    int ok = 1;
    uint64_t out[6];
    reset_hpm();

    /* 6a: Enable (0->EV_INSTRET) must NOT count self; disable (EV_INSTRET->0) MUST count self */
    fn_hpm_en_dis_exact(out);
    if (out[0] != 100ULL || out[1] != 105ULL) ok = 0;

    /* 6b: mcountinhibit[3] 0->1 counts self; 1->0 does NOT count self */
    fn_hpm_inhibit_exact(out);
    if (out[0] != 201ULL || out[1] != 201ULL || out[2] != 203ULL) ok = 0;

    /* 6c: MINH filter 0->1 counts self; 1->0 does NOT count self */
    fn_hpm_minh_flip_exact(out);
    if (out[0] != 301ULL || out[1] != 301ULL || out[2] != 303ULL) ok = 0;

    /* 6d: Exact critical overflow ~0ULL + 1 -> 0, OF=1, scountovf[3]=1, mip.LCOFIP=1 */
    fn_hpm_ovf_exact(out);
    if (out[0] != EV_INSTRET || out[1] != 0ULL || out[2] != (HPM_OF | EV_INSTRET) ||
        out[3] != (1ULL << 3) || (out[4] & IRQ_LCOFIP) == 0 || out[5] != 4ULL) ok = 0;

    /* 6e: Same-cycle mhpmcounter write overrides ~0ULL + 1 wrap (no overflow, OF=0, LCOFIP=0) */
    fn_hpm_wr_cnt_no_ovf(out);
    if (out[0] != 0x1235ULL || out[1] != EV_INSTRET || out[2] != 0ULL ||
        (out[3] & IRQ_LCOFIP) != 0) ok = 0;

    /* 6f: Same-cycle mhpmevent write wraps counter (~0->0 via old sel) but suppresses OF=1 & LCOFIP=1 */
    fn_hpm_wr_ev_no_ovf(out);
    if (out[0] != 0ULL || out[1] != 0ULL || out[2] != 0ULL ||
        (out[3] & IRQ_LCOFIP) != 0) ok = 0;

    /* 6g: Wide multi-commit exact EV_INSTRET delta == 17 */
    if (fn_hpm_wide16_exact() != 17ULL) ok = 0;

    reset_hpm();
    if (ok) report_pass("T06_HPM_EXACT", "Exact 0->EV/EV->0/inhibit/MINH/SINH/UINH/overflow/write-priority");
    else    report_fail("T06_HPM_EXACT", "Exact HPM same-cycle semantics mismatch");
}

/* ---- T07: Speculative branch-mispredict rewind must not leak phantom HPM counts or OF/LCOFIP ---- */
static void test_spec_rewind_hpm(void) {
    int ok = 1;
    uint64_t out[10];
    reset_hpm();

    /* 7a: Unpredictable LFSR branch loop under active EV_INSTRET -> bit-exact architectural count */
    fn_hpm_spec_rewind_lfsr(out);
    uint64_t exp_inst = 737ULL - 7ULL * out[1];
    if (out[0] != exp_inst || out[1] == 0 || out[1] == 32) ok = 0;

    /* 7b/7c: Train branch strongly NOT-TAKEN (16x warmup), then take branch at mhpmcounter3=-2
     * while wrong path speculatively executes 16x addi across ~0ULL->0 (phantom OF & mip/sip.LCOFIP).
     * Right path must observe exact cnt=~0ULL, OF=0, scountovf=0, mip.LCOFIP=0, sip.LCOFIP=0,
     * followed by clean legitimate wrap on the next architectural instruction. */
    reset_hpm();
    CSRW(mideleg, IRQ_LCOFIP);
    for (int i = 0; i < 16; i++) {
        fn_hpm_spec_rewind_ovf(out, 0ULL);
    }
    fn_hpm_spec_rewind_ovf(out, 1ULL);
    if (out[0] != ~0ULL ||
        out[1] != EV_INSTRET ||
        out[2] != 0ULL ||
        (out[3] & IRQ_LCOFIP) != 0 ||
        (out[4] & IRQ_LCOFIP) != 0) ok = 0;
    if (out[5] != 1ULL ||
        out[6] != (HPM_OF | EV_INSTRET) ||
        out[7] != (1ULL << 3) ||
        (out[8] & IRQ_LCOFIP) == 0 ||
        (out[9] & IRQ_LCOFIP) == 0) ok = 0;

    reset_hpm();
    if (ok) report_pass("T07_SPEC_REWIND", "Speculative mispredict rewind preserves exact HPM/OF/scountovf/LCOFIP");
    else    report_fail("T07_SPEC_REWIND", "Speculative rewind leaked phantom HPM count or OF/LCOFIP");
}

int main(void) {
    puts_uart("=== Zihpm + Sscofpmf Directed Test Suite ===\n");
    test_warl_and_ro();
    test_priv_gating();
    test_count_and_filter();
    test_microarch_events();
    test_sscofpmf_overflow_and_lcofi();
    test_exact_cycle_semantics();
    test_spec_rewind_hpm();

    puts_uart("SUMMARY: PASS="); put_dec(g_pass_cnt);
    puts_uart(" FAIL="); put_dec(g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt ? 1 : 0;
}
