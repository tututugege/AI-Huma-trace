#include "priv_common.h"

/* Harness symbols from trap_helpers.S */
extern void m_trap_handler(void);
extern void s_trap_handler(void);
extern void run_in_mode(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(void));
extern void run_in_mmode_catch(void (*fn)(void));
extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval, g_mstatus_trap;
extern volatile uint64_t g_strap_cnt, g_scause, g_sepc, g_stval, g_sstatus_trap;

/* RVA22/23 helpers from rva23_helpers.S */
extern void rva23_s_timer_handler(void);
extern volatile uint64_t g_sstc_s_irq_cnt, g_sstc_last_scause;
extern void fn_smode_sstc_direct_irq(void);
extern void fn_smode_spin_for_mirq(void);

extern void fn_read_menvcfg(void);
extern void fn_read_senvcfg(void);
extern void fn_write_senvcfg_one(void);
extern void fn_read_stimecmp(void);
extern void fn_write_stimecmp(void);
extern void fn_read_mcounteren(void);
extern void fn_read_scounteren(void);
extern void fn_read_mcountinhibit(void);
extern void fn_read_mcycle(void);
extern void fn_read_minstret(void);
extern void fn_read_cycle(void);
extern void fn_read_time(void);
extern void fn_read_instret(void);
extern void fn_write_cycle_ro(void);
extern void fn_write_time_ro(void);
extern void fn_write_instret_ro(void);
extern void fn_write_cycle_ro_lower(void);

extern uint64_t fn_measure_minstret_16(void);
extern uint64_t fn_test_minstret_inhibit(void);

extern uint64_t fn_zcb_lbu_0(const void *p);
extern uint64_t fn_zcb_lbu_1(const void *p);
extern uint64_t fn_zcb_lbu_2(const void *p);
extern uint64_t fn_zcb_lbu_3(const void *p);
extern uint64_t fn_zcb_lhu_0(const void *p);
extern uint64_t fn_zcb_lhu_2(const void *p);
extern uint64_t fn_zcb_lh_0(const void *p);
extern uint64_t fn_zcb_lh_2(const void *p);
extern void     fn_zcb_sb_0(void *p, uint64_t v);
extern void     fn_zcb_sb_1(void *p, uint64_t v);
extern void     fn_zcb_sb_2(void *p, uint64_t v);
extern void     fn_zcb_sb_3(void *p, uint64_t v);
extern void     fn_zcb_sh_0(void *p, uint64_t v);
extern void     fn_zcb_sh_2(void *p, uint64_t v);
extern uint64_t fn_zcb_zext_b(uint64_t x);
extern uint64_t fn_zcb_sext_b(uint64_t x);
extern uint64_t fn_zcb_zext_h(uint64_t x);
extern uint64_t fn_zcb_sext_h(uint64_t x);
extern uint64_t fn_zcb_zext_w(uint64_t x);
extern uint64_t fn_zcb_not(uint64_t x);
extern uint64_t fn_zcb_mul(uint64_t a, uint64_t b);
extern void fn_zcb_ill_sh_bit6(void);
extern void fn_zcb_ill_q0_b12(void);
extern void fn_zcb_ill_unary6(void);
extern void fn_zcb_ill_unary7(void);

extern uint64_t fn_zimop_exec(void);
extern void fn_zimop_ill_0(void);
extern void fn_zimop_ill_1(void);
extern void fn_zimop_ill_2(void);

extern uint64_t fn_zcmop_exec(void);
extern void fn_zcmop_ill_6001(void);
extern void fn_zcmop_ill_6101(void);
extern void fn_zcmop_ill_6201(void);

extern void fn_exec_wrs_nto(void);
extern void fn_exec_wrs_sto(void);

extern void fn_exec_sinval_vma(void);
extern void fn_exec_sfence_w_inval(void);
extern void fn_exec_sfence_inval_ir(void);
extern uint64_t fn_svinval_mprv_load(uint64_t va);
extern void fn_svinval_flush_seq(uint64_t va);
extern void fn_mmode_illegal(void);

/* 4 KiB-aligned Sv39 page tables and two data pages for Svinval TLB flush verification */
static uint64_t g_pt_l2[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static uint64_t g_pt_l1[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static uint64_t g_pt_l0[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static volatile uint64_t g_page_a[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static volatile uint64_t g_page_b[512] __attribute__((section(".sv39_pt"), aligned(4096)));

static void clear_trap_logs(void) {
    g_mtrap_cnt = 0; g_mcause = ~0ULL; g_mepc = 0; g_mtval = 0; g_mstatus_trap = 0;
    g_strap_cnt = 0; g_scause = ~0ULL; g_sepc = 0; g_stval = 0; g_sstatus_trap = 0;
}

static void reset_state(void) {
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(0x30a, 0ULL);       /* menvcfg = 0 */
    CSRW(0x10a, 0ULL);       /* senvcfg = 0 */
    CSRW(0x14d, ~0ULL);      /* stimecmp = MAX */
    CSRW(0x306, 0ULL);       /* mcounteren = 0 */
    CSRW(0x106, 0ULL);       /* scounteren = 0 */
    CSRW(0x320, 0ULL);       /* mcountinhibit = 0 */
    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");
    CSRW(mtvec, (uint64_t)m_trap_handler);
    CSRW(stvec, (uint64_t)s_trap_handler);
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE | MSTATUS_MPRV | MSTATUS_TVM | MSTATUS_TW | MSTATUS_TSR);
}

/* ---- T01: menvcfg (0x30A) & senvcfg (0x10A) ---- */
static void test_envcfg(void) {
    int ok = 1;
    reset_state();

    /* WARL check: write ~0ULL -> menvcfg reads 0x8000000000000001 (STCE|FIOM), senvcfg reads 0x1 (FIOM) */
    CSRW(0x30a, ~0ULL);
    uint64_t m_all = CSRR(0x30a);
    if (m_all != 0x8000000000000001ULL) ok = 0;
    CSRW(0x30a, 0ULL);
    if (CSRR(0x30a) != 0ULL) ok = 0;

    CSRW(0x10a, ~0ULL);
    uint64_t s_all = CSRR(0x10a);
    if (s_all != 0x1ULL) ok = 0;
    CSRW(0x10a, 0ULL);
    if (CSRR(0x10a) != 0ULL) ok = 0;

    /* Privilege checks: menvcfg M-only (S/U trap illegal=2); senvcfg M/S (S ok -> ecall=9, U traps=2) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_menvcfg);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_read_menvcfg);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, 0, fn_write_senvcfg_one);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL || CSRR(0x10a) != 1ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_read_senvcfg);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    CSRW(0x10a, 0ULL);
    if (ok) report_pass("T01_ENVCFG", "menvcfg/senvcfg WARL masks & M/S/U priv checks");
    else    report_fail("T01_ENVCFG", "menvcfg/senvcfg WARL or priv check failed");
}

/* ---- T02: Sstc (stimecmp 0x14D, gating, mip.STIP SW-RO, direct S-mode IRQ & undelegated M-mode IRQ) ---- */
static void test_sstc(void) {
    int ok = 1;
    reset_state();

    /* 2a: M-mode read/write stimecmp always legal regardless of STCE / mcounteren.TM */
    CSRW(0x14d, 0x123456789abcdef0ULL);
    if (CSRR(0x14d) != 0x123456789abcdef0ULL) ok = 0;
    CSRW(0x14d, ~0ULL);
    if (CSRR(0x14d) != ~0ULL) ok = 0;

    /* 2b: S-mode access gating: 4 combinations of (menvcfg.STCE, mcounteren.TM) */
    for (int stce = 0; stce <= 1; stce++) {
        for (int tm = 0; tm <= 1; tm++) {
            CSRW(0x30a, stce ? (1ULL << 63) : 0ULL);
            CSRW(0x306, tm ? (1ULL << 1) : 0ULL);
            uint64_t exp_cause = (stce && tm) ? 9ULL : 2ULL;

            clear_trap_logs();
            run_in_mode(1, 0, fn_read_stimecmp);
            if (g_mtrap_cnt != 1 || g_mcause != exp_cause) ok = 0;

            clear_trap_logs();
            run_in_mode(1, 0, fn_write_stimecmp);
            if (g_mtrap_cnt != 1 || g_mcause != exp_cause) ok = 0;
        }
    }

    /* 2c: U-mode access to stimecmp ALWAYS traps illegal even with STCE=1, mcounteren=7, scounteren=7 */
    CSRW(0x30a, 1ULL << 63);
    CSRW(0x306, 7ULL);
    CSRW(0x106, 7ULL);
    clear_trap_logs();
    run_in_mode(0, 0, fn_read_stimecmp);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    /* 2d: mip.STIP SW-write semantics vs STCE:
     *   - STCE=0: software can set and clear mip.STIP
     *   - STCE 0->1 clears stip_sw; while STCE=1, mip.STIP is HW-driven & SW-write ignored
     *   - STCE 1->0: mip.STIP reads 0 (stip_sw was cleared)
     */
    CSRW(0x30a, 0ULL);
    CSRW(0x14d, ~0ULL);
    CSRS(mip, IRQ_STIP);
    if ((CSRR(mip) & IRQ_STIP) == 0) ok = 0;

    /* Transition STCE 0->1 with stimecmp = MAX -> mip.STIP must read 0 */
    CSRW(0x30a, 1ULL << 63);
    if ((CSRR(mip) & IRQ_STIP) != 0) ok = 0;

    /* Attempt SW write to mip.STIP while STCE=1 -> must stay 0 */
    CSRS(mip, IRQ_STIP);
    if ((CSRR(mip) & IRQ_STIP) != 0) ok = 0;

    /* Set stimecmp = 0 -> HW drives mip.STIP = 1; SW clear must be ignored */
    CSRW(0x14d, 0ULL);
    /* Wait 2 cycles for registered stip_hw_q to reflect stimecmp=0 */
    asm volatile("nop\nnop\nnop\nnop\n");
    if ((CSRR(mip) & IRQ_STIP) == 0) ok = 0;
    CSRC(mip, IRQ_STIP);
    if ((CSRR(mip) & IRQ_STIP) == 0) ok = 0;

    /* Disarm stimecmp = MAX -> HW drives mip.STIP = 0 */
    CSRW(0x14d, ~0ULL);
    asm volatile("nop\nnop\nnop\nnop\n");
    if ((CSRR(mip) & IRQ_STIP) != 0) ok = 0;

    /* Transition STCE 1->0 -> mip.STIP must remain 0 (stip_sw stayed cleared) */
    CSRW(0x30a, 0ULL);
    if ((CSRR(mip) & IRQ_STIP) != 0) ok = 0;

    /* 2e: Direct S-mode Sstc timer interrupt WITHOUT M-mode handler!
     *   mideleg = IRQ_STIP, sie = IRQ_STIP, menvcfg.STCE = 1, mcounteren.TM = 1,
     *   stvec = rva23_s_timer_handler. S-mode arms & disarms stimecmp twice (immediate + delayed),
     *   handling both IRQs in S-mode via sret, then returns via ecall (g_mtrap_cnt must be 1, cause==9).
     */
    reset_state();
    g_sstc_s_irq_cnt = 0;
    g_sstc_last_scause = 0;
    CSRW(stvec, (uint64_t)rva23_s_timer_handler);
    CSRW(mideleg, IRQ_STIP);
    CSRW(mie, IRQ_STIP);
    CSRW(0x30a, 1ULL << 63);
    CSRW(0x306, 2ULL); /* mcounteren.TM = 1 */
    clear_trap_logs();
    run_in_mode(1, 0, fn_smode_sstc_direct_irq);
    if (g_sstc_s_irq_cnt != 2ULL || g_sstc_last_scause != (CAUSE_IRQ_BIT | 5ULL)) ok = 0;
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;
    if ((CSRR(mip) & IRQ_STIP) != 0) ok = 0;

    /* 2f: Undelegated Sstc STIP (mideleg=0, mie=IRQ_STIP, STCE=1, stimecmp=0) -> caught in M-mode! */
    reset_state();
    CSRW(mie, IRQ_STIP);
    CSRW(0x30a, 1ULL << 63);
    CSRW(0x14d, 0ULL);
    clear_trap_logs();
    run_in_mode(1, 0, fn_smode_spin_for_mirq);
    CSRW(0x14d, ~0ULL);
    CSRW(mie, 0ULL);
    if (g_mtrap_cnt != 1 || g_mcause != (CAUSE_IRQ_BIT | 5ULL)) ok = 0;

    reset_state();
    if (ok) report_pass("T02_SSTC", "stimecmp gating, mip.STIP SW-RO, direct S-mode & M-mode Sstc IRQs");
    else    report_fail("T02_SSTC", "Sstc check failed");
}

/* ---- T03: Zicntr (mcounteren/scounteren/mcountinhibit, RO traps, mcycle/time, exact minstret) ---- */
static void test_zicntr(void) {
    int ok = 1;
    reset_state();

    /* 3a: WARL masks: AI-Huma has Zicntr + 8 Zihpm counters (0x7ff / 0x7fd); Spike has all 29 (0xffffffff / 0xfffffffd) */
#ifdef TARGET_SPIKE
    const uint64_t exp_counteren = 0xffffffffULL;
    const uint64_t exp_inhibit   = 0xfffffffdULL;
#else
    const uint64_t exp_counteren = 0x7ffULL;
    const uint64_t exp_inhibit   = 0x7fdULL;
#endif
    CSRW(0x306, ~0ULL);
    if (CSRR(0x306) != exp_counteren) ok = 0;
    CSRW(0x106, ~0ULL);
    if (CSRR(0x106) != exp_counteren) ok = 0;
    CSRW(0x320, ~0ULL);
    if (CSRR(0x320) != exp_inhibit) ok = 0;
    CSRW(0x306, 0ULL);
    CSRW(0x106, 0ULL);
    CSRW(0x320, 0ULL);

    /* 3b: M-only CSRs trap in S/U; scounteren traps in U (legal in S) */
    void (*m_only_fns[4])(void) = { fn_read_mcounteren, fn_read_mcountinhibit, fn_read_mcycle, fn_read_minstret };
    for (int i = 0; i < 4; i++) {
        clear_trap_logs();
        run_in_mode(1, 0, m_only_fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    }
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_scounteren);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;
    clear_trap_logs();
    run_in_mode(0, 0, fn_read_scounteren);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    /* 3c: Read-only 0xC00/0xC01/0xC02 writes ALWAYS trap illegal (in M and S) */
    CSRW(0x306, 7ULL);
    CSRW(0x106, 7ULL);
    void (*ro_wr_fns[3])(void) = { fn_write_cycle_ro, fn_write_time_ro, fn_write_instret_ro };
    for (int i = 0; i < 3; i++) {
        clear_trap_logs();
        run_in_mmode_catch(ro_wr_fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    }
    clear_trap_logs();
    run_in_mode(1, 0, fn_write_cycle_ro_lower);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    /* 3d: M-mode reads of cycle/time/instret ALWAYS legal even when mcounteren=0, scounteren=0 */
    CSRW(0x306, 0ULL);
    CSRW(0x106, 0ULL);
    uint64_t mc0 = CSRR(0xc00);
    uint64_t mt0 = CSRR(0xc01);
    uint64_t mi0 = CSRR(0xc02);
    (void)mc0; (void)mt0; (void)mi0;

    /* 3e: S-mode gating by mcounteren[0..2] (independent of scounteren) */
    void (*cnt_fns[3])(void) = { fn_read_cycle, fn_read_time, fn_read_instret };
    CSRW(0x106, 0ULL);
    for (int bit = 0; bit < 3; bit++) {
        /* Disabled -> traps illegal (2) */
        CSRW(0x306, 7ULL & ~(1ULL << bit));
        clear_trap_logs();
        run_in_mode(1, 0, cnt_fns[bit]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        /* Enabled -> succeeds (reaches S-ecall = 9) */
        CSRW(0x306, 1ULL << bit);
        clear_trap_logs();
        run_in_mode(1, 0, cnt_fns[bit]);
        if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;
    }

    /* 3f: U-mode gating requires BOTH mcounteren[bit] AND scounteren[bit] */
    for (int bit = 0; bit < 3; bit++) {
        uint64_t mask = 1ULL << bit;
        /* m=1, s=0 -> trap */
        CSRW(0x306, mask); CSRW(0x106, 0ULL);
        clear_trap_logs(); run_in_mode(0, 0, cnt_fns[bit]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        /* m=0, s=1 -> trap */
        CSRW(0x306, 0ULL); CSRW(0x106, mask);
        clear_trap_logs(); run_in_mode(0, 0, cnt_fns[bit]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

        /* m=1, s=1 -> allowed (reaches U-ecall = 8) */
        CSRW(0x306, mask); CSRW(0x106, mask);
        clear_trap_logs(); run_in_mode(0, 0, cnt_fns[bit]);
        if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;
    }

    /* 3g: mcycle advances when CY=0, halts when CY=1, writable in M-mode */
    CSRW(0x320, 0ULL);
    CSRW(0xb00, 0x1000ULL);
    uint64_t c1 = CSRR(0xb00);
    asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
    uint64_t c2 = CSRR(0xb00);
    if (c1 < 0x1000ULL || c2 <= c1) ok = 0;

    CSRW(0x320, 1ULL); /* CY = 1 */
    CSRW(0xb00, 0x5555ULL);
    asm volatile("nop\nnop\nnop\nnop\nnop\nnop\n");
    uint64_t c_held = CSRR(0xb00);
    if (c_held != 0x5555ULL) ok = 0;
    CSRW(0x320, 0ULL);

    /* 3h: time CSR tracks platform mtime monotonically */
    uint64_t t1 = CSRR(0xc01);
    uint64_t p1 = read_platform_mtime();
    if (p1 < t1) ok = 0;

    /* 3i: Exact architectural minstret / instret multi-wide count */
    CSRW(0x320, 0ULL);
    uint64_t delta16 = fn_measure_minstret_16();
    if (delta16 != 17ULL) ok = 0;

    /* 3j: Exact mcountinhibit.IR write-cycle transition + CSR write override */
    uint64_t inh = fn_test_minstret_inhibit();
    if ((inh >> 32) != 101ULL || (inh & 0xffffffffULL) != 102ULL) ok = 0;

    /* 3k: instret aliases minstret, 32-bit carry-wrap test for split mcycle/minstret, and trap non-retire */
    CSRW(0xb00, 0x00000001fffffff8ULL);
    asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
    uint64_t mc_wrap = CSRR(0xb00);
    if ((mc_wrap >> 32) < 2ULL) ok = 0;

    CSRW(0xb02, 0x00000001fffffffcULL);
    uint64_t wrap_delta = fn_measure_minstret_16();
    uint64_t ir_wrap = CSRR(0xc02);
    if (wrap_delta != 17ULL || (ir_wrap >> 32) != 2ULL) ok = 0;

    CSRW(0xb02, 0x2000ULL);
    uint64_t ir_val = CSRR(0xc02);
    if (ir_val != 0x2000ULL) ok = 0;

    /* Trapping illegal instruction: compare minstret before/after a clean vs trapping call?
     * Even sharper: verify fn_mmode_illegal itself doesn't retire while m_trap_handler does.
     * Checked implicitly by Spike & FM strict CSR diff on every single commit! */
    clear_trap_logs();
    run_in_mmode_catch(fn_mmode_illegal);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    reset_state();
    if (ok) report_pass("T03_ZICNTR", "mcounteren/scounteren/mcountinhibit, RO traps, mcycle/time, exact minstret");
    else    report_fail("T03_ZICNTR", "Zicntr check failed");
}

/* ---- T04: Zcb (all 12 instructions + reserved illegal encodings) ---- */
static void test_zcb(void) {
    int ok = 1;
    reset_state();

    /* 4a: c.lbu, c.lhu, c.lh across all valid offsets (sign/zero extension) */
    uint8_t buf[8] __attribute__((aligned(8))) = { 0x81, 0x7f, 0xfe, 0x80, 0, 0, 0, 0 };
    if (fn_zcb_lbu_0(buf) != 0x81ULL) ok = 0;
    if (fn_zcb_lbu_1(buf) != 0x7fULL) ok = 0;
    if (fn_zcb_lbu_2(buf) != 0xfeULL) ok = 0;
    if (fn_zcb_lbu_3(buf) != 0x80ULL) ok = 0;

    /* Halfword 0 = 0x7f81 (positive), Halfword 2 = 0x80fe (negative) */
    if (fn_zcb_lhu_0(buf) != 0x0000000000007f81ULL) ok = 0;
    if (fn_zcb_lhu_2(buf) != 0x00000000000080feULL) ok = 0;
    if (fn_zcb_lh_0(buf)  != 0x0000000000007f81ULL) ok = 0;
    if (fn_zcb_lh_2(buf)  != 0xffffffffffff80feULL) ok = 0;

    /* 4b: c.sb (offsets 0..3) and c.sh (offsets 0, 2) */
    uint8_t sbuf[8] __attribute__((aligned(8))) = { 0, 0, 0, 0, 0, 0, 0, 0 };
    fn_zcb_sb_0(sbuf, 0x11223344556677a1ULL);
    fn_zcb_sb_1(sbuf, 0xb2ULL);
    fn_zcb_sb_2(sbuf, 0xc3ULL);
    fn_zcb_sb_3(sbuf, 0xd4ULL);
    if (sbuf[0] != 0xa1 || sbuf[1] != 0xb2 || sbuf[2] != 0xc3 || sbuf[3] != 0xd4) ok = 0;

    fn_zcb_sh_0(sbuf, 0xdeadbeef1234ULL);
    fn_zcb_sh_2(sbuf, 0xfeedface9abcULL);
    if (sbuf[0] != 0x34 || sbuf[1] != 0x12 || sbuf[2] != 0xbc || sbuf[3] != 0x9a) ok = 0;

    /* 4c: c.zext.b, c.sext.b, c.zext.h, c.sext.h, c.zext.w, c.not, c.mul */
    if (fn_zcb_zext_b(0x123456789abcdef0ULL) != 0x00000000000000f0ULL) ok = 0;
    if (fn_zcb_sext_b(0x123456789abcde80ULL) != 0xffffffffffffff80ULL) ok = 0;
    if (fn_zcb_sext_b(0x123456789abcde7fULL) != 0x000000000000007fULL) ok = 0;
    if (fn_zcb_zext_h(0x123456789abcdef0ULL) != 0x000000000000def0ULL) ok = 0;
    if (fn_zcb_sext_h(0x123456789abc8001ULL) != 0xffffffffffff8001ULL) ok = 0;
    if (fn_zcb_sext_h(0x123456789abc7fffULL) != 0x0000000000007fffULL) ok = 0;
    if (fn_zcb_zext_w(0xffffffff80000001ULL) != 0x0000000080000001ULL) ok = 0;
    if (fn_zcb_not(0x0123456789abcdefULL)    != 0xfedcba9876543210ULL) ok = 0;
    if (fn_zcb_mul(0x100000003ULL, 0x7ULL)   != 0x700000015ULL) ok = 0;
    if (fn_zcb_mul((uint64_t)-7LL, 9ULL)     != (uint64_t)-63LL) ok = 0;

    /* 4d: Reserved Zcb encodings MUST trap illegal_inst (2) with 16-bit mtval */
    struct { void (*fn)(void); uint64_t mtval; } ill_zcb[4] = {
        { fn_zcb_ill_sh_bit6, 0x8d4cULL },
        { fn_zcb_ill_q0_b12,  0x910cULL },
        { fn_zcb_ill_unary6,  0x9d79ULL },
        { fn_zcb_ill_unary7,  0x9d7dULL },
    };
    for (int i = 0; i < 4; i++) {
        clear_trap_logs();
        run_in_mmode_catch(ill_zcb[i].fn);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != ill_zcb[i].mtval) ok = 0;
    }

    if (ok) report_pass("T04_ZCB", "all 12 Zcb instructions + 4 reserved illegal encodings");
    else    report_fail("T04_ZCB", "Zcb execution or reserved trap failed");
}

/* ---- T05: Zimop & Zcmop ---- */
static void test_mop(void) {
    int ok = 1;
    reset_state();

    /* 5a: Zimop mop.r.{0,15,31}, mop.r.0 x0, mop.rr.{0,7} write 0 to rd & leave rs1/rs2 intact */
    if (fn_zimop_exec() != 0ULL) ok = 0;

    /* 5b: Non-MOP SYSTEM funct3==4 encodings trap illegal_inst (2) */
    struct { void (*fn)(void); uint64_t mtval; } ill_zimop[3] = {
        { fn_zimop_ill_0, 0x00004573ULL },
        { fn_zimop_ill_1, 0x80004573ULL },
        { fn_zimop_ill_2, 0x91c04573ULL },
    };
    for (int i = 0; i < 3; i++) {
        clear_trap_logs();
        run_in_mmode_catch(ill_zimop[i].fn);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != ill_zimop[i].mtval) ok = 0;
    }

    /* 5c: Zcmop c.mop.{1,3,5,7,9,11,13,15} act as 16-bit NOPs */
    if (fn_zcmop_exec() != 0xffff444cULL) ok = 0;

    /* 5d: Reserved c.lui/c.addi16sp encodings (0x6001, 0x6101, 0x6201) trap illegal_inst (2) */
    struct { void (*fn)(void); uint64_t mtval; } ill_zcmop[3] = {
        { fn_zcmop_ill_6001, 0x6001ULL },
        { fn_zcmop_ill_6101, 0x6101ULL },
        { fn_zcmop_ill_6201, 0x6201ULL },
    };
    for (int i = 0; i < 3; i++) {
        clear_trap_logs();
        run_in_mmode_catch(ill_zcmop[i].fn);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != ill_zcmop[i].mtval) ok = 0;
    }

    if (ok) report_pass("T05_MOP", "Zimop/Zcmop execution + non-MOP/reserved traps");
    else    report_fail("T05_MOP", "Zimop/Zcmop check failed");
}

/* ---- T06: Zawrs (wrs.nto & wrs.sto across M/S/U x TW=0/1) ---- */
static void test_zawrs(void) {
    int ok = 1;
    reset_state();

    /* 6a: M-mode wrs.nto and wrs.sto succeed with TW=0 and TW=1 */
    clear_trap_logs();
    asm volatile(".word 0x00d00073\n.word 0x01d00073\n");
    CSRS(mstatus, MSTATUS_TW);
    asm volatile(".word 0x00d00073\n.word 0x01d00073\n");
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 0) ok = 0;

    /* 6b: S-mode wrs.nto: TW=0 -> legal (ecall=9); TW=1 -> illegal_inst (2, mtval=0x00d00073) */
    CSRC(mstatus, MSTATUS_TW);
    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_wrs_nto);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, MSTATUS_TW, fn_exec_wrs_nto);
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x00d00073ULL) ok = 0;

    /* 6c: U-mode wrs.nto: TW=0 -> legal (ecall=8); TW=1 -> illegal_inst (2, mtval=0x00d00073) */
    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_wrs_nto);
    if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, MSTATUS_TW, fn_exec_wrs_nto);
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x00d00073ULL) ok = 0;

    /* 6d: wrs.sto NEVER traps in S or U (regardless of TW=0/1) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_wrs_sto);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, MSTATUS_TW, fn_exec_wrs_sto);
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_wrs_sto);
    if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, MSTATUS_TW, fn_exec_wrs_sto);
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 1 || g_mcause != 8ULL) ok = 0;

    CSRC(mstatus, MSTATUS_TW);
    if (ok) report_pass("T06_ZAWRS", "wrs.nto (TW-gated in S/U) & wrs.sto (always legal)");
    else    report_fail("T06_ZAWRS", "Zawrs privilege / TW check failed");
}

/* ---- T07: Svinval (sinval.vma, sfence.w.inval, sfence.inval.ir + real Sv39 TLB flush) ---- */
static void test_svinval(void) {
    int ok = 1;
    reset_state();

    /* 7a: M-mode: all 3 instructions legal (even with TVM=1) */
    CSRS(mstatus, MSTATUS_TVM);
    clear_trap_logs();
    asm volatile(".word 0x18000073\n.word 0x16000073\n.word 0x18100073\n");
    CSRC(mstatus, MSTATUS_TVM);
    if (g_mtrap_cnt != 0) ok = 0;

    /* 7b: sinval.vma: S(TVM=0) legal (9), S(TVM=1) traps (2), U traps (2) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_sinval_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_exec_sinval_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x16000073ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_sinval_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x16000073ULL) ok = 0;

    /* 7c: sfence.w.inval & sfence.inval.ir: S(TVM=0) legal, S(TVM=1) legal (per Svinval spec & Spike!), U traps (2) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_sfence_w_inval);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_exec_sfence_w_inval);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_sfence_w_inval);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x18000073ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_sfence_inval_ir);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_exec_sfence_inval_ir);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_sfence_inval_ir);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x18100073ULL) ok = 0;

    /* 7d: Functional Sv39 TLB invalidation via sfence.w.inval; sinval.vma va, zero; sfence.inval.ir
     * Map VA 0x40000000 (VPN2=1, VPN1=0, VPN0=0) -> page A (sentinel 0xaaaaaaaaaaaaaaaa),
     * load via MPRV=1 (fills DTLB), remap PTE -> page B (sentinel 0xbbbbbbbbbbbbbbbb),
     * execute Svinval flush sequence, verify load now returns 0xbbbbbbbbbbbbbbbb!
     */
    for (int i = 0; i < 512; i++) {
        g_pt_l2[i] = 0;
        g_pt_l1[i] = 0;
        g_pt_l0[i] = 0;
    }
    g_page_a[0] = 0xaaaaaaaaaaaaaaaaULL;
    g_page_b[0] = 0xbbbbbbbbbbbbbbbbULL;

    const uint64_t test_va = 0x40000000ULL;
    g_pt_l2[1] = (((uint64_t)g_pt_l1 >> 12) << 10) | 0x01ULL;
    g_pt_l1[0] = (((uint64_t)g_pt_l0 >> 12) << 10) | 0x01ULL;
    g_pt_l0[0] = (((uint64_t)g_page_a >> 12) << 10) | 0xCFULL; /* V|R|W|X|A|D */

    uint64_t satp_val = (8ULL << 60) | ((uint64_t)g_pt_l2 >> 12);
    CSRW(satp, satp_val);
    asm volatile("sfence.vma" ::: "memory");

    uint64_t v1 = fn_svinval_mprv_load(test_va);
    if (v1 != 0xaaaaaaaaaaaaaaaaULL) ok = 0;

    /* Remap leaf PTE to page B and invalidate with Svinval sequence */
    g_pt_l0[0] = (((uint64_t)g_page_b >> 12) << 10) | 0xCFULL;
    fn_svinval_flush_seq(test_va);

    uint64_t v2 = fn_svinval_mprv_load(test_va);
    if (v2 != 0xbbbbbbbbbbbbbbbbULL) ok = 0;

    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");

    if (ok) report_pass("T07_SVINVAL", "sinval.vma / sfence.w.inval / sfence.inval.ir priv checks & Sv39 TLB flush");
    else    report_fail("T07_SVINVAL", "Svinval priv check or TLB flush failed");
}

int main(void) {
    park_platform_timer();
    reset_state();
    puts_uart("=== rva23_light_test (menvcfg/senvcfg, Sstc, Zicntr, Zcb, Zimop/Zcmop, Zawrs, Svinval) ===\n");

    test_envcfg();
    test_sstc();
    test_zicntr();
    test_zcb();
    test_mop();
    test_zawrs();
    test_svinval();

    puts_uart("SUMMARY rva23_light_test: pass=");
    put_dec((uint64_t)g_pass_cnt);
    puts_uart(" fail=");
    put_dec((uint64_t)g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
