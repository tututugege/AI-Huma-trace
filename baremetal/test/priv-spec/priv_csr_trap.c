#include "priv_common.h"

extern void m_trap_handler(void);
extern void s_trap_handler(void);
extern void run_in_mode(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(void));
extern void run_in_mode_via_sret(uint64_t spp, void (*fn)(void), void (*mepc_trap_pad)(void));
extern void run_in_mmode_catch(void (*fn)(void));
extern void run_in_mmode_catch_arg(void (*fn)(void), uint64_t arg);

extern void fn_read_mscratch(void);
extern void fn_write_mscratch(void);
extern void fn_read_sscratch(void);
extern void fn_read_satp(void);
extern void fn_write_satp_zero(void);
extern void fn_write_mhartid(void);
extern void fn_csrrs_mhartid(void);
extern void fn_exec_mret(void);
extern void fn_exec_sret(void);
extern void fn_d05_leak_landing(void);
extern void fn_d05_legal_u_landing(void);
extern void fn_just_ecall(void);
extern void fn_mmode_sret(void);
extern void fn_sfence_vma(void);
extern void fn_mmode_illegal(void);
extern void fn_mmode_ecall(void);
extern void fn_smode_wait_irq(void);
extern uint64_t fn_rvc_2b_jump(void);
extern void fn_d06_mprv_load(void);
extern void fn_write_mvendorid(void);
extern void fn_write_marchid(void);
extern void fn_write_mimpid(void);
extern void fn_write_mconfigptr(void);
extern void fn_read_mvendorid_lower(void);
extern void fn_read_mconfigptr_lower(void);
extern void fn_exec_wfi(void);

extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval, g_mstatus_trap;
extern volatile uint64_t g_strap_cnt, g_scause, g_sepc, g_stval, g_sstatus_trap;
extern volatile uint64_t g_d05_leaked;

/* 4KiB-aligned Sv39 root & L1 page tables for D06 / D22 */
static uint64_t g_sv39_l2[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static uint64_t g_sv39_l1[512] __attribute__((section(".sv39_pt"), aligned(4096)));
static volatile uint64_t g_d06_probe_word = 0xdeadbeefcafebabeULL;
static volatile uint64_t g_d23_lrsc_word = 0x1122334455667788ULL;

static void clear_trap_logs(void) {
    g_mtrap_cnt = 0; g_mcause = ~0ULL; g_mepc = 0; g_mtval = 0; g_mstatus_trap = 0;
    g_strap_cnt = 0; g_scause = ~0ULL; g_sepc = 0; g_stval = 0; g_sstatus_trap = 0;
    g_d05_leaked = 0;
}

static void reset_handlers_and_deleg(void) {
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");
    CSRW(mtvec, (uint64_t)m_trap_handler);
    CSRW(stvec, (uint64_t)s_trap_handler);
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE | MSTATUS_MPRV | MSTATUS_TVM | MSTATUS_TW | MSTATUS_TSR);
}

/* ---- D01: CSR privilege check + TVM satp check ---- */
static void test_d01(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 1a: S-mode reading M-only CSR mscratch -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_mscratch);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 1b: S-mode writing M-only CSR mscratch -> illegal_inst (2) */
    clear_trap_logs();
    CSRW(mscratch, 0xaaaa5555ULL);
    run_in_mode(1, 0, fn_write_mscratch);
    if (g_mtrap_cnt != 1 || g_mcause != 2 || CSRR(mscratch) != 0xaaaa5555ULL) ok = 0;

    /* 1c: U-mode reading S-only CSR sscratch -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(0, 0, fn_read_sscratch);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 1d: S-mode reading satp with mstatus.TVM=1 -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_read_satp);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 1e: S-mode writing satp with mstatus.TVM=1 -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_write_satp_zero);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 1f: S-mode reading/writing satp with TVM=0 -> allowed (reaches S-ecall = 9) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_satp);
    if (g_mtrap_cnt != 1 || g_mcause != 9) ok = 0;

    if (ok) report_pass("D01", "CSR priv & TVM satp trap");
    else    report_fail("D01", "CSR priv or TVM satp check failed");
}

/* ---- D02: Read-only CSR (csr[11:10]==2'b11, e.g. mhartid) write traps ---- */
static void test_d02(void) {
    int ok = 1;
    reset_handlers_and_deleg();
    uint64_t orig = CSRR(mhartid);

    clear_trap_logs();
    run_in_mmode_catch(fn_write_mhartid);
    if (g_mtrap_cnt != 1 || g_mcause != 2 || CSRR(mhartid) != orig) ok = 0;

    clear_trap_logs();
    run_in_mmode_catch(fn_csrrs_mhartid);
    if (g_mtrap_cnt != 1 || g_mcause != 2 || CSRR(mhartid) != orig) ok = 0;

    if (ok) report_pass("D02", "RO CSR write (mhartid) traps illegal_inst");
    else    report_fail("D02", "RO CSR write did not trap or modified mhartid");
}

/* ---- D03: misa write cannot corrupt MXL/I/S/U or set unsupported bits ---- */
static void test_d03(void) {
    reset_handlers_and_deleg();
    uint64_t misa_init = CSRR(misa);
    uint64_t after0 = 0, after1 = 0;
    asm volatile(
        ".option push\n"
        ".option norvc\n"
        ".balign 4\n"
        "csrw misa, zero\n"
        "csrr %0, misa\n"
        "li t0, -1\n"
        "csrw misa, t0\n"
        "csrr %1, misa\n"
        "csrw misa, %2\n"
        ".option pop\n"
        : "=&r"(after0), "=&r"(after1)
        : "r"(misa_init)
        : "t0"
    );
    /* Mandatory non-corruptible bits: MXL=2[63:62], U(20), S(18), I(8) = 0x8000000000140100 */
    const uint64_t must_keep = 0x8000000000140100ULL;
    const uint64_t must_keep_mask = 0xc000000000140100ULL;
    int ok = ((after0 & must_keep_mask) == must_keep) && ((after1 & ~misa_init) == 0ULL);
    if (ok) report_pass("D03", "misa MXL/I/S/U preserved & reserved bits zero");
    else    report_fail("D03", "misa corrupted by software write");
}

/* ---- D04: mepc / sepc bit 0 hardwired 0 (RVC=1) ---- */
static void test_d04(void) {
    reset_handlers_and_deleg();
    CSRW(mepc, 0x80001233ULL);
    uint64_t me = CSRR(mepc);
    CSRW(sepc, 0x80005679ULL);
    uint64_t se = CSRR(sepc);
    int ok = (me == 0x80001232ULL) && (se == 0x80005678ULL);
    if (ok) report_pass("D04", "mepc/sepc bit0 hardwired 0");
    else    report_fail("D04", "mepc/sepc bit0 not cleared");
}

/* ---- D05: MRET/SRET privilege & TSR ---- */
static void test_d05(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 5a: S-mode MRET -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode_via_sret(1, fn_exec_mret, fn_d05_leak_landing);
    if (g_d05_leaked || g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 5b: U-mode MRET -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode_via_sret(0, fn_exec_mret, fn_d05_leak_landing);
    if (g_d05_leaked || g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 5c: U-mode SRET -> illegal_inst (2) */
    clear_trap_logs();
    CSRW(sepc, (uint64_t)fn_d05_leak_landing);
    CSRS(mstatus, MSTATUS_SPP);
    run_in_mode(0, 0, fn_exec_sret);
    if (g_d05_leaked || g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 5d: S-mode SRET with mstatus.TSR=1 -> illegal_inst (2) */
    clear_trap_logs();
    CSRW(sepc, (uint64_t)fn_d05_leak_landing);
    CSRS(mstatus, MSTATUS_SPP);
    run_in_mode(1, MSTATUS_TSR, fn_exec_sret);
    if (g_d05_leaked || g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 5e: S-mode SRET with TSR=0 -> legal return to U (SPP=0 -> U-ecall = 8) */
    clear_trap_logs();
    CSRW(sepc, (uint64_t)fn_d05_legal_u_landing);
    CSRC(mstatus, MSTATUS_SPP);
    run_in_mode(1, 0, fn_exec_sret);
    if (g_mtrap_cnt != 1 || g_mcause != 8) ok = 0;

    if (ok) report_pass("D05", "MRET/SRET priv & TSR enforced");
    else    report_fail("D05", "MRET/SRET priv or TSR violation");
}

/* ---- D06: MRET/SRET clears MPRV + Sv39 MPRV check ---- */
static void test_d06(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 6a: MRET to S with MPRV=1 -> MPRV must be cleared to 0 */
    clear_trap_logs();
    run_in_mode(1, MSTATUS_MPRV, fn_just_ecall);
    if (g_mcause != 9 || (g_mstatus_trap & MSTATUS_MPRV) != 0) ok = 0;

    /* 6b: MRET to U with MPRV=1 -> MPRV must be cleared to 0 */
    clear_trap_logs();
    run_in_mode(0, MSTATUS_MPRV, fn_just_ecall);
    if (g_mcause != 8 || (g_mstatus_trap & MSTATUS_MPRV) != 0) ok = 0;

    /* 6c: MRET to M with MPRV=1 -> MPRV stays 1 */
    uint64_t mprv_after_mret_m = 0;
    asm volatile(
        "la t0, 1f\n"
        "csrw mepc, t0\n"
        "csrr t0, mstatus\n"
        "li t1, (3 << 11) | (1 << 17)\n"
        "or t0, t0, t1\n"
        "csrw mstatus, t0\n"
        "mret\n"
        "1:\n"
        "csrr %0, mstatus\n"
        "li t1, (1 << 17)\n"
        "csrc mstatus, t1\n"
        : "=r"(mprv_after_mret_m)
        :
        : "t0", "t1"
    );
    if ((mprv_after_mret_m & MSTATUS_MPRV) == 0) ok = 0;

    /* 6d: SRET from M with MPRV=1, SPP=S -> MPRV must be cleared to 0 */
    clear_trap_logs();
    CSRW(sepc, (uint64_t)fn_just_ecall);
    CSRS(mstatus, MSTATUS_SPP | MSTATUS_MPRV);
    run_in_mmode_catch(fn_mmode_sret);
    if (g_mcause != 9 || (g_mstatus_trap & MSTATUS_MPRV) != 0) ok = 0;

    /* 6e: Sv39 MMU MPRV=1 in M-mode with MPP=U faults on U=0 gigapage, MPP=S succeeds */
    for (int i = 0; i < 512; i++) g_sv39_l2[i] = 0;
    /* L2[2] maps 0x80000000..0xbfffffff (1GiB gigapage): V|R|W|X|A|D (U=0!) */
    g_sv39_l2[2] = ((0x80000000ULL >> 12) << 10) | 0xCFULL;
    uint64_t satp_val = (8ULL << 60) | (((uint64_t)g_sv39_l2) >> 12);
    CSRW(satp, satp_val);
    asm volatile("sfence.vma" ::: "memory");

    /* MPP=U(0), MPRV=1 -> load from U=0 page must Load Page Fault (13) */
    clear_trap_logs();
    asm volatile(
        "mv a1, %0\n"
        "li a2, 0\n"
        "la a0, fn_d06_mprv_load\n"
        "call run_in_mmode_catch\n"
        :: "r"(&g_d06_probe_word)
        : "a0", "a1", "a2", "ra", "t0", "t1", "t2", "memory"
    );
    if (g_mtrap_cnt != 1 || g_mcause != 13) ok = 0;

    /* MPP=S(1), MPRV=1 -> load from U=0 page must succeed (no fault) */
    clear_trap_logs();
    asm volatile(
        "mv a1, %0\n"
        "li a2, 1\n"
        "la a0, fn_d06_mprv_load\n"
        "call run_in_mmode_catch\n"
        :: "r"(&g_d06_probe_word)
        : "a0", "a1", "a2", "ra", "t0", "t1", "t2", "memory"
    );
    if (g_mtrap_cnt != 0) ok = 0;

    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");

    if (ok) report_pass("D06", "MRET/SRET clears MPRV & Sv39 MPRV gated");
    else    report_fail("D06", "MPRV not cleared on MRET/SRET or MMU mismatch");
}

/* ---- D07: SFENCE.VMA in U-mode and S-mode with TVM=1 ---- */
static void test_d07(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 7a: U-mode sfence.vma -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(0, 0, fn_sfence_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 7b: S-mode sfence.vma with TVM=1 -> illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(1, MSTATUS_TVM, fn_sfence_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 2) ok = 0;

    /* 7c: S-mode sfence.vma with TVM=0 -> legal (reaches S-ecall = 9) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_sfence_vma);
    if (g_mtrap_cnt != 1 || g_mcause != 9) ok = 0;

    if (ok) report_pass("D07", "SFENCE.VMA priv & TVM enforced");
    else    report_fail("D07", "SFENCE.VMA priv or TVM check failed");
}

/* ---- D08: RVC=1 2-byte aligned jump does not trap ---- */
static void test_d08(void) {
    reset_handlers_and_deleg();
    clear_trap_logs();
    uint64_t r = fn_rvc_2b_jump();
    if (r == 0x2b && g_mtrap_cnt == 0) report_pass("D08", "RVC=1 2B-aligned jump succeeds");
    else                               report_fail("D08", "RVC=1 2B-aligned jump failed");
}

/* ---- D10: medeleg WARL mask (Spike gold = 0xb3fe, bit 11/0/reserved = 0) ---- */
static void test_d10(void) {
    reset_handlers_and_deleg();
    CSRW(medeleg, ~0ULL);
    uint64_t med = CSRR(medeleg);
    CSRW(medeleg, 0ULL);
    if (med == 0x000000000000b3feULL) report_pass("D10", "medeleg WARL mask == 0xb3fe");
    else                              report_fail("D10", "medeleg mask mismatch (bit11/reserved writable)");
}

/* ---- D11: mip RO bits (MSIP=3, MTIP=7, MEIP=11) not software-writable ---- */
static void test_d11(void) {
    reset_handlers_and_deleg();
    park_platform_timer();
    CSRW(mip, 0ULL);
    CSRW(mip, IRQ_MSIP | IRQ_MTIP | IRQ_MEIP);
    uint64_t ro_read = CSRR(mip) & (IRQ_MSIP | IRQ_MTIP | IRQ_MEIP);
    CSRW(mip, IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    uint64_t sw_read = CSRR(mip) & (IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mip, 0ULL);
    if (ro_read == 0ULL && sw_read == 0x222ULL) report_pass("D11", "mip RO bits ignore SW write, 0x222 writable");
    else                                        report_fail("D11", "mip RO bits (MSIP/MTIP/MEIP) writable by SW");
}

/* ---- D13: mstatus.SD read-only derived from FS==Dirty (+ INFO XS RO check) ---- */
static void test_d13(void) {
    int ok = 1;
    reset_handlers_and_deleg();
    uint64_t base = CSRR(mstatus) & ~(MSTATUS_FS_MASK | MSTATUS_XS_MASK | MSTATUS_SD);

    /* FS=0, attempt SD=1 -> SD must be 0 */
    CSRW(mstatus, base | MSTATUS_SD);
    if ((CSRR(mstatus) & MSTATUS_SD) != 0) ok = 0;

    /* FS=3 (Dirty), write SD=0 -> SD must be 1 */
    CSRW(mstatus, base | (3ULL << MSTATUS_FS_SHIFT));
    if ((CSRR(mstatus) & MSTATUS_SD) == 0) ok = 0;

    /* FS=1 (Initial), attempt SD=1 -> SD must be 0 */
    CSRW(mstatus, base | (1ULL << MSTATUS_FS_SHIFT) | MSTATUS_SD);
    if ((CSRR(mstatus) & MSTATUS_SD) != 0) ok = 0;

    /* Check XS RO status as diagnostic info for Wave 2 */
    CSRW(mstatus, base | MSTATUS_XS_MASK);
    uint64_t xs_val = (CSRR(mstatus) >> MSTATUS_XS_SHIFT) & 3ULL;
    CSRW(mstatus, base);

    if (ok) {
        if (xs_val == 0) report_pass("D13", "mstatus.SD derived from FS (XS=0 RO)");
        else             report_pass("D13", "mstatus.SD derived from FS (NOTE: XS writable, Wave2 strip XS)");
    } else {
        report_fail("D13", "mstatus.SD derivation broken");
    }
}

/* ---- D14: mstatus.MPP = 2'b10 WARL legalizes to U(0) ---- */
static void test_d14(void) {
    int ok = 1;
    reset_handlers_and_deleg();
    uint64_t base = CSRR(mstatus) & ~MSTATUS_MPP_MASK;
    uint64_t priors[3] = {3, 1, 0};
    for (int i = 0; i < 3; i++) {
        CSRW(mstatus, base | (priors[i] << MSTATUS_MPP_SHIFT));
        CSRW(mstatus, base | (2ULL << MSTATUS_MPP_SHIFT));
        uint64_t got = (CSRR(mstatus) >> MSTATUS_MPP_SHIFT) & 3ULL;
        if (got != 0ULL) ok = 0;
    }
    CSRW(mstatus, base);
    if (ok) report_pass("D14", "mstatus.MPP=2'b10 WARL -> 2'b00 (U)");
    else    report_fail("D14", "mstatus.MPP accepted reserved 2'b10");
}

/* ---- D15: mtvec / stvec MODE=2/3 WARL (Spike gold: val & ~2) ---- */
static void test_d15(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    CSRW(mtvec, 0x80004560ULL | 2ULL);
    if (CSRR(mtvec) != 0x80004560ULL) ok = 0;
    CSRW(mtvec, 0x80007890ULL | 3ULL);
    if (CSRR(mtvec) != 0x80007891ULL) ok = 0;

    CSRW(stvec, 0x8000abc0ULL | 2ULL);
    if (CSRR(stvec) != 0x8000abc0ULL) ok = 0;
    CSRW(stvec, 0x8000def0ULL | 3ULL);
    if (CSRR(stvec) != 0x8000def1ULL) ok = 0;

    reset_handlers_and_deleg();
    if (ok) report_pass("D15", "mtvec/stvec MODE=2->0, MODE=3->1, base preserved");
    else    report_fail("D15", "mtvec/stvec MODE=2/3 not legalized");
}

/* ---- D16: Undelegated S-level IRQs (mideleg=0) must trap to M-mode ---- */
static volatile uint64_t g_d16_irq_bit = 0;
static void fn_d16_raise_and_wait(void) {
    CSRS(mip, g_d16_irq_bit);
    CSRS(mstatus, MSTATUS_MIE);
    for (volatile int i = 0; i < 64; i++) { asm volatile("nop"); }
    CSRC(mstatus, MSTATUS_MIE);
    CSRC(mip, g_d16_irq_bit);
}

static void test_d16(void) {
    int ok = 1;
    const uint64_t bits[3]   = { IRQ_SSIP, IRQ_STIP, IRQ_SEIP };
    const uint64_t causes[3] = { 1, 5, 9 };
    for (int i = 0; i < 3; i++) {
        reset_handlers_and_deleg();
        clear_trap_logs();
        CSRW(mideleg, 0ULL);
        CSRW(mie, bits[i]);
        g_d16_irq_bit = bits[i];
        run_in_mmode_catch(fn_d16_raise_and_wait);
        CSRC(mip, bits[i]);
        CSRW(mie, 0ULL);
        if (g_mtrap_cnt != 1 || g_strap_cnt != 0 || g_mcause != (CAUSE_IRQ_BIT | causes[i])) {
            ok = 0;
        }
    }
    if (ok) report_pass("D16", "undelegated SSIP/STIP/SEIP trapped to M-mode");
    else    report_fail("D16", "undelegated S-level IRQ missed or misrouted");
}

/* ---- D17: Strict interrupt priority (SEI > SSI > STI in pure-CSR S-mode) ---- */
static void test_d17(void) {
    int ok = 1;

    /* 17a: SSIP + STIP simultaneously pending -> SSI(1) MUST beat STI(5)! */
    reset_handlers_and_deleg();
    clear_trap_logs();
    CSRW(mideleg, IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mie,     IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mip,     IRQ_SSIP | IRQ_STIP);
    run_in_mode(1, 0, fn_smode_wait_irq);
    if (g_strap_cnt != 1 || g_scause != (CAUSE_IRQ_BIT | 1ULL)) ok = 0;

    /* 17b: SEIP + SSIP + STIP simultaneously pending -> SEI(9) MUST beat SSI(1) & STI(5)! */
    reset_handlers_and_deleg();
    clear_trap_logs();
    CSRW(mideleg, IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mie,     IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mip,     IRQ_SEIP | IRQ_SSIP | IRQ_STIP);
    run_in_mode(1, 0, fn_smode_wait_irq);
    if (g_strap_cnt != 1 || g_scause != (CAUSE_IRQ_BIT | 9ULL)) ok = 0;

    /* 17c: STIP alone -> STI(5) */
    reset_handlers_and_deleg();
    clear_trap_logs();
    CSRW(mideleg, IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mie,     IRQ_SSIP | IRQ_STIP | IRQ_SEIP);
    CSRW(mip,     IRQ_STIP);
    run_in_mode(1, 0, fn_smode_wait_irq);
    if (g_strap_cnt != 1 || g_scause != (CAUSE_IRQ_BIT | 5ULL)) ok = 0;

    reset_handlers_and_deleg();
    if (ok) report_pass("D17", "IRQ priority SEI(9) > SSI(1) > STI(5) verified");
    else    report_fail("D17", "IRQ priority order wrong (e.g. STI beat SSI)");
}

/* ---- D18: M-mode ECALL always mcause=11 regardless of medeleg[8] ---- */
static void test_d18(void) {
    reset_handlers_and_deleg();
    clear_trap_logs();
    CSRW(medeleg, 1ULL << 8); /* delegate U-ecall */
    run_in_mmode_catch(fn_mmode_ecall);
    CSRW(medeleg, 0ULL);
    if (g_mtrap_cnt == 1 && g_strap_cnt == 0 && g_mcause == 11ULL) {
        report_pass("D18", "M-ecall mcause=11 unaffected by medeleg[8]");
    } else {
        report_fail("D18", "M-ecall wrong mcause or delegated when medeleg[8]=1");
    }
}

/* ---- D19: M-mode synchronous exception NEVER delegated to S-mode ---- */
static void test_d19(void) {
    reset_handlers_and_deleg();
    clear_trap_logs();
    CSRW(medeleg, 1ULL << 2); /* delegate illegal_inst; keep S-ecall(9)=0 for recovery */
    run_in_mmode_catch(fn_mmode_illegal);
    CSRW(medeleg, 0ULL);
    if (g_mtrap_cnt == 1 && g_strap_cnt == 0 && g_mcause == 2ULL) {
        report_pass("D19", "M-mode illegal_inst stayed in M-mode despite medeleg[2]=1");
    } else {
        report_fail("D19", "M-mode sync exception wrongly delegated to S-mode");
    }
}

/* ---- D20: Mandatory RO-0 Machine Info CSRs (mvendorid/marchid/mimpid/mconfigptr) ---- */
static void test_d20(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 20a: M-mode reads succeed (AI-Huma returns 0 for all 4; Spike reports marchid=5) */
    uint64_t v_vendor = CSRR(0xf11);
    uint64_t v_arch   = CSRR(0xf12);
    uint64_t v_imp    = CSRR(0xf13);
    uint64_t v_cfg    = CSRR(0xf15);
#ifdef TARGET_SPIKE
    if (v_vendor != 0 || v_arch != 5 || v_imp != 0 || v_cfg != 0) ok = 0;
#else
    if (v_vendor != 0 || v_arch != 0 || v_imp != 0 || v_cfg != 0) ok = 0;
#endif

    /* 20b: M-mode writes to all 4 RO CSRs trap illegal_inst (2) */
    void (*wr_fns[4])(void) = {
        fn_write_mvendorid, fn_write_marchid, fn_write_mimpid, fn_write_mconfigptr
    };
    for (int i = 0; i < 4; i++) {
        clear_trap_logs();
        run_in_mmode_catch(wr_fns[i]);
        if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;
    }

    /* 20c: S-mode & U-mode reads trap illegal_inst (2) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_read_mvendorid_lower);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    clear_trap_logs();
    run_in_mode(0, 0, fn_read_mconfigptr_lower);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL) ok = 0;

    if (ok) report_pass("D20", "mvendorid/marchid/mimpid/mconfigptr RO-0 + priv/write traps");
    else    report_fail("D20", "Machine Info CSRs read/write/priv behavior broken");
}

/* ---- D21: WFI privilege & mstatus.TW=1 check ---- */
static void test_d21(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    /* 21a: M-mode WFI with TW=0 and TW=1 both succeed (no trap) */
    clear_trap_logs();
    asm volatile("wfi");
    CSRS(mstatus, MSTATUS_TW);
    asm volatile("wfi");
    CSRC(mstatus, MSTATUS_TW);
    if (g_mtrap_cnt != 0) ok = 0;

    /* 21b: S-mode WFI with TW=0 succeeds (reaches ecall -> mcause=9) */
    clear_trap_logs();
    run_in_mode(1, 0, fn_exec_wfi);
    if (g_mtrap_cnt != 1 || g_mcause != 9ULL) ok = 0;

    /* 21c: S-mode WFI with TW=1 traps illegal_inst (mcause=2, mtval=0x10500073) */
    clear_trap_logs();
    run_in_mode(1, MSTATUS_TW, fn_exec_wfi);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x10500073ULL) ok = 0;

    /* 21d: U-mode WFI with TW=0 traps illegal_inst (mcause=2, mtval=0x10500073) */
    clear_trap_logs();
    run_in_mode(0, 0, fn_exec_wfi);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x10500073ULL) ok = 0;

    /* 21e: U-mode WFI with TW=1 traps illegal_inst (mcause=2, mtval=0x10500073) */
    clear_trap_logs();
    run_in_mode(0, MSTATUS_TW, fn_exec_wfi);
    if (g_mtrap_cnt != 1 || g_mcause != 2ULL || g_mtval != 0x10500073ULL) ok = 0;

    CSRC(mstatus, MSTATUS_TW);
    if (ok) report_pass("D21", "WFI M/S(TW=0) legal, S(TW=1) & U trap illegal_inst with mtval");
    else    report_fail("D21", "WFI privilege / mstatus.TW check broken");
}

/* ---- D22: Sv39 non-leaf PTE reserved D/A/U bits & PA >= 64 GiB fault ---- */
static void test_d22(void) {
    int ok = 1;
    reset_handlers_and_deleg();

    for (int i = 0; i < 512; i++) {
        g_sv39_l2[i] = 0;
        g_sv39_l1[i] = 0;
    }
    /* Map 0x80000000..0x801fffff via L2[2] -> L1[0] (2MiB megapage leaf) */
    uint64_t probe_va = (uint64_t)&g_d06_probe_word;
    uint64_t vpn1 = (probe_va >> 21) & 0x1FFULL;
    g_sv39_l1[vpn1] = (((probe_va & ~0x1FFFFFULL) >> 12) << 10) | 0xCFULL; /* V|R|W|X|A|D */
    uint64_t l1_ptr_base = (((uint64_t)g_sv39_l1) >> 12) << 10;
    uint64_t satp_val = (8ULL << 60) | (((uint64_t)g_sv39_l2) >> 12);
    CSRW(satp, satp_val);

    /* 22a/b/c: non-leaf PTE with U(0x10), A(0x40), or D(0x80) set must Load Page Fault (13) */
    uint64_t bad_bits[3] = { 0x10ULL, 0x40ULL, 0x80ULL };
    for (int b = 0; b < 3; b++) {
        g_sv39_l2[2] = l1_ptr_base | 0x01ULL | bad_bits[b];
        asm volatile("sfence.vma" ::: "memory");
        clear_trap_logs();
        asm volatile(
            "mv a1, %0\n"
            "li a2, 1\n"
            "la a0, fn_d06_mprv_load\n"
            "call run_in_mmode_catch\n"
            :: "r"(&g_d06_probe_word)
            : "a0", "a1", "a2", "ra", "t0", "t1", "t2", "memory"
        );
        if (g_mtrap_cnt != 1 || g_mcause != 13ULL) ok = 0;
    }

    /* 22d: valid non-leaf PTE (D=A=U=0) succeeds */
    g_sv39_l2[2] = l1_ptr_base | 0x01ULL;
    asm volatile("sfence.vma" ::: "memory");
    clear_trap_logs();
    asm volatile(
        "mv a1, %0\n"
        "li a2, 1\n"
        "la a0, fn_d06_mprv_load\n"
        "call run_in_mmode_catch\n"
        :: "r"(&g_d06_probe_word)
        : "a0", "a1", "a2", "ra", "t0", "t1", "t2", "memory"
    );
    if (g_mtrap_cnt != 0) ok = 0;

    /* 22e: leaf PTE with PA >= 64 GiB (PPN bit 24 / pte[34] = 1) faults on 36-bit PA SoC */
#ifndef TARGET_SPIKE
    g_sv39_l2[2] = ((0x80000000ULL >> 12) << 10) | (1ULL << 34) | 0xCFULL;
    asm volatile("sfence.vma" ::: "memory");
    clear_trap_logs();
    asm volatile(
        "mv a1, %0\n"
        "li a2, 1\n"
        "la a0, fn_d06_mprv_load\n"
        "call run_in_mmode_catch\n"
        :: "r"(&g_d06_probe_word)
        : "a0", "a1", "a2", "ra", "t0", "t1", "t2", "memory"
    );
    if (g_mtrap_cnt != 1 || g_mcause != 13ULL) ok = 0;
#endif

    CSRW(satp, 0ULL);
    asm volatile("sfence.vma" ::: "memory");
    if (ok) report_pass("D22", "Sv39 non-leaf D/A/U & PA>=64GiB fault, clean non-leaf passes");
    else    report_fail("D22", "Sv39 non-leaf D/A/U or PA>=64GiB check broken");
}

/* ---- D23: LR/SC reservation cleared on trap (R-7), preserved across MRET ---- */
static void test_d23(void) {
    int ok = 1;
    reset_handlers_and_deleg();
    uint64_t val = 0, sc_res = 1;

    /* 23a: clean lr.d + sc.d succeeds (sc_res == 0) */
    asm volatile(
        "lr.d %0, (%2)\n"
        "sc.d %1, %0, (%2)\n"
        : "=&r"(val), "=&r"(sc_res)
        : "r"(&g_d23_lrsc_word)
        : "memory"
    );
    if (sc_res != 0ULL) ok = 0;

    /* 23b: lr.d -> trap (illegal_inst) -> sc.d must fail (sc_res != 0, R-7) */
    clear_trap_logs();
    asm volatile("lr.d %0, (%1)\n" : "=r"(val) : "r"(&g_d23_lrsc_word) : "memory");
    run_in_mmode_catch(fn_mmode_illegal);
    asm volatile("sc.d %0, %1, (%2)\n" : "=r"(sc_res) : "r"(val), "r"(&g_d23_lrsc_word) : "memory");
    if (g_mtrap_cnt != 1 || sc_res == 0ULL) ok = 0;

    /* 23c: lr.d -> mret (no trap, ckpt2stub pattern) -> sc.d still succeeds */
    asm volatile(
        "lr.d %0, (%2)\n"
        "la t0, 1f\n"
        "csrw mepc, t0\n"
        "csrr t0, mstatus\n"
        "li t1, (3 << 11)\n"
        "or t0, t0, t1\n"
        "csrw mstatus, t0\n"
        "mret\n"
        "1:\n"
        "sc.d %1, %0, (%2)\n"
        : "=&r"(val), "=&r"(sc_res)
        : "r"(&g_d23_lrsc_word)
        : "t0", "t1", "memory"
    );
    if (sc_res != 0ULL) ok = 0;

    if (ok) report_pass("D23", "LR/SC cleared on trap (R-7), preserved across MRET");
    else    report_fail("D23", "LR/SC trap-clear / MRET-preserve check broken");
}

int main(void) {
    park_platform_timer();
    reset_handlers_and_deleg();
    puts_uart("=== priv_csr_trap (D01-D08, D10-D11, D13-D23) ===\n");

    test_d01();
    test_d02();
    test_d03();
    test_d04();
    test_d05();
    test_d06();
    test_d07();
    test_d08();
    test_d10();
    test_d11();
    test_d13();
    test_d14();
    test_d15();
    test_d16();
    test_d17();
    test_d18();
    test_d19();
    test_d20();
    test_d21();
    test_d22();
    test_d23();

    puts_uart("SUMMARY priv_csr_trap: pass=");
    put_dec((uint64_t)g_pass_cnt);
    puts_uart(" fail=");
    put_dec((uint64_t)g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
