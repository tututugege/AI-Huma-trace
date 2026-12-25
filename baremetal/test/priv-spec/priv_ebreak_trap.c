#include "priv_common.h"

extern void m_trap_handler(void);
extern void s_trap_handler(void);
extern void run_in_mmode_catch(void (*fn)(void));
extern void run_in_mode(uint64_t priv_mode, uint64_t mstatus_set_bits, void (*fn)(void));

extern volatile uint64_t g_mtrap_cnt, g_mcause, g_mepc, g_mtval, g_mstatus_trap;
extern volatile uint64_t g_strap_cnt, g_scause, g_sepc, g_stval, g_sstatus_trap;

static void clear_trap_logs(void) {
    g_mtrap_cnt = 0; g_mcause = ~0ULL; g_mepc = 0; g_mtval = 0; g_mstatus_trap = 0;
    g_strap_cnt = 0; g_scause = ~0ULL; g_sepc = 0; g_stval = 0; g_sstatus_trap = 0;
}

__attribute__((naked, aligned(4))) static void fn_plain_ebreak(void) {
    asm volatile(
        ".option push\n"
        ".option norvc\n"
        "ebreak\n"
        "ret\n"
        ".option pop\n"
    );
}

__attribute__((naked, aligned(4))) static void fn_rvc_ebreak(void) {
    asm volatile(
        ".option push\n"
        ".option rvc\n"
        "c.ebreak\n"
        "ret\n"
        ".option pop\n"
    );
}

__attribute__((naked, aligned(4))) static void fn_mode_ebreak(void) {
    asm volatile(
        ".option push\n"
        ".option norvc\n"
        "ebreak\n"
        "ecall\n"
        "1: j 1b\n"
        ".option pop\n"
    );
}

int main(void) {
    park_platform_timer();
    int ok = 1;
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(satp, 0ULL);
    CSRW(mtvec, (uint64_t)m_trap_handler);
    CSRW(stvec, (uint64_t)s_trap_handler);

    puts_uart("=== priv_ebreak_trap (ebreak / c.ebreak cause=3 & medeleg[3]) ===\n");

    /* 1. Plain 32-bit ebreak in M-mode -> mcause=3, mtval=mepc */
    clear_trap_logs();
    run_in_mmode_catch(fn_plain_ebreak);
    if (g_mtrap_cnt != 1 || g_mcause != 3 || g_mepc != (uint64_t)fn_plain_ebreak || g_mtval != g_mepc) {
        puts_uart("  [ERR1] cnt="); put_dec(g_mtrap_cnt); puts_uart(" c="); put_dec(g_mcause);
        puts_uart(" epc="); put_hex64(g_mepc); puts_uart(" fn="); put_hex64((uint64_t)fn_plain_ebreak);
        puts_uart(" tval="); put_hex64(g_mtval); puts_uart("\n");
        ok = 0;
    }

    /* 2. 16-bit c.ebreak in M-mode -> mcause=3, mtval=mepc */
    clear_trap_logs();
    run_in_mmode_catch(fn_rvc_ebreak);
    if (g_mtrap_cnt != 1 || g_mcause != 3 || g_mepc != (uint64_t)fn_rvc_ebreak || g_mtval != g_mepc) {
        puts_uart("  [ERR2] cnt="); put_dec(g_mtrap_cnt); puts_uart(" c="); put_dec(g_mcause);
        puts_uart(" epc="); put_hex64(g_mepc); puts_uart(" fn="); put_hex64((uint64_t)fn_rvc_ebreak);
        puts_uart(" tval="); put_hex64(g_mtval); puts_uart("\n");
        ok = 0;
    }

    /* 3. Delegated ebreak (medeleg[3]=1) from S-mode -> scause=3, stval=sepc */
    CSRW(medeleg, 1ULL << 3);
    clear_trap_logs();
    run_in_mode(1, 0, fn_mode_ebreak);
    if (g_strap_cnt != 1 || g_scause != 3 || g_sepc != (uint64_t)fn_mode_ebreak || g_stval != g_sepc) {
        puts_uart("  [ERR3] scnt="); put_dec(g_strap_cnt); puts_uart(" sc="); put_dec(g_scause);
        puts_uart(" sepc="); put_hex64(g_sepc); puts_uart(" fn="); put_hex64((uint64_t)fn_mode_ebreak);
        puts_uart(" stval="); put_hex64(g_stval); puts_uart("\n");
        ok = 0;
    }

    /* 4. D19: M-mode ebreak with medeleg[3]=1 must NEVER delegate to S-mode */
    clear_trap_logs();
    run_in_mmode_catch(fn_plain_ebreak);
    if (g_mtrap_cnt != 1 || g_strap_cnt != 0 || g_mcause != 3) {
        puts_uart("  [ERR4] mcnt="); put_dec(g_mtrap_cnt); puts_uart(" scnt="); put_dec(g_strap_cnt);
        puts_uart(" mc="); put_dec(g_mcause); puts_uart("\n");
        ok = 0;
    }

    if (ok) report_pass("EBREAK", "ebreak & c.ebreak trap cause=3 & medeleg[3]");
    else    report_fail("EBREAK", "ebreak trap check failed");

    puts_uart("SUMMARY priv_ebreak_trap: pass=");
    put_dec(g_pass_cnt);
    puts_uart(" fail=");
    put_dec(g_fail_cnt);
    puts_uart("\n");
    /* Notice: with --ebreak-trap enabled, start.S's final ebreak would trap to m_trap_handler!
     * Clear g_in_subtest (already 0) and restore mtvec=0 or handle exit cleanly: wait —
     * on Spike HTIF tohost exits before ebreak; on FM --ebreak-trap, use m_trap_handler!
     * Wait: in start.S, after tohost write, start.S executes ebreak with g_in_subtest==0.
     * In m_trap_handler, g_in_subtest==0 loops on ebreak if ebreak traps! So for FM --ebreak-trap,
     * run with --max-insts or test semihost / inspect UART SUMMARY! Even simpler: on Spike tohost exits immediately. */
    return g_fail_cnt;
}
