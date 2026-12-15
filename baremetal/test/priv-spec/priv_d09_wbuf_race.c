#include "priv_common.h"

volatile uint64_t g_d09_corrupt = 0;
volatile uint64_t g_d09_irq_cnt = 0;
volatile uint64_t g_d09_sample_t0 = 0;
volatile uint64_t g_d09_sample_t1 = 0;
volatile uint64_t g_d09_sample_mepc = 0;
volatile uint64_t g_d09_mtimecmp_addr = 0;

/*
 * D09 ISR:
 *   The VERY FIRST TWO instructions are pure CSR reads of mscratch (`csrr t0, mscratch; csrr t1, mscratch`).
 *   With interrupts disabled upon M-mode trap entry, mscratch MUST NOT change between these two pure reads!
 *   On buggy RTL (csr_wbuf.we_q not cleared on interrupt flush), committing `csrr t0, mscratch` fires the
 *   stale staged write from the squashed `csrrwi` -> `t1 != t0`!
 */
__attribute__((naked, aligned(16)))
static void d09_isr(void) {
    asm volatile(
        ".option push\n"
        ".option norelax\n"
        "addi sp, sp, -32\n"
        "sd   t0,  0(sp)\n"
        "sd   t1,  8(sp)\n"
        "sd   t2, 16(sp)\n"
        "sd   t3, 24(sp)\n"
        /* First two CSR instructions in ISR: pure reads of mscratch */
        "csrr t0, mscratch\n"
        "csrr t1, mscratch\n"
        "beq  t0, t1, 1f\n"
        "la   t2, g_d09_corrupt\n"
        "ld   t3, 0(t2)\n"
        "addi t3, t3, 1\n"
        "sd   t3, 0(t2)\n"
        "la   t2, g_d09_sample_t0\n"
        "sd   t0, 0(t2)\n"
        "la   t2, g_d09_sample_t1\n"
        "sd   t1, 0(t2)\n"
        "csrr t3, mepc\n"
        "la   t2, g_d09_sample_mepc\n"
        "sd   t3, 0(t2)\n"
        "1:\n"
        "la   t2, g_d09_irq_cnt\n"
        "ld   t3, 0(t2)\n"
        "addi t3, t3, 1\n"
        "sd   t3, 0(t2)\n"
        "la   t2, g_d09_mtimecmp_addr\n"
        "ld   t2, 0(t2)\n"
        "li   t3, -1\n"
        "sd   t3, 0(t2)\n"
        "li   t3, (1 << 7)\n"
        "csrc mie, t3\n"
        "ld   t0,  0(sp)\n"
        "ld   t1,  8(sp)\n"
        "ld   t2, 16(sp)\n"
        "ld   t3, 24(sp)\n"
        "addi sp, sp, 32\n"
        "mret\n"
        ".option pop\n"
    );
}

/* Dense burst of alternating csrrwi writes to mscratch (0x15 <-> 0x00) */
static void __attribute__((noinline)) d09_csrrwi_burst(int reps) {
    for (int i = 0; i < reps; i++) {
        asm volatile(
            "csrrwi zero, mscratch, 0x15\n"
            "csrrwi zero, mscratch, 0x00\n"
            "csrrwi zero, mscratch, 0x15\n"
            "csrrwi zero, mscratch, 0x00\n"
            "csrrwi zero, mscratch, 0x15\n"
            "csrrwi zero, mscratch, 0x00\n"
            "csrrwi zero, mscratch, 0x15\n"
            "csrrwi zero, mscratch, 0x00\n"
            ::: "memory"
        );
    }
}

int main(void) {
    puts_uart("=== priv_d09_wbuf_race (D09 RTL csr_wbuf flush-residue) ===\n");

#ifdef TARGET_SPIKE
    g_d09_mtimecmp_addr = 0x02004000ULL;
    const uint64_t max_delta = 16;
    const int burst_reps = 64;
#else
    g_d09_mtimecmp_addr = 0x1fd0e008ULL;
    const uint64_t max_delta = 64;
    const int burst_reps = 4;
#endif

    park_platform_timer();
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE);
    CSRW(mideleg, 0ULL);
    CSRW(medeleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(mtvec, (uint64_t)d09_isr);

    /* Sweep timer interrupt delay cycle-by-cycle to hit the exact csr_wbuf.we_q=1 commit window */
    for (uint64_t delta = 1; delta <= max_delta; delta++) {
        uint64_t prev_irqs = g_d09_irq_cnt;
        CSRW(mscratch, 0ULL);
        uint64_t now = read_platform_mtime();
        write_platform_mtimecmp(now + delta);
        CSRS(mie, IRQ_MTIP);
        CSRS(mstatus, MSTATUS_MIE);

        /* Run burst until IRQ arrives or bounded reps finish */
        for (int r = 0; r < 8 && g_d09_irq_cnt == prev_irqs; r++) {
            d09_csrrwi_burst(burst_reps);
        }

        CSRC(mstatus, MSTATUS_MIE);
        CSRC(mie, IRQ_MTIP);
        park_platform_timer();
    }

    puts_uart("D09 stats: irqs=");
    put_dec(g_d09_irq_cnt);
    puts_uart(" corrupt=");
    put_dec(g_d09_corrupt);
    if (g_d09_corrupt > 0) {
        puts_uart(" sample_t0="); put_hex64(g_d09_sample_t0);
        puts_uart(" sample_t1="); put_hex64(g_d09_sample_t1);
        puts_uart(" mepc=");      put_hex64(g_d09_sample_mepc);
    }
    puts_uart("\n");

    if (g_d09_irq_cnt < 10) {
        report_fail("D09", "insufficient timer IRQs delivered");
    } else if (g_d09_corrupt > 0) {
        report_fail("D09", "stale csr_wbuf write corrupted mscratch on first ISR csrr!");
    } else {
        report_pass("D09", "zero csr_wbuf stale-write corruption across IRQ window sweep");
    }

    puts_uart("SUMMARY priv_d09_wbuf_race: pass=");
    put_dec((uint64_t)g_pass_cnt);
    puts_uart(" fail=");
    put_dec((uint64_t)g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
