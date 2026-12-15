#include "priv_common.h"

static volatile uint64_t g_irq_log[16];
static volatile uint64_t g_irq_cnt = 0;

/* External SEIP line control (PLIC on Spike, XPS_INTC on AI-Huma) */
static void seip_ext_assert(void) {
#ifdef TARGET_SPIKE
    *PLIC_PRIO1 = 1;
    *PLIC_EN_C1 = (1U << 1);
    *PLIC_THR_C1 = 0;
    *UART_IER_PTR = 0x02; /* THRI -> PLIC IRQ 1 -> seip_ext=1 */
#else
    *UART_IER_PTR = 0x00;
    *XPS_IAR = 0xffffffffU;
    *XPS_IER = (1U << 2); /* UART IRQ 2 */
    *XPS_MER = 3U;        /* ME | HIE */
    *UART_THR_PTR = '\r'; /* ensure THRE/TEMT active */
    *UART_IER_PTR = 0x02; /* THRI -> XPS_INTC IRQ 2 -> seip_ext=1 */
#endif
    /* Allow PeripheralModel tick latency (a few cycles on TM/RTL) */
    for (volatile int i = 0; i < 64; i++) {
        if (CSRR(mip) & IRQ_SEIP) break;
        asm volatile("nop");
    }
}

static void seip_ext_deassert(void) {
#ifdef TARGET_SPIKE
    *PLIC_THR_C1 = 1;
    *UART_IER_PTR = 0x00;
#else
    *UART_IER_PTR = 0x00;
    *XPS_MER = 0U;
    *XPS_IAR = 0xffffffffU;
#endif
    for (volatile int i = 0; i < 64; i++) { asm volatile("nop"); }
}

/* ---- D12: mip.SEIP == seip_sw | seip_ext, RMW reads seip_sw only, ext drop preserves sw ---- */
static void test_d12(void) {
    int ok = 1;
    park_platform_timer();
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE);
    CSRW(mideleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);

    /* Step 1: seip_ext=1, seip_sw=0 -> csrr(mip) sees SEIP=1 */
    seip_ext_assert();
    uint64_t m1 = CSRR(mip);
    if ((m1 & IRQ_SEIP) == 0) ok = 0;

    /* Step 2: csrrs(mip, SSIP) while seip_ext=1, seip_sw=0 -> rd sees SEIP=1, MUST NOT latch seip_sw=1 */
    uint64_t rd2 = CSRRS(mip, IRQ_SSIP);
    if ((rd2 & IRQ_SEIP) == 0) ok = 0;
    seip_ext_deassert();
    uint64_t m2_ext0 = CSRR(mip);
    if ((m2_ext0 & IRQ_SEIP) != 0 || (m2_ext0 & IRQ_SSIP) == 0) ok = 0;
    CSRC(mip, IRQ_SSIP);

    /* Step 3: seip_ext=1, set seip_sw=1 via csrrs(mip, SEIP), then drop seip_ext=0 -> SEIP MUST STAY 1! */
    seip_ext_assert();
    (void)CSRRS(mip, IRQ_SEIP);
    seip_ext_deassert();
    uint64_t m3_ext0 = CSRR(mip);
    if ((m3_ext0 & IRQ_SEIP) == 0) ok = 0;

    /* Step 4: seip_ext=1, seip_sw=1 -> csrrc(mip, SEIP) clears seip_sw=0;
     * rd reads 1, immediate csrr(mip) still reads 1 (ext=1), then ext->0 reads 0! */
    seip_ext_assert();
    uint64_t rd4 = CSRRC(mip, IRQ_SEIP);
    uint64_t m4_ext1 = CSRR(mip);
    seip_ext_deassert();
    uint64_t m4_ext0 = CSRR(mip);
    if ((rd4 & IRQ_SEIP) == 0 || (m4_ext1 & IRQ_SEIP) == 0 || (m4_ext0 & IRQ_SEIP) != 0) ok = 0;

    CSRW(mip, 0ULL);
    if (ok) report_pass("D12", "mip.SEIP == seip_sw|seip_ext, RMW & ext-drop semantics exact");
    else    report_fail("D12", "mip.SEIP ext-drop erased seip_sw or RMW corrupted seip_sw");
}

/* ---- D17_HW: M-mode multi-source hardware+software interrupt priority ---- */
__attribute__((interrupt("machine"), aligned(16)))
static void d17_hw_isr(void) {
    uint64_t cause = CSRR(mcause);
    uint64_t code = cause & 0x3fULL;
    if (g_irq_cnt < 16) {
        g_irq_log[g_irq_cnt++] = code;
    }
    /* Clear only the winning interrupt source so next-highest fires on return */
    if (code == 11) {
#ifdef TARGET_SPIKE
        *PLIC_THR_C0 = 1;
#endif
        CSRC(mie, IRQ_MEIP);
    } else if (code == 3) {
#ifdef TARGET_SPIKE
        *CLINT_MSIP = 0;
#endif
        CSRC(mie, IRQ_MSIP);
    } else if (code == 7) {
        park_platform_timer();
        CSRC(mie, IRQ_MTIP);
    } else if (code == 9) {
        CSRC(mip, IRQ_SEIP);
        CSRC(mie, IRQ_SEIP);
    } else if (code == 1) {
        CSRC(mip, IRQ_SSIP);
        CSRC(mie, IRQ_SSIP);
    } else if (code == 5) {
        CSRC(mip, IRQ_STIP);
        CSRC(mie, IRQ_STIP);
    } else {
        CSRW(mie, 0ULL);
    }
}

static void test_d17_hw(void) {
    park_platform_timer();
    seip_ext_deassert();
    CSRC(mstatus, MSTATUS_MIE | MSTATUS_SIE);
    CSRW(mideleg, 0ULL);
    CSRW(mie, 0ULL);
    CSRW(mip, 0ULL);
    CSRW(mtvec, (uint64_t)d17_hw_isr);
    g_irq_cnt = 0;

#ifdef TARGET_SPIKE
    /* Assert all 6 interrupt sources simultaneously on native Spike! */
    *PLIC_PRIO1 = 1;
    *PLIC_EN_C0 = (1U << 1);
    *PLIC_THR_C0 = 0;
    *UART_IER_PTR = 0x02;       /* MEI (11) */
    *CLINT_MSIP = 1;            /* MSI (3)  */
    *CLINT_MTIMECMP = 0;        /* MTI (7)  */
    CSRS(mip, IRQ_SEIP | IRQ_SSIP | IRQ_STIP); /* SEI (9), SSI (1), STI (5) */
    /* Wait until hardware bits visible in mip */
    for (volatile int i = 0; i < 512; i++) {
        if ((CSRR(mip) & (IRQ_MEIP | IRQ_MSIP | IRQ_MTIP)) == (IRQ_MEIP | IRQ_MSIP | IRQ_MTIP)) break;
    }
    CSRW(mie, IRQ_MEIP | IRQ_MSIP | IRQ_MTIP | IRQ_SEIP | IRQ_SSIP | IRQ_STIP);
    CSRS(mstatus, MSTATUS_MIE);
    for (volatile int i = 0; i < 64; i++) { asm volatile("nop"); }
    CSRC(mstatus, MSTATUS_MIE);
    *UART_IER_PTR = 0x00;
    *PLIC_THR_C0 = 1;
    park_platform_timer();
    CSRW(mip, 0ULL);

    const uint64_t exp[6] = {11, 3, 7, 9, 1, 5};
    int ok = (g_irq_cnt == 6);
    for (int i = 0; ok && i < 6; i++) {
        if (g_irq_log[i] != exp[i]) ok = 0;
    }
    if (ok) report_pass("D17_HW", "6-source strict priority MEI(11)>MSI(3)>MTI(7)>SEI(9)>SSI(1)>STI(5)");
    else    report_fail("D17_HW", "6-source priority order mismatch");
#else
    /* AI-Huma soc_top: MTI(7) via ACLINT timer + SEI(9), SSI(1), STI(5) via mip */
    write_platform_mtimecmp(0ULL);
    CSRS(mip, IRQ_SEIP | IRQ_SSIP | IRQ_STIP);
    for (volatile int i = 0; i < 64; i++) {
        if (CSRR(mip) & IRQ_MTIP) break;
        asm volatile("nop");
    }
    CSRW(mie, IRQ_MTIP | IRQ_SEIP | IRQ_SSIP | IRQ_STIP);
    CSRS(mstatus, MSTATUS_MIE);
    for (volatile int i = 0; i < 64; i++) { asm volatile("nop"); }
    CSRC(mstatus, MSTATUS_MIE);
    park_platform_timer();
    CSRW(mip, 0ULL);

    const uint64_t exp[4] = {7, 9, 1, 5};
    int ok = (g_irq_cnt == 4);
    for (int i = 0; ok && i < 4; i++) {
        if (g_irq_log[i] != exp[i]) ok = 0;
    }
    if (ok) report_pass("D17_HW", "4-source M-mode priority MTI(7)>SEI(9)>SSI(1)>STI(5)");
    else    report_fail("D17_HW", "M-mode MTI/SEI/SSI/STI priority or undelegated S-IRQ failed");
#endif
}

int main(void) {
    puts_uart("=== priv_irq_platform (D12, D17_HW) ===\n");
    test_d12();
    test_d17_hw();
    puts_uart("SUMMARY priv_irq_platform: pass=");
    put_dec((uint64_t)g_pass_cnt);
    puts_uart(" fail=");
    put_dec((uint64_t)g_fail_cnt);
    puts_uart("\n");
    return g_fail_cnt;
}
