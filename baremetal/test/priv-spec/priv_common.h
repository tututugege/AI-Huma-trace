#pragma once
#include <stdint.h>

static volatile uint8_t *const UART_THR_PTR = (volatile uint8_t *)0x10000000ULL;
static volatile uint8_t *const UART_IER_PTR = (volatile uint8_t *)0x10000001ULL;

#ifdef TARGET_SPIKE
static volatile uint32_t *const CLINT_MSIP     = (volatile uint32_t *)0x02000000ULL;
static volatile uint64_t *const CLINT_MTIMECMP = (volatile uint64_t *)0x02004000ULL;
static volatile uint64_t *const CLINT_MTIME    = (volatile uint64_t *)0x0200bff8ULL;
static volatile uint32_t *const PLIC_PRIO1     = (volatile uint32_t *)0x0c000004ULL;
static volatile uint32_t *const PLIC_EN_C0     = (volatile uint32_t *)0x0c002000ULL;
static volatile uint32_t *const PLIC_EN_C1     = (volatile uint32_t *)0x0c002080ULL;
static volatile uint32_t *const PLIC_THR_C0    = (volatile uint32_t *)0x0c200000ULL;
static volatile uint32_t *const PLIC_THR_C1    = (volatile uint32_t *)0x0c201000ULL;
#else
static volatile uint64_t *const TIMER_MTIME    = (volatile uint64_t *)0x1fd0e000ULL;
static volatile uint64_t *const TIMER_MTIMECMP = (volatile uint64_t *)0x1fd0e008ULL;
static volatile uint32_t *const XPS_ISR        = (volatile uint32_t *)0x1fb00000ULL;
static volatile uint32_t *const XPS_IPR        = (volatile uint32_t *)0x1fb00004ULL;
static volatile uint32_t *const XPS_IER        = (volatile uint32_t *)0x1fb00008ULL;
static volatile uint32_t *const XPS_IAR        = (volatile uint32_t *)0x1fb0000cULL;
static volatile uint32_t *const XPS_MER        = (volatile uint32_t *)0x1fb0001cULL;
#endif

static inline void park_platform_timer(void) {
#ifdef TARGET_SPIKE
    *CLINT_MTIMECMP = ~0ULL;
    *CLINT_MSIP = 0;
#else
    *TIMER_MTIMECMP = ~0ULL;
#endif
}

static inline uint64_t read_platform_mtime(void) {
#ifdef TARGET_SPIKE
    return *CLINT_MTIME;
#else
    return *TIMER_MTIME;
#endif
}

static inline void write_platform_mtimecmp(uint64_t val) {
#ifdef TARGET_SPIKE
    *CLINT_MTIMECMP = val;
#else
    *TIMER_MTIMECMP = val;
#endif
}

static inline void putc_uart(char c) {
    *UART_THR_PTR = (uint8_t)c;
}

static inline void puts_uart(const char *s) {
    while (*s) putc_uart(*s++);
}

static inline void put_hex64(uint64_t v) {
    static const char hex[] = "0123456789abcdef";
    puts_uart("0x");
    for (int i = 60; i >= 0; i -= 4) {
        putc_uart(hex[(v >> i) & 0xf]);
    }
}

static inline void put_dec(uint64_t v) {
    char buf[24];
    int n = 0;
    if (v == 0) { putc_uart('0'); return; }
    while (v > 0) { buf[n++] = (char)('0' + (v % 10)); v /= 10; }
    while (n > 0) putc_uart(buf[--n]);
}

static int g_pass_cnt = 0;
static int g_fail_cnt = 0;

static inline void report_pass(const char *id, const char *msg) {
    g_pass_cnt++;
    puts_uart("PASS ");
    puts_uart(id);
    if (msg && *msg) {
        puts_uart(" : ");
        puts_uart(msg);
    }
    puts_uart("\n");
}

static inline void report_fail(const char *id, const char *msg) {
    g_fail_cnt++;
    puts_uart("FAIL ");
    puts_uart(id);
    if (msg && *msg) {
        puts_uart(" : ");
        puts_uart(msg);
    }
    puts_uart("\n");
}

#define CSRR(csr) ({ uint64_t _v; asm volatile("csrr %0, " #csr : "=r"(_v)); _v; })
#define CSRW(csr, v) ({ uint64_t _v = (uint64_t)(v); asm volatile("csrw " #csr ", %0" :: "r"(_v)); })
#define CSRS(csr, v) ({ uint64_t _v = (uint64_t)(v); asm volatile("csrs " #csr ", %0" :: "r"(_v)); })
#define CSRC(csr, v) ({ uint64_t _v = (uint64_t)(v); asm volatile("csrc " #csr ", %0" :: "r"(_v)); })
#define CSRRS(csr, mask) ({ uint64_t _old, _m = (uint64_t)(mask); asm volatile("csrrs %0, " #csr ", %1" : "=r"(_old) : "r"(_m)); _old; })
#define CSRRC(csr, mask) ({ uint64_t _old, _m = (uint64_t)(mask); asm volatile("csrrc %0, " #csr ", %1" : "=r"(_old) : "r"(_m)); _old; })

/* mstatus bit definitions */
#define MSTATUS_SIE  (1ULL << 1)
#define MSTATUS_MIE  (1ULL << 3)
#define MSTATUS_SPIE (1ULL << 5)
#define MSTATUS_MPIE (1ULL << 7)
#define MSTATUS_SPP  (1ULL << 8)
#define MSTATUS_MPP_SHIFT 11
#define MSTATUS_MPP_MASK  (3ULL << 11)
#define MSTATUS_FS_SHIFT  13
#define MSTATUS_FS_MASK   (3ULL << 13)
#define MSTATUS_XS_SHIFT  15
#define MSTATUS_XS_MASK   (3ULL << 15)
#define MSTATUS_MPRV (1ULL << 17)
#define MSTATUS_SUM  (1ULL << 18)
#define MSTATUS_MXR  (1ULL << 19)
#define MSTATUS_TVM  (1ULL << 20)
#define MSTATUS_TW   (1ULL << 21)
#define MSTATUS_TSR  (1ULL << 22)
#define MSTATUS_SD   (1ULL << 63)

/* mip / mie bit definitions */
#define IRQ_SSIP (1ULL << 1)
#define IRQ_MSIP (1ULL << 3)
#define IRQ_STIP (1ULL << 5)
#define IRQ_MTIP (1ULL << 7)
#define IRQ_SEIP   (1ULL << 9)
#define IRQ_MEIP   (1ULL << 11)
#define IRQ_LCOFIP (1ULL << 13)

#define CAUSE_IRQ_BIT (1ULL << 63)
