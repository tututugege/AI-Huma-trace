    .section .text.init, "ax", @progbits
    .globl _start
    .option push
    .option norelax
_start:
    la sp, _sp
    /* Zero .bss */
    la t0, __bss_start
    la t1, __bss_end
1:
    bgeu t0, t1, 2f
    sd zero, 0(t0)
    addi t0, t0, 8
    j 1b
2:
    call main
    /* Save return code (fail count) in s0 */
    mv s0, a0

    /* Write HTIF tohost for native Spike: 1 = PASS, (code<<1)|1 = FAIL */
    slli t1, s0, 1
    ori t1, t1, 1
    la t0, tohost
    sd t1, 0(t0)
    fence rw, rw

    /* Small delay so Spike HTIF observes tohost before ebreak */
    li t2, 128
3:
    addi t2, t2, -1
    bnez t2, 3b

    /* Standard AI-Huma FM / TM / RTL core_tb exit: ebreak with a0 = fail_cnt */
    mv a0, s0
    ebreak
4:
    j 4b
    .option pop

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost:
    .dword 0
    .globl fromhost
fromhost:
    .dword 0
