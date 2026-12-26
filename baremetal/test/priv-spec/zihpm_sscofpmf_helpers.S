    .section .text
    .option push
    .option norelax

    .section .bss
    .align 3
    .globl g_lcofi_s_cnt
g_lcofi_s_cnt:
    .dword 0
    .globl g_lcofi_s_scause
g_lcofi_s_scause:
    .dword 0
    .globl g_lcofi_s_scountovf
g_lcofi_s_scountovf:
    .dword 0
    .globl g_lcofi_s_sip_after
g_lcofi_s_sip_after:
    .dword 0

    .section .text

/* Dedicated S-mode LCOFI handler: logs scause, scountovf, clears sip.LCOFIP, verifies sip cleared, exits via ecall */
    .align 4
    .globl lcofi_s_handler
lcofi_s_handler:
    la   t0, g_lcofi_s_cnt
    ld   t1, 0(t0)
    addi t1, t1, 1
    sd   t1, 0(t0)

    csrr t1, scause
    la   t0, g_lcofi_s_scause
    sd   t1, 0(t0)

    csrr t1, 0xda0           /* scountovf */
    la   t0, g_lcofi_s_scountovf
    sd   t1, 0(t0)

    /* Clear LCOFIP (bit 13) in sip directly from S-mode */
    li   t0, (1 << 13)
    csrc sip, t0
    csrr t1, sip
    la   t0, g_lcofi_s_sip_after
    sd   t1, 0(t0)

    /* Clear SIE and return to M-mode harness via S-ecall */
    li   t0, (1 << 1)
    csrc sstatus, t0
    ecall
1:  j    1b

/* CSR access probes for privilege / RO trap tests */
    .align 2
    .globl fn_read_scountovf_ret_a0
fn_read_scountovf_ret_a0:
    csrr t0, 0xda0
    la   t1, g_lcofi_s_scountovf
    sd   t0, 0(t1)
    ecall

    .align 2
    .globl fn_write_scountovf
fn_write_scountovf:
    csrw 0xda0, zero
    ret

    .align 2
    .globl fn_write_hpm3_ro
fn_write_hpm3_ro:
    csrw 0xc03, zero
    ret

    .align 2
    .globl fn_write_hpm10_ro
fn_write_hpm10_ro:
    csrw 0xc0a, zero
    ret

    .align 2
    .globl fn_write_hpm11_ro
fn_write_hpm11_ro:
    csrw 0xc0b, zero
    ret

    .align 2
    .globl fn_read_hpm3
fn_read_hpm3:
    csrr t0, 0xc03
    ecall

    .align 2
    .globl fn_read_hpm10
fn_read_hpm10:
    csrr t0, 0xc0a
    ecall

    .align 2
    .globl fn_read_hpm11
fn_read_hpm11:
    csrr t0, 0xc0b
    ecall

    .align 2
    .globl fn_read_mhpmevent3
fn_read_mhpmevent3:
    csrr t0, 0x323
    ecall

    .align 2
    .globl fn_read_mhpmcounter3
fn_read_mhpmcounter3:
    csrr t0, 0xb03
    ecall

/* Execute 16 NOPs then ecall (for S/U privilege filtering tests) */
    .align 2
    .globl fn_run_16_nops
fn_run_16_nops:
    nop; nop; nop; nop; nop; nop; nop; nop
    nop; nop; nop; nop; nop; nop; nop; nop
    ecall

/* Spin in M-mode with MIE=1 until LCOFI fires (catchable via run_in_mmode_catch) */
    .align 2
    .globl fn_mmode_wait_lcofi
fn_mmode_wait_lcofi:
    li   t0, (1 << 3)        /* MSTATUS_MIE */
    csrs mstatus, t0
    li   t1, 64
1:
    addi t1, t1, -1
    bnez t1, 1b
    ret

/* Spin in S-mode with SIE=1 until delegated LCOFI fires */
    .align 2
    .globl fn_smode_wait_lcofi
fn_smode_wait_lcofi:
    li   t0, (1 << 1)        /* SSTATUS_SIE */
    csrs sstatus, t0
    li   t1, 64
1:
    addi t1, t1, -1
    bnez t1, 1b
    ecall

/* Immediately take pending S-mode IRQ with SIE=1 (for priority check SSI > LCOFI) */
    .align 2
    .globl fn_smode_enable_sie
fn_smode_enable_sie:
    li   t0, (1 << 1)
    csrs sstatus, t0
    nop
    nop
    nop
    nop
    ecall

    .option pop
