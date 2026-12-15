# Priv-Spec D01-D19 Directed Repro Suite

Baremetal RV64GC directed tests covering privileged/CSR/exception/interrupt defects `D01`–`D19` from `docs/PRIV_SPEC_HARDENING.md`.

## Tests
- `priv_csr_trap`: Pure architectural ISA tests for `D01`–`D08`, `D10`–`D11`, `D13`–`D19` (CSR privilege & `TVM`, RO CSR write `mhartid`, `misa` write, `mepc`/`sepc` bit0, `MRET`/`SRET` priv & `TSR`, `MPRV` clear & Sv39 gating, `SFENCE.VMA` priv & `TVM`, `RVC=1` 2B jump, `medeleg` WARL `0xb3fe`, `mip` RO bits, `mstatus.SD`, `MPP=2'b10` WARL, `mtvec`/`stvec` `MODE=2/3` WARL, undelegated S-IRQ -> M, `SEI>SSI>STI` priority, M-ecall `mcause=11`, M-mode sync exception never delegated).
- `priv_irq_platform`: Platform-aware tests for `D12` (`mip.SEIP == seip_sw | seip_ext`, `csrrs`/`csrrc` RMW semantics, external line drop preserving `seip_sw`) and `D17_HW` (6-source `MEI>MSI>MTI>SEI>SSI>STI` on Spike; 4-source `MTI>SEI>SSI>STI` on AI-Huma `soc_top`).
- `priv_d09_wbuf_race`: Dedicated `D09` RTL `csr_wbuf` flush-residue race test — sweeps timer interrupt delay cycle-by-cycle across back-to-back alternating `csrrwi zero, mscratch, 0x15/0x00` and checks that two consecutive pure `csrr` reads of `mscratch` at ISR entry never observe a stale write (`t0 == t1`).

## Build
```bash
make -j4
```
Produces:
- `build/<test>.bin`: Raw binary at `0x80000000` (UART `0x10000000`, `ebreak` exit with `a0 = fail_cnt`) for `fm_spike64`, `trace-model`, and `rtl/core_tb`.
- `build/<test>_spike.elf`: ELF with HTIF `tohost` and Spike CLINT/PLIC addresses (`-DTARGET_SPIKE`) for native Spike.

## Run
```bash
# Native Spike (expected: all PASS, exit=0)
spike --isa=rv64imafdc_zba_zbb_zbc_zbkb_zbkx_zbs --priv=msu --pmpregions=0 build/priv_csr_trap_spike.elf
spike --isa=rv64imafdc_zba_zbb_zbc_zbkb_zbkx_zbs --priv=msu --pmpregions=0 build/priv_irq_platform_spike.elf
spike --isa=rv64imafdc_zba_zbb_zbc_zbkb_zbkx_zbs --priv=msu --pmpregions=0 build/priv_d09_wbuf_race_spike.elf

# AI-Huma function-model / trace-model / rtl core_tb
fm_spike64 --image build/priv_csr_trap.bin
trace-model/build/simulator build/priv_csr_trap.bin
core_tb build/priv_csr_trap.bin 2000000
core_tb build/priv_irq_platform.bin 2000000
core_tb build/priv_d09_wbuf_race.bin 2000000
```
