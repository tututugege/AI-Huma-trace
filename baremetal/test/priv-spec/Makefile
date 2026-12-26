# Priv-Spec D01-D19 baremetal directed test suite
# Produces:
#   build/<name>.bin        - AI-Huma raw binary (fm_spike64, trace-model, rtl/core_tb)
#   build/<name>_spike.elf  - Native Spike ELF (HTIF tohost, CLINT/PLIC platform)

RISCV_PREFIX ?= riscv64-unknown-elf-
CC      := $(RISCV_PREFIX)gcc
OBJCOPY := $(RISCV_PREFIX)objcopy
OBJDUMP := $(RISCV_PREFIX)objdump

ARCH    := rv64imafdc_zba_zbb_zbc_zbkb_zbkx_zbs
ABI     := lp64d
CFLAGS  := -march=$(ARCH) -mabi=$(ABI) -mcmodel=medany -O2 -ffreestanding -fno-builtin -nostdlib -nostartfiles -Wall -Wextra
LDFLAGS := -T link.ld -Wl,--no-warn-rwx-segments

BUILD   := build
TESTS   := priv_csr_trap priv_irq_platform priv_d09_wbuf_race priv_isa_tier1 priv_ebreak_trap rva23_light_test zfa_zfhmin_test zihpm_sscofpmf_test

.PHONY: all clean

all: $(addprefix $(BUILD)/,$(addsuffix .bin,$(TESTS))) \
     $(addprefix $(BUILD)/,$(addsuffix _spike.elf,$(TESTS)))

$(BUILD):
	mkdir -p $(BUILD)

# AI-Huma binaries
$(BUILD)/priv_csr_trap.elf: start.S trap_helpers.S priv_csr_trap.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S priv_csr_trap.c -o $@

$(BUILD)/priv_irq_platform.elf: start.S priv_irq_platform.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S priv_irq_platform.c -o $@

$(BUILD)/priv_d09_wbuf_race.elf: start.S priv_d09_wbuf_race.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S priv_d09_wbuf_race.c -o $@

$(BUILD)/priv_isa_tier1.elf: start.S trap_helpers.S priv_isa_tier1_helpers.S priv_isa_tier1.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S priv_isa_tier1_helpers.S priv_isa_tier1.c -o $@

$(BUILD)/priv_ebreak_trap.elf: start.S trap_helpers.S priv_ebreak_trap.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S priv_ebreak_trap.c -o $@

$(BUILD)/rva23_light_test.elf: start.S trap_helpers.S rva23_helpers.S rva23_light_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S rva23_helpers.S rva23_light_test.c -o $@

$(BUILD)/zfa_zfhmin_test.elf: start.S trap_helpers.S zfa_zfhmin_helpers.S zfa_zfhmin_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S zfa_zfhmin_helpers.S zfa_zfhmin_test.c -o $@

$(BUILD)/zihpm_sscofpmf_test.elf: start.S trap_helpers.S zihpm_sscofpmf_helpers.S zihpm_sscofpmf_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) start.S trap_helpers.S zihpm_sscofpmf_helpers.S zihpm_sscofpmf_test.c -o $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@
	$(OBJDUMP) -d $< > $(BUILD)/$*.dump

# Native Spike ELFs (-DTARGET_SPIKE)
$(BUILD)/priv_csr_trap_spike.elf: start.S trap_helpers.S priv_csr_trap.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S priv_csr_trap.c -o $@

$(BUILD)/priv_irq_platform_spike.elf: start.S priv_irq_platform.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S priv_irq_platform.c -o $@

$(BUILD)/priv_d09_wbuf_race_spike.elf: start.S priv_d09_wbuf_race.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S priv_d09_wbuf_race.c -o $@

$(BUILD)/priv_isa_tier1_spike.elf: start.S trap_helpers.S priv_isa_tier1_helpers.S priv_isa_tier1.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S priv_isa_tier1_helpers.S priv_isa_tier1.c -o $@

$(BUILD)/priv_ebreak_trap_spike.elf: start.S trap_helpers.S priv_ebreak_trap.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S priv_ebreak_trap.c -o $@

$(BUILD)/rva23_light_test_spike.elf: start.S trap_helpers.S rva23_helpers.S rva23_light_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S rva23_helpers.S rva23_light_test.c -o $@

$(BUILD)/zfa_zfhmin_test_spike.elf: start.S trap_helpers.S zfa_zfhmin_helpers.S zfa_zfhmin_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S zfa_zfhmin_helpers.S zfa_zfhmin_test.c -o $@

$(BUILD)/zihpm_sscofpmf_test_spike.elf: start.S trap_helpers.S zihpm_sscofpmf_helpers.S zihpm_sscofpmf_test.c priv_common.h link.ld | $(BUILD)
	$(CC) $(CFLAGS) -DTARGET_SPIKE $(LDFLAGS) start.S trap_helpers.S zihpm_sscofpmf_helpers.S zihpm_sscofpmf_test.c -o $@

clean:
	rm -rf $(BUILD)
