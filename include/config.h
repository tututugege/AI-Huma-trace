#pragma once
#include <cstdlib>
#include "base_types.h"
#include "debug_config.h"

// Register width of the core (64: rv64; 32 = rv32 only on branch rv32-legacy); set by the build (-DXLEN=64) and by the RTL package generator.
#ifndef XLEN
#define XLEN 64
#endif
#if XLEN != 64
#error "only XLEN=64 is supported on main (rv32: branch rv32-legacy)"
#endif

// F/D (EXP-030): the standard floating-point extensions, rv32 and rv64 (the function model's FP; Zfinx no longer exists).  The build
// passes -DFP=<0|1> (default 1); the same value must be used for librefcpu.a.  FP=0 is a core without floating point.

// Default profile:
// - wide frontend / backend
// - larger core resources
// - 1GB memory profile with short simpoint interval

// ============================================================
// Compile-Time Helpers
// ============================================================

constexpr int clog2(uint64_t n) {
  int res = 0;
  while (n > (1ULL << res))
    res++;
  return res;
}

constexpr bool is_power_of_two_u64(uint64_t n) {
  return n != 0 && ((n & (n - 1)) == 0);
}

// ============================================================
// Global Limits & Physical Address Space
// ============================================================

#ifndef CFG_PA_BITS
#define CFG_PA_BITS 36
#endif
constexpr int PA_BITS = CFG_PA_BITS;          // 36-bit physical address space (64 GiB)
constexpr int PPN_BITS = PA_BITS - 12;        // 24-bit PPN PA[35:12]
constexpr int PA_LINE_BITS = PA_BITS - 6;     // 30-bit 64B cache-line physical address PA[35:6]
constexpr uint64_t PADDR_LIMIT = 1ULL << PA_BITS;
constexpr uint64_t PADDR_MASK = PADDR_LIMIT - 1ULL;
constexpr uint32_t PPN_MASK = (1u << PPN_BITS) - 1u;
constexpr uint32_t PA_LINE_MASK = (1u << PA_LINE_BITS) - 1u;
using paddr_t = uint64_t;
static_assert(PA_BITS >= 32 && PA_BITS <= 44, "PA_BITS must be in [32, 44] for Sv39");

constexpr uint64_t PHYSICAL_MEMORY_LENGTH =
    (PADDR_LIMIT - 0x80000000ULL) / sizeof(uint32_t); // 62 GiB DDR [0x80000000, 2^PA_BITS)
constexpr uint64_t RAM_SIZE = PHYSICAL_MEMORY_LENGTH * sizeof(uint32_t); // bytes
constexpr uint64_t MAX_SIM_TIME = 1000000000000ULL; // 1T cycles (very large)

// ============================================================
// Frontend / Backend Width
// ============================================================
// C extension (EXP-038, function-model RVC=1).  RVC=0 (default): every instruction is 4 bytes.  With RVC=1 an instruction is 2 or 4 bytes; the
// front end tells the back end which (is_rvc, one bit per instruction) and every "pc + 4" of the back end is pc + ilen_of(is_rvc).
#ifndef RVC
#define RVC 0
#endif
constexpr bool kRvc = (RVC != 0);
constexpr int RVC_ENABLE = kRvc ? 1 : 0;   // (exported to the RTL configuration package)
constexpr uint32_t ilen_of(bool is_rvc) { return is_rvc ? 2u : 4u; }
// Fetch geometry: a fetch block / group covers FETCH_BYTES bytes, split into slots.  A slot is one 4-byte instruction word (RVC=0: 8 slots) or one
// 2-byte position (RVC=1: 16 slots; an instruction starts at any slot, a 4-byte one occupies two).  Predictor indexes, bank numbers and slot -> pc
// maps all use SLOT_SHIFT / SLOT_BYTES.  The decode width stays 8 either way.
constexpr int FETCH_BYTES = 32;
constexpr int SLOT_SHIFT = kRvc ? 1 : 2;
constexpr int SLOT_BYTES = 1 << SLOT_SHIFT;
constexpr int FETCH_WIDTH = FETCH_BYTES / SLOT_BYTES;
#ifndef CFG_BACKEND_FETCH_WIDTH
#define CFG_BACKEND_FETCH_WIDTH FETCH_WIDTH   // = FETCH_WIDTH (16 was a leftover; EXP-001)
#endif
constexpr int BACKEND_FETCH_WIDTH = CFG_BACKEND_FETCH_WIDTH;
constexpr int DECODE_WIDTH = 8;
static_assert(FETCH_WIDTH > 0, "FETCH_WIDTH must be positive");
static_assert(BACKEND_FETCH_WIDTH >= FETCH_WIDTH,
              "BACKEND_FETCH_WIDTH must cover every frontend lane");
static_assert(DECODE_WIDTH > 0, "DECODE_WIDTH must be positive");
static_assert(DECODE_WIDTH <= FETCH_WIDTH,
              "DECODE_WIDTH must be <= FETCH_WIDTH");
constexpr int COMMIT_WIDTH = DECODE_WIDTH;

// ============================================================
// Cache / AXI Configuration
// ============================================================

constexpr int ICACHE_LINE_SIZE = 64; // bytes
#ifndef CONFIG_CPU_FREQ_MHZ
#define CONFIG_CPU_FREQ_MHZ 2000u
#endif

#ifndef CONFIG_DDR_SOC_LATENCY_NS
#define CONFIG_DDR_SOC_LATENCY_NS 6u
#endif

#ifndef CONFIG_DDR_CDC_LATENCY_NS
#define CONFIG_DDR_CDC_LATENCY_NS 6u
#endif

#ifndef CONFIG_DDR_CTL_LATENCY_NS
#define CONFIG_DDR_CTL_LATENCY_NS 8u
#endif

#ifndef CONFIG_DDR_PHY_LATENCY_NS
#define CONFIG_DDR_PHY_LATENCY_NS 12u
#endif

static_assert(CONFIG_CPU_FREQ_MHZ > 0, "CONFIG_CPU_FREQ_MHZ must be > 0");

#ifndef CONFIG_SIM_DDR_LATENCY
#define CONFIG_SIM_DDR_LATENCY 60
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_RESP_LATENCY
// Extra full cycles to wait after the final W beat before B can become visible.
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_RESP_LATENCY 1
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_BEAT_BYTES
#define CONFIG_AXI_KIT_SIM_DDR_BEAT_BYTES 32
#endif
#ifndef CONFIG_AXI_KIT_MAX_OUTSTANDING
#define CONFIG_AXI_KIT_MAX_OUTSTANDING 32
#endif
#ifndef CONFIG_AXI_KIT_MAX_READ_OUTSTANDING_PER_MASTER
#define CONFIG_AXI_KIT_MAX_READ_OUTSTANDING_PER_MASTER 32
#endif
#ifndef CONFIG_AXI_KIT_MAX_WRITE_OUTSTANDING
#define CONFIG_AXI_KIT_MAX_WRITE_OUTSTANDING CONFIG_AXI_KIT_MAX_OUTSTANDING
#endif
#ifndef CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES
#define CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES 64
#endif
#ifndef CONFIG_AXI_KIT_AXI_ID_WIDTH
#define CONFIG_AXI_KIT_AXI_ID_WIDTH 6
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_MAX_OUTSTANDING
#define CONFIG_AXI_KIT_SIM_DDR_MAX_OUTSTANDING 32
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_QUEUE_DEPTH
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_QUEUE_DEPTH CONFIG_AXI_KIT_SIM_DDR_MAX_OUTSTANDING
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_ACCEPT_GAP
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_ACCEPT_GAP 0
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_DATA_FIFO_DEPTH
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_DATA_FIFO_DEPTH 8
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_GAP
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_GAP 0
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_HIGH_WATERMARK
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_HIGH_WATERMARK CONFIG_AXI_KIT_SIM_DDR_WRITE_DATA_FIFO_DEPTH
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_LOW_WATERMARK
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_DRAIN_LOW_WATERMARK 0
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_READ_TO_WRITE_TURNAROUND
#define CONFIG_AXI_KIT_SIM_DDR_READ_TO_WRITE_TURNAROUND 0
#endif
#ifndef CONFIG_AXI_KIT_SIM_DDR_WRITE_TO_READ_TURNAROUND
#define CONFIG_AXI_KIT_SIM_DDR_WRITE_TO_READ_TURNAROUND 0
#endif
#ifndef CONFIG_AXI_KIT_DEBUG
#define CONFIG_AXI_KIT_DEBUG 0
#endif
#ifndef CONFIG_AXI_SUBSYSTEM_FREQ_DIV
#define CONFIG_AXI_SUBSYSTEM_FREQ_DIV 1u  // no AXI subsystem divider since EXP-006: one tick = one core cycle
#endif
constexpr int AXI_SUBSYSTEM_FREQ_DIV = CONFIG_AXI_SUBSYSTEM_FREQ_DIV;  // ticks of the AXI/LLC/DDR subsystem per core cycle (the RTL derives its tick count from it)
static_assert(CONFIG_AXI_SUBSYSTEM_FREQ_DIV >= 1,
              "CONFIG_AXI_SUBSYSTEM_FREQ_DIV must be >= 1");
#ifndef CONFIG_AXI_KIT_UART_BASE
#define CONFIG_AXI_KIT_UART_BASE 0x10000000u
#endif
#ifndef CONFIG_AXI_KIT_MMIO_BASE
#define CONFIG_AXI_KIT_MMIO_BASE CONFIG_AXI_KIT_UART_BASE
#endif
#ifndef CONFIG_AXI_KIT_MMIO_SIZE
#define CONFIG_AXI_KIT_MMIO_SIZE 0x00001000u
#endif

// Cache geometry (L2/L3 runtime config lives in AxiSubsystem.cpp).

constexpr int ICACHE_WAY_NUM = 4;
constexpr int ICACHE_OFFSET_BITS = clog2(ICACHE_LINE_SIZE);
constexpr int ICACHE_INDEX_BITS = 8;
constexpr int ICACHE_SET_NUM = 1 << ICACHE_INDEX_BITS;
constexpr int ICACHE_WORD_NUM = ICACHE_LINE_SIZE / 4;
constexpr int ICACHE_TAG_BITS = PPN_BITS; // full physical PPN PA[PA_BITS-1:12] for alias-safe VIPT
constexpr uint32_t ICACHE_TAG_MASK = (1u << ICACHE_TAG_BITS) - 1u;


constexpr int DCACHE_SETS_NUM = 256;
constexpr int DCACHE_WAYS_NUM = 4;

constexpr int DCACHE_LINE_SIZE = 64;
constexpr int DCACHE_WORD_NUM = DCACHE_LINE_SIZE / 4;

constexpr int DCACHE_OFFSET_BITS = clog2(DCACHE_LINE_SIZE);
constexpr int DCACHE_INDEX_BITS = clog2(DCACHE_SETS_NUM);
// 64 KiB 4-way VIPT Scheme B: VA[13:6] indexes 256 sets (vcolor=VA[13:12]), Tag stores full PPN PA[PA_BITS-1:12]
constexpr int DCACHE_COLOR_BITS = (DCACHE_INDEX_BITS + DCACHE_OFFSET_BITS > 12)
                                      ? (DCACHE_INDEX_BITS + DCACHE_OFFSET_BITS - 12)
                                      : 0;
constexpr int DCACHE_TAG_BITS = PPN_BITS;

#ifndef CFG_DCACHE_MSHR
#define CFG_DCACHE_MSHR 16
#endif
constexpr int DCACHE_MSHR_ENTRIES = CFG_DCACHE_MSHR;
constexpr int DCACHE_MSHR_BITS = clog2(DCACHE_MSHR_ENTRIES);
constexpr int DCACHE_MSHR_COUNT_BITS = DCACHE_MSHR_BITS + 1; // one extra bit to track full vs empty
// A7: dynamic store-merge 512b+64b data pool shared across MSHRs (<= DCACHE_MSHR_ENTRIES)
constexpr int DCACHE_MSHR_ST_POOL_ENTRIES = 8;
constexpr int DCACHE_MSHR_ST_POOL_BITS = clog2(DCACHE_MSHR_ST_POOL_ENTRIES);
constexpr int DCACHE_MSHR_ST_POOL_COUNT_BITS = DCACHE_MSHR_ST_POOL_BITS + 1;

constexpr int DCACHE_WB_ENTRIES = 8;
constexpr int DCACHE_WB_BITS = clog2(DCACHE_WB_ENTRIES);
constexpr int DCACHE_WB_COUNT_BITS = DCACHE_WB_BITS + 1; // one extra bit to track full vs empty

// DCache store port count & SWB entries (pruned 3 -> 1 store port & 8 -> 4 SWB entries with LSU 4x64B Micro-WCB)
constexpr int DCACHE_STORE_PORTS = 1;
constexpr int DCACHE_SWB_ENTRIES = 4;


constexpr int DCACHE_WAY_BITS = clog2(DCACHE_WAYS_NUM);
constexpr int DCACHE_SET_BITS = clog2(DCACHE_SETS_NUM);
constexpr int DCACHE_UTAG_BITS = 15;   // A1-v2: 15-bit ASID-mixed linear-address micro-tag ({uvalid, utag[14:0]} = 16b/way in 256x64 SRAM)

constexpr int DCACHE_BANK_NUM = 16;
constexpr int DCACHE_BANK_BITS = clog2(DCACHE_BANK_NUM);


// ============================================================
// Core Resources
// ============================================================

constexpr int ARF_NUM = 32;
#ifndef CFG_PRF_NUM
#define CFG_PRF_NUM 256
#endif
constexpr int PRF_NUM = CFG_PRF_NUM;
constexpr int PRF_BANK_NUM = 4;       // 4-bank INT PRF (bank = preg[1:0], 64 regs/bank)
constexpr int PRF_BANK_RD_PORTS = 4;  // 4 read ports per bank (4 x 4 = 16 64:1 muxes, Wave 4E IPC recovery: Rec-F)
// S6a: RV64+Sv39 Bit-Partitioned INT PRF (256x40b Lo + 4B x 20 Local + 12 Shared = 92x24b Hi pool).
// Every bank reaches L+S = 32 > 31 architectural GPRs (exact 5b hi_idx, 32:1 Hi read mux, mathematically deadlock-free).
constexpr int PRF_LO_BITS = 40;        // narrow Lo width (covers all 32b signed/unsigned & all Sv39 user/kernel VAs)
constexpr int PRF_HI_LOCAL_NUM = 20;   // bank-local Hi entries per bank (4 x 20 = 80 local)
constexpr int PRF_HI_SHARED_NUM = 12;  // shared overflow spill Hi entries across all 4 banks
constexpr int PRF_HI_REACH_NUM = PRF_HI_LOCAL_NUM + PRF_HI_SHARED_NUM;  // 32 reachable Hi slots/bank (5b hi_idx)
constexpr int PRF_HI_POOL_NUM = PRF_BANK_NUM * PRF_HI_LOCAL_NUM + PRF_HI_SHARED_NUM;  // 92 total Hi entries
constexpr int PRF_HI_BWR_PORTS = 2;    // max local wide INT writes allocated per bank per cycle
constexpr int PRF_HI_SWR_PORTS = 2;    // max shared overflow wide INT writes allocated per cycle
constexpr int PRF_HI_THRESH = 8;       // conservative Rename INT throttle threshold (min_reach_free < 8 & backend non-empty)
static_assert(PRF_HI_REACH_NUM >= ARF_NUM && is_power_of_two_u64(PRF_HI_REACH_NUM),
              "PRF_HI_LOCAL_NUM + PRF_HI_SHARED_NUM must be a power of two >= 32 for 5b hi_idx & zero deadlock");
// F/D (FP=1): a separate FP physical register file.  In the model the physical-register tags are one number space: integer tags
// 0..PRF_NUM-1, FP tags FP_TAG_BASE.. (the issue queues, the busy table and the wake-up buses stay unchanged); the RTL has two
// register files and a domain bit.
// EXP-121 flagship: 160 FP physical registers (128 managed free tags = 2^7) with ISS pre-arbitrated 2B x 4R banked read
// (bank = (preg - FP_TAG_BASE) & 1, K=4 >= 3 -> zero 3-source FMA livelock, zero collector; dead Port 15 fsrc3 pruned 11R->10R)
// and 4B x 2W_sh_2fpu shared banked write (bank = (preg - FP_TAG_BASE) & 3, FPU reserves <= 2, LSU uses remaining bank capacity).
#ifndef CFG_FPRF_NUM
#define CFG_FPRF_NUM 160
#endif
constexpr int FPRF_NUM = CFG_FPRF_NUM;
constexpr int FPRF_RD_BANK_NUM = 2;       // 2-bank FP PRF read (80 regs/bank)
constexpr int FPRF_RD_BANK_PORTS = 4;     // 4 read ports per bank (2 x 4 = 8 80:1 muxes, K >= 3)
constexpr int FPRF_WR_BANK_NUM = 4;       // 4-bank FP PRF write (40 regs/bank)
constexpr int FPRF_WR_BANK_PORTS = 2;     // 2 shared write ports per bank (FPU priority <= FPRF_FPU_WR_PORTS, LSU remainder)
constexpr int FPRF_FPU_WR_PORTS = 2;      // max FPU/I2F FP writes per cycle (<= FPRF_WR_BANK_PORTS)
constexpr int FP_TAG_BASE = PRF_NUM;
constexpr int TAG_NUM = PRF_NUM + FPRF_NUM;
constexpr int FP_ARF_NUM = 32;
static_assert(FPRF_NUM > FP_ARF_NUM + 1, "CFG_FPRF_NUM too small");
static_assert(is_power_of_two_u64(FPRF_RD_BANK_NUM) && (FPRF_NUM % FPRF_RD_BANK_NUM) == 0,
              "FPRF_NUM must be divisible by power-of-two FPRF_RD_BANK_NUM");
static_assert(FPRF_RD_BANK_PORTS >= 3,
              "FPRF_RD_BANK_PORTS must be >= 3 to avoid 3-source FMA livelock without a collector");
static_assert(is_power_of_two_u64(FPRF_WR_BANK_NUM) && (FPRF_NUM % FPRF_WR_BANK_NUM) == 0,
              "FPRF_NUM must be divisible by power-of-two FPRF_WR_BANK_NUM");
static_assert(FPRF_WR_BANK_PORTS >= 1 && FPRF_FPU_WR_PORTS >= 1 && FPRF_FPU_WR_PORTS <= FPRF_WR_BANK_PORTS,
              "FPRF_FPU_WR_PORTS must be in [1, FPRF_WR_BANK_PORTS]");
#ifndef CFG_MAX_BR_NUM
#define CFG_MAX_BR_NUM 32
#endif
constexpr int MAX_BR_NUM = CFG_MAX_BR_NUM;
constexpr int MAX_BR_PER_CYCLE = DECODE_WIDTH;
// Sparse rename checkpoints + ROB-indexed local rename log + 8-wide forward walk:
// REN_CKPT_NUM single-write-port FIFO checkpoints allocated on branches spaced by at least REN_CKPT_INTERVAL instructions.
#ifndef CFG_REN_CKPT_NUM
#define CFG_REN_CKPT_NUM 4
#endif
#ifndef CFG_REN_CKPT_INTERVAL
#define CFG_REN_CKPT_INTERVAL 32
#endif
constexpr int REN_CKPT_NUM = CFG_REN_CKPT_NUM;
constexpr int REN_CKPT_INTERVAL = CFG_REN_CKPT_INTERVAL;
// Move elimination (EXP-012): `addi rd, rs, 0` is renamed away (rd shares rs's physical register, no uop, no free-list
// slot, ROB entry complete at dispatch); a register is freed when no architectural RAT entry names it.
// No reference-count bound (EXP-065): a move is eliminated unless its source comes from a move eliminated earlier in
// the same rename group (Ren::elim_refs_ok, "1 hop").
// Staged LSU (RealLsuPipe.cpp, docs/LSU_PIPE.md). Its critical-path cuts are fixed (the former masks CUT 127 / L2 115; RTL: LP_CUT 262143 /
// LP_L2 1907); the variants, the legacy LSU and the run-time LSU knobs were deleted 2026-11-15 (exp/tm-cleanup).
// Memory-dependence speculation (EXP-018 / EXP-077): loads pass older stores whose address is unknown unless predicted
// dependent by the LSU Store Sets predictor (ssit_ld / ssit_st, 2^LSU_MDP_BITS entries, LSU_MDP_SSID_BITS-bit SSID,
// LSU_MDP_CONF_BITS-bit saturating confidence counter with false-wait decay, no periodic bulk clear). Violations are
// checked 1 cycle post-DTLB on 32-bit physical addresses (sta_chk). Exported to the RTL.
constexpr int LSU_MDP_BITS = 9;
constexpr int LSU_MDP_SSID_BITS = 5;
constexpr int LSU_MDP_CONF_BITS = 4;
// Value path of the speculative window (EXP-020 / EXP-040, back-end/include/MsData.h): the model follows the stale value a speculative load
// reads, taints its consumers (branches resolve on it, stores write stale data / to stale addresses) like the RTL does.
// Front-end fast paths (EXP-019 / EXP-051, docs/history/FRONTEND_NOTES.md), all built in: the BPU issues the first block in the redirect cycle, PTAB
// write-to-read bypass, I-cache ready right after a redirect, pre-IDU buffer bypass, 2-taken fetch pair, and real-AXI S2-confirmed FDIP.
// Staged LSU, post-commit 4x64B Micro-WCB (Opt-4B), and load replay registers.
//   LSU_WCB_ENTRIES  4x64B VIPT-safe (2-bit vcolor) write-combining buffer (THRESH=0, DRAIN=1 -> DCACHE_STORE_PORTS=1)
//   LSU_WCB_ENQ_W    committed stores popped from STQ head into Micro-WCB per cycle
//   CFG_LSU_PIPE_RP  load replay registers (1..4)
constexpr int LSU_WCB_ENTRIES = 4;
constexpr int LSU_WCB_ENQ_W = 4;
#ifndef CFG_LSU_PIPE_RP
#define CFG_LSU_PIPE_RP 4
#endif
constexpr int CSR_NUM = 30;   // 21 base + fcsr + 8 RVA22/23 CSRs (menvcfg/senvcfg/stimecmp/mcounteren/scounteren/mcountinhibit/mcycle/minstret)
constexpr int HPM_NUM = 8;    // Zihpm + Sscofpmf: 8 physical 64-bit counters (hpmcounter3..10; 11..31 WARL-0)

constexpr int ROB_BANK_NUM = DECODE_WIDTH;
#ifndef CFG_ROB_NUM
#define CFG_ROB_NUM 256
#endif
constexpr int ROB_NUM = CFG_ROB_NUM;
constexpr int ROB_LINE_NUM = ROB_NUM / ROB_BANK_NUM;

// ============================================================
// FTQ/INST BUFFER
// ============================================================

#ifndef CFG_IBUF_SIZE
#define CFG_IBUF_SIZE 64
#endif
constexpr int IDU_INST_BUFFER_SIZE = CFG_IBUF_SIZE;
constexpr int DISBUF_SIZE = 16;  // 16-entry ring dispatch buffer between Rename and Dispatch (pure FF dis2ren.ready)
static_assert(is_power_of_two_u64(DISBUF_SIZE) && DISBUF_SIZE >= 2 * DECODE_WIDTH,
              "DISBUF_SIZE must be a power of two >= 2 * DECODE_WIDTH");
constexpr int FTQ_SIZE = 64;
constexpr int FTQ_TRAIN_LAG = 24;
static_assert(is_power_of_two_u64(FTQ_SIZE), "FTQ_SIZE must be a power of two");

// ============================================================
// Uop Capability Masks
// ============================================================

constexpr uint64_t OP_MASK_ALU = (1ULL << UOP_ADD) | (1ULL << UOP_ECALL) |
                                 (1ULL << UOP_EBREAK) | (1ULL << UOP_MRET) |
                                 (1ULL << UOP_SRET) | (1ULL << UOP_SFENCE_VMA) |
                                 (1ULL << UOP_FENCE_I) | (1ULL << UOP_FENCE) | (1ULL << UOP_WFI);
constexpr uint64_t OP_MASK_CSR = (1ULL << UOP_CSR);
constexpr uint64_t OP_MASK_MUL = (1ULL << UOP_MUL);
constexpr uint64_t OP_MASK_DIV = (1ULL << UOP_DIV);
constexpr uint64_t OP_MASK_BR = (1ULL << UOP_BR) | (1ULL << UOP_JUMP);
constexpr uint64_t OP_MASK_LD = (1ULL << UOP_LOAD);
constexpr uint64_t OP_MASK_STA = (1ULL << UOP_STA);
constexpr uint64_t OP_MASK_STD = (1ULL << UOP_STD);
constexpr uint64_t OP_MASK_FMA = (1ULL << UOP_FMA);
constexpr uint64_t OP_MASK_FMISC = (1ULL << UOP_FMISC);
constexpr uint64_t OP_MASK_FDIV = (1ULL << UOP_FDIV);
constexpr uint64_t OP_MASK_I2F = (1ULL << UOP_I2F);
constexpr uint64_t OP_MASK_FPQ = OP_MASK_FMA | OP_MASK_FMISC | OP_MASK_FDIV;   // everything the FP issue queue holds

// ============================================================
// Issue Port Layout
// ============================================================

#ifndef CFG_PLAIN_ALU_PORTS
#define CFG_PLAIN_ALU_PORTS 2  // ALU+BR+PC ports after the four ALU+MUL/DIV/FP/CSR ports
#endif
#ifndef CFG_LD_PORTS
#define CFG_LD_PORTS 4
#endif
#ifndef CFG_STA_PORTS
#define CFG_STA_PORTS 3
#endif
#ifndef CFG_STD_PORTS
#define CFG_STD_PORTS 2
#endif
// Split memory issue queue: IQ_LD_BANKS x IQ_LD_SIZE load banks + 1 x IQ_STA_SIZE store-address queue (64 slots total).
//   IQ_LD0 [0 .. IQ_LD_SIZE-1]                            -> AGU 0 (LD-only), AGU 2 (shared LD>STA)
//   IQ_LD1 [IQ_LD_SIZE .. 2*IQ_LD_SIZE-1]                 -> AGU 1 (LD-only), AGU 3 (shared LD>STA)
//   IQ_STA [2*IQ_LD_SIZE .. 2*IQ_LD_SIZE+IQ_STA_SIZE-1]   -> AGU 4 (STA-only), AGU 3 / AGU 2 (shared when free)
constexpr int IQ_LD_BANKS = 2;
constexpr int IQ_LD_SIZE = 20;
constexpr int IQ_STA_SIZE = 24;
constexpr int IQ_LD_ENQ_WIDTH = 4;
constexpr int IQ_STA_ENQ_WIDTH = 4;
constexpr int IQ_MEM_ENQ_WIDTH = 6;   // total load dispatch width per cycle (matches LDQ_ACTIVE = 6)
constexpr int IQ_MEM_SIZE = IQ_LD_BANKS * IQ_LD_SIZE + IQ_STA_SIZE;
static_assert(IQ_LD_BANKS == 2, "split IQ_MEM expects 2 load banks");
static_assert(IQ_LD_SIZE > 0 && IQ_STA_SIZE > 0, "split IQ_MEM sizes must be positive");
static_assert(IQ_LD_ENQ_WIDTH > 0 && IQ_LD_ENQ_WIDTH <= DECODE_WIDTH, "IQ_LD_ENQ_WIDTH must be in 1..DECODE_WIDTH");
static_assert(IQ_STA_ENQ_WIDTH > 0 && IQ_STA_ENQ_WIDTH <= DECODE_WIDTH, "IQ_STA_ENQ_WIDTH must be in 1..DECODE_WIDTH");
#ifndef CFG_LSU_AGU_SHARED
#define CFG_LSU_AGU_SHARED 2
#endif
constexpr int LSU_AGU_SHARED = CFG_LSU_AGU_SHARED;
static_assert(CFG_LD_PORTS == 4 && CFG_STA_PORTS == 3 && LSU_AGU_SHARED == 2,
              "split IQ_MEM AGU port wiring expects 4 LD + 3 STA with 2 shared AGUs");
#ifndef CFG_STD_IQ_SIZE
#define CFG_STD_IQ_SIZE 24
#endif
// Two INT+BR issue queues (IQ_INT: ports 0, 1, 4; IQ_INT1: ports 2, 3, 5), 32 slots and 4 enqueue lanes each.
// Dispatch steers CSR/DIV to IQ_INT, I2F to IQ_INT1, and balances BR and remaining INT uops via a 1-FF alternating toggle.
constexpr int IQ_INT_SIZE = 32;
// Per-IQ enqueue (dispatch write-port) width per cycle; default = about the IQ issue-port count (EXP-014).
constexpr int IQ_INT_ENQ_WIDTH = 4;
#ifndef CFG_STD_IQ_ENQ_WIDTH
#define CFG_STD_IQ_ENQ_WIDTH 4
#endif
// F/D (FP=1) issue queue and unit latencies (EXP-030; all of them are starting values to be calibrated).  CFG_FP_*_LAT is the
// issue-to-issue interval of a dependent uop (what a dependent chain measures: 4 = a dependent fadd.d issues 4 cycles after the
// previous one).  Like MUL / DIV the delayed wake-up costs one cycle on top of the unit latency, so the model latency used inside
// (FP_*_LAT below) is CFG - 1 and the minimum is 3.  The units are pipelined (one new uop per cycle) except fdiv / fsqrt.
#ifndef CFG_FP_IQ_SIZE
#define CFG_FP_IQ_SIZE 32
#endif
#ifndef CFG_FP_IQ_ENQ_WIDTH
#define CFG_FP_IQ_ENQ_WIDTH 4
#endif
#ifndef CFG_FP_FMA_LAT
#define CFG_FP_FMA_LAT 7     // fadd / fsub / fmul / fmadd family (S and D); 6-stage fp_fma_core (FP_FMA_LAT = 6)
#endif
#ifndef CFG_FP_MISC_LAT
#define CFG_FP_MISC_LAT 3    // fsgnj, fmin/fmax, fcmp, fclass, fcvt inside FP, FP -> integer
#endif
#ifndef CFG_FP_I2F_LAT
#define CFG_FP_I2F_LAT 3     // integer -> FP moves and conversions (issued from an integer port)
#endif
#ifndef CFG_FP_FDIV_S_LAT
#define CFG_FP_FDIV_S_LAT 17
#endif
#ifndef CFG_FP_FDIV_D_LAT
#define CFG_FP_FDIV_D_LAT 32
#endif
#ifndef CFG_FP_FSQRT_S_LAT
#define CFG_FP_FSQRT_S_LAT 14
#endif
#ifndef CFG_FP_FSQRT_D_LAT
#define CFG_FP_FSQRT_D_LAT 28
#endif
constexpr int FP_FMA_LAT = CFG_FP_FMA_LAT - 1, FP_MISC_LAT = CFG_FP_MISC_LAT - 1, FP_I2F_LAT = CFG_FP_I2F_LAT - 1;
constexpr int FP_FDIV_S_LAT = CFG_FP_FDIV_S_LAT - 1, FP_FDIV_D_LAT = CFG_FP_FDIV_D_LAT - 1;
constexpr int FP_FSQRT_S_LAT = CFG_FP_FSQRT_S_LAT - 1, FP_FSQRT_D_LAT = CFG_FP_FSQRT_D_LAT - 1;
static_assert(FP_FMA_LAT >= 2 && FP_MISC_LAT >= 2 && FP_I2F_LAT >= 2, "CFG_FP_*_LAT must be >= 3 (a model latency of 1 would be a fast wake-up)");
enum { ISSUE_PORT_COUNTER_BASE = __COUNTER__ };
#define PORT_CFG(mask) {(__COUNTER__ - ISSUE_PORT_COUNTER_BASE - 1), (mask)}

// Port order matters: IQs bind by base + offset.
// Keep similar ports adjacent.
// CSR is currently hard-bound to Port 0, so Port 0 must include OP_MASK_CSR.
constexpr IssuePortConfigInfo GLOBAL_ISSUE_PORT_CONFIG[] = {
    PORT_CFG(OP_MASK_ALU | OP_MASK_MUL |
             OP_MASK_CSR), // Port 0: ALU + MUL + CSR
    PORT_CFG(OP_MASK_ALU | OP_MASK_DIV), // Port 1: ALU + DIV (single Radix-16 early-out divider)
    PORT_CFG(OP_MASK_ALU | OP_MASK_MUL | OP_MASK_I2F), // Port 2: ALU + MUL + integer -> FP
    PORT_CFG(OP_MASK_ALU | OP_MASK_I2F), // Port 3: ALU + integer -> FP
#if CFG_PLAIN_ALU_PORTS >= 1
    PORT_CFG(OP_MASK_ALU | OP_MASK_BR), // Port 4: ALU + BRU + PC-ALU (IQ_INT)
#endif
#if CFG_PLAIN_ALU_PORTS >= 2
    PORT_CFG(OP_MASK_ALU | OP_MASK_BR), // Port 5: ALU + BRU + PC-ALU (IQ_INT1)
#endif
// shared memory issue ports: CFG_LD_PORTS + CFG_STA_PORTS - CFG_LSU_AGU_SHARED physical AGUs
// order: load-only, shared (load | STA, load priority on conflict), STA-only
#if (CFG_LD_PORTS - CFG_LSU_AGU_SHARED) >= 1
    PORT_CFG(OP_MASK_LD),
#endif
#if (CFG_LD_PORTS - CFG_LSU_AGU_SHARED) >= 2
    PORT_CFG(OP_MASK_LD),
#endif
#if (CFG_LD_PORTS - CFG_LSU_AGU_SHARED) >= 3
    PORT_CFG(OP_MASK_LD),
#endif
#if (CFG_LD_PORTS - CFG_LSU_AGU_SHARED) >= 4
    PORT_CFG(OP_MASK_LD),
#endif
#if CFG_LSU_AGU_SHARED >= 1
    PORT_CFG(OP_MASK_LD | OP_MASK_STA),
#endif
#if CFG_LSU_AGU_SHARED >= 2
    PORT_CFG(OP_MASK_LD | OP_MASK_STA),
#endif
#if CFG_LSU_AGU_SHARED >= 3
    PORT_CFG(OP_MASK_LD | OP_MASK_STA),
#endif
#if CFG_LSU_AGU_SHARED >= 4
    PORT_CFG(OP_MASK_LD | OP_MASK_STA),
#endif
#if (CFG_STA_PORTS - CFG_LSU_AGU_SHARED) >= 1
    PORT_CFG(OP_MASK_STA),
#endif
#if (CFG_STA_PORTS - CFG_LSU_AGU_SHARED) >= 2
    PORT_CFG(OP_MASK_STA),
#endif
#if (CFG_STA_PORTS - CFG_LSU_AGU_SHARED) >= 3
    PORT_CFG(OP_MASK_STA),
#endif
#if (CFG_STA_PORTS - CFG_LSU_AGU_SHARED) >= 4
    PORT_CFG(OP_MASK_STA),
#endif
#if CFG_STD_PORTS >= 1
    PORT_CFG(OP_MASK_STD),
#endif
#if CFG_STD_PORTS >= 2
    PORT_CFG(OP_MASK_STD),
#endif
#if CFG_STD_PORTS >= 3
    PORT_CFG(OP_MASK_STD),
#endif
#if CFG_STD_PORTS >= 4
    PORT_CFG(OP_MASK_STD),
#endif
    // F/D issue ports (last: the FP queue binds by base + offset): two FMA pipes, a divide / square-root unit; all three
    // also take the miscellaneous FP operations (each as its own unit, so a long divide does not block them)
    PORT_CFG(OP_MASK_FMA | OP_MASK_FMISC),
    PORT_CFG(OP_MASK_FMA | OP_MASK_FMISC),
    PORT_CFG(OP_MASK_FDIV | OP_MASK_FMISC),
};
#undef PORT_CFG

constexpr int ISSUE_WIDTH =
    sizeof(GLOBAL_ISSUE_PORT_CONFIG) / sizeof(GLOBAL_ISSUE_PORT_CONFIG[0]);

constexpr uint64_t get_port_capability(int port_idx) {
  for (const auto &cfg : GLOBAL_ISSUE_PORT_CONFIG) {
    if (cfg.port_idx == port_idx)
      return cfg.support_mask;
  }
  return 0;
}

constexpr int count_ports_with_mask(uint64_t mask) {
  int count = 0;
  for (const auto &cfg : GLOBAL_ISSUE_PORT_CONFIG) {
    if (cfg.support_mask & mask)
      count++;
  }
  return count;
}

constexpr int find_first_port_with_mask(uint64_t mask) {
  for (int i = 0; i < ISSUE_WIDTH; i++) {
    if (GLOBAL_ISSUE_PORT_CONFIG[i].support_mask & mask)
      return i;
  }
  return -1;
}

// ============================================================
// Dispatch / Queue Width
// ============================================================

constexpr int MAX_IQ_DISPATCH_WIDTH = DECODE_WIDTH;
constexpr int MAX_STQ_DISPATCH_WIDTH = DECODE_WIDTH;
constexpr int MAX_LDQ_DISPATCH_WIDTH = DECODE_WIDTH;
constexpr int MAX_UOPS_PER_INST = 2;

// ============================================================
// Backend Functional Units / Queue Capacity
// ============================================================

constexpr int ALU_NUM = count_ports_with_mask(OP_MASK_ALU);
constexpr int PC_ALU_NUM = 0;  // Ports 4 and 5 share their FTQ PC ports between BRU and src1_is_pc ALU uops
constexpr int BRU_NUM = count_ports_with_mask(OP_MASK_BR);
constexpr int FTQ_PRF_PC_PORT_NUM = BRU_NUM;
constexpr int FTQ_ROB_PC_PORT_NUM = 1;
#ifndef CONFIG_STQ_SIZE
#define CONFIG_STQ_SIZE 64
#endif
static_assert(CONFIG_STQ_SIZE > 0, "CONFIG_STQ_SIZE must be positive");
constexpr int STQ_SIZE = CONFIG_STQ_SIZE;
#ifndef CFG_LDQ_SIZE
#define CFG_LDQ_SIZE 64
#endif
constexpr int LDQ_SIZE = CFG_LDQ_SIZE;  // dispatch load metadata table slots
#ifndef CFG_LSU_RQ_SIZE
#define CFG_LSU_RQ_SIZE 24
#endif
constexpr int LSU_RQ_SIZE = CFG_LSU_RQ_SIZE;  // physical active/replay load queue depth
#ifndef CFG_LSU_RAWQ_SIZE
#define CFG_LSU_RAWQ_SIZE 64
#endif
constexpr int LSU_RAWQ_SIZE = CFG_LSU_RAWQ_SIZE;  // physical sidecar RAW violation check queue depth
// Multiplier: pipelined, fixed latency; divider: iterative, fixed latency.  The divider does 2 restoring steps per cycle
// (RTL div_core: STEPS = XLEN / LAT), so the latency grows with the operand width: 16 cycles for 32 bits, 32 for 64 bits.  The
// 64x64 multiplier gets one more pipeline stage than the 32x32 one.  The *W instructions use the same units and latencies.
#ifndef CONFIG_MUL_LATENCY
#define CONFIG_MUL_LATENCY 3
#endif
#ifndef CONFIG_DIV_LATENCY
#define CONFIG_DIV_LATENCY 35
#endif
constexpr int MUL_MAX_LATENCY = CONFIG_MUL_LATENCY;
constexpr int DIV_MAX_LATENCY = CONFIG_DIV_LATENCY;
// Radix-4 (2 bits/cycle) early-out divider: latency is 3..33 cycles (1 accept + 1..32 run cycles; min 3 for pure-FF wb_in2).
constexpr int div_latency(bool word) { return (word) ? 17 : DIV_MAX_LATENCY; }

// LSU / TLB config derived from issue port layout.
constexpr int LSU_STA_COUNT = count_ports_with_mask(OP_MASK_STA);
constexpr int LSU_LDU_COUNT = count_ports_with_mask(OP_MASK_LD);
constexpr int LSU_AGU_COUNT = count_ports_with_mask(OP_MASK_LD | OP_MASK_STA);
static_assert(LSU_AGU_COUNT == LSU_STA_COUNT + LSU_LDU_COUNT - LSU_AGU_SHARED, "LSU_AGU_COUNT");
static_assert(LSU_AGU_SHARED >= 0 && LSU_AGU_SHARED <= LSU_LDU_COUNT && LSU_AGU_SHARED <= LSU_STA_COUNT, "LSU_AGU_SHARED");
constexpr int LSU_LDU_WIDTH = clog2(LSU_LDU_COUNT);
constexpr int LSU_SDU_COUNT = count_ports_with_mask(OP_MASK_STD);
constexpr int LSU_LOAD_WB_WIDTH = LSU_LDU_COUNT;
constexpr int ITLB_ENTRIES = 64;
constexpr int DTLB_ENTRIES = 64;
constexpr int DTLB_WALK_SLOTS = 4;
constexpr int L2TLB_ENTRIES = 2048;
constexpr int L2TLB_WAYS = 4;
constexpr int L2TLB_SP_ENTRIES = 8;
constexpr int L2TLB_PWC_ENTRIES = 32;

// F/D: wake-up channels of the delayed FP wake-ups (one result per FP unit and cycle at most: 3 FP ports (FMA/MISC or DIV each
// completing one uop per cycle in the worst case counted per unit) + 2 integer ports with I2F; 8 is a safe bound)
constexpr int FPW_CH = 8;
constexpr int MAX_WAKEUP_PORTS =
    LSU_LOAD_WB_WIDTH + count_ports_with_mask(OP_MASK_ALU) +
    count_ports_with_mask(OP_MASK_MUL) + count_ports_with_mask(OP_MASK_DIV) +
    FPW_CH;

// ============================================================
// Derived Port Bases
// ============================================================

constexpr int IQ_ALU_PORT_BASE = find_first_port_with_mask(OP_MASK_ALU);
constexpr int IQ_AGU_PORT_BASE = find_first_port_with_mask(OP_MASK_LD | OP_MASK_STA);
constexpr int IQ_STD_PORT_BASE = find_first_port_with_mask(OP_MASK_STD);
constexpr int IQ_BR_PORT_BASE = find_first_port_with_mask(OP_MASK_BR);
constexpr int IQ_FP_PORT_BASE = find_first_port_with_mask(OP_MASK_FPQ);

// Register write-back bus (EXP-046): one lane per result source that can write a register, numbered by lane, not by issue port.
// Lanes 0 .. ALU_NUM-1: the ALU ports (issue port IQ_ALU_PORT_BASE + i; ports 2 and 3 also carry I2F results to the FP file);
// then the LSU load write-backs (loads and SC); then the FP issue ports (FP results, and integer results of fmv.x / fcvt.w /
// fcmp / fclass). The store-address, store-data and branch ports never write a register and have no lane (their completions go
// to the ROB only). The integer file has one write port per lane; the FP file is written by the load lanes and the FP-unit / I2F
// lanes, which the issue stage limits to FP_WB_PORTS writes per cycle (EXP-032).
constexpr int WB_ALU_BASE = 0;
constexpr int WB_LD_BASE = WB_ALU_BASE + ALU_NUM;
constexpr int WB_FP_BASE = WB_LD_BASE + LSU_LOAD_WB_WIDTH;
constexpr int WB_LANES = WB_FP_BASE + count_ports_with_mask(OP_MASK_FPQ);

// ROB completion channels: one per ALU/BRU, LDU, STA, SDU, and FP port (BRU shares Ports 4 & 5 with ALU; loads and STAs share physical AGUs but complete independently).
constexpr int ROB_WB_ALU_BASE = 0;
constexpr int ROB_WB_LD_BASE = ROB_WB_ALU_BASE + ALU_NUM;
constexpr int ROB_WB_STA_BASE = ROB_WB_LD_BASE + LSU_LDU_COUNT;
constexpr int ROB_WB_STD_BASE = ROB_WB_STA_BASE + LSU_STA_COUNT;
constexpr int ROB_WB_FP_BASE = ROB_WB_STD_BASE + LSU_SDU_COUNT;
constexpr int ROB_WB_WIDTH = ROB_WB_FP_BASE + count_ports_with_mask(OP_MASK_FPQ);

// ============================================================
// Derived Counts
// ============================================================

constexpr int calculate_total_fu_count() {
  int total = 0;
  uint64_t major_masks[] = {OP_MASK_ALU, OP_MASK_CSR, OP_MASK_MUL,
                            OP_MASK_DIV, OP_MASK_BR,  OP_MASK_LD | OP_MASK_STA,
                            OP_MASK_STD,
                            OP_MASK_FMA, OP_MASK_FMISC, OP_MASK_FDIV, OP_MASK_I2F};
  for (const auto &cfg : GLOBAL_ISSUE_PORT_CONFIG) {
    for (uint64_t m : major_masks) {
      if (cfg.support_mask & m)
        total++;
    }
  }
  return total;
}
constexpr int TOTAL_FU_COUNT = calculate_total_fu_count();

// ============================================================
// IQ Static Configuration
// ============================================================

constexpr IQStaticConfig GLOBAL_IQ_CONFIG[] = {
    {IQ_INT, IQ_INT_SIZE, IQ_INT_ENQ_WIDTH,
     OP_MASK_ALU | OP_MASK_MUL | OP_MASK_DIV | OP_MASK_CSR | OP_MASK_BR, IQ_ALU_PORT_BASE, 3, 0x13},   // ports 0, 1, 4
    {IQ_MEM, IQ_MEM_SIZE, IQ_MEM_ENQ_WIDTH, OP_MASK_LD | OP_MASK_STA, IQ_AGU_PORT_BASE,
     LSU_AGU_COUNT},
    {IQ_STD, CFG_STD_IQ_SIZE, CFG_STD_IQ_ENQ_WIDTH, OP_MASK_STD, IQ_STD_PORT_BASE,
     count_ports_with_mask(OP_MASK_STD)},
    {IQ_FP, CFG_FP_IQ_SIZE, CFG_FP_IQ_ENQ_WIDTH, OP_MASK_FPQ, IQ_FP_PORT_BASE, count_ports_with_mask(OP_MASK_FPQ)},
    {IQ_INT1, IQ_INT_SIZE, IQ_INT_ENQ_WIDTH,
     OP_MASK_ALU | OP_MASK_MUL | OP_MASK_I2F | OP_MASK_BR, IQ_ALU_PORT_BASE, 3, 0x2c}    // ports 2, 3, 5
};

// per-queue enqueue widths (dispatch write ports per cycle), exported for the RTL config package
constexpr int IQ_STD_ENQ_WIDTH = CFG_STD_IQ_ENQ_WIDTH;
static_assert(IQ_INT_ENQ_WIDTH <= DECODE_WIDTH && IQ_MEM_ENQ_WIDTH <= DECODE_WIDTH &&
                  IQ_STD_ENQ_WIDTH <= DECODE_WIDTH,
              "IQ enqueue width must be <= DECODE_WIDTH");


constexpr int calculate_max_iq_size() {
  int max_size = 0;
  for (const auto &cfg : GLOBAL_IQ_CONFIG) {
    if (cfg.size > max_size) {
      max_size = cfg.size;
    }
  }
  return max_size;
}

constexpr int MAX_IQ_SIZE = calculate_max_iq_size();
constexpr int IQ_READY_NUM_WIDTH = bit_width_for_count(MAX_IQ_SIZE + 1);
constexpr int IQ_LD_READY_NUM_WIDTH = bit_width_for_count(IQ_LD_SIZE + 1);
constexpr int IQ_STA_READY_NUM_WIDTH = bit_width_for_count(IQ_STA_SIZE + 1);


constexpr int LSU_REPLAY_WAIT_CYCLES = 4;
constexpr int LSU_WAIT_MSHR_FILL = 1;


// ============================================================
// Global Sanity Checks
// ============================================================

static_assert(STQ_SIZE > 0, "STQ_SIZE must be positive");
static_assert(LDQ_SIZE > 0, "LDQ_SIZE must be positive");
static_assert(ROB_NUM % ROB_BANK_NUM == 0,
              "ROB_NUM must be a multiple of ROB_BANK_NUM");
static_assert(DECODE_WIDTH == ROB_BANK_NUM,
              "DECODE_WIDTH must be <= ROB_BANK_NUM for ROB row enqueue");
static_assert(PRF_NUM >= ARF_NUM,
              "PRF_NUM must be greater than or equal to ARF_NUM");
static_assert(PRF_LO_BITS >= 32 && PRF_LO_BITS < XLEN,
              "PRF_LO_BITS must be in [32, XLEN)");
static_assert(PRF_HI_POOL_NUM > ARF_NUM && PRF_HI_REACH_NUM >= ARF_NUM,
              "PRF_HI_POOL_NUM and PRF_HI_REACH_NUM must support all architectural GPRs for deadlock freedom");
static_assert(PRF_HI_BWR_PORTS >= 1 && PRF_HI_BWR_PORTS <= ALU_NUM + LSU_LOAD_WB_WIDTH + 1,
              "PRF_HI_BWR_PORTS must be in [1, INT_WB_LANES]");
static_assert(PRF_HI_SWR_PORTS >= 1 && PRF_HI_SWR_PORTS <= ALU_NUM + LSU_LOAD_WB_WIDTH + 1,
              "PRF_HI_SWR_PORTS must be in [1, INT_WB_LANES]");
static_assert(PRF_HI_THRESH >= 0 && PRF_HI_THRESH <= PRF_HI_REACH_NUM,
              "PRF_HI_THRESH must be in [0, PRF_HI_REACH_NUM]");
static_assert(COMMIT_WIDTH == DECODE_WIDTH,
              "COMMIT_WIDTH must be <= DECODE_WIDTH");
static_assert(MAX_BR_PER_CYCLE > 0, "MAX_BR_PER_CYCLE must be positive");
static_assert(MAX_BR_PER_CYCLE <= MAX_BR_NUM,
              "MAX_BR_PER_CYCLE must be <= MAX_BR_NUM");
static_assert(ICACHE_LINE_SIZE > 0, "ICACHE_LINE_SIZE must be positive");
static_assert((ICACHE_LINE_SIZE % 4) == 0,
              "ICACHE_LINE_SIZE must be word-aligned (multiple of 4 bytes)");
static_assert(is_power_of_two_u64(ICACHE_LINE_SIZE),
              "ICACHE_LINE_SIZE must be a power of two");
static_assert(FETCH_BYTES <= ICACHE_LINE_SIZE,
              "FETCH_BYTES must be <= ICACHE_LINE_SIZE");
static_assert(ICACHE_WAY_NUM > 0, "ICACHE_WAY_NUM must be positive");
static_assert(ICACHE_OFFSET_BITS > 0, "ICACHE_OFFSET_BITS must be positive");
static_assert(ICACHE_INDEX_BITS > 0, "ICACHE_INDEX_BITS must be positive");
static_assert(ICACHE_WORD_NUM == ICACHE_LINE_SIZE / 4,
              "ICACHE_WORD_NUM must match ICACHE_LINE_SIZE / 4");
static_assert(ICACHE_TAG_BITS > 0, "ICACHE_TAG_BITS must be positive");
static_assert(ICACHE_SET_NUM > 0, "ICACHE_SET_NUM must be positive");
static_assert(ICACHE_TAG_MASK != 0, "ICACHE_TAG_MASK must be non-zero");
static_assert(CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES > 0,
              "CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES must be positive");
static_assert((CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES % 4) == 0,
              "CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES must be word-aligned");
static_assert(CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES <= 64,
              "CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES exceeds 64B bridge support");
static_assert(ICACHE_LINE_SIZE <= CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES,
              "ICACHE_LINE_SIZE exceeds AXI upstream write payload width");
static_assert(DCACHE_LINE_SIZE <= CONFIG_AXI_KIT_MAX_WRITE_TRANSACTION_BYTES,
              "DCACHE_LINE_SIZE exceeds AXI upstream write payload width");
static_assert(CONFIG_AXI_KIT_AXI_ID_WIDTH > 0,
              "CONFIG_AXI_KIT_AXI_ID_WIDTH must be positive");
static_assert(CONFIG_AXI_KIT_AXI_ID_WIDTH <= 7,
              "CONFIG_AXI_KIT_AXI_ID_WIDTH must stay <= 7; 0xFF is reserved as invalid ID");
static_assert(CONFIG_AXI_KIT_MAX_OUTSTANDING <=
                  (1u << CONFIG_AXI_KIT_AXI_ID_WIDTH),
              "CONFIG_AXI_KIT_MAX_OUTSTANDING exceeds available AXI IDs");
static_assert(CONFIG_AXI_KIT_MAX_READ_OUTSTANDING_PER_MASTER <=
                  CONFIG_AXI_KIT_MAX_OUTSTANDING,
              "CONFIG_AXI_KIT_MAX_READ_OUTSTANDING_PER_MASTER exceeds total outstanding budget");
static_assert(CONFIG_AXI_KIT_MAX_WRITE_OUTSTANDING <=
                  (1u << CONFIG_AXI_KIT_AXI_ID_WIDTH),
              "CONFIG_AXI_KIT_MAX_WRITE_OUTSTANDING exceeds available AXI IDs");
static_assert(DCACHE_LINE_SIZE > 0, "DCACHE_LINE_SIZE must be positive");
static_assert((DCACHE_LINE_SIZE % 4) == 0,
              "DCACHE_LINE_SIZE must be word-aligned (multiple of 4 bytes)");
static_assert(is_power_of_two_u64(DCACHE_LINE_SIZE),
              "DCACHE_LINE_SIZE must be a power of two");
static_assert(DCACHE_WAYS_NUM > 0, "DCACHE_WAYS must be positive");
static_assert(DCACHE_OFFSET_BITS > 0, "DCACHE_OFFSET_BITS must be positive");
static_assert(DCACHE_TAG_BITS > 0, "DCACHE_TAG_BITS must be positive");
static_assert(DCACHE_MSHR_ENTRIES > 0, "DCACHE_MSHR_ENTRIES must be positive");
static_assert(DCACHE_MSHR_ST_POOL_ENTRIES > 0 &&
                  DCACHE_MSHR_ST_POOL_ENTRIES <= DCACHE_MSHR_ENTRIES &&
                  is_power_of_two_u64(DCACHE_MSHR_ST_POOL_ENTRIES),
              "DCACHE_MSHR_ST_POOL_ENTRIES must be a power of two in (0, DCACHE_MSHR_ENTRIES]");
static_assert(DCACHE_WB_ENTRIES > 0, "DCACHE_WB_ENTRIES must be positive");
static_assert(LSU_LDU_COUNT <= LSU_AGU_COUNT,
              "LSU_LDU_COUNT must be <= LSU_AGU_COUNT");
static_assert(LSU_STA_COUNT <= LSU_AGU_COUNT,
              "LSU_STA_COUNT must be <= LSU_AGU_COUNT");
static_assert(ALU_NUM > 0, "ALU_NUM must be positive");
static_assert(BRU_NUM > 0, "BRU_NUM must be positive");
static_assert(IQ_ALU_PORT_BASE >= 0, "IQ_ALU_PORT_BASE not found");
static_assert(IQ_AGU_PORT_BASE >= 0, "IQ_AGU_PORT_BASE not found");
static_assert(IQ_STD_PORT_BASE >= 0, "IQ_STD_PORT_BASE not found");
static_assert(IQ_BR_PORT_BASE >= 0, "IQ_BR_PORT_BASE not found");
static_assert(DTLB_ENTRIES > 0, "DTLB_ENTRIES must be positive");
static_assert(ITLB_ENTRIES > 0, "ITLB_ENTRIES must be positive");

// ============================================================
// Bit Width Definitions
// ============================================================

constexpr int AREG_IDX_WIDTH = 5;
constexpr int PRF_IDX_WIDTH = clog2(TAG_NUM);
constexpr int ROB_IDX_WIDTH = clog2(ROB_NUM);
constexpr int STQ_IDX_WIDTH = clog2(STQ_SIZE);
constexpr int LDQ_IDX_WIDTH = clog2(LDQ_SIZE);
constexpr int LSU_RQ_IDX_WIDTH = clog2(LSU_RQ_SIZE);
constexpr int LSU_RAWQ_IDX_WIDTH = clog2(LSU_RAWQ_SIZE);
constexpr int CSR_IDX_WIDTH = 12; // Standard RISC-V CSR address width
constexpr int FTQ_IDX_WIDTH = clog2(FTQ_SIZE);
constexpr int FTQ_OFFSET_WIDTH = clog2(BACKEND_FETCH_WIDTH);

// ============================================================
// MMIO Address Space
// ============================================================

constexpr uint32_t UART_ADDR_BASE = 0x10000000;
constexpr uint32_t UART_MMIO_SIZE = 0x00000100;
constexpr uint32_t XPS_INTC_ADDR_BASE = 0x1fb00000;
constexpr uint32_t XPS_INTC_MMIO_SIZE = 0x00001000;
constexpr uint32_t BOOT_IO_BASE = 0x00000000;
constexpr uint32_t BOOT_IO_SIZE = 0x00100000;
constexpr uint32_t TIMER_BASE = 0x1fd0e000;
constexpr uint32_t TIMER_MMIO_SIZE = 0x00000100;
constexpr uint32_t TIMER_LOW_ADDR = 0x1fd0e000;
constexpr uint32_t TIMER_HIGH_ADDR = 0x1fd0e004;
constexpr uint32_t TIMER_CMP_LOW_ADDR = 0x1fd0e008;
constexpr uint32_t TIMER_CMP_HIGH_ADDR = 0x1fd0e00c;
constexpr uint32_t OPENSBI_TIMER_BASE = TIMER_BASE;
constexpr uint32_t OPENSBI_TIMER_MMIO_SIZE = TIMER_MMIO_SIZE;
constexpr uint32_t OPENSBI_TIMER_LOW_ADDR = TIMER_LOW_ADDR;
constexpr uint32_t OPENSBI_TIMER_HIGH_ADDR = TIMER_HIGH_ADDR;
constexpr uint32_t OPENSBI_TIMERCMP_LOW_ADDR = TIMER_CMP_LOW_ADDR;
constexpr uint32_t OPENSBI_TIMERCMP_HIGH_ADDR = TIMER_CMP_HIGH_ADDR;
constexpr uint32_t OCSDC_ADDR_BASE = 0x1fe10000;
constexpr uint32_t OCSDC_MMIO_SIZE = 0x00000100;
// Cacheable memory: the whole SDRAM window [0x40000000, 0x50000000) and the whole DDR window [0x80000000, 2^PA_BITS);
// everything else is MMIO. The uncached-RAM windows (0x4ff00000, 0x87f00000 and 0xfff00000, 1 MB each, left over from an
// SoC DMA / cache coherence workaround and accessed as MMIO) are gone: Linux handed such pages to user programs.
constexpr uint32_t SIM_CACHE_ADDR_1_MIN = 0x40000000;
constexpr uint32_t SIM_CACHE_ADDR_1_MAX = 0x50000000;
constexpr uint64_t SIM_CACHE_ADDR_2_MIN = 0x80000000ULL;  // up to PADDR_LIMIT (2^PA_BITS)
// ---- RTL-only parameters --------------------------------------------------------------------------------------------
// Exported to the RTL by rtl/harness/tools/gen_cfg_pkg.py (rtl/common/ttg_cfg_pkg.sv); the model does not read them.
constexpr int XLEN_BITS = XLEN;
constexpr int IQ_STD_SIZE = CFG_STD_IQ_SIZE;
constexpr int LSU_LOAD_WINDOW_WIDTH = LSU_LDU_COUNT * 5;
constexpr int LSU_STORE_WINDOW_WIDTH = LSU_STA_COUNT * 5;
constexpr int LSU_REPLAY_WAIT_CYCLES_WIDTH = clog2(LSU_REPLAY_WAIT_CYCLES + 1);

// ---- BPU BTB-X (Smart-uFTB: 32x8w Compact 2-Slot FF uFTB + 2048x4 4-Bank 1RW Main FTB + FarHi-16) ----
constexpr int BPU_FTB0_SETS = 32;
constexpr int BPU_FTB0_WAYS = 8;
constexpr int BPU_FTB0_TAGB = 13;
constexpr int BPU_FTB0_TGTB = 20;
constexpr int BPU_FTB1_SETS = 2048;
constexpr int BPU_FTB1_WAYS = 4;
constexpr int BPU_FTB1_BANKS = 4;
constexpr int BPU_FTB1_TAGB = 13;
constexpr int BPU_FAR_HI_N = 16;

// ---- BPU 3-Block Ahead FTB (AFTB-4K 8-Way 1-Bank 1RW: 512x8w -> 12x sm12_hsrf_512x72_wm, S2 FastFill only) ----
constexpr int BPU_AFTB_SETS = 512;      // 512 sets x 8 ways = 4096 entries (PC-only index)
constexpr int BPU_AFTB_WAYS = 8;        // 8-way associativity (8 x 108b = 864b = 12 x 72b)
constexpr int BPU_AFTB_BANKS = 1;       // 1-bank 1RW (Prediction Always Wins + WrBuf=4)
constexpr int BPU_AFTB_TAGB = 13;       // 13-bit folded cur_base tag (exact 108b/way BTB-X)
constexpr int BPU_AFTB_WRBUF = 4;       // 4-entry 1RW write buffer FIFO
constexpr int BPU_AFTB_WRB_N = 8;       // 8-entry tag-only WRBypass CAM

// ---- BPU Unified S3 Late-Override (Skew-TAGE + BackTAGE 4t + Compact SC + LoopPredHw) ----
constexpr int BPU_HR_BITS = 1024;       // Unified circular GHR ring (ExTAGE L<=178, SC L<=40, BackTAGE L<=700)
constexpr int BPU_EX_TAGE_SLOTS = 2;    // S1a Folded 2-Slot Skew-TAGE (logical 0..3 -> phys (k&1)^pb + tag[10]^(k>=2))
constexpr int BPU_EX_TAGE_BANKS = 2;    // S1a 2-Bank per-way Write-Wins 1RW (1024x32b -> 24 x sm12_hssram_1024x32_wm)
static_assert(BPU_EX_TAGE_SLOTS == 2 && BPU_EX_TAGE_BANKS == 2,
              "S1a u_ah_ex_tage uses Folded 2-Slot + 2-Bank Write-Wins (24 x 1024x32_wm)");
constexpr int BPU_BT_TN = 4;            // BackTAGE tagged tables (L={80,180,360,700})
constexpr int BPU_BT_SETS = 512;        // BackTAGE sets/table (512 x 2w -> 8 x sm12_hsrf_512x72_wm)
constexpr int BPU_BT_WAYS = 2;          // BackTAGE ways/table
constexpr int BPU_BT_TAGB = 12;         // 12b tag + 3b cnt + 2b u = 17b/slot x 4 = 68b <= 72b
constexpr int BPU_BT_WRB_N = 8;         // 8-entry FF WRBypass per BackTAGE table
constexpr int BPU_BT_WRBUF_N = 4;       // 4-entry 1RW commit WrBuf FIFO (Predict-Always-Wins)
constexpr int BPU_SC_CTR_BITS = 5;      // 5-bit static SC counters ([-16,15], 0 wt_*_q)
constexpr int BPU_SC_BLKLHT_N = 64;     // 64 x 10b FF block-indexed LHT
constexpr int BPU_SC_BLKLHT_B = 10;     // 10-bit local history per block
constexpr int BPU_SC_RMW_Q = 4;         // Bounded 1RW RMW commit queue depth
constexpr int BPU_LOOP_SETS = 16;       // LoopPredHw: 16 sets x 4 ways = 64 FF entries
constexpr int BPU_LOOP_WAYS = 4;
constexpr int BPU_LOOP_TAGB = 14;       // 14-bit loop tag
constexpr int BPU_LOOP_ITERB = 14;      // 14-bit loop iteration counter
constexpr int BPU_LOOP_OVL_N = 16;      // 16-entry unique-loop speculative CAM overlay (O(1) clear)

// ---- L2 Spatial Prefetcher (S4c: MICRO'22 PMP-6.75K-Tagged replacing Bingo PHT) ----
constexpr int L2_PMP_OPT_N     = 64;    // 64 trigger-offset entries x 64 relative 5b counters (5 x sm12_hsrf_64x64_wm)
constexpr int L2_PMP_OPT_CBITS = 5;     // 5-bit saturating OPT counters (max=31, halve on cnt[0]==31)
constexpr int L2_PMP_PPT_SETS  = 128;   // 128 sets x 2 ways x (8b tag + 32 x 4b counters = 136b -> 2 x sm12_hsrf_128x136)
constexpr int L2_PMP_PPT_WAYS  = 2;
constexpr int L2_PMP_PPT_TAGB  = 8;
constexpr int L2_PMP_PPT_BLKS  = 32;    // 2-line coarsened relative blocks covering 64-line 4KB page
constexpr int L2_PMP_PPT_CBITS = 4;     // 4-bit saturating PPT counters (max=15, halve on cnt[0]==15)

// ---- Timely-Berti L1D / L2 Prefetcher (16x4w Set-Assoc DDELTAS=8 + S4b 2-Bank 1RW Hist RF + QOPT) ----
constexpr int PF_BERTI_SETS = 16;       // Berti PC delta table sets (16 x 4w = 64 entries)
constexpr int PF_BERTI_WAYS = 4;        // Berti PC delta table ways (3-bit Tree-PLRU)
constexpr int PF_BERTI_DDELTAS = 8;     // Delta slots per Berti PC entry (trimmed 16 -> 8)
constexpr int PF_BERTI_HSETS = 8;       // Berti history table sets (8 x 16w = 128 entries)
constexpr int PF_BERTI_HWAYS = 16;      // Berti history table ways (2-bank 1RW RF, 2 ways/cyc)
constexpr int PF_TS_SETS = 16;          // Timely-Stride table sets (16 x 4w = 64 entries)
constexpr int PF_TS_WAYS = 4;           // Timely-Stride associativity (3-bit Tree-PLRU)
constexpr int PF_TS_MAX_LA = 64;        // Timely-Stride max lookahead steps (QOPT: 32 -> 64)
constexpr int PF_TS_L2_MULT = 3;        // Timely-Stride L2 Far lookahead multiplier (QOPT: 2 -> 3)
constexpr int PF_XQ_N = 16;             // Shared cross-page DTLB translation queue depth (QOPT: 8 -> 16)
constexpr int PF_XQ_L2_LIM = 14;        // L2 Far cross-page queue admission limit (QOPT: 6 -> 14)
constexpr int L2_EXT_PF_Q_DEPTH = 32;   // L2 direct external prefetch queue depth (QOPT: 16 -> 32)
constexpr int L2_EXT_PF_BP_THR = 28;    // L2 ext_pf_q near-full backpressure threshold (QOPT: >= 28)
// A3b: L2 top-level 512b read-response FIFO depths (dc_r_q 16 -> 4, ic_{dem,pf}_q 8 -> 4)
constexpr int L2_UP_DC_RQ_DEPTH = 4;
constexpr int L2_UP_IC_RQ_DEPTH = 4;
static_assert(L2_UP_DC_RQ_DEPTH >= 2 && is_power_of_two_u64(L2_UP_DC_RQ_DEPTH),
              "L2_UP_DC_RQ_DEPTH must be a power of two >= 2");
static_assert(L2_UP_IC_RQ_DEPTH >= 2 && is_power_of_two_u64(L2_UP_IC_RQ_DEPTH),
              "L2_UP_IC_RQ_DEPTH must be a power of two >= 2");

#include "types.h"
