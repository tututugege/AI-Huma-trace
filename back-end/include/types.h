#pragma once
#include "config.h"
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

// Standard library usings (kept for compatibility)
using std::cin;
using std::cout;
using std::dec;
using std::endl;
using std::hex;
using std::string;

// Legacy branch-mask alias used across LSU/dispatch paths.

// ==========================================
// [Instruction & Pipeline Definitions]
// ==========================================

enum InstType : uint8_t {
  NOP,
  JAL,
  JALR,
  ADD,
  BR,
  LOAD,
  STORE,
  CSR,
  FENCE,
  ECALL,
  EBREAK,
  WFI,
  SFENCE_VMA,
  FENCE_I,
  MRET,
  SRET,
  MUL,
  DIV,
  AMO,
  FPOP, // (not FP: that name is the F/D build macro)
  WRS_NTO,
  SFENCE_INVAL
};

constexpr int INST_TYPE_COUNT = SFENCE_INVAL + 1;
constexpr int INST_TYPE_WIDTH = bit_width_for_count(INST_TYPE_COUNT);

// AMO Operations (funct7[6:2])
namespace AmoOp {
constexpr uint8_t ADD  = 0b00000;
constexpr uint8_t SWAP = 0b00001;
constexpr uint8_t LR   = 0b00010;
constexpr uint8_t SC   = 0b00011;
constexpr uint8_t XOR  = 0b00100;
constexpr uint8_t OR   = 0b01000;
constexpr uint8_t AND  = 0b01100;
constexpr uint8_t MIN  = 0b10000;
constexpr uint8_t MAX  = 0b10100;
constexpr uint8_t MINU = 0b11000;
constexpr uint8_t MAXU = 0b11100;
} // namespace AmoOp

// ==========================================
// [Structs & Classes]
// ==========================================

// Debug sideband shared by InstInfo/MicroOp. Keep diag_val in hardware path.
struct DebugMeta {
  wire<XLEN> pc;
  int64_t inst_idx;
  wire<32> instruction;
  bool is_mmio;
};

struct TmaMeta {
  bool is_ret;
  bool mem_commit_is_load;
  bool mem_commit_is_store;
};

struct InstEntry;
// One instruction record for every pipeline stage (decode, rename, dispatch, issue, execute, ROB, commit).
// The pipeline registers hold a Uop = id + the few fields that change after creation. Everything written when a
// uop is created (decode, rename, dispatch) lives in a pool (UopS), indexed by the id: `u.imm`, `u.pc`...
// Dynamic fields stay in the entry (`u.br_mask`, `u.result`, ...), so the comb/seq double buffering keeps its
// meaning: a field that changes while the uop is in flight is never shared between the two copies.
struct UopS {
  wire<XLEN> pc;
  wire<XLEN> ftq_next_pc;
  DebugMeta dbg;
  wire<32> imm;
  wire<CSR_IDX_WIDTH> csr_idx;
  wire<PRF_IDX_WIDTH> src1_preg;
  wire<PRF_IDX_WIDTH> src2_preg;
  wire<PRF_IDX_WIDTH> src3_preg;
  wire<PRF_IDX_WIDTH> old_dest_preg;
  // written once, before the uop leaves its stage (rename: dest_preg; dispatch: the ROB / LSU slots and the ROB's
  // expected completion bits; decode: the top-down flags), read by every later copy through the id
  wire<PRF_IDX_WIDTH> dest_preg;
  wire<ROB_IDX_WIDTH> rob_idx;
  wire<ROB_CPLT_MASK_WIDTH> expect_mask;
  wire<AREG_IDX_WIDTH> dest_areg;
  wire<AREG_IDX_WIDTH> src1_areg;
  wire<AREG_IDX_WIDTH> src2_areg;
  wire<AREG_IDX_WIDTH> src3_areg;
  wire<FTQ_IDX_WIDTH> ftq_idx;
  wire<FTQ_OFFSET_WIDTH> ftq_offset;
  InstType type;
  wire<1> src1_en;
  wire<1> src2_en;
  wire<1> src3_en;
  wire<1> src1_is_pc;
  wire<1> src2_is_imm;
  wire<3> func3;
  wire<7> func7;
  wire<1> is_word;      // rv64 *W instruction (OP-IMM-32 / OP-32): a 32-bit operation (the divider needs half the iterations)
  wire<1> is_atomic;
  // F/D (FP=1): register domains and the third source of the fused multiply-add.  An areg number only names a register
  // together with its domain bit (f0 is a real register, x0 is not); the physical tags of the two domains are one number
  // space (config.h, FP_TAG_BASE).
  wire<1> dest_fp, src1_fp, src2_fp, src3_fp;
  wire<3> fp_cls;       // FpCls: which FP unit class the instruction needs (FP_NONE unless it is an OP-FP / fused instruction)
  wire<1> rob_flag;    // age comparison (ring wrap bit)
  wire<STQ_IDX_WIDTH> stq_idx;
  wire<1> stq_flag;
  wire<LDQ_IDX_WIDTH> ldq_idx;
  TmaMeta tma;
  wire<1> ftq_pred_taken;
  wire<1> is_rvc;       // 16-bit (compressed) instruction (RVC=1): pc + 2 instead of pc + 4
};

constexpr int UOP_POOL_SIZE = 65535;     // ring; far more than ROB + queues + front-end buffers + wrong-path waves in flight
constexpr int UOP_BLOCK = 4;             // an instruction owns [id] (decode/ROB) and [id+1..id+3] (its up to three dispatched uops, AMOs)
extern UopS uop_pool[UOP_POOL_SIZE];
uint16_t uop_alloc();                // fresh zeroed block of UOP_BLOCK pool entries (ring; entry 0 is the shared null entry)

struct Uop {
  wire<XLEN> diag_val{};  // Hardware: Shared field for instruction or pc_next
  wire<XLEN> result{};  // register-width value: load/ALU result, AGU address, store data
  uint16_t id{};
  wire<ROB_CPLT_MASK_WIDTH> cplt_mask{};
  UopType op{};           // this copy's operation (an SC reports through a load write-back)
  uint32_t dest_en : 1 = 0;      // this copy writes its destination (a faulting load's write-back does not)
  uint32_t mispred : 1 = 0;
  uint32_t br_taken : 1 = 0;
  uint32_t src1_busy : 1 = 0;
  uint32_t src2_busy : 1 = 0;
  uint32_t src3_busy : 1 = 0;
  uint32_t page_fault_inst : 1 = 0;
  uint32_t pf_inst_hi : 1 = 0;
  uint32_t page_fault_load : 1 = 0;
  uint32_t page_fault_store : 1 = 0;
  uint32_t misalign_load : 1 = 0;
  uint32_t misalign_store : 1 = 0;
  uint32_t illegal_inst : 1 = 0;
  uint32_t flush_pipe : 1 = 0;
  uint32_t flush_self : 1 = 0;  // LSU_RAWQ: memory-order violator refetches from its own pc without committing
  uint32_t rob_defer : 1 = 0;  // LSU memory-dependence speculation: PRF write / wake-up only, the ROB completion bit comes with a later write-back
  uint32_t ftq_is_last : 1 = 0;  // set on the mispredicting branch inside the ROB
  uint32_t is_mmio : 1 = 0;  // set when the LSU executes an MMIO access
  uint32_t early_woken : 1 = 0;  // the consumers of this load were already woken by the LSU (no PRF-register wake-up)

  UopS *operator->() const { return &uop_pool[id]; }

  InstEntry to_inst_entry(wire<1> valid) const;
};
using InstInfo = Uop;
using MicroOp = Uop;

struct InstEntry {
  wire<1> valid;
  InstInfo uop;
};

inline InstEntry Uop::to_inst_entry(wire<1> valid) const {
  InstEntry e;
  e.valid = valid;
  e.uop = *this;
  return e;
}

struct WakeInfo {
  wire<1> valid;
  wire<PRF_IDX_WIDTH> preg;
};

#include "PerfCount.h"

// Added to support Remote icache
enum class ExitReason { NONE, EBREAK, WFI, SIMPOINT };
class SimCpu;

class SimContext {
public:
  PerfCount perf;
  ExitReason exit_reason = ExitReason::NONE;
  bool is_ckpt = false;
  uint64_t ckpt_warmup_commit_target = 0;
  uint64_t ckpt_measure_commit_target = 0;
  // Front-door checkpoint restore: the restore program is still running; the measurement starts at its mret
  bool front_door_pending = false;
  SimCpu *cpu = nullptr;
  void run_interrupt_hook();
};
