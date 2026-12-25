// BPU shared constants, history-symbol helpers, and FrontCore <-> BpuPipe I/O payloads.
// Predictor implementations live in BpuFtb.{h,cpp}, BPU_pipe.h / BpuPipe.cpp,
// BpuExTage.h, BpuBackTage.h, BpuSc.h, and BpuLoopHw.h.
#pragma once
#include "../frontend.h"
#include "../wire_types.h"
#include "BPU_configs.h"
#include <cstdint>

namespace bpuf {

constexpr int NB = BPU_BANK_NUM, FW = FETCH_WIDTH, CW = COMMIT_WIDTH, TN = TN_MAX;

// Global history holds one symbol of HSYM_BITS bits (folded from pc and target) per TAKEN branch.
constexpr int HSYM_BITS = 3;
inline uint8_t hist_sym(pc_t bpc, pc_t tgt) {
  constexpr int hs = HSYM_BITS;
  const uint32_t v = (bpc >> SLOT_SHIFT) ^ (tgt >> SLOT_SHIFT) ^ ((bpc >> SLOT_SHIFT) >> 7);
  uint32_t r = 0;
  for (int i = 0; i < 32; i += hs) r ^= (v >> i) & ((1u << hs) - 1);
  return uint8_t(r);
}

inline bool br_ind(int t) { return t == BR_IDIRECT || t == BR_ICALL; }
inline bool br_call(int t) { return t == BR_CALL || t == BR_ICALL; }

// Predecode-check result of the previous cycle: the block whose PTAB entry was checked, and when the checker asks
// for a flush, the history / RAS effect of the corrected block.
struct PdInfo {
  wire<1> valid = false, flush = false;
  uint8_t nbits = 0, bits = 0, ras_op = 0;
  target_addr_t ras_val = 0;
  wire<1> nb_valid = false;
  pc_t nb_pc = 0;
};

struct InputPayload {
  wire<1> refetch;
  fetch_addr_t refetch_address;
  wire<1> icache_read_ready;
  // Single-branch/cycle FTQ train_ptr drain packet (EXP-109)
  wire<1> train_valid;
  pc_t train_pc;
  wire<1> train_is_rvc;
  wire<1> train_actual_dir;
  br_type_t train_br_type;
  target_addr_t train_target;
  wire<1> train_pred_dir;
  uint16_t train_blk_id;
  // Single-block/cycle architectural history & RAS update (EXP-109)
  wire<1> arch_taken_valid;
  uint8_t arch_hsym;
  uint8_t arch_ras_op;
  target_addr_t arch_ras_val;
  PdInfo pd;
  wire<1> rf_valid;    // backend branch mispredict repair
  uint16_t rf_blk; uint8_t rf_slot, rf_type; pc_t rf_pc; wire<1> rf_is_rvc;
  wire<1> refetch_pd;  // refetch comes from the predecode checker (not the back end)
};

struct OutputPayload {
  fetch_addr_t fetch_address;
  wire<1> icache_read_valid;
  fetch_addr_t predict_next_fetch_address;
  wire<1> PTAB_write_enable;
  wire<1> out_pred_dir[FW];
  uint16_t out_blk_id = 0;
  pc_t out_pred_base_pc;
  wire<1> s3_valid;
  uint16_t s3_can_skip_mask;
};

}  // namespace bpuf
