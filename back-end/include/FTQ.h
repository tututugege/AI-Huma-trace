#pragma once
#include "config.h"
#include "wire_types.h"
#include <cstdint>

struct FTQEntry {
  // S0 fetch address (shared with ICache issue at ifu_ptr)
  fetch_addr_t fetch_addr = 0;
  wire<1> empty_blk = false;    // RVC=1 straddle-dropped 0-instruction block (skipped by comm_ptr)

  wire<XLEN> slot_pc[BACKEND_FETCH_WIDTH];
  wire<1> slot_rvc[BACKEND_FETCH_WIDTH];
  wire<XLEN> next_pc; // Predicted Target of the block (or mispred_target)
  wire<1> pred_taken_mask[BACKEND_FETCH_WIDTH];

  // BPU block metadata (matches ftq_bpu.sv: id_q + kind_q)
  uint16_t blk_id = 0;
  uint8_t slot_kind[BACKEND_FETCH_WIDTH] = {};

  // EXP-109 in-place training metadata (+21 bit/entry: need_train_mask[16] + end_off[4] + end_taken[1])
  uint16_t need_train_mask = 0;
  uint8_t end_off = 0;
  wire<1> end_taken = false;

  FTQEntry() {
    for (int i = 0; i < BACKEND_FETCH_WIDTH; i++) {
      slot_pc[i] = 0;
      slot_rvc[i] = false;
      pred_taken_mask[i] = false;
      slot_kind[i] = 0;
    }
    next_pc = 0;
  }
};
