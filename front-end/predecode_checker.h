#ifndef PREDCODE_CHECKER_H
#define PREDCODE_CHECKER_H

#include "frontend.h"
#include "front_IO.h"
#include "predecode.h"

struct PredecodeCheckerIn {
  // from PTAB
  wire<1> predict_dir[FETCH_WIDTH];
  fetch_addr_t predict_next_fetch_address;
  // from instFIFO
  predecode_type_t predecode_type[FETCH_WIDTH];
  target_addr_t predecode_target_address[FETCH_WIDTH];
  pc_t seq_next_pc;
};

struct PredecodeCheckerOut {
    wire<1> predict_dir_corrected[FETCH_WIDTH];
    fetch_addr_t predict_next_fetch_address_corrected;
    wire<1> predecode_flush_enable;
};

// The predecode check of one group (combinational: the checker keeps no state).
void predecode_check(const PredecodeCheckerIn &in, PredecodeCheckerOut &output);

#endif
