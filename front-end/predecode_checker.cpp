#include "predecode_checker.h"
#include "fatal.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

void predecode_check(const PredecodeCheckerIn &in, PredecodeCheckerOut &output) {
  output = {};

  for (int i = 0; i < FETCH_WIDTH; i++) {
    switch (in.predecode_type[i]) {
    case PREDECODE_NON_BRANCH:
      output.predict_dir_corrected[i] = false;
      break;
    case PREDECODE_DIRECT_JUMP_NO_JAL:
      output.predict_dir_corrected[i] = in.predict_dir[i];
      break;
    case PREDECODE_JALR:
    case PREDECODE_JAL:
      output.predict_dir_corrected[i] = true;
      break;
    default:
      fatal("ERROR!!: predecode_type[%d] = %d\n", i,
                  in.predecode_type[i]);
    }
  }

  int first_taken_index = -1;
  for (int i = 0; i < FETCH_WIDTH; i++) {
    if (output.predict_dir_corrected[i]) {
      first_taken_index = i;
      break;
    }
  }

  output.predict_next_fetch_address_corrected =
      in.predict_next_fetch_address;

  if (first_taken_index != -1) {
    if (in.predecode_type[first_taken_index] ==
            PREDECODE_DIRECT_JUMP_NO_JAL ||
        in.predecode_type[first_taken_index] == PREDECODE_JAL) {
      output.predict_next_fetch_address_corrected =
          in.predecode_target_address[first_taken_index];
    }
  } else {
    output.predict_next_fetch_address_corrected = in.seq_next_pc;
  }

  output.predecode_flush_enable =
      (in.predict_next_fetch_address !=
       output.predict_next_fetch_address_corrected);
}

