// Back end -> front end register (include/Back2Front.h; the RTL's core_back2front.sv).
#include "Back2Front.h"
#include "config.h"
#include "util.h"

void Back2Front::init() { q_ = {}; }

void Back2Front::comb_front() {
  const bool registered_refetch = static_cast<bool>(q_.in.redirect.valid);
  const bool can_read = !q_.stall || registered_refetch;
  *out.can_read = can_read;
  FrontTopIn &fi = *out.front_in;
  fi = q_.in;   // (reset is 0 here: only FrontTop::init() runs the front end with reset)
  fi.ctrl.fifo_read_enable = can_read;
  if (!can_read) fi.redirect.valid = false;
}

// The front end's inputs of the next cycle: the redirect and the BPU training of the back end's commit.
void Back2Front::seq() {
  Back2FrontRegs &d = q_;   // updated in place (fields not refreshed keep their value)
  const auto &bo = *in.back_out;
  d.stall = bo.stall;
  d.in.ctrl.fifo_read_enable = false;
  d.in.redirect.valid = bo.mispred || bo.flush;
  d.in.redirect.rf_valid = bo.rf_valid && !bo.flush;
  d.in.redirect.rf_blk = bo.rf_blk;
  d.in.redirect.rf_slot = bo.rf_slot;
  d.in.redirect.rf_type = bo.rf_type;
  d.in.redirect.rf_pc = bo.rf_pc;
  d.in.redirect.rf_is_rvc = bo.rf_is_rvc;
  d.in.ctrl.itlb_flush = bo.itlb_flush;
  d.in.ctrl.fence_i = bo.fence_i;
  // Single-branch/cycle FTQ train_ptr drain + single-block/cycle arch history/RAS update (EXP-109)
  const auto &ft = bo.ftq_train;
  d.in.train.valid = ft.valid;
  if (ft.valid) {
    d.in.train.base_pc = ft.base_pc;
    d.in.train.is_rvc = ft.is_rvc;
    d.in.train.pred_dir = ft.pred_dir;
    d.in.train.actual_dir = ft.actual_dir;
    d.in.train.br_type = ft.br_type;
    d.in.train.target = ft.target;
    d.in.train.blk_id = ft.blk_id;
  }
  d.in.arch.taken_valid = ft.arch_taken_valid;
  d.in.arch.hsym = ft.arch_hsym;
  d.in.arch.ras_op = ft.arch_ras_op;
  d.in.arch.ras_val = ft.arch_ras_val;

  if (bo.mispred || bo.flush) {
    d.in.redirect.address = bo.redirect_pc;
  }}

void Back2Front::restart_at(pc_t pc) {
  q_.in.redirect.valid = true;
  q_.in.redirect.address = pc;
  q_.stall = false;
}
