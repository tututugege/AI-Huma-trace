#pragma once
// EXP-047 fast DSE: run-time capacity caps of the back-end queues, each <= its compiled size.  A cap only limits allocation
// (the "full" / "free entries" checks); the arrays, ring indices and bit widths keep the compiled size, so a capped queue
// behaves like a smaller queue as far as the occupancy goes.  The defaults are the compiled sizes: without DSE_CONFIGS
// nothing changes.  driver/DseFork.cpp sets them in the forked measurement children (docs/DSE_FORK.md).
#include "config.h"
#include <algorithm>
#include <cstdio>

struct DseCaps {
  int rob = ROB_NUM;              // ROB entries
  int prf = PRF_NUM;              // integer physical registers
  int fprf = FPRF_NUM;            // FP physical registers
  int br = MAX_BR_NUM;            // branch tags (tag 0 is "no branch", so br - 1 branches in flight)
  int ldq = LDQ_SIZE;             // LDQ entries
  int stq = STQ_SIZE;             // STQ entries
  int rq = LSU_RQ_SIZE;           // LSU ReplayQueue entries
  int rawq = LSU_RAWQ_SIZE;       // LSU RawQueue entries
  int mshr = DCACHE_MSHR_ENTRIES; // L1D MSHR entries
  int ftq = FTQ_SIZE;             // Unified FTQ entries
  int iq_int = IQ_INT_SIZE;       // each INT queue (IQ_INT and IQ_INT1)
  int iq_ld = IQ_LD_SIZE;         // each LD queue (IQ_LD0 and IQ_LD1)
  int iq_sta = IQ_STA_SIZE;       // STA queue
  int iq_mem = IQ_MEM_SIZE;
  int iq_std = CFG_STD_IQ_SIZE;
  int iq_fp = CFG_FP_IQ_SIZE;
  // Stage-2 Compressed ROB (C-ROB): 0 = disabled (uncompressed), >0 = physical rows (max 2 uops/row)
  int crob_rows = 0;
  // Packing policy: 1=pair2(br-ends), 2=same-FTQ+br-ends, 3=same-FTQ+br-ends+max1st, 4=same-FTQ+br-ends+max1mem
  int crob_policy = 2;
  // Commit granularity: 0=uop-granular (row freed when all uops commit), 1=row-granular (atomic row commit, max 8 uops)
  int crob_row_commit = 0;
};
inline DseCaps g_dse;

inline void g0_env_init() {
#ifdef G0_WINDOW_SUPER
  // Default to exact main (bc97e12) capacities so default run is 0-diff vs baseline
  g_dse.rob = 256;
  g_dse.prf = 256;
  g_dse.fprf = 96;
  g_dse.iq_int = 32;
  g_dse.iq_ld = 20;
  g_dse.iq_sta = 24;
  g_dse.iq_std = 24;
  g_dse.ldq = 64;
  g_dse.stq = 64;
  g_dse.rq = 24;
  g_dse.rawq = 64;
  g_dse.mshr = 16;
  g_dse.ftq = 64;
  g_dse.iq_mem = IQ_LD_BANKS * g_dse.iq_ld + g_dse.iq_sta;
#endif
  auto rd = [](const char *k, int &dst, int lo, int hi) {
    if (const char *v = std::getenv(k)) {
      int x = std::atoi(v);
      dst = std::max(lo, std::min(hi, x));
      return true;
    }
    return false;
  };
  bool rob_set = rd("G0_ROB", g_dse.rob, DECODE_WIDTH, ROB_NUM);
  rd("G0_PRF", g_dse.prf, ARF_NUM + 2, PRF_NUM);
  rd("G0_FPRF", g_dse.fprf, FP_ARF_NUM + 2, FPRF_NUM);
  rd("G0_IQ_INT", g_dse.iq_int, 1, IQ_INT_SIZE);
  rd("G0_IQ_LD", g_dse.iq_ld, 1, IQ_LD_SIZE);
  rd("G0_IQ_STA", g_dse.iq_sta, 1, IQ_STA_SIZE);
  rd("G0_IQ_STD", g_dse.iq_std, 1, CFG_STD_IQ_SIZE);
  rd("G0_LDQ", g_dse.ldq, 1, LDQ_SIZE);
  rd("G0_STQ", g_dse.stq, 1, STQ_SIZE);
  rd("G0_RQ", g_dse.rq, 8, LSU_RQ_SIZE);
  rd("G0_RAWQ", g_dse.rawq, 8, LSU_RAWQ_SIZE);
  rd("G0_MSHR", g_dse.mshr, 1, DCACHE_MSHR_ENTRIES);
  rd("G0_FTQ", g_dse.ftq, 16, FTQ_SIZE);
  rd("G0_CROB_ROWS", g_dse.crob_rows, 0, ROB_NUM);
  rd("G0_CROB_POLICY", g_dse.crob_policy, 1, 4);
  rd("G0_CROB_ROW_COMMIT", g_dse.crob_row_commit, 0, 1);
  if (g_dse.crob_rows > 0 && !rob_set) {
    g_dse.rob = std::min(ROB_NUM, 2 * g_dse.crob_rows);
  }
  g_dse.iq_mem = IQ_LD_BANKS * g_dse.iq_ld + g_dse.iq_sta;
  std::fprintf(stderr,
               "[G0_CFG] rob=%d prf=%d fprf=%d iq_int=2x%d iq_ld=2x%d iq_sta=%d iq_std=%d "
               "ldq=%d stq=%d rq=%d rawq=%d mshr=%d ftq=%d crob_rows=%d crob_pol=%d crob_rc=%d\n",
               g_dse.rob, g_dse.prf, g_dse.fprf, g_dse.iq_int, g_dse.iq_ld, g_dse.iq_sta, g_dse.iq_std,
               g_dse.ldq, g_dse.stq, g_dse.rq, g_dse.rawq, g_dse.mshr, g_dse.ftq,
               g_dse.crob_rows, g_dse.crob_policy, g_dse.crob_row_commit);
}

// cap of issue queue `id` (IQType), or `size` for a queue without a cap
inline int dse_iq_cap(int id, int size) {
  switch (id) {
  case IQ_INT: case IQ_INT1: return g_dse.iq_int < size ? g_dse.iq_int : size;
  case IQ_MEM: {
    const int c = IQ_LD_BANKS * g_dse.iq_ld + g_dse.iq_sta;
    return c < size ? c : size;
  }
  case IQ_STD: return g_dse.iq_std < size ? g_dse.iq_std : size;
  case IQ_FP:  return g_dse.iq_fp < size ? g_dse.iq_fp : size;
  default: return size;
  }
}
inline int dse_free(int cap, int used) { return used >= cap ? 0 : cap - used; }

// The fork point: in a DSE run (DSE_CONFIGS set) the parent runs the detailed warm-up up to commit g_dse_fork_at
// (= warm-up target - DSE_SETTLE), then forks one child per configuration; each child sets its caps and runs the rest of the
// warm-up (the settle part, which drains the queues to the new caps) and the measurement as a normal run would.
inline bool g_dse_active = false;
inline bool g_dse_forked = false;
inline bool g_dse_fork_pending = false;
inline uint64_t g_dse_fork_at = 0;

// EXP-048: called when the measurement window starts (Pmu::reset), for model-side statistics outside the PMU (DRAMsim3)
inline void (*g_measure_reset_hook)() = nullptr;
