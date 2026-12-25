// trace_win.h -- diagnostic trace cycle windows:
//   - trace_win::ok(): FPR_DUMP window (MSD_TRACE / BRIDGE_TRACE / TB_TRACE_COMMIT)
//   - trace_win::robtr_ok(cyc): ROBTR=<lo>:<hi> window (Rob / LsuPipeTranslate)
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
namespace trace_win {
inline bool active = false;           // an FPR_DUMP window is set
inline uint64_t from = 1, to = 0, cycle = 0;
inline bool ok() { return !active || (cycle >= from && cycle <= to); }

inline bool robtr_ok(uint64_t cyc) {
  static const struct Win {
    long lo = -1, hi = -1;
    Win() {
      if (const char *e = std::getenv("ROBTR")) std::sscanf(e, "%ld:%ld", &lo, &hi);
    }
  } w;
  return w.lo >= 0 && static_cast<long>(cyc) >= w.lo && static_cast<long>(cyc) <= w.hi;
}
}  // namespace trace_win
