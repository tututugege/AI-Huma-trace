#pragma once
// Every environment variable the simulator reads (docs/ENV_VARS.md), read once, at the first use of sim_env().
// (DS3_OUT is read by the AXI kit's DRAMsim3 wrapper, axi-interconnect-kit/sim_ddr/include/SimDDR_DS3.h.)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

struct SimEnv {
  // driver
  bool sim_max_cycles_set = false;   // SIM_MAX_CYCLES: stop after this many cycles (exit code 3)
  long long sim_max_cycles = 0;
  bool fast_warmup = false;          // FAST_WARMUP=1: fast warm-up of a checkpoint run
  // PMU / TMA
  bool pmu = true;                   // PMU (default on since 2026-11-19; "0" turns it off): statistics, pmu_*.csv at the end
  std::string pmu_out = "pmu";       // PMU_OUT: output file prefix
  unsigned long long pmu_interval = 0;   // PMU_INTERVAL: a time-series row every n cycles
  bool pmu_pcprof = true;            // PMU_PCPROF=0: no per-PC profile
  // L1D prefetcher
  const char *pf_enable = nullptr;   // PF_ENABLE (raw; the prefetcher has the default)
  // RTL comparison and alignment prints
  bool lsu_pipe_evt = false;         // LSU_PIPE_EVT: per-cycle LSU boundary events (E t=..)
  const char *lsu_pipe_stq = nullptr;   // LSU_PIPE_STQ=<idx>: one STQ entry's state with each event line
  bool fpr = false;                  // FPR=<bin>: BPU alignment fingerprint (FPR PT/UP)
  unsigned fpr_bin = 0;
  bool fpr_dump = false;             // FPR_DUMP=<from>:<to>: the events of these cycles (FPRRAW)
  unsigned fpr_from = 1, fpr_to = 0;
  bool tb_trace_commit = false;      // TB_TRACE_COMMIT: [COMMIT] per committed instruction
  // Wave 11/12 adopted LSU 25-lv closure defaults (override with =0 for A/B)
  bool wcb_1c = true;                // WCB_1C=1 (default ON): 1-cycle reg on C3 recovery (c3_act) + drop comb ev_ret in wake_loads
  bool wbd_busy_rem = true;          // WBD_BUSY_REM=1 (default ON): lp_wb rem_ge1/rem_ge2 uses pure-FF wbd_busy instead of wbd_v
  bool lsu_byp_chk = false;          // LSU_BYP_CHK=1: count RR bypass hits on L3 vs WBP/SC/AMO vs failed L3

  SimEnv() {
    if (const char *v = std::getenv("SIM_MAX_CYCLES")) { sim_max_cycles_set = true; sim_max_cycles = std::atoll(v); }
    if (const char *v = std::getenv("FAST_WARMUP")) fast_warmup = v[0] == '1';
    if (const char *v = std::getenv("PMU")) pmu = std::strcmp(v, "0") != 0;
    if (const char *v = std::getenv("PMU_OUT")) pmu_out = v;
    if (const char *v = std::getenv("PMU_INTERVAL")) pmu_interval = std::strtoull(v, nullptr, 0);
    if (const char *v = std::getenv("PMU_PCPROF")) pmu_pcprof = std::strcmp(v, "0") != 0;
    pf_enable = std::getenv("PF_ENABLE");
    lsu_pipe_evt = std::getenv("LSU_PIPE_EVT") != nullptr;
    lsu_pipe_stq = std::getenv("LSU_PIPE_STQ");
    if (const char *v = std::getenv("FPR")) { fpr = std::atoi(v) > 0; if (fpr) fpr_bin = static_cast<unsigned>(std::atoi(v)); }
    if (const char *v = std::getenv("FPR_DUMP")) { unsigned f = 0, t = 0; if (std::sscanf(v, "%u:%u", &f, &t) == 2) { fpr_from = f; fpr_to = t; fpr_dump = true; } }
    tb_trace_commit = std::getenv("TB_TRACE_COMMIT") != nullptr;
    if (const char *v = std::getenv("WCB_1C")) wcb_1c = v[0] == '1';
    if (const char *v = std::getenv("WBD_BUSY_REM")) wbd_busy_rem = v[0] == '1';
    if (const char *v = std::getenv("LSU_BYP_CHK")) lsu_byp_chk = v[0] == '1';
  }
};

inline const SimEnv &sim_env() { static const SimEnv e; return e; }
