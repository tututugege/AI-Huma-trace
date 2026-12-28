#pragma once
// L1D data prefetcher wrapper (default PF_KIND=4: Timely-Berti hardware spec for
// rtl/rtl/memsys/dcache/dcache_pf.sv + dcache_pf_tstride.sv; PF_KIND=0/1/2/3 retained for DSE).
// Lightweight sideband hooks & stats live in PfStats.h; engines live in BertiHw.h,
// TimelyStrideHw.h, BertiPf.h, and Bop.h; out-of-line methods live in DataPrefetcher.cpp.
#include "BertiHw.h"
#include "BertiPf.h"
#include "Bop.h"
#include "PfStats.h"
#include "Prefetch.h"
#include "TimelyStrideHw.h"
#include "config.h"
#include <deque>

constexpr int PF_QUEUE = 8;         // request FIFO depth
constexpr int PF_TRAIN_PORTS = 2;   // training events taken per cycle
constexpr int PF_DEGREE = 8;        // candidates of one stride burst
constexpr int PF_DIST = 2;          // the burst starts DIST strides ahead of the trigger line
constexpr int PF_CONF_THR = 2;      // confidence needed to start a burst
constexpr int PF_STRIDE_BITS = 8;   // signed stride in lines
constexpr int PF_LLC_LINES = 1;     // next-line engine: lines after every load miss that only go to the LLC
constexpr int PF_MSHR_RESERVE = 0;  // a probe allocates an MSHR whenever one is free

#define PF_REQ_FIELDS(X) X(line, PF_LINE_BITS) X(llc, 1) X(vcolor, 2) X(utag, DCACHE_UTAG_BITS) X(utag_v, 1)
PF_ENTRY(PfReqE, PF_REQ_FIELDS)
#undef PF_REQ_FIELDS
#define PF_STRIDE_FIELDS(X) X(valid, 1) X(last, PF_LINE_BITS) X(stride, PF_STRIDE_BITS) X(conf, 2)
PF_ENTRY(PfStrideE, PF_STRIDE_FIELDS)
#undef PF_STRIDE_FIELDS

class DataPrefetcher {
 public:
  // ---- combinational inputs (set by the L1D in stage 2 of the current cycle) ----
  PfAccess acc[LSU_LDU_COUNT];
  PfFill fill_in;                 // line the L1D fills this cycle
  bool s2_pf_alloc_v = false;     // S2 actually allocated an L1 prefetch MSHR (!no_fill)
  uint32_t s2_pf_alloc_line = 0;  // physical line of S2-allocated L1 prefetch MSHR

  // ---- combinational output (stage 1 of the L1D): head of the request FIFO ----
  bool head_valid() const { return enabled_ && !reqq.empty(); }
  uint64_t head_addr() const { return static_cast<uint64_t>(reqq.front().line) << 6; }
  bool head_llc_only() const { return reqq.front().llc; }
  uint8_t head_vcolor() const { return static_cast<uint8_t>(reqq.front().vcolor & 3u); }
  uint16_t head_utag() const { return static_cast<uint16_t>(reqq.front().utag); }
  bool head_utag_valid() const { return reqq.front().utag_v != 0; }
  uint16_t cur_asid = 0;          // pure-FF eff_asid for same-page prefetch utag hash
  bool head_taken = false;        // set by the L1D in stage 1: head sent to tag probe this cycle
  bool enabled() const { return enabled_; }

  DataPrefetcher();

  // end of cycle: consume the inputs, update the state
  void seq();

 private:
  void clear_in();
  void seq_bop();
  void seq_berti_hw();
  void seq_berti();
  void berti_train(const PfAccess &a);
  void push_candidate(uint32_t line, bool llc, uint8_t vcolor = 0, uint16_t utag = 0, bool utag_v = false);
  void start_gen(uint32_t base_line, int32_t stride_lines);
  void train(const PfAccess &a);

  PfAccess q_acc[PF_TRAIN_PORTS];   // registered training events (selected in the previous cycle)
  struct Gen { bool valid = false; uint32_t next = 0, base = 0, pushed = 0; int32_t stride = 0; int left = 0; } gen;
  struct Gen2 { bool valid = false; uint32_t next = 0, base = 0; int left = 0; } gen2;
  pf::Fifo<PfReqE, PF_QUEUE> reqq;
  pf::Table<PfStrideE, 1> stride;
  bool enabled_ = false;
  int kind_ = 0;
  bool pc_stats_ = false;
  Bop *bop_ = nullptr;
  std::deque<uint32_t> bop_pend_;
  BertiPf berti_;
  BertiHw bertihw_;
  TimelyStrideHw tstride_;
  bool f1_infl_v_q_ = false;
  uint32_t f1_infl_pc_q_ = 0;
  uint32_t f1_infl_vline_q_ = 0;
  uint32_t f1_infl_t_q_ = 0;
  bool f1_pfi_v_q_ = false;
  bool f1_pfi_is_pf_q_ = false;
  uint32_t f1_pfi_pline_q_ = 0;
  uint32_t f1_pfi_t_q_ = 0;
  uint32_t f1_cyc_q_ = 0;
  TimelyStrideHw::LatFb lat_fb_q_;
  bool pfi_r_v_ = false;
  uint32_t pfi_r_line_ = 0;
  bool fill_r_v_ = false;
  uint32_t fill_r_line_ = 0;
  bool fill_r_is_pf_ = false;
  bool ext_pf_r_v_ = false;
  uint32_t ext_pf_r_line_ = 0;
  bool push_r_v_ = false;
  uint32_t push_r_line_ = 0;
  bool push_r_llc_ = false;
  uint8_t push_r_vcolor_ = 0;
  uint16_t push_r_utag_ = 0;
  bool push_r_utag_v_ = false;
  PfXAns xa_q_[8] = {};
  int xa_cnt_ = 0;
  PfXAns xans_r_[4] = {};
  int xans_r_n_ = 0;
  uint32_t brf_[256] = {};   // recently pushed lines + 1 (0 = empty)
  int brf_n_ = 0, brf_ptr_ = 0;
  uint64_t st_rfilt_ = 0;
  bool bappend_ = false;
  int bramp_ = 0;
  bool bva_ = false;
  bool bwalk_ = false;
  bool bxport_ = false;
  int bxlate_ = 1, bxlate_used_ = 0;
  BertiPf::Cand bcand[24];
  int bn_head = 0, bn_cnt = 0;
};
