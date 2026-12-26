#ifndef FRONT_IO_H
#define FRONT_IO_H

#include "frontend.h"
#include "wire_types.h"
#include <cstdint>
#include <type_traits>

struct CsrStatusIO;

// The front end's inputs: control, the back end's redirect, the BPU training of the committing instructions.
struct FrontCtrl {
  wire<1> reset;
  wire<1> itlb_flush;         // SFENCE.VMA
  wire<1> fence_i;
  wire<1> fifo_read_enable;   // the back end takes a fetch group this cycle
};
struct FrontRedirect {        // a back-end mispredict / flush: refetch from address
  wire<1> valid;
  fetch_addr_t address;
  wire<1> rf_valid;           // BPA_REPAIR: the redirect is a branch mispredict; the block / slot / type of the branch
  wire<16> rf_blk;
  wire<8> rf_slot, rf_type;
  pc_t rf_pc;
  wire<1> rf_is_rvc;          // the mispredicted branch is a 16-bit instruction
};
struct BpuTrainPkt {          // single needing-train branch/cycle drained from FTQ train_ptr
  wire<1> valid = false;
  pc_t base_pc = 0;
  wire<1> is_rvc = false;     // a 16-bit instruction
  wire<1> pred_dir = false;
  wire<1> actual_dir = false;
  br_type_t br_type = 0;
  target_addr_t target = 0;
  uint16_t blk_id = 0;
};
struct BpuArchBlk {           // single committed FTQ block/cycle for architectural GHR/RAS update
  wire<1> taken_valid = false;
  uint8_t hsym = 0;           // 3-bit history symbol of the block's sole taken branch
  uint8_t ras_op = 0;         // 0=none, 1=push (CALL/ICALL), 2=pop (RET)
  target_addr_t ras_val = 0;  // return address (end_pc + ilen) when ras_op == 1
};
struct FrontTopIn {
  FrontCtrl ctrl;
  FrontRedirect redirect;
  BpuTrainPkt train;
  BpuArchBlk arch;
};

struct FrontTopOut {
  // Fixed-width interface to the backend. Lanes at or above
  // FETCH_WIDTH are kept invalid by front_output_comb().
  wire<1> FIFO_valid;
  pc_t pc[BACKEND_FETCH_WIDTH];
  wire<1> is_rvc[BACKEND_FETCH_WIDTH] = {};   // 16-bit instruction (RVC=1); the instruction word is then the expanded 32-bit equivalent
  inst_word_t instructions[BACKEND_FETCH_WIDTH];
  wire<1> predict_dir[BACKEND_FETCH_WIDTH];
  fetch_addr_t predict_next_fetch_address;
  wire<1> page_fault_inst[BACKEND_FETCH_WIDTH];
  wire<1> pf_inst_hi[BACKEND_FETCH_WIDTH] = {};
  wire<1> inst_valid[BACKEND_FETCH_WIDTH];
  wire<FTQ_IDX_WIDTH> ftq_idx = 0;
  // Unified FTQ-64 write requests (applied directly in FtqIbuf::seq() at the clock edge)
  FtqFrontS0Req ftq_s0{};
  FtqFrontS2Req ftq_s2{};
  FtqFrontPdReq ftq_pd{};
};



struct ICacheIn {
  wire<1> reset;
  wire<1> refetch;
  wire<1> itlb_flush;
  wire<1> fence_i;
  // cancel in-flight/front-end-visible request state only; keep cache contents
  wire<1> invalidate_req;
  // from BPU / FTQ
  wire<1> icache_read_valid;
  fetch_addr_t fetch_address;
  // S4a: next-cycle F0 synchronous 1RW Tag SRAM pre-launch hint (next_ifu_pc[13:5])
  wire<1> pre_rd_valid;
  uint16_t pre_rd_pc_lo;
};

struct ICacheOut {
  // to BPU & instruction FIFO
  wire<1> icache_read_ready;
  wire<1> icache_read_complete; // fetched current fetch group
  // perf / debug observability for front-end attribution
  wire<1> perf_req_fire;
  wire<1> perf_miss_event;
  wire<1> perf_miss_busy;
  wire<1> perf_itlb_hit;
  wire<1> perf_itlb_miss;
  wire<1> perf_itlb_fault;
  // to instruction FIFO
  inst_word_t fetch_group[FETCH_WIDTH];
  wire<1> page_fault_inst[FETCH_WIDTH];
  wire<1> inst_valid[FETCH_WIDTH];
  pc_t fetch_pc; // PC address of the cache line (the address used to fetch instructions from icache)
  pc_t fetch_paddr;           // physical address of fetch_pc (the same-page line-straddle 2-fetch reads the next line with it)
  wire<1> fetch_single_word;
};


struct InstFifoOut {
  wire<1> full;
  wire<1> empty;
  // to back-end
  wire<1> FIFO_valid;
  inst_word_t instructions[FETCH_WIDTH];
  pc_t pc[FETCH_WIDTH]; // THIS IS ONLY FOR DEBUG!!! 
  wire<1> page_fault_inst[FETCH_WIDTH];
  wire<1> pf_inst_hi[FETCH_WIDTH] = {};
  wire<1> inst_valid[FETCH_WIDTH];
  predecode_type_t predecode_type[FETCH_WIDTH];
  target_addr_t predecode_target_address[FETCH_WIDTH];
  pc_t seq_next_pc;
  wire<1> is_rvc[FETCH_WIDTH];
  wire<1> start_a[FETCH_WIDTH];
  wire<1> start_b[FETCH_WIDTH];
  uint16_t raw16[FETCH_WIDTH] = {};   // RVC=1: the first halfword of the window at each slot, as fetched (before expansion)
  uint16_t up16 = 0;                  // RVC=1: the upper halfword of the window of the group's last slot (before the carry mask) ...
  wire<1> up_ok = 0;                  // ... and whether it is in the same cache line as the slot (the fetch can deliver it with the group)
};


struct PtabOut {
  wire<1> full;
  wire<1> empty;
  // to predecode checker (read from Unified FTQ-64 at pd_ptr)
  wire<1> predict_dir[FETCH_WIDTH];
  fetch_addr_t predict_next_fetch_address;
  pc_t predict_base_pc[FETCH_WIDTH];
};

struct InstFifoEntry {
  inst_word_t instructions[FETCH_WIDTH];
  pc_t pc[FETCH_WIDTH];
  wire<1> page_fault_inst[FETCH_WIDTH];
  wire<1> inst_valid[FETCH_WIDTH];
  predecode_type_t predecode_type[FETCH_WIDTH];
  target_addr_t predecode_target_address[FETCH_WIDTH];
  pc_t seq_next_pc;
  wire<1> is_rvc[FETCH_WIDTH];
  wire<1> start_a[FETCH_WIDTH];
  wire<1> start_b[FETCH_WIDTH];
  uint16_t raw16[FETCH_WIDTH] = {};   // RVC=1: the first halfword of the window at each slot, as fetched (before expansion)
  uint16_t up16 = 0;                  // RVC=1: the upper halfword of the window of the group's last slot (before the carry mask) ...
  wire<1> up_ok = 0;                  // ... and whether it is in the same cache line as the slot (the fetch can deliver it with the group)
};

template <class Entry> struct FifoIn {
  wire<1> reset;          // clear the FIFO
  wire<1> refetch;        // clear the FIFO (a refetch)
  wire<1> read_enable;    // the read port pops the head
  wire<1> write_enable;   // the write port pushes wdata
  Entry wdata;
};
using InstFifoIn = FifoIn<InstFifoEntry>;

struct FetchAddrFifoOut {
  wire<1> full;
  wire<1> empty;
  wire<1> read_valid;      // an address was popped from Unified FTQ-64 at ifu_ptr this cycle
  fetch_addr_t fetch_address;
  // S4a: next-cycle F0 synchronous 1RW Tag SRAM pre-launch hint (next_ifu_pc[13:5])
  wire<1> pre_rd_valid;
  uint16_t pre_rd_pc_lo;
};

#endif
