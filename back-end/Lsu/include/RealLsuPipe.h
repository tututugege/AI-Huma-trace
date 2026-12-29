// RealLsuPipe.h -- state of the staged LSU. Design: docs/LSU_PIPE.md.
// Every field has a declared width (wire<N>); registers live in LsuPipeState (pcur = registered value, pnxt = next value).
//
// Reading the code: pcur is the state at the start of the cycle, pnxt the state as this cycle's earlier steps left it (the
// steps change pnxt in place; seq copies it to pcur). A step that must not see this cycle's changes reads pcur; the letters
// in the comments (B, R, D, F, G, H, a, S, M) name these places (the list: LsuPipeInternal.h, docs/LSU_PIPE.md sections 6-7).
// pw holds values that travel between the steps of one cycle and are not registers.
//
// Names (they follow the RTL's lp_*.sv):
//   PLdq / PStq  an LDQ / STQ entry            PL1   a load port at L1 (pw.l1)       PL12  the L1 -> L2 register of a load port
//   PL3  the L3 register (cut a)               PSta  an STA port at L1 (pw.s1)       PRp   a replay register (rp: loads, srp: STA)
//   PWbE a write-buffer entry (EXP-024)        PCycle this cycle's wires (pw)        MsLdq / MsStq  LSU_MS_DATA beside the queues
//   LDQ: st (PLd state below), pa_v / paddr translated, rcause / blk_idx / rwait the replay's cause / store / countdown,
//        rtype last DCache replay type, epoch request tag (drops stale responses), snap_idx / snap_flag the STQ tail at dispatch
//        (the older stores), spec passed an unknown-address store, vio a later store address overlaps, second the
//        completion / re-execution pass, wait predicted to wait (MDP)
//   STQ: va_v / pa_v / data_v address (partial) / translated / data known, trp DTLB retry pending, wbp / wbd completion to
//        the ROB pending / sent, cmt committed, iss sent to the DCache, mmw on the MMIO bus, wbi / wbe write-buffer state /
//        entry, mf / ml merged follower of leader ml, done written or cancelled (may retire), suppress cancelled (no write),
//        sc_pass the SC succeeds
#pragma once

#include "DirtyArray.h"
#include "IO.h"
#include "MemUtils.h"
#include "config.h"
#include <cstdint>

namespace lp {
typedef unsigned __int128 stq_mask_t;  // one bit per STQ entry (STQ_SIZE may exceed 64 in the EXP-024 write-buffer upper-bound runs)

constexpr int LD = LSU_LDU_COUNT;      // load pipelines (L1/L2)
constexpr int NWBP = 2;                // V2 WBP load write-back wake/pick bandwidth (64 -> 2)
constexpr int STA = LSU_STA_COUNT;     // STA ports (AGU + DTLB)
constexpr int STD = LSU_SDU_COUNT;     // store-data write ports
constexpr int RP_MAX = 4;              // replay registers (runtime value 1..4, CFG_LSU_PIPE_RP)
constexpr int RETIRE_PORTS = 4;        // STQ head entries freed per cycle (matches LSU_WCB_ENQ_W)
constexpr int EPOCH_W = 4;             // per-LDQ-entry request epoch (stale-response filter), never reset
constexpr int RWAIT_W = 3;             // replay countdown (0..LSU_REPLAY_WAIT_CYCLES)
static_assert(LSU_REPLAY_WAIT_CYCLES < (1 << RWAIT_W), "replay countdown width");
static_assert(LDQ_SIZE <= 64 && LSU_RQ_SIZE <= 64 && LSU_RAWQ_SIZE <= 64 && STQ_SIZE <= 128, "queue mask widths");
static_assert(LSU_WCB_ENTRIES == 4 && LSU_WCB_ENQ_W == RETIRE_PORTS && DCACHE_STORE_PORTS == 1,
              "Opt-4B Micro-WCB invariants");

// Physical ReplayQueue entry state (4 bits)
enum PLd : uint8_t {
  L_EMPTY = 0,
  L_PIPE = 2,     // inside L1 / L2 (or in a replay register)
  L_DCW = 3,      // DCache request sent, waiting for the response (bank-conflict retry is hidden in the DCache)
  L_RPW = 4,      // replay wait: cause in rcause, wake condition in rwait/blk_idx
  L_RDY = 5,      // replay ready: eligible for a replay port
  L_WBP = 6,      // result ready, waiting for a load write-back port
  L_MMW = 7,      // MMIO load waiting to be the oldest instruction
  L_MMR = 8,      // MMIO load on the bus
  L_WB3 = 9,      // cut a: decided at L2, in the L3 register, writes back next cycle
};
// replay cause (3 bits)
enum PRc : uint8_t {
  RC_TLB = 0,     // DTLB miss / no response: retry after rwait
  RC_ADDR = 1,    // youngest conflicting older store has no address yet: wake on its STA (blk_idx)
  RC_HOLD = 2,    // partial overlap / undecided SC: wake on the store retiring (blk_idx)
  RC_DATA = 3,    // store covers the load but its data is missing: wake = STD write -> forward directly
  RC_DC = 4,      // DCache replay (CONFLICT / MSHR_HIT / MSHR_FULL): rwait or MSHR fill
  RC_SBUF = 5,    // Micro-WCB partial/cross-line overlap wait until WCB drain hit
};

// 1-entry Post-STQ AMO.RMW FSM state (3 bits, matches RTL lp_amo.sv)
enum PAmoSt : uint8_t {
  AMO_IDLE    = 0,
  AMO_WAIT    = 1,
  AMO_RD      = 2,
  AMO_RD_WAIT = 3,
  AMO_COMP    = 4,
  AMO_WB      = 5,
};

struct PLdq {
  uint16_t id = 0;            // the load's uop (the instruction's from dispatch, the load uop's from the AGU on; its write-back carries it)
  // the load's static fields (ROB entry, destination, funct3, pc) are in its uop's pool entry: a load leaves the LDQ before it
  // commits, so the entry is alive as long as the LDQ entry
  const UopS &uop() const { return uop_pool[id]; }
  uint32_t pc() const { return static_cast<uint32_t>(uop().dbg.pc); }   // (32 bits: the memory-dependence predictor's index)
  wire<4> st = L_EMPTY;
  wire<XLEN> vaddr = 0;
  wire<1> pa_v = 0;           // paddr valid (translated once; replays skip the DTLB)
  wire<PA_BITS> paddr = 0;
  wire<1> mmio = 0;
  wire<1> pf = 0;
  wire<1> ma = 0;             // load / LR address misaligned (cause 4), checked at AGU before DTLB
  wire<1> illegal = 0;        // F/D: the load is illegal (mstatus.FS = Off), reported through the write-back
  wire<1> lrsc = 0;           // LR (reservation is set at write-back)
  wire<1> miss = 0;           // saw a DCache miss (TMA statistics only)
  wire<XLEN> result = 0;      // MMIO read data / faulting vaddr
  wire<STQ_IDX_WIDTH> snap_idx = 0;  // youngest older store + 1 (allocation tail at dispatch)
  wire<1> snap_flag = 0;
  wire<3> rcause = 0;
  wire<STQ_IDX_WIDTH> blk_idx = 0;   // STQ entry the replay waits for
  wire<RWAIT_W> rwait = 0;
  wire<2> rtype = 0;                 // ReplayType of the last DCache response
  wire<EPOCH_W> epoch = 0;
  wire<1> spec = 0;           // memory speculation: passed an older store whose address was unknown at issue
  wire<1> vio = 0;            // a store address that arrived later overlaps this load: result is stale, re-execute
  wire<1> ss_v = 0;           // Store Set predictor: valid & confident (blocks matching unknown-address stores)
  wire<LSU_MDP_SSID_BITS> ssid = 0;
  wire<1> mdp_blk = 0;        // blocked on an unknown-address store by Store Set; awaiting confirm feedback
  wire<STQ_IDX_WIDTH + 1> spec_lo_tag = 0;  // STQ tag lower bound for violation check (excludes cand & older)
  wire<LSU_MDP_BITS> mdp = 0; // load PC hash index into ssit_ld
  wire<LSU_MDP_BITS> vio_smdp = 0;  // violating store PC hash index into ssit_st
  wire<1> second = 0;         // second pass (completion write-back or re-execution): no further speculation, no wake-up
  wire<1> no_l1_spec = 0;     // parked on doomed polling replay (RC_TLB / MSHR miss): skip L1 spec wake until filled
  wire<1> utag_replayed = 0;  // Scheme A: 1 after a utag way-mispredict replay -> bypass utag on retry (0 livelock!)
  wire<1> rawq_v = 0;         // LSU_RAWQ: currently owns a RawQueue entry
  uint8_t rawq_idx = 0;       // LSU_RAWQ: index into rawq[]
};

struct PStq {
  uint16_t id = 0;            // the STA uop (its write-back carries it)
  wire<32> pc = 0;            // store PC
  wire<1> ss_v = 0;           // Store Set valid bit read from ssit_st at dispatch
  wire<LSU_MDP_SSID_BITS> ssid = 0;
  wire<LSU_MDP_BITS> mdp = 0; // store PC hash index into ssit_st
  wire<1> va_v = 0;           // STA arrived (vaddr[11:0] + size known: partial CAM can compare)
  wire<XLEN> vaddr = 0;
  wire<1> pa_v = 0;           // DTLB hit: paddr known
  wire<PA_BITS> paddr = 0;
  wire<1> data_v = 0;
  wire<XLEN> data = 0;
  wire<3> func3 = 0;
  wire<1> pf = 0, ma = 0, mmio = 0, lrsc = 0, sc_pass = 0, suppress = 0;
  wire<1> trp = 0;            // STA DTLB retry pending
  wire<1> wbp = 0;            // STA completion (to the ROB) pending
  wire<1> wbd = 0;            // STA completion sent: store may commit
  wire<1> cmt = 0;            // committed by the ROB
  wire<1> mmw = 0;            // on the MMIO bus
  wire<1> done = 0;           // suppressed / completed MMIO: may retire
  wire<PRF_IDX_WIDTH> dest_preg = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
};

// LSU_MS_DATA (MsData.h, the stale-value path of memory speculation): what it keeps per LDQ / STQ entry, beside the queues
// (RealLsu::ms_ldq_ / ms_stq_; cleared when the entry is allocated). Not timing state of the queues themselves.
struct MsLdq {
  bool atnt = false;          // the address came from a stale base register
  stq_mask_t skip = 0;        // the STQ entries the last L1 CAM passed (address unknown): their data is not part of the loaded value
  bool forwarded = false;     // cam_val was taken directly from the selected store data port
  bool cam_ok = false;        // cam_val: the value the DCache read of the last L1 pass returned (the memory image of that cycle, the stores in `skip` not visible)
  uint64_t cam_val = 0;
  bool early_clean = false;   // the early (deferred) write-back put a clean value into the destination register (the final write-back may replace it with a stale one)
};
struct MsStq {                // what the trace says the store writes (captured the cycle after dispatch: the fact leaves the bridge at commit)
  bool init = false, v = false, amo = false;
  bool atnt = false;          // the address came from a stale base register
  uint64_t w = 0;             // physical unit address (XLEN/8 bytes aligned)
  uint64_t old_ = 0, new_ = 0, rs2 = 0;   // the unit before / after, the true rs2
  uint8_t off = 0, sz = 0;    // byte lane inside the unit
};

// L1 -> L2a pipeline register (one per load port; Scheme A: carries vaddr/phys for pure-FF Cycle-2 DTLB)
struct PL12 {
  wire<1> v = 0;
  wire<LDQ_IDX_WIDTH> ldq = 0;
  wire<EPOCH_W> epoch = 0;
  wire<1> need_tlb = 0;       // 1 = needs Cycle-2 DTLB translation on port `phys`
  wire<3> phys = 0;           // pre-assigned physical DTLB port [0..LSU_AGU_COUNT-1]
  wire<XLEN> vaddr = 0;       // full VA for pure-FF Cycle-2 DTLB
  wire<1> pa_v = 0;           // 1 = replay load already had PA at C1 (allows S3a PPN-hash in L2a CAM)
  wire<PA_BITS> paddr_reg = 0;// registered PA when pa_v == 1
  wire<1> mmio_reg = 0;       // registered MMIO bit when pa_v == 1
  wire<1> ma = 0;             // misaligned load (traps cause=4 in C2 without DTLB)
  wire<1> dcblk = 0;          // DCache request not launched: the port has a pending hidden retry -> short replay
  wire<1> replay = 0;         // request entered L1 from replay register (pcur.rp)
  wire<1> spec_w = 0;         // L1 speculative wakeup fired
  wire<PRF_IDX_WIDTH> spec_preg = 0;
};
// Scheme A: STA L1 -> L2 pipeline register (moves STA DTLB translation to Cycle 2 in sync with 5-port DTLB)
struct PS12 {
  wire<1> v = 0;
  wire<STQ_IDX_WIDTH> stq = 0;
  wire<3> phys = 0;           // pre-assigned physical DTLB port [0..LSU_AGU_COUNT-1]
  wire<1> replay = 0;
  wire<XLEN> vaddr = 0;
  wire<1> ma = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
};
// L2a -> L2b pipeline register (STLF & Micro-WCB full-cover forward)
struct PL2B {
  wire<1> v = 0;
  wire<LDQ_IDX_WIDTH> ldq = 0;
  wire<EPOCH_W> epoch = 0;
  wire<STQ_IDX_WIDTH> cand = 0;
  wire<1> wcb_fwd = 0;        // 1 = 4-entry Micro-WCB full-cover forward (uses wcb_slot)
  wire<2> wcb_slot = 0;       // Micro-WCB slot index [0..LSU_WCB_ENTRIES-1]
};
// L2/L3 register (cut a): the direct completion decided at L2 of load port p (A1-v2: C3 verify metadata)
struct PL3 {
  wire<1> v = 0;
  wire<LDQ_IDX_WIDTH> ldq = 0;
  wire<EPOCH_W> epoch = 0;
  wire<1> sw = 0;              // speculatively woken (L1 spec or L2a/L2b)
  wire<1> from_dc = 0;         // 1 = speculative 3c DCache load requiring C3 verify
  wire<1> fp_defer = 0;        // 1 = FP write-bank throttled in C2 -> L_WBP if C3 verify passes
  wire<1> int_defer = 0;       // 1 = INT write-bank throttled in C2 -> L_WBP if C3 verify passes
  wire<1> syn_nopa = 0;        // 1 = older 4K-offset diff-va_h6 store had !pa_v -> C3 replay
  uint32_t syn_ppnh5_mask = 0; // 32-bit PPN-hash5 mask of older 4K-offset diff-va_h6 stores
};
// A1-v2: C2->C3 sidecar for loads that did NOT enter l3_q (utag miss / bank conflict / dcblk)
struct PS3Pend {
  wire<1> v = 0;
  wire<LDQ_IDX_WIDTH> ldq = 0;
  wire<EPOCH_W> epoch = 0;
  wire<1> from_dcblk = 0;
  wire<1> syn_nopa = 0;
  uint32_t syn_ppnh5_mask = 0;
};
// WCB_1C: 1-cycle registered Cycle-3 recovery action (breaks u_wcb/line_q & l3_paddr_q -> u_core -> u_ldq)
struct PC3Act {
  uint8_t en = 0;
  uint8_t ldq = 0;
  uint8_t st = 0;
  uint8_t set_park = 0;
  uint8_t rcause = 0;
  uint8_t blk = 0;
  uint8_t rwait = 0;
  uint8_t set_rtype = 0;
  uint8_t rtype = 0;
  uint8_t set_utag_rep = 0;
  uint8_t set_no_l1_spec = 0;
  uint8_t set_miss = 0;
};
// A1-v2: 1-entry shadow of WCB line drained to SWB at C2->C3 (guards C3 WCB lookup vs C2 drain)
struct PWcbDrainPrev {
  bool valid = false;
  uint32_t line = 0;
  uint64_t byte_mask = 0;
};
struct PCn {
  wire<1> v = 0;
  wire<PRF_IDX_WIDTH> preg = 0;
};
// 1-cycle registered post-DTLB PA violation check entry (one per STA port)
struct PStaChk {
  wire<1> v = 0;
  wire<STQ_IDX_WIDTH> stq = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
  wire<PA_BITS> paddr = 0;
  wire<3> func3 = 0;
  wire<LSU_MDP_BITS> mdp = 0;
};
// 1-cycle registered L1D hit predictor training payload (cuts l1_hit_pred update from wbd_v)
struct PL1Train {
  wire<1> v = 0;
  wire<1> hit = 0;
  wire<8> pc8 = 0;
};

// replay register: entry picked by a replay port, re-enters at L1
struct PRp {
  wire<1> v = 0;
  wire<LDQ_IDX_WIDTH> ldq = 0;
};

// Dispatch-to-AGU load metadata entry (freed on AGU acceptance or squash)
struct PLdMeta {
  wire<1> v = 0;
  uint16_t id = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
  wire<32> pc = 0;
  wire<LSU_MDP_BITS> mdp = 0;
  wire<1> ss_v = 0;
  wire<LSU_MDP_SSID_BITS> ssid = 0;
};

struct PRawEnt {
  wire<1> v = 0;
  wire<ROB_IDX_WIDTH> rob_idx = 0;
  wire<1> rob_flag = 0;
  wire<PA_BITS> paddr = 0;
  wire<3> func3 = 0;
  wire<STQ_IDX_WIDTH> snap_idx = 0;
  wire<1> snap_flag = 0;
  wire<STQ_IDX_WIDTH + 1> spec_lo_tag = 0;
  wire<LSU_MDP_BITS> mdp = 0;
  wire<1> vio = 0;
  wire<LSU_MDP_BITS> vio_smdp = 0;
};
// Post-commit 4x64B VIPT-safe Micro-WCB (Opt-4B: THRESH=0, DRAIN=1, NO_DUP_LINE=1, MAX_ALLOC=1)
enum WcbSt : uint8_t { WCB_INVALID = 0, WCB_VALID = 1, WCB_INFLIGHT = 2 };
struct PWcbE {
  uint8_t st = WCB_INVALID;
  uint8_t rtype = 0;
  uint8_t rwait = 0;
  uint8_t vcolor = 0;           // VIPT VA[13:12]: forbid coalescing same-PA different-vcolor stores
  uint16_t utag = 0;            // Scheme A: 10-bit ASID-mixed utag for store-miss MSHR fill
  bool utag_valid = false;
  uint32_t line = 0;            // PA_LINE_BITS-bit PA[PA_BITS-1:6]
  uint64_t byte_mask = 0;       // 64-bit dirty byte mask
};

struct LsuPipeState {
  bool wcb_age_lt[LSU_WCB_ENTRIES][LSU_WCB_ENTRIES] = {};  // 6-FF strict total age order (m older than k)
  wire<STQ_IDX_WIDTH> stq_head = 0;
  wire<1> stq_head_flag = 0;
  wire<STQ_IDX_WIDTH + 1> stq_count = 0;   // allocated
  wire<STQ_IDX_WIDTH + 1> stq_ccount = 0;  // committed, not yet retired
  wire<STQ_IDX_WIDTH> stq_commit = 0;      // head + ccount
  PL12 l12[LD];
  PS12 s12[STA];                            // Scheme A: STA Cycle-1 -> Cycle-2 DTLB pipeline register
  PL2B l2b[LD];
  PL3 l3[LD];
  PS3Pend s3_pend[LD];                      // A1-v2: C2->C3 sidecar for non-l3 loads (DTLB/WCB/synonym)
  PC3Act c3_l3_act[LD] = {};                // WCB_1C: 1-cycle registered C3 recovery actions for L_WB3
  PC3Act c3_sp_act[LD] = {};                // WCB_1C: 1-cycle registered C3 s3_pend actions for L_DCW
  PC3Act c3_s3_act[LD] = {};                // WCB_1C: 1-cycle registered C3 dcl_s3 actions for L_DCW
  PWcbDrainPrev wcb_drain_prev;             // A1-v2: 1-cycle shadow of drained WCB slot (C3 WCB race guard)
  PCn cn[LD];
  PRp rp[RP_MAX];
  PRp srp;                                  // STA replay register (stq index)
  wire<STQ_IDX_WIDTH> srp_ptr = 0;          // round-robin start of the STA replay register pick (fairness: no starvation of walk owners)
  wire<LSU_RQ_IDX_WIDTH> rp_ptr = 0;        // round-robin start of the RDY find-first over ReplayQueue[24]
  uint8_t l1_hit_pred[256] = {};            // 256x2b PC-indexed L1D hit confidence predictor (init 2, spec wake iff >= 2)
  PL1Train l1_train[LD];                    // 1-cycle delayed training payload into l1_hit_pred
  wire<1> sc_req_v = 0;                     // V2: 1-cycle pre-registered pending SC request
  wire<STQ_IDX_WIDTH> sc_req_idx = 0;       // V2: STQ index of pre-registered SC request
  // 1-entry Post-STQ AMO.RMW engine state (matches RTL lp_amo.sv 1:1)
  wire<3> amo_st = AMO_IDLE;
  wire<STQ_IDX_WIDTH> amo_stq = 0;
  wire<ROB_IDX_WIDTH> amo_rob = 0;
  wire<1> amo_rob_flag = 0;
  wire<5> amo_op = 0;
  uint16_t amo_id = 0;
  wire<1> amo_rs2_v = 0;
  wire<XLEN> amo_rs2 = 0;
  wire<PA_BITS> amo_paddr = 0;
  wire<XLEN> amo_vaddr = 0;
  wire<1> amo_mmio = 0;
  wire<1> amo_is_w = 0;
  wire<1> amo_pf = 0;
  wire<1> amo_ma = 0;
  wire<PRF_IDX_WIDTH> amo_dest = 0;
  wire<EPOCH_W> amo_ep = 0;
  wire<RWAIT_W> amo_rwait = 0;
  wire<2> amo_rtype = 0;
  wire<XLEN> amo_old = 0;
  PStaChk sta_chk[STA];                     // EXP-077: 1-cycle registered post-DTLB 32-bit PA violation check
  LsuVioReq vio_s1[STA] = {};               // W10A: stage-1 registered RawQueue violation (matches lp_rawq s3_q)
  wire<1> vio_pending = 0;                  // W10A: stage-2 pure-FF violation pending (matches lp_rawq |vio_req_q)
  uint32_t ldq_mask = 0;                    // bit i set iff ldq[i].st != L_EMPTY (LSU_RQ_SIZE <= 32)
  uint32_t ldq_rpw_mask = 0;                // bit i set iff ldq[i].st == L_RPW
  uint32_t ldq_rdy_mask = 0;                // bit i set iff ldq[i].st == L_RDY
  uint32_t ldq_wbp_mask = 0;                // bit i set iff ldq[i].st == L_WBP
  uint32_t ldq_miss_mask = 0;               // bit i set iff ldq[i].st != L_EMPTY && ldq[i].miss
  uint64_t ldmeta_mask = 0;                 // bit i set iff ldmeta[i].v != 0 (LDQ_SIZE <= 64)
  uint64_t rawq_mask = 0;                   // bit r set iff rawq[r].v != 0 (LSU_RAWQ_SIZE <= 64)
};

// Dirty-tracked register arrays for LSU queues (seq copies only slots written this cycle).
struct LsuQueues {
  darr<PLdq, LSU_RQ_SIZE> ldq;
  darr<PStq, STQ_SIZE> stq;
  darr<PWcbE, LSU_WCB_ENTRIES> wcb;
  darr<PLdMeta, LDQ_SIZE> ldmeta;
  darr<PRawEnt, LSU_RAWQ_SIZE> rawq;
  void reset() {
    ldq.reset();
    stq.reset();
    wcb.reset();
    ldmeta.reset();
    rawq.reset();
  }
};

// per-cycle combinational values that travel between the LSU comb phases (not registers)
struct PL1 {
  bool v = false;
  bool replay = false;
  bool need_tlb = false;
  uint8_t ldq = 0;
  uint8_t tlb = 0;
  bool hit = false, mmio = false;
  uint64_t paddr = 0;
  bool cand_v = false;
  uint8_t cand = 0;
  bool launch = false;
  int8_t phys = -1;   // AGU_PORTS: the physical AGU / DTLB port of this request (-1: none)
  bool spec_w = false;
  uint32_t spec_preg = 0;
};
struct PSta {
  bool v = false;
  bool replay = false;
  uint8_t stq = 0;
  int8_t phys = -1;   // AGU_PORTS: the physical AGU / DTLB port of this request (-1: none)
};
struct PCycle {
  PL1 l1[LD];
  PSta s1[STA];
  // Scheme A: Cycle-2 DTLB results computed in comb_dtlb() from pure-FF pcur_.l12, consumed in comb_writeback()
  uint8_t l2_tlb[LD] = {};       // 0 hit, 1 miss/retry, 2 fault/misalign
  bool l2_hit[LD] = {};
  bool l2_mmio[LD] = {};
  uint64_t l2_paddr[LD] = {};
  bool wbd_v[LD] = {};           // L2 direct completion on load port p
  uint8_t wbd_ldq[LD] = {};
  uint8_t wbd_epoch[LD] = {};
  bool wbd_from_dc[LD] = {};
  bool wbd_fp_defer[LD] = {};
  bool wbd_int_defer[LD] = {};
  bool wbd_syn_nopa[LD] = {};
  uint32_t wbd_syn_mask[LD] = {};
  bool l2a_dcw[LD] = {};         // L2a sent load to L_DCW this cycle
  uint8_t l2a_ldq[LD] = {};
  uint8_t l2a_ep[LD] = {};
  bool l2a_syn_nopa[LD] = {};
  uint32_t l2a_syn_mask[LD] = {};
  bool spec_w[LD] = {};          // L2/L1 speculative wake-up tracking this cycle
  uint8_t spec_ldq[LD] = {};
  uint16_t spec_preg[LD] = {};
  bool l2b_w[LD] = {};           // L2b confirmed STLF wake-up this cycle
  stq_mask_t ev_sta = 0, ev_data = 0, ev_ret = 0, ev_sc = 0;  // STQ events of this cycle (bit = STQ index)
  bool fill = false;
  uint64_t fill_addr = 0;
  int mmio_ld = -1;              // ReplayQueue entry whose MMIO response arrived this cycle
  uint64_t rawq_l2a_reuse = 0;   // RawQueue entries owned & re-checked in L2a this cycle (pure FF-derived)
  uint8_t wcb_enq_pop = 0;       // bit rank (0..3): committed STQ head+rank accepted into Micro-WCB this cycle
  bool wcb_drain_hit = false;    // Micro-WCB drain completed (REPLAY_HIT) this cycle
  uint8_t wcb_drain_hit_mask = 0; // per-slot bitmask of Micro-WCB slots freed (HIT) this cycle
  // EXP-121 4B x 2W_sh_2fpu per-cycle L3 FP write-bank admission counters
  uint8_t fp_l3_bank_used[FPRF_WR_BANK_NUM] = {};
  bool fp_l2b_admitted[LD] = {};
  // INT write-bank experiment per-cycle L3 INT write-bank admission counters
  uint8_t int_l3_bank_used[PRF_BANK_NUM] = {};
  bool int_l2b_admitted[LD] = {};
};

// Compact SoA shadow of registered pq_.stq[STQ_SIZE] for branchless AVX2/NEON STQ CAM & trp/bloom lookup.
struct StqCamSoa {
  uint64_t live_mask = 0;
  uint64_t va_only_mask = 0;
  uint64_t pa_mask = 0;
  uint64_t pa_wrap_mask = 0;
  uint64_t unk_mask = 0;
  uint64_t ss_v_mask = 0;
  uint64_t trp_mask = 0;
  // Unclipped per-slot masks updated in O(dirty) during stq.seq_with(), then clipped by & live_mask.
  uint64_t raw_va_only = 0;
  uint64_t raw_pa = 0;
  uint64_t raw_pa_wrap = 0;
  uint64_t raw_unk = 0;
  uint64_t raw_ss_v = 0;
  uint64_t raw_trp = 0;
  uint64_t raw_all_va = 0;
  alignas(32) uint32_t pa_hi[STQ_SIZE] = {};
  alignas(32) uint32_t pa_lo_b[STQ_SIZE] = {};
  alignas(32) uint32_t pa_hi_b[STQ_SIZE] = {};
  alignas(32) uint16_t va_lo[STQ_SIZE] = {};
  alignas(32) uint16_t va_hi[STQ_SIZE] = {};
  alignas(32) uint16_t all_va_lo[STQ_SIZE] = {};
  alignas(32) uint16_t all_va_hi[STQ_SIZE] = {};
  alignas(32) uint32_t ppn24[STQ_SIZE] = {};
  alignas(32) uint8_t ssid[STQ_SIZE] = {};
  alignas(32) uint8_t va_bidx[STQ_SIZE] = {};
  alignas(32) uint8_t va_h6[STQ_SIZE] = {};
  alignas(32) uint8_t ppn_h5[STQ_SIZE] = {};
  uint64_t all_va_mask = 0;
};

}  // namespace lp
