#pragma once
#include "AxiMasterPort.h"
#include "DirtyArray.h"

#include "config.h"
#include "types.h"
#include "WriteBuffer.h"
#include "DcacheConfig.h"
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "IO.h"

class SimContext;

struct MSHREntry {
    reg<1> valid;
    reg<1> issued;
    reg<PA_BITS> addr;
    reg<1> merged_store_dirty;
    bool lsu_origin;
    bool is_prefetch;
    bool no_fill;
    uint16_t pc_hash;
    uint8_t vcolor = 0;     // VIPT target virtual color VA[13:12] for L1D fill
    uint16_t utag = 0;      // Scheme A: 10-bit ASID-mixed micro-tag
    bool utag_valid = false;
    bool probe_done = false;// 3-Color Tag Probe completed (single-color invariant verified)
    bool syn_wait_wb = false;  // dirty synonym (or normal dirty evict) in WB; wait for WB drain + spec discard before re-issue
    bool discard_spec = false; // speculative AXI AR in flight must be discarded when its R response arrives
    bool dirty_evict_seen = false; // latched on ANY dirty eviction matching PA (closes spec-AR vs normal-evict race)
};


struct MSHRState{
    reg<DCACHE_MSHR_COUNT_BITS> mshr_count; 

    // Hold one blocked AXI read response when WB backpressure prevents
    // immediate consumption. This register is intentionally bounded to one slot.
    reg<1> axi_resp_hold_valid;
    reg<8> axi_resp_hold_id;

    // S2->S3 miss-only allocation pipeline register (matches dcache_mshr.sv pipe_*_q)
    MSHRReq pipe_req[LSU_LDU_COUNT + DCACHE_STORE_PORTS];
};

struct MSHRIn{
    DcacheMSHRIO* dcache2mshr;          // this cycle's DCache requests (mshr_req, fill_resp)
    const DcacheS1Reg* s1_q = nullptr;  // pure-FF C3 s2s3_q load & C2 store/P3 lookups (ZERO dtlb_s2!)
    const axi_interconnect::ReadMasterPort_t *axi = nullptr;  // the DCACHE_R port: req.accepted / resp (interconnect side)
};
struct MSHROut{
    MSHRDcacheIO* mshr2dcache;
    axi_interconnect::ReadMasterPort_t *axi = nullptr;        // the same port: the request and resp.ready (MSHR side)
};
// Comb phases in this block's own ports (MemSubsystem::init binds them; scripts/comb/modules.py checks them):
//   CONTRACT comb_axi_to_dcache  in: in.axi.req.accepted in.axi.req.accepted_id in.axi.resp.id in.axi.resp.valid in.s1_q  out: out.mshr2dcache
//   CONTRACT comb_dcache_to_axi  in: in.axi.resp.valid in.dcache2mshr.fill_resp in.dcache2mshr.mshr_req out.axi.req.valid  out: out.axi.req.addr out.axi.req.id out.axi.req.pc_hash out.axi.req.total_size out.axi.req.valid out.axi.resp.ready
class MSHR {
public:
    void comb_axi_to_dcache();  // AXI responses in, this cycle's lookups / free count out to the DCache (before the DCache stage 2)
    void comb_dcache_to_axi();  // the DCache requests in, the AXI request out (after the DCache stage 1)
    MSHR() = default;
    void init();

    void seq(bool sample_perf = true);

    MSHRIn in;
    MSHROut out;
    using Regs = MSHRState;   // registers: q (read in comb through a const reference, written only by seq / init) and d (comb writes it; d == q at the start of every cycle)
    Regs d;
    const Regs &q() const { return q_; }
    darr<MSHREntry, DCACHE_MSHR_ENTRIES> entries_;
    bool axi_resp_accepted_this_cycle = false;
    bool nofill_released = false;

private:
    Regs q_;
    void comb_inputs_axi();
    void comb_outputs_dcache();
    void comb_inputs_dcache();
    void comb_outputs_axi();
};
