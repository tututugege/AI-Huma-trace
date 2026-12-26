// Trace bridge: a functional core (librefcpu) that follows the timing model's
// dispatch stream, wrong paths included, and supplies per-instruction facts.
//   dispatch(uid, pc, inst, len)  in program/fetch order (forced jump when pc != next pc)
//   rewind_after(uid)        mispredict/flush: drop every entry younger than uid
//   commit(uid)              oldest entry leaves the window
// Speculation is undone with per-entry state checkpoints and a store journal.
#pragma once
#include "xlen_cast.h"
#include <cstdint>
#include <deque>
#include <vector>

struct RefCpuContext;
struct RefCpuState;

namespace tb {

enum class Blocked : uint8_t {
  None = 0,
  PcOutOfRam,   // cannot fetch
  Ebreak,       // would end the simulation
  MemMisalign,  // refcpu would exit(-1)
  MemOutOfRam,  // MMIO or illegal range: never executed speculatively
  StaleIcache,  // wrong-path fetch hit stale L1I data array that differs from live RAM
};

struct Fact {
  uint64_t uid = 0;
  xlen_t pc = 0, next_pc = 0;
  uint32_t inst = 0;          // with RVC=1 a compressed instruction is given expanded
  uint8_t len = 4;            // instruction length in bytes (2 or 4; RVC=1)
  bool forced_jump = false;   // pc differed from the core's next pc
  Blocked blocked = Blocked::None;
  bool trapped = false;       // the step took a trap (undone: state restored, pc+4)
  bool fs_dirty = false;      // F/D: this instruction turned mstatus.FS to Dirty (the timing model applies it at commit)
  uint8_t trap_cause = 0;     // mcause of that trap (low bits; 2 = illegal instruction)
  bool rd_valid = false;      // writes a non-x0 register (FP builds: or an FP register, then rd_is_fp)
  bool rd_is_fp = false;      // the destination is f<rd> (F/D, rd may be 0); rd_value is the 64-bit register
  uint8_t rd = 0;
  xlen_t rd_value = 0;
  bool is_br = false, br_taken = false;
  bool control_valid = false;  // br_taken/next_pc are meaningful (executed, or evaluated from registers)
  bool is_load = false, is_store = false;
  xlen_t vaddr = 0;
  uint8_t size = 0;            // 1, 2, 4 (rv64: 8)
  xlen_t store_data = 0;       // size-masked
  xlen_t rs2_value = 0;        // full rs2 (what the model carries as store data)
  xlen_t rs1_value = 0;        // full rs1 before the instruction (EXP-020: stale-value evaluation of the speculative window)
  xlen_t mem_old = 0;          // the XLEN-wide unit at mem_waddr before the store (valid with has_mem_write)
  bool has_mem_write = false;  // an executed store/AMO that changes RAM: unit address and the unit after it
  uint64_t mem_waddr = 0;      // the store's XLEN/8-byte aligned unit (a store that crosses the unit: its first unit)
  xlen_t mem_wdata = 0;
  xlen_t csr_wdata = 0;        // SYSTEM csrr*: rs1 value or zimm
};

class Bridge {
public:
  Bridge(RefCpuContext *ctx, uint64_t ram_base, uint64_t ram_bytes);
  const Fact &dispatch(uint64_t uid, xlen_t pc, uint32_t inst, uint32_t len = 4);
  void rewind_after(int64_t uid);   // keep entries with uid <= given (-1: drop all)
  void commit(uint64_t uid);        // must be the oldest entry
  // Instructions can also be fetched from the boot ROM region (word-backed MMIO in the core).
  void set_boot_region(uint64_t base, uint64_t bytes) { boot_base_ = base; boot_bytes_ = bytes; }
  // A value the core cannot know (MMIO/timer read, mip/time CSR read) arrives from the model:
  // rewind everything younger than uid, write the destination register, replay the younger
  // entries (same uid/pc/inst) so their facts follow the patched value.
  bool patch_rd(uint64_t uid, xlen_t value);
  // Commit of an instruction that flushes the pipeline (trap, mret/sret, ecall, csr, fence...):
  // drop everything younger; if the instruction trapped when executed speculatively, the core takes
  // the state it computed then (handler entry, mret target, ...); then retire it.
  void commit_flush(uint64_t uid);
  // Interrupt taken at a commit boundary (before the oldest uncommitted instruction): drop every
  // in-flight entry, then the core takes the interrupt with the cause the model chose.
  bool take_interrupt(xlen_t cause, uint8_t target_priv, uint32_t pending_snapshot);
  // Entries older than `uid` that are still in flight were killed without a rewind (wrong path): undo their effects
  // (registers, memory, pc) and re-execute the entries from `uid` on on top of the restored state.
  size_t kill_older_than(uint64_t uid);  // returns the number of killed entries
  const Fact *find(uint64_t uid) const;
  // Functional word at a physical address as the core sees it now (RAM or boot ROM).
  bool read_word(uint64_t paddr, uint32_t &word) const;
  // Architectural (committed) word at paddr: undoes any uncommitted in-flight stores in chain_.
  bool read_committed_word(uint64_t paddr, uint32_t &word) const;

private:
  struct Entry;
  RefCpuContext *ctx_;
  uint64_t ram_base_, ram_bytes_;
  uint64_t boot_base_ = 0, boot_bytes_ = 0;
  std::deque<Entry *> chain_;
  std::vector<Entry *> pool_;   // released entries, reused by alloc_entry (no allocation per instruction)
  Entry *alloc_entry();
  // uid -> entry, direct mapped (uid & mask); a slot holds the entry most recently pushed with that index, cleared when it is freed
  static constexpr uint64_t kSlotMask = 4095;
  Entry *slot_[kSlotMask + 1] = {};
  bool hpm_active_ = false;  // true iff any hpm_event[0..7] has sel != 0 (zero overhead when all 0)
  void push(Entry *e);
  bool refresh_hpm_active();
  void refresh_hpm_active_from(const xlen_t *hpm_event);
  // BRIDGE_CHECK=1: the function model's registers before every dispatch must equal the committed registers plus the writes of the entries in the
  // chain (self check of the undo log); a violation prints the register, the two values and the last writer.
  bool check_on_ = false, check_init_ = false;
  int check_reports_ = 0;
  xlen_t cgpr_[32] = {};
  void check_dispatch(uint64_t uid, xlen_t pc);
  void retire_entry(Entry *e);
  const Fact *find_slow(uint64_t uid) const;
  void free_entry(Entry *e);
  bool in_ram(uint64_t addr, uint32_t size) const;
};

} // namespace tb
