# Front-end exploration notes (branch exp/frontend, trace-model only)

> Historical record (EXP-019/023). Status 2026-11-12: `FE_RFAST=15` is the default of main (`CFG_FE_RFAST` 15), `FE_BFAST` stays 0 (`CFG_FE_BFAST`); `FE_PAIR` and `FE_IPF` (with `FE_IPF_LAT`) are run-time switches, default off, not in the RTL; `FE_DIAG`, `FE_TRACE`, `FE_FUSE_DIAG` are diagnostics. All variables: [docs/ENV_VARS.md](docs/ENV_VARS.md). The `main cefaee4` baseline, the cycle numbers and the 63-test gate below are those of that time (the gate is 64 tests and the baseline was regenerated several times since).

Baseline = main cefaee4 (PF_ENABLE=1 PMU=1, precise warm-up, 10M + 10M, points in scripts/pf/points_fe.lst, 25 points).
Raw results: ~/work/AI-Huma-data/frontend/srv/<tag> (server runs under <cluster-work>/fe/res), comparison script
~/work/AI-Huma-data/frontend/cmp.py (`python3 -I cmp.py <tag>`). Baselines: iqenq_local/p30_C (identical cycles to a local run of this
build, checked on gobmk sp3) and srv/base_c (server run of this build for xalancbmk, bzip2).

## Diagnostics added (env, no effect on cycles)
- FE_DIAG=1: histogram of recovery durations (redirect -> first valid instruction at dispatch) and per-cycle "why did the front end deliver nothing".
- FE_TRACE=1: per-cycle trace of the refetch -> dispatch path (first 24 cycles of the first redirect after cycle 40000).
- FE_FUSE_DIAG=1: instructions per fetch cycle of the committed stream under three fetch rules (limit study).

## Findings
- Redirect -> first instruction at dispatch is 8 cycles (all mispredicts, measured, no I$ miss). Chain: back2front register (1), BPU refetch cycle without S0 issue (1),
  S0 -> fetch-address FIFO -> ICache (1; ICache also drops ready for one cycle after a refetch), PTAB written at S_D (D=2) and only readable the cycle after (1),
  pre-IDU buffer (1), rename reg (1), dispatch reg (1).
- Fetch limit study (committed stream, perfect prediction, no bubbles): insts per fetch cycle with one basic block per cycle 4.7-5.0; continuing across a taken branch
  whose target is in the same 64 B line (17-26% of taken branches) 5.0-5.4 (+6%); two basic blocks per cycle 6.5-6.8 (+35%).

(results table below)

## Results (25 points, precise warm-up, IPC change vs main cefaee4; TMA FE / BadSp averages in the cmp.py output)
| switch | perl | gcc | gobmk | sjeng | astar | h264 | hmmer | xalan | bzip2 | geomean |
|---|---|---|---|---|---|---|---|---|---|---|
| FE_RFAST=15 (redirect path) | +3.1 | +0.6 | +3.2 | +5.4 | +5.2 | +0.3 | +0.5 | +1.7 | +0.5 | +2.3 |
| FE_BFAST=3 (same-cycle issue after L1/S_D override) | +0.2 | +4.9 | +4.2 | +4.5 | +1.7 | +0.1 | +0.2 | +3.6 | +0.2 | +2.1 |
| both | +5.1 | +5.6 | +6.3 | +10.1 | +7.1 | +0.5 | +0.8 | +3.0 | +0.7 | +4.3 |
Gate (switches off) 63/63; with FE_RFAST=15 FE_BFAST=3 all 63 difftest Success.
Remaining front-end stall (gobmk, after both): I$ miss busy 22% of front cycles, IFIFO empty 5%, refill 7%.

## FE_PAIR: dual-block fetch (2 blocks per cycle across a predicted-taken branch)
Design (everything stays one entry per cycle in every FIFO; a fetch group is the first block up to its taken branch followed by a second block, <= 8 slots):
- BPU S0: when the uBTB guess of block A is a taken branch (same 4 KiB page, target != fall-through), the block at the target is looked up in the same cycle
  (second uBTB read with the history / RAS after A, second main-predictor index set); it is paired only if it fits into the slots A leaves. S1 reads both,
  S_D checks both (A first; if A changes, or the final B does not fit, the pair is dropped = override of A; if B differs, override of B). One PTAB entry carries
  both blocks (explicit pc per slot, per-slot meta, B has its own block id / repair record).
- fetch-address FIFO entry carries the second block (addr, lengths). ICache reads A normally and B functionally in the same cycle (same page, tag resident, no state change); if B cannot be
  read the group is the first block only and the predecode checker flushes to B (never needed in the runs: failures 0 after the same-page rule).
- predecode checker works segment by segment (a segment ends where the pc is not consecutive); back end: FTQ entry per group, the branch ending a segment has the next segment's first pc as its predicted target.
- ICache: fetch_paddr exported; icache_fetch_second(), icache_peek_hit().
Findings: a cond-branch-ended first block raises committed cond mispredicts 2.5x on sjeng (see results), other first-block types are neutral.

## Results round 2 (25 points, precise warm-up; IPC change vs the exp/frontend build with FE_RFAST=15 FE_BFAST=3 = tag r15b3; last row vs main)
| switches on top of RFAST=15 BFAST=3 | perl | gcc | gobmk | sjeng | astar | h264 | hmmer | xalan | bzip2 | geomean |
|---|---|---|---|---|---|---|---|---|---|---|
| FE_IPF=1 (I-cache prefetch) | +3.2 | +0.2 | +8.3 | -0.4 | +0.1 | +0.3 | +0.5 | +3.9 | 0.0 | +1.75 |
| FE_PAIR=1 (dual-block fetch) | -1.0 | +3.1 | +1.6 | +12.4 | +0.7 | +0.3 | 0.0 | +9.5 | +0.1 | +2.88 |
| FE_PAIR=1 FE_IPF=1 | +5.3 | +3.5 | +11.1 | +12.9 | +0.8 | +0.4 | +0.5 | +13.6 | +0.1 | +5.22 |
| same, vs main | | | | | | | | | | +9.75 |
FE_PAIR needed a 512-bit history ring (two blocks per cycle overflowed the 256-bit one and corrupted long-history TAGE indices: committed cond mispredicts x2.5 on sjeng).
FE_IPF caveats: the prefetch only starts for lines that were filled by a demand miss before (proxy for "line is in the LLC"), latency FE_IPF_LAT=12 cycles,
max 4 in flight, no LLC / bus bandwidth modelled, install = tag+valid into a rotating victim way (pollution is modelled).
