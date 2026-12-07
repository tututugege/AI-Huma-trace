#!/usr/bin/env python3
"""SimPoint-weighted top-down (TMA) of full SPEC runs (rv64_one.sh results: <res>/<bench>/<ckpt>.pmu_events.csv).

Usage:
  spec_tma_weighted.py <sp-dir> <res-dir> [<new-res-dir>] [--detail] [--strict] [--base-label NAME]

When given one result dir, prints the full docs/PMU.md §7 table for that run.
When given two result dirs (<base-dir> <new-dir>), prints the full docs/PMU.md §7 table for
<new-dir> with a summary comparison row for <base-dir> and delta.

Conventions (docs/PMU.md §1 & §4):
  - Per benchmark, event counts are summed across SimPoints using SimPoint weights.
  - SLOT_REN_NOPREG + SLOT_IDU_NOBRTAG are counted in Backend Bound (BE), not Frontend Bound (FE).
  - Checks all 3 per-point slot identities (total = 8*CYCLES, FE_EMPTY, SLOT_BE).
  - Python 3.6+ compatible (safe to run directly on eda cluster nodes).
"""
import argparse
import csv
import glob
import math
import os
import re
import sys

SLOTS_PER_CYCLE = 8


def load_weights(sp_dir, bench):
    w = {}
    fn = os.path.join(sp_dir, bench + ".weights")
    with open(fn) as f:
        for line in f:
            t = line.split()
            if len(t) >= 2:
                w[int(t[1])] = float(t[0])
    return w


def load_events(path):
    with open(path) as f:
        return {r["event"].strip(): int(r["count"].strip()) for r in csv.DictReader(f)}


def ren_stall(e):
    """Empty dispatch slots while rename/IDU wait for a physical register / RenLog(ROB) / branch tag (Backend Bound)."""
    if "SLOT_REN_NOPREG" in e:
        return e["SLOT_REN_NOPREG"] + e.get("SLOT_REN_ROBFULL", 0) + e.get("SLOT_IDU_NOBRTAG", 0), False
    return e.get("SLOT_FE_OTHER_NOPREG", 0) + e.get("SLOT_FE_OTHER_NOBRTAG", 0), True


def check_identities(e):
    cyc = e["CYCLES"]
    s_ok = (e["SLOT_FIRE"] + e["SLOT_KILLED"] + e["SLOT_FE_EMPTY"] + e["SLOT_BE"]) == SLOTS_PER_CYCLE * cyc
    if "SLOT_REN_NOPREG" in e:
        fe_sub = (
            e["SLOT_FE_RECOV_MISPRED"]
            + e["SLOT_FE_RECOV_FLUSH"]
            + e["SLOT_REN_NOPREG"]
            + e.get("SLOT_REN_ROBFULL", 0)
            + e.get("SLOT_IDU_NOBRTAG", 0)
            + e["SLOT_FE_ICACHE"]
            + e["SLOT_FE_ITLB"]
            + e["SLOT_FE_OTHER"]
        )
    else:
        fe_sub = (
            e["SLOT_FE_RECOV_MISPRED"]
            + e["SLOT_FE_RECOV_FLUSH"]
            + e["SLOT_FE_ICACHE"]
            + e["SLOT_FE_ITLB"]
            + e["SLOT_FE_OTHER"]
        )
    fe_ok = fe_sub == e["SLOT_FE_EMPTY"]
    be_sub = (
        e["SLOT_BE_ROB_FULL"]
        + e["SLOT_BE_IQ_FULL"]
        + e["SLOT_BE_LDQ_FULL"]
        + e["SLOT_BE_STQ_FULL"]
        + e["SLOT_BE_FLUSH_WAIT"]
        + e["SLOT_BE_SERIAL"]
    )
    be_ok = be_sub == e["SLOT_BE"]
    return s_ok, fe_ok, be_ok


def compute_metrics(e):
    cyc = e["CYCLES"]
    inst = e["INSTRET"]
    sl = float(cyc * SLOTS_PER_CYCLE)
    ki = inst / 1000.0
    p = lambda x: 100.0 * x / sl

    rec_mis = e["SLOT_FE_RECOV_MISPRED"]
    rec_fl = e["SLOT_FE_RECOV_FLUSH"]
    rec = rec_mis + rec_fl
    wrong = max(0.0, e["SLOT_FIRE"] - inst)
    bad = wrong + rec + e["SLOT_KILLED"]
    ren, old = ren_stall(e)
    fe = e["SLOT_FE_EMPTY"] - rec - ren
    be = e["SLOT_BE"] + ren

    brmpki = (
        e.get("COMMIT_MISPRED_BR", 0.0)
        + e.get("COMMIT_MISPRED_JALR", 0.0)
        + e.get("COMMIT_MISPRED_RET", 0.0)
    ) / ki

    return {
        "IPC": inst / cyc,
        "Ret": p(inst),
        "BadSp": p(bad),
        "FE": p(fe),
        "BE": p(be),
        "mispr": p(rec_mis),
        "wrong": p(wrong),
        "killed": p(e["SLOT_KILLED"]),
        "fLat": p(e["SLOT_FE_ICACHE"] + e["SLOT_FE_ITLB"]),
        "fBW": p(e["SLOT_FE_OTHER"] - (ren if old else 0.0)),
        "Mem": p(e["SLOT_BE_HEAD_MISS"] + e["SLOT_BE_HEAD_MEM"]),
        "L1m": p(e["SLOT_BE_HEAD_MISS"]),
        "Core": p(e["SLOT_BE_HEAD_CORE"] + e["SLOT_BE_HEAD_DONE"]),
        "noPR": p(e["SLOT_REN_NOPREG"] if not old else e.get("SLOT_FE_OTHER_NOPREG", 0.0)),
        "noBrTag": p(e.get("SLOT_IDU_NOBRTAG", 0.0) if not old else e.get("SLOT_FE_OTHER_NOBRTAG", 0.0)),
        "ROB": p(e["SLOT_BE_ROB_FULL"] + e.get("SLOT_REN_ROBFULL", 0)),
        "IQ": p(e["SLOT_BE_IQ_FULL"]),
        "LDQ": p(e["SLOT_BE_LDQ_FULL"]),
        "STQ": p(e["SLOT_BE_STQ_FULL"]),
        "beOther": p(e["SLOT_BE_FLUSH_WAIT"] + e["SLOT_BE_SERIAL"]),
        "brMPKI": brmpki,
        "L1dMPKI": e["DC_LD_MISS"] / ki,
        "iMPKI": e["ICACHE_MISS"] / ki,
        "MLP": e["DC_LD_MISS_OUT"] / max(1.0, e["CYC_LD_MISS_OUT"]),
        "raw": e,
    }


def collect_run(sp_dir, res_dirs):
    benches = sorted(os.path.basename(p)[:-8] for p in glob.glob(os.path.join(sp_dir, "*.weights")))
    stats = [{"pts": 0, "bad_slot": 0, "bad_fe": 0, "bad_be": 0} for _ in res_dirs]
    rows = []

    for b in benches:
        w = load_weights(sp_dir, b)
        pts = None
        dir_maps = []
        for d in res_dirs:
            m = {}
            for f in glob.glob(os.path.join(d, b, "ckpt_sp*.pmu_events.csv")):
                mo = re.search(r"ckpt_sp(\d+)_", os.path.basename(f))
                if mo:
                    m[int(mo.group(1))] = f
            dir_maps.append(m)
            pts = set(m.keys()) if pts is None else (pts & set(m.keys()))
        pts = sorted(p for p in (pts or ()) if p in w)
        if not pts:
            continue

        run_metrics = []
        for idx, m in enumerate(dir_maps):
            agg = {}
            for p in pts:
                ev = load_events(m[p])
                s_ok, fe_ok, be_ok = check_identities(ev)
                stats[idx]["pts"] += 1
                if not s_ok:
                    stats[idx]["bad_slot"] += 1
                if not fe_ok:
                    stats[idx]["bad_fe"] += 1
                if not be_ok:
                    stats[idx]["bad_be"] += 1
                wt = w[p]
                for k, v in ev.items():
                    agg[k] = agg.get(k, 0.0) + wt * v
            run_metrics.append(compute_metrics(agg))
        rows.append((b, len(pts), run_metrics))

    return rows, stats


def fmt_row(name, m):
    return (
        "%-15s %5.2f | %5.1f %5.1f %5.1f %5.1f | %5.1f %5.1f | %5.1f %5.1f | "
        "%4.1f %4.1f %4.1f | %4.1f %4.1f %4.1f %4.1f %4.1f | %6.1f %7.1f %5.2f %4.1f"
        % (
            name,
            m["IPC"],
            m["Ret"],
            m["BadSp"],
            m["FE"],
            m["BE"],
            m["mispr"],
            m["wrong"],
            m["fLat"],
            m["fBW"],
            m["Mem"],
            m["L1m"],
            m["Core"],
            m["noPR"],
            m["ROB"],
            m["IQ"],
            m["LDQ"],
            m["STQ"],
            m["brMPKI"],
            m["L1dMPKI"],
            m["iMPKI"],
            m["MLP"],
        )
    )


def summarize(rows, run_idx):
    n = len(rows)
    keys = [
        "Ret", "BadSp", "FE", "BE", "mispr", "wrong", "killed", "fLat", "fBW",
        "Mem", "L1m", "Core", "noPR", "noBrTag", "ROB", "IQ", "LDQ", "STQ",
        "beOther", "brMPKI", "L1dMPKI", "iMPKI", "MLP",
    ]
    out = {k: sum(r[2][run_idx][k] for r in rows) / n for k in keys}
    out["IPC"] = math.exp(sum(math.log(r[2][run_idx]["IPC"]) for r in rows) / n)
    return out


def print_detail(rows, run_idx):
    n = len(rows)
    sample = rows[0][2][run_idx]["raw"]
    iq_keys = sorted(k for k in sample.keys() if k.startswith("SLOT_BE_IQ_"))
    if iq_keys:
        print("\n--- IQ sub-breakdown (% of 8*CYCLES) ---")
        print("%-15s" % "benchmark" + "".join(" %9s" % k.replace("SLOT_BE_IQ_", "")[:9] for k in iq_keys))
        for b, _, ms in rows:
            raw = ms[run_idx]["raw"]
            sl = float(raw["CYCLES"] * SLOTS_PER_CYCLE)
            print("%-15s" % b + "".join(" %9.1f" % (100.0 * raw.get(k, 0.0) / sl) for k in iq_keys))
        print(
            "%-15s" % "Mean"
            + "".join(
                " %9.1f"
                % (sum(100.0 * r[2][run_idx]["raw"].get(k, 0.0) / float(r[2][run_idx]["raw"]["CYCLES"] * SLOTS_PER_CYCLE) for r in rows) / n)
                for k in iq_keys
            )
        )

    occ_keys = sorted(k for k in sample.keys() if k.startswith("OCC_"))
    if occ_keys:
        print("\n--- Avg Occupancy (event / CYCLES) ---")
        print("%-15s" % "benchmark" + "".join(" %8s" % k.replace("OCC_", "")[:8] for k in occ_keys))
        for b, _, ms in rows:
            raw = ms[run_idx]["raw"]
            cyc = float(raw["CYCLES"])
            print("%-15s" % b + "".join(" %8.1f" % (raw.get(k, 0.0) / cyc) for k in occ_keys))
        print(
            "%-15s" % "Mean"
            + "".join(
                " %8.1f" % (sum(r[2][run_idx]["raw"].get(k, 0.0) / float(r[2][run_idx]["raw"]["CYCLES"]) for r in rows) / n)
                for k in occ_keys
            )
        )


def main():
    ap = argparse.ArgumentParser(description="SimPoint-weighted SPEC06 TMA table generator (docs/PMU.md §7 format).")
    ap.add_argument("sp_dir", help="SimPoint weights directory (<bench>.weights)")
    ap.add_argument("res_dirs", nargs="+", help="One <res-dir>, or <base-res-dir> <new-res-dir>")
    ap.add_argument("--base-label", default="基线对比", help="Label for base run comparison row")
    ap.add_argument("--detail", action="store_true", help="Also print IQ sub-breakdown and avg occupancy")
    ap.add_argument("--strict", action="store_true", help="Exit non-zero on any slot identity violation")
    args = ap.parse_args()

    if len(args.res_dirs) > 2:
        ap.error("provide 1 result dir or 2 result dirs (<base> <new>)")

    rows, stats = collect_run(args.sp_dir, args.res_dirs)
    if not rows:
        print("ERROR: no matching SimPoint CSVs found", file=sys.stderr)
        return 2

    target_idx = len(args.res_dirs) - 1
    st = stats[target_idx]
    mean_new = summarize(rows, target_idx)

    print(
        "# pts=%d benches=%d geomean_ipc=%.4f bad_slot_id=%d bad_fe_id=%d bad_be_id=%d"
        % (st["pts"], len(rows), mean_new["IPC"], st["bad_slot"], st["bad_fe"], st["bad_be"])
    )
    if len(args.res_dirs) == 2:
        mean_base = summarize(rows, 0)
        ipc_pct = 100.0 * (mean_new["IPC"] / mean_base["IPC"] - 1.0)
        print(
            "# vs base (%s): geomean_ipc %.4f -> %.4f (%+.2f%%), Ret %+.1fpp, BadSp %+.1fpp, FE %+.1fpp, BE %+.1fpp"
            % (
                args.base_label,
                mean_base["IPC"],
                mean_new["IPC"],
                ipc_pct,
                mean_new["Ret"] - mean_base["Ret"],
                mean_new["BadSp"] - mean_base["BadSp"],
                mean_new["FE"] - mean_base["FE"],
                mean_new["BE"] - mean_base["BE"],
            )
        )

    print()
    print(
        "%-15s %5s | %5s %5s %5s %5s | %5s %5s | %5s %5s | %4s %4s %4s | %4s %4s %4s %4s %4s | %6s %7s %5s %4s"
        % (
            "benchmark",
            "IPC",
            "Ret",
            "BadSp",
            "FE",
            "BE",
            "mispr",
            "wrong",
            "fLat",
            "fBW",
            "Mem",
            "L1m",
            "Core",
            "noPR",
            "ROB",
            "IQ",
            "LDQ",
            "STQ",
            "brMPKI",
            "L1dMPKI",
            "iMPKI",
            "MLP",
        )
    )
    for b, _, ms in rows:
        print(fmt_row(b, ms[target_idx]))
    print(fmt_row("Mean / Geomean", mean_new))
    if len(args.res_dirs) == 2:
        print(fmt_row("(%s)" % args.base_label, summarize(rows, 0)))

    print(
        "\n# Extra means: killed=%.2f%% noBrTag=%.2f%% be_flush_serial=%.2f%%"
        % (mean_new["killed"], mean_new["noBrTag"], mean_new["beOther"])
    )

    if args.detail:
        print_detail(rows, target_idx)

    any_bad = any(s["bad_slot"] or s["bad_fe"] or s["bad_be"] for s in stats)
    if args.strict and any_bad:
        print("ERROR: slot identity violation detected", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
