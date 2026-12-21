#!/usr/bin/env python3
"""Summarize and gate surface-constrained boundary sliding (amended #3092 pre-registration)."""

import argparse
import csv
import os
import statistics
import sys
from collections import Counter


SKIP_STATUSES = {"SkippedSource", "SkippedPrep"}
DENOMINATOR_FIXED = 90
STAGE0_R3B_REF = {
    "sha": "438c507880fcdcab8ac923e3a4d0f2d31028eb02",
    "success": 85,
    "total": 100,
    "med_msj": 0.1505,
    "med_asj": 0.8034,
    "med_hd_pct": 1.380,
    "p95_hd_pct": 3.104,
}


def load_csv(path):
    if not path or not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8-sig") as fh:
        return list(csv.DictReader(fh))


def safe_float(val, default=-1.0):
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def safe_int(val, default=0):
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def is_full_accept(row):
    """All amended #3092 per-mesh criteria: oracle OK, MinSJ >= 0.1, 0 folded bquads, Hausdorff <= 0.5%."""
    hd = safe_float(row.get("hausdorff_pct"), -1.0)
    return (
        row.get("oracle_ok") == "True"
        and safe_float(row.get("min_sj"), -1.0) >= 0.1
        and safe_int(row.get("folded_bquads"), 1) == 0
        and 0.0 <= hd <= 0.5
    )


def pct(num, den):
    return f"{100.0 * num / den:.1f}%" if den > 0 else "n/a"


def evaluate(sliding_rows, stage0_rows=None, expected_prepared=DENOMINATOR_FIXED):
    stage0_rows = stage0_rows or []
    prep_skips = [r for r in sliding_rows if r.get("status") in SKIP_STATUSES]
    eval_r = [r for r in sliding_rows if r.get("status") not in SKIP_STATUSES]
    denom = max(expected_prepared, len(eval_r))

    oracle_ok = [r for r in eval_r if r.get("oracle_ok") == "True"]
    msj_ok = [r for r in eval_r if safe_float(r.get("min_sj")) >= 0.1]
    fold_ok = [r for r in eval_r if safe_int(r.get("folded_bquads"), 1) == 0]
    hd_vals = sorted(safe_float(r.get("hausdorff_pct")) for r in eval_r if safe_float(r.get("hausdorff_pct")) >= 0.0)
    msj_vals = sorted(safe_float(r.get("min_sj")) for r in oracle_ok if safe_float(r.get("min_sj")) > 0.0)
    t_vals = sorted(safe_float(r.get("elapsed_s"), 0.0) for r in eval_r)
    over_20 = [r for r in eval_r if safe_float(r.get("elapsed_s"), 0.0) > 20.0]

    full_ok = [r for r in eval_r if is_full_accept(r)]
    med_hd = statistics.median(hd_vals) if hd_vals else -1.0
    p95_hd = hd_vals[int(0.95 * (len(hd_vals) - 1))] if hd_vals else -1.0
    med_msj = statistics.median(msj_vals) if msj_vals else -1.0
    med_t = statistics.median(t_vals) if t_vals else 0.0

    pow2_bad = [r for r in eval_r if r.get("pow2_exact") == "false"]
    par_bad = [r for r in eval_r if r.get("par_exact") == "false"]

    kills = []
    if pow2_bad or par_bad:
        kills.append(f"determinism failure (pow2_bad={len(pow2_bad)}, par_bad={len(par_bad)})")
    if denom > 0 and (len(full_ok) / denom) < 0.70:
        kills.append(f"Kill 2: full acceptance {len(full_ok)}/{denom} ({pct(len(full_ok), denom)}) < 70%")
    if med_hd < 0.0 or med_hd > 0.5:
        kills.append(f"Kill 3: median Hausdorff {med_hd:.3f}% > 0.5%")
    if med_t > 10.0:
        kills.append(f"Kill 5: median time {med_t:.3f}s > 10.0s")
    if denom > 0 and (len(over_20) / denom) > 0.05:
        kills.append(f"Kill 5: {len(over_20)}/{denom} ({pct(len(over_20), denom)}) > 5% over 20s")

    go = (not kills) and denom > 0 and (len(full_ok) / denom) >= 0.90
    verdict = "KILL" if kills else ("GO" if go else "MISS")

    fc = Counter(r.get("fail_class") or "E_Other" for r in eval_r if not is_full_accept(r))
    s0_eval = [r for r in stage0_rows if r.get("status") not in SKIP_STATUSES]
    s0_valid = sum(1 for r in s0_eval if r.get("oracle_ok") == "True")
    s0_full = sum(1 for r in s0_eval if is_full_accept(r))
    s0_hd = sorted(safe_float(r.get("hausdorff_pct")) for r in s0_eval if safe_float(r.get("hausdorff_pct")) >= 0.0)
    s0_med_hd = statistics.median(s0_hd) if s0_hd else -1.0

    md = [
        f"## Surface-Constrained Boundary Sliding Summary — Verdict: **{verdict}**",
        "",
        f"- **Fixed denominator:** `{denom}` prepared IDs (`SkippedPrep`/`SkippedSource` reported separately: `{len(prep_skips)}`)",
        f"- **Full-criteria accept (`oracle_ok && MinSJ>=0.1 && folds==0 && HD<=0.5%`):** **{len(full_ok)}/{denom}** ({pct(len(full_ok), denom)})",
        f"- **Per-criterion:** oracle `{len(oracle_ok)}/{denom}`, `MinSJ>=0.1`: `{len(msj_ok)}/{denom}`, `folds==0`: `{len(fold_ok)}/{denom}`",
        f"- **Metrics:** med `MSJ={med_msj:.4f}`, med `HD={med_hd:.3f}%` (p95 `{p95_hd:.3f}%`), med `t={med_t:.3f}s`, `>20s`: `{len(over_20)}/{denom}`",
    ]
    if s0_eval:
        md.append(f"- **Stage 0 R3b on same IDs (`1S-stage0`):** valid `{s0_valid}/{denom}`, full-criteria `{s0_full}/{denom}`, med `HD={s0_med_hd:.3f}%`")
    if kills:
        md.append("- **Kill triggers:** " + "; ".join(kills))
    if fc:
        md.append("")
        md.append("### Failure Classes (on non-accepted rows)")
        for k, v in sorted(fc.items()):
            md.append(f"- `{k}`: {v}")
    return {
        "verdict": verdict,
        "exit_code": 0 if verdict == "GO" else 1,
        "denom": denom,
        "prep_skips": len(prep_skips),
        "full_ok": len(full_ok),
        "med_hd": med_hd,
        "med_msj": med_msj,
        "kills": kills,
        "markdown": "\n".join(md) + "\n",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track-1c", required=True)
    ap.add_argument("--track-1s", default="")
    ap.add_argument("--expected-prepared", type=int, default=DENOMINATOR_FIXED)
    ap.add_argument("--out-md", default="")
    args = ap.parse_args()
    res = evaluate(load_csv(args.track_1c), load_csv(args.track_1s), args.expected_prepared)
    if args.out_md:
        with open(args.out_md, "w", encoding="utf-8") as fh:
            fh.write(res["markdown"])
    sys.stdout.write(res["markdown"])
    return res["exit_code"]


if __name__ == "__main__":
    sys.exit(main())
