#!/usr/bin/env python3
"""Summarize and gate surface-constrained boundary sliding and multi-cap resolution scans (#3092)."""

import argparse
import csv
import os
import re
import statistics
import sys
from collections import Counter, defaultdict


SKIP_STATUSES = {"SkippedSource", "SkippedPrep"}
DENOMINATOR_FIXED = 90
CAP_TRACK_RE = re.compile(r"^1C-cap(\d+)k$")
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


def measured_hd(row):
    """Return measured symmetric Hausdorff % or None for timeouts, non-Success, or uncomputed rows."""
    if row.get("status") != "Success" or row.get("fail_class") == "T_Timeout":
        return None
    raw = (row.get("hausdorff_pct") or "").strip()
    if not raw:
        return None
    val = safe_float(raw, -1.0)
    if val < 0.0:
        return None
    if val == 0.0 and row.get("oracle_ok") != "True":
        return None
    return val


def is_fold_free(row):
    return row.get("status") == "Success" and safe_int(row.get("folded_bquads"), 1) == 0


def is_feasible_20s(row):
    """Amendment #3 feasibility criterion: valid, measured HD <= 0.5%, total time <= 20.0s."""
    hd = measured_hd(row)
    return (
        row.get("status") == "Success"
        and row.get("oracle_ok") == "True"
        and hd is not None
        and 0.0 <= hd <= 0.5
        and safe_float(row.get("elapsed_s"), 1e9) <= 20.0
    )


def is_full_accept(row):
    """All amended #3092 per-mesh criteria: Success, oracle OK, MinSJ >= 0.1, 0 folded bquads, HD <= 0.5%."""
    hd = measured_hd(row)
    return (
        row.get("status") == "Success"
        and row.get("oracle_ok") == "True"
        and safe_float(row.get("min_sj"), -1.0) >= 0.1
        and is_fold_free(row)
        and hd is not None
        and 0.0 <= hd <= 0.5
    )


def pct(num, den):
    return f"{100.0 * num / den:.1f}%" if den > 0 else "n/a"


def summarize_determinism(rows):
    p2_true = sum(1 for r in rows if (r.get("pow2_exact") or "").strip() == "true")
    p2_false = sum(1 for r in rows if (r.get("pow2_exact") or "").strip() == "false")
    pr_true = sum(1 for r in rows if (r.get("par_exact") or "").strip() == "true")
    pr_false = sum(1 for r in rows if (r.get("par_exact") or "").strip() == "false")
    return {
        "pow2_true": p2_true,
        "pow2_false": p2_false,
        "pow2_checked": p2_true + p2_false,
        "par_true": pr_true,
        "par_false": pr_false,
        "par_checked": pr_true + pr_false,
    }


def summarize_stage0_paired(stage0_rows, eval_ids, denom):
    if not stage0_rows:
        return None
    paired = [r for r in stage0_rows if r.get("name") in eval_ids] if eval_ids else list(stage0_rows)
    s0_valid = sum(1 for r in paired if r.get("status") == "Success" and r.get("oracle_ok") == "True")
    s0_msj = sum(1 for r in paired if r.get("status") == "Success" and safe_float(r.get("min_sj")) >= 0.1)
    s0_fold = sum(1 for r in paired if is_fold_free(r))
    s0_hd_vals = sorted(h for h in (measured_hd(r) for r in paired) if h is not None)
    s0_hd_ok = sum(1 for h in s0_hd_vals if h <= 0.5)
    s0_full = sum(1 for r in paired if is_full_accept(r))
    s0_feas = sum(1 for r in paired if is_feasible_20s(r))
    s0_t_vals = sorted(safe_float(r.get("elapsed_s"), 0.0) for r in paired)
    s0_over20 = sum(1 for t in s0_t_vals if t > 20.0)
    s0_all_valid = sum(1 for r in stage0_rows if r.get("status") == "Success" and r.get("oracle_ok") == "True")
    return {
        "paired_n": len(paired),
        "denom": denom,
        "valid": s0_valid,
        "msj_ok": s0_msj,
        "fold_ok": s0_fold,
        "hd_ok": s0_hd_ok,
        "full_ok": s0_full,
        "feas_ok": s0_feas,
        "hd_measured": len(s0_hd_vals),
        "med_hd": statistics.median(s0_hd_vals) if s0_hd_vals else -1.0,
        "p95_hd": s0_hd_vals[int(0.95 * (len(s0_hd_vals) - 1))] if s0_hd_vals else -1.0,
        "med_t": statistics.median(s0_t_vals) if s0_t_vals else 0.0,
        "over_20": s0_over20,
        "all_rows_n": len(stage0_rows),
        "all_rows_valid": s0_all_valid,
    }


PHASE_RE = re.compile(
    r"ph\[oct=([0-9.]+),samp=([0-9.]+),bvh=([0-9.]+);"
    r"s_reb=([0-9.]+),s_proj=([0-9.]+),s_unt=([0-9.]+),s_eval=([0-9.]+)"
    r"(?:;([^\]]*))?\]"
)
ROUND_RE = re.compile(r"r\d+=([0-9.]+)/([0-9.]+)/([0-9.]+)")


def parse_phases(note):
    m = PHASE_RE.search(note or "")
    if not m:
        return None
    rounds = []
    if m.group(8):
        for rm in ROUND_RE.finditer(m.group(8)):
            rounds.append((float(rm.group(1)), float(rm.group(2)), float(rm.group(3))))
    return {
        "oct": float(m.group(1)),
        "samp": float(m.group(2)),
        "bvh": float(m.group(3)),
        "s_reb": float(m.group(4)),
        "s_proj": float(m.group(5)),
        "s_unt": float(m.group(6)),
        "s_eval": float(m.group(7)),
        "rounds": rounds,
    }


def med_p90(vals):
    if not vals:
        return None, None
    s = sorted(vals)
    med = statistics.median(s)
    p90 = s[min(len(s) - 1, int(0.90 * (len(s) - 1)))]
    return med, p90


def fmt_mp90(vals):
    m, p = med_p90(vals)
    if m is None:
        return "—"
    return f"{m:.3f} / {p:.3f}"


def evaluate_multicap(sliding_rows, stage0_rows=None, expected_prepared=DENOMINATOR_FIXED):
    stage0_rows = stage0_rows or []
    by_cap = defaultdict(list)
    for r in sliding_rows:
        m = CAP_TRACK_RE.match((r.get("track") or "").strip())
        if m:
            by_cap[int(m.group(1)) * 1000].append(r)

    caps_sorted = sorted(by_cap.keys())
    eval_ids = set()
    skip_ids = set()
    for cap in caps_sorted:
        for r in by_cap[cap]:
            nm = r.get("name") or ""
            if r.get("status") in SKIP_STATUSES:
                skip_ids.add(nm)
            else:
                eval_ids.add(nm)
    skip_ids -= eval_ids
    denom = max(expected_prepared, len(eval_ids))

    cap_results = {}
    phase_lines = []
    max_cap_feas = 0
    total_cap_violations = 0
    best_feas_ids = set()

    for cap in caps_sorted:
        eval_r = [r for r in by_cap[cap] if r.get("status") not in SKIP_STATUSES]
        oracle_ok = [r for r in eval_r if r.get("status") == "Success" and r.get("oracle_ok") == "True"]
        msj_ok = [r for r in eval_r if r.get("status") == "Success" and safe_float(r.get("min_sj")) >= 0.1]
        fold_ok = [r for r in eval_r if is_fold_free(r)]
        hd_vals = sorted(h for h in (measured_hd(r) for r in eval_r) if h is not None)
        hd_ok = [h for h in hd_vals if h <= 0.5]
        feas_rows = [r for r in eval_r if is_feasible_20s(r)]
        full_rows = [r for r in eval_r if is_full_accept(r)]
        full5_rows = [r for r in full_rows if safe_float(r.get("elapsed_s"), 1e9) <= 20.0]
        t_vals = sorted(safe_float(r.get("elapsed_s"), 0.0) for r in eval_r)
        over_20 = sum(1 for t in t_vals if t > 20.0)
        msj_vals = sorted(safe_float(r.get("min_sj")) for r in oracle_ok if safe_float(r.get("min_sj")) > 0.0)
        hex_vals = [safe_int(r.get("hexes"), 0) for r in eval_r if safe_int(r.get("hexes"), 0) > 0]
        cap_viol = sum(1 for r in eval_r if safe_int(r.get("hexes"), 0) > cap)
        hex_exceed = sum(1 for r in eval_r if r.get("status") == "HexBudgetExceeded")
        total_cap_violations += cap_viol
        max_cap_feas = max(max_cap_feas, len(feas_rows))
        for r in feas_rows:
            best_feas_ids.add(r.get("name"))
        cap_results[cap] = {
            "cap": cap,
            "oracle_ok": len(oracle_ok),
            "msj_ok": len(msj_ok),
            "fold_ok": len(fold_ok),
            "hd_ok": len(hd_ok),
            "hd_measured": len(hd_vals),
            "med_hd": statistics.median(hd_vals) if hd_vals else -1.0,
            "p95_hd": hd_vals[int(0.95 * (len(hd_vals) - 1))] if hd_vals else -1.0,
            "feas_ok": len(feas_rows),
            "full_ok": len(full_rows),
            "full5_ok": len(full5_rows),
            "med_msj": statistics.median(msj_vals) if msj_vals else -1.0,
            "med_t": statistics.median(t_vals) if t_vals else 0.0,
            "over_20": over_20,
            "max_hexes": max(hex_vals) if hex_vals else 0,
            "cap_violations": cap_viol,
            "hex_budget_exceeded": hex_exceed,
        }
        phs = [p for p in (parse_phases(r.get("note")) for r in eval_r) if p is not None]
        if phs:
            r_reb = [rt[0] for p in phs for rt in p["rounds"]]
            r_proj = [rt[1] for p in phs for rt in p["rounds"]]
            r_unt = [rt[2] for p in phs for rt in p["rounds"]]
            phase_lines.append(
                f"| `{cap // 1000}k` (n={len(phs)}, rounds={len(r_reb)}) | "
                f"{fmt_mp90([p['oct'] for p in phs])} | {fmt_mp90([p['samp'] for p in phs])} | {fmt_mp90([p['bvh'] for p in phs])} | "
                f"{fmt_mp90([p['s_reb'] for p in phs])} | {fmt_mp90([p['s_proj'] for p in phs])} | {fmt_mp90([p['s_unt'] for p in phs])} | {fmt_mp90([p['s_eval'] for p in phs])} | "
                f"{fmt_mp90(r_reb)} | {fmt_mp90(r_proj)} | {fmt_mp90(r_unt)} |"
            )

    det = summarize_determinism([r for r in sliding_rows if r.get("status") not in SKIP_STATUSES])
    reasons = []
    if det["pow2_false"] > 0 or det["par_false"] > 0:
        reasons.append(f"determinism failure (pow2_false={det['pow2_false']}, par_false={det['par_false']})")
    if total_cap_violations > 0:
        reasons.append(f"hard cap violation ({total_cap_violations} rows exceeded cap)")
    if denom <= 0 or (max_cap_feas / denom) < 0.70:
        reasons.append(f"best single cap feasible {max_cap_feas}/{denom} ({pct(max_cap_feas, denom)}) < 70%")

    verdict = "FEASIBLE" if not reasons else "INFEASIBLE"
    s0 = summarize_stage0_paired(stage0_rows, eval_ids, denom)

    md = [
        f"## Hard-Cap Resolution Scan Summary (Amendment #3) — Verdict: **{verdict}**",
        "",
        f"- **Fixed denominator:** `{denom}` prepared IDs (`SkippedPrep`/`SkippedSource` reported separately: `{len(skip_ids)}`)",
        f"- **Feasibility criterion:** `Success && oracle_ok && measured HD <= 0.5% && total elapsed_s (prep+slide) <= 20.0s` (target `>= 70%`, i.e. `{int(0.7 * denom)}`/{denom} at any cap)",
        f"- **Best single cap:** `{max_cap_feas}/{denom}` ({pct(max_cap_feas, denom)}); **union across caps:** `{len(best_feas_ids)}/{denom}` ({pct(len(best_feas_ids), denom)})",
        f"- **Real-data determinism:** `pow2_exact` `{det['pow2_true']}/{det['pow2_checked']}` (`false={det['pow2_false']}`), `par_exact` `{det['par_true']}/{det['par_checked']}` (`false={det['par_false']}`)",
        "",
        "| Cap | Oracle OK | MinSJ>=0.1 | Folds==0 | HD<=0.5% | Feasible (HD<=0.5% & <=20s) | Full-4 / Full-5 | Med HD (n) / p95 | Med t (s) / >20s | Max hex / cap viol / >cap |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for cap in caps_sorted:
        c = cap_results[cap]
        md.append(
            f"| `{cap // 1000}k` | `{c['oracle_ok']}/{denom}` | `{c['msj_ok']}/{denom}` | `{c['fold_ok']}/{denom}` | "
            f"`{c['hd_ok']}/{denom}` | **`{c['feas_ok']}/{denom}`** ({pct(c['feas_ok'], denom)}) | "
            f"`{c['full_ok']}/{c['full5_ok']}` | `{c['med_hd']:.3f}%` (n={c['hd_measured']}) / `{c['p95_hd']:.3f}%` | "
            f"`{c['med_t']:.3f}s` / `{c['over_20']}/{denom}` ({pct(c['over_20'], denom)}) | "
            f"`{c['max_hexes']}` / `{c['cap_violations']}` / `{c['hex_budget_exceeded']}` |"
        )
    if phase_lines:
        md.extend([
            "",
            "### Phase Times (s) — median / p90",
            "",
            "| Cap | Prep Octree | Prep Sampling | Prep BVH | Slide Rebuild | Slide Proj | Slide Untangle | Slide Eval | Round Rebuild | Round Proj | Round Untangle |",
            "|:---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ])
        md.extend(phase_lines)
    if s0 is not None:
        md.append("")
        md.append(
            f"- **Stage 0 R3b (`1S-stage0`, paired on same `{denom}` IDs; all `{s0['all_rows_n']}` rows valid `{s0['all_rows_valid']}/{s0['all_rows_n']}`):** "
            f"oracle `{s0['valid']}/{denom}`, `MinSJ>=0.1`: `{s0['msj_ok']}/{denom}`, `folds==0`: `{s0['fold_ok']}/{denom}`, "
            f"`HD<=0.5%`: `{s0['hd_ok']}/{denom}`, feasible (`<=0.5% & <=20s`): `{s0['feas_ok']}/{denom}`, "
            f"full-4: `{s0['full_ok']}/{denom}`, med `HD={s0['med_hd']:.3f}%` (n={s0['hd_measured']}, p95 `{s0['p95_hd']:.3f}%`), "
            f"med `t={s0['med_t']:.3f}s`, `>20s`: `{s0['over_20']}/{denom}`"
        )
    if reasons:
        md.append("- **Infeasible triggers:** " + "; ".join(reasons))

    return {
        "mode": "multicap",
        "verdict": verdict,
        "exit_code": 0 if verdict == "FEASIBLE" else 1,
        "denom": denom,
        "prep_skips": len(skip_ids),
        "caps": cap_results,
        "max_cap_feasible": max_cap_feas,
        "union_feasible": len(best_feas_ids),
        "cap_violations": total_cap_violations,
        "determinism": det,
        "stage0": s0,
        "markdown": "\n".join(md) + "\n",
    }


def evaluate(sliding_rows, stage0_rows=None, expected_prepared=DENOMINATOR_FIXED):
    if any(CAP_TRACK_RE.match((r.get("track") or "").strip()) for r in sliding_rows):
        return evaluate_multicap(sliding_rows, stage0_rows, expected_prepared)

    stage0_rows = stage0_rows or []
    prep_skips = [r for r in sliding_rows if r.get("status") in SKIP_STATUSES]
    eval_r = [r for r in sliding_rows if r.get("status") not in SKIP_STATUSES]
    eval_ids = {r.get("name") for r in eval_r if r.get("name")}
    denom = max(expected_prepared, len(eval_r))

    oracle_ok = [r for r in eval_r if r.get("status") == "Success" and r.get("oracle_ok") == "True"]
    msj_ok = [r for r in eval_r if r.get("status") == "Success" and safe_float(r.get("min_sj")) >= 0.1]
    fold_ok = [r for r in eval_r if is_fold_free(r)]
    hd_vals = sorted(h for h in (measured_hd(r) for r in eval_r) if h is not None)
    msj_vals = sorted(safe_float(r.get("min_sj")) for r in oracle_ok if safe_float(r.get("min_sj")) > 0.0)
    t_vals = sorted(safe_float(r.get("elapsed_s"), 0.0) for r in eval_r)
    over_20 = [r for r in eval_r if safe_float(r.get("elapsed_s"), 0.0) > 20.0]

    full_ok = [r for r in eval_r if is_full_accept(r)]
    med_hd = statistics.median(hd_vals) if hd_vals else -1.0
    p95_hd = hd_vals[int(0.95 * (len(hd_vals) - 1))] if hd_vals else -1.0
    med_msj = statistics.median(msj_vals) if msj_vals else -1.0
    med_t = statistics.median(t_vals) if t_vals else 0.0

    det = summarize_determinism(eval_r)

    kills = []
    if det["pow2_false"] > 0 or det["par_false"] > 0:
        kills.append(f"determinism failure (pow2_bad={det['pow2_false']}, par_bad={det['par_false']})")
    if denom > 0 and (len(full_ok) / denom) < 0.70:
        kills.append(f"Kill 2: full acceptance {len(full_ok)}/{denom} ({pct(len(full_ok), denom)}) < 70%")
    if med_hd < 0.0 or med_hd > 0.5:
        kills.append(f"Kill 3: median Hausdorff {med_hd:.3f}% (n={len(hd_vals)}) > 0.5%")
    if med_t > 10.0:
        kills.append(f"Kill 5: median time {med_t:.3f}s > 10.0s")
    if denom > 0 and (len(over_20) / denom) > 0.05:
        kills.append(f"Kill 5: {len(over_20)}/{denom} ({pct(len(over_20), denom)}) > 5% over 20s")

    go = (not kills) and denom > 0 and (len(full_ok) / denom) >= 0.90
    verdict = "KILL" if kills else ("GO" if go else "MISS")

    fc = Counter(r.get("fail_class") or "E_Other" for r in eval_r if not is_full_accept(r))
    s0 = summarize_stage0_paired(stage0_rows, eval_ids, denom)

    md = [
        f"## Surface-Constrained Boundary Sliding Summary — Verdict: **{verdict}**",
        "",
        f"- **Fixed denominator:** `{denom}` prepared IDs (`SkippedPrep`/`SkippedSource` reported separately: `{len(prep_skips)}`)",
        f"- **Full-criteria accept (`Success && oracle_ok && MinSJ>=0.1 && folds==0 && HD<=0.5%`):** **{len(full_ok)}/{denom}** ({pct(len(full_ok), denom)})",
        f"- **Per-criterion:** oracle `{len(oracle_ok)}/{denom}`, `MinSJ>=0.1`: `{len(msj_ok)}/{denom}`, `folds==0`: `{len(fold_ok)}/{denom}`",
        f"- **Metrics:** med `MSJ={med_msj:.4f}`, med `HD={med_hd:.3f}%` (n={len(hd_vals)}, p95 `{p95_hd:.3f}%`), med `t={med_t:.3f}s`, `>20s`: `{len(over_20)}/{denom}`",
        f"- **Real-data determinism:** `pow2_exact` `{det['pow2_true']}/{det['pow2_checked']}`, `par_exact` `{det['par_true']}/{det['par_checked']}`",
    ]
    if s0 is not None:
        md.append(
            f"- **Stage 0 R3b on same `{denom}` IDs (`1S-stage0`, all `{s0['all_rows_n']}` rows valid `{s0['all_rows_valid']}/{s0['all_rows_n']}`):** "
            f"valid `{s0['valid']}/{denom}`, full-criteria `{s0['full_ok']}/{denom}`, med `HD={s0['med_hd']:.3f}%` (n={s0['hd_measured']})"
        )
    if kills:
        md.append("- **Kill triggers:** " + "; ".join(kills))
    if fc:
        md.append("")
        md.append("### Failure Classes (on non-accepted rows)")
        for k, v in sorted(fc.items()):
            md.append(f"- `{k}`: {v}")
    return {
        "mode": "single",
        "verdict": verdict,
        "exit_code": 0 if verdict == "GO" else 1,
        "denom": denom,
        "prep_skips": len(prep_skips),
        "full_ok": len(full_ok),
        "fold_ok": len(fold_ok),
        "hd_measured": len(hd_vals),
        "med_hd": med_hd,
        "med_msj": med_msj,
        "kills": kills,
        "determinism": det,
        "stage0": s0,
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
