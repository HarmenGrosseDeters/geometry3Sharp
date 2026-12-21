#!/usr/bin/env python3
"""Summarize and gate GitHub-runner results for hex-untangler-realdata.yml."""

import argparse
import csv
import os
import statistics
import sys
from collections import Counter


SKIP_STATUSES = {"SkippedSource", "SkippedPrep", "SkippedNoValidRest"}
FAIL_CLASS_ORDER = [
    "Q_2D_QuadFold",
    "P_BndPinProven",
    "C_BndConstrained",
    "V_5TetVolMismatch",
    "T_Timeout",
    "C_3DInteriorConv",
    "E_Other",
]


def load_csv(path):
    if not path or not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def load_ids(path):
    with open(path, encoding="utf-8") as fh:
        return [line.strip() for line in fh if line.strip()]


def pct(num, den):
    return f"{100.0 * num / den:.1f}%" if den > 0 else "n/a"


def safe_float(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def safe_int(value, default=0):
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def is_accept(row):
    return row.get("oracle_ok") == "True" and safe_float(row.get("min_sj"), -1.0) > 0.0


def time_stats(rows):
    ts = sorted(safe_float(r.get("untangle_s")) for r in rows)
    if not ts:
        return (0.0, 0.0, 0.0)
    med = statistics.median(ts)
    p90 = ts[min(len(ts) - 1, int(0.9 * (len(ts) - 1)))]
    return (med, p90, ts[-1])


def summarize_track(label, rows, expected_ids, max_single_s, check_feasible=False):
    names = [r.get("name", "").strip() for r in rows]
    name_counts = Counter(names)
    duplicates = sorted(k for k, v in name_counts.items() if v > 1)
    expected_set = set(expected_ids)
    present_set = set(names)
    missing = sorted(expected_set - present_set)
    extra = sorted(present_set - expected_set)

    skip_src = [r for r in rows if r.get("status") == "SkippedSource"]
    skip_prep = [r for r in rows if r.get("status") == "SkippedPrep"]
    skip_rest = [r for r in rows if r.get("status") == "SkippedNoValidRest"]
    eval_r = [r for r in rows if r.get("status") not in SKIP_STATUSES]
    ok_r = [r for r in eval_r if is_accept(r)]
    tangled_init = [r for r in eval_r if safe_int(r.get("init_invalid")) > 0]
    tangled_ok = [r for r in tangled_init if is_accept(r)]

    fail_rows = [r for r in eval_r if not is_accept(r)]
    fc = Counter(r.get("fail_class") or "E_Other" for r in fail_rows)
    silent = [r for r in eval_r if "SILENT_ORACLE_FAIL" in r.get("note", "")]
    bnd_drift = [
        r for r in eval_r
        if r.get("boundary_exact") == "False" and r.get("status") != "Cancelled"
    ]

    pow2_rows = [r for r in eval_r if r.get("pow2_exact", "") != ""]
    par_rows = [r for r in eval_r if r.get("par_exact", "") != ""]
    pow2_fail = [r for r in pow2_rows if r.get("pow2_exact") != "true"]
    par_fail = [r for r in par_rows if r.get("par_exact") != "true"]

    over_20 = [r for r in eval_r if safe_float(r.get("untangle_s")) > max_single_s]
    med_t, p90_t, max_t = time_stats(eval_r)

    feas_ok = None
    feas_den = None
    qfold_info = None
    ok_with_fold = 0
    if check_feasible:
        feas = [r for r in eval_r if r.get("fail_class") != "Q_2D_QuadFold"]
        feas_ok = sum(1 for r in feas if is_accept(r))
        feas_den = len(feas)
        qfold = [r for r in eval_r if r.get("fail_class") == "Q_2D_QuadFold"]
        if qfold:
            fb = [safe_int(r.get("folded_bquads")) for r in qfold]
            qfold_info = {
                "count": len(qfold),
                "fail_total": len(fail_rows),
                "sum_folded": sum(fb),
                "med_folded": statistics.median(fb),
                "max_folded": max(fb),
                "edge_folded": sum(safe_int(r.get("edge_folded_bquads")) for r in qfold),
                "cad_flip": sum(safe_int(r.get("cad_flip_bquads")) for r in qfold),
                "reflex": sum(safe_int(r.get("reflex_bquads")) for r in qfold),
                "collapsed": sum(safe_int(r.get("collapsed_bquads")) for r in qfold),
                "inv_with_2d_fold": sum(safe_int(r.get("inv_with_2d_fold")) for r in qfold),
                "inv_on_bnd": sum(safe_int(r.get("inv_on_bnd")) for r in qfold),
                "inv_interior": sum(safe_int(r.get("inv_interior")) for r in qfold),
            }
        ok_with_fold = sum(1 for r in ok_r if safe_int(r.get("folded_bquads")) > 0)

    return {
        "label": label,
        "total": len(rows),
        "missing": missing,
        "duplicates": duplicates,
        "extra": extra,
        "skip_src": len(skip_src),
        "skip_prep": len(skip_prep),
        "skip_rest": len(skip_rest),
        "eval_count": len(eval_r),
        "ok_count": len(ok_r),
        "init_tangled": len(tangled_init),
        "tangled_ok": len(tangled_ok),
        "init_inv_sum": sum(safe_int(r.get("init_invalid")) for r in eval_r),
        "final_inv_sum": sum(safe_int(r.get("final_invalid")) for r in eval_r),
        "fail_classes": fc,
        "fail_total": len(fail_rows),
        "silent": silent,
        "bnd_drift": bnd_drift,
        "pow2_total": len(pow2_rows),
        "pow2_fail": pow2_fail,
        "par_total": len(par_rows),
        "par_fail": par_fail,
        "over_20": over_20,
        "med_t": med_t,
        "p90_t": p90_t,
        "max_t": max_t,
        "feas_ok": feas_ok,
        "feas_den": feas_den,
        "qfold_info": qfold_info,
        "ok_with_fold": ok_with_fold,
    }


def evaluate(canaries, tracks, expected_ids, max_single_s=20.0):
    summaries = []
    for label, rows, check_feasible in tracks:
        if rows is not None:
            summaries.append(summarize_track(label, rows, expected_ids, max_single_s, check_feasible))

    invalid_reasons = []
    kill_reasons = []
    warn_reasons = []

    if canaries is not None:
        if not canaries:
            invalid_reasons.append("canaries CSV is empty")
        else:
            for c in canaries:
                if "SILENT_ORACLE_FAIL" in c.get("note", ""):
                    kill_reasons.append(f"canary silent oracle failure: {c.get('name')}")
                if c.get("pow2_exact") == "false" or c.get("par_exact") == "false":
                    invalid_reasons.append(f"canary invariance failure: {c.get('name')}")

    total_eval = sum(s["eval_count"] for s in summaries)
    total_over_20 = sum(len(s["over_20"]) for s in summaries)
    for s in summaries:
        if s["missing"]:
            invalid_reasons.append(f"{s['label']}: missing {len(s['missing'])} expected id(s)")
        if s["duplicates"]:
            invalid_reasons.append(f"{s['label']}: duplicate id(s): {', '.join(s['duplicates'][:5])}")
        if s["silent"]:
            kill_reasons.append(f"{s['label']}: {len(s['silent'])} SILENT_ORACLE_FAIL row(s)")
        if s["bnd_drift"]:
            kill_reasons.append(f"{s['label']}: {len(s['bnd_drift'])} non-cancelled boundary drift row(s)")
        if s["pow2_fail"]:
            invalid_reasons.append(f"{s['label']}: {len(s['pow2_fail'])} pow2_exact=false row(s)")
        if s["par_fail"]:
            invalid_reasons.append(f"{s['label']}: {len(s['par_fail'])} par_exact=false row(s)")
        if s["eval_count"] > 0 and s["med_t"] > 10.0:
            kill_reasons.append(f"{s['label']}: median untangle time {s['med_t']:.3f}s > 10.0s")
        if s["over_20"]:
            warn_reasons.append(
                f"{s['label']}: {len(s['over_20'])}/{s['eval_count']} mesh(es) exceeded {max_single_s:.1f}s"
            )
            if s["eval_count"] > 0 and (len(s["over_20"]) / s["eval_count"]) > 0.05:
                kill_reasons.append(
                    f"{s['label']}: {len(s['over_20'])}/{s['eval_count']} "
                    f"({pct(len(s['over_20']), s['eval_count'])}) > 5% over {max_single_s:.1f}s rule"
                )
        if s["feas_den"] is not None and s["feas_den"] > 0:
            feas_ratio = s["feas_ok"] / s["feas_den"]
            if feas_ratio < 0.95:
                warn_reasons.append(
                    f"{s['label']}: boundary-feasible acceptance {s['feas_ok']}/{s['feas_den']} "
                    f"({pct(s['feas_ok'], s['feas_den'])}) < 95%"
                )

    if invalid_reasons:
        verdict = "INVALID"
    elif kill_reasons:
        verdict = "KILL"
    elif warn_reasons:
        verdict = "WARN"
    else:
        verdict = "PASS"

    md = []
    md.append(f"## Hex Untangler Real-Data Summary — Verdict: **{verdict}**")
    md.append("")
    if invalid_reasons:
        md.append("**Run validity errors:** " + "; ".join(invalid_reasons))
        md.append("")
    if kill_reasons:
        md.append("**Kill-rule triggers:** " + "; ".join(kill_reasons))
        md.append("")
    if warn_reasons:
        md.append("**Warnings / 20 s rule notes:** " + "; ".join(warn_reasons))
        md.append("")

    if canaries:
        md.append("### Canaries")
        md.append("| Canary | Hexes | Status | Fail Class | Invalid (`init -> final`) | MinSJ | Oracle | `2^k` | `ser==par` | Time (s) |")
        md.append("| --- | ---: | --- | --- | --- | ---: | --- | --- | --- | ---: |")
        for c in canaries:
            md.append(
                f"| `{c['name']}` | {c['hexes']} | `{c['status']}` | `{c['fail_class']}` | "
                f"{c['init_invalid']} -> {c['final_invalid']} | {c['min_sj']} | {c['oracle_ok']} | "
                f"{c.get('pow2_exact') or 'n/a'} | {c.get('par_exact') or 'n/a'} | {safe_float(c['untangle_s']):.3f} |"
            )
        md.append("")

    md.append("### Track Summary (Headline: `1A` and `1B` with `MinSJ > 0` and Exact Oracle OK; `2-perturbed` is a regression check only)")
    md.append("| Track | Eval | Init Tangled | Raw Acceptance | Feasible Acc. (excl. `Q_2D_QuadFold`) | Invalid (`init -> final`) | `2^k` | `ser==par` | Over `20 s` | Time (med / p90 / max) |")
    md.append("| --- | ---: | --- | --- | --- | --- | --- | --- | ---: | --- |")
    for s in summaries:
        feas = f"{s['feas_ok']}/{s['feas_den']} ({pct(s['feas_ok'], s['feas_den'])})" if s["feas_den"] is not None else "n/a"
        p2 = f"{s['pow2_total'] - len(s['pow2_fail'])}/{s['pow2_total']}" if s["pow2_total"] else "n/a"
        pr = f"{s['par_total'] - len(s['par_fail'])}/{s['par_total']}" if s["par_total"] else "n/a"
        lbl = s["label"] + " *(regression check only)*" if s["label"].startswith("2-") else s["label"]
        md.append(
            f"| **{lbl}** | {s['eval_count']} | {s['init_tangled']}/{s['eval_count']} ({pct(s['init_tangled'], s['eval_count'])}) | "
            f"{s['ok_count']}/{s['eval_count']} ({pct(s['ok_count'], s['eval_count'])}) | {feas} | "
            f"{s['init_inv_sum']} -> {s['final_inv_sum']} | {p2} | {pr} | {len(s['over_20'])} | "
            f"{s['med_t']:.3f}s / {s['p90_t']:.3f}s / {s['max_t']:.3f}s |"
        )
    md.append("")

    extra_classes = sorted({fc_name for s in summaries for fc_name in s["fail_classes"] if fc_name not in FAIL_CLASS_ORDER})
    all_classes = list(FAIL_CLASS_ORDER) + extra_classes
    md.append("### Failure Classes")
    header = "| Failure Class | " + " | ".join(s["label"] for s in summaries) + " |"
    sep = "| --- | " + " | ".join("---:" for _ in summaries) + " |"
    md.append(header)
    md.append(sep)
    for fc_name in all_classes:
        vals = [str(s["fail_classes"].get(fc_name, 0)) for s in summaries]
        md.append(f"| `{fc_name}` | " + " | ".join(vals) + " |")
    md.append("| **Total failures** | " + " | ".join(str(s["fail_total"]) for s in summaries) + " |")
    md.append("")

    for s in summaries:
        qi = s["qfold_info"]
        if qi:
            md.append(
                f"### 2D Fold-Overs for the Quad Lane ({s['label']})\n"
                f"- `Q_2D_QuadFold`: **{qi['count']}/{qi['fail_total']}** ({pct(qi['count'], qi['fail_total'])}) of failures\n"
                f"- Folded boundary quads: **{qi['sum_folded']}** (med {qi['med_folded']}, max {qi['max_folded']}) — "
                f"edge folds `>165 deg`: {qi['edge_folded']}, reflex: {qi['reflex']}, CAD-normal flips: {qi['cad_flip']}, collapsed: {qi['collapsed']}\n"
                f"- Failing hexes touching a 2D-folded quad: **{qi['inv_with_2d_fold']}** (on boundary: {qi['inv_on_bnd']}, interior: {qi['inv_interior']})\n"
                f"- `Success` meshes still carrying folded/reflex boundary quads: **{s['ok_with_fold']}**"
            )
            md.append("")

    md.append(f"### 20 s Rule Audit (`> {max_single_s:.1f} s` single `VolumetricMeshUntangler.Compute` call)")
    md.append(f"- Total evaluated invocations over `{max_single_s:.1f} s`: **{total_over_20}/{total_eval}**")
    over_rows = []
    for s in summaries:
        for r in s["over_20"]:
            over_rows.append((s["label"], r))
    if over_rows:
        md.append("| Track | Mesh | Hexes | Status | Fail Class | Time (s) |")
        md.append("| --- | --- | ---: | --- | --- | ---: |")
        for lbl, r in sorted(over_rows, key=lambda x: safe_float(x[1].get("untangle_s")), reverse=True):
            md.append(
                f"| {lbl} | `{r.get('name')}` | {r.get('hexes')} | `{r.get('status')}` | "
                f"`{r.get('fail_class')}` | {safe_float(r.get('untangle_s')):.3f} |"
            )
    else:
        md.append("- None.")
    md.append("")

    exit_code = 1 if (invalid_reasons or kill_reasons) else 0
    return {
        "verdict": verdict,
        "exit_code": exit_code,
        "invalid_reasons": invalid_reasons,
        "kill_reasons": kill_reasons,
        "warn_reasons": warn_reasons,
        "total_over_20": total_over_20,
        "summaries": summaries,
        "markdown": "\n".join(md),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--canaries", default="")
    ap.add_argument("--track-1a", default="")
    ap.add_argument("--track-1b", default="")
    ap.add_argument("--track-2", default="")
    ap.add_argument("--expected-ids", required=True)
    ap.add_argument("--max-single-s", type=float, default=20.0)
    ap.add_argument("--out-md", default="")
    args = ap.parse_args(argv)

    expected_ids = load_ids(args.expected_ids)
    canaries = load_csv(args.canaries) if args.canaries else None
    tracks = []
    if args.track_1a:
        tracks.append(("1A-raw-pillow", load_csv(args.track_1a), False))
    if args.track_1b:
        tracks.append(("1B-projected", load_csv(args.track_1b), True))
    if args.track_2:
        tracks.append(("2-perturbed", load_csv(args.track_2), False))

    res = evaluate(canaries, tracks, expected_ids, max_single_s=args.max_single_s)
    if args.out_md:
        out_dir = os.path.dirname(args.out_md)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        with open(args.out_md, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(res["markdown"] + "\n")
    print(res["markdown"])
    return res["exit_code"]


if __name__ == "__main__":
    sys.exit(main())
