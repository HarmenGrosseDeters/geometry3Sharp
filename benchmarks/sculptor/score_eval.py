#!/usr/bin/env python3
"""Aggregate M4 builder stats and blind-judge scores into a deterministic summary JSON/Markdown report."""
import json
import math
import os
import statistics
import sys


def percentile(vals, q):
    if not vals:
        return None
    s = sorted(vals)
    pos = (len(s) - 1) * q
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return s[lo]
    return s[lo] + (s[hi] - s[lo]) * (pos - lo)


def main():
    if len(sys.argv) != 5:
        print("usage: score_eval.py <prompts.json> <builder_results.json> <judge_scores.json> <key_private.json>", file=sys.stderr)
        sys.exit(2)

    with open(sys.argv[1], "r", encoding="utf-8") as f:
        cfg = json.load(f)
    with open(sys.argv[2], "r", encoding="utf-8") as f:
        builder = json.load(f)
    with open(sys.argv[3], "r", encoding="utf-8") as f:
        judge_raw = json.load(f)
    with open(sys.argv[4], "r", encoding="utf-8") as f:
        key_map = json.load(f)

    # Map anon_id -> judge entry, then true_id -> judge entry
    by_true = {}
    for entry in judge_raw:
        aid = entry["item_id"]
        if aid not in key_map:
            continue
        tid = key_map[aid]["true_id"]
        by_true[tid] = entry

    b_map = {r["id"]: r for r in builder["items"]}
    pass_score = cfg["judge_pass_score"]

    # Canary
    canary_res = b_map.get("canary", {})
    c_vol = canary_res.get("volume")
    c_smooth = cfg["canary"]["analytic_smooth_volume"]
    c_smooth_rel = abs(c_vol - c_smooth) / c_smooth if c_vol is not None else None
    canary_ok = (
        canary_res.get("clean") is True
        and canary_res.get("all_exact") is True
        and canary_res.get("genus") == cfg["canary"]["expected_genus"]
        and c_smooth_rel is not None
        and c_smooth_rel <= cfg["canary"]["smooth_rel_tol"]
    )

    # Decoys
    decoy_rows = []
    for d in cfg["decoys"]:
        jr = by_true.get(d["id"], {})
        sc = jr.get("score")
        decoy_rows.append({"id": d["id"], "prompt": d["prompt"], "score": sc, "ok": sc is not None and sc <= 2, "note": jr.get("note", "")})

    # Prompts
    rows = []
    causes = {}
    steps = []
    passed = 0
    clean_count = 0
    exact_count = 0
    judge_pass = 0

    for p in cfg["prompts"]:
        pid = p["id"]
        br = b_map.get(pid, {})
        jr = by_true.get(pid, {})
        is_clean = br.get("clean") is True
        is_exact = br.get("all_exact") is True and br.get("band_certified_ops", 0) == 0
        sc = jr.get("score")
        j_ok = sc is not None and sc >= pass_score
        built = br.get("status") == "ok" and br.get("render_exists") is True
        if is_clean:
            clean_count += 1
        if is_exact:
            exact_count += 1
        if j_ok:
            judge_pass += 1
        if br.get("op_count") is not None:
            steps.append(br["op_count"])

        fail_reasons = []
        if not built:
            fail_reasons.append(br.get("failure_cause") or "build_failed")
        else:
            if not is_clean:
                fail_reasons.append("not_clean")
            if not is_exact:
                fail_reasons.append("non_exact_op")
            if not j_ok:
                fail_reasons.append("judge_fit_below_threshold")

        ok = len(fail_reasons) == 0
        if ok:
            passed += 1
        for c in fail_reasons:
            causes[c] = causes.get(c, 0) + 1

        rows.append({
            "id": pid,
            "group": p["group"],
            "prompt": p["prompt"],
            "pass": ok,
            "clean": is_clean,
            "all_exact": is_exact,
            "op_count": br.get("op_count"),
            "tool_calls": br.get("tool_calls"),
            "triangles": br.get("triangles"),
            "volume": br.get("volume"),
            "genus": br.get("genus"),
            "min_wall_thickness": br.get("min_wall_thickness"),
            "refused_ops": br.get("refused_ops", 0),
            "judge_score": sc,
            "judge_note": jr.get("note", ""),
            "fail_reasons": fail_reasons,
        })

    summary = {
        "canary": {
            "pass": canary_ok,
            "volume": c_vol,
            "smooth_analytic_volume": c_smooth,
            "smooth_rel_err": c_smooth_rel,
            "genus": canary_res.get("genus"),
            "clean": canary_res.get("clean"),
            "all_exact": canary_res.get("all_exact"),
            "op_count": canary_res.get("op_count"),
            "triangles": canary_res.get("triangles"),
        },
        "decoys": decoy_rows,
        "total_prompts": len(cfg["prompts"]),
        "passed": passed,
        "success_rate": passed / len(cfg["prompts"]),
        "clean_count": clean_count,
        "exact_count": exact_count,
        "judge_pass_count": judge_pass,
        "steps_median": statistics.median(steps) if steps else None,
        "steps_p90": percentile(steps, 0.90),
        "steps_max": max(steps) if steps else None,
        "failures_by_cause": causes,
        "items": rows,
    }
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
