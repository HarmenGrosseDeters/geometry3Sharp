#!/usr/bin/env python3
"""Aggregate M4 builder stats and blind-judge scores into a deterministic, fail-closed report."""
import argparse
import json
import math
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
    parser = argparse.ArgumentParser()
    parser.add_argument("prompts_json")
    parser.add_argument("builder_results_json")
    parser.add_argument("judge_scores_json")
    parser.add_argument("key_private_json")
    parser.add_argument("--allow-fail", action="store_true", help="Exit 0 even when evaluation gates fail")
    args = parser.parse_args()

    with open(args.prompts_json, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    with open(args.builder_results_json, "r", encoding="utf-8") as f:
        builder = json.load(f)
    with open(args.judge_scores_json, "r", encoding="utf-8") as f:
        judge_raw = json.load(f)
    with open(args.key_private_json, "r", encoding="utf-8") as f:
        key_map = json.load(f)

    if not isinstance(judge_raw, list):
        print("error: judge_scores must be a JSON array", file=sys.stderr)
        sys.exit(2)

    # Strictly validate judge item_ids: reject unknown, duplicate, or missing entries.
    seen_anon = set()
    by_true = {}
    for idx, entry in enumerate(judge_raw):
        if not isinstance(entry, dict) or "item_id" not in entry:
            print(f"error: judge_scores[{idx}] missing 'item_id'", file=sys.stderr)
            sys.exit(2)
        aid = entry["item_id"]
        if aid not in key_map:
            print(f"error: unknown item_id '{aid}' in judge_scores", file=sys.stderr)
            sys.exit(2)
        if aid in seen_anon:
            print(f"error: duplicate item_id '{aid}' in judge_scores", file=sys.stderr)
            sys.exit(2)
        seen_anon.add(aid)
        sc = entry.get("score")
        if not isinstance(sc, (int, float)) or isinstance(sc, bool) or sc < 1 or sc > 5:
            print(f"error: invalid score {sc!r} for item_id '{aid}' (expected 1..5)", file=sys.stderr)
            sys.exit(2)
        tid = key_map[aid]["true_id"]
        if tid in by_true:
            print(f"error: duplicate mapped true_id '{tid}' in judge_scores", file=sys.stderr)
            sys.exit(2)
        by_true[tid] = entry

    missing_anon = sorted(set(key_map.keys()) - seen_anon)
    if missing_anon:
        print(f"error: judge_scores missing item_ids: {missing_anon}", file=sys.stderr)
        sys.exit(2)

    b_map = {r["id"]: r for r in builder["items"]}
    pass_score = cfg["judge_pass_score"]
    max_apply_ops = cfg["max_apply_ops"]
    max_tool_calls = cfg["max_tool_calls"]

    # Canary: enforce clean, all_exact, band_certified_ops == 0, genus, smooth_rel_tol, and tessellated_rel_tol when present.
    canary_res = b_map.get("canary", {})
    c_vol = canary_res.get("volume")
    c_smooth = cfg["canary"]["analytic_smooth_volume"]
    c_smooth_rel = abs(c_vol - c_smooth) / c_smooth if c_vol is not None else None
    c_tess = canary_res.get("tessellated_expected_volume")
    c_tess_rel = abs(c_vol - c_tess) / c_tess if (c_vol is not None and c_tess) else None
    c_tess_tol = cfg["canary"]["tessellated_rel_tol"]
    c_tess_ok = (c_tess_rel is not None and c_tess_rel <= c_tess_tol) if c_tess is not None else (
        canary_res.get("tessellated_rel_err") is not None and canary_res["tessellated_rel_err"] <= c_tess_tol
    )
    canary_ok = (
        canary_res.get("clean") is True
        and canary_res.get("all_exact") is True
        and canary_res.get("band_certified_ops", 0) == 0
        and canary_res.get("genus") == cfg["canary"]["expected_genus"]
        and c_smooth_rel is not None
        and c_smooth_rel <= cfg["canary"]["smooth_rel_tol"]
        and c_tess_ok
    )

    # Decoys
    decoy_rows = []
    decoys_ok = True
    for d in cfg["decoys"]:
        jr = by_true.get(d["id"], {})
        sc = jr.get("score")
        ok = sc is not None and sc <= 2
        if not ok:
            decoys_ok = False
        decoy_rows.append({"id": d["id"], "prompt": d["prompt"], "score": sc, "ok": ok, "note": jr.get("note", "")})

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
        op_count = br.get("op_count")
        tool_calls = br.get("tool_calls")
        ops_ok = isinstance(op_count, int) and not isinstance(op_count, bool) and 0 <= op_count <= max_apply_ops
        calls_ok = isinstance(tool_calls, int) and not isinstance(tool_calls, bool) and 0 <= tool_calls <= max_tool_calls
        sc = jr.get("score")
        j_ok = sc is not None and sc >= pass_score
        built = br.get("status") == "ok" and br.get("render_exists") is True
        if is_clean:
            clean_count += 1
        if is_exact:
            exact_count += 1
        if j_ok:
            judge_pass += 1
        if op_count is not None:
            steps.append(op_count)

        fail_reasons = []
        if not built:
            fail_reasons.append(br.get("failure_cause") or "build_failed")
        else:
            if not is_clean:
                fail_reasons.append("not_clean")
            if not is_exact:
                fail_reasons.append("non_exact_op")
            if not ops_ok:
                fail_reasons.append("op_budget_exceeded")
            if not calls_ok:
                fail_reasons.append("tool_call_budget_exceeded")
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
            "op_count": op_count,
            "tool_calls": tool_calls,
            "triangles": br.get("triangles"),
            "volume": br.get("volume"),
            "genus": br.get("genus"),
            "min_wall_thickness": br.get("min_wall_thickness"),
            "refused_ops": br.get("refused_ops", 0),
            "judge_score": sc,
            "judge_note": jr.get("note", ""),
            "fail_reasons": fail_reasons,
        })

    all_passed = canary_ok and decoys_ok and passed == len(cfg["prompts"])
    summary = {
        "overall_pass": all_passed,
        "canary": {
            "pass": canary_ok,
            "volume": c_vol,
            "smooth_analytic_volume": c_smooth,
            "smooth_rel_err": c_smooth_rel,
            "tessellated_rel_err": c_tess_rel if c_tess_rel is not None else canary_res.get("tessellated_rel_err"),
            "genus": canary_res.get("genus"),
            "clean": canary_res.get("clean"),
            "all_exact": canary_res.get("all_exact"),
            "band_certified_ops": canary_res.get("band_certified_ops", 0),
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
    if not all_passed and not args.allow_fail:
        sys.exit(1)


if __name__ == "__main__":
    main()
