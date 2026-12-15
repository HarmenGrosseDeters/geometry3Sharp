#!/usr/bin/env python3
"""Summary of the cone-pin probe (#2535, pre-registered in issue comment 7721341300; QuadConePin.cs, BENCH_QUAD_CONEPIN=1).

Usage: quad_conepin_summary.py rows.jsonl --targets targets.txt --controls controls.txt
  rows.jsonl: benchmark rows (one JSON object per line, key "file"); targets / controls: one file name per line.
Prints, per set, the count of maps that exist (cp_lscm_ok: flipped area share < 0.1 % and flipped triangles < 1 %), median and
quartiles of the counters, and the pre-registered decision: supports the spike if >= 10 of 32 targets have a map; argues against
the global-rounding route if < 5 of 32 do AND >= 25 of 32 controls do; anything else is "not understood" (not a kill).
"""
import argparse
import json
import statistics

KEYS = ["cp_cones_pos", "cp_cones_neg", "cp_cones_other", "cp_lscm_flipped", "cp_lscm_flip_area_share",
        "cp_miq_flipped", "cp_miq_flip_area_share", "cp_fold_rings", "cp_fold_sing", "cp_chi_minus_idx", "cp_ms"]


def quartiles(xs):
    xs = sorted(xs)
    if not xs:
        return "n/a"
    if len(xs) == 1:
        return "%g" % xs[0]
    q = statistics.quantiles(xs, n=4, method="inclusive")
    return "%g / %g / %g" % (q[0], q[1], q[2])


def summarize(name, rows, mode):
    ok = sum(1 for r in rows if r.get("cp_%s_ok" % mode) is True)
    print("%s: %d rows, map exists (%s) in %d" % (name, len(rows), mode, ok))
    for k in KEYS:
        xs = [float(r[k]) for r in rows if k in r and isinstance(r[k], (int, float))]
        print("  %-26s Q1 / median / Q3: %s" % (k, quartiles(xs)))
    bad = [r.get("file") for r in rows if r.get("cp_status") != "ok"]
    if bad:
        print("  probe not ok on: %s" % ", ".join(map(str, bad)))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rows")
    ap.add_argument("--targets", required=True)
    ap.add_argument("--controls", required=True)
    a = ap.parse_args()
    rows = {}
    with open(a.rows) as f:
        for line in f:
            line = line.strip()
            if line.startswith("{"):
                r = json.loads(line)
                rows[r.get("file")] = r
    sets = {}
    for label, path in (("targets", a.targets), ("controls", a.controls)):
        with open(path) as f:
            names = [n.strip() for n in f if n.strip()]
        missing = [n for n in names if n not in rows]
        if missing:
            print("%s missing rows: %s" % (label, ", ".join(missing)))
        sets[label] = [rows[n] for n in names if n in rows]
    t = summarize("targets", sets["targets"], "lscm")
    c = summarize("controls", sets["controls"], "lscm")
    summarize("targets (miq, descriptive)", sets["targets"], "miq")
    if t >= 10:
        verdict = "supports the spike"
    elif t < 5 and c >= 25:
        verdict = "argues against the global-rounding route (a kill still needs master match, profile, procedural case, cause)"
    else:
        verdict = "not understood (not a kill)"
    print("decision (pre-registered, lscm): targets %d of %d, controls %d of %d -> %s" % (t, len(sets["targets"]), c, len(sets["controls"]), verdict))


if __name__ == "__main__":
    main()
