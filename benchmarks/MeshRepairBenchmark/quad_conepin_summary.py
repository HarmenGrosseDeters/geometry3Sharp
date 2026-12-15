#!/usr/bin/env python3
"""Summary of the cone-pin probe (#2535, pre-registered in issue comment 7721341300; QuadConePin.cs, BENCH_QUAD_CONEPIN=1).

Usage: quad_conepin_summary.py rows.jsonl --targets targets.txt --controls controls.txt
  rows.jsonl: benchmark rows (one JSON object per line, key "file"); targets / controls: one file name per line.
Prints, per set, the count of maps that exist (cp_lscm_ok: flipped area share < 0.1 % and flipped triangles < 1 %), median and
quartiles of the counters, and the pre-registered decision: supports the spike if >= 10 of 32 targets have a map; argues against
the global-rounding route if < 5 of 32 do AND >= 25 of 32 controls do; anything else is "not understood" (not a kill).

Annihilation arms (pre-registered in issue comment 7722173463): A1-R1 and A1-R2 (row keys cp_a1r1_*, cp_a1r2_*) against A0 (cp_lscm_ok).
An arm helps if the targets with a map rise by >= 5 over A0 while the controls keep >= 90 % of their A0 maps; it does nothing if the
rise is <= 1; anything else is "not understood". The arm result is void unless the must-fold controls flag in every arm
(--quad-conepin-selftest, lines "NEG ... arm A1R1/A1R2"); this script cannot see that.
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


ARM_KEYS = ["pairs", "cones_before", "cones_after", "cones_drift", "lscm_flip_area_share", "lscm_flip_tri_share", "fold_rings",
            "crease_dist_med", "psi_max_deg"]


def arm_ok(r, arm):
    # a map in the arm: the probe and the arm ran, and the pre-registered flip rule holds (cp_<arm>_lscm_ok)
    return r.get("cp_status") == "ok" and r.get("cp_%s_status" % arm) == "ok" and r.get("cp_%s_lscm_ok" % arm) is True


def summarize_arm(arm, targets, controls, t0):
    t = sum(1 for r in targets if arm_ok(r, arm))
    c0 = [r for r in controls if r.get("cp_lscm_ok") is True]
    kept = sum(1 for r in c0 if arm_ok(r, arm))
    print("arm %s: targets with a map %d (A0 %d, rise %+d); controls keep %d of their %d A0 maps" % (arm, t, t0, t - t0, kept, len(c0)))
    for label, rows in (("targets", targets), ("controls", controls)):
        for k in ARM_KEYS:
            key = "cp_%s_%s" % (arm, k)
            xs = [float(r[key]) for r in rows if key in r and isinstance(r[key], (int, float)) and not isinstance(r[key], bool) and float(r[key]) >= 0]
            print("  %-8s %-24s Q1 / median / Q3: %s" % (label, k, quartiles(xs)))
        bad = [r.get("file") for r in rows if r.get("cp_status") == "ok" and r.get("cp_%s_status" % arm) != "ok"]
        if bad:
            print("  %s: arm not ok on: %s" % (label, ", ".join(map(str, bad))))
    rise = t - t0
    keeps = kept >= 0.9 * len(c0)
    if rise >= 5 and keeps:
        verdict = "helps"
    elif rise <= 1:
        verdict = "does nothing"
    else:
        verdict = "not understood"
    print("decision (pre-registered, arm %s): rise %+d of %d, controls keep %d of %d (%s 90 %%) -> %s (void unless the must-fold controls flag in every arm)"
          % (arm, rise, len(targets), kept, len(c0), ">=" if keeps else "<", verdict))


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
    for arm in ("a1r1", "a1r2"):
        summarize_arm(arm, sets["targets"], sets["controls"], t)


if __name__ == "__main__":
    main()
