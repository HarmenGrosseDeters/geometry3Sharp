#!/usr/bin/env python3
"""Summary of the tet fidelity run (#2736): summarize_fidelity.py <dir with fidelity*.csv, cdt*.csv, quality*.csv, canary.csv> <ids file>.
The bar and the decision rule are the pre-registration on the issue. Prints Markdown; exit 1 if the run is invalid."""
import glob
import math
import os
import sys

# settings as alpha:offset (run_fidelity.sh SETTINGS); SKIP_CDT=1: a run without the exact reference
LADDER = os.environ.get("SETTINGS", "40:600 40:2400 40:10000 40:40000").split()
SKIP_CDT = os.environ.get("SKIP_CDT") == "1"


def num(s):
    try:
        return float(s)
    except ValueError:
        return math.nan


def rows(d, pattern, skip=0):
    for f in sorted(glob.glob(os.path.join(d, pattern))):
        for line in open(f):
            p = line.strip().split(",")
            if len(p) > 1:
                yield p[skip:]


def misses(r):
    """reasons why one setting's row misses the bar ([] = good). r: id,ra,ro,status,input_tris,tets,time_s,fidelity_s,drift,
    out_vtx,in_vtx,out_surf,in_surf,mindih_worst,mindih_p1,target_met"""
    if r[3] != "Success" or len(r) < 16:
        return ["status " + r[3]]
    bad = []
    drift, out, inn, dih, t = num(r[8]), num(r[11]), num(r[12]), num(r[13]), num(r[6])
    if not math.isnan(drift) and abs(drift) > 0.01:
        bad.append("drift")
    if math.isnan(out) or math.isnan(inn):
        bad.append("distance not measured")
    elif max(out, inn) > 0.005:
        bad.append("distance")
    if not dih >= 5:
        bad.append("dihedral")
    if not t <= 60:
        bad.append("time")
    return bad


def main(d, idfile):
    ids = [x for x in open(idfile).read().split()]
    fid = {(r[0], r[1] + ":" + r[2]): r for r in rows(d, "fidelity*.csv")}
    cdt = {r[0]: r for r in rows(d, "cdt*.csv")}
    qual = {r[1]: r for r in rows(d, "quality*.csv") if r[0] == "quality"}
    canary = {(r[0], r[1] + ":" + r[2]): r for r in rows(d, "canary.csv") if len(r) > 8}
    invalid = []
    for key, lo, hi in ((("canary_cube", "40:600"), 0.0161, 0.0181), (("canary_slab", "40:600"), 0.398, 0.418),
                        (("canary_slot", "40:10000"), 0.015, 0.03), (("canary_slot", "200:10000"), 0.0, 0.006)):
        if key[0] == "canary_slot" and not SKIP_CDT:
            continue
        v = num(canary[key][8]) if key in canary else math.nan
        if not lo <= v <= hi:
            invalid.append("canary %s drift %s outside %s..%s" % (key[0], v, lo, hi))
    missing = [i for i in ids if (not SKIP_CDT and i not in cdt) or any((i, ro) not in fid for ro in LADDER)]
    if missing:
        invalid.append("ids without all rows: " + " ".join(missing))
    out = ["## Tet fidelity on Thingi10K (#2736)", ""]
    if invalid:
        out.append("**INVALID RUN**: " + "; ".join(invalid))
    n = len(ids)
    # open input = a run that succeeded and has no drift; a timeout or refusal stays in the denominator as a miss
    open_ids = {r[0] for r in fid.values() if len(r) > 8 and r[3] == "Success" and math.isnan(num(r[8]))}
    closed = [i for i in ids if i not in open_ids]
    out.append("ids %d, not known to be open %d" % (n, len(closed)))
    out += ["", "| alpha:offset | Success | meets the bar (closed) | median drift (closed) | median time s |", "|---|---|---|---|---|"]

    def median(v):
        v = sorted(x for x in v if not math.isnan(x))
        return "%.3g" % v[len(v) // 2] if v else "-"
    for ro in LADDER:
        rs = [fid[(i, ro)] for i in ids if (i, ro) in fid]
        good = sum(1 for i in closed if (i, ro) in fid and not misses(fid[(i, ro)]))
        out.append("| %s | %d/%d | %d/%d | %s | %s |" % (ro, sum(r[3] == "Success" for r in rs), n, good, len(closed),
                   median(abs(num(fid[(i, ro)][8])) for i in closed if (i, ro) in fid and len(fid[(i, ro)]) > 8),
                   median(num(r[6]) for r in rs if len(r) > 6)))
    ladder = [i for i in closed if any((i, ro) in fid and not misses(fid[(i, ro)]) for ro in LADDER)]
    out += ["", "**Ladder meets the bar: %d of %d closed models (%.1f %%)**" % (len(ladder), len(closed), 100.0 * len(ladder) / max(1, len(closed)))]
    ok = [i for i in ids if i in cdt and cdt[i][1] == "OK"]
    q = [qual[i] for i in ok if i in qual and len(qual[i]) > 5 and qual[i][3]]
    out.append("exact CDT reference: %d of %d OK; smallest dihedral below 5 degrees on %d of %d with a quality row (median of the smallest: %s)"
               % (len(ok), n, sum(num(r[3]) < 5 for r in q), len(q), median(num(r[3]) for r in q)))
    out += ["", "| id | closed | ladder | best setting or misses at the last setting | drift first / last | time s first / last | time / expected at first | CDT | CDT min dihedral |", "|---|---|---|---|---|---|---|---|---|"]
    for i in ids:
        a, b = fid.get((i, LADDER[0]), [""] * 16), fid.get((i, LADDER[-1]), [""] * 16)
        good = [ro for ro in LADDER if (i, ro) in fid and not misses(fid[(i, ro)])]
        note = good[0] if good else (" + ".join(misses(b)) if len(b) > 3 else "-")

        def g(r, k):
            return r[k] if len(r) > k and r[k] else "-"
        tets, t = num(g(a, 5)), num(g(a, 6))
        factor = "%.3g" % (t / (0.2 + 1e-5 * tets)) if not math.isnan(t + tets) else "-"
        out.append("| %s | %s | %s | %s | %s / %s | %s / %s | %s | %s | %s |" % (i, "yes" if i in closed else "no", "met" if good else "missed", note,
                   g(a, 8), g(b, 8), g(a, 6), g(b, 6), factor, cdt.get(i, ["", "-"])[1], qual[i][3] if i in qual and len(qual[i]) > 3 and qual[i][3] else "-"))
    out += ["", "Weakest points: small CAD-like meshes only (at most 400 welded vertices); the thresholds are chosen, not requested by a user; CDT angles are measured in doubles without quality refinement."]
    print("\n".join(out))
    return 1 if invalid else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
