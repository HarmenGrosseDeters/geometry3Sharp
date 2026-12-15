#!/usr/bin/env python3
"""Summary of the step 1 run. Usage: summarize_step1.py <rows.csv> <ids.txt> <canary rows.csv>
In scope = a row with a vertex count at most max_verts (statuses OK, FAIL_FACETS, VERIFY_FAIL, CAPPED, NOT_PLC); SKIP_BIG, TIMEOUT, ERROR, MISSING_MESH, NOT_REACHED are counted as such.
Completion gate (pre-registered on #2736): at least 90 % of the PLC-valid in-scope meshes finish (OK, FAIL_FACETS, VERIFY_FAIL) within the cap; capped and timed-out stay in the denominator."""
import csv, sys, collections

def main():
    rows_f, ids_f, can_f = sys.argv[1:4]
    ids = [l.strip() for l in open(ids_f) if l.strip()]
    rows = {}
    for r in csv.reader(open(rows_f)):
        if r and r[0] != "id":
            rows[r[0]] = r
    missing = [i for i in ids if i not in rows]
    c = collections.Counter(r[1] for r in rows.values())
    print("## Step 1 on Thingi10K (cavity route)\n")
    invalid = []
    can = {r[0]: r for r in csv.reader(open(can_f)) if r and r[0] != "id"}
    expect = {"canary_cube": "OK", "canary_sphere": "OK", "canary_cross": "NOT_PLC"}
    for k, e in expect.items():
        got = can.get(k, [None, "MISSING"])[1]
        print("canary %s: expected %s, got %s" % (k, e, got))
        if got != e or (e == "OK" and can[k][9] != "ok"):
            invalid.append(k)
    if missing:
        invalid.append("%d ids without a row" % len(missing))
    if invalid:
        print("\n**INVALID RUN:** " + "; ".join(invalid))
    print("\nids %d, rows %d" % (len(ids), len(rows)))
    print("status counts: " + ", ".join("%s %d" % kv for kv in sorted(c.items())))
    inscope = [r for r in rows.values() if r[1] in ("OK", "FAIL_FACETS", "VERIFY_FAIL", "CAPPED", "NOT_PLC") or r[1] == "TIMEOUT"]
    plc = [r for r in rows.values() if r[1] in ("OK", "FAIL_FACETS", "VERIFY_FAIL", "CAPPED", "TIMEOUT")]
    fin = [r for r in plc if r[1] in ("OK", "FAIL_FACETS", "VERIFY_FAIL")]
    print("PLC-valid in scope or timed out (TIMEOUT counts here, it was not classified): %d, finished: %d (%.1f %%)" % (len(plc), len(fin), 100.0 * len(fin) / max(1, len(plc))))
    print("completion gate (>= 90 %%): %s" % ("MET" if plc and len(fin) >= 0.9 * len(plc) else "NOT MET (report and stop for the owner)"))
    ok = [r for r in fin if r[1] == "OK"]
    print("finished and valid (OK): %d of %d; invalid result (VERIFY_FAIL, a defect to diagnose first): %d; FAIL_FACETS (the route reports a facet it cannot fill): %d" % (len(ok), len(fin), c["VERIFY_FAIL"], c["FAIL_FACETS"]))
    if fin:
        st = sorted(int(r[5]) for r in fin)
        print("segment-recovery Steiner points of finished meshes: median %d, max %d, zero for %d" % (st[len(st) // 2], st[-1], sum(1 for x in st if x == 0)))
        ms = sorted(int(r[13]) for r in fin)
        print("total ms of finished meshes: median %d, max %d" % (ms[len(ms) // 2], ms[-1]))
    for r in rows.values():
        if r[1] in ("FAIL_FACETS", "VERIFY_FAIL", "CAPPED", "ERROR_rc1") or r[1].startswith("ERROR"):
            print("- %s %s %s" % (r[0], r[1], r[10] if len(r) > 10 else ""))
    print("\nWeakest points: only meshes with at most max_verts vertices are in scope (the brute-force Delaunay of the reference cannot run on more), so the result says nothing about large meshes; no improver arm, no dihedral rule; construction and verification share Pt and Dt3.")

main()
