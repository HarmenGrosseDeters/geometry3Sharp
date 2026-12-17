#!/usr/bin/env python3
"""Summary of the step 1 run. Usage: summarize_step1.py <rows.csv> <ids.txt> <canary rows.csv> [shards only_shard [timeout_s]]

Gate arithmetic (pre-registered on #2736, corrected after review of PR 2877):
- Denominator = every id that is not known to be out of scope: all rows except SKIP_BIG (more than max_verts vertices) and NOT_PLC (not a valid PLC).
  So OK, FAIL_FACETS, VERIFY_FAIL (finished), CAPPED, TIMEOUT, and also ERROR_rc*, MISSING_MESH, NOT_REACHED, READ_ERROR (crashes, failed downloads, budget overrun) count against the gate.
- Gate MET: finished >= 90 % of the denominator and the denominator >= MIN_DENOMINATOR (a tiny denominator is NOT EVALUABLE, never MET).
- INVALID RUN: a canary row is wrong, an id has no row, or infrastructure failures (ERROR_rc*, MISSING_MESH, NOT_REACHED, READ_ERROR) exceed 5 % of the ids.
"""
import csv, sys, collections

FINISHED = ("OK", "FAIL_FACETS", "VERIFY_FAIL")
OUT_OF_SCOPE = ("SKIP_BIG", "NOT_PLC")
MIN_DENOMINATOR = 10
INFRA_LIMIT = 0.05

def is_infra(status):
    return status in ("MISSING_MESH", "NOT_REACHED", "READ_ERROR") or status.startswith("ERROR")

def evaluate(rows, ids, canary):
    """rows, canary: dict id -> list of CSV fields; ids: expected ids. Returns a dict with the gate figures and the invalid reasons."""
    invalid = []
    expect = {"canary_cube": "OK", "canary_sphere": "OK", "canary_cross": "NOT_PLC"}
    for k, e in expect.items():
        got = canary.get(k, [None, "MISSING"])[1]
        if got != e or (e == "OK" and (len(canary[k]) < 10 or canary[k][9] != "ok")):
            invalid.append("canary %s expected %s, got %s" % (k, e, got))
    missing = [i for i in ids if i not in rows]
    if missing:
        invalid.append("%d ids without a row" % len(missing))
    mine = [r for i, r in rows.items() if i in set(ids)]
    infra = [r for r in mine if is_infra(r[1])]
    if ids and len(infra) + len(missing) > INFRA_LIMIT * len(ids):
        invalid.append("infrastructure failures (ERROR, MISSING_MESH, NOT_REACHED, READ_ERROR, no row) %d of %d ids exceed %d %%" % (len(infra) + len(missing), len(ids), int(INFRA_LIMIT * 100)))
    denom = [r for r in mine if r[1] not in OUT_OF_SCOPE]
    fin = [r for r in denom if r[1] in FINISHED]
    if len(denom) < MIN_DENOMINATOR:
        gate = "NOT EVALUABLE (denominator %d < %d)" % (len(denom), MIN_DENOMINATOR)
    elif len(fin) >= 0.9 * len(denom):
        gate = "MET"
    else:
        gate = "NOT MET (report and stop for the owner)"
    return {"invalid": invalid, "missing": missing, "denominator": len(denom), "finished": len(fin), "infra": len(infra), "gate": gate, "denom_rows": denom, "finished_rows": fin}

def read_rows(path):
    return {r[0]: r for r in csv.reader(open(path)) if r and r[0] != "id"}

def main():
    rows_f, ids_f, can_f = sys.argv[1:4]
    ids = [l.strip() for l in open(ids_f) if l.strip()]
    if len(sys.argv) > 5 and sys.argv[5] != "":   # pilot: only the ids of one shard are expected
        n, only = int(sys.argv[4]), int(sys.argv[5])
        ids = [i for k, i in enumerate(ids) if k % n == only]
        print("PILOT: shard %d of %d only, %d ids expected\n" % (only, n, len(ids)))
    rows, can = read_rows(rows_f), read_rows(can_f)
    ev = evaluate(rows, ids, can)
    c = collections.Counter(r[1] for r in rows.values())
    print("## Step 1 on Thingi10K (cavity route)\n")
    for k in ("canary_cube", "canary_sphere", "canary_cross"):
        print("canary %s: %s" % (k, can.get(k, [None, "MISSING"])[1]))
    if ev["invalid"]:
        print("\n**INVALID RUN:** " + "; ".join(ev["invalid"]))
    print("\nids %d, rows %d" % (len(ids), len(rows)))
    print("status counts: " + ", ".join("%s %d" % kv for kv in sorted(c.items())))
    print("out of scope: SKIP_BIG %d, NOT_PLC %d; infrastructure failures: %d" % (c["SKIP_BIG"], c["NOT_PLC"], ev["infra"]))
    print("gate denominator (every id not out of scope, crashes and not-reached included): %d, finished: %d (%.1f %%)" % (ev["denominator"], ev["finished"], 100.0 * ev["finished"] / max(1, ev["denominator"])))
    print("completion gate (>= 90 %%): %s" % ev["gate"])
    fin = ev["finished_rows"]
    print("finished and valid (OK): %d of %d; invalid result (VERIFY_FAIL, a defect to diagnose first): %d; FAIL_FACETS (the route reports a facet it cannot fill): %d" % (c["OK"], len(fin), c["VERIFY_FAIL"], c["FAIL_FACETS"]))
    if fin:
        st = sorted(int(r[5]) for r in fin)
        print("segment-recovery Steiner points of finished meshes: median %d, max %d, zero for %d (grid-aligned CAD meshes have cospherical diagonals that segment recovery splits, so the cube itself needs 6)" % (st[len(st) // 2], st[-1], sum(1 for x in st if x == 0)))
        ms = sorted(int(r[13]) for r in fin)
        print("total ms of finished meshes: median %d, max %d" % (ms[len(ms) // 2], ms[-1]))
    dropped = sum(int(r[15]) for r in rows.values() if len(r) > 15 and r[15].isdigit())
    trail = sum(1 for r in rows.values() if len(r) > 16 and r[16] == "trailing_bytes")
    print("triangles dropped after welding (repeated vertex): %d; STL files with trailing bytes: %d" % (dropped, trail))
    timeout_s = float(sys.argv[6]) if len(sys.argv) > 6 else 600.0
    tot = sum(int(r[13]) for r in rows.values() if len(r) > 13 and r[13].isdigit()) / 3.6e6 + sum(timeout_s / 3600 for r in rows.values() if r[1] == "TIMEOUT")
    proj = "; projected for all %s shards: %.1f (budget 40)" % (sys.argv[4], tot * int(sys.argv[4])) if len(sys.argv) > 5 and sys.argv[5] != "" else ""
    print("core-hours used by these rows (timeouts counted at the cap, download time not included; an exit code 137 is counted as TIMEOUT but can also be an out-of-memory kill): %.2f%s" % (tot, proj))
    for r in rows.values():
        if r[1].startswith("TIMEOUT") and len(r) > 22 and r[17].isdigit():   # a timeout that reported its stage (columns: passes, dt_ms, gabriel_ms, split_ms, point_bits, splits)
            print("- %s %s verts %s tris %s: after %s splits, %s passes, ms in Delaunay %s / Gabriel %s / split %s, largest point %s bits%s" % (r[0], r[1], r[2], r[3], r[22], r[17], r[18], r[19], r[20], r[21], (" (" + r[10] + ")") if r[1] == "TIMEOUT_STUCK" else ""))
    for r in rows.values():
        if r[1] in ("FAIL_FACETS", "VERIFY_FAIL", "CAPPED") or is_infra(r[1]):
            print("- %s %s %s" % (r[0], r[1], r[10] if len(r) > 10 else ""))
    print("\nWeakest points: only meshes with at most max_verts vertices are in scope (the brute-force Delaunay of the reference cannot run on more), so the result says nothing about large meshes; no improver arm, no dihedral rule; construction and verification share Pt and Dt3; the dataset revision is not pinned.")
    return 1 if ev["invalid"] else 0

if __name__ == "__main__":
    sys.exit(main())
