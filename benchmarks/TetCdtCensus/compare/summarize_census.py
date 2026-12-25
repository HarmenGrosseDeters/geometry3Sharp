#!/usr/bin/env python3
"""Summary of the P4(c) step 0 census (docs/internal/design/TET_CDT_DESIGN.md section 9, pre-registration #2736).
Usage: summarize_census.py <census.csv> [canary_id] [expected ids file] [selftest output]
Prints markdown and exits 1 (run invalid) if the canary row is missing or not PLC-valid, expected ids are absent,
or the selftest output lacks the line SELFTEST OK. Quantiles are floor-indexed (no interpolation)."""
import csv, sys, statistics

def num(x):
    try: return float(x)
    except (TypeError, ValueError): return None

def g(r, k):
    return r.get(k) or ""

def lt(x, bound):
    """x < bound, False for a missing value (counted separately as 'no value')."""
    return x is not None and x < bound

def quant(xs, qs=(0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 1)):
    xs = sorted(x for x in xs if x is not None)
    if not xs: return "no data"
    return ", ".join("p%d %.4g" % (round(q * 100), xs[min(len(xs) - 1, int(q * (len(xs) - 1)))]) for q in qs)

def main():
    path = sys.argv[1]
    canary = sys.argv[2] if len(sys.argv) > 2 else "112544"
    rows = list(csv.DictReader(open(path, newline="")))
    expected = None
    if len(sys.argv) > 3:
        expected = [l.strip() for l in open(sys.argv[3]) if l.strip()]
    invalid = []
    if len(sys.argv) > 4:
        if not any(l.strip() == "SELFTEST OK" for l in open(sys.argv[4])): invalid.append("selftest output lacks SELFTEST OK")
    out = []
    p = out.append
    status = {}
    for r in rows: status[r["status"]] = status.get(r["status"], 0) + 1
    p("## Census, %d rows" % len(rows)); p("")
    p("Status: " + ", ".join("%s %d" % kv for kv in sorted(status.items()))); p("")
    ok = [r for r in rows if r["status"] == "OK"]
    if status.get("NOT_REACHED"): invalid.append("%d ids NOT_REACHED (shard time budget used up)" % status["NOT_REACHED"])
    n_exp = len(expected) if expected else len(rows)
    if expected is not None:
        have = {r["id"] for r in rows}
        miss = [i for i in expected if i not in have]
        p("Expected ids %d, rows %d, status OK %d (%.1f %%), no row at all %d%s" % (len(expected), len(rows), len(ok), 100.0 * len(ok) / max(1, len(expected)), len(miss), (": " + " ".join(miss[:30]) + (" ..." if len(miss) > 30 else "")) if miss else ""))
        p("Non-OK share of the expected ids: %.1f %% (SKIP_BIG, TIMEOUT, ERROR, LOAD_FAIL, MISSING_MESH and absent rows are not in the shares below; D below is also given of the expected ids)." % (100.0 * (len(expected) - len(ok)) / max(1, len(expected)))); p("")
        if miss: invalid.append("%d expected ids have no row" % len(miss))
    # canary
    c = [r for r in ok if r["id"] == canary]
    if not c or c[0]["plc_valid"] != "1":
        invalid.append("canary %s missing or not PLC-valid" % canary)
        p("**INVALID RUN: canary %s (the paper's Fig. 13 model, PLC-valid there) is %s.**" % (canary, "missing or not OK" if not c else "not PLC-valid here"))
        p("")
    else:
        p("Canary %s: OK, PLC-valid (tris %s, missing edges %s, missing facets %s)." % (canary, c[0]["tris"], c[0]["missing_edges"], c[0]["missing_facets"])); p("")
    def share(sub, cond): return "%d (%.1f %%)" % (sum(1 for r in sub if cond(r)), 100.0 * sum(1 for r in sub if cond(r)) / max(1, len(sub)))
    p("### Input sets"); p("")
    p("- measured (status OK): %d" % len(ok))
    p("- closed: " + share(ok, lambda r: g(r,"closed") == "1"))
    p("- PLC-valid (exact: no self-intersection, no exactly degenerate triangle, no duplicate vertex or triangle; the paper's criterion): " + share(ok, lambda r: g(r,"plc_valid") == "1"))
    p("- clean by the library's own checks (`defects` None): " + share(ok, lambda r: g(r,"defects").strip('"') == "None"))
    p("- PLC-valid but not clean (the paper's set is wider than NotCleanReason == \"\"): " + share(ok, lambda r: g(r,"plc_valid") == "1" and g(r,"defects").strip('"') != "None"))
    p("")
    def block(title, sub):
        p("### " + title + " (%d meshes)" % len(sub)); p("")
        if not sub: p("none"); p(""); return
        cm = [r for r in sub if g(r,"closed") == "1" and g(r,"inconsistent_edges") == "0" and g(r,"nonmanifold_edges") == "0"]
        p("- closed, consistently oriented, manifold (the dihedral columns mean something): %d" % len(cm))
        p("- smallest input dihedral (deg), closed oriented: " + quant([num(g(r,"min_dihedral")) for r in cm]))
        p("- meshes with no dihedral value (no edge measured): " + share(cm, lambda r: num(g(r,"min_dihedral")) is None))
        p("- meshes with an input dihedral below 5 degrees: " + share(cm, lambda r: lt(num(g(r,"min_dihedral")), 5)))
        p("- meshes with an input dihedral below 10 degrees: " + share(cm, lambda r: lt(num(g(r,"min_dihedral")), 10)))
        p("- meshes with folded edges (|turn| >= 175 deg, a zero-thickness fold): " + share(cm, lambda r: int(g(r,"edges_fold") or 0) > 0))
        p("- meshes with a reflex or very open dihedral above 355 deg: " + share(cm, lambda r: (num(g(r,"max_dihedral")) or 0) > 355))
        p("- meshes where the DT dropped vertices or triangles (excluded from the 'no missing' share): " + share(sub, lambda r: int(g(r,"dt_not_inserted") or 0) > 0 or int(g(r,"dt_tris_skipped") or 0) > 0))
        p("- meshes with unreferenced vertices (ignored): " + share(sub, lambda r: int(g(r,"unreferenced_verts") or 0) > 0))
        p("- smallest triangle angle (deg): " + quant([num(g(r,"min_tri_angle")) for r in sub]))
        p("- meshes with a cap face (angle >= 170 deg): " + share(sub, lambda r: int(g(r,"cap_faces") or 0) > 0))
        p("- meshes with a needle face (smallest angle < 5 deg): " + share(sub, lambda r: int(g(r,"needle_faces") or 0) > 0))
        p("- thin-feature ratio max (closed oriented): " + quant([num(g(r,"thin_ratio_max")) for r in cm]))
        p("- meshes with triangles of thin ratio above 10: " + share(cm, lambda r: int(g(r,"thin_ratio_gt10") or 0) > 0))
        D = [r for r in cm if num(g(r,"min_dihedral")) is not None and num(g(r,"min_dihedral")) >= 5 and int(g(r,"cap_faces") or 0) == 0]
        p("- **decision set D** (closed oriented manifold, input dihedral >= 5 deg, no cap face): %d of %d measured (%.1f %%)%s" % (len(D), len(sub), 100.0 * len(D) / max(1, len(sub)), ("; %.1f %% of the %d expected ids" % (100.0 * len(D) / max(1, n_exp), n_exp)) if sub is ok else ""))
        me = [num(g(r,"missing_edges")) / num(g(r,"input_edges")) for r in sub if num(g(r,"input_edges"))]
        mf = [num(g(r,"missing_facets")) / num(g(r,"input_tris_for_dt")) for r in sub if num(g(r,"input_tris_for_dt"))]
        p("- share of input edges missing from the DT of the vertices: " + quant(me))
        p("- share of input triangles missing from the DT: " + quant(mf))
        p("- meshes with no edge and no facet missing: " + share(sub, lambda r: g(r,"missing_edges") == "0" and g(r,"missing_facets") == "0" and int(g(r,"dt_not_inserted") or 0) == 0 and int(g(r,"dt_tris_skipped") or 0) == 0))
        p("- triangles: " + quant([num(g(r,"tris")) for r in sub]) + "; total ms median %.0f" % statistics.median([num(g(r,"ms_total")) or 0 for r in sub] or [0])); p("")
    block("All measured", ok)
    block("PLC-valid", [r for r in ok if g(r,"plc_valid") == "1"])
    block("Not PLC-valid", [r for r in ok if g(r,"plc_valid") != "1"])
    p("Notes: the DT is of the distinct input vertices plus 8 far box corners (stand-ins for infinity); with cospherical vertices the missing counts depend on the tie-break. The thin ratio is one ray per triangle and is meaningless on open or inconsistently oriented meshes. Dihedrals use the orientation of the file.")
    if invalid:
        out.insert(0, "**INVALID RUN: " + "; ".join(invalid) + ".**\n")
    print("\n".join(out))
    if invalid: sys.exit(1)

main()
