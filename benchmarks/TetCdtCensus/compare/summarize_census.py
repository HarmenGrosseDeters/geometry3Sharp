#!/usr/bin/env python3
"""Summary of the P4(c) step 0 census (docs/design/TET_CDT_DESIGN.md section 9, pre-registration #2736).
Usage: summarize_census.py <census.csv> [canary_id]
Prints markdown. The run is invalid (and says so) if the canary row is missing or wrong."""
import csv, sys, statistics

def num(x):
    try: return float(x)
    except (TypeError, ValueError): return None

def quant(xs, qs=(0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 1)):
    xs = sorted(x for x in xs if x is not None)
    if not xs: return "no data"
    return ", ".join("p%d %.4g" % (round(q * 100), xs[min(len(xs) - 1, int(q * (len(xs) - 1)))]) for q in qs)

def main():
    path = sys.argv[1]
    canary = sys.argv[2] if len(sys.argv) > 2 else "112544"
    rows = list(csv.DictReader(open(path, newline="")))
    out = []
    p = out.append
    status = {}
    for r in rows: status[r["status"]] = status.get(r["status"], 0) + 1
    p("## Census, %d rows" % len(rows)); p("")
    p("Status: " + ", ".join("%s %d" % kv for kv in sorted(status.items()))); p("")
    ok = [r for r in rows if r["status"] == "OK"]
    # canary
    c = [r for r in ok if r["id"] == canary]
    if not c or c[0]["plc_valid"] != "1":
        p("**INVALID RUN: canary %s (the paper's Fig. 13 model, PLC-valid there) is %s.**" % (canary, "missing or not OK" if not c else "not PLC-valid here"))
        p("")
    else:
        p("Canary %s: OK, PLC-valid (tris %s, missing edges %s, missing facets %s)." % (canary, c[0]["tris"], c[0]["missing_edges"], c[0]["missing_facets"])); p("")
    def share(sub, cond): return "%d (%.1f %%)" % (sum(1 for r in sub if cond(r)), 100.0 * sum(1 for r in sub if cond(r)) / max(1, len(sub)))
    p("### Input sets"); p("")
    p("- measured (status OK): %d" % len(ok))
    p("- closed: " + share(ok, lambda r: r["closed"] == "1"))
    p("- PLC-valid (exact: no self-intersection, no exactly degenerate triangle, no duplicate vertex or triangle; the paper's criterion): " + share(ok, lambda r: r["plc_valid"] == "1"))
    p("- clean by the library's own checks (`defects` None): " + share(ok, lambda r: r["defects"].strip('"') == "None"))
    p("- PLC-valid but not clean (the paper's set is wider than NotCleanReason == \"\"): " + share(ok, lambda r: r["plc_valid"] == "1" and r["defects"].strip('"') != "None"))
    p("")
    def block(title, sub):
        p("### " + title + " (%d meshes)" % len(sub)); p("")
        if not sub: p("none"); p(""); return
        cm = [r for r in sub if r["closed"] == "1" and r["inconsistent_edges"] == "0" and r["nonmanifold_edges"] == "0"]
        p("- closed, consistently oriented, manifold (the dihedral columns mean something): %d" % len(cm))
        p("- smallest input dihedral (deg), closed oriented: " + quant([num(r["min_dihedral"]) for r in cm]))
        p("- meshes with an input dihedral below 5 degrees: " + share(cm, lambda r: (num(r["min_dihedral"]) or 99) < 5))
        p("- meshes with an input dihedral below 10 degrees: " + share(cm, lambda r: (num(r["min_dihedral"]) or 99) < 10))
        p("- smallest triangle angle (deg): " + quant([num(r["min_tri_angle"]) for r in sub]))
        p("- meshes with a cap face (angle >= 170 deg): " + share(sub, lambda r: int(r["cap_faces"] or 0) > 0))
        p("- meshes with a needle face (smallest angle < 5 deg): " + share(sub, lambda r: int(r["needle_faces"] or 0) > 0))
        p("- thin-feature ratio max (closed oriented): " + quant([num(r["thin_ratio_max"]) for r in cm]))
        p("- meshes with triangles of thin ratio above 10: " + share(cm, lambda r: int(r["thin_ratio_gt10"] or 0) > 0))
        D = [r for r in cm if (num(r["min_dihedral"]) or 0) >= 5 and int(r["cap_faces"] or 0) == 0]
        p("- **decision set D** (closed oriented manifold, input dihedral >= 5 deg, no cap face): %d of %d (%.1f %%)" % (len(D), len(sub), 100.0 * len(D) / max(1, len(sub))))
        me = [num(r["missing_edges"]) / num(r["input_edges"]) for r in sub if num(r["input_edges"])]
        mf = [num(r["missing_facets"]) / num(r["input_tris_for_dt"]) for r in sub if num(r["input_tris_for_dt"])]
        p("- share of input edges missing from the DT of the vertices: " + quant(me))
        p("- share of input triangles missing from the DT: " + quant(mf))
        p("- meshes with no edge and no facet missing: " + share(sub, lambda r: r["missing_edges"] == "0" and r["missing_facets"] == "0"))
        p("- triangles: " + quant([num(r["tris"]) for r in sub]) + "; total ms median %.0f" % statistics.median([num(r["ms_total"]) or 0 for r in sub])); p("")
    block("All measured", ok)
    block("PLC-valid", [r for r in ok if r["plc_valid"] == "1"])
    block("Not PLC-valid", [r for r in ok if r["plc_valid"] != "1"])
    p("Notes: the DT is of the distinct input vertices plus 8 far box corners (stand-ins for infinity); with cospherical vertices the missing counts depend on the tie-break. The thin ratio is one ray per triangle and is meaningless on open or inconsistently oriented meshes. Dihedrals use the orientation of the file.")
    print("\n".join(out))

main()
