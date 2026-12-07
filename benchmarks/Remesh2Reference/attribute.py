#!/usr/bin/env python3
"""Remesh 2.0 step 1a (#2229): where do the triangles with small angles appear in a Remesher run, and which existing switch removes them?

Per mesh and variant `Remesh2Reference.dll attribute` runs 20 passes of the Remesher (the settings of `ours remesh`) with a counting subclass
and prints per pass the triangles below 5 degrees after the edge operations, the smoothing and the projection. This script aggregates over the
meshes: per variant the medians of p01 / below 0.5 / below 5 degrees / time, the clean share, and the attribution: the triangles below 5 degrees
CREATED and REMOVED by each phase, summed over the passes and meshes (a phase's change is its count minus the count before it: the previous
phase of the pass, or the last phase of the previous pass; the input's count before pass 0). Measurement only.
"""
import argparse, csv, json, os, re, statistics, subprocess, sys

BLOCKERS = ["edge_fully_constrained", "edge_cannot_collapse", "vertex_both_pinned", "vertex_pinned_target", "vertex_curves_differ", "lost_side_edge", "flat", "flip_or_invalid", "turns_from_ring", "feature_fold", "other", "not_an_edge"]
VARIANTS = ["default", "safe", "safe+scale_off", "safe+qp"]      # (step 1b: safe is the preset with ScaleAwareCorners, safe+scale_off the preset of master; the 17 variants of step 1a: --variants)

# step 1b: the mesh whose clean result is lost with ScaleAwareCorners at 2 x (#2229): its trace of the first degenerate triangles is run in addition
TRACE_MESHES = {"1053376"}
TRACE_VARIANTS = ["safe+trace+probe", "safe+scale_off+trace+probe"]

def run(cmd, timeout):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        for line in reversed(r.stdout.splitlines()):
            if line.startswith("{"): return json.loads(line)
        return None
    except subprocess.TimeoutExpired:
        return None

def phases(j):
    """created / removed per phase: ops, smooth, project (sums over the passes)"""
    cr = {"ops": 0, "smooth": 0, "project": 0}; rm = {"ops": 0, "smooth": 0, "project": 0}
    prev = j["in_below5"]
    for k in range(len(j["ops"])):
        for name in ("ops", "smooth", "project"):
            cur = j[name][k]
            d = cur - prev
            if d > 0: cr[name] += d
            else: rm[name] -= d
            prev = cur
    return cr, rm

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dll", required=True); ap.add_argument("--meshes", required=True); ap.add_argument("--selection", required=True)
    ap.add_argument("--work", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--only", default=""); ap.add_argument("--inv", action="store_true", help="also time RejectInvertingPasses on and off"); ap.add_argument("--variants", default=",".join(VARIANTS)); ap.add_argument("--timeout", type=int, default=900)
    a = ap.parse_args()
    os.makedirs(a.work, exist_ok=True); os.makedirs(a.out, exist_ok=True)
    dn = ["dotnet", a.dll]
    files = {os.path.splitext(f)[0]: f for f in os.listdir(a.meshes)}
    rows = []; inv_rows = []; traces = []
    out = open(os.path.join(a.out, "attribution.jsonl"), "w")
    for r in csv.DictReader(open(a.selection)):
        fid = r["file_id"]
        if a.only and not re.search(a.only, fid): continue
        src = files.get(fid) or next((f for k, f in files.items() if k.endswith(fid)), None)
        if not src: continue
        inp = os.path.join(a.work, fid + ".obj")
        subprocess.run(dn + ["to-obj", os.path.join(a.meshes, src), inp], check=True, capture_output=True, timeout=a.timeout)
        print("==", fid, flush=True)
        for factor in ("1", "2"):
            for v in a.variants.split(","):
                j = run(dn + ["attribute", inp, v, factor], a.timeout)
                if not j: j = {"variant": v, "factor": float(factor), "status": "failed"}
                j["file"] = fid
                out.write(json.dumps(j) + "\n"); out.flush()
                if "ops" in j: rows.append(j)
            if factor == "2" and fid in TRACE_MESHES:
                for v in TRACE_VARIANTS:
                    j = run(dn + ["attribute", inp, v, factor], a.timeout) or {"variant": v, "factor": 2.0, "status": "failed"}
                    j["file"] = fid; out.write(json.dumps(j) + "\n"); out.flush(); traces.append(j)
        if a.inv:
            # the share of RejectInvertingPasses: the time of the passes with it on against off, no counters, minimum of 3 runs (1 for safe: 10 to 20 s each)
            for factor in ("1", "2"):
                for on, off, reps in (("default", "inv_off", 3), ("safe", "safe+inv_off", 1)):
                    t = {}
                    for v in (on, off):
                        j = run(dn + ["timeit", inp, v, factor, str(reps)], a.timeout)
                        t[v] = j["min_ms"] if j else None
                    rec = {"file": fid, "factor": float(factor), "on": on, "off": off, "on_ms": t[on], "off_ms": t[off]}
                    out.write(json.dumps(rec) + "\n"); out.flush(); inv_rows.append(rec)
        os.remove(inp)
    out.close()
    analyse(rows, os.path.join(a.out, "attribution.md"), inv_rows, traces)

def med(x):
    x = [v for v in x if v is not None]
    return statistics.median(x) if x else float("nan")

def analyse(rows, path, inv_rows=(), traces=()):
    L = ["# Remesh 2.0 step 1a: where the slivers appear", "",
         "Per variant (20 passes, 20 Thingi10K meshes): medians over the meshes of p01 (degrees), triangles below 0.5 and below 5 degrees, time; clean = "
         "`NotCleanReasons` empty; created / removed = triangles below 5 degrees created and removed by each phase of the passes (edge operations, smoothing, "
         "projection), summed over the passes, median over the meshes; operations = splits / collapses / flips over the 20 passes, median.", ""]
    for factor in (1.0, 2.0):
        L += [f"## target edge length {factor:g} x the mean edge", "",
              "| variant | n | clean | p01 | below 0.5 | below 5 | s | created ops / smooth / project | removed ops / smooth / project | splits / collapses / flips |",
              "|---|---|---|---|---|---|---|---|---|---|"]
        for v in dict.fromkeys(r["variant"] for r in rows):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor]
            if not rs: continue
            ph = [phases(r) for r in rs]
            cr = [med([p[0][n] for p in ph]) for n in ("ops", "smooth", "project")]
            rm = [med([p[1][n] for p in ph]) for n in ("ops", "smooth", "project")]
            ops = [med([sum(r[n]) for r in rs]) for n in ("splits", "collapses", "flips")]
            L.append(f"| {v} | {len(rs)} | {sum(1 for r in rs if r['not_clean'] == '')} | {med([r['p01'] for r in rs]):.2f} | {med([r['below05'] for r in rs]):.0f} | "
                     f"{med([r['below5'] for r in rs]):.0f} | {med([r['ms'] for r in rs]) / 1000:.2f} | {cr[0]:.0f} / {cr[1]:.0f} / {cr[2]:.0f} | {rm[0]:.0f} / {rm[1]:.0f} / {rm[2]:.0f} | "
                     f"{ops[0]:.0f} / {ops[1]:.0f} / {ops[2]:.0f} |")
        L.append("")
    L += ["## The triangles below 5 degrees that are left", "",
          "Per variant, medians over the meshes: all of them, those touching a constrained edge, those touching a constrained vertex, those touching neither, and those whose "
          "are triangles of the input itself (their three vertices bit-equal to the input's at the same ids, and the input has a triangle on those ids).", "",
          "| variant | target | below 5 | at a constrained edge | at a constrained vertex | unconstrained | inherited from the input |", "|---|---|---|---|---|---|---|"]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "s_edge" in r]
            if rs:
                L.append(f"| {v} | {factor:g} x | {med([r['below5'] for r in rs]):.0f} | {med([r['s_edge'] for r in rs]):.0f} | {med([r['s_vertex'] for r in rs]):.0f} | "
                         f"{med([r['s_none'] for r in rs]):.0f} | {med([r['s_original'] for r in rs]):.0f} |")
    L.append("")
    L += ["## Caps and needles among the survivors", "",
          "Medians over the meshes of the triangles below 5 degrees that are left: caps (an angle above 170 degrees) and of them those whose longest edge is constrained; "
          "needles (the other ones) and of them those whose longest edge, and those whose shortest edge, is constrained.", "",
          "| variant | target | caps | cap, longest edge constrained | needles | needle, longest constrained | needle, shortest constrained |", "|---|---|---|---|---|---|---|"]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "c_cap" in r]
            if rs:
                L.append(f"| {v} | {factor:g} x | {med([r['c_cap'] for r in rs]):.0f} | {med([r['c_cap_long'] for r in rs]):.0f} | {med([r['c_needle'] for r in rs]):.0f} | "
                         f"{med([r['c_needle_long'] for r in rs]):.0f} | {med([r['c_needle_short'] for r in rs]):.0f} |")
    L.append("")
    L += ["## Headroom of a flip, and operations that are due, among the survivors", "",
          "Medians over the meshes of the triangles below 5 degrees that are left: for how many a flip of one of their unconstrained interior edges lifts the pair's smaller minimum "
          "angle to 5 degrees (fix), raises it without reaching 5 (improve), or nothing helps (none; a flip that inverts a triangle is not counted); and how many have an edge "
          "above the split length (1.33 x the target) or below the collapse length (0.66 x the target) at the end of the 20 passes.", "",
          "| variant | target | survivors | flip fixes | flip improves | flip no help | edge above split length | edge below collapse length |", "|---|---|---|---|---|---|---|---|"]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "h_fix" in r]
            if rs:
                L.append(f"| {v} | {factor:g} x | {med([r['below5'] for r in rs]):.0f} | {med([r['h_fix'] for r in rs]):.0f} | {med([r['h_improve'] for r in rs]):.0f} | {med([r['h_none'] for r in rs]):.0f} | "
                         f"{med([r['h_split_due'] for r in rs]):.0f} | {med([r['h_collapse_due'] for r in rs]):.0f} |")
    L.append("")
    L += ["## Why the short edge of a survivor is not collapsed", "",
          "Medians over the meshes of the survivors (triangles below 5 degrees) whose shortest edge is below the collapse length (0.66 x the target), by the first refusal of the collapse "
          "decision of `Remesher.ProcessEdge` replayed on the final mesh (edge_fully_constrained, edge_cannot_collapse, vertex_both_pinned, vertex_pinned_target and vertex_curves_differ (the cases of `can_collapse_vtx`, step 1b: both ends pinned; one pinned and the other on a different curve; both on curves that differ or an edge off the curve), lost_side_edge (the collapse would lose a constrained side edge), flat, flip_or_invalid, turns_from_ring, "
          "feature_fold; other: the intersection test, the link condition, or a collapse that would go through).", "",
          "| variant | target | due | " + " | ".join(BLOCKERS) + " |", "|---|---|---|" + "---|" * len(BLOCKERS)]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "blockers" in r]
            if rs:
                L.append(f"| {v} | {factor:g} x | {med([r['h_collapse_due'] for r in rs]):.0f} | " + " | ".join(f"{med([r['blockers'].get(b, 0) for r in rs]):.0f}" for b in BLOCKERS) + " |")
    L.append("")
    L += ["## Survivors inside acute constrained sectors (step 1b)", "",
          "Medians over the meshes of the survivors (triangles below 5 degrees) that have a corner below 5 degrees inside a sector of less than 5 degrees between two "
          "constrained or boundary edges at its vertex: unavoidable without relaxing the constraints; and of them those with an edge due for collapse.", "",
          "| variant | target | survivors | in an acute constrained sector | of them, a collapse is due |", "|---|---|---|---|---|"]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "s_acute" in r]
            if rs:
                L.append(f"| {v} | {factor:g} x | {med([r['below5'] for r in rs]):.0f} | {med([r['s_acute'] for r in rs]):.0f} | {med([r['s_acute_due'] for r in rs]):.0f} |")
    L.append("")
    L += ["## Kinds of the pins that block the due collapses (step 1b)", "",
          "For each survivor (triangle below 5 degrees) whose shortest edge is below the collapse length and whose collapse is refused by the vertex constraints "
          "(vertex_both_pinned, vertex_pinned_target, vertex_curves_differ): the two ends of that edge. A pinned end is named by its kind: bowtie; curve_end (one curve edge); "
          "junction (three or more); no_curve (pinned for another reason); corner_real (two curve edges, the curve turns by more than 30 degrees between the points one "
          "target length away: ScaleAwareCorners keeps it); corner_noise (30 degrees or less there: ScaleAwareCorners releases it). A sliding curve vertex is slide "
          "(slide+same: on the edge's own curve), others free. Sums over the 20 meshes, and the number of meshes with at least one.", ""]
    for v in dict.fromkeys(r["variant"] for r in rows):
        for factor in (1.0, 2.0):
            rs = [r for r in rows if r["variant"] == v and r["factor"] == factor and "pin_ends" in r]
            keys = sorted({k for r in rs for k in r["pin_ends"]})
            if not rs or not keys: continue
            L += [f"### {v}, {factor:g} x", "", "| ends (pinned kinds) | blocked collapses | meshes |", "|---|---|---|"]
            for k in sorted(keys, key=lambda k: -sum(r["pin_ends"].get(k, 0) for r in rs)):
                L.append(f"| {k} | {sum(r['pin_ends'].get(k, 0) for r in rs)} | {sum(1 for r in rs if r['pin_ends'].get(k, 0))} |")
            L.append("")
    if traces:
        L += ["## Trace of the first degenerate triangles (step 1b)", ""]
        for j in traces:
            L += [f"### {j.get('file')} {j.get('variant')} {j.get('factor')} x: not_clean = '{j.get('not_clean')}', p01 {j.get('p01')}", ""]
            L += ["    " + x for x in (j.get("trace") or ["(no triangle below the degenerate area)"])]
            L += ["", "    probe (the moves of the projection phase that make a triangle degenerate):"] + ["    " + x for x in (j.get("probe") or ["(none)"])]
            L.append("")
    post = [r for r in rows if "post" in r]
    if post:
        L += ["## The post-pass after the safe preset (step 1b)", "",
              "`safe+qp`: `RemeshQualityPass` with its defaults after the 20 passes (band 0.5 % of the box diagonal, the Remesher's constraints); `safe+qp_free`: with "
              "`PinCreaseCorners = false` and `MergeCreases = true`. Medians over the meshes (the p01, below 0.5 / 5 degrees and clean columns of the first tables are "
              "the result after the pass); pass time in s; operations of the pass (flips / collapses / splits / relocations).", "",
              "| variant | target | n | pass s | flips / collapses / splits / relocations |", "|---|---|---|---|---|"]
        for v in dict.fromkeys(r["variant"] for r in post):
            for factor in (1.0, 2.0):
                rs = [r for r in post if r["variant"] == v and r["factor"] == factor]
                if rs:
                    L.append(f"| {v} | {factor:g} x | {len(rs)} | {med([r['post_ms'] for r in rs]) / 1000:.2f} | " + " / ".join(f"{med([r['post_' + k] for r in rs]):.0f}" for k in ("flips", "collapses", "splits", "relocations")) + " |")
        L.append("")
    if inv_rows:
        L += ["## Share of RejectInvertingPasses in the time of the 20 passes", "",
              "Time with the guard on against off (no counters; minimum of 3 runs, 1 for the safe path): share = 1 - off / on, per mesh; median over the meshes (min to max).", "",
              "| path | target | share of the time | median time on (s) |", "|---|---|---|---|"]
        for on in ("default", "safe"):
            for factor in (1.0, 2.0):
                rs = [r for r in inv_rows if r["on"] == on and r["factor"] == factor and r["on_ms"] and r["off_ms"]]
                if rs:
                    sh = [1 - r["off_ms"] / r["on_ms"] for r in rs]
                    L.append(f"| {on} | {factor:g} x | {100 * med(sh):.1f} % ({100 * min(sh):.1f} to {100 * max(sh):.1f}) | {med([r['on_ms'] for r in rs]) / 1000:.2f} |")
        L.append("")
    open(path, "w").write("\n".join(L) + "\n")
    print("\n".join(L))

if __name__ == "__main__":
    main()
