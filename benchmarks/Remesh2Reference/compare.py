#!/usr/bin/env python3
"""Remesh 2.0 step 0 (#2229): our Reducer / Remesher against meshoptimizer and the PMP library, judged by one oracle.

Per mesh (STL/OBJ/... of the Thingi10K selection): convert to OBJ, then
  reduce  to 10 % and 1 % of the triangles: ours default, ours si (PreventSelfIntersections), meshopt simplify, meshopt sloppy, pmp decimate
  remesh  to 1 x and 2 x the mean edge length: ours default, ours safe (ApplySafePreset), pmp uniform_remeshing
and evaluate every output with `Remesh2Reference.dll evaluate` (clean, self-intersections, angles, certified Hausdorff both ways, F-scores,
time). One process at a time (the times are the point). The meshes and the outputs stay in --work; only the JSON lines and the analysis
(analysis.md) are results. Missing tools (--meshopt / --pmp not given) are skipped.
"""
import argparse, csv, json, os, re, statistics, subprocess, sys, time

def run(cmd, timeout):
    t = time.time()
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout.strip(), r.stderr.strip(), time.time() - t
    except subprocess.TimeoutExpired:
        return -9, "", "timeout", time.time() - t

def last_json(s):
    for line in reversed(s.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            try: return json.loads(line)
            except ValueError: pass
    return None

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dll", required=True)
    ap.add_argument("--meshopt")
    ap.add_argument("--pmp")
    ap.add_argument("--meshes", required=True)
    ap.add_argument("--selection", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--timeout", type=int, default=600)
    ap.add_argument("--hd_tol", default="0.001")
    a = ap.parse_args()
    os.makedirs(a.work, exist_ok=True); os.makedirs(a.out, exist_ok=True)
    dn = ["dotnet", a.dll]
    rows = list(csv.DictReader(open(a.selection)))
    files = {os.path.splitext(f)[0]: f for f in os.listdir(a.meshes)}
    out = open(os.path.join(a.out, "reference.jsonl"), "w")
    for r in rows:
        fid = r["file_id"]
        if a.only and not re.search(a.only, fid): continue
        src = files.get(fid) or next((f for k, f in files.items() if k.endswith(fid)), None)
        if not src: print("missing mesh", fid, file=sys.stderr); continue
        inp = os.path.join(a.work, fid + ".obj")
        rc, o, e, _ = run(dn + ["to-obj", os.path.join(a.meshes, src), inp], a.timeout)
        if rc != 0: print("to-obj failed", fid, e[-300:], file=sys.stderr); continue
        info = last_json(run(dn + ["info", inp], a.timeout)[1])
        tris, vs, mean_edge, diag, area = info["triangles"], info["vertices"], info["mean_edge"], info["diagonal"], info["area"]
        print(f"== {fid}: {tris} triangles", flush=True)

        def evaluate(tool, op, variant, target, outp, ms, extra=None):
            rc, o, e, _ = run(dn + ["evaluate", inp, outp, tool, op, variant, str(target), str(ms), "hd_tol=" + a.hd_tol], a.timeout)
            j = last_json(o) or {"file": fid, "tool": tool, "op": op, "variant": variant, "target": target, "status": "evaluate_failed", "error": e[-200:]}
            j["file"] = fid
            if extra: j.update(extra)
            out.write(json.dumps(j) + "\n"); out.flush()
            return j

        def failed(tool, op, variant, target, what):
            out.write(json.dumps({"file": fid, "tool": tool, "op": op, "variant": variant, "target": target, "status": what, "in_triangles": tris}) + "\n"); out.flush()

        for frac in (0.1, 0.01):
            ours_reduce = None
            for variant in ("default", "si"):
                if variant == "si" and tris > 60000: continue
                outp = os.path.join(a.work, f"{fid}.ours.reduce.{variant}.{frac}.obj")
                rc, o, e, _ = run(dn + ["ours", inp, outp, "reduce", variant, str(frac)], a.timeout)
                j = last_json(o)
                if rc == 0 and j:
                    ev = evaluate("ours", "reduce", variant, frac, outp, j["ms"], {"not_clean_mem": j.get("not_clean_mem"), "triangles_mem": j.get("triangles_mem")})
                    if variant == "default": ours_reduce = ev
                else: failed("ours", "reduce", variant, frac, "timeout" if rc == -9 else "failed")
            if a.meshopt:
                for mode in ("simplify", "sloppy"):
                    outp = os.path.join(a.work, f"{fid}.meshopt.{mode}.{frac}.obj")
                    rc, o, e, _ = run([a.meshopt, inp, outp, mode, str(frac)], a.timeout)
                    j = last_json(o)
                    if rc == 0 and j and j.get("status") == "ok": evaluate("meshopt", "reduce", mode, frac, outp, j["ms"])
                    else: failed("meshopt", "reduce", mode, frac, "timeout" if rc == -9 else "failed")
                # the error-bounded mode: as far as the certified Hausdorff distance of our default result allows (the larger of the two
                # directions, times the diagonal); the oracle then measures the real distance and the triangle count
                if ours_reduce and ours_reduce.get("status") == "ok" and ours_reduce.get("hd_in_to_out") is not None:
                    err = max(ours_reduce["hd_in_to_out"], ours_reduce["hd_out_to_in"]) * diag
                    outp = os.path.join(a.work, f"{fid}.meshopt.error.{frac}.obj")
                    rc, o, e, _ = run([a.meshopt, inp, outp, "error", repr(err)], a.timeout)
                    j = last_json(o)
                    if rc == 0 and j and j.get("status") == "ok": evaluate("meshopt", "reduce", "simplify_error", frac, outp, j["ms"])
                    else: failed("meshopt", "reduce", "simplify_error", frac, "timeout" if rc == -9 else "failed")
            if a.pmp:
                outp = os.path.join(a.work, f"{fid}.pmp.decimate.{frac}.obj")
                nv = max(8, int(round(vs * frac)))      # closed manifold input: vertices = triangles / 2 + 2 (genus aside), the same fraction
                rc, o, e, _ = run([a.pmp, inp, outp, "decimate", str(nv)], a.timeout)
                j = last_json(o)
                if rc == 0 and j and j.get("status") == "ok": evaluate("pmp", "reduce", "decimate", frac, outp, j["ms"])
                else: failed("pmp", "reduce", "decimate", frac, "timeout" if rc == -9 else "failed")
        for factor in (1.0, 2.0):
            ours_remesh = None
            for variant in ("default", "safe", "safe+scale_off", "safe+qp"):
                if variant != "default" and tris > 60000: continue
                outp = os.path.join(a.work, f"{fid}.ours.remesh.{variant}.{factor}.obj")
                rc, o, e, _ = run(dn + ["ours", inp, outp, "remesh", variant, str(factor)], a.timeout)
                j = last_json(o)
                if rc == 0 and j:
                    ev = evaluate("ours", "remesh", variant, factor, outp, j["ms"], {"not_clean_mem": j.get("not_clean_mem"), "triangles_mem": j.get("triangles_mem")})
                    if variant == "default": ours_remesh = ev
                else: failed("ours", "remesh", variant, factor, "timeout" if rc == -9 else "failed")
            if a.pmp:
                outp = os.path.join(a.work, f"{fid}.pmp.remesh.{factor}.obj")
                rc, o, e, _ = run([a.pmp, inp, outp, "remesh", repr(mean_edge * factor)], a.timeout)
                j = last_json(o)
                if rc == 0 and j and j.get("status") == "ok": evaluate("pmp", "remesh", "uniform", factor, outp, j["ms"])
                else: failed("pmp", "remesh", "uniform", factor, "timeout" if rc == -9 else "failed")
                # matched size: the edge length that gives our triangle count (equilateral triangles: area = sqrt(3)/4 L^2 per triangle);
                # at 1 x the input's count, at 2 x the count of our default result (the Remesher's count at that edge length)
                n_target = tris if factor == 1.0 else (ours_remesh.get("triangles") if ours_remesh and ours_remesh.get("status") == "ok" else None)
                if n_target:
                    L = (4.0 * area / (3 ** 0.5 * n_target)) ** 0.5
                    outp = os.path.join(a.work, f"{fid}.pmp.remesh.matched.{factor}.obj")
                    rc, o, e, _ = run([a.pmp, inp, outp, "remesh", repr(L)], a.timeout)
                    j = last_json(o)
                    if rc == 0 and j and j.get("status") == "ok": evaluate("pmp", "remesh", "uniform_matched", factor, outp, j["ms"])
                    else: failed("pmp", "remesh", "uniform_matched", factor, "timeout" if rc == -9 else "failed")
        # keep the work directory small: the outputs of this mesh are not needed any more
        for f in os.listdir(a.work):
            if f.startswith(fid + ".") and f != fid + ".obj": os.remove(os.path.join(a.work, f))
    out.close()
    analyse(os.path.join(a.out, "reference.jsonl"), os.path.join(a.out, "analysis.md"))

def med(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else float("nan")

def analyse(path, out):
    rows = [json.loads(l) for l in open(path)]
    groups = {}
    for r in rows:
        groups.setdefault((r["op"], r["target"], r["tool"], r["variant"]), []).append(r)
    L = ["# Remesh 2.0 step 0: reference comparison", "",
         "Per group: n meshes with a result / n tried; clean = `NotCleanReasons` empty; new pairs = output self-intersecting pairs above the input's; "
         "hd = the larger of the two certified one-sided Hausdorff upper bounds (share of the box diagonal); time per input triangle; medians.", ""]
    for op in ("reduce", "remesh"):
        for target in sorted({k[1] for k in groups if k[0] == op}):
            L += [f"## {op}, target {target}", "",
                  "| tool | variant | ok / n | clean | new pairs > 0 | tris / target | p01 (deg) | below 0.5 deg | hd median (max) | us / input tri | genus changed |",
                  "|---|---|---|---|---|---|---|---|---|---|---|"]
            for (o, t, tool, variant), rs in sorted(groups.items()):
                if o != op or t != target: continue
                ok = [r for r in rs if r.get("status") == "ok"]
                clean = sum(1 for r in ok if r.get("not_clean") == "")
                newp = sum(1 for r in ok if r.get("self_pairs_out", 0) > r.get("self_pairs_in", 0))
                hd = [max(r["hd_in_to_out"], r["hd_out_to_in"]) for r in ok if r.get("hd_in_to_out") is not None and r.get("hd_out_to_in") is not None]
                us = [1000 * r["ms"] / r["in_triangles"] for r in ok if r.get("ms") is not None]
                # (relative to our default's triangle count in the same group of meshes is in tris / target)
                gen = sum(1 for r in ok if r.get("genus_in") != r.get("genus_out"))
                L.append(f"| {tool} | {variant} | {len(ok)} / {len(rs)} | {clean} | {newp} | {med([r.get('triangle_ratio') for r in ok]):.2f} | {med([r.get('p01') for r in ok]):.1f} | "
                         f"{med([r.get('below05') for r in ok]):.0f} | {med(hd):.4f} ({max(hd) if hd else float('nan'):.3f}) | {med(us):.2f} | {gen} |")
            L.append("")
    open(out, "w").write("\n".join(L) + "\n")
    print("\n".join(L))

if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "analyse-only":
        pass
    main()
