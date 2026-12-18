# Black-box comparison of MeshOffset with external offset tools on Thingi10K (#2623, pre-registration: comment 7816232472). Nothing of the data is committed;
# rows hold ids, sizes, verdicts, deviations and times, never a mesh or a coordinate. External tools are installed packages used as black boxes.
#
#   python3 offset_blackbox.py plan <cases.jsonl> [--count N] [--skip K] [--max-tris T] [--fractions ..] [--modes ..] [--ids 'a b'] [--shard I --shards K]
#           the models of MeshOffsetThingi's seeded order (positions K .. K+N-1; --skip 300 --count 100 is the held-out sample of the plan), 1 case = model, mode, fraction
#   python3 offset_blackbox.py fetch <dir> <cases.jsonl>               (as thingi_offset.py: huggingface, outside the repository)
#   python3 offset_blackbox.py canary [--tools ours,ours-refine,openvdb,openvdb-half,igl,igl-half]
#           procedural cube and sphere through the checker and every tool; exit 1 if the checker or an installed tool is wrong (the run is invalid then)
#   python3 offset_blackbox.py run <cases.jsonl> <dir> <rows.jsonl> [--tools ...] [--timeout S]       one row per case and tool, "row| <json>" in the log
#   python3 offset_blackbox.py summary <rows.jsonl|job.log>...
import argparse, json, os, sys, tempfile, unittest
from collections import Counter, defaultdict
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "MeshMiteredOffsetThingi"))
import thingi_offset as base
import ob_common as oc, ob_check as ck, ob_tools as tools

ALL_TOOLS = ["ours", "ours-refine", "openvdb", "openvdb-half", "igl", "igl-half"]
ROW = base.ROW_PREFIX

def plan(out, count, skip, max_tris, fractions, modes, shard, shards, ids):
    tris = {k: n for k, n in base.tp.read_clean()}
    if ids:
        pool = list(dict.fromkeys(ids)); tris = {k: tris.get(k, 0) for k in pool}
    else:
        pool = base.seeded([k for k in tris if 12 <= tris[k] <= max_tris], base.SEED)[skip:skip + count]
    cases = [{"case": f"{k}-{m}-{f}", "id": k, "mode": m, "fraction": f, "tris": tris[k]} for k in pool[shard::shards] for m in modes for f in fractions]
    with open(out, "w") as w:
        for c in cases:
            w.write(json.dumps(c) + "\n")
    print(len(cases), "cases,", len({c["id"] for c in cases}), "models")

def run_tool(name, input_path, V0, F0, mode, fraction, signed_d, h, workdir, timeout, our_cell):
    out_path = os.path.join(workdir, name + ".g3m1")
    if os.path.exists(out_path):
        os.remove(out_path)
    if name in ("ours", "ours-refine"):
        return tools.ours(input_path, mode, fraction, out_path, timeout, "refine" if name == "ours-refine" else "plain")
    if name.startswith("openvdb"):
        in_g3m1 = os.path.join(workdir, "input.g3m1")
        oc.write_g3m1(in_g3m1, V0, F0)          # (always: a work directory can be shared by several meshes)
        return tools.openvdb(in_g3m1, signed_d, h / 2 if name.endswith("half") else h, out_path, timeout)
    if name.startswith("igl"):
        in_g3m1 = os.path.join(workdir, "input.g3m1")
        oc.write_g3m1(in_g3m1, V0, F0)
        return tools.igl_tool(in_g3m1, signed_d, h / 2 if name.endswith("half") else h, out_path, timeout)
    raise ValueError(name)

def measure(name, input_path, V0, F0, mode, fraction, signed_d, h, workdir, timeout, tol=0.125):
    try:
        kind, info, mesh = run_tool(name, input_path, V0, F0, mode, fraction, signed_d, h, workdir, timeout, None)
    except Exception as e:
        kind, info, mesh = "error", {"note": f"{type(e).__name__}: {str(e)[:120]}"}, None
    r = {"tool": name, "kind": kind}
    r.update(info)
    if kind == "output":
        try:
            V, F = mesh
            r.update(ck.check(V, F, V0, F0, signed_d, tol))
        except Exception as e:
            r["kind"] = "check-failed"; r["note"] = f"{type(e).__name__}: {str(e)[:120]}"
    return r

def run(cases, d, out, tool_names, timeout):
    done = {(r["case"], r["tool"]) for r in base.load_rows([out])} if os.path.exists(out) else set()
    sha = os.environ.get("OB_SHA", "")
    for c in base.load_cases(cases):
        todo = [t for t in tool_names if (c["case"], t) not in done]
        if not todo:
            continue
        path = base.mesh_path(d, c["id"])
        try:
            V0, F0 = oc.outward(*oc.read_mesh(path))
        except Exception as e:
            rows = [{"tool": t, "kind": "load-failed", "note": f"{type(e).__name__}"} for t in todo]
            V0 = F0 = None
        else:
            diag = float(np.linalg.norm(V0.max(axis=0) - V0.min(axis=0)))
            dist = float(c["fraction"]) * diag
            signed_d = dist if c["mode"] == "Outward" else -dist
            rows, h = [], 0.25 * dist
            with tempfile.TemporaryDirectory() as wd:
                for t in todo:
                    r = measure(t, path, V0, F0, c["mode"], c["fraction"], signed_d, h, wd, timeout)
                    if t == "ours" and r.get("cell"):
                        h = float(r["cell"])          # the voxel size of the other tools: the cell our MeshOffset used
                    rows.append(r)
        for r in rows:
            r.update({"case": c["case"], "id": c["id"], "mode": c["mode"], "fraction": c["fraction"], "tris": c["tris"], "sha": sha})
            with open(out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print(c["case"], r["tool"], r["kind"], r.get("ok", ""), flush=True)
            print(ROW + json.dumps(r, separators=(",", ":")), flush=True)

def canary(tool_names, tmp=None):
    """the checker on known meshes (unit tests), then each tool on a procedural cube and sphere with the expected deviation; True when everything is as expected"""
    suite = unittest.defaultTestLoader.loadTestsFromName("test_ob_check")
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    bad = [] if res.wasSuccessful() else ["checker unit tests failed"]
    cases = [("sphere", oc.sphere(0.4, 48), 0.25), ("cube", oc.cube(), 0.5)]
    with tempfile.TemporaryDirectory() as wd:
        for name, (V0, F0), maxdev in cases:
            stl = os.path.join(wd, name + ".stl"); oc.write_stl(stl, V0, F0)
            V0, F0 = oc.outward(*oc.read_stl(stl))          # (as a case: through the STL file)
            diag = float(np.linalg.norm(V0.max(axis=0) - V0.min(axis=0)))
            for mode, sd in (("Outward", 0.1), ("Inward", -0.1)):
                if name == "cube" and mode == "Inward":
                    pass
                h = 0.25 * abs(sd)
                for t in tool_names:
                    r = measure(t, stl, V0, F0, mode, abs(sd) / diag, sd, h, wd, 300)
                    line = {k: r.get(k) for k in ("kind", "ok2", "closed", "selfint_pairs", "dev_max_over_d", "cov_max_over_d", "cov_share_above_tol", "tris")}
                    print("canary", name, mode, t, json.dumps(line), flush=True)
                    if r["kind"] != "output" or not r.get("clean") or r["dev_max_over_d"] > maxdev or r.get("cov_max_over_d", 9) > maxdev:          # (a coarse baseline may miss 0.125 d at a cube corner: the canary asks for a clean mesh and the looser bound)
                        bad.append(f"{name} {mode} {t}: {line}")
    if oc.copyleft_modules():
        bad.append("GPL parts of the libigl wheel loaded: %s" % oc.copyleft_modules())
    print("CANARY", "FAILED" if bad else "ok")
    for b in bad:
        print("  ", b)
    return not bad

def pct(a, q):
    return base.pct(a, q)

def summary(paths):
    rows, seen = [], set()
    for r in base.load_rows(paths):
        k = (r["case"], r["tool"])
        if k not in seen:
            seen.add(k); rows.append(r)
    models = {r["id"] for r in rows}
    print(f"## Black-box comparison on Thingi10K ({len({r['case'] for r in rows})} cases, {len(models)} models)\n")
    print("`ok` = closed (oriented, edge-manifold), no intersecting triangle pair (the library's exact test, pairs sharing a vertex included; a mesh it cannot check counts as not clean), "
          "and the signed distance of the input at 20000 sampled output points within 0.125 d of the requested offset, at every sample (output to distance field). `ok2` = `ok` and also "
          "every explicit offset point (p + d n at 20000 input samples, kept where the input's signed distance is d) within 0.125 d of the output (offset surface to output, flat faces only). "
          "One checker for all tools, none of the tools' own certificates. Shares are over all cases of the tool (no output counts against it), the second figure over the cases with an output.\n")
    print("| tool | fraction | cases | output | empty | no output | timeout / error | ok | ok % of cases | ok % of output | ok2 % of output | clean % | within % | median s | p95 s | median peak MB |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    g = defaultdict(list)
    for r in rows:
        g[(r["tool"], float(r["fraction"]))].append(r)
    for (t, f), x in sorted(g.items(), key=lambda kv: (ALL_TOOLS.index(kv[0][0]) if kv[0][0] in ALL_TOOLS else 99, kv[0][1])):
        c = Counter(r["kind"] for r in x)
        out = [r for r in x if r["kind"] == "output"]
        ok = sum(1 for r in out if r.get("ok"))
        p = lambda n, den: f"{100 * n / den:.1f}" if den else "-"
        sec = [r["seconds"] for r in x if "seconds" in r]; mem = [r["peak_mb"] for r in x if r.get("peak_mb") is not None]
        print(f"| {t} | {f} | {len(x)} | {len(out)} | {c['empty']} | {c['no-output']} | {c['timeout'] + c['error'] + c['load-failed'] + c['check-failed']} | {ok} | {p(ok, len(x))} | {p(ok, len(out))} | {p(sum(1 for r in out if r.get('ok2')), len(out))} | "
              f"{p(sum(1 for r in out if r.get('clean')), len(out))} | {p(sum(1 for r in out if r.get('within')), len(out))} | {pct(sec, .5):.1f} | {pct(sec, .95):.1f} | {(f'{pct(mem, .5):.0f}' if mem else '-')} |")
    by = defaultdict(dict)
    for r in rows:
        by[r["case"]][r["tool"]] = r
    for ref in ("ours-refine", "ours"):
        print(f"\n### Paired with `{ref}` (cases where both tools returned an output)\n")
        print("| tool | both | both ok | only " + ref + " ok | only tool ok | neither ok |")
        print("|---|---|---|---|---|---|")
        for t in ALL_TOOLS:
            if t == ref:
                continue
            both = [(d[ref], d[t]) for d in by.values() if ref in d and t in d and d[ref]["kind"] == "output" and d[t]["kind"] == "output"]
            if not both:
                continue
            a = sum(1 for x, y in both if x.get("ok") and y.get("ok")); b = sum(1 for x, y in both if x.get("ok") and not y.get("ok"))
            c2 = sum(1 for x, y in both if not x.get("ok") and y.get("ok")); n = len(both) - a - b - c2
            print(f"| {t} | {len(both)} | {a} | {b} | {c2} | {n} |")
    print("\n### Output present but not ok, by reason (all tools)\n")
    print("| tool | reason | cases |")
    print("|---|---|---|")
    def why(r):
        w = []
        if not r.get("finite", True): w.append("non-finite")
        if not r.get("closed", True): w.append("not closed")
        if r.get("selfint_pairs") is None: w.append("intersection test not run")
        elif r.get("selfint_pairs"): w.append("self-intersections")
        if not r.get("within", True): w.append("deviation above 0.125 d")
        if r.get("ok") and not r.get("ok2"): w.append("offset surface not covered (two-sided)")
        return ", ".join(w) or "?"
    for (t, k), n in sorted(Counter((r["tool"], why(r)) for r in rows if r["kind"] == "output" and not r.get("ok2")).items(), key=lambda kv: (kv[0][0], -kv[1])):
        print(f"| {t} | {k} | {n} |")
    return 0

def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--count", type=int, default=300); p.add_argument("--skip", type=int, default=0)
    p.add_argument("--max-tris", type=int, default=100000); p.add_argument("--fractions", default=base.FRACTIONS); p.add_argument("--modes", default=",".join(base.MODES))
    p.add_argument("--ids", default=""); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("canary"); p.add_argument("--tools", default=",".join(ALL_TOOLS))
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--tools", default=",".join(ALL_TOOLS)); p.add_argument("--timeout", type=int, default=600)
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        plan(a.out, a.count, a.skip, a.max_tris, [float(x) if False else x for x in a.fractions.split(",")], a.modes.split(","), a.shard, a.shards, a.ids.split())
    elif a.cmd == "fetch":
        base.fetch(a.dir, a.cases)
    elif a.cmd == "canary":
        return 0 if canary(a.tools.split(",")) else 1
    elif a.cmd == "run":
        run(a.cases, a.dir, a.out, a.tools.split(","), a.timeout)
    else:
        return summary(a.paths)
    return 0

if __name__ == "__main__":
    sys.exit(main())
