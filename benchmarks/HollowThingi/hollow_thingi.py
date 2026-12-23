#!/usr/bin/env python3
"""Does MeshRobustRepair keep the hollow spaces of real files? (#3248)

  run <cases.jsonl> <data> <out.jsonl> --arm name=<HollowThingi.dll> [--arm ...] [--resolve-open name] [--timeout S]
  summary <rows file>...      per arm: hollow shells filled, successes that filled a stored hollow (the would-be refusals), canaries

The cases and the models come from benchmarks/RepairFidelityThingi/thingi_fidelity.py (plan, fetch). No row holds a mesh.
"""
import argparse, collections, json, os, re, subprocess, sys, time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "RepairFidelityThingi"))

# canaries, measured on master a9d7a424: 196125 keeps its 3 hollows, 96453 has 2 slits that the repair fills
CANARIES = {"196125": (0, 3), "96453": (2, 2)}
STORED_HOLLOW = ("hollow", "open-hollow")

def load(paths):
    rows = []
    for p in paths:
        with open(p, errors="replace") as f:
            for l in f:
                i = l.find("row| ")
                l = (l[i + 5:] if i >= 0 else l).strip()
                if l.startswith("{") and l.endswith("}"):
                    try:
                        rows.append(json.loads(l))
                    except ValueError:
                        pass
    return rows

def run(a):
    import thingi_fidelity as tf
    arms = [x.split("=", 1) for x in a.arm]
    done = {(r["id"], r["arm"]) for r in load([a.out])} if os.path.exists(a.out) else set()
    for c in tf.load_cases(a.cases):
        for name, dll in arms:
            if (c["id"], name) in done:
                continue
            env = dict(os.environ, HOLLOW_RESOLVE_OPEN="1" if name in a.resolve_open else "0", HOLLOW_REPAIR_ALL="1" if a.repair_all or os.environ.get("HOLLOW_REPAIR_ALL") == "1" else "0")   # (the variable: tools/local_bench.py has no such switch)
            t0 = time.time()
            try:
                p = subprocess.run(["dotnet", dll, tf.mesh_path(a.data, c["id"]), str(a.timeout)], capture_output=True, text=True, timeout=2 * a.timeout + 60, env=env)
                got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
                r = got[0] if p.returncode == 0 and got else {"error": "process failed: " + re.sub(r"/\S+", "<path>", p.stderr or "")[-200:]}
            except subprocess.TimeoutExpired:
                r = {"error": "timeout"}
            r.update({"id": c["id"], "arm": name, "timeout_s": a.timeout, "wall_s": round(time.time() - t0, 1)})
            with open(a.out, "a") as f:
                f.write(json.dumps(r) + "\n")
            print("row| " + json.dumps(r), flush=True)

def filled(row):
    """the stored hollows of a success that its result fills"""
    if not row.get("ok"):
        return []
    return [s for s in row.get("shells", []) if s["cls"] in STORED_HOLLOW and s["filled"]]

def timeouts_apart(rows):
    """a repair stopped by its own time limit reports a refusal (ok false): it is a row without answer, not a refusal"""
    return [dict(r, error="timeout in the repair") if r.get("ok") is False and r.get("repair_s", 0) >= r.get("timeout_s", 120) else r for r in rows]

def summary(rows):
    rows = timeouts_apart(rows)
    out = []
    arms = list(dict.fromkeys(r["arm"] for r in rows))
    by = {(r["id"], r["arm"]): r for r in rows}
    if "master" in arms:
        for k, (bad, total) in CANARIES.items():
            r = by.get((k, "master"), {})
            shells = [s for s in r.get("shells", []) if s["cls"] in STORED_HOLLOW]
            got = (sum(s["filled"] for s in shells), len(shells))
            out.append(f"canary {k} on master: filled {got[0]} of {got[1]}, expected {bad} of {total}: {'ok' if got == (bad, total) else 'INVALID RUN'}")
    else:
        out.append("canary: no arm named master: INVALID RUN")
    for arm in arms:
        rs = [r for r in rows if r["arm"] == arm and r["id"] not in CANARIES]
        errors = [r for r in rs if "error" in r]
        with_inner = [r for r in rs if r.get("inner")]
        judged = [r for r in rs if "ok" in r and "error" not in r]
        out.append(f"\n## {arm}: {len(rs)} models, {len(with_inner)} with inner shells, {len(judged)} repaired and judged, {len(errors)} without answer")
        out.append(f"success {sum(r['ok'] for r in judged)}, refused {sum(not r['ok'] for r in judged)}, shells not judged {dict(sum((collections.Counter(r.get('unjudged', {})) for r in rs), collections.Counter()))}")
        shells = collections.defaultdict(lambda: [0, 0, 0, 0])
        for r in judged:
            for s in r.get("shells", []):
                t = shells[s["cls"]]
                t[0] += 1
                t[1] += s["filled"]
                t[2] += s["filled"] and r["ok"]
        islands = [(r["id"], s) for r in judged if r["ok"] for s in r.get("shells", []) if s["cls"] == "island"]
        out.append(f"bodies in a hollow, in a success: {len(islands)}, missing in the result: {[k for k, s in islands if not s['filled']]}")
        two = [r["id"] for r in rs if r.get("twosided")]
        out.append(f"models with a part stored two-sided: {len(two)} {two[:40]}, refused: {[r['id'] for r in judged if r.get('twosided') and not r['ok']]}")
        out.append("| class in the file | shells | filled | filled in a success |\n|---|---|---|---|")
        out += [f"| {k} | {v[0]} | {v[1]} | {v[2]} |" for k, v in sorted(shells.items())]
        would = [r for r in judged if filled(r)]
        out.append(f"successes that fill a stored hollow (would become refusals): {len(would)}")
        for r in would:
            f = filled(r)
            out.append(f"  {r['id']}: {len(f)} shell(s), largest diagonal {max(s['boxRel'] for s in f):.3g} of the model, volume {max(s['volRel'] for s in f):.3g} of the shell around it")
        if arm != "master":
            lost = [k for (k, n), r in by.items() if n == arm and by.get((k, "master"), {}).get("ok") and r.get("ok") is False and "error" not in r and k not in CANARIES]
            slow = [k for (k, n), r in by.items() if n == arm and by.get((k, "master"), {}).get("ok") and "error" in r and k not in CANARIES]
            more = [k for (k, n), r in by.items() if n == arm and r.get("ok") and len(filled(r)) > len(filled(by.get((k, "master"), {}))) and by.get((k, "master"), {}).get("ok")]
            out.append(f"success on master, not here: {len(lost)} {sorted(lost, key=int)[:30]}")
            for k in sorted(lost, key=int):
                r = by[(k, arm)]
                out.append(f"  {k}: {r.get('reason', '')}" + (f" (the file has parts stored two-sided, diagonals {[round(x, 3) for x in r['twosided'][:5]]})" if r.get("twosided") else ""))
                out += [f"    {s['cls']}: thickness {s['thickRel']:.2g} of the model, filled {s['filled']}, crosses {s['crossings']} other triangles of the file"
                        for s in r.get("shells", []) if s["cls"] in STORED_HOLLOW and s.get("thickRel") is not None]
            out.append(f"success on master, no answer here (timeout or error): {len(slow)} {sorted(slow, key=int)[:30]}")
            other = [k for (k, n), r in by.items() if n == arm and "result" in r and "result" in by.get((k, "master"), {}) and r["result"] != by[(k, "master")]["result"] and k not in CANARIES]
            outside = [k for k in other if not any(s["cls"] in STORED_HOLLOW for s in by[(k, "master")].get("shells", []))]
            out.append(f"result mesh differs from master: {len(other)} {sorted(other, key=int)[:40]}; of these without a stored hollow: {len(outside)} {sorted(outside, key=int)[:40]}")
            def worse(k, i):   # more points wrong than on master, among the same points
                a, b = by[(k, arm)].get("space"), by.get((k, "master"), {}).get("space")
                return a and b and by[(k, arm)].get("ok") and a[i] > b[i]
            ks = sorted({k for (k, n) in by if n == arm and k not in CANARIES}, key=int)
            out.append(f"solid lost against master (points, successes): {[(k, by[(k, 'master')]['space'][1], by[(k, arm)]['space'][1], by[(k, arm)]['space'][0]) for k in ks if worse(k, 1)]}")
            out.append(f"space filled against master (points, successes): {[(k, by[(k, 'master')]['space'][3], by[(k, arm)]['space'][3], by[(k, arm)]['space'][2]) for k in ks if worse(k, 3)]}")
            out.append(f"fills more than master: {len(more)} {sorted(more, key=int)[:30]}")
    return "\n".join(out)

def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("data"); p.add_argument("out")
    p.add_argument("--arm", action="append", required=True); p.add_argument("--resolve-open", action="append", default=[]); p.add_argument("--timeout", type=int, default=120)
    p.add_argument("--repair-all", action="store_true", help="repair also the models without a judged inner shell (for the count of new refusals)")
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "run":
        run(a)
    else:
        print(summary(load(a.paths)))

if __name__ == "__main__":
    main()
