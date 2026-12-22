# Plane cuts on random Thingi10K files (driver of Program.cs, #3366). Nothing of the data is part of the repository: the models are fetched at run time
# into a directory outside it, and the rows hold ids, sizes, counts, verdicts and times only.
#
#   python3 plane_cut.py plan <dir> <cases.jsonl> [--count N] [--max-tris T] [--planes P] [--shard I --shards K]
#           N files in a SplitMix64 order (a prefix does not depend on N), the shard I of K; the metadata goes to <dir>
#   python3 plane_cut.py fetch <dir> <cases.jsonl>
#   python3 plane_cut.py run <cases.jsonl> <dir> <rows.jsonl> [--timeout S]     one process per model; rows also as "row| {json}"; resumes
#   python3 plane_cut.py summary <rows.jsonl | job.log>...
import argparse, csv, json, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "WindingAgreementThingi"))      # (also under python3 -I)
import thingi_winding as tw
tp = tw.tp

SEED = 20261223
KNOWN = {"40118", "472122", "1514498", "140511", "239188", "42322", "196125", "59375", "97588", "116068"}      # the models the cut was developed on
ORDINARY = ("random", "axis")
TOOL = os.path.join(HERE, "bin", "Release", "net10.0", "PlaneCutThingi.dll")

def plan(d, out, count, max_tris, planes, shard, shards):
    files, meta = tp.file_list(d), os.path.join(d, "geometry_data.csv")
    tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta)
    with open(meta) as f:
        tris = {r["file_id"]: int(r["num_faces"] or 0) for r in csv.DictReader(f)}
    pool = tw.seeded([k for k in files if k not in KNOWN and tris.get(k, 0) <= max_tris], SEED)
    print(len(files) - len(pool), "of", len(files), "files left out (above", max_tris, "triangles, or the development sample)")
    with open(out, "w") as w:
        for k in pool[:count][shard::shards]:
            w.write(json.dumps({"case": k, "id": k, "planes": planes}) + "\n")

def run(cases, d, out, timeout, tool):
    done = {r["case"] for r in tw.load_rows([out])} if os.path.exists(out) else set()
    for c in tw.load_cases(cases):
        if c["case"] in done:
            continue
        t = time.time()
        try:
            p = subprocess.run(["dotnet", tool, tw.mesh_path(d, c["id"]), str(c["planes"]), str(timeout // 2)], capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "error": (p.stderr or "")[:200]}
        except subprocess.TimeoutExpired:
            r = {"verdict": "timeout"}
        r.update({"case": c["case"], "id": c["id"], "wall_s": round(time.time() - t, 1)})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)

def cell(rows, arm, kinds, word):
    return sum(n for r in rows for k, n in r.get("cells", {}).items() if k.split(" ")[0] == arm and k.split(" ")[2] == word and kinds(k.split(" ")[1]))

def summary(paths):
    rows = list({r["case"]: r for r in tw.load_rows(paths) if "case" in r}.values())
    ok = [r for r in rows if r["verdict"] == "ok"]
    groups = [("clean solids", [r for r in ok if r["solid"] and not r["defects"]]), ("closed, with crossings or other defects", [r for r in ok if r["solid"] and r["defects"]]),
              ("no solid (open, inside-out or badly oriented): right is to refuse", [r for r in ok if not r["solid"]])]
    print(f"## Plane cuts on {len(rows)} random Thingi10K files\n\nWithout a row: {len(rows) - len(ok)}. Stopped at the time budget: {sum(1 for r in ok if r.get('truncated'))}.")
    for name, part in groups:
        print(f"\n### {name}: {len(part)} models\n\n| cut | planes | right | wrong, reported as success | refused | models with a wrong result |\n|---|---|---|---|---|---|")
        for arm, title in (("plain", "`MeshPlaneCut` (one half)"), ("solid", "`SolidPlaneCut` (both halves)")):
            for label, kinds in (("ordinary", lambda k: k in ORDINARY), ("difficult", lambda k: k not in ORDINARY)):
                n = [cell(part, arm, kinds, w) for w in ("right", "wrong", "refused")]
                print(f"| {title} | {label}, {sum(n)} | {n[0]} | {n[1]} | {n[2]} | {sum(1 for r in part if cell([r], arm, kinds, 'wrong'))} |")
    solids = [r for r in ok if r["solid"]]
    if solids:
        med = sorted(r["solid_ms"] for r in solids if "solid_ms" in r)
        slow = sorted((r for r in solids if "solid_max_ms" in r), key=lambda r: -r["solid_max_ms"])[:10]
        print(f"\nOf {sum(r['cuts'] for r in solids)} cuts of solids {sum(r['exact'] for r in solids)} needed the exact boolean; {sum(r['contacts'] for r in solids)} have a half that touches itself.")
        if med:
            print(f"Time per model, median of its cuts: median {med[len(med) // 2]} ms, largest {med[-1]} ms. Slowest cuts: " + ", ".join(f"{r['id']} ({r['tris']} triangles) {r['solid_max_ms'] / 1000:.1f} s" for r in slow))
        bad = [(r["id"], b) for r in solids for b in r["bad"]]
        print(f"\n### Cuts of solids that are wrong or refused\n" + "".join(f"\n- {k}: {b}" for k, b in bad[:200]))
    for r in rows:
        if r["verdict"] != "ok":
            print(f"\n- {r['id']}: {r['verdict']} {r.get('error', '')}")

def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("dir"); p.add_argument("out")
    for name, default in (("count", 5), ("max-tris", 100000), ("planes", 20), ("shard", 0), ("shards", 1)):
        p.add_argument("--" + name, type=int, default=default)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=240); p.add_argument("--tool", default=TOOL)
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards or not tw.outside_repository(a.dir):
            sys.exit("shard must be in [0, shards) and the directory outside the repository")
        os.makedirs(a.dir, exist_ok=True)
        plan(a.dir, a.out, a.count, a.max_tris, a.planes, a.shard, a.shards)
    elif a.cmd == "fetch": tw.fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    else: summary(a.paths)

if __name__ == "__main__":
    main()
