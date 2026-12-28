# Multi-material partitions of random Thingi10K solids (driver of Program.cs, #3982). Nothing of the data is part of the repository: the models are fetched
# at run time into a directory outside it, and the rows hold ids, sizes, counts, verdicts and times only.
#
#   python3 partition.py plan <dir> <cases.jsonl> [--count N] [--first F] [--max-tris T] [--shard I --shards K]
#           the scenes F to F + N - 1 of a SplitMix64 order (scene i does not depend on N), five kinds in turn, the shard I of K; no file is in two scenes
#   python3 partition.py fetch <dir> <cases.jsonl>
#   python3 partition.py run <cases.jsonl> <dir> <rows.jsonl> [--timeout S] [--plant]     one process per scene; rows also as "row| {json}"; resumes
#   python3 partition.py summary <rows.jsonl | job.log>...
import argparse, csv, json, os, re, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "WindingAgreementThingi"))      # (also under python3 -I)
import thingi_winding as tw
tp = tw.tp

SEED = 20261225
KINDS = ("overlap", "touch", "nested", "parts", "pieces")
FILES = {"overlap": 5, "touch": 4, "nested": 3, "parts": 4, "pieces": 3}      # more than a scene needs: some files are no solids
PARTS = (2, 50)
TOOL = os.path.join(HERE, "bin", "Release", "net10.0", "PartitionRealData.dll")

def scenes(files, tris, parts, max_tris):
    """the endless order of scenes until the files run out: scene i has the kind i % 5; "parts" takes files with several components, from a list of its own"""
    good = [k for k in files if 0 < tris.get(k, 0) <= max_tris]
    several = [k for k in good if PARTS[0] <= parts.get(k, 1) <= PARTS[1]]
    own = tw.seeded(several, SEED + 1)[:len(several) // 2]
    other = tw.seeded(sorted(set(good) - set(own), key=int), SEED)
    i, pools = 0, {True: iter(own), False: iter(other)}
    while True:
        kind = KINDS[i % len(KINDS)]
        ids = [k for _, k in zip(range(FILES[kind]), pools[kind == "parts"])]
        if len(ids) < FILES[kind]:
            return
        yield {"case": f"{i:04d}-{kind}", "kind": kind, "seed": i, "ids": ids}
        i += 1

def plan(d, out, first, count, max_tris, shard, shards):
    files, meta = tp.file_list(d), os.path.join(d, "geometry_data.csv")
    tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta)
    with open(meta) as f:
        rows = list(csv.DictReader(f))
    tris = {r["file_id"]: int(r["num_faces"] or 0) for r in rows}
    parts = {r["file_id"]: int(r["num_connected_components"] or 1) for r in rows}
    cases = [c for i, c in zip(range(first + count), scenes(files, tris, parts, max_tris)) if i >= first]
    with open(out, "w") as w:
        for c in cases[shard::shards]:
            w.write(json.dumps(c) + "\n")
    print(len(cases), "scenes,", len(cases[shard::shards]), "in this shard")

def fetch(d, cases):
    files = tp.file_list(d)
    ids = sorted({k for c in tw.load_cases(cases) for k in c["ids"]}, key=int)
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k]))), ids))
    print(len(ids), "models fetched")

def what_failed(p):
    """the kind of the exception and the exit code: the text can hold local paths"""
    m = re.search(r"\b[A-Za-z.]*(?:Exception|Error)\b|[Ss]tack overflow|[Oo]ut of memory", p.stderr or "")
    return f"{m.group(0) if m else 'no exception text'}, exit code {p.returncode}"

def last_stage(out):
    """where a scene stopped; the judge itself can be what is slow"""
    if isinstance(out, bytes):      # (Windows gives text)
        out = out.decode(errors="replace")
    s = [l[6:].strip() for l in (out or "").splitlines() if l.startswith("stage ")]
    return "during: " + (s[-1] if s else "start")

def measure(c, d, timeout, tool, plant):
    t = time.time()
    try:
        p = subprocess.run(["dotnet", tool, "scene", c["kind"], str(c["seed"]), str(timeout // 2)] + (["plant"] if plant else []) + [tw.mesh_path(d, k) for k in c["ids"]],
                           capture_output=True, text=True, errors="replace", timeout=timeout)
        got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
        r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "error": what_failed(p) + ", " + last_stage(p.stdout)}
    except subprocess.TimeoutExpired as e:
        r = {"verdict": "timeout", "error": last_stage(e.stdout)}
    r["ids"] = [c["ids"][i] for i in r.pop("files_used", [])] or c["ids"]
    r.update({"case": c["case"], "kind": c["kind"], "wall_s": round(time.time() - t, 1)})
    return r

def run(cases, d, out, timeout, tool, plant):
    done = {r["case"] for r in tw.load_rows([out])} if os.path.exists(out) else set()
    for c in tw.load_cases(cases):
        if c["case"] in done:
            continue
        r = measure(c, d, timeout, tool, plant)
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)

def expected(tris):
    """seconds, registered on the issue: 10 us per input triangle and 0.1 s"""
    return 0.1 + 1e-5 * tris

def scene_verdict(r):
    """the worse of the two rules"""
    v = [x["verdict"] for x in r["runs"]]
    return next(w for w in ("wrong", "exception", "timeout", "refused", "marked", "accepted", "right") if w in v)

def summary(paths):
    rows = list({r["case"]: r for r in tw.load_rows(paths) if "case" in r}.values())
    ok = [r for r in rows if r["verdict"] == "ok"]
    usable, words = [r for r in ok if r["usable"]], ("right", "wrong", "marked", "refused", "timeout", "exception", "accepted")
    print(f"## Partitions of {len(rows)} scenes from random Thingi10K files\n")
    print(f"Without a scene (no usable files): {sum(r['verdict'] == 'no scene' for r in rows)}. No answer at all: {sum(r['verdict'] in ('timeout', 'process failed') for r in rows)}. "
          f"Files that are no solid: {sum(r.get('no_solid', 0) for r in rows)}, accepted all the same: {sum(r.get('no_solid_accepted', 0) for r in rows)}, exception or no answer in 30 s: {sum(r.get('no_solid_failed', 0) for r in rows)}.\n")
    print("A scene counts as the worse of its two rules. Accepted: a result for inputs that are no solids.\n\n| scenes | number | " + " | ".join(words) + " |\n|---|---|" + "---|" * len(words))
    def line(name, part):
        v = [scene_verdict(r) for r in part]
        if v:
            print(f"| {name} | {len(v)} | " + " | ".join(f"{v.count(w)}" for w in words) + " |")
    line("clean inputs", [r for r in usable if r["crossings"] == 0])
    line("inputs that cross themselves", [r for r in usable if r["crossings"] > 0])
    for k in KINDS:
        line(k, [r for r in usable if r["kind"] == k])
    line("not usable after all", [r for r in ok if not r["usable"]])
    line("of the usable: an input partly inside out", [r for r in usable if r.get("inside_out")])
    print(f"\nFiles that are no solid because they are inside out as a whole: {sum(r.get('no_solid_closed', 0) for r in rows)}, named by the partition: {sum(r.get('no_solid_named', 0) for r in rows)}. "
          f"The others are not closed. A region that an input goes round the wrong way is not in any material; the partition must name the input (InsideOutVolumes), else the scene counts as wrong.")
    runs = [(r, x) for r in usable for x in r["runs"] if "s" in x]
    if runs:
        f = sorted(x["s"] / expected(r["tris"]) for r, x in runs)
        s = sorted(x["s"] for _, x in runs)
        q = lambda v, p: v[min(len(v) - 1, int(p * len(v)))]
        print(f"\nTime of a partition: median {q(s, 0.5):.2f} s, 90 % below {q(s, 0.9):.2f} s, largest {s[-1]:.1f} s. Against the expected time (0.1 s + 10 us per input triangle): "
              f"median factor {q(f, 0.5):.1f}, 90 % below {q(f, 0.9):.1f}, largest {f[-1]:.0f}; {sum(x > 10 for x in f)} of {len(f)} above 10.")
        both = sorted(sum(x["s"] for x in r["runs"]) / len(r["runs"]) / r["booleans_s"] for r in usable if r.get("booleans_s") and all("s" in x for x in r["runs"]))
        if both:
            print(f"Against the same materials by single exact booleans: median {q(both, 0.5):.2f} times their time, largest {both[-1]:.1f}.")
        print("\nSlowest: " + ", ".join(f"{r['case']} {x['rule']} {x['s']:.1f} s ({r['tris']} triangles, factor {x['s'] / expected(r['tris']):.0f})" for r, x in sorted(runs, key=lambda y: -y[1]["s"])[:8]))
        place = max((x.get("place", 0) for _, x in runs), default=0)
        drift = max((x.get("drift", 0) for _, x in runs), default=0)
        print(f"Largest distance of a differing material from an input surface: {drift:.1e} diagonals, of a wall from one: {place:.1e}; largest gap of the volume sums: {max((x.get('sum_off', 0) for _, x in runs), default=0):.1e} cubed diagonals.")
        look = [(r, x) for r, x in runs if x["verdict"] == "right" and x.get("volume_off", 0) > 1e-9]
        print(f"Right, but a mesh volume is more than 1e-9 diagonals times its area off the exact one (to be looked at): " + (", ".join(f"{r['case']} {x['rule']} {x['volume_off']:.0e}" for r, x in look) or "none"))
        print(f"Lines without a usable direction: {sum(r.get('lines_lost', 0) for r in usable)} of {sum(r.get('lines', 0) + r.get('lines_lost', 0) for r in usable)}. Scenes where no two inputs meet: {sum(r.get('pairs_first_two' if r['kind'] == 'touch' else 'pairs_between') == 0 for r in usable)}.")
    missed = [(r["case"], x["planted_missed"]) for r in ok for x in r["runs"] if x.get("planted_missed")]
    planted = sum("planted_missed" in x for r in ok for x in r["runs"])
    if planted:
        print(f"Planted faults: in {planted} results, missed in {len(missed)}: {missed}")
    print("\n### Not right\n")
    for r in ok:
        for x in r["runs"]:
            if x["verdict"] != "right":
                print(f"- {r['case']} ({'+'.join(r['ids'])}, {r['tris']} triangles, {x['rule']}): {x['verdict']} {x.get('why', '')} {x.get('bad', '')} {x.get('counts', '')}")
    for r in rows:
        if r["verdict"] != "ok":
            print(f"- {r['case']} ({'+'.join(r['ids'])}): {r['verdict']} {r.get('error', '')}")

def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("dir"); p.add_argument("out")
    for name, default in (("count", 5), ("first", 0), ("max-tris", 100000), ("shard", 0), ("shards", 1)):
        p.add_argument("--" + name, type=int, default=default)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out")
    p.add_argument("--timeout", type=int, default=600); p.add_argument("--tool", default=TOOL); p.add_argument("--plant", action="store_true")
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd in ("plan", "fetch") and not tw.outside_repository(a.dir):
        sys.exit("the directory must be outside the repository (models are never committed)")
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards or a.first < 0 or a.count < 1:
            sys.exit("shard must be in [0, shards), first at least 0, count at least 1")
        os.makedirs(a.dir, exist_ok=True)
        plan(a.dir, a.out, a.first, a.count, a.max_tris, a.shard, a.shards)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool, a.plant)
    else: summary(a.paths)

if __name__ == "__main__":
    main()
