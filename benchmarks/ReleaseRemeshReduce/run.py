#!/usr/bin/env python3
"""Release gate for Remesher and Reducer (#2229, comment 8077620718). Run branch only.

    python3 -I run.py --out DIR --tool PATH.dll --shard I --shards S --per-source N

Per source (Thingi10K, Objaverse web models) the unused candidates are put in a seeded order; shard I walks the candidates I, I+S, ... and runs the first
ceil(N/S) that are clean as read. Models are downloaded into DIR (outside the repository) one at a time and deleted. Output: DIR/rows-I.jsonl."""
import argparse, csv, json, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "thingi-pairs"))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RealDataModulesThingi"))
import thingi_modules as tm
import scanned_sets as ss
tp = tm.tp
SEED = 20261226

def order(ids):
    pool = sorted(ids)
    rng = tp.SplitMix64(SEED)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def words(name):
    with open(os.path.join(HERE, name)) as f:
        return set(f.read().split())

def sources(d, min_faces, max_faces):
    files = tp.file_list(d)
    clean = {k for k, _ in tp.read_clean()}
    used = words("used_thingi.txt") | words("used_first_run.txt")
    thingi = order(k for k in files if k not in clean and k not in used)
    used_web = words("used_web.txt") | words("used_first_run.txt")
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: r["shard"] for r in csv.DictReader(f) if r["uid"] not in used_web and min_faces <= int(r["faces"]) <= max_faces}
    return [("thingi", thingi, lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
            ("web", order(web), lambda k: (f"{ss.HF}/glbs/{web[k]}/{k}.glb", ".glb", True))]

def sources_all(d):
    """as sources(), but every model has its address, used or not"""
    files = tp.file_list(d)
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: r["shard"] for r in csv.DictReader(f)}
    return [("thingi", None, lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
            ("web", None, lambda k: (f"{ss.HF}/glbs/{web[k]}/{k}.glb", ".glb", True))]

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True)
    a.add_argument("--shard", type=int, default=0); a.add_argument("--shards", type=int, default=1); a.add_argument("--per-source", type=int, default=50)
    a.add_argument("--timeout", type=int, default=900)
    a.add_argument("--min-tris", type=int, default=0); a.add_argument("--max-tris", type=int, default=150000)
    a.add_argument("--kinds", default="closed", help="closed, or closed,open: the quota per source and shard is for each")
    a.add_argument("--screen-minutes", type=int, default=120)
    a.add_argument("--ids", help="placement comparison (#4153): a file of 'source id' lines, shard I takes every S-th")
    a.add_argument("--fresh", type=int, default=0, help="fresh models per group for the test of #4153")
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    out = open(os.path.join(d, f"rows-{args.shard}.jsonl"), "w")
    def emit(row):
        out.write(json.dumps(row) + "\n"); out.flush()
        print("row| " + json.dumps(row), flush=True)
    dll = ["dotnet", args.tool]
    canary = subprocess.run(dll + ["canary"], capture_output=True, text=True, timeout=600)
    emit({"canary": canary.stdout.strip()[-500:], "exit": canary.returncode, "shard": args.shard})
    if canary.returncode != 0:
        sys.exit("canary wrong: the run is invalid")
    want = math.ceil(args.per_source / args.shards)
    if args.ids:
        wanted = [l.split() for l in open(args.ids) if l.strip()]
        table = {source: where for source, _, where in sources_all(d)}
        for source, k in wanted[args.shard::args.shards]:
            url, ext, weld = table[source](k)
            path = os.path.join(d, "meshes", "model" + ext)
            env = dict(os.environ, G3_WELD="1" if weld else "0")
            ss.download(url, path, 200_000_000)
            try:
                p = subprocess.run(dll + ["place", path, k], capture_output=True, text=True, timeout=args.timeout, env=env)
                text, code = p.stdout, p.returncode
            except subprocess.TimeoutExpired as e:
                text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
            started = []
            for line in text.splitlines():
                if line.startswith("{"):
                    r = json.loads(line)
                    if "start" in r:
                        started.append(r["op"])
                    else:
                        started.remove(r["op"])
                        emit(dict(r, source=source))
            for op in started:
                emit({"id": k, "op": op, "source": source, "verdict": "timeout" if code == "timeout" else "crash", "exit": code})
            os.remove(path)
        return
    if args.fresh:
        # fresh models (#4153): none of ids_place.txt. Group thin: Thingi10K models of the clean list with 28 to 3,000 triangles and a mean wall
        # (twice the volume over the area) under 2 % of the diagonal; group any: every other model of the clean list; group web: unused web models that are clean and closed as read
        global SEED
        SEED = 20261229
        files = tp.file_list(d)
        tris = dict(tp.read_clean())
        order_all = [k for k in order(tris) if tris[k] <= 60000 and k in files]
        taken = set(words("ids_place.txt"))
        with open(ss.WEB_LIST, newline="") as f:
            used_web = words("used_web.txt") | words("used_first_run.txt") | taken
            web = {r["uid"]: r["shard"] for r in csv.DictReader(f) if r["uid"] not in used_web and 28 <= int(r["faces"]) <= 60000}
        any_ids = order_all[:args.fresh]
        groups = [("known", ["74151"], lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
                  ("thin", [k for k in order_all[args.fresh:] if 28 <= tris[k] <= 3000], lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
                  ("any", any_ids, lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
                  ("web", order(web), lambda k: (f"{ss.HF}/glbs/{web[k]}/{k}.glb", ".glb", True))]
        quota = math.ceil(args.fresh / args.shards)
        for group, pool, where in groups:
            got = tried = 0
            why = {}
            for k in pool[args.shard::args.shards]:
                if got >= quota:
                    break
                tried += 1
                url, ext, weld = where(k)
                path = os.path.join(d, "meshes", "model" + ext)
                env = dict(os.environ, G3_WELD="1" if weld else "0", RR_MAX_TRIS="60000", RR_MIN_TRIS="28")
                try:
                    if os.path.exists(path):
                        os.remove(path)
                    ss.download(url, path, 200_000_000)
                    s = subprocess.run(dll + ["screen", path], capture_output=True, text=True, timeout=600, env=env).stdout.split()
                except Exception as e:
                    s = ["no", type(e).__name__]
                ok = s[:2] == ["clean", "closed"] and (group != "thin" or float(s[3]) < 0.02)
                if not ok:
                    key = "not thin" if s[:1] == ["clean"] and s[1] == "closed" else " ".join(s)[:40]
                    why[key] = why.get(key, 0) + 1
                    continue
                got += 1
                try:
                    p = subprocess.run(dll + ["place", path, k], capture_output=True, text=True, timeout=args.timeout, env=env)
                    text, code = p.stdout, p.returncode
                except subprocess.TimeoutExpired as e:
                    text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
                started = []
                for line in text.splitlines():
                    if line.startswith("{"):
                        r = json.loads(line)
                        if "start" in r:
                            started.append(r["op"])
                        else:
                            started.remove(r["op"])
                            emit(dict(r, group=group, wall=float(s[3])))
                for op in started:
                    emit({"id": k, "op": op, "group": group, "verdict": "timeout" if code == "timeout" else "crash", "exit": code})
                os.remove(path)
            emit({"summary": group, "shard": args.shard, "tried": tried, "taken": got, "wanted": quota, "why_not": why})
        return
    kinds = args.kinds.split(",")
    sizes = {"RR_MIN_TRIS": str(args.min_tris), "RR_MAX_TRIS": str(args.max_tris)}
    for source, pool, where in sources(d, args.min_tris, args.max_tris):
        got = {kind: 0 for kind in kinds}
        tried = 0
        why = {}
        stop = time.time() + args.screen_minutes * 60
        for k in pool[args.shard::args.shards]:
            if min(got.values()) >= want or time.time() > stop:
                break
            tried += 1
            url, ext, weld = where(k)
            path = os.path.join(d, "meshes", "model" + ext)
            env = dict(os.environ, G3_WELD="1" if weld else "0", **sizes)
            try:
                if os.path.exists(path):
                    os.remove(path)
                ss.download(url, path, 200_000_000)
                s = subprocess.run(dll + ["screen", path], capture_output=True, text=True, timeout=600, env=env).stdout.strip()
            except Exception as e:
                s = "no " + type(e).__name__
            kind = s.split()[1] if s.startswith("clean") else ""
            if kind not in got or got[kind] >= want:
                key = (s[:30] if not kind else "not wanted: " + kind) or "no crash"
                why[key] = why.get(key, 0) + 1
                continue
            got[kind] += 1
            try:
                p = subprocess.run(dll + ["run", path, k], capture_output=True, text=True, timeout=args.timeout, env=env)
                text, code = p.stdout, p.returncode
            except subprocess.TimeoutExpired as e:
                text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
            started = []
            for line in text.splitlines():
                if not line.startswith("{"):
                    continue
                r = json.loads(line)
                if "start" in r:
                    started.append(r["op"])
                else:
                    started.remove(r["op"])
                    emit(dict(r, source=source, kind=kind))
            for op in started:
                emit({"id": k, "op": op, "source": source, "kind": kind, "verdict": "timeout" if code == "timeout" else "crash", "exit": code})
            os.remove(path)
        emit({"source": source, "shard": args.shard, "screened": tried, "run": got, "not_taken": why})

if __name__ == "__main__":
    main()
