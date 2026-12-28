#!/usr/bin/env python3
"""Open borders of the Remesher (#4590). Run branch only; the sampling is that of the release gate (#2229).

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
    a.add_argument("--screen-minutes", type=float, default=120)
    a.add_argument("--quota", default="", help="kind=number per source over all shards, eg open=30,closed=10; replaces --per-source")
    a.add_argument("--minutes", type=float, default=1e9, help="--ids: no new model after this time, each model gets at most what is left")
    a.add_argument("--write-fresh", type=int, help="write that many unused models per source to ids_end.txt, after ids_place.txt")
    a.add_argument("--ids", help="placement comparison (#4153): a file of 'source id' lines, shard I takes every S-th")
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    if args.write_fresh:
        known = open(os.path.join(HERE, "ids_place.txt")).read()
        seen = set(known.split())
        with open(os.path.join(HERE, "ids_end.txt"), "w") as f:
            f.write(known if known.endswith("\n") else known + "\n")
            for source, pool, _ in sources(d, args.min_tris, args.max_tris):
                for k in [k for k in pool if k not in seen][:args.write_fresh]:
                    f.write(f"{source} {k}\n")
        return
    end = time.time() + args.minutes * 60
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
            if time.time() > end:
                emit({"id": k, "source": source, "not_run": "time"}); continue
            url, ext, weld = table[source](k)
            path = os.path.join(d, "meshes", "model" + ext)
            env = dict(os.environ, G3_WELD="1" if weld else "0")
            try:
                ss.download(url, path, 200_000_000)
            except Exception as e:
                emit({"id": k, "source": source, "not_run": type(e).__name__}); continue
            try:
                p = subprocess.run(dll + ["defaults", path, k], capture_output=True, text=True, timeout=max(60, min(args.timeout, end + 90 - time.time())), env=env)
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
    quota = {k: math.ceil(int(n) / args.shards) for k, n in (q.split("=") for q in args.quota.split(","))} if args.quota else {k: want for k in args.kinds.split(",")}
    kinds = list(quota)
    sizes = {"RR_MIN_TRIS": str(args.min_tris), "RR_MAX_TRIS": str(args.max_tris)}
    for source, pool, where in sources(d, args.min_tris, args.max_tris):
        got = {kind: 0 for kind in kinds}
        tried = 0
        why = {}
        stop = time.time() + args.screen_minutes * 60
        for k in pool[args.shard::args.shards]:
            if all(got[q] >= quota[q] for q in kinds) or time.time() > stop:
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
            if kind not in got or got[kind] >= quota[kind]:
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
