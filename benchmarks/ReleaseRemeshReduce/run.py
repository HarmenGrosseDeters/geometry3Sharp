#!/usr/bin/env python3
"""Release gate for Remesher and Reducer (#2229, comment 8077620718). Run branch only.

    python3 -I run.py --out DIR --tool PATH.dll --shard I --shards S --per-source N

Per source (Thingi10K, Objaverse web models) the unused candidates are put in a seeded order; shard I walks the candidates I, I+S, ... and runs the first
ceil(N/S) that are clean as read. Models are downloaded into DIR (outside the repository) one at a time and deleted. Output: DIR/rows-I.jsonl."""
import argparse, csv, json, math, os, subprocess, sys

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

def sources(d):
    files = tp.file_list(d)
    clean = {k for k, _ in tp.read_clean()}
    used = words("used_thingi.txt")
    thingi = order(k for k in files if k not in clean and k not in used)
    used_web = words("used_web.txt")
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: r["shard"] for r in csv.DictReader(f) if r["uid"] not in used_web and int(r["faces"]) <= 150000}
    return [("thingi", thingi, lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
            ("web", order(web), lambda k: (f"{ss.HF}/glbs/{web[k]}/{k}.glb", ".glb", True))]

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True)
    a.add_argument("--shard", type=int, default=0); a.add_argument("--shards", type=int, default=1); a.add_argument("--per-source", type=int, default=50)
    a.add_argument("--timeout", type=int, default=900)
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
    for source, pool, where in sources(d):
        got = tried = 0
        why = {}
        for k in pool[args.shard::args.shards]:
            if got >= want:
                break
            tried += 1
            url, ext, weld = where(k)
            path = os.path.join(d, "meshes", "model" + ext)
            env = dict(os.environ, G3_WELD="1" if weld else "0")
            try:
                if os.path.exists(path):
                    os.remove(path)
                ss.download(url, path, 40_000_000)
                s = subprocess.run(dll + ["screen", path], capture_output=True, text=True, timeout=120, env=env).stdout.strip()
            except Exception as e:
                s = "no " + type(e).__name__
            if not s.startswith("clean"):
                key = s[:30] or "no crash"
                why[key] = why.get(key, 0) + 1
                continue
            got += 1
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
                    emit(dict(r, source=source))
            for op in started:
                emit({"id": k, "op": op, "source": source, "verdict": "timeout" if code == "timeout" else "crash", "exit": code})
            os.remove(path)
        emit({"source": source, "shard": args.shard, "screened": tried, "run": got, "not_clean_or_unreadable": why})

if __name__ == "__main__":
    main()
