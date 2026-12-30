#!/usr/bin/env python3
"""Reducer.PatchMode on fresh web models (#2229). Run branch only.

    python3 -I run.py --out DIR --tool PATH.dll --meshopt TOOL --shard I --shards S --per-class N

Models no run of the Remesher and Reducer has used, by size class, in a seeded order. They are downloaded into DIR (outside the repository) one at a time and
deleted. Speed runs in a process of its own that may use 1, 2 or all cores (taskset). Output: DIR/rows-I.jsonl, numbers and ids only."""
import argparse, csv, json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "thingi-pairs"))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RealDataModulesThingi"))
import thingi_modules as tm
import scanned_sets as ss
tp = tm.tp
SEED = 20261228
CLASSES = [(2000, 8000), (8000, 34000), (34000, 64000), (64000, 125000), (125000, 250000), (250000, 500000), (500000, 1000000)]

def order(ids):
    pool = sorted(ids)
    rng = tp.SplitMix64(SEED)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True); a.add_argument("--meshopt")
    a.add_argument("--shard", type=int, default=0); a.add_argument("--shards", type=int, default=1); a.add_argument("--per-class", type=int, default=1)
    a.add_argument("--skip", type=int, default=0, help="models per class an earlier run has taken")
    a.add_argument("--first", type=int, default=0); a.add_argument("--count", type=int, default=40)
    a.add_argument("--orders", type=int, default=3); a.add_argument("--minutes", type=float, default=22); a.add_argument("--list", action="store_true")
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    os.makedirs(d, exist_ok=True)
    used = set()
    for name in ("used_web.txt", "used_first_run.txt", "ids_place.txt"):
        used |= set(open(os.path.join(HERE, name)).read().split())
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: (int(r["faces"]), r["shard"]) for r in csv.DictReader(f) if r["uid"] not in used}
    todo = []
    for lo, hi in CLASSES:
        pool = order(k for k, v in web.items() if lo <= v[0] < hi)
        if args.list:
            print(lo, hi, len(pool), pool[args.skip:args.skip + args.per_class])
    if args.list:
        return
    lines = [l.split() for l in open(os.path.join(HERE, "ids_large.txt"))][args.first:args.first + args.count]
    where = {k: (f"{tp.BASE}/resolve/main/raw_meshes/{k}", ".stl") if source == "thingi" else (f"{ss.HF}/glbs/{web[k][1]}/{k}.glb", ".glb") for source, k in lines}
    todo = [k for _, k in lines]
    out = open(os.path.join(d, f"rows-{args.shard}.jsonl"), "w")
    def emit(row):
        out.write(json.dumps(row) + "\n"); out.flush()
        print("row| " + json.dumps(row), flush=True)
    dll = ["dotnet", args.tool]
    c = subprocess.run(dll + ["canary"], capture_output=True, text=True, timeout=300)
    emit({"canary": c.stdout.strip()[-300:], "exit": c.returncode, "shard": args.shard})
    if c.returncode != 0:
        sys.exit("canary wrong: the run is invalid")
    stop = time.time() + args.minutes * 60
    cores = os.cpu_count()
    each = -(-len(todo) // args.shards)        # (neighbours in the list: one model of each source)
    for k in todo[args.shard * each:(args.shard + 1) * each]:
        if time.time() > stop:
            emit({"id": k, "not_run": "time"}); continue
        path = os.path.join(d, "model" + where[k][1])
        try:
            ss.download(where[k][0], path, 200_000_000)
        except Exception as e:
            emit({"id": k, "not_run": type(e).__name__}); continue
        steps = [(["taskset", "-c", "0"], ["speed", path, k]), (["taskset", "-c", f"0-{min(2, cores) - 1}"], ["speed", path, k]), ([], ["speed", path, k])]
        steps += [([], ["memory", path, k, mode, "0.25"]) for mode in ("off", "on")]
        steps += [([], ["quality", path, k, str(args.orders)] + ([args.meshopt, d] if args.meshopt else []))]
        for pre, what in steps:
            try:
                p = subprocess.run(pre + dll + what, capture_output=True, text=True, timeout=max(60, min(1200, stop + 240 - time.time())))
                text, code = p.stdout, p.returncode
            except subprocess.TimeoutExpired as e:
                text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
            for line in text.splitlines():
                if line.startswith("{"):
                    emit(json.loads(line))
            if code != 0:
                emit({"id": k, "failed": what[0], "exit": code, "error": "" if code == "timeout" else p.stderr.strip().split("\n")[0][:200]})
        os.remove(path)

if __name__ == "__main__":
    main()
