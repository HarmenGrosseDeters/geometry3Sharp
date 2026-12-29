#!/usr/bin/env python3
"""Vertex placement of the Reducer on web models (#4622). Run branch only.

    python3 -I run.py --out DIR --tool PATH.dll --shard I --shards S [--pilot]

The 98 models of run 52428861693 (the four bad ones with three moved copies) and 200 random models no run has used. Downloaded into DIR
(outside the repository) one at a time and deleted. Output: DIR/rows-I.jsonl, numbers and ids only."""
import argparse, csv, json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "thingi-pairs"))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RealDataModulesThingi"))
import thingi_modules as tm
import scanned_sets as ss
tp = tm.tp
SEED = 20261229
BAD = ("06e9b40e", "06274eb4", "095b13bf", "d116b2f1")

def order(ids):
    pool = sorted(ids)
    rng = tp.SplitMix64(SEED)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True)
    a.add_argument("--shard", type=int, default=0); a.add_argument("--shards", type=int, default=1); a.add_argument("--fresh", type=int, default=200)
    a.add_argument("--pilot", action="store_true"); a.add_argument("--minutes", type=float, default=24); a.add_argument("--list", action="store_true")
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    os.makedirs(d, exist_ok=True)
    words = lambda name: open(os.path.join(HERE, name)).read().split()
    known = words("ids_98.txt")
    used = set(known)
    for name in ("used_web.txt", "used_first_run.txt", "ids_place.txt", "ids_end.txt"):
        used |= set(words(name))
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: (int(r["faces"]), r["shard"]) for r in csv.DictReader(f)}
    fresh = order(k for k, v in web.items() if k not in used and 2000 <= v[0] < 1000000)[:args.fresh]
    # (large ones first, dealt out in turn: the shards get about equal work. The known models fill the first shards, so that a miss shows early)
    size = lambda x: (not x[0].startswith(BAD), -web[x[0]][0])
    known, fresh = sorted([(k, "known") for k in known], key=size), sorted([(k, "fresh") for k in fresh], key=size)
    first = max(1, args.shards * 5 // 12)
    todo = known + fresh
    if args.pilot:
        todo = [t for t in todo if t[0].startswith(BAD[0]) or t[0].startswith(BAD[3])] + [t for t in todo if web[t[0]][0] < 60000][:4]
    if args.pilot or args.shards == 1:
        mine = todo[args.shard::args.shards]
    else:
        mine = known[args.shard::first] if args.shard < first else fresh[args.shard - first::args.shards - first]
    if args.list:
        print(args.shard, len(mine), mine[0][1], sum(web[k][0] for k, _ in mine)); return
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
    for k, sample in mine:
        if time.time() > stop:
            emit({"id": k, "sample": sample, "not_run": "time"}); continue
        path = os.path.join(d, "model.glb")
        try:
            ss.download(f"{ss.HF}/glbs/{web[k][1]}/{k}.glb", path, 200_000_000)
        except Exception as e:
            emit({"id": k, "sample": sample, "not_run": type(e).__name__}); continue
        copies = 4 if k.startswith(BAD) else 1
        try:
            p = subprocess.run(dll + ["run", path, k, str(copies)], capture_output=True, text=True, timeout=max(60, stop + 180 - time.time()))
            text, code = p.stdout, p.returncode
        except subprocess.TimeoutExpired as e:
            text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
        for line in text.splitlines():
            if line.startswith("{") and line.endswith("}"):
                emit({"sample": sample, **json.loads(line)})
        if code != 0:
            emit({"id": k, "sample": sample, "failed": code, "error": "" if code == "timeout" else p.stderr.strip().split("\n")[0][:200]})
        os.remove(path)

if __name__ == "__main__":
    main()
