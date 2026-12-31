#!/usr/bin/env python3
"""Remesher and Reducer of two library versions on the same models (#4520). Run branch only.

    python3 -I run.py --out DIR --tool old=A.dll --tool new=B.dll --ids ids_place.txt --shard I --shards S

Models are downloaded into DIR (outside the repository) one at a time and deleted. Output: DIR/rows-NAME-I.jsonl."""
import argparse, csv, json, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "thingi-pairs"))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RealDataModulesThingi"))
import thingi_modules as tm
import scanned_sets as ss
tp = tm.tp

def sources_all(d):
    """per source, the address of every model"""
    files = tp.file_list(d)
    with open(ss.WEB_LIST, newline="") as f:
        web = {r["uid"]: r["shard"] for r in csv.DictReader(f)}
    return [("thingi", None, lambda k: (f"{tp.BASE}/resolve/main/{files[k]}", os.path.splitext(files[k])[1], False)),
            ("web", None, lambda k: (f"{ss.HF}/glbs/{web[k]}/{k}.glb", ".glb", True))]

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True, action="append", help="name=path.dll, once per library")
    a.add_argument("--shard", type=int, default=0); a.add_argument("--shards", type=int, default=1)
    a.add_argument("--timeout", type=int, default=900)
    a.add_argument("--ids", required=True, help="a file of 'source id' lines, shard I takes every S-th")
    a.add_argument("--command", default="defaults", help="defaults, or probe (missed counts)")
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    tools = dict(t.split("=", 1) for t in args.tool)      # name=path.dll
    outs = {v: open(os.path.join(d, f"rows-{v}-{args.shard}.jsonl"), "w") for v in tools}
    def emit(v, row):
        outs[v].write(json.dumps(row) + "\n"); outs[v].flush()
        print(f"row| {v} " + json.dumps(row), flush=True)
    for v, dll in tools.items():
        canary = subprocess.run(["dotnet", dll, "canary"], capture_output=True, text=True, timeout=600)
        print(canary.stderr, flush=True)
        emit(v, {"canary": canary.stdout.strip()[-500:], "exit": canary.returncode, "shard": args.shard})
        if canary.returncode != 0:
            sys.exit("canary wrong: the run is invalid")
    wanted = [l.split() for l in open(args.ids) if l.strip()]
    table = {source: where for source, _, where in sources_all(d)}
    for i, (source, k) in enumerate(wanted[args.shard::args.shards]):
        url, ext, weld = table[source](k)
        path = os.path.join(d, "meshes", "model" + ext)
        env = dict(os.environ, G3_WELD="1" if weld else "0")
        ss.download(url, path, 200_000_000)
        # the two libraries take turns in going first
        for v in (list(tools) if i % 2 == 0 else list(tools)[::-1]):
            try:
                p = subprocess.run(["dotnet", tools[v], args.command, path, k], capture_output=True, text=True, timeout=args.timeout, env=env)
                text, code = p.stdout, p.returncode
            except subprocess.TimeoutExpired as e:
                text, code = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""), "timeout"
            started, rows = [], 0
            for line in text.splitlines():
                if line.startswith("{"):
                    r = json.loads(line)
                    if "start" in r:
                        started.append(r["op"])
                    else:
                        started.remove(r["op"])
                        rows += 1
                        emit(v, dict(r, source=source))
            for op in started:
                emit(v, {"id": k, "op": op, "source": source, "verdict": "timeout" if code == "timeout" else "crash", "exit": code})
            if not rows and not started and args.command == "defaults":
                emit(v, {"id": k, "op": "load", "source": source, "verdict": "no_rows", "exit": code})
        os.remove(path)


if __name__ == "__main__":
    main()
