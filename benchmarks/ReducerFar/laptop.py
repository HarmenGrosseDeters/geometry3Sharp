#!/usr/bin/env python3
"""The 200 fresh web models of #4644 on one machine: the Reducer's queue with and without the new order in flat areas. Runs on Windows and Linux.

    python laptop.py --out DIR --dotnet DOTNET --tool PATH.dll [--jobs 4] [--smoke] [--limit N]

--smoke: the built-in canary, then model dc554290, whose results are known from run 52534643892, and two more small models. Without it: all 200, first
the canary. Stopped (Ctrl+C) and started again it goes on with the models that are missing. Models lie in DIR/models one at a time per job and are deleted.
DIR/rows.jsonl holds ids and numbers only: no geometry, no paths, no names."""
import argparse, csv, json, os, shutil, subprocess, sys, threading, time

import run as r         # (the same list of models as the run on GitHub)
ss, tm = r.ss, r.tm

def fresh_list():
    words = lambda name: open(os.path.join(r.HERE, name)).read().split()
    used = set()
    for name in ("ids_98.txt", "used_web.txt", "used_first_run.txt", "ids_place.txt", "ids_end.txt"):
        used |= set(words(name))
    with open(ss.WEB_LIST, newline="", encoding="utf-8") as f:
        web = {x["uid"]: (int(x["faces"]), x["shard"]) for x in csv.DictReader(f)}
    fresh = r.order(k for k, v in web.items() if k not in used and 2000 <= v[0] < 1000000)[:200]
    return web, sorted(fresh, key=lambda k: -web[k][0])

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--out", required=True); a.add_argument("--tool", required=True); a.add_argument("--dotnet", default="dotnet")
    a.add_argument("--jobs", type=int, default=4); a.add_argument("--memory", type=float, default=10, help="GB for all jobs together"); a.add_argument("--smoke", action="store_true"); a.add_argument("--limit", type=int, default=200)
    args = a.parse_args()
    d = os.path.realpath(args.out)
    if not tm.outside_repository(d):
        sys.exit("--out must be outside the repository")
    models = os.path.join(d, "models")
    shutil.rmtree(models, ignore_errors=True)       # (left by a stopped run; this folder is this script's own)
    os.makedirs(models)
    rows = os.path.join(d, "smoke.jsonl" if args.smoke else "rows.jsonl")
    if args.smoke and os.path.exists(rows):
        os.remove(rows)
    done = set()
    if os.path.exists(rows):
        with open(rows, encoding="ascii") as f:
            lines = [l for l in f if l.endswith("\n")]
        done = {x["id"] for x in map(json.loads, lines) if x.get("op") == "done"}
        with open(rows, "w", encoding="ascii", newline="\n") as f:      # (rows of a model that was cut off are dropped: it runs again)
            f.writelines(l for l in lines if "canary" in l or json.loads(l).get("id") in done)
    out, lock = open(rows, "a", encoding="ascii", newline="\n"), threading.Lock()
    def emit(new):
        with lock:
            for x in new:
                out.write(json.dumps(x) + "\n")
            out.flush()
    tool = [args.dotnet, args.tool]
    c = subprocess.run(tool + ["canary"], capture_output=True, text=True, timeout=600)
    emit([{"canary": c.stdout.strip()[-300:], "exit": c.returncode}])
    if c.returncode != 0:
        sys.exit("STOPPED: canary wrong, the run is invalid")
    web, todo = fresh_list()
    known = next(k for k in web if k.startswith("dc554290"))
    todo = [known] + todo[-2:] if args.smoke else todo[:args.limit]
    left = [k for k in todo if k not in done]
    print(f"{len(todo) - len(left)} of {len(todo)} models done before", flush=True)
    begin, count, stop = time.time(), [0], threading.Event()
    running = set()
    def one(k):
        path = os.path.join(models, k + ".glb")
        new = []
        try:
            ss.download(f"{ss.HF}/glbs/{web[k][1]}/{k}.glb", path, 200_000_000)
        except Exception as e:
            new.append({"id": k, "sample": "fresh", "not_run": type(e).__name__})
        else:
            p = subprocess.Popen(tool + ["run", path, k, "0"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            running.add(p)
            if stop.is_set():
                p.kill()
            try:
                text, _ = p.communicate(timeout=1500)
                code = p.returncode
            except subprocess.TimeoutExpired:
                p.kill(); text, _ = p.communicate(); code = "timeout"
            running.discard(p)
            new += [{"sample": "fresh", **json.loads(l)} for l in text.splitlines() if l.startswith("{") and l.endswith("}")]
            if code != 0:
                new.append({"id": k, "sample": "fresh", "failed": code})
        if os.path.exists(path):
            os.remove(path)
        if stop.is_set():
            return
        # (a failed download runs again at the next start)
        emit(new + ([] if any("not_run" in x for x in new) else [{"id": k, "op": "done"}]))
        with lock:
            count[0] += 1
            m = (time.time() - begin) / 60
            print(f"{count[0]} of {len(left)} models, {m:.0f} min", flush=True)
    # (a model of a million triangles took 5.7 GB: a job starts only if its share fits; the largest one that does goes first)
    need = lambda k: min(args.memory, 0.6 + 5.5e-6 * web[k][0])
    waiting, active = list(left), {}
    try:
        while waiting or active:
            for k in [k for k, t in active.items() if not t.is_alive()]:
                del active[k]
            free = args.memory - sum(map(need, active))
            k = next((k for k in waiting if need(k) <= free + 1e-9), None) if len(active) < args.jobs else None
            if k is None:
                time.sleep(0.2)
                continue
            waiting.remove(k)
            active[k] = threading.Thread(target=one, args=(k,))
            active[k].start()
    except KeyboardInterrupt:
        stop.set()
        for p in list(running):
            p.kill()
        print("STOPPED. Start the same block again to go on.", flush=True)
        for t in active.values():
            t.join()
    out.close()
    shutil.rmtree(models, ignore_errors=True)
    if stop.is_set():
        sys.exit(3)
    if args.smoke:
        check(rows, known)
    else:
        with open(rows, encoding="ascii") as f:
            n = len({x["id"] for x in map(json.loads, f) if x.get("op") == "done"})
        print(f"{n} of {len(todo)} models have rows")
        if n < len(todo):
            sys.exit(4)

def check(rows, known):
    with open(rows, encoding="ascii") as f:
        got = {(x["arm"], x["ratio"]): x for x in map(json.loads, f) if x.get("op") == "reduce" and x["id"] == known}
    with open(os.path.join(r.HERE, "dc554290_known.json"), encoding="ascii") as f:
        want = json.load(f)
    bad = []
    for w in want:
        g = got.get((w["arm"], w["ratio"]))
        if g is None or any(g[k] != w[k] for k in ("out", "crossings", "check", "defects")) or any(abs(g[k] - w[k]) > 1e-3 * abs(w[k]) + 1e-9 for k in ("estimate", "largest")):
            bad.append((w["arm"], w["ratio"]))
    if bad:
        sys.exit(f"STOPPED: dc554290 differs from the run on GitHub at {bad}")
    print("smoke test right: canary and dc554290 as on GitHub")

if __name__ == "__main__":
    main()
