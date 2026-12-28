#!/usr/bin/env python3
"""Crossed contact edges of real models (#3379): a seeded draw of Thingi10K models, each against copies of itself that touch it, without and with the cure.

  contact_edges.py run --dll geometry3Sharp.Tests.dll --seed S --count N --shard K --shards M --each E --out rows.tsv
  contact_edges.py sum rows.tsv...

Models are fetched from huggingface into a temporary folder and deleted after use. Rows hold counts and times, no geometry."""
import argparse, collections, csv, os, random, statistics, subprocess, sys, tempfile, time, urllib.request

BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/"
COLS = "kind place op touches clean0 clean1 same init left0 left1 silent judge ms0 ms1 triangles drift".split()


def fetch(url, path):
    for k in range(4):
        try:
            urllib.request.urlretrieve(url, path)
            return True
        except Exception as e:                              # a network fault is retried, then counted as "not loaded"
            last = e; time.sleep(3 * 2 ** k)
    print("fetch failed: %s %s" % (os.path.basename(path), last), file=sys.stderr)
    return False


def run(a):
    if a.shard == 0:
        c = subprocess.run(["dotnet", a.dll, "canary"], capture_output=True, text=True); print(c.stdout.strip())
        if c.returncode:
            sys.exit(3)
    with tempfile.TemporaryDirectory() as tmp:
        p = os.path.join(tmp, "meta.csv")
        if not fetch(BASE + "metadata/geometry_data.csv", p):
            sys.exit("no metadata")
        # closed models without defects, as their metadata say: the inputs of a Boolean of solids
        ids = sorted(r["file_id"] for r in csv.DictReader(open(p)) if 100 <= int(float(r["num_faces"] or 0)) <= a.max_faces and float(r["num_self_intersections"] or 1) == 0
                     and float(r["num_boundary_edges"] or 1) == 0 and r["solid"] == "1")
        random.Random(a.seed).shuffle(ids)
        jobs = ids[a.skip:a.skip + a.count][a.shard::a.shards]
        print("draw: seed %d, %d of %d models, %d in this shard" % (a.seed, a.count, len(ids), len(jobs)), flush=True)
        out = open(a.out, "w")
        for m in jobs:
            f = os.path.join(tmp, m + ".stl"); t0 = time.time(); rows = []
            if fetch(BASE + "raw_meshes/%s.stl" % m, f):
                try:
                    r = subprocess.run(["dotnet", a.dll, "model", f, m, str(a.each)], capture_output=True, text=True, timeout=a.timeout)
                    text = r.stdout; end = "" if r.returncode == 0 else "exit %d" % r.returncode
                except subprocess.TimeoutExpired as e:
                    text = (e.stdout or b"").decode(); end = "timeout"
                rows = [l[4:] for l in text.splitlines() if l.startswith("ROW ")]
                end = end or next((l[4:] for l in text.splitlines() if l.startswith("END ")), "no end")
                os.remove(f)
            else:
                end = "not loaded"
            for r in rows:
                out.write(m + " " + r + "\n")
            out.write("#model %s %.0f %d %s\n" % (m, time.time() - t0, len(rows), end)); out.flush()


def total(a):
    rows, models, none = [], [], 0
    for p in a.rows:
        for l in open(p):
            f = l.split()
            if f[0] == "#model":
                models.append((f[1], " ".join(f[4:])))
            elif f[4] == "none":
                none += 1
            else:
                rows.append(dict(zip(["id"] + COLS, f)))
    n = lambda F: sum(1 for r in rows if F(r))
    print("models %d (%s)" % (len(models), ", ".join("%s %d" % x for x in collections.Counter(e for _, e in models).most_common())))
    print("results %d on %d models, no result %d; touching itself along an edge %d" % (len(rows), len({r["id"] for r in rows}), none, n(lambda r: r["touches"] == "1")))
    print("crossed after rounding %d; left crossed without the cure %d, with it %d" % (n(lambda r: r["init"] != "0"), n(lambda r: r["left0"] != "0"), n(lambda r: r["left1"] != "0")))
    print("clean without the cure %d, with it %d; clean before and not the same bits %d; lost %d" % (n(lambda r: r["clean0"] == "1"), n(lambda r: r["clean1"] == "1"),
          n(lambda r: r["clean0"] == "1" and r["same"] == "0"), n(lambda r: r["clean0"] == "1" and r["clean1"] == "0")))
    print("changed %d, judged: %s; called clean but crossed %d" % (n(lambda r: r["same"] == "0"), dict(collections.Counter(r["judge"] for r in rows if r["same"] == "0")), n(lambda r: r["silent"] != "0")))
    for name, F in (("all", lambda r: True), ("touching", lambda r: r["touches"] == "1")):
        S = [r for r in rows if F(r) and r["same"] == "1"]
        if S:
            q = sorted(float(r["ms1"]) / max(0.001, float(r["ms0"])) for r in S)
            print("time with / without, same results, %s: sum %.4f, median %.4f, 5 to 95 %% %.3f to %.3f (%d)" % (name, sum(float(r["ms1"]) for r in S) / sum(float(r["ms0"]) for r in S), statistics.median(q), q[len(q) // 20], q[len(q) * 19 // 20], len(S)))
    for r in rows:
        if r["left0"] != "0" or r["left1"] != "0" or r["same"] == "0" or r["silent"] != "0":
            print("  CASE " + " ".join("%s=%s" % kv for kv in r.items()))


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("--dll", required=True); r.add_argument("--seed", type=int, required=True); r.add_argument("--count", type=int, required=True)
    r.add_argument("--skip", type=int, default=0); r.add_argument("--shard", type=int, default=0); r.add_argument("--shards", type=int, default=1); r.add_argument("--each", type=int, default=2)
    r.add_argument("--max-faces", type=int, default=20000); r.add_argument("--timeout", type=float, default=600); r.add_argument("--out", required=True)
    s = sub.add_parser("sum"); s.add_argument("rows", nargs="+")
    a = ap.parse_args(); {"run": run, "sum": total}[a.cmd](a)


if __name__ == "__main__":
    main()
