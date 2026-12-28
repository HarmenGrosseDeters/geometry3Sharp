#!/usr/bin/env python3
"""Inside-out inputs of ExactMeshBoolean (#4452): a seeded draw of closed Thingi10K models, as they are and with all or one part turned on purpose.

  inside_out.py run --dll geometry3Sharp.Tests.dll --seed S --count N --skip P --shard K --shards M --out rows.txt
  inside_out.py sum rows.txt...

Models are fetched from huggingface into a temporary folder and deleted after use. Rows hold counts and times, no geometry."""
import argparse, collections, csv, os, random, statistics, subprocess, sys, tempfile, time, urllib.request

BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/"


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
        # every model without an open edge, crossings allowed
        ids = sorted(r["file_id"] for r in csv.DictReader(open(p)) if 100 <= int(float(r["num_faces"] or 0)) <= 100000 and float(r["num_boundary_edges"] or 1) == 0)
        random.Random(a.seed).shuffle(ids)
        jobs = ids[a.skip:a.skip + a.count][a.shard::a.shards]
        if a.shard == 0:                                    # the models that run 52336815491 (1267a370) refused as stored, on top of the draw
            known = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "refused.txt")).read().split()
            jobs = known + [m for m in jobs if m not in known]
        print("draw: seed %d, %d of %d models, %d in this shard" % (a.seed, a.count, len(ids), len(jobs)), flush=True)
        out = open(a.out, "w")
        for m in jobs:
            f = os.path.join(tmp, m + ".stl")
            if not fetch(BASE + "raw_meshes/%s.stl" % m, f):
                out.write("END %s notloaded\n" % m); continue
            try:
                r = subprocess.run(["dotnet", a.dll, "real", f, m], capture_output=True, text=True, timeout=a.timeout)
                text = r.stdout; end = "" if r.returncode == 0 else "exit%d" % r.returncode
            except subprocess.TimeoutExpired as e:
                text = (e.stdout or b"").decode(); end = "timeout"
            os.remove(f)
            out.write("".join(l + "\n" for l in text.splitlines() if l.startswith(("ROW ", "PLANT "))))
            out.write("END %s %s\n" % (m, end or "done")); out.flush()
        if a.shard == 0:
            subprocess.run(["dotnet", a.dll, "time"], stdout=out)


def total(a):
    ends, rows, plant, other, times = collections.Counter(), [], [], collections.Counter(), []
    for p in a.rows:
        for l in open(p):
            f = l.split()
            if f[0] == "END":
                ends[f[2]] += 1
            elif f[0] == "TIME":
                times.append(l.strip())
            elif f[0] == "ROW" and len(f) > 5 and f[5] == "ok":
                d = dict(id=f[1], kind=f[2], op=f[3], t=int(f[4]), line=l.strip())
                for k in ("count", "turned", "lost", "refused", "matters", "is", "dv"):
                    d[k] = f[f.index(k) + 1]
                k = f.index("ms"); d["ms0"], d["ms1"] = float(f[k + 1]), float(f[k + 2])
                rows.append(d)
            elif f[0] == "PLANT" and f[5] == "ok":
                plant.append(dict(what=f[2], op=f[3] + f[4], refused=f[f.index("refused") + 1] != "0", right=f[f.index("is") + 1] == "right", line=l.strip()))
            else:
                other[" ".join(f[:1] + (f[2:3] if len(f) < 6 else f[5:7]))[:60]] += 1
    print("models: %s; other rows: %s" % (dict(ends), dict(other)))
    ids = {r["id"] for r in rows}; U = [r for r in rows if r["kind"] == "body" and r["op"] == "Union"]
    print("as they are: %d results on %d models; models with an inside-out part by the plain count %d, turned parts of negative volume %d" % (len(rows), len(ids), len({r["id"] for r in rows if r["count"] != "0"}), len({r["id"] for r in rows if r["turned"] != "0"})))
    c = collections.Counter(((r["is"] if r["turned"] != "0" else "no part turned"), "refused" if r["refused"] != "0" else "kept", "count>0" if r["count"] != "0" else "count 0") for r in rows)
    for k, n in sorted(c.items()):
        print("  %-16s %-8s %-8s %d" % (k + (n,)))
    for t0, t1 in ((0, 2000), (2000, 20000), (20000, 10 ** 9)):
        S = [r for r in rows if t0 <= r["t"] < t1 and r["matters"] == "False"]
        if S:
            q = sorted(r["ms1"] / max(1e-3, r["ms0"]) for r in S)
            print("time with / without, %d to %d triangles, nothing negative: sum %.4f, median %.4f (%d)" % (t0, t1, sum(r["ms1"] for r in S) / sum(r["ms0"] for r in S), statistics.median(q), len(S)))
        S = [r for r in rows if t0 <= r["t"] < t1 and r["matters"] == "True"]
        if S:
            print("   where the parts are looked at: sum %.4f (%d)" % (sum(r["ms1"] for r in S) / sum(r["ms0"] for r in S), len(S)))
    c = collections.Counter((p["what"], "right" if p["right"] else "WRONG", "refused" if p["refused"] else "kept") for p in plant)
    print("turned on purpose:")
    for k, n in sorted(c.items()):
        print("  %-5s %-6s %-8s %d" % (k + (n,)))
    for l in times:
        print(l)
    for r in rows:
        if r["turned"] != "0" or r["refused"] != "0" or r["count"] != "0":
            print("CASE " + r["line"][:330])
    for p in plant:
        if p["right"] == p["refused"]:
            print("CASE " + p["line"][:330])


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("--dll", required=True); r.add_argument("--seed", type=int, required=True); r.add_argument("--count", type=int, required=True)
    r.add_argument("--skip", type=int, default=0); r.add_argument("--shard", type=int, default=0); r.add_argument("--shards", type=int, default=1)
    r.add_argument("--timeout", type=float, default=240); r.add_argument("--out", required=True)
    s = sub.add_parser("sum"); s.add_argument("rows", nargs="+")
    a = ap.parse_args(); {"run": run, "sum": total}[a.cmd](a)


if __name__ == "__main__":
    main()
