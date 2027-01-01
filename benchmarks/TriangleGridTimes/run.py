#!/usr/bin/env python3
"""Old against new TriangleHashGrid (#4171, PR 4823): separate processes that take turns in one job. Prints ids, times, sizes and hashes only.
run.py OUT_OLD OUT_NEW MODELS GROUP THREADS BUDGET_S"""
import collections, csv, os, shutil, statistics as st, subprocess, sys, time, urllib.request
old, new, models, group, threads, budget = sys.argv[1:7]
LIST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "RealDataModulesThingi", "objaverse_all_shards.csv")
HF = "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8/glbs/"
BIG = "df190a8d50424803add11f30156835c4"
SMALL = ["dad165d903634ef49a5a3a2fdcae4d73", "2954682bf87c46678834a4f30cad058d", "3f3ff54b367b4b8e8cdafc4f58be6ad2", "3f5b6b21f22f4850bc524d8d78066f5d", "36f359ae121e47109ec78b76b4914757"]
GROUPS = {"first-wrap": [(m, "wrapfit", 1) for m in (SMALL[4], SMALL[3])],
          "steady-mix": [(m, o, 11) for o in ("remesh", "wrapfit") for m in (SMALL[0], SMALL[3], SMALL[4])],
          "big-red": [(BIG, "red", 1)], "big-dev": [(BIG, "reddev", 1)], "big-remesh": [(BIG, "remesh3", 1)],
          "small-reduce": [(m, o, 3) for o in ("red", "reddev") for m in SMALL], "steady-red": [(m, "red", 15) for m in SMALL], "steady-dev": [(m, "reddev", 15) for m in SMALL], "steady-remesh": [(m, "remesh", 13) for m in SMALL], "steady-wrap": [(m, "wrapfit", 13) for m in SMALL],
          "try": [(SMALL[3], "red", 2)], "small-other": [(m, o, 3) for o in ("remesh", "wrapfit") for m in SMALL]}
KNOWN = {("canary", "red"): "644560bb778c8913", ("canary", "remesh"): "267c0ebdc672396d", (BIG, "red"): "85cd50fff25faa10", (BIG, "remesh3"): "2cfeb69cb88800b6"}
cases = GROUPS[group]
t0 = time.time()
copy = old.rstrip("/") + "_copy"
shutil.copytree(old, copy, dirs_exist_ok=True)
ARMS = {"old": old, "copy": copy, "new": new, "var": new.replace("out_new", "out_var")}
shard = {r["uid"]: r["shard"] for r in csv.DictReader(open(LIST, encoding="utf-8"))}
os.makedirs(models, exist_ok=True)
for m in sorted({c[0] for c in cases}):
    f = os.path.join(models, m + ".glb")
    for k in range(5):
        try:
            if not os.path.exists(f):
                urllib.request.urlretrieve(HF + shard[m] + "/" + m + ".glb", f + ".part"); os.replace(f + ".part", f)
            break
        except OSError as e:
            print("retry", m[:8], type(e).__name__); time.sleep(5 * (k + 1))
env = dict(os.environ)
if threads != "0": env["DOTNET_PROCESSOR_COUNT"] = threads

def one(arm, m, op, reps):
    r = subprocess.run(["dotnet", os.path.join(ARMS[arm], "ReducerBenchmark.dll"), m if m in ("canary", "-") else os.path.join(models, m + ".glb"), op, str(reps)],
                       capture_output=True, text=True, env=env, timeout=600)
    rows = [dict(x.split("=", 1) for x in l.split() if "=" in x) for l in r.stdout.splitlines() if l.startswith("R ")]
    if r.returncode or len(rows) != reps: sys.exit(f"FAILED {arm} {m[:8]} {op}: {r.returncode} {r.stderr[-500:]}")
    return rows

bad = []
libs = {}
for op in ("red", "remesh"):
    for arm in ("old", "new", "var"):
        x = one(arm, "canary", op, 1)[0]; libs[arm] = x["lib"]
        if x["hash"] != KNOWN[("canary", op)]: bad.append(f"canary {op} {arm} {x['hash']}")
if len(set(libs.values())) != 3: bad.append("same library on both sides")
g = {a: [] for a in ("old", "new")}
for k in range(4):
    for arm in ("old", "new") if k % 2 == 0 else ("new", "old"): g[arm].append(float(one(arm, "-", "grid", 2)[1]["ms"]))
gr = st.median(g["new"]) / st.median(g["old"])
print(f"grid alone: old {st.median(g['old']):.0f} ms, new {st.median(g['new']):.0f} ms, ratio {gr:.3f}; libraries {libs}", flush=True)
if gr > 0.9: bad.append("the known gain of the grid alone does not show")

data = collections.defaultdict(lambda: collections.defaultdict(list)); hashes = collections.defaultdict(set); longest = 0
O4 = ["old", "new", "var", "copy"]; ORDERS = [tuple((O4 if k % 2 == 0 else O4[::-1])[k % 4:] + (O4 if k % 2 == 0 else O4[::-1])[:k % 4]) for k in range(8)]
rounds = 0
while rounds < 30:
    s = time.time()
    if rounds and s - t0 + 1.1 * longest > float(budget): break
    for m, op, reps in cases:
        for arm in ORDERS[rounds % 8]:
            rows = one(arm, m, op, reps)
            d = data[(m, op)]
            d[arm + ".cold"].append(float(rows[0]["ms"])); # (steady groups: .NET has finished compiling: the median of the second half)
            d[arm + ".warm"].append(st.median(float(x["ms"]) for x in rows[reps // 2:]) if reps > 3 else min(float(x["ms"]) for x in rows[1:]) if reps > 1 else float(rows[0]["ms"]))
            d[arm + ".peak"].append(float(rows[-1]["peak"])); d[arm + ".alloc"].append(float(rows[-1]["alloc"]))
            for x in rows: hashes[(m, op)].add(x["hash"])
            print("ROW", rounds, m[:8], op, arm, "cores=" + rows[0]["cores"], "ms=" + "/".join(x["ms"] for x in rows), "peak=" + rows[-1]["peak"], "alloc=" + rows[-1]["alloc"], rows[0]["hash"], flush=True)
    rounds += 1; longest = max(longest, time.time() - s)
for (m, op), d in data.items():
    if len(hashes[(m, op)]) != 1: bad.append(f"hashes differ {m[:8]} {op} {hashes[(m, op)]}")
    k = KNOWN.get((m, op))
    if k and hashes[(m, op)] != {k}: bad.append(f"known hash missed {m[:8]} {op}")
    for kind, side in (("cold", "new"), ("cold", "var"), ("warm", "new"), ("warm", "var")):
        o = [(a + b) / 2 for a, b in zip(d["old." + kind], d["copy." + kind])]
        r = sorted(n / x for n, x in zip(d[side + "." + kind], o)); z = sorted(c / a for c, a in zip(d["copy." + kind], d["old." + kind]))
        print(f"SUM {group} threads={threads} {m[:8]} {op} {kind} {side} rounds={len(r)} old={st.median(o):.0f}ms new={st.median(d[side + '.' + kind]):.0f}ms "
              f"{side}/old={st.median(r):.3f} [{r[0]:.3f}..{r[-1]:.3f}] noise={st.median(z):.3f} [{z[0]:.3f}..{z[-1]:.3f}] "
              f"peak={st.median(d['old.peak'] + d['copy.peak']):.0f}->{st.median(d[side + '.peak']):.0f}MB alloc={d['old.alloc'][0]:.0f}->{d[side + '.alloc'][0]:.0f}MB")
print("CANARY " + ("FAIL " + "; ".join(bad) if bad else "PASS"))
sys.exit(1 if bad else 0)
