# The lost-surface mark on real files (#3248), measured by Program.cs (LostSurfaceRun). The models are fetched into a
# directory outside the repository and never committed; the rows hold ids, shares, counts and times only, and are also printed as "row| <json>".
#
#   python3 -I lost_surface.py plan <cases.jsonl> --set thingi|web|both [--count N] [--first ROW] [--max-tris T] [--shard I --shards K]
#           thingi: the self-intersecting models of Thingi10K up to T triangles, in the order of thingi_fidelity.py (seed 20261211)
#           web: demos/PrintPrep/data/web_random_order.csv from row ROW on (1-based, default 1201: no earlier test of #3248 has read those rows)
#           both: N of each, alternating (the list of the registered check of the mark)
#           the canaries come first in every shard
#   python3 -I lost_surface.py fetch <dir> <cases.jsonl>
#   python3 -I lost_surface.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool LostSurfaceRun.dll]     one process per case, resumes
#   python3 -I lost_surface.py summary <file>...     rows files or logs with "row| " lines; exit code 1 if a canary is missing or wrong
import argparse, csv, json, math, os, statistics, subprocess, sys, time, urllib.error, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RepairFidelityThingi"))
import thingi_fidelity as tf
tp = tf.tp

WEB = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
WEB_LIST = os.path.join(ROOT, "demos", "PrintPrep", "data", "web_random_order.csv")
CANARIES = ["canary-wall", "canary-soup", "canary-tube"]
ARMS = ["def", "grid"]


def plan(out, which, count, first, max_tris, shard, shards):
    if which == "both":
        pool = [c for pair in zip(models("thingi", count, first, max_tris), models("web", count, first, max_tris)) for c in pair]
    else:
        pool = models(which, count, first, max_tris)
    for n, c in enumerate(pool):     # (the place in the whole list: the registered count goes by it, also where the list ran in parts)
        c["n"] = n
    cases = [{"case": c, "set": "canary", "id": c, "n": -1} for c in CANARIES] + pool[shard::shards]
    with open(out, "w") as f:
        for c in cases:
            f.write(json.dumps(c) + "\n")
    print(len(cases) - len(CANARIES), "models and", len(CANARIES), "canaries")


def models(which, count, first, max_tris):
    if which == "thingi":
        tris = {k: n for k, n, _ in tp.read_selfint()}
        return [{"case": k, "set": which, "id": k} for k in tf.seeded([k for k in tris if tris[k] <= max_tris], tf.SEED)[:count]]
    with open(WEB_LIST, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return [{"case": r["file_id"][:8], "set": which, "id": r["file_id"], "path": r["path"]} for r in rows[first - 1:first - 1 + count]]


def web_file(d, c):
    return os.path.join(d, "web", c["id"] + ".glb")


def fetch(d, cases):
    if not tf.outside_repository(d):
        sys.exit("fetch: use a directory outside the repository (models are never committed)")
    todo = tf.load_cases(cases)
    os.makedirs(os.path.join(d, "web"), exist_ok=True)
    thingi = [c["id"] for c in todo if c["set"] == "thingi"]
    if thingi:
        files = tp.file_list(d)
        for k in thingi:
            tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k])))
    missing = 0
    for c in todo:
        if c["set"] != "web" or os.path.exists(web_file(d, c)):
            continue
        for attempt in range(6):
            try:
                urllib.request.urlretrieve(WEB + c["path"], web_file(d, c) + ".part")
                os.replace(web_file(d, c) + ".part", web_file(d, c))
                break
            except urllib.error.HTTPError as e:
                if e.code != 429:
                    break
                time.sleep(int(e.headers.get("Retry-After") or 120))     # (the server allows 500 requests in 5 minutes)
        missing += not os.path.exists(web_file(d, c))
        time.sleep(1.5)
    print(len(todo) - len(CANARIES), "models,", missing, "not fetched")


def run(cases, d, out, timeout, tool):
    done = {r["case"] for r in tf.load_rows([out])} if os.path.exists(out) else set()
    for c in tf.load_cases(cases):
        if c["case"] in done:
            continue
        t0 = time.time()
        try:
            what = c["case"] if c["set"] == "canary" else tf.mesh_path(d, c["id"]) if c["set"] == "thingi" else web_file(d, c)
            if c["set"] == "web" and not os.path.exists(what):
                raise FileNotFoundError()
            p = subprocess.run(["dotnet", tool, what], capture_output=True, text=True, timeout=timeout)
            got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
            r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "returncode": p.returncode}
        except FileNotFoundError:
            r = {"verdict": "not fetched"}
        except subprocess.TimeoutExpired as e:
            err = e.stderr.decode("utf-8", "replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
            r = {"verdict": "timeout", "timeout_s": timeout, "arms_done": err.count("arm_done")}
        r.update({"case": c["case"], "id": c["id"], "n": c["n"], "set": c["set"], "wall_s": round(time.time() - t0, 1)})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)


def judged(row, arm):
    """None: the winding number of the file does not decide; else is the result right (volume and parts, not the surface)?"""
    a = row[arm]
    if not a["apply"] or a.get("agree") is None or row["decided"] < (0.98 if row["closed"] else 0.8):
        return None
    return a["agree"] >= 0.99 and a["parts_lost"] == 0


def upper(k, n):
    """the one-sided 95 % upper bound of a rate, k of n (exact binomial)"""
    if n == 0 or k == n:
        return 1.0
    lo, hi = k / n, 1.0
    for _ in range(60):
        p = (lo + hi) / 2
        if sum(math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log1p(-p)) for i in range(k + 1)) > 0.05:
            lo = p
        else:
            hi = p
    return hi


def canaries_ok(rows):
    """every canary is there, and every row of them is right (a list that ran in parts has them in each part)"""
    found = [r for r in rows if r["set"] == "canary"]
    return {r["case"] for r in found} == set(CANARIES) and all(r["verdict"] == "done" and canary_ok(r) for r in found)


def canary_ok(r):
    d, g = r["def"], r["grid"]
    if r["case"] == "canary-wall":
        return d["path"] == "PassThrough" and not d["marked"] and g["path"] == "Solidify" and g["marked"] and g["parts_lost"] == 1 and lost(r, "grid")
    if r["case"] == "canary-soup":
        return d["path"] == "Solidify" and not d["marked"] and d["vis_lost"] > 0.01 and not lost(r, "def")
    # (#3413; whether Apply() is true is not asked: a repair that refuses the loss instead is right too)
    return d["marked"] and 0.45 < d["share"] < 0.55 and d["vis_lost_out"] > 0.3


LOST = 0.02     # (twice LostSurfaceMarkShare: the mark is a share of all surface at fixed samples, the judge of the visible one at random points)


def lost(row, arm):
    """a real loss, by the judge alone: more than 2 % of the visible surface is gone, or a closed part"""
    a = row[arm]
    return (a.get("vis_lost_out") or 0) > LOST or a.get("parts_lost", 0) > 0


def nothing_gone(row):
    a = row["def"]
    return (a.get("vis_lost_out") or 0) <= LOST / 2 and a.get("parts_lost", 0) == 0


def summary(paths):
    rows = sorted(tf.load_rows(paths), key=lambda r: r["n"])
    ok = canaries_ok(rows)
    print("Canaries:", "as expected" if ok else "**WRONG OR MISSING, the run is invalid**")
    # (the registered bar: false marks of the default repair among the first 60 right results in the order of the list, both sets together)
    first = [r["def"]["marked"] for r in rows if r["set"] != "canary" and r["verdict"] == "done" and judged(r, "def")][:60]
    print(f"Default repair, first {len(first)} right results: {sum(first)} marked, at most {upper(sum(first), len(first)):.1%} (95 %)")
    # (a right volume can come with surface that is really gone, eg an open sheet: such a mark says something true)
    told = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and r["def"]["marked"]]
    print(f"Default repair, all marked successful results: {len(told)}, with nothing gone (at most 1 % of the visible surface, no part): {sum(nothing_gone(r) for r in told)}")
    share = [r["def"]["ms_lost_surface"] / max(1, r["def"]["ms"]) for r in rows if r["set"] != "canary" and r["verdict"] == "done" and "ms_lost_surface" in r["def"]]
    if share:
        print(f"Time of the mark in the repair with it: median {statistics.median(share):.0%}, largest {max(share):.0%}")
    # (the other half of the question: what a caller of the default repair would not be told. All successful results, judged by volume or not)
    gone = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and lost(r, "def")]
    print(f"Default repair, successful results that lost surface or a part: {len(gone)}, not marked: {sum(not r['def']['marked'] for r in gone)}")
    near = [r for r in rows if r["set"] != "canary" and r["verdict"] == "done" and r["def"]["apply"] and not lost(r, "def") and (r["def"].get("vis_lost_out") or 0) > LOST / 2]
    print(f"Between 1 % and 2 % of the visible surface gone: {len(near)}, not marked: {sum(not r['def']['marked'] for r in near)}")
    for r in gone + near:
        if not r["def"]["marked"]:
            print(f"- not marked: {r['case']} ({r['set']}), share {r['def']['share']}, visible and gone {r['def']['vis_lost_out']}, parts lost {r['def']['parts_lost']}, agreement {r['def']['agree']}")
    for which in ("thingi", "web"):
        rs = [r for r in rows if r["set"] == which]
        if not rs:
            continue
        verdicts = {v: sum(r["verdict"] == v for r in rs) for v in sorted({r["verdict"] for r in rs})}
        done = [r for r in rs if r["verdict"] == "done"]
        print(f"\n### {which}: {len(rs)} models, {verdicts}\n")
        print("| Files | Arm | Right results | marked | at most (95 %) | Wrong results | marked | Not judged, successful | marked | Apply() false |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for closed in (True, False):
            part = [r for r in done if r["closed"] == closed]
            for arm in ARMS:
                j = [(judged(r, arm), r[arm]) for r in part]
                right = [a for g, a in j if g is True]
                wrong = [a for g, a in j if g is False]
                open_ = [a for g, a in j if g is None and a["apply"]]
                m = lambda l: sum(a["marked"] for a in l)
                print(f"| {'closed' if closed else 'open'} | {arm} | {len(right)} | {m(right)} | {upper(m(right), len(right)):.1%} | {len(wrong)} | {m(wrong)} | {len(open_)} | {m(open_)} | {sum(not a['apply'] for _, a in j)} |")
        for arm in ARMS:
            for r in done:
                if judged(r, arm) and r[arm]["marked"]:
                    print(f"- marked although right: {r['case']} {arm}, share {r[arm]['share']}, agreement {r[arm]['agree']}, visible lost {r[arm]['vis_lost']}")
        slow = sorted(done, key=lambda r: -r["def"].get("ms_lost_surface", 0))[:3]
        print("- slowest mark (ms):", [(r["case"], r["def"].get("ms_lost_surface", 0), r["def"]["ms"]) for r in slow])
    return ok


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--set", required=True, choices=("thingi", "web", "both")); p.add_argument("--count", type=int, default=5)
    p.add_argument("--first", type=int, default=1201); p.add_argument("--max-tris", type=int, default=200000); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--timeout", type=int, default=600)
    p.add_argument("--tool", default=os.path.join(HERE, "bin", "Release", "net10.0", "LostSurfaceRun.dll"))
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+")
    a = ap.parse_args()
    if a.cmd == "plan": plan(a.out, a.set, a.count, a.first, a.max_tris, a.shard, a.shards)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool)
    elif not summary(a.paths): sys.exit(1)


if __name__ == "__main__":
    main()
