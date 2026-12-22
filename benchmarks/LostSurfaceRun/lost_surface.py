# The lost-surface mark and the recovery of lost surface on real files (#3248), measured by Program.cs (LostSurfaceRun). The models are fetched into a
# directory outside the repository and never committed; the rows hold ids, shares, counts and times only, and are also printed as "row| <json>".
#
#   python3 -I lost_surface.py plan <cases.jsonl> --set thingi|web [--count N] [--first ROW] [--max-tris T] [--shard I --shards K]
#           thingi: the self-intersecting models of Thingi10K up to T triangles, in the order of thingi_fidelity.py (seed 20261211)
#           web: demos/PrintPrep/data/web_random_order.csv from row ROW on (1-based, default 1201: no earlier test of #3248 has read those rows)
#           both canaries come first in every shard
#   python3 -I lost_surface.py fetch <dir> <cases.jsonl>
#   python3 -I lost_surface.py run <cases.jsonl> <dir> <out.jsonl> [--timeout S] [--tool LostSurfaceRun.dll]     one process per case, resumes
#   python3 -I lost_surface.py summary <file>...     rows files or logs with "row| " lines; exit code 1 if a canary is missing or wrong
import argparse, csv, json, math, os, subprocess, sys, time, urllib.error, urllib.request
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "RepairFidelityThingi"))
import thingi_fidelity as tf
tp = tf.tp

WEB = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
WEB_LIST = os.path.join(ROOT, "demos", "PrintPrep", "data", "web_random_order.csv")
CANARIES = ["canary-wall", "canary-soup"]
ARMS = ["def", "grid", "rec"]


def plan(out, which, count, first, max_tris, shard, shards):
    if which == "thingi":
        tris = {k: n for k, n, _ in tp.read_selfint()}
        pool = [{"case": k, "set": which, "id": k} for k in tf.seeded([k for k in tris if tris[k] <= max_tris], tf.SEED)[:count]]
    else:
        with open(WEB_LIST, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        pool = [{"case": r["file_id"][:8], "set": which, "id": r["file_id"], "path": r["path"]} for r in rows[first - 1:first - 1 + count]]
    cases = [{"case": c, "set": "canary"} for c in CANARIES] + pool[shard::shards]
    with open(out, "w") as f:
        for c in cases:
            f.write(json.dumps(c) + "\n")
    print(len(cases) - len(CANARIES), "models and", len(CANARIES), "canaries")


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
        r.update({"case": c["case"], "set": c["set"], "wall_s": round(time.time() - t0, 1)})
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)


def judged(row, arm):
    """None: the winding number of the file does not decide; else is the result right (volume and parts, not the surface)?"""
    a = row[arm]
    if not a["apply"] or a.get("agree") is None or row["decided"] < (0.98 if row["closed"] else 0.8):
        return None
    return a["agree"] >= 0.99 and a["parts_lost"] == 0


def worse(off, on):
    if off["apply"] != on["apply"]:
        return off["apply"]
    if not on["apply"]:
        return False
    drop = off["agree"] - on["agree"] if off.get("agree") is not None and on.get("agree") is not None else 0
    return on["vis_lost"] - off["vis_lost"] > 0.01 or on["invented"] - off["invented"] > 0.05 or drop > 0.05 or on["parts_lost"] > off["parts_lost"]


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
    by = {r["case"]: r for r in rows if r["set"] == "canary"}
    if set(by) != set(CANARIES) or any(r["verdict"] != "done" for r in by.values()):
        return False
    w, s = by["canary-wall"], by["canary-soup"]
    return (w["def"]["path"] == "PassThrough" and not w["def"]["marked"] and w["grid"]["path"] == "Solidify" and w["grid"]["marked"] and w["grid"]["parts_lost"] == 1
            and s["def"]["path"] == "Solidify" and s["rec"]["recovered"] and s["rec"]["path"] == "ExactResolve" and s["rec"]["vis_lost"] == 0 and s["def"]["vis_lost"] > 0.01)


def summary(paths):
    rows = tf.load_rows(paths)
    ok = canaries_ok(rows)
    print("Canaries:", "as expected" if ok else "**WRONG OR MISSING, the run is invalid**")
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
        taken = [r for r in done if r["rec"]["recovered"]]
        bad = [r for r in done if worse(r["def"], r["rec"])]
        better = [r for r in taken if r["def"]["vis_lost"] - r["rec"]["vis_lost"] > 0.01 and r not in bad]
        print(f"\nRecovered: {len(taken)}, better {len(better)}, worse {len(bad)} (at most {upper(len([r for r in bad if r in taken]), len(taken)):.1%} of the recovered, 95 %); still marked {sum(r['rec']['marked'] for r in taken)}, of the worse ones {sum(r['rec']['marked'] for r in bad)}")
        for r in taken:
            print(f"- {r['case']}: visible lost {r['def']['vis_lost']} -> {r['rec']['vis_lost']}, invented {r['def']['invented']} -> {r['rec']['invented']}, agreement {r['def']['agree']} -> {r['rec']['agree']} (decided {r['decided']}){' WORSE' if r in bad else ''}")
        for arm in ARMS:
            for r in done:
                if judged(r, arm) and r[arm]["marked"]:
                    print(f"- marked although right: {r['case']} {arm}, share {r[arm]['share']}, agreement {r[arm]['agree']}, visible lost {r[arm]['vis_lost']}")
        slow = sorted(done, key=lambda r: -r["def"].get("ms_lost_surface", 0))[:3]
        print("- slowest mark (ms):", [(r["case"], r["def"].get("ms_lost_surface", 0), r["def"]["ms"]) for r in slow], "slowest recovery:", [(r["case"], r["rec"].get("ms_recover", 0), r["rec"]["ms"]) for r in sorted(done, key=lambda r: -r["rec"].get("ms_recover", 0))[:3]])
    return ok


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--set", required=True, choices=("thingi", "web")); p.add_argument("--count", type=int, default=5)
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
