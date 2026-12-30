#!/usr/bin/env python3
"""Runs the test with a known answer for the check of repair results (#3248): damage, repair, true answer, both versions of the check.

  run.py DATA_DIR ROWS.jsonl OLD_DRIVER.dll     DATA_DIR/models.txt and DATA_DIR/g/<id>.g3ar: intact models (Program.cs `intact`), kept outside the repository
  run.py --table ROWS.jsonl

OLD_DRIVER: the driver of MeshAutoRepairThingi built on an older library, because today's repair makes too few errors on planted damage to test anything.
"""
import json
import os
import subprocess
import sys
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
THINGI = os.path.join(os.path.dirname(HERE), "MeshAutoRepairThingi")
sys.path.insert(0, THINGI)
import judge_bounds as jb
import judge_open as jo

TOOL = ["dotnet", os.path.join(HERE, "bin", "Release", "net10.0", "RepairKnownAnswer.dll")]
NEW = os.path.join(THINGI, "bin", "Release", "net10.0", "MeshAutoRepairThingi.dll")
KINDS = ("none", "rims", "rims_turned", "turned", "twice", "twice_shifted", "crossing", "far_small", "hollow_rims", "hollow_unclear")
SIZES = (0.01, 0.02, 0.04, 0.08)
PLACE = 0.02


def call(args, limit=300):
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=limit)
    except subprocess.TimeoutExpired:
        return None
    return p.stdout.strip() if p.returncode == 0 else None


def truth_class(t):
    if max(t["lost"], t["added"], t["space"]) >= PLACE:
        return "WRONG"
    return "good" if max(t["lost"], t["added"], t["space"]) == 0 else "small"


def judge(name, kind, arm, made, good, res, log):
    row = {"name": name, "kind": kind, "arm": arm}
    t = call(TOOL + ["truth", good, res])
    if t is None:
        row["error"] = "no truth"
    else:
        row["truth"] = json.loads(t)
        row["class"] = truth_class(row["truth"])
        try:
            row["open"] = jo.measure(made, res)
            row["first"], row["first_why"] = jo.verdict(row["open"])
            row["bounds"], faults = jb.measure(made, res, sound=True)
            row["second"], row["second_why"] = jb.verdict(row["bounds"], faults)
        except (subprocess.CalledProcessError, ValueError) as e:
            row["error"] = type(e).__name__
    log(row)


def run(data, rows, old):
    ids = open(os.path.join(data, "models.txt")).read().split()
    work = os.path.join(data, "w")
    os.makedirs(work, exist_ok=True)
    done = {(r["name"], r["arm"]) for r in map(json.loads, open(rows))} if os.path.exists(rows) else set()
    out = open(rows, "a")

    def log(r):
        out.write(json.dumps(r) + "\n")
        out.flush()

    def one(job):
        n, kind = job
        i = ids[n % len(ids)]
        name = f"{i}-{kind}" if not kind.startswith("scope") else kind
        base = os.path.join(work, name)
        made, good = base + ".in", base + ".good"
        if not os.path.exists(good):
            m = call(TOOL + ["make", kind, str(1000 + n), os.path.join(data, "g", i + ".g3ar"), os.path.join(data, "g", ids[(n + 1) % len(ids)] + ".g3ar"), made, good])
            if m is None or "truth sound" not in m:
                if (name, "beta") not in done:
                    log({"name": name, "kind": kind, "arm": "beta", "error": "not made: " + str(m)})
                return
        for arm, driver in (("beta", NEW), ("old", old)):
            if (name, arm) in done:
                continue
            res = f"{base}.{arm}"
            a = call(["dotnet", driver, "repair", made, "robust", res])
            a = json.loads(a.splitlines()[-1]) if a else {"apply_ok": False}
            if not a.get("apply_ok"):
                log({"name": name, "kind": kind, "arm": arm, "class": "refused"})
            else:
                judge(name, kind, arm, made, good, res, log)
        # faults made by hand in the true shape; the check sees the file with the cut
        faults = [("bite", s) for s in SIZES] + [("bump", s) for s in SIZES] if kind == "rims" else [("filled", 0)] if kind == "hollow_rims" else [("body_lost", 0)] if kind == "far_small" else []
        for f, s in faults:
            arm = f"{f}{s:g}" if s else f
            if (name, arm) in done:
                continue
            res = f"{base}.{arm}"
            m = call(TOOL + ["fault", f, str(s), str(2000 + n), good, res])
            if m is None or "sound" not in m:
                log({"name": name, "kind": kind, "arm": arm, "error": "not made: " + str(m)})
            else:
                judge(name, kind, arm, made, good, res, log)

    jobs = [(n, k) for k in KINDS for n in range(len(ids))] + [(0, "scope100"), (0, "scope500")]
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(one, jobs))


def table(rows):
    R = {(r["name"], r["arm"]): r for r in map(json.loads, open(rows))}.values()
    print(len(R), "results;", Counter(r.get("class", "error") for r in R))
    for version in ("first", "second"):
        print("\n" + version)
        c = defaultdict(Counter)
        for r in R:
            if version in r and r["kind"] != "hollow_unclear":
                c[r["class"]][r[version]] += 1
        for k, v in c.items():
            print(f"  {k:6}", dict(v))
    print("\nby kind: truth, then first / second")
    by = defaultdict(Counter)
    for r in R:
        arm = r["arm"] if r["arm"] in ("beta", "old") else "made fault"
        by[(r["arm"].rstrip("0123456789.") if arm == "made fault" else r["kind"], arm, r["arm"] if arm == "made fault" else "")][(r.get("class", "error"), r.get("first", "-"), r.get("second", "-"))] += 1
    for k in sorted(by):
        print(" ", *k, "|", ", ".join(f"{n} {a}: {b} / {d}" for (a, b, d), n in sorted(by[k].items())))


if __name__ == "__main__":
    table(sys.argv[2]) if sys.argv[1] == "--table" else run(*sys.argv[1:4])
