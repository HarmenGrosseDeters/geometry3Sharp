#!/usr/bin/env python3
"""Today's repair against "the exact solid, else one marked wrap" on many files (#3248; branch only, not for merging). One script for GitHub runners and for a Windows machine.

  wide_two.py run     cases.csv rows.jsonl --data DIR --judge JUDGE [--shard 0 --shards 1] [--jobs 1] [--minutes 22] [--first 0 --files 0]
  wide_two.py summary rows*.jsonl [--planned N --shards N]

cases.csv: source,id,path. Both versions run in one process each, from the same library, in an order that changes from file to file. A row holds public ids, counts, shares, times, answers and
hashes of the results: no geometry, no path. A file is deleted after its row. The answers of judge_bounds.py are: wrong, inside (the inside was filled or emptied), undecided, right.
"""
import argparse
import csv
import ctypes
import hashlib
import json
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import judge_bounds as jb
import random_rates as rr
import run_autorepair as ra

MODES = ("robust", "two")
OPTION = "robust_option"      # third arm: today's repair with the public option WrapInput = SurfaceFilesAndFailures
REPAIR_S, JUDGE_S, SAME_S, LID, NESTED_TRIS = 240.0, 120.0, 60.0, 0.001, 60000
GROUPS = ("none", "overlaps", "small_holes", "large_hole", "turned_small", "turned", "unknown")     # (#4098 comment 8117083461)
KEEP = ("path", "marks", "reason", "peak_mb", "two_answers", "kept_exact", "emptied", "lids", "emptied_with_lids", "front_hidden", "phases", "out_tris", "added", "thin", "added_ms")
WRITE = threading.Lock()


def group(d):
    """the damage of the file, measured before any repair"""
    if not d or "dmg_largest_lid" not in d:
        return "unknown"
    small = d["dmg_largest_lid"] <= LID
    if d["dmg_turned_edges"] > 0:
        return "turned_small" if small else "turned"
    if d["dmg_open_edges"] == 0:
        return "overlaps" if d["dmg_crossings"] else "none"
    return "small_holes" if small else "large_hole"


def repair(src, mode, td):
    out = os.path.join(td, f"out_{mode}.g3ar")
    if os.path.exists(out):
        os.remove(out)
    d, wall, late, crashed, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "repair", src, mode, out], REPAIR_S)
    d = d if isinstance(d, dict) else {}
    r = {"state": "timeout" if late else "crash" if crashed or "apply_ok" not in d else "ok" if d["apply_ok"] else "refused", "ms": round(d.get("elapsed_ms") or wall)}
    r.update({k: d[k] for k in KEEP if d.get(k) not in (None, "")})
    if r["state"] == "crash":
        r["error"] = str(d.get("exception") or d.get("crash") or "no answer").split(":")[0]     # (the type only)
    if os.path.exists(out) and not late:
        with open(out, "rb") as f:
            r["sha"] = hashlib.sha256(f.read()).hexdigest()[:16]
    return r, out


def judge(src, out, seconds):
    """the answer of the check and its numbers; a result that is no sound solid is wrong whatever its shape"""
    q, ms, late, crashed, _ = ra._run_subprocess_json([ra.JUDGE_BIN, out, out], seconds)
    if late or crashed or not q:
        return {"answer": "not judged", "why": ["soundness: time" if late else "soundness: failed"], "judge_ms": round(ms)}
    faults = {k: q[k] for k in jb.SOUND if q.get(k)}
    b, ms2, late, crashed, _ = ra._run_subprocess_json([ra.JUDGE_BIN, "--bounds", src, out], seconds)
    r = {"faults": faults, "judge_ms": round(ms + ms2), "volume": q.get("out_signed_volume")}
    if faults:
        r["answer"], r["why"] = jb.verdict(None, faults)
    elif late or crashed or not b:
        r["answer"], r["why"] = "not judged", ["shape: time" if late else "shape: failed"]
    else:
        r["answer"], r["why"] = jb.verdict(b)
    if b:
        r["numbers"] = {k: v for k, v in b.items() if k != "where"}
    return r


def both(src, td, key):
    """both versions of one file, each judged; equal results are judged once"""
    first = int(hashlib.sha256(key.encode()).hexdigest(), 16) % 2
    row, outs = {"first": MODES[first]}, {}
    for m in (MODES[first], MODES[1 - first]):
        row[m], outs[m] = repair(src, m, td)
    a, b = row["robust"], row["two"]
    row["same"] = all(a.get(k) == b.get(k) for k in ("state", "marks", "sha")) and a["state"] in ("ok", "refused")
    if a["state"] == "ok":
        a.update(judge(src, outs["robust"], SAME_S if row["same"] else JUDGE_S))
    if b["state"] == "ok":
        b.update({k: a[k] for k in ("answer", "why", "faults", "judge_ms", "volume", "numbers") if k in a} if row["same"] else judge(src, outs["two"], JUDGE_S))
    return row


NEXT, GATE = [0.0], threading.Lock()


def fetch(url, dst):
    """at most four downloads start per second over all workers, and a request to slow down (429) holds all of them back"""
    for attempt in range(8):
        with GATE:
            time.sleep(max(0.0, NEXT[0] - time.monotonic()))
            NEXT[0] = time.monotonic() + 0.25
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(dst, "wb") as w:
                shutil.copyfileobj(r, w)
            return True
        except urllib.error.HTTPError as e:
            if e.code in (404, 410):
                return False
            wait = e.headers.get("Retry-After", "") if e.headers else ""
            wait = min(int(wait), 300) if wait.isdigit() else 20 * (attempt + 1)
            if e.code == 429:
                NEXT[0] = max(NEXT[0], time.monotonic() + wait)
            else:
                time.sleep(5)
        except OSError:
            time.sleep(5 * (attempt + 1))
    return False


def free_gb():
    """free memory on Windows: a new file waits while it is short"""
    if os.name != "nt":
        return 99.0

    class Status(ctypes.Structure):
        _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(n, ctypes.c_ulonglong) for n in "tp ap tf af tv av ae".split()]
    s = Status()
    s.length = ctypes.sizeof(s)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s))
    return s.ap / 2 ** 30


def cups(path):
    """two open boxes that cross: today's repair answers with its grid, which closes them; the wrap leaves them open, which the second version takes for an emptied solid and refuses"""
    v, t = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1)
    w, u = ra._make_box_verts_tris(0.5, 0.5, 0.2, 1.5, 1.5, 1)
    keep = [[x for x in f if not all(q[i][2] == 1 for i in x)] for q, f in ((v, t), (w, u))]
    ra.write_g3ar(path, *ra._merge_meshes(v, keep[0], w, keep[1]))


def torn_cube(path):
    """a unit cube, 3 by 3 squares a side, with 19 of its 108 triangles away: the wrap of the file goes in, and the second version has to answer with a closed, marked cube (the simplified wrap has volume 0.997)"""
    v, t, ix = [], [], {}
    def at(p):
        if p not in ix:
            ix[p] = len(v)
            v.append([c / 3 for c in p])
        return ix[p]
    for d in range(3):
        for s in (0, 3):
            for a in range(3):
                for b in range(3):
                    q = []
                    for x, y in ((a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1)):
                        p = [0, 0, 0]
                        p[d], p[(d + 1) % 3], p[(d + 2) % 3] = s, x, y
                        q.append(at(tuple(p)))
                    if s == 0:
                        q.reverse()
                    t += [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
    ra.write_g3ar(path, v, [f for i, f in enumerate(t) if i * 7 % 40 >= 7])


def canary(td):
    src, one = os.path.join(td, "in.g3ar"), os.path.join(td, "one.g3ar")
    rr.write_canary(src)
    r = both(src, td, "boxes")
    good = r["same"] and all(r[m]["state"] == "ok" and r[m].get("marks") == "None" and r[m]["answer"] == "right" and abs(r[m]["volume"] - 1.5) < 1e-9 for m in MODES)
    good = good and r["robust"]["two_answers"] is False and r["two"]["two_answers"] is True
    box = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1)
    ra.write_g3ar(src, *ra._merge_meshes(*box, *ra._make_box_verts_tris(3, 0, 0, 4, 1, 1)))
    ra.write_g3ar(one, *box)
    lost = judge(src, one, 60)["answer"]
    cups(src)
    c = both(src, td, "cups")
    differ = (not c["same"] and c["robust"].get("path") == "Solidify" and "solidify" in c["robust"]["phases"] and c["robust"].get("answer") == "wrong"
              and c["two"]["state"] == "refused" and c["two"]["emptied"] > 0.9 and "surface.wrap" in c["two"]["phases"] and "solidify" not in c["two"]["phases"])
    torn_cube(src)
    k = both(src, td, "torn")
    ra.write_g3ar(src, *ra._merge_meshes(*box, *ra._make_box_verts_tris(0.05, 0.05, 0.05, 0.95, 0.95, 0.95)))      # (both outward: a hollow or a body in a body?)
    n = nested(src, td, "nested")
    print("canary nested", json.dumps(n), flush=True)
    if "skipped" in n or any(n[m]["state"] != "refused" or not n[m]["reason"].startswith("nesting ambiguous") for m in MODES):
        return False
    o, _ = repair(src, OPTION, td)      # (the option wraps what today's repair refuses, and has no question about an inner shell: it fills this one)
    print("canary option", json.dumps(o), flush=True)
    if o["state"] != "ok" or "ThickenedSurface" not in o["marks"] or o["two_answers"]:
        return False
    whole = k["two"]["state"] == "ok" and "OpenSpaceFilled" in k["two"]["marks"] and 0.99 < (k["two"].get("volume") or 0) < 1.05 and k["two"]["lids"] > 0
    print("canary", json.dumps({"boxes": r, "lost": lost, "cups": c, "torn": k}), flush=True)
    return bool(good and lost == "wrong" and differ and whole)


def nested(src, td, key):
    """a file whose first answer can be a refusal for an unclear hollow: today's repair alone, and both versions where it refuses (every other answer without a mark is the same in both)"""
    a, _ = repair(src, "robust", td)
    return both(src, td, key) if a["state"] == "refused" else {"skipped": a["state"], "ms": a["ms"]}


def one_file(c, data, td, only_nested=False, only_added=False):
    row = {"id": c["id"], "source": c["source"], "place": c.get("place")}
    f, src = os.path.join(data, os.path.basename(c["path"])), os.path.join(td, "in.g3ar")
    try:
        if not fetch(rr.BASES[c["source"]] + c["path"], f):
            return {**row, "state": "not_fetched"}
        load, _, late, crashed, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "load", f, "none", src], 120)
        state = "load_timeout" if late else "load_failed" if crashed or not load or not load.get("load_ok") else "no_triangles" if load["tris"] == 0 else ""
        if state:
            return {**row, "state": state}
        damage, _, late, crashed, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "damage", src], 60)
        damage = damage if damage and not late and not crashed else {}
        if only_nested:
            head = {**row, "tris": load["tris"], "group": group(damage), "dmg_parts": damage.get("dmg_parts"), "dmg_inward": damage.get("dmg_inward")}
            if (damage.get("dmg_parts") or 0) < 2 or load["tris"] > NESTED_TRIS:
                return {**head, "state": "one part" if load["tris"] <= NESTED_TRIS else "large"}
            n = nested(src, td, c["id"])
            return {**head, "state": "not refused" if "skipped" in n else "", **n}
        if only_added:
            r, out = repair(src, "robust", td)
            if r["state"] == "ok":
                r.update(judge(src, out, SAME_S))
            return {**row, "state": "", "tris": load["tris"], "group": group(damage), "robust": r}
        three = both(src, td, c["id"])
        o, out = repair(src, OPTION, td)
        if os.path.exists(out):
            os.remove(out)
        return {**row, "state": "", "tris": load["tris"], "group": group(damage), **damage, **three, "option": o}
    finally:
        if os.path.exists(f):
            os.remove(f)


def read_rows(paths):
    rows, canaries = {}, []
    for p in paths:
        if os.path.exists(p):
            with open(p, encoding="utf-8") as f:
                for x in f:
                    x = x[x.index("row| ") + 5:] if "row| " in x else x
                    try:
                        r = json.loads(x)
                    except ValueError:
                        continue        # (a line cut off by a stop)
                    if r.get("canary") is not None:
                        canaries.append(r)
                    elif "id" in r and (r["id"] not in rows or rows[r["id"]]["state"] in ("not_started", "not_fetched")):
                        rows[r["id"]] = r
    return canaries, rows


def run(a):
    data = os.path.abspath(a.data)
    if os.path.commonpath([data, ra.REPO_ROOT]) == ra.REPO_ROOT:
        sys.exit("--data must be outside the repository")
    os.makedirs(data, exist_ok=True)
    ra.JUDGE_BIN = os.path.abspath(a.judge)
    if os.name == "nt":
        os.environ.setdefault("DOTNET_GCHeapHardLimit", "0x100000000")     # (4 GB for one repair, both versions alike)
    with open(a.cases, newline="", encoding="utf-8") as f:
        cases = [dict(c, place=i) for i, c in enumerate(csv.DictReader(f))]
    cases = cases[a.first:a.first + a.files if a.files else None][a.shard::a.shards]
    done = read_rows([a.rows])[1]
    start = time.monotonic()

    def emit(row):
        with WRITE:
            with open(a.rows, "a", encoding="utf-8") as w:
                w.write(json.dumps(row) + "\n")
            if a.jobs == 1 or not row.get("state") or row["state"] in ("not_started", "not_fetched"):
                print("row|", json.dumps(row), flush=True)
    with tempfile.TemporaryDirectory(prefix="g3c_", dir=data) as td:
        ok = canary(td)
    commit = subprocess.run(["git", "-C", ra.REPO_ROOT, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    emit({"canary": ok, "shard": a.shard, "commit": commit})
    if not ok:
        sys.exit("CANARY FAILED: the run is invalid")
    todo, count = queue.Queue(), [0]
    for c in cases:
        if c["id"] not in done or done[c["id"]]["state"] in ("not_started", "not_fetched"):
            todo.put(c)
    print(f"{len(done)} files done before, {todo.qsize()} to do, {a.jobs} at once, new ones are started for {a.minutes} min", flush=True)

    def work():
        with tempfile.TemporaryDirectory(prefix="g3w_", dir=data) as td:
            while True:
                while free_gb() < 2.5:
                    time.sleep(5)
                try:
                    c = todo.get_nowait()
                except queue.Empty:
                    return
                if time.monotonic() - start > 60 * a.minutes:
                    if a.jobs > 1 and not a.nested and not a.added:
                        return      # (a long run of a random list: as many as fit)
                    emit({"id": c["id"], "source": c["source"], "place": c["place"], "state": "not_started"})
                    continue
                try:
                    emit(one_file(c, data, td, a.nested, a.added))
                except Exception as e:
                    emit({"id": c["id"], "source": c["source"], "place": c["place"], "state": "script_error " + type(e).__name__})
                with WRITE:
                    count[0] += 1
                    if count[0] % 50 == 0:
                        print(f"{count[0]} files, {(time.monotonic() - start) / 60:.0f} min", flush=True)
    threads = [threading.Thread(target=work) for _ in range(a.jobs)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return 0


def outcome(r):
    if r["state"] != "ok":
        return r["state"]
    return ("unmarked " if r.get("marks", "None") == "None" else "marked ") + r["answer"]


def summary(a):
    canaries, rows = read_rows(a.rows)
    files = [r for r in rows.values() if not r["state"]]
    print(f"canary right in {sum(c['canary'] for c in canaries)} of {a.shards or len(canaries)} jobs, commits {sorted({c['commit'][:10] for c in canaries})}")
    print(f"{len(rows)} files" + (f" of {a.planned} planned" if a.planned else "") + f", {len(files)} repaired in both versions; the others: {dict(Counter(r['state'] for r in rows.values() if r['state']))}\n")
    if files and "two" not in files[0]:
        for g in (*GROUPS, "all"):
            sub = [r["robust"] for r in files if g in ("all", r["group"]) and r["robust"]["state"] == "ok" and r["robust"].get("marks", "None") == "None"]
            if sub:
                print(f"{g}: {len(sub)} results without a mark; new surface above 1 %: {sum(r['added'] > 0.01 for r in sub)}, thin new walls above 0.5 %: {sum(r['thin'] > 0.005 for r in sub)}")
        return 0
    for name in ("ok", "refused", "timeout", "crash"):
        print(f"option: {name} {sum(r.get('option', {}).get('state') == name for r in files)}")
    kinds = sorted({outcome(r[m]) for r in files for m in MODES})
    for g in (*GROUPS, "all"):
        sub = [r for r in files if g in ("all", r["group"])]
        if sub:
            print(f"{g}: {len(sub)} files, {sum(not r['same'] for r in sub)} differ")
            for m, name in zip(MODES, ("today", "two answers")):
                c = Counter(outcome(r[m]) for r in sub)
                print(f"  {name:12}" + ", ".join(f"{k} {c[k]}" for k in kinds if c[k]))
    for m in MODES:
        ms = sorted(r[m]["ms"] for r in files)
        if ms:
            print(f"{m}: time {sum(ms) / 1000:.0f} s, median {ms[len(ms) // 2] / 1000:.1f} s, above 20 s {sum(x > 20000 for x in ms)}, above 120 s {sum(x > 120000 for x in ms)}, largest memory {max(r[m].get('peak_mb', 0) for r in files):.0f} MB")
    if any(r["state"] == "not refused" for r in rows.values()):
        for m, name in zip(MODES, ("today", "two answers")):
            print(f"unclear inner shell, {name}: {sum(str(r[m].get('reason', '')).startswith('nesting ambiguous') and r[m]['state'] == 'refused' for r in files)}")
        for r in files:
            print("  ", r["id"], r["tris"], *(f"{outcome(r[m])} ({str(r[m].get('reason', ''))[:60]})" for m in MODES))
    print("\nfaults of results: " + (str(Counter((m, k) for r in files for m in MODES for k in r[m].get("faults", {}))) or "none"))
    moves = Counter((outcome(r["robust"]), outcome(r["two"])) for r in files if not r["same"])
    print("differing files, today -> two answers:\n" + "\n".join(f"  {n:4}  {x} -> {y}" for (x, y), n in moves.most_common()))
    print("unmarked results that differ: " + (", ".join(r["id"] for r in files if not r["same"] and any(r[m]["state"] == "ok" and r[m].get("marks") == "None" for m in MODES)) or "none"))
    left = sorted(r["place"] for r in rows.values() if r["state"] in ("not_started", "not_fetched"))
    if left:
        print(f"INCOMPLETE, no rate may be taken from this run alone: {len(left)} files were not reached, places {left}")
    print("today an unrefused exact result, two answers something else: " + (", ".join(r["id"] for r in files if not r["same"] and r["robust"]["state"] == "ok" and r["robust"].get("path") == "ExactResolve") or "none"))
    return 0 if not left and canaries and all(c["canary"] for c in canaries) and (not a.planned or len(rows) == a.planned) and (not a.shards or len(canaries) >= a.shards) else 3


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("run")
    p.add_argument("cases")
    p.add_argument("rows")
    p.add_argument("--data", required=True)
    p.add_argument("--judge", required=True)
    for k, v in (("shard", 0), ("shards", 1), ("jobs", 1), ("first", 0), ("files", 0)):
        p.add_argument("--" + k, type=int, default=v)
    p.add_argument("--minutes", type=float, default=22.0)
    p.add_argument("--added", action="store_true", help="today's repair alone, with the share of new surface and of thin new walls (#4785)")
    p.add_argument("--nested", action="store_true", help="only files that today's repair refuses, of at least two parts and at most 60,000 triangles")
    p = sp.add_parser("summary")
    p.add_argument("rows", nargs="+")
    p.add_argument("--planned", type=int, default=0)
    p.add_argument("--shards", type=int, default=0)
    a = ap.parse_args()
    sys.exit(run(a) if a.cmd == "run" else summary(a))
