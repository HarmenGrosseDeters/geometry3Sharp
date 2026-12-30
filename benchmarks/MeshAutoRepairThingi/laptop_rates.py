#!/usr/bin/env python3
"""How often is a repair of a small web model silently wrong? A run for one local machine (#4098).

Every file of the list goes through MeshRobustRepair and MeshAutoRepair (plain defaults); judge_autorepair.cpp (no library code) judges each result.
One line per file is written at once, so the run can be stopped and started again. A file is deleted after judging; one with a doubtful result is kept
under DATA/doubt. A row holds public ids, counts, shares, times and verdicts: no geometry, no path.

  laptop_rates.py run     --data DIR --judge JUDGE [--list laptop/web_small_a.csv] [--jobs 16] [--hours 3] [--files N]
  laptop_rates.py summary rows.jsonl
"""
import argparse
import csv
import ctypes
import json
import os
import queue
import shutil
import signal
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import random_rates as rr
import run_autorepair as ra

REPAIR_S, JUDGE_S = 120.0, 300.0
TOOLS = (("robust", "MeshRobustRepair"), ("default", "MeshAutoRepair"))
GROUPS = ("none", "overlaps", "small_holes", "large_hole", "turned_small", "turned", "unknown")
STOP = threading.Event()
WRITE = threading.Lock()


class Throttle:
    """at most one download start per `gap` seconds over all workers; a 429 holds all of them back"""
    def __init__(self, gap):
        self.gap, self.next, self.lock = gap, 0.0, threading.Lock()

    def wait(self):
        while not STOP.is_set():
            with self.lock:
                now = time.monotonic()
                if now >= self.next:
                    self.next = now + self.gap
                    return
                left = self.next - now
            STOP.wait(min(left, 1.0))

    def hold(self, seconds):
        with self.lock:
            self.next = max(self.next, time.monotonic() + seconds)


THROTTLE = Throttle(0.25)


def fetch(url, dst):
    """'' or why not: 'gone' (the file does not exist), 'no_network' (try again later)"""
    for attempt in range(8):
        THROTTLE.wait()
        if STOP.is_set():
            break
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(dst, "wb") as w:
                shutil.copyfileobj(r, w)
            return ""
        except urllib.error.HTTPError as e:
            if e.code in (404, 410):
                return "gone"
            retry = e.headers.get("Retry-After", "") if e.headers else ""
            wait = min(int(retry), 600) if retry.isdigit() else min(30 * (attempt + 1), 300)
            if e.code == 429:
                print(f"the server asks to slow down (429): waiting {wait} s", flush=True)
                THROTTLE.hold(wait)
            else:
                STOP.wait(min(wait, 30))
        except OSError:
            STOP.wait(min(5 * (attempt + 1), 30))
    return "no_network"


def free_gb():
    if os.name != "nt":
        return 99.0

    class Status(ctypes.Structure):
        _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(n, ctypes.c_ulonglong) for n in "tp ap tf af tv av ae".split()]
    s = Status()
    s.length = ctypes.sizeof(s)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s))
    return s.ap / 2 ** 30


def call(args, timeout):
    return ra._run_subprocess_json(args, timeout)


def repair(mode, src, td):
    out = os.path.join(td, f"out_{mode}.g3ar")
    if os.path.exists(out):
        os.remove(out)
    drv, wall, late, crashed, _ = call(["dotnet", ra.DRIVER_DLL, "repair", src, mode, out], REPAIR_S)
    j, failed = None, False
    if not late and not crashed:
        failed = not os.path.exists(out)
        if not failed:
            j, _, jl, jc, _ = call([ra.JUDGE_BIN, src, out], JUDGE_S)
            failed = jl or jc or not j
    d = drv if isinstance(drv, dict) else {}
    if failed and d.get("apply_ok") is False:
        verdict, detail = "refused", "no_result"
    else:
        verdict, detail = rr.classify(mode, drv, j, timed_out=late, crashed=crashed, judge_failed=failed)
    row = {"verdict": verdict, "detail": detail, "ms": round(d.get("elapsed_ms") or wall)}
    said = d.get("marks") if mode == "robust" else d.get("warned")
    row["said"] = "None" if said in (None, "None", "") else str(said)
    if d.get("reason"):
        row["reason"] = d["reason"]
    if crashed:
        said = str(d.get("exception") or d.get("crash") or "no answer")
        row["error"] = "OutOfMemory" if "OutOfMemory" in said else said.split(":")[0]     # (the type only)
    if "library" in d:
        row["library"] = str(d["library"])[-40:]
    if isinstance(j, dict) and "out_signed_volume" in j:
        row["volume"] = j["out_signed_volume"]
    # a result the judge calls right and nothing is said about: a second, finer comparison says whether somebody should look
    if mode == "robust" and verdict == "right" and row["said"] == "None":
        diff, _, dl, dc, _ = call(["dotnet", ra.DRIVER_DLL, "differ", src, out], JUDGE_S)
        if isinstance(diff, dict) and not dl and not dc:
            why = rr.to_look({"verdict": "right", **diff, "hd_out_to_in_rel": j.get("hd_out_to_in_rel")})
            if why:
                row["check"] = why
        else:
            row["check"] = ["not measured"]
    return row


def doubtful(r):
    return r["verdict"] not in ("right", "refused") or "check" in r


def one_file(case, data, td):
    """the row of one file, or None if it has to be tried again in a later start"""
    head = {"id": case["uid"], "place": int(case["place"])}
    glb = os.path.join(data, case["uid"] + ".glb")
    why = fetch(rr.BASES["web"] + f"glbs/{case['shard']}/{case['uid']}.glb", glb)
    if why:
        return None if why == "no_network" else {**head, "state": "not_fetched"}
    keep = False
    try:
        src = os.path.join(td, "in.g3ar")
        load, _, late, crashed, _ = call(["dotnet", ra.DRIVER_DLL, "load", glb, "none", src], REPAIR_S)
        state = "load_timeout" if late else "load_failed" if crashed or not load or not load.get("load_ok") else "no_triangles" if load["tris"] == 0 else ""
        if state:
            return {**head, "state": state}
        damage, _, late, crashed, _ = call(["dotnet", ra.DRIVER_DLL, "damage", src], JUDGE_S)
        damage = damage if isinstance(damage, dict) and not late and not crashed else {}
        row = {**head, "state": "", "tris": load["tris"], "group": rr.group({k: v for k, v in damage.items() if k.startswith("dmg_")})}
        for mode, _ in TOOLS:
            row[mode] = repair(mode, src, td)
        keep = any(doubtful(row[mode]) for mode, _ in TOOLS)
        return row
    finally:
        if os.path.exists(glb):
            if keep and not STOP.is_set():
                os.makedirs(os.path.join(data, "doubt"), exist_ok=True)
                os.replace(glb, os.path.join(data, "doubt", case["uid"] + ".glb"))
            else:
                os.remove(glb)


def read_rows(path):
    rows = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            for line in f:
                try:
                    r = json.loads(line)
                    rows[r["id"]] = r
                except (ValueError, KeyError):
                    pass        # (a line cut off by a stop)
    return rows


def canary(data):
    """a known right, a known wrong and a known refused result, or the run is invalid"""
    ra.run_selfcheck()
    rr.planted_errors()
    with tempfile.TemporaryDirectory(prefix="g3lc_", dir=data) as td:
        src = os.path.join(td, "in.g3ar")
        rr.write_canary(src)
        right = repair("robust", src, td)
        if right["verdict"] != "right" or abs(right.get("volume", 0) - 1.5) > 1e-9 or "check" in right:
            sys.exit(f"CANARY FAILED, the known right case: {right}")
        one = os.path.join(td, "one.g3ar")
        box = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1)
        ra.write_g3ar(src, *ra._merge_meshes(*box, *ra._make_box_verts_tris(3, 0, 0, 4, 1, 1)))
        ra.write_g3ar(one, *box)        # (a result that lost one of two boxes)
        j = call([ra.JUDGE_BIN, src, one], 60)[0]
        verdict = rr.classify("robust", {"apply_ok": True}, j)[0]
        if verdict in ("right", "refused", "not_judged"):
            sys.exit(f"CANARY FAILED, the known wrong case is judged {verdict}")
        ra.write_g3ar(src, [(0, 0, 0), (1, 0, 0), (2, 0, 0)], [(0, 1, 2)])        # (a triangle without area: nothing to repair)
        refused = repair("robust", src, td)
        if refused["verdict"] != "refused":
            sys.exit(f"CANARY FAILED, the known refused case: {refused}")
    print(f"canary ok: right, wrong ({verdict}) and refused are judged as such; library {right.get('library')}", flush=True)


def run(a):
    data = os.path.abspath(a.data)
    if os.path.commonpath([data, ra.REPO_ROOT]) == ra.REPO_ROOT:
        sys.exit("--data must be outside the repository")
    os.makedirs(data, exist_ok=True)
    ra.JUDGE_BIN = os.path.abspath(a.judge)
    os.environ.setdefault("DOTNET_GCHeapHardLimit", "0x100000000")     # (4 GB for one repair: one of the first 40 files needed more than 1.5 GB)
    with open(a.list, newline="", encoding="utf-8") as f:
        cases = list(csv.DictReader(f))
    canary(data)
    out = os.path.join(data, "rows.jsonl")
    done = read_rows(out)
    todo = queue.Queue()
    for c in cases[:a.files or None]:
        if c["uid"] not in done:
            todo.put(c)
    if os.path.exists(out) and os.path.getsize(out):
        with open(out, "rb+") as f:
            f.seek(-1, os.SEEK_END)
            if f.read() != b"\n":
                f.write(b"\n")
    print(f"{len(done)} files are done already, {todo.qsize()} are left; {a.jobs} at once, for at most {a.hours} h", flush=True)
    start, count = time.monotonic(), [0]
    end = start + a.hours * 3600
    signal.signal(signal.SIGINT, lambda *_: (STOP.set(), print("stopping; files under way are not counted", flush=True)))

    def work(w):
        with tempfile.TemporaryDirectory(prefix="g3lr_", dir=data) as td:
            while not STOP.is_set() and time.monotonic() < end:
                while free_gb() < 2.5 and not STOP.is_set():
                    STOP.wait(5)
                try:
                    case = todo.get_nowait()
                except queue.Empty:
                    return
                try:
                    row = one_file(case, data, td)
                except Exception as e:
                    row = {"id": case["uid"], "place": int(case["place"]), "state": "script_error " + type(e).__name__}
                if row is None:
                    continue
                if any(row.get(m, {}).get("verdict") == "crash" for m, _ in TOOLS):
                    time.sleep(1)       # (Ctrl+C reaches the children too: such a crash is none)
                if STOP.is_set():
                    return
                with WRITE:
                    with open(out, "a", encoding="utf-8") as f:
                        f.write(json.dumps(row) + "\n")
                    count[0] += 1
                    n = count[0]
                    if n in (20, 100) or n % 500 == 0:
                        each = (time.monotonic() - start) / n
                        total = min(n + todo.qsize(), int(a.hours * 3600 / each))
                        print(f"{n} files: {each:.2f} s per file (wall clock, all jobs together); about {total} files in {a.hours} h", flush=True)

    threads = [threading.Thread(target=work, args=(i,), daemon=True) for i in range(a.jobs)]
    for t in threads:
        t.start()
    while any(t.is_alive() for t in threads):
        for t in threads:
            t.join(0.5)
        if STOP.is_set():
            time.sleep(2)
            break
    print(f"{count[0]} files in {(time.monotonic() - start) / 60:.0f} minutes", flush=True)
    if a.files and len(read_rows(out)) < min(a.files, len(cases)) and not STOP.is_set():
        print("some files could not be fetched: start again")
    return summary([out]) or (1 if STOP.is_set() else 0)


def named(mode, r):
    """does the tool itself say that something may be wrong? MeshRobustRepair: any mark. MeshAutoRepair returns true and only reports some things, so a
    report counts only for the fault it names: crossings, a doubtful hollow space, a step that threw; an open result shows in Mesh.IsClosed()"""
    if mode == "robust":
        return r["said"] != "None"
    v, said = r["verdict"], r["said"]
    if v == "right":
        return said != "None"
    return (v == "open_unrepaired" or "errors" in said or (v == "wrong_self_intersection" and ("self_intersects" in said or "not_checked" in said))
            or (v in ("wrong_shape", "look_hollow") and "hollow" in said))


def classes(mode, r):
    """the column a result counts in"""
    v, silent = r["verdict"], not named(mode, r)
    if v == "right":
        return "right" if silent else "right, marked"
    if v == "refused":
        return "refused"
    if v == "timeout":
        return "timed out"     # (the process was ended from outside after REPAIR_S)
    if v == "crash":
        return "crashed"
    if v == "not_judged":
        return "not judged"
    if v in rr.LOOK:
        return "judge unsure, silent" if silent else "judge unsure, marked"
    return "WRONG, silent" if silent else "wrong, marked"


COLUMNS = ("right", "right, marked", "refused", "wrong, marked", "WRONG, silent", "judge unsure, silent", "judge unsure, marked", "timed out", "crashed", "not judged")


def interval(k, n):
    lo, hi = ra.wilson_ci(k, n)
    return f"{k} of {n} = {100 * k / n:.2f} % (95 %: {100 * lo:.2f} to {100 * hi:.2f} %)"


def summary(paths):
    rows = {}
    for p in paths:
        rows.update(read_rows(p))
    rows = list(rows.values())
    files = [r for r in rows if not r["state"]]
    states = Counter(r["state"] for r in rows if r["state"])
    print(f"\n# Repair of small web models\n\n{len(rows)} files tried, {len(files)} repaired; not read: {dict(states) or 'none'}")
    for mode, name in TOOLS:
        print(f"\n## {name}\n\n| damage of the file | files | " + " | ".join(COLUMNS) + " |\n|---|" + "---:|" * (len(COLUMNS) + 1))
        for g in (*GROUPS, "all"):
            sub = [r for r in files if g in ("all", r["group"])]
            if sub:
                c = Counter(classes(mode, r[mode]) for r in sub)
                print(f"| {g} | {len(sub)} | " + " | ".join(str(c[k]) for k in COLUMNS) + " |")
        if files:
            c = Counter(classes(mode, r[mode]) for r in files)
            print(f"\n- right (marked or not): {interval(c['right'] + c['right, marked'], len(files))}")
            print(f"- wrong without any mark, by the judge: {interval(c['WRONG, silent'], len(files))}")
            print(f"- the same if every unsure one without a mark is wrong: {interval(c['WRONG, silent'] + c['judge unsure, silent'], len(files))}")
            kinds = Counter((r[mode]["verdict"], "named" if named(mode, r[mode]) else "silent") for r in files if r[mode]["verdict"] not in ("right", "refused"))
            print("- kinds of errors and doubts: " + ("; ".join(f"{v} {how} {n}" for (v, how), n in sorted(kinds.items(), key=lambda x: -x[1])) or "none"))
            check = [r for r in files if "check" in r[mode]]
            if mode == "robust":
                print(f"- judged right and unmarked, but the finer comparison asks for a look: {len(check)}")
            for label in ("WRONG, silent", "judge unsure, silent", "wrong, marked"):
                ids = [f"{r['id']} {r[mode]['verdict']} {r['tris']} tris" for r in sorted(files, key=lambda r: r["tris"]) if classes(mode, r[mode]) == label]
                if ids:
                    print(f"- {label}: " + "; ".join(ids[:60]) + (f"; and {len(ids) - 60} more" if len(ids) > 60 else ""))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("run")
    p.add_argument("--data", required=True)
    p.add_argument("--judge", required=True)
    p.add_argument("--list", default=os.path.join(HERE, "laptop", "web_small_a.csv"))
    p.add_argument("--jobs", type=int, default=16)
    p.add_argument("--hours", type=float, default=3.0)
    p.add_argument("--files", type=int, default=0)
    p = sp.add_parser("summary")
    p.add_argument("rows", nargs="+")
    a = ap.parse_args(argv)
    return run(a) if a.cmd == "run" else summary(a.rows)


if __name__ == "__main__":
    sys.exit(main())
