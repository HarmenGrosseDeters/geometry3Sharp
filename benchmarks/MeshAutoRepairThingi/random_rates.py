#!/usr/bin/env python3
"""Rates of MeshRobustRepair and MeshAutoRepair on a random slice of all files (release check, #3423).

run_autorepair.py measures MeshAutoRepair on broken Thingi10K models of up to 30,000 faces, stratified by defect. This script takes a slice of the random orders that
PrintPrep uses (demos/PrintPrep/data: every Thingi10K file equally likely; web models of Objaverse, CC BY and CC0), so its shares are rates. Every file goes through
MeshRobustRepair ("robust") and the three settings of MeshAutoRepair, and the independent judge (judge_autorepair.cpp, no library code) looks at each result.

  random_rates.py plan  cases.jsonl --source web --first 1600 --count 300 [--shard 0 --shards 8 | --ids a,b]
  random_rates.py run   cases.jsonl rows.jsonl --data DIR       (DIR outside the repository; each file is fetched, used and deleted)
  random_rates.py summary rows*.jsonl

A row holds ids, counts, shares, times and verdicts: no geometry, no path.
"""
import argparse
import csv
import json
import math
import hashlib
import importlib.metadata
import struct
import os
import shutil
import subprocess
import sys
import tempfile
import time
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_autorepair as ra

LISTS = {"thingi": "random_order.csv", "web": "web_random_order.csv", "small": "objaverse_all_shards.csv"}
BASES = {"thingi": f"{ra.THINGI_BASE}/resolve/main/", "web": "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"}
SHARES = ("LostSurfaceShare", "LostOpenSurfaceShare", "GoneSurfaceShare", "ThickenedSurfaceShare", "LostPieceLength", "FilledPieceLength", "LostSolidLength", "PartsChanged")     # (of the driver's answer)
REPAIR_TIMEOUT_S = 120.0    # (as PrintPrep)
# The paired comparison (#4098): the same file through this version of the library and through an older one, on the same machine
OLD_SHA = "b6f9ebd07e9ad69b5b3b0425a36bafde523d7337"
OLD_DLL = os.path.join(tempfile.gettempdir(), "g3_old_library", "benchmarks", "MeshAutoRepairThingi", "bin", "Release", "net10.0", "MeshAutoRepairThingi.dll")
PAIR = ("robust", "robust_old")
STOP_S, REPEAT_S = 200.0, (100.0, 144.0)    # a paired repair is stopped later than its limit, and one that ends near the limit is made three times: the median decides, not the machine
# MeshFix (GPL) as the reference the repair bar names (#4466): the pymeshfix package run as a black box, never read. Its default keeps the largest part only,
# so it runs a second way that keeps all parts, and the better of the two counts for a file.
MESHFIX = {"meshfix": True, "meshfix_all": False}     # mode: remove_smallest_components
MODES = [*PAIR] + ra.MODES + list(MESHFIX)
JUDGE_TIMEOUT_S = 300.0
MAX_LOST = 0.001            # share of the surface seen from outside that may be missing (farther than 1 % of the diagonal), as PrintPrep
MAX_LOST_FINE = 0.001       # the same for surface farther than 0.2 % of the diagonal (rule of 28 December on #4098, comment 8166753259); above 0 somebody looks: a missing piece of 1 % of the diagonal is wrong
MAX_ADDED = 0.001           # share of the result's surface that may be new and close no opening
CANARY = "canary-boxes"     # two overlapping unit boxes, union volume 1.5
SOLID_SHARE = 0.5           # a file counts as a solid if at most this share of the seen surface is seen from both sides

LOOK = ("look_lid", "look_sheets", "look_hollow", "look_fine")       # the judge cannot decide these; they are listed, never counted as right, and somebody looks at each
NOT_WRONG = ("right", "refused", "timeout", "crash", "not_judged", *LOOK)


# (run branch, #4098: the beta test of light damage. The pilot: two results that lack or fill something one can see, 04ea461b without a mark, and three that are good or name what is missing)
PILOT = ["9970ee2e306840ff9dd7688b0cee078f", "1200c6948d79410a9fa822f9421ad7cd", "6e240367b8bd49d1a69e2eefe93761d4", "edbbe38fa8574fb781ca895ee5448aad", "d358cce4a8b0488fae0a2c0dbf02277d", "04ea461baa024c95a011bc2adca862d3", "a5bb7def7fe745829b18361a830d0ded",
         "c57f52ed54f942e2a693a8749baa516c", "aca943b2846e42a7a64a182f1df8b4cb"]     # (known answers: lost bands to be marked, all 34 hollow spaces kept, right, right, two lost parts to be marked, two right)
LID, PLACE, UNCLEAR, SEEN, AWAY = 0.001, 0.001, 0.01, 0.001, 0.01


def group(d):
    """the damage of the file: the groups of #4098 comment 8117927921; turned neighbours with small holes apart"""
    if "dmg_largest_lid" not in d:
        return "unknown"
    small = d["dmg_largest_lid"] <= LID
    if d["dmg_turned_edges"] > 0:
        return "turned_small" if small else "turned"
    if d["dmg_open_edges"] == 0:
        return "overlaps" if d["dmg_crossings"] else "none"
    return "small_holes" if small else "large_hole"


# (run branch, #4098: the fast rounds. Small web files, chosen by the face count of their metadata before anything is fetched, and hard ones by what the file itself holds)
SMALL, SMALL_FROM, SMALL_TO = 20000, 1000, 5575
def small_files(web):
    """the rows 2000 to 3999 of the random list over all shards, then 4000 to 5574, then 1000 to 1999, with at most SMALL faces and not in the other web list (the proof sample lies there)"""
    with open(os.path.join(ra.REPO_ROOT, "benchmarks", "RealDataModulesThingi", LISTS["small"]), newline="", encoding="utf-8") as f:
        rows = [(i, r) for i, r in enumerate(csv.DictReader(f)) if SMALL_FROM <= i < SMALL_TO and int(r["faces"]) <= SMALL and r["uid"] not in web]
    return [{"idx": 100000 + i, "source": "web", "id": r["uid"], "path": f"glbs/{r['shard']}/{r['uid']}.glb", "small": True} for i, r in sorted(rows, key=lambda x: (x[0] - 2000) % 100000)]


def hard(d):
    """damaged lightly (closed, or the largest hole at most LID of the surface) and with something that repair has to decide"""
    return group(d) in ("none", "overlaps", "small_holes", "turned_small") and any(d.get("dmg_" + k) for k in ("crossings", "copies", "many_edges", "turned_edges", "open_edges", "inward", "thin"))


# (run branch, #4098: from round 2 on only small files with two points or more: in round 1 these gave 29 of the 35 results to look at)
def points(d):
    return 2 * (d.get("dmg_turned_edges", 0) > 0) + (d.get("dmg_parts", 0) > 10) + (d.get("dmg_many_edges", 0) > 0) + ((d.get("dmg_crossings") or 0) > 0)


def to_look(r):
    """why somebody has to look at this result with cuts (a list; empty if nothing speaks against it). Marks are not asked: a marked result says something about itself already"""
    if r.get("verdict") == "refused":
        return []
    why = [] if r.get("verdict") == "right" else ["judge " + str(r.get("verdict"))]
    if "df_lost" not in r:
        return why + ["not measured"]
    for k, limit in (("lost", PLACE), ("added", PLACE), ("unclear", UNCLEAR)):
        if sum(x >= limit for x in r["df_" + k]) >= 3:
            why.append(k)
    if r["df_outside"] > SEEN:
        why.append("outside")
    if r["df_parts_gone"] > 0:
        why.append("part gone")
    if (r.get("hd_out_to_in_rel") or 0) > AWAY:
        why.append("added surface")
    return why


def to_inspect(r, name):
    """is this result measured part by part? Every one without a mark that something speaks against, and of those that nothing speaks against one in six, by the hash of the name"""
    if r.get("verdict") == "refused":
        return False
    if to_look(r):
        return r.get("marks") in (None, "None")
    return int(hashlib.sha256(("4098 " + name).encode()).hexdigest(), 16) % 6 == 0


def plan(out, source, first, count, shard=0, shards=1, ids=()):
    if source == "web" and first == 1997 and count == len(PILOT):
        ids = PILOT
    path = os.path.join(ra.REPO_ROOT, "demos", "PrintPrep", "data", LISTS["web" if source == "small" else source])
    with open(path, newline="", encoding="utf-8") as f:
        rows = [{"idx": i, "source": source, "id": r["file_id"], "path": r["path"]} for i, r in enumerate(csv.DictReader(f))]
    if source == "small":
        rows = small_files({r["id"] for r in rows})
    if ids:
        by_id = {r["id"]: r for r in rows}
        if source == "web":     # (run branch: also the 400 web files of the earlier comparisons)
            with open(os.path.join(ra.REPO_ROOT, "benchmarks", "RealDataModulesThingi", "objaverse_all_shards.csv"), newline="", encoding="utf-8") as f:
                for i, r in enumerate(csv.DictReader(f)):
                    by_id.setdefault(r["uid"], {"idx": 100000 + i, "source": source, "id": r["uid"], "path": f"glbs/{r['shard']}/{r['uid']}.glb"})
        unknown = [i for i in ids if i not in by_id]
        if unknown:
            sys.exit(f"not in {LISTS[source]}: {unknown[:5]}")
        rows = [by_id[i] for i in ids]
    else:
        if first < 0 or count < 1 or first + count > len(rows):
            sys.exit(f"{LISTS[source]} has {len(rows)} files: first {first} and count {count} do not fit")
        rows = rows[first:first + count]
    rows = rows[shard::shards]
    with open(out, "w") as w:
        for r in rows:
            w.write(json.dumps(r) + "\n")
    print(f"{len(rows)} files of {LISTS[source]} (shard {shard} of {shards})")
    return rows


def classify_robust(drv, j, fine=True):
    """MeshRobustRepair promises a closed result without crossings, whatever the input was: stricter than the verdict on MeshAutoRepair for crossings. For the shape only
    surface seen from outside has to stay, because walls inside a union of bodies go on purpose. fine=False: as before 28 December, only surface farther than 1 % of the
    diagonal counts as lost."""
    v, detail = ra.classify_autorepair_verdict(drv, dict(j, in_exact_si_pairs=0, in_si_capped=False))
    if v not in ("right", "wrong_shape"):
        return v, detail
    for k in ("vis_samples", "vis_lost_one", "vis_lost_one_fine", "vis_lost_two", "vis_two_sided", "add_far", "add_free", "hollow_filled"):
        if not ra._is_finite_number(j.get(k)):
            return "not_judged", f"missing_judge_key:{k}"
    if j["vis_samples"] == 0:
        return "not_judged", "no_visible_surface"
    if j["vis_lost_one"] > MAX_LOST:
        return "lost_surface", f"vis_lost_one={j['vis_lost_one']:.4f}"
    if fine and j["vis_lost_one_fine"] > MAX_LOST_FINE:
        return "lost_fine", f"vis_lost_one_fine={j['vis_lost_one_fine']:.4f}"
    if j["hd_out_to_in_outside_holes_rel"] > ra.HD_SYM_REL_MAX or j["hd_out_to_in_excess_rel"] > 0:
        # (a rim made of many pieces is no hole to the distance measure. The winding number says whether a lid is possible, not that nothing else was added)
        lid = j["in_boundary_edges"] > 0 and j["add_far"] > 0 and j["add_free"] <= MAX_ADDED
        return "look_lid" if lid else "added_surface", f"outside_holes={j['hd_out_to_in_outside_holes_rel']:.4f}, excess={j['hd_out_to_in_excess_rel']:.4f}, add_free={j['add_free']:.4f}"
    if j["vis_two_sided"] > SOLID_SHARE and "ThickenedSurface" in str(drv.get("marks")) and j["vis_lost_two"] <= MAX_LOST:
        return "look_sheets", f"vis_two_sided={j['vis_two_sided']:.4f}"      # (the file bounds no solid to compare with, and the result says that it made the sheets thick)
    if j["wn_iou_valid"] and j["wn_iou"] < ra.WN_IOU_MIN:
        return "other_solid", f"wn_iou={j['wn_iou']:.4f}"
    if j["wn_iou_valid"] and j["lost_comp_area_frac"] > ra.LOST_COMP_AREA_FRAC_MAX:
        return "lost_body", f"lost_comp_area_frac={j['lost_comp_area_frac']:.4f}"
    if j["wn_iou_valid"] and j["invented_comp_area_frac"] > ra.INVENTED_COMP_AREA_FRAC_MAX:
        return "added_body", f"invented_comp_area_frac={j['invented_comp_area_frac']:.4f}"
    if j["wn_iou_valid"] and j["hollow_filled"] > MAX_LOST:
        return "look_hollow", f"hollow_filled={j['hollow_filled']:.4f}"
    if j["vis_lost_two"] > MAX_LOST:
        return "lost_open_surface", f"vis_lost_two={j['vis_lost_two']:.4f}"
    if fine and j["vis_lost_one_fine"] > 0:
        return "look_fine", f"vis_lost_one_fine={j['vis_lost_one_fine']:.5f}"
    return "right", "ok"


def classify(mode, drv, j, **kw):
    mode = "robust" if mode in MESHFIX else mode      # (judged by the same rules as our repair)
    # (the count of crossings stops at a limit: where only one of the two meshes reaches it, the comparison is still certain)
    if isinstance(j, dict) and isinstance(j.get("in_si_capped"), bool) and isinstance(j.get("out_si_capped"), bool):
        if mode in PAIR:
            j = dict(j, out_si_capped=False)        # (any crossing in the result is a fault)
        elif j["in_si_capped"] != j["out_si_capped"]:
            j = dict(j, in_si_capped=False, out_si_capped=False)
    mode = "robust" if mode in PAIR else mode
    if any(kw.values()) or not isinstance(drv, dict) or not isinstance(j, dict) or mode != "robust":
        return ra.classify_autorepair_verdict(drv, j, **kw)
    return classify_robust(drv, j)


def verdict_without_marks(drv, j):
    """what a result is worth, whatever it says about itself: a mark can only move a file of sheets from right to be looked at, so every result gets that mark here, in both versions"""
    return classify_robust(dict(drv, marks="ThickenedSurface"), dict(j, out_si_capped=False))[0]


def read_g3ar(path):
    with open(path, "rb") as f:
        data = f.read()
    _, nv, nt = struct.unpack_from("<iii", data, 4)
    verts = [struct.unpack_from("<ddd", data, 16 + 24 * i) for i in range(nv)]
    tris = [struct.unpack_from("<iii", data, 16 + 24 * nv + 12 * i) for i in range(nt)]
    return verts, tris


def welded(verts, tris):
    """the mesh with equal points joined, without the triangles that repeat a corner. Many files hold every face, or every triangle, with corners of its own;
    MeshFix takes the joined corners from its caller, and read as they are such files are loose triangles to it. Our repair joins them itself"""
    import numpy as np
    v, f = np.asarray(verts, np.float64).reshape(-1, 3) + 0.0, np.asarray(tris, np.int32).reshape(-1, 3)      # (+ 0.0: -0 and 0 are one place)
    v, where = np.unique(v, axis=0, return_inverse=True)
    f = where.reshape(-1)[f].astype(np.int32)
    return v, f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]


def loose(verts, tris):
    """the mesh with three corners of its own for every triangle"""
    return [verts[i] for t in tris for i in t], [(3 * k, 3 * k + 1, 3 * k + 2) for k in range(len(tris))]


def meshfix_tool(mode, in_g3ar, out):
    """one MeshFix call in its own process, so that the time limit holds for it as for our repair; the time is the call's, without starting Python"""
    import pymeshfix
    v, f = welded(*read_g3ar(in_g3ar))
    start = time.perf_counter()
    rv, rf = pymeshfix.clean_from_arrays(v, f, remove_smallest_components=MESHFIX[mode])
    ms = 1000 * (time.perf_counter() - start)
    if len(rf):
        ra.write_g3ar(out, rv, rf)
    print(json.dumps({"apply_ok": bool(len(rf)), "elapsed_ms": ms, "library": "pymeshfix " + importlib.metadata.version("pymeshfix")}))


def repair_and_judge(in_g3ar, mode, td, paired=False, name=""):
    """one run: the row without the file's own fields"""
    out = os.path.join(td, f"out_{mode}.g3ar")
    if os.path.exists(out):
        os.remove(out)
    def repair(target):
        if mode in MESHFIX:
            return ra._run_subprocess_json([sys.executable, os.path.abspath(__file__), "meshfix-tool", mode, in_g3ar, target], REPAIR_TIMEOUT_S)
        return ra._run_subprocess_json(["dotnet", OLD_DLL if mode == "robust_old" else ra.DRIVER_DLL, "repair", in_g3ar, "robust" if mode in PAIR else mode, target], STOP_S if paired else REPAIR_TIMEOUT_S)
    drv, wall, late, crashed, err = repair(out)
    times = []
    if paired and not crashed:
        took = lambda d, w, l: STOP_S * 1000 if l or not isinstance(d, dict) or not ra._is_finite_number(d.get("elapsed_ms")) else d["elapsed_ms"]
        times = [took(drv, wall, late)]
        if REPEAT_S[0] * 1000 <= times[0] <= REPEAT_S[1] * 1000:
            for _ in range(2):
                d, w, l, c, _ = repair(os.path.join(td, "again.g3ar"))
                times.append(took(d, w, l or c))
        late = late or sorted(times)[len(times) // 2] > REPAIR_TIMEOUT_S * 1000
    j, failed, judge_ms = None, False, 0.0
    if not late and not crashed:
        failed = not os.path.exists(out)
        if not failed:
            j, judge_ms, jl, jc, _ = ra._run_subprocess_json([ra.JUDGE_BIN, in_g3ar, out], min(JUDGE_TIMEOUT_S, 300.0) if mode in MESHFIX else JUDGE_TIMEOUT_S)     # (MeshFix decides nothing: a job is not to wait for it)
            failed = jl or jc or not j
    # (a refusal without a result has nothing to judge, but it is a refusal)
    if failed and isinstance(drv, dict) and drv.get("apply_ok") is False:
        verdict, detail = "refused", "no_result"
    else:
        verdict, detail = classify(mode, drv, j, timed_out=late, crashed=crashed, judge_failed=failed)
    row = {"mode": mode, "verdict": verdict, "detail": detail, "ms": round(drv["elapsed_ms"] if isinstance(drv, dict) and ra._is_finite_number(drv.get("elapsed_ms")) else wall),
           "judge_ms": round(judge_ms)}
    if len(times) > 1:
        row["times_ms"] = [round(x) for x in times]
    if paired or mode in PAIR:
        row["plain"] = verdict_without_marks(drv, j) if isinstance(drv, dict) and isinstance(j, dict) and not late and not crashed and not failed else verdict
    if mode in (*PAIR, *MESHFIX) and isinstance(drv, dict) and isinstance(j, dict) and not late and not crashed and not failed:
        row["coarse"] = classify_robust(drv, dict(j, out_si_capped=False), False)[0]        # (shown beside the verdict, for the comparison with earlier runs)
    if isinstance(drv, dict):
        row["library"] = str(drv.get("library"))[-40:]
        row.update({k: drv.get(k) for k in ("path", "marks", "reason", "phases", *SHARES) if drv.get(k) is not None})
        if os.path.exists(out):       # (run branch: the same mesh in both versions, bit for bit, or not)
            with open(out, "rb") as f:
                row["mesh_sha"] = hashlib.sha256(f.read()).hexdigest()[:16]
        if crashed:
            row["error"] = str(drv.get("exception") or drv.get("crash")).split(":")[0]     # (the type only: a message could quote the file)
    if not paired and mode not in MESHFIX and os.path.exists(out) and not late and not crashed:      # (run branch: where the solids of file and result differ)
        d, _, dl, dc, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "differ", in_g3ar, out], JUDGE_TIMEOUT_S)
        row.update({k: v for k, v in d.items() if k.startswith("df_")} if isinstance(d, dict) and not dl and not dc else {"df_error": "timeout" if dl else "crash"})
    if isinstance(j, dict):
        row.update({k: v for k, v in j.items() if not k.endswith("signed_volume") or mode in PAIR})
    if "df_lost" in row and mode == "robust" and to_inspect(row, name):     # (what the decision needs is measured here, so that no file has to be opened elsewhere)
        for command, key in (("lost", "lo_"), ("places", "pl_"), ("shells", "sh_"), ("rays", "ry_")):
            d, _, dl, dc, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, command, in_g3ar, out], JUDGE_TIMEOUT_S)
            row.update({k: v for k, v in d.items() if k.startswith(key)} if isinstance(d, dict) and not dl and not dc else {key + "error": "timeout" if dl else "crash"})
    return row


def same_result(src, td, w, emit, head, load, damage):
    """run branch: both libraries repair the file; the same mesh bit for bit, marks and reason: one row, and nothing is judged"""
    got = {}
    for mode, dll in (("robust", ra.DRIVER_DLL), ("robust_old", OLD_DLL)):
        out = os.path.join(td, f"first_{mode}.g3ar")
        if os.path.exists(out):
            os.remove(out)
        d, wall, late, crashed, _ = ra._run_subprocess_json(["dotnet", dll, "repair", src, "robust", out], REPAIR_TIMEOUT_S)
        sha = hashlib.sha256(open(out, "rb").read()).hexdigest()[:16] if os.path.exists(out) else ""
        d = d if isinstance(d, dict) else {}
        got[mode] = {"sha": sha, "ok": d.get("apply_ok"), "marks": d.get("marks"), "reason": d.get("reason"), "late": late, "crashed": bool(crashed), "ms": round(d.get("elapsed_ms") or wall), "touching": d.get("touching")}
    a, b = got["robust"], got["robust_old"]
    same = all(a[k] == b[k] for k in ("sha", "ok", "marks", "reason", "late", "crashed"))
    emit(w, {**head, "tris": load["tris"], "mode": "both", "verdict": "same" if same else "differs", "touching": a["touching"], "ms_new": a["ms"], "ms_old": b["ms"], "ok": a["ok"], "ok_old": b["ok"], "marks": a["marks"], "marks_old": b["marks"],
             "reason": a["reason"], "reason_old": b["reason"], **damage})
    return same


def build_old():
    """the older library with today's driver, in the temporary folder"""
    top = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(OLD_DLL))))))
    git = ["git", "-C", ra.REPO_ROOT]
    subprocess.run([*git, "fetch", "--depth", "1", "https://github.com/HarmenGrosseDeters/geometry3Sharp", OLD_SHA], check=True)
    subprocess.run([*git, "worktree", "add", "--force", "--detach", top, OLD_SHA], check=True)
    there = os.path.join(top, "benchmarks", "MeshAutoRepairThingi")
    os.makedirs(there, exist_ok=True)       # (an older version may not have this benchmark)
    for name in ("Program.cs", "MeshAutoRepairThingi.csproj"):
        shutil.copy(os.path.join(ra.BENCH_DIR, name), there)
    subprocess.run(["dotnet", "build", there, "-c", "Release", "-p:RunAnalyzers=false", "-v", "q"], check=True, stdout=subprocess.DEVNULL)


def write_canary(path):
    v1, t1 = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1)
    v2, t2 = ra._make_box_verts_tris(0.5, 0, 0, 1.5, 1, 1)
    ra.write_g3ar(path, *ra._merge_meshes(v1, t1, v2, t2))


def canary_ok(r):
    return r.get("verdict") == "right" and abs((r.get("out_signed_volume") or 0) - 1.5) < 1e-9


def planted_errors():
    """run branch: what file and result differ in, on made pairs with a known answer"""
    box = ra._make_box_verts_tris
    cube = box(0, 0, 0, 1, 1, 1)
    small, far = box(2, 0, 0, 2.15, 0.15, 0.15), box(2, 0, 0, 2.03, 0.03, 0.03)
    pairs = [("nothing", cube, cube, []),
             ("a side moved by a tenth of a cell", cube, box(0, 0, 0, 1, 1, 0.999), []),
             ("a body of 0.3 % is missing", ra._merge_meshes(*cube, *small), cube, ["lost", "outside", "part gone"]),
             ("a body of 0.003 % is flat", ra._merge_meshes(*cube, *far), ra._merge_meshes(*cube, *box(2, 0, 0, 2.03, 0.03, 0.0001)), ["part gone"]),
             ("a hollow space is filled", ra._merge_meshes(*cube, *box(0.3, 0.3, 0.3, 0.5, 0.5, 0.5, invert=True)), cube, ["added"]),
             ("a body is added", cube, ra._merge_meshes(*cube, *small), ["added surface"])]
    with tempfile.TemporaryDirectory(prefix="g3pe_") as td:
        a, b = os.path.join(td, "a.g3ar"), os.path.join(td, "b.g3ar")
        for name, file, result, expected in pairs:
            ra.write_g3ar(a, *file)
            ra.write_g3ar(b, *result)
            d = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "differ", a, b], 60)[0] or {}
            got = to_look({"verdict": "right", **d, "hd_out_to_in_rel": 0.4 if name == "a body is added" else 0})
            if got != expected:
                sys.exit(f"PLANTED ERROR NOT FOUND: {name}: {got}, expected {expected}: {d}")
    print(f"planted errors ok ({len(pairs)} pairs)", flush=True)


def run(cases, out, data, modes):
    if os.path.commonpath([os.path.abspath(data), ra.REPO_ROOT]) == ra.REPO_ROOT:
        sys.exit("--data must be outside the repository")
    os.makedirs(data, exist_ok=True)
    ra.run_selfcheck()
    prov = {k: v for k, v in ra._compute_provenance().items() if k != "library_dll_sha256"}
    print("selfcheck ok", json.dumps(prov), flush=True)

    def emit(w, row):
        if row.get("mode") == "robust":
            row["look"] = to_look(row)
        w.write(json.dumps(row) + "\n")
        w.flush()
        print("row|", json.dumps(row), flush=True)

    planted_errors()
    with open(cases) as f:
        todo = [json.loads(x) for x in f if x.strip()]
    with open(out, "w") as w, tempfile.TemporaryDirectory(prefix="g3rr_") as td:
        src = os.path.join(td, "in.g3ar")
        write_canary(src)
        row = repair_and_judge(src, "robust", td)
        emit(w, {"id": CANARY, "source": "canary", **row, **prov})
        if not canary_ok(row):
            sys.exit("CANARY FAILED: the run is invalid")
        for m in [m for m in modes if m in MESHFIX]:       # a closed box, stored as loose triangles, has to come through MeshFix as it is, or it was not run
            box = os.path.join(td, "box.g3ar")
            ra.write_g3ar(box, *loose(*ra._make_box_verts_tris(0, 0, 0, 1, 1, 1)))
            fixed = repair_and_judge(box, m, td)
            print("canary", m, fixed["verdict"], fixed.get("library"), flush=True)
            if fixed["verdict"] != "right":
                sys.exit(f"CANARY FAILED: {m} does not give a clean box back")
        paired = "robust_old" in modes      # (alone for a third version, whose rows are read beside those of the first run)
        if paired:
            old = repair_and_judge(src, "robust_old", td, True)
            print("old library", old.get("library"), old["verdict"], flush=True)
            if old.get("library") != OLD_SHA or row.get("library") == OLD_SHA or abs((old.get("out_signed_volume") or 0) - 1.5) > 1e-9:
                sys.exit("CANARY FAILED: the older library is not the one that was asked for, or it is wrong on the canary")
        for c in todo:
            head = {"id": c["id"], "idx": c["idx"], "source": c["source"]}
            f = os.path.join(data, os.path.basename(c["path"]))
            state, load = "", None
            if not ra._download_one(BASES[c["source"]] + c["path"], f):
                state = "not_fetched"
            else:
                load, _, late, crashed, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "load", f, "none", src], REPAIR_TIMEOUT_S)
                state = "load_timeout" if late else "load_failed" if crashed or not load or not load.get("load_ok") else "no_triangles" if load["tris"] == 0 else ""
            if os.path.exists(f):
                os.remove(f)
            if state:
                emit(w, {**head, "mode": "load", "verdict": state})
                continue
            measured = False
            damage, _, late, crashed, _ = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "damage", src], JUDGE_TIMEOUT_S)
            damage = {k: v for k, v in damage.items() if k.startswith("dmg_")} if isinstance(damage, dict) and not late and not crashed else {"dmg_error": "timeout" if late else "crash"}
            kind = group(damage)
            damage["group"] = kind
            if c.get("small") and (load["tris"] > SMALL or not hard(damage)):
                emit(w, {**head, "tris": load["tris"], "mode": "other", "verdict": "not_small" if load["tris"] > SMALL else "not_hard" if group(damage) not in ("large_hole", "turned", "unknown") else "not_in_group", **damage})
                continue
            if c.get("small") and points(damage) < 2:
                emit(w, {**head, "tris": load["tris"], "mode": "other", "verdict": "few_points", **damage})
                continue
            if c.get("small"):
                modes = ["robust"]
            if kind in ("large_hole", "turned") and c["id"] not in PILOT and not set(PAIR) <= set(modes):      # (run branch: only light damage is repaired; old against new: every file)
                emit(w, {**head, "tris": load["tris"], "mode": "other", "verdict": "not_in_group", **damage})
                continue
            if set(PAIR) <= set(modes) and same_result(src, td, w, emit, head, load, damage):      # (run branch: only what differs is judged)
                continue
            # (the first of two repairs may find the machine colder)
            for m in modes if c["idx"] % 2 == 0 else reversed(modes):
                row = repair_and_judge(src, m, td, False, c["id"])      # (run branch: with the measures of the places that differ)
                measured = measured or bool(row.get("vis_samples"))
                emit(w, {**head, "tris": load["tris"], **row, **damage})
            if not measured:        # (no result to judge: the file is measured against itself, so that it is not missing among the solids)
                j, ms, late, crashed, _ = ra._run_subprocess_json([ra.JUDGE_BIN, src, src], JUDGE_TIMEOUT_S)
                emit(w, {**head, "tris": load["tris"], "mode": "input", "verdict": "measured" if j and not late and not crashed else "not_measured", "ms": round(ms), **(j if j and not late and not crashed else {})})
    return 0


def load_rows(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for x in f:
                x = x[x.index("row| ") + 5:] if "row| " in x else x     # (a saved job log works too)
                if x.startswith("{"):
                    rows.append(json.loads(x))
    seen = {}
    for r in rows:
        if r["source"] != "canary":
            seen.setdefault((r["source"], r["id"], r["mode"]), r)
    return [r for r in rows if r["source"] == "canary"], list(seen.values())


def defects_in(r):
    return [k for k in ("boundary_edges", "nonmanifold_edges", "bowtie_verts", "inconsistent_edges", "dup_tris", "degen_tris", "outer_inverted_components", "exact_si_pairs") if r.get("in_" + k)]


def share(k, n):
    lo, hi = ra.wilson_ci(k, n)
    return f"{k} of {n} = {100.0 * k / n:.1f} % ({100 * lo:.1f} to {100 * hi:.1f})" if n else "0 of 0"


def summary(paths, planned=0, shards=0, without=()):
    """planned, shards: how many files and shards the run had; 0 if unknown. Returns 0, 2 (canary) or 3 (files or shards are missing)"""
    canary, rows = load_rows(paths)
    missing = [f"{planned - len({r['id'] for r in rows})} of {planned} files"] if planned and len({r["id"] for r in rows}) != planned else []
    missing += [f"{shards - len(canary)} of {shards} shards"] if shards and len(canary) != shards else []
    modes = {}
    for r in rows:
        modes.setdefault(r["id"], set()).add(r["mode"])
    ran = set().union(*modes.values()) & set(MODES)
    cut = sorted(i for i, m in modes.items() if not m & {"load", "other"} and not ran <= m)
    missing += [f"some modes of {', '.join(cut)}"] if cut else []
    if set(without) - set(modes):
        sys.exit(f"--without names files that are not in the rows: {sorted(set(without) - set(modes))[:5]}")
    rows = [r for r in rows if r["id"] not in without]
    bad_canary = not canary or not all(canary_ok(r) for r in canary)
    print(f"canary {CANARY}: {'FAIL or missing, the run is invalid' if bad_canary else f'PASS in {len(canary)} shards'}; commits {sorted({r['library_commit'] for r in canary})}\n")
    for source in sorted({r["source"] for r in rows}):
        rs = [r for r in rows if r["source"] == source]
        files = {r["id"] for r in rs}
        print(f"## {source}: {len(files)} files" + (f" of {planned} planned" if planned else "") + (f", {len(without)} ids left out" if without else ""))
        unread = [r for r in rs if r["mode"] == "load"]
        states = Counter(r["verdict"] for r in unread)
        if states:
            print("no repair was tried: " + ", ".join(f"{k} {v} ({', '.join(r['id'] for r in rs if r['mode'] == 'load' and r['verdict'] == k)})" for k, v in states.items()))
        facts = {r["id"]: r for r in rs if r.get("vis_samples")}      # (the measures of the input are the same in every mode)
        solid = {i for i, r in facts.items() if r["vis_two_sided"] <= SOLID_SHARE}
        broken = {i for i, r in facts.items() if defects_in(r)}
        hidden = files - set(facts)
        print("settings that ran: " + ", ".join(m for m in MODES if m in ran))
        print(f"inputs that the judge could measure {len(facts)} (the other {len(hidden)} count as all files and as files with a defect): with a defect {len(broken)}, solids (at least half of the seen surface is seen from one side only) {len(solid)}\n")
        for mode in MODES:
            mr = [r for r in rs if r["mode"] == mode]
            if not mr:
                continue
            print(f"### {source}, {mode}")
            for name, sub in (("all files", mr + unread), ("files with a defect", [r for r in mr + unread if r["id"] in broken | hidden]), ("solids", [r for r in mr if r["id"] in solid]),
                              ("solids and all files that could not be measured (the lowest value for solids)", [r for r in mr + unread if r["id"] in solid | hidden]), ("solids with a defect", [r for r in mr if r["id"] in solid & broken])):
                print(f"- right, {name}: {share(sum(r['verdict'] == 'right' for r in sub), len(sub))}")
            ok = [r for r in mr if r["verdict"] == "right"]
            wrong = [r for r in mr if r["verdict"] not in NOT_WRONG]
            blind = [r for r in ok if not r.get("wn_iou_valid")]
            print(f"- right, but the inside was not compared because the directions of the faces in the file contradict each other or enclose too little: {len(blind)} of {len(ok)}"
                  + (f" ({', '.join(r['id'] for r in blind)})" if blind else ""))
            if mode in PAIR:
                silent = [r for r in wrong if r.get("marks", "None") == "None"]
                print(f"- reported as a success but wrong: {share(len(wrong), len(mr + unread))}; without any mark (silent): {share(len(silent), len(mr + unread))}; right results that carry a mark: {sum(r.get('marks', 'None') != 'None' for r in ok)}")
                print("- made by: " + ", ".join(f"{k} {v} ({sum(r['verdict'] == 'right' for r in mr if r.get('path') == k)} right)" for k, v in Counter(r.get("path", "no answer") for r in mr).most_common()))
            else:
                print(f"- reported as a success but wrong: {share(len(wrong), len(mr + unread))}")
            coarse = [r for r in mr if "coarse" in r]
            if coarse:
                print(f"- with the measure of earlier runs (only surface farther than 1 % of the diagonal counts as lost) right: {share(sum(r['coarse'] == 'right' for r in coarse), len(mr + unread))}")
            look = [r for r in mr if r["verdict"] in LOOK]
            if look:
                print(f"- to be looked at, not counted as right: {len(look)} of {len(mr + unread)}; if all of them are right, all files: {share(len(ok) + len(look), len(mr + unread))}. "
                      + "; ".join(f"{r['id']} {r['verdict']}" + (" SILENT" if r.get("marks", "None") == "None" else "") for r in look))
            ms = sorted(r["ms"] for r in mr)
            lost = sum(r["ms"] for r in mr if r["verdict"] in ("timeout", "crash", "not_judged"))
            print(f"- time: median {ms[len(ms) // 2] / 1000:.2f} s, above 20 s {sum(m > 20000 for m in ms)}, share of the time without a result {100.0 * lost / max(1, sum(ms)):.0f} %\n")
            print("| verdict | files | silent | median triangles | examples (id, detail) |\n|---|---|---|---|---|")
            for v, n in Counter(r["verdict"] for r in mr).most_common():
                sub = [r for r in mr if r["verdict"] == v]
                tris = sorted(r["tris"] for r in sub)
                quiet = sum(r.get("marks", "None") == "None" for r in sub) if mode in PAIR and v not in NOT_WRONG else ""
                ex = "" if v == "right" else "; ".join(f"{r['id']} {r.get('reason') or r['detail']}" for r in sub[:6])
                print(f"| {v} | {n} | {quiet} | {tris[len(tris) // 2]} | {ex} |")
            print()
    against_meshfix(rows)
    if missing:
        print("INCOMPLETE, no rate may be taken from this run: missing are " + " and ".join(missing))
    return 2 if bad_canary else 3 if missing else 0


def against_meshfix(rows):
    """our repair against the better of MeshFix's two ways on the same files, per group of damage (the bar of #4466: right at least as often)"""
    by = {}
    for r in rows:
        by.setdefault((r["source"], r["id"]), {})[r["mode"]] = r
    pairs_ = [(k[0], m.get("robust", {}), [m[x] for x in MESHFIX if x in m]) for k, m in by.items()]
    pairs_ = [(source, ours, theirs) for source, ours, theirs in pairs_ if ours and theirs]
    if not pairs_:
        return
    print("## Against MeshFix on the same files\n")
    print("| list | damage | files | ours right | MeshFix right, better way | only ours | only MeshFix |\n|---|---|---:|---:|---:|---:|---:|")
    groups = sorted({(source, ours.get("group", "unknown")) for source, ours, _ in pairs_}) + sorted({(source, "all") for source, _, _ in pairs_})
    for source, kind in groups:
        mine = [(ours["verdict"] == "right", any(t["verdict"] == "right" for t in theirs)) for s, ours, theirs in pairs_ if s == source and kind in ("all", ours.get("group", "unknown"))]
        print(f"| {source} | {kind} | {len(mine)} | {sum(a for a, _ in mine)} | {sum(b for _, b in mine)} | {sum(a and not b for a, b in mine)} | {sum(b and not a for a, b in mine)} |")
    print()


def mcnemar(won, lost):
    """the exact two-sided p value: were won and lost files equally likely"""
    n = won + lost
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(min(won, lost) + 1)) / 2 ** n) if n else 1.0


CLEAR_NET, CLEAR_P = 9, 0.05        # (registered on #4098 for 300 files: 3 points, and no accident)


def pairs(paths):
    """new against old on the same files; right by the judge alone (verdict_without_marks), a refusal and a file over the time limit count as not right in both"""
    _, rows = load_rows(paths)
    for source in sorted({r["source"] for r in rows}):
        new, old = ({r["id"]: r for r in rows if r["source"] == source and r["mode"] == m} for m in PAIR)
        if not new:
            continue
        both, files = sorted(set(new) & set(old)), len({r["id"] for r in rows if r["source"] == source})
        ok = lambda r: r["plain"] == "right"
        won, lost = [i for i in both if ok(new[i]) and not ok(old[i])], [i for i in both if ok(old[i]) and not ok(new[i])]
        p = mcnemar(len(won), len(lost))
        print(f"## {source}: new against old on {len(both)} files ({files - len(both)} of {files} files could not be read)")
        print("| | old | new |\n|---|---|---|")
        count = lambda what: f"{sum(what(old[i]) for i in both)} | {sum(what(new[i]) for i in both)}"
        wrong = lambda r: r["verdict"] not in NOT_WRONG
        print("| right (of all files) | " + " | ".join(share(sum(ok(d[i]) for i in both), files) for d in (old, new)) + " |")
        print("| reported as a success but wrong | " + count(wrong) + " |")
        print("| of these without any mark | " + count(lambda r: wrong(r) and r.get("marks", "None") == "None") + " |")
        print("| to be looked at | " + count(lambda r: r["verdict"] in LOOK) + " |")
        print("| refused | " + count(lambda r: r["verdict"] == "refused") + " |")
        print("| no answer in time, crash, not judged | " + count(lambda r: r["verdict"] in ("timeout", "crash", "not_judged")) + " |")
        done = [i for i in both if all(d[i]["verdict"] not in ("timeout", "crash") for d in (old, new))]
        times = [sorted(d[i]["ms"] for i in done) for d in (old, new)]
        if done:
            print("| time of the files that both finish: sum, median (s) | " + " | ".join(f"{sum(t) / 1000:.0f}, {t[len(t) // 2] / 1000:.2f}" for t in times) + " |")
        print(f"\nwon {len(won)}: {', '.join(won)}\nlost {len(lost)}: {', '.join(lost)}")
        clear = len(won) - len(lost) >= CLEAR_NET and p <= CLEAR_P
        print(f"net {len(won) - len(lost):+d} of {files} files, exact McNemar p = {p:.3f}" + (f": {'CLEARLY BETTER' if clear else 'not clearly better'} (bar: net {CLEAR_NET} or more and p <= {CLEAR_P})" if source == "web" and files == 300 else ""))
        changed = Counter((old[i]["plain"], new[i]["plain"]) for i in both if old[i]["plain"] != new[i]["plain"])
        print("changed: " + ("; ".join(f"{a} to {b} {n}" for (a, b), n in changed.most_common()) or "none") + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--source", choices=sorted(LISTS), required=True); p.add_argument("--first", type=int, default=0)
    p.add_argument("--count", type=int, default=5); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1); p.add_argument("--ids", default="")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("rows"); p.add_argument("--data", required=True); p.add_argument("--modes", default="robust,robust_old")
    p = sp.add_parser("summary"); p.add_argument("rows", nargs="+"); p.add_argument("--planned", type=int, default=0)
    p.add_argument("--shards", type=int, default=0); p.add_argument("--without", default="", help="ids to leave out, separated by commas")
    p = sp.add_parser("meshfix-tool"); p.add_argument("mode", choices=sorted(MESHFIX)); p.add_argument("input"); p.add_argument("out")
    a = ap.parse_args(argv)
    if a.cmd == "meshfix-tool":
        return meshfix_tool(a.mode, a.input, a.out)
    if a.cmd == "plan":
        plan(a.out, a.source, a.first, a.count, a.shard, a.shards, [i for i in a.ids.replace(" ", "").split(",") if i])
        return 0
    if a.cmd == "run":
        modes = a.modes.split(",")
        if any(m not in MODES for m in modes):
            sys.exit(f"modes are {MODES}")
        if "robust_old" in modes and any(json.loads(x).get("small") for x in open(a.cases) if x.strip()):
            modes = ["robust"]
        if "robust_old" in modes and not os.path.exists(OLD_DLL):
            build_old()
        global REPAIR_TIMEOUT_S, JUDGE_TIMEOUT_S
        REPAIR_TIMEOUT_S = JUDGE_TIMEOUT_S = 1800.0      # (run branch: the slow ones are to end)
        return run(a.cases, a.rows, a.data, modes)
    if any(r["mode"] == "robust_old" for r in load_rows(a.rows)[1]):
        pairs(a.rows)
    return summary(a.rows, a.planned, a.shards, {i for i in a.without.replace(" ", "").split(",") if i})


if __name__ == "__main__":
    sys.exit(main())
