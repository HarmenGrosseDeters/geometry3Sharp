#!/usr/bin/env python3
"""Do our readers return what a file says? (release check, #3423) StandardMeshReader against trimesh (MIT), triangle by triangle.

  written  random Thingi10K models, written by trimesh in every format that we read (so the writer is not ours), then read by us and by trimesh
  real     files as people made them: random Thingi10K files (STL; "obj" takes all OBJ, OFF and PLY files of the set) and random web models (GLB)

  read_formats.py plan  cases.jsonl --kind written|stl|obj|glb --first N --count N [--shard 0 --shards 4]
  read_formats.py run   cases.jsonl rows.jsonl --data DIR        (DIR outside the repository; each file is fetched, used and deleted)
  read_formats.py summary rows*.jsonl [--planned N --shards N]
  read_formats.py clean raw.jsonl rows.jsonl                     (rows of run_group_a.py without the texts of readers and programs)
  read_formats.py complete --shards N --cases cases*.jsonl --rows rows*.jsonl      (does every planned case have a row?)
  read_formats.py selfcheck

A row holds ids, counts, shares, times and verdicts: no geometry, no path, no text of a reader (it could quote the file).
"""
import argparse
import csv
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import time
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_group_a as ga

LISTS = {"thingi": "random_order.csv", "web": "web_random_order.csv"}
BASES = {"thingi": f"{ga.tp.BASE}/resolve/main/", "web": "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"}
WRITTEN = ("obj", "stl_ascii", "stl_bin", "off", "ply_ascii", "ply_bin", "3mf", "gltf", "glb")
EXT = {"stl_ascii": "stl", "stl_bin": "stl", "ply_ascii": "ply", "ply_bin": "ply"}
TIMEOUT_S = 120
CANARY = "canary-boxes"


def plan(out, kind, first, count, shard=0, shards=1):
    source = "web" if kind == "glb" else "thingi"
    with open(os.path.join(ga.REPO, "demos", "PrintPrep", "data", LISTS[source]), newline="", encoding="utf-8") as f:
        rows = [{"idx": i, "source": source, "kind": kind, "id": r["file_id"], "path": r["path"]} for i, r in enumerate(csv.DictReader(f))]
    if kind == "obj":
        rows = [r for r in rows if os.path.splitext(r["path"])[1].lower() in (".obj", ".off", ".ply")]
    if first < 0 or count < 1 or first + count > len(rows):
        sys.exit(f"{len(rows)} files: first {first} and count {count} do not fit")
    rows = rows[first:first + count][shard::shards]
    with open(out, "w") as w:
        for r in rows:
            w.write(json.dumps(r) + "\n")
    print(f"{len(rows)} files ({kind}, shard {shard} of {shards})")
    return rows


def box(x):
    v = np.array([[x + a, b, c] for a in (0.0, 1.0) for b in (0.0, 1.0) for c in (0.0, 1.0)])
    f = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return v, f


def write_with_trimesh(V, F, fmt, folder):
    """the path of the file"""
    import trimesh
    m = trimesh.Trimesh(vertices=V, faces=F, process=False, validate=False)
    path = os.path.join(folder, "in." + EXT.get(fmt, fmt))
    if fmt == "gltf":
        for name, data in trimesh.exchange.gltf.export_gltf(trimesh.Scene(m)).items():
            p = os.path.join(folder, os.path.basename(name))
            with open(p, "wb") as w:
                w.write(data)
            if name.endswith(".gltf"):
                path = p
        return path
    if fmt == "stl_ascii":
        data = m.export(file_type="stl_ascii")
    elif fmt == "ply_ascii":
        data = m.export(file_type="ply", encoding="ascii")
    elif fmt == "obj":
        data = m.export(file_type="obj", digits=17)
    elif fmt == "off":
        data = m.export(file_type="off", digits=17)
    else:
        data = m.export(file_type=EXT.get(fmt, fmt))
    with open(path, "wb") as w:
        w.write(data.encode() if isinstance(data, str) else data)
    return path


def distinct(T):
    """the triangles without the ones with two equal corners, each once (same corners, same direction); also how many were repeats"""
    if len(T) == 0:
        return np.zeros((0, 9)), 0
    _, rep = ga.tri_areas_and_degen(T)
    equal = np.all(T[:, 0] == T[:, 1], axis=1) | np.all(T[:, 1] == T[:, 2], axis=1) | np.all(T[:, 2] == T[:, 0], axis=1)
    rows = ga._canonical_cyclic_rows(T[~equal])
    u = np.unique(rows, axis=0) if len(rows) else np.zeros((0, 9))
    return u, len(rows) - len(u)


def row_keys(R):
    return set(map(bytes, np.ascontiguousarray(R, dtype="<f8").reshape(-1, 9)))


def area(R):
    return float(ga.tri_areas_and_degen(R.reshape(-1, 3, 3))[0].sum())


def height(R):
    """the largest height of the triangles over their longest side"""
    if len(R) == 0:
        return 0.0
    T = R.reshape(-1, 3, 3)
    side = np.max([np.linalg.norm(T[:, i] - T[:, i - 1], axis=1) for i in range(3)], axis=0)
    return float(np.max(2.0 * ga.tri_areas_and_degen(T)[0] / np.maximum(side, 1e-300)))


def unmatched_within(A, B, tol):
    """the rows of A without a triangle of B whose corners, in the same direction, are within tol"""
    if len(A) == 0 or len(B) == 0:
        return A
    from scipy.spatial import cKDTree
    TB = B.reshape(-1, 3, 3)
    tree = cKDTree(np.concatenate([TB[:, p].reshape(-1, 9) for p in ([0, 1, 2], [1, 2, 0], [2, 0, 1])]))
    d, _ = tree.query(A, k=1, p=np.inf, distance_upper_bound=tol * (1 + 1e-9))
    return A[~np.isfinite(d)]


def polygons(path, ext):
    """(faces with more than 3 corners, faces with more than 256) of an OBJ, OFF or PLY file; None if this simple reading cannot tell"""
    many = huge = 0
    with open(path, "rb") as f:
        data = f.read()
    if ext == "obj":
        for line in data.splitlines():
            if line[:2] in (b"f ", b"f\t"):
                n = len(line.split(b"#")[0].split()) - 1
                many += n > 3
                huge += n > 256
        return many, huge
    try:
        if ext == "off":
            t = [x.split(b"#")[0].split() for x in data.splitlines()]
            t = [x for x in t if x]
            if t[0][0].upper().endswith(b"OFF"):
                t[0] = t[0][1:]
                t = t if t[0] else t[1:]
            nv, nf = int(t[0][0]), int(t[0][1])
            sizes = [int(x[0]) for x in t[1 + nv:1 + nv + nf]]
        else:
            head, body = re.split(rb"end_header\r?\n", data, maxsplit=1)
            kinds = [x.split() for x in head.splitlines()]
            if [b"format", b"ascii", b"1.0"] not in kinds:
                return None     # (binary: whoever reads the row looks at the triangle counts)
            elements = [(x[1], int(x[2])) for x in kinds if x[:1] == [b"element"]]
            at = sum(n for name, n in elements[:[name for name, _ in elements].index(b"face")])
            sizes = [int(x.split()[0]) for x in body.splitlines()[at:at + dict(elements)[b"face"]]]
    except (ValueError, IndexError, KeyError):
        return None
    return sum(n > 3 for n in sizes), sum(n > 256 for n in sizes)


def glb_features(path):
    """what a GLB file uses that trimesh and our reader may read differently: names of extensions that change the geometry, skins, morph targets"""
    try:
        with open(path, "rb") as f:
            if f.read(4) != b"glTF":
                return []
            f.read(8)
            n = struct.unpack("<I", f.read(4))[0]
            f.read(4)
            g = json.loads(f.read(n))
    except (OSError, ValueError, struct.error):
        return []
    except RecursionError:
        return ["not_understood"]
    try:
        return _glb_features(g)
    except (TypeError, AttributeError):     # (JSON of another shape than the format says)
        return ["not_understood"]


def _glb_features(g):
    out = [e for e in g.get("extensionsRequired", []) if isinstance(e, str) and ("mesh" in e or "draco" in e)]
    if any("skin" in x for x in g.get("nodes", [])):
        out.append("skin")
    if any("targets" in p for m in g.get("meshes", []) for p in m.get("primitives", [])):
        out.append("morph")
    if any(p.get("mode", 4) not in (4,) for m in g.get("meshes", []) for p in m.get("primitives", [])):
        out.append("not_only_triangles")
    return out


def compare(ours, ref):
    """verdict of our triangles against those of the file. ours, ref: (n, 3, 3)"""
    out = {"tris": len(ours), "ref_tris": len(ref)}
    if not np.isfinite(ref).all():
        return {**out, "verdict": "not_judged", "reason": "file_not_finite"}
    if not np.isfinite(ours).all():
        return {**out, "verdict": "wrong", "reason": "not_finite"}
    A, ra = distinct(ours)
    B, rb = distinct(ref)
    flat, ref_flat = len(ours) - len(A) - ra, len(ref) - len(B) - rb       # (triangles with two equal corners)
    out.update(ref_repeats=rb, repeats=ra)
    if len(B) and (ra > rb or flat > ref_flat):       # (they may go, but none may come)
        return {**out, "verdict": "wrong", "reason": "repeats_added" if ra > rb else "flat_triangles_added"}
    if len(B) and (len(ours) > len(ref) or len(A) > len(B)):       # (near repeats and slivers would find a partner below; a dropped repeat makes no room for them)
        return {**out, "verdict": "wrong", "reason": "triangles_added"}
    if len(B) == 0:     # (nothing to compare with: we may have read what trimesh skips)
        return {**out, "verdict": "both_empty" if len(A) == 0 else "look", "reason": "no_triangles" if len(A) == 0 else "only_we_read_triangles"}
    ka, kb = row_keys(A), row_keys(B)
    keep = lambda R, other: R[[bytes(x) not in other for x in np.ascontiguousarray(R, dtype="<f8")]] if len(R) else R
    lost, extra = keep(B, kb & ka), keep(A, ka & kb)
    out["exact"] = len(lost) == 0 and len(extra) == 0
    if out["exact"]:
        return {**out, "verdict": "right", "reason": "ok"}
    p = B.reshape(-1, 3)
    diag = float(np.linalg.norm(p.max(0) - p.min(0)))
    tol = 1e-6 * diag
    lost, extra = unmatched_within(lost, A, tol), unmatched_within(extra, B, tol)
    total = area(B)
    out.update(lost=len(lost), extra=len(extra), lost_area=area(lost) / total if total > 0 else 0.0, extra_area=area(extra) / total if total > 0 else 0.0,
               area_change=(area(A) - total) / total if total > 0 else 0.0)
    if len(lost) == 0 and len(extra) == 0:
        return {**out, "verdict": "right", "reason": "ok_within_1e-6_diagonal"}
    if out["lost_area"] < 1e-9 and out["extra_area"] < 1e-9 and max(height(lost), height(extra)) <= tol:
        return {**out, "verdict": "right", "reason": "only_slivers_differ"}
    return {**out, "verdict": "wrong", "reason": "triangles_lost" if len(extra) == 0 else "triangles_added" if len(lost) == 0 else "triangles_differ"}


def judge(path, fmt, work):
    """one file: our reader in its own process, trimesh here"""
    ext = os.path.splitext(path)[1].lower().lstrip(".")
    row = {"format": fmt}
    out = os.path.join(work, "ours.bin")
    if os.path.exists(out):
        os.remove(out)
    try:
        p = subprocess.run(["dotnet", ga.TOOL, "read", path, out], capture_output=True, text=True, errors="replace", timeout=TIMEOUT_S)
    except subprocess.TimeoutExpired:
        return {**row, "verdict": "timeout", "reason": "our_reader"}
    lines = [x for x in p.stdout.splitlines() if x.startswith("{")]
    info = json.loads(lines[-1]) if lines else {}
    if p.returncode != 0 or "crash" in info or not info:
        return {**row, "verdict": "crash", "reason": info.get("crash", "no_answer").split(":")[0]}
    row.update({k: info[k] for k in ("code", "said", "refused_tris", "parts", "read_ms")})
    if ext in ("obj", "off", "ply"):
        n = polygons(path, ext)
        row["polygons"], row["polygons_over_256"] = n if n else (None, None)
    if ext == "glb":
        row["features"] = glb_features(path)
    try:
        with ga._time_limit(TIMEOUT_S):
            V, F = ga.load_with_trimesh(path, ext if ext in ("3mf", "gltf", "glb") else fmt)
            ref = V[F] if len(F) else np.zeros((0, 3, 3))
            err = None
    except ga._CaseTimeout:
        return {**row, "verdict": "not_judged", "reason": "trimesh_timeout"}
    except ImportError as e:    # (a fault of this environment, not of the file)
        raise SystemExit(f"a package that trimesh needs is missing: {e.name or e}")
    except Exception as e:      # (the reference refuses the file: whatever it raises)
        ref, err = None, type(e).__name__
    if info["code"] != "Ok":
        row["verdict"], row["reason"] = ("refused_by_both", err) if err else ("refused_empty", "no_triangles") if len(ref) == 0 else ("refused", info["code"])
        return row
    if err:
        return {**row, "verdict": "not_judged", "reason": "trimesh_" + err}
    ours = np.zeros((0, 3, 3))
    if os.path.exists(out):
        V, F = ga.read_raw_bin(out)
        ours = V[F] if len(F) else ours
    try:
        with ga._time_limit(TIMEOUT_S):
            row.update(compare(ours, ref))
    except ga._CaseTimeout:
        return {**row, "verdict": "not_judged", "reason": "compare_timeout"}
    except Exception as e:
        return {**row, "verdict": "not_judged", "reason": "compare_" + type(e).__name__}
    # a difference that the file's own content explains and that this comparison cannot settle; it is counted apart and looked at by hand
    if row["verdict"] == "wrong" and (row.get("polygons") or row.get("features")):
        row["verdict"] = "look"
    return row


def selfcheck():
    """known answers and planted faults; returns the list of failures"""
    bad = []
    v, f = box(0.0)
    w, g = box(2.0)
    T = np.concatenate([v[f], w[g]])

    def want(name, got, verdict, reason=None):
        if got["verdict"] != verdict or (reason and got["reason"] != reason):
            bad.append(f"{name}: {got}")
    want("same", compare(T.copy(), T), "right", "ok")
    want("other order and start corner", compare(T[::-1][:, [1, 2, 0]], T), "right", "ok")
    want("one triangle lost", compare(T[1:], T), "wrong", "triangles_lost")
    want("one triangle added", compare(T, T[1:]), "wrong", "triangles_added")
    want("one triangle turned", compare(np.concatenate([T[:1][:, [0, 2, 1]], T[1:]]), T), "wrong", "triangles_differ")
    want("moved by 1e-9", compare(T + 1e-9, T), "right", "ok_within_1e-6_diagonal")
    want("moved by 1e-3", compare(T + 1e-3, T), "wrong", "triangles_differ")
    want("other diagonal of a side", compare(np.concatenate([v[[[0, 1, 2], [1, 3, 2]]], T[2:]]), T), "wrong", "triangles_differ")
    want("a repeated triangle dropped", compare(T, np.concatenate([T, T[:1]])), "right", "ok")
    want("a second body lost", compare(v[f], T), "wrong", "triangles_lost")
    want("sliver left out", compare(T, np.concatenate([T, [[[0, 0, 0], [1, 0, 0], [0.5, 1e-13, 0]]]])), "right", "only_slivers_differ")
    want("nothing read", compare(np.zeros((0, 3, 3)), T), "wrong", "triangles_lost")
    with tempfile.TemporaryDirectory(prefix="g3_rc_") as td:
        V, F = np.concatenate([v, w]), np.concatenate([f, g + 8])
        for fmt in WRITTEN:
            d = os.path.join(td, fmt)
            os.makedirs(d)
            r = judge(write_with_trimesh(V, F, fmt, d), fmt, td)
            if r["verdict"] != "right" or r["ref_tris"] != 24 or r["tris"] != 24:
                bad.append(f"two boxes as {fmt}: {r}")
        p = os.path.join(td, "cut.stl")
        with open(p, "wb") as x:        # (a header that promises 24 triangles, and 10 of them)
            x.write(b"x" * 80 + struct.pack("<I", 24) + b"".join(struct.pack("<12fH", 0, 0, 0, *t.ravel(), 0) for t in T[:10]))
        r = judge(p, "stl", td)
        if r.get("code", "Ok") == "Ok" and not r.get("said"):      # (whatever trimesh makes of it)
            bad.append(f"a cut off STL file was read without a word: {r}")
        p = os.path.join(td, "latin.stl")
        with open(p, "wb") as x:        # (a name that is not UTF-8)
            x.write(b"solid K\xf6rper\n" + b"".join(b"facet normal 0 0 0\nouter loop\n" + b"".join(b"vertex %r %r %r\n" % tuple(map(float, c)) for c in t) + b"endloop\nendfacet\n" for t in T) + b"endsolid K\xf6rper\n")
        want("a name that is not UTF-8", judge(p, "stl", td), "right", "ok")
        p = os.path.join(td, "material.obj")
        with open(p, "w") as x:         # (trimesh needs pillow for texture coordinates and a material)
            x.write("mtllib gone.mtl\nvt 0 0\n" + "".join("v %r %r %r\n" % tuple(map(float, c)) for c in V) + "usemtl a\n" + "".join("f %d/1 %d/1 %d/1\n" % tuple(t + 1) for t in F))
        want("texture coordinates and a missing material file", judge(p, "obj", td), "right", "ok")
    return bad


def run(cases, out, data):
    if os.path.commonpath([os.path.abspath(data), ga.REPO]) == ga.REPO:
        sys.exit("--data must be outside the repository")
    os.makedirs(data, exist_ok=True)
    prov = {"commit": ga.git_sha(), "script_sha256": ga.file_sha256(os.path.abspath(__file__))}
    failed = selfcheck()
    print("selfcheck", "FAILED " + "; ".join(failed) if failed else "ok", json.dumps(prov), flush=True)
    if failed:
        sys.exit(1)

    def emit(w, row):
        w.write(json.dumps(row) + "\n")
        w.flush()
        print("row|", json.dumps(row), flush=True)

    with open(cases) as f:
        todo = [json.loads(x) for x in f if x.strip()]
    with open(out, "w") as w, tempfile.TemporaryDirectory(prefix="g3_rf_") as td:
        emit(w, {"id": CANARY, "kind": "canary", "verdict": "right", **prov})      # (the selfcheck reads two boxes in every format)
        for c in todo:
            head = {k: c[k] for k in ("id", "idx", "source", "kind")}
            path = os.path.join(data, os.path.basename(c["path"]))
            t0 = time.monotonic()
            try:
                ga.tp.fetch_file(BASES[c["source"]] + c["path"], path)
            except Exception as e:
                emit(w, {**head, "format": "" if c["kind"] == "written" else os.path.splitext(path)[1].lower().lstrip("."), "verdict": "not_fetched", "reason": type(e).__name__})
                continue
            if c["kind"] != "written":
                fmt = os.path.splitext(path)[1].lower().lstrip(".")
                emit(w, {**head, **judge(path, fmt, td), "case_s": round(time.monotonic() - t0, 1)})
                os.remove(path)
                continue
            try:
                V, F = ga.load_with_trimesh(path, os.path.splitext(path)[1].lower().lstrip("."))
                state = "no_triangles" if len(F) == 0 else "too_large" if len(F) > ga.MAX_TRIS_WRITERS else ""
            except Exception as e:
                state = "trimesh_" + type(e).__name__
            os.remove(path)
            if state:
                emit(w, {**head, "format": "", "verdict": "no_input", "reason": state})
                continue
            for fmt in WRITTEN:
                with tempfile.TemporaryDirectory(prefix="g3_rw_") as d:
                    try:
                        path = write_with_trimesh(V, F, fmt, d)
                    except Exception as e:
                        emit(w, {**head, "format": fmt, "verdict": "not_judged", "reason": "trimesh_writes_" + type(e).__name__})
                        continue
                    emit(w, {**head, **judge(path, fmt, td)})


TEXTS = {"message", "our_msg", "load_error", "error", "warnings", "lib3mf_err", "ref_err", "exception", "detail"}


def clean_row(x, key=""):
    """a row of run_group_a.py without the texts of readers, writers and programs, which can quote a file or name a folder: the type of an exception stays"""
    if isinstance(x, dict):
        crash = x.get("verdict") == "crash" or x.get("status") == "crash"
        return {k: clean_row(v, "error" if crash and k == "reason" else k) for k, v in x.items()}
    if key in TEXTS and x:
        if isinstance(x, list):
            return len(x)
        words = re.match(r"(driver_crash|writer_exception|reader_exception)?:?([A-Za-z_.]*(Error|Exception|Expired))?(?=:|$)", str(x))
        return words.group(0) if words and words.group(0) else "text"
    return [clean_row(v, key) for v in x] if isinstance(x, list) else x


def clean(raw, out):
    with open(raw, encoding="utf-8") as f, open(out, "w") as w:
        for x in f:
            line = json.dumps(clean_row(json.loads(x)))
            w.write(line + "\n")
            print("row|", line)


def complete(cases, rows, shards):
    """the planned cases without a row, by the fields that name a case; 3 if any case or shard is missing"""
    name = lambda r: tuple(str(r.get(k)) for k in ("id", "split", "regime"))
    def read(paths):
        return [json.loads(x) for p in paths for x in Path(p).read_text(encoding="utf-8").splitlines() if x.startswith("{")]
    found = read(rows)
    want, got = set(map(name, read(cases))), set(map(name, found))
    lost = sorted(want - got)
    bad = len(cases) != shards or len(rows) != shards or lost or not want
    none = ("missing_input", "input_unreadable", "ref_unsupported", "refused_invalid", "no_mesh_geometry", "timeout", "crash")
    empty = [f"{r['id']} {r.get('regime', '')} {r.get('status') or r.get('verdict')}" for r in found if r.get("status", "") in none or r.get("verdict") in none]
    print(f"{len(want)} cases planned in {len(cases)} of {shards} shards, {len(want & got)} have a row. {len(empty)} of them without a result (the tables below leave some of these out of their totals; a rate of all files counts them as not right): {', '.join(empty) or 'none'}" + ("" if not bad else "\nINCOMPLETE, no rate may be taken from this run: " + ", ".join(" ".join(x) for x in lost[:20])))
    return 3 if bad else 0


def summary(paths, planned=0, shards=0):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for x in f:
                x = x[x.index("row| ") + 5:] if "row| " in x else x
                if x.startswith("{"):
                    rows.append(json.loads(x))
    canary = [r for r in rows if r["kind"] == "canary"]
    print(f"selfcheck in {len(canary)}" + (f" of {shards}" if shards else "") + f" shards; commits {sorted({r['commit'] for r in canary})}\n")
    seen = {}
    for r in rows:
        if r["kind"] != "canary":
            seen.setdefault((r["kind"], r["id"], r["format"]), r)
    rows = list(seen.values())
    files = {r["id"] for r in rows}
    formats = {}
    for r in rows:
        if r["kind"] == "written":
            formats.setdefault(r["id"], set()).add(r["format"])
    cut = sorted(i for i, f in formats.items() if "" not in f and f != set(WRITTEN))
    no_file = [r for r in rows if r["verdict"] in ("not_fetched", "no_input")]
    print("| files | format | judged | right of the judged (95 % Wilson) | right of all files that hold triangles | wrong | refused | crash or time-out | look by hand | both refuse or empty | not judged | median ms | slowest ms |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for kind, fmt in sorted({(r["kind"], r["format"]) for r in rows if r["format"]}):
        sub = [r for r in rows if r["kind"] == kind and r["format"] == fmt]
        c = Counter(r["verdict"] for r in sub)
        n = sum(c[v] for v in ("right", "wrong", "refused", "crash", "timeout", "look"))
        lo, hi = ga.wilson(c["right"], n)
        every = len(sub) + sum(r["kind"] == kind and not r["format"] for r in no_file) - c["both_empty"] - c["refused_empty"]
        ms = sorted(r["read_ms"] for r in sub if "read_ms" in r) or [0]
        print(f"| {'written by trimesh' if kind == 'written' else 'real'} | {fmt} | {n} | {c['right']} ({lo:.1f} to {hi:.1f} %) | {c['right']} of {every} | {c['wrong']} | {c['refused']} | {c['crash'] + c['timeout']} | {c['look']} | "
              f"{c['refused_by_both'] + c['refused_empty'] + c['both_empty']} | {c['not_judged'] + c['not_fetched']} | {ms[len(ms) // 2]:.0f} | {ms[-1]:.0f} |")
    if no_file:
        print("\nfiles without a result: " + ", ".join(f"{r['id']} {r['reason']}" for r in no_file))
    print("\nnot right:")
    for r in rows:
        if r["verdict"] not in ("right", "not_fetched", "no_input"):
            print("  " + json.dumps({k: v for k, v in r.items() if k not in ("source", "idx", "case_s")}))
    if (planned and len(files) != planned) or (shards and len(canary) != shards) or cut:
        print(f"\nINCOMPLETE, no rate may be taken from this run: {len(files)} of {planned} files, {len(canary)} of {shards} shards, some formats missing: {', '.join(cut) or 'none'}")
        return 3
    return 0 if canary else 2


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--kind", choices=("written", "stl", "obj", "glb"), required=True); p.add_argument("--first", type=int, default=0)
    p.add_argument("--count", type=int, default=5); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("rows"); p.add_argument("--data", required=True)
    p = sp.add_parser("summary"); p.add_argument("rows", nargs="+"); p.add_argument("--planned", type=int, default=0); p.add_argument("--shards", type=int, default=0)
    p = sp.add_parser("clean"); p.add_argument("raw"); p.add_argument("out")
    p = sp.add_parser("complete"); p.add_argument("--shards", type=int, required=True); p.add_argument("--cases", nargs="+", required=True); p.add_argument("--rows", nargs="+", required=True)
    sp.add_parser("selfcheck")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        plan(a.out, a.kind, a.first, a.count, a.shard, a.shards)
    elif a.cmd == "run":
        run(a.cases, a.rows, a.data)
    elif a.cmd == "summary":
        return summary(a.rows, a.planned, a.shards)
    elif a.cmd == "clean":
        clean(a.raw, a.out)
    elif a.cmd == "complete":
        return complete(a.cases, a.rows, a.shards)
    else:
        bad = selfcheck()
        print("\n".join(bad) if bad else "SELFCHECK OK")
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
