#!/usr/bin/env python3
"""Do our readers return what a file says? (release check, #3423) StandardMeshReader against trimesh (MIT), triangle by triangle.

  written  random Thingi10K models, written by trimesh in every format that we read (so the writer is not ours), then read by us and by trimesh
  real     files as people made them: random Thingi10K files (STL; "obj" takes all OBJ, OFF and PLY files of the set) and random web models (GLB)

  read_formats.py plan  cases.jsonl --kind written|stl|obj|glb --first N --count N [--shard 0 --shards 4]
  read_formats.py run   cases.jsonl rows.jsonl --data DIR        (DIR outside the repository; each file is fetched, used and deleted)
  read_formats.py summary rows*.jsonl
  read_formats.py selfcheck

A row holds ids, counts, shares, times and verdicts: no geometry, no path, no text of a reader (it could quote the file).
"""
import argparse
import csv
import json
import os
import struct
import subprocess
import sys
import tempfile
import time
from collections import Counter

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
    if first < 0 or count < 1 or first >= len(rows):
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


def unmatched_within(A, B, tol):
    """the rows of A without a triangle of B whose corners, in the same direction, are within tol"""
    if len(A) == 0 or len(B) == 0:
        return A
    from scipy.spatial import cKDTree
    TB = B.reshape(-1, 3, 3)
    tree = cKDTree(np.concatenate([TB[:, p].reshape(-1, 9) for p in ([0, 1, 2], [1, 2, 0], [2, 0, 1])]))
    d, _ = tree.query(A, k=1, p=np.inf, distance_upper_bound=tol * (1 + 1e-9))
    return A[~np.isfinite(d)]


def obj_polygons(path):
    """(faces with more than 3 corners, faces with more than 256) of an OBJ file"""
    many = huge = 0
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("f "):
                n = len(line.split()) - 1
                many += n > 3
                huge += n > 256
    return many, huge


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
    A, ra = distinct(ours)
    B, rb = distinct(ref)
    out = {"tris": len(ours), "ref_tris": len(ref), "ref_repeats": rb, "repeats": ra}
    if len(B) == 0:
        return {**out, "verdict": "right" if len(A) == 0 else "wrong", "reason": "no_triangles" if len(A) == 0 else "extra"}
    if not np.isfinite(ref).all():
        return {**out, "verdict": "not_judged", "reason": "file_not_finite"}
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
    if out["lost_area"] < 1e-9 and out["extra_area"] < 1e-9:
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
    if ext == "obj":
        row["polygons"], row["polygons_over_256"] = obj_polygons(path)
    if ext == "glb":
        row["features"] = glb_features(path)
    try:
        with ga._time_limit(TIMEOUT_S):
            V, F = ga.load_with_trimesh(path, ext if ext in ("3mf", "gltf", "glb") else fmt)
            ref = V[F] if len(F) else np.zeros((0, 3, 3))
            err = None
    except ga._CaseTimeout:
        return {**row, "verdict": "not_judged", "reason": "trimesh_timeout"}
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
        if judge(p, "stl", td)["verdict"] not in ("refused_by_both", "not_judged") and not judge(p, "stl", td).get("said"):
            bad.append("a cut off STL file was read without a word")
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
                emit(w, {**head, "format": "", "verdict": "not_fetched", "reason": type(e).__name__})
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
                    emit(w, {**head, **judge(write_with_trimesh(V, F, fmt, d), fmt, td)})


def summary(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for x in f:
                x = x[x.index("row| ") + 5:] if "row| " in x else x
                if x.startswith("{"):
                    rows.append(json.loads(x))
    canary = [r for r in rows if r["kind"] == "canary"]
    print(f"selfcheck in {len(canary)} shards; commits {sorted({r['commit'] for r in canary})}\n")
    seen = {}
    for r in rows:
        if r["kind"] != "canary":
            seen.setdefault((r["kind"], r["id"], r["format"]), r)
    rows = list(seen.values())
    print("| files | format | judged | right (95 % Wilson) | wrong | refused | crash or time-out | look by hand | both refuse or empty | not judged | median ms | slowest ms |\n|---|---|---|---|---|---|---|---|---|---|---|---|")
    for kind, fmt in sorted({(r["kind"], r["format"]) for r in rows if r["format"]}):
        sub = [r for r in rows if r["kind"] == kind and r["format"] == fmt]
        c = Counter(r["verdict"] for r in sub)
        n = sum(c[v] for v in ("right", "wrong", "refused", "crash", "timeout", "look"))
        lo, hi = ga.wilson(c["right"], n)
        ms = sorted(r["read_ms"] for r in sub if "read_ms" in r) or [0]
        print(f"| {'written by trimesh' if kind == 'written' else 'real'} | {fmt} | {n} | {c['right']} ({lo:.1f} to {hi:.1f} %) | {c['wrong']} | {c['refused']} | {c['crash'] + c['timeout']} | {c['look']} | "
              f"{c['refused_by_both'] + c['refused_empty']} | {c['not_judged']} | {ms[len(ms) // 2]:.0f} | {ms[-1]:.0f} |")
    other = [r for r in rows if r["verdict"] in ("not_fetched", "no_input")]
    if other:
        print("\nfiles without a result: " + ", ".join(f"{r['id']} {r['reason']}" for r in other))
    print("\nnot right:")
    for r in rows:
        if r["verdict"] not in ("right", "not_fetched", "no_input"):
            print("  " + json.dumps({k: v for k, v in r.items() if k not in ("source", "idx", "case_s")}))
    return 0 if canary else 2


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--kind", choices=("written", "stl", "obj", "glb"), required=True); p.add_argument("--first", type=int, default=0)
    p.add_argument("--count", type=int, default=5); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1)
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("rows"); p.add_argument("--data", required=True)
    p = sp.add_parser("summary"); p.add_argument("rows", nargs="+")
    sp.add_parser("selfcheck")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        plan(a.out, a.kind, a.first, a.count, a.shard, a.shards)
    elif a.cmd == "run":
        run(a.cases, a.rows, a.data)
    elif a.cmd == "summary":
        return summary(a.rows)
    else:
        bad = selfcheck()
        print("\n".join(bad) if bad else "SELFCHECK OK")
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
