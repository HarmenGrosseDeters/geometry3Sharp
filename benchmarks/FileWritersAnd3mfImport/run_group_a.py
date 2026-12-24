#!/usr/bin/env python3
"""Group A real-data benchmark & independent judge (#3423):
  1. File writers (OBJ, STL ASCII/binary, OFF, PLY ASCII/binary, 3MF, glTF, GLB)
     on 10 pilot + 100 unseen random Thingi10K models + 20-model far/small stress group.
  2. 3MF import (ThreeMFReader) on 10 pilot + up to 100 unseen real permissively-licensed 3MF files.

Zero geometry3Sharp code is used in the judge.
Independent permissive readers:
  - trimesh (MIT) for all written mesh formats (in float64 with process=False)
  - lib3mf (BSD-2-Clause) for 3MF Core Specification reference import & written-3MF conformance

No mesh files, geometry or local paths are written to JSON rows or summaries.
"""
import argparse
import contextlib
import csv
import hashlib
import json
import math
import os
import re
import signal
import struct
import subprocess
import sys
import tempfile
import time
import zipfile
from collections import Counter

try:
    import numpy as np
except ImportError:
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "BooleanComparison", "data"))
import thingi_pairs as tp

TOOL = os.environ.get(
    "G3_WRITER_TOOL",
    os.path.join(HERE, "bin", "Release", "net10.0", "FileWritersAnd3mfImport.dll"),
)

SEED_WRITERS = 2026122201
SEED_3MF = 2026122202
MAX_TRIS_WRITERS = 200000
MAX_XML_BYTES = 128 * 1024 * 1024
DEFAULT_TIMEOUT_FORMAT_S = 60
DEFAULT_TIMEOUT_MODEL_S = 600
DEFAULT_TIMEOUT_3MF_S = 120

FORMATS = ("obj", "stl_ascii", "stl_bin", "off", "ply_ascii", "ply_bin", "3mf", "gltf", "glb")
DOUBLE_FORMATS = ("obj", "off", "stl_ascii", "ply_ascii", "ply_bin", "3mf")
GLTF_FORMATS = ("gltf", "glb")
STRESS_REGIMES = ("far_utm", "far_1e7", "small_1e-6", "small_1e-12")

# Thingi10K IDs cited in tests/ or PlaneCutThingi.KNOWN (excluded from unseen random draw)
DEV_EXCLUDED_IDS = frozenset({
    "36088", "36371", "38498", "40118", "42322", "42327", "59196", "59375",
    "79241", "84623", "97588", "99911", "100606", "105335", "116068", "119829",
    "119830", "135363", "140511", "196125", "239188", "357788", "472122",
    "814760", "1211691", "1514498",
})

# Pinned permissive sources for 3MF import (BSD-2-Clause, MIT, CC-BY-4.0 only; no GPL/AGPL)
THREEMF_GITHUB_SOURCES = [
    ("3MFConsortium/3mf-samples", "665e20dc4d7777fd4c9702bca86a2d4028440337", "BSD-2-Clause", r"^examples/.*\.3mf$", "consortium_examples"),
    ("3MFConsortium/lib3mf", "bfb5df00057fae7e306c511fa7c6ff476dfaad28", "BSD-2-Clause", r"^(SDK/Examples|Tests/TestFiles)/.*\.3mf$", "lib3mf_tests"),
    ("SamiSalah221/3mf-to-glb", "d6ba9bd5e7fdf4651f9eed3d8557be9ec42a6dca", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("sevagjb/PrintView3D", "782119f70dd11d4467dbe25c9b77fc3b32074e84", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("DVOpenLabs/snapmaker-studio", "1b0bf8fe3b5c00111ba33b4beb45cc6ff8b82dee", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("mrdoob/three.js", "a0a285b3b91347fdfaa67202634224a6a30da5ab", "MIT", r"\.3mf$", "consortium_examples"),
    ("mikedh/trimesh", "87548dfe8c31cc4d084ebb75873c43290f2bddf4", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("HPInc/go3mf", "917e3991db989b5a8c46e98b21a1bae916c2c37e", "BSD-2-Clause", r"\.3mf$", "real_slicer_cad"),
    ("sscargal/lib3mf-rs", "9b1e33cb6c705faa52d1b87e3243d5237945bac3", "BSD-2-Clause", r"\.3mf$", "real_slicer_cad"),
    ("bdlucas1/diff3d", "586eba5674d103e37e8b66da1f8cd0960a1660d1", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("cavoco/Preview3MF", "983bdb5f7a4635af633976f9a02e3824f991d7db", "MIT", r"\.3mf$", "real_slicer_cad"),
    ("akshaymaloo/filament", "ce94909c05094d685e7641a88cba50a50dee4520", "MIT", r"\.3mf$", "real_slicer_cad"),
]
THREEMF_HF_SOURCES = [
    ("luotao969/ai3dmesh-3d-printable-stl-3mf-samples", "986a831fe08de4ba71357f21296a1ebaaa0478f4", "CC-BY-4.0", "midnight-wave-filament-painting.3mf", "real_slicer_cad"),
]
NEG_3MF_RE = re.compile(r"(negative|mustfail|invalid|malformed|corrupt|not_unique|fail|fuzz/corpus)", re.I)

UNIT_TO_MM = {
    "micron": 0.001,
    "millimeter": 1.0,
    "centimeter": 10.0,
    "inch": 25.4,
    "foot": 304.8,
    "meter": 1000.0,
}


class _CaseTimeout(BaseException):
    """Not an Exception: the judge's `except Exception` blocks must not turn a timeout into a verdict."""


@contextlib.contextmanager
def _time_limit(seconds):
    """Enforce a wall-clock timeout on a Python judge step (POSIX SIGALRM + wall-clock check)."""
    if seconds is None:
        yield
        return
    if seconds <= 0.0:
        raise _CaseTimeout("time budget already exhausted")
    t0 = time.monotonic()
    use_alarm = hasattr(signal, "setitimer") and hasattr(signal, "SIGALRM")
    if use_alarm:
        def _handler(_signum, _frame):
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")

        prev_handler = signal.signal(signal.SIGALRM, _handler)
        prev_timer = signal.setitimer(signal.ITIMER_REAL, float(seconds))
        try:
            yield
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0.0)
            signal.signal(signal.SIGALRM, prev_handler)
            if prev_timer[0] > 0.0:
                rem = max(1e-6, prev_timer[0] - (time.monotonic() - t0))
                signal.setitimer(signal.ITIMER_REAL, rem, prev_timer[1])
    else:
        yield
        if (time.monotonic() - t0) > seconds:
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")


def sanitize_text(s):
    if not s:
        return ""
    s = re.sub(r"(?<![A-Za-z0-9_])/(?:[^\s\"':;/]+/)+[^\s\"':;/]+", "<path>", str(s))
    s = re.sub(r"[A-Za-z]:\\[^\s\"':;]+", "<path>", s)
    return s[:240]


def file_sha256(path):
    if not path or not os.path.exists(path):
        return ""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def is_git_dirty(pathspecs=None):
    try:
        cmd = ["git", "status", "--porcelain"]
        if pathspecs:
            cmd.extend(["--", *pathspecs])
        out = subprocess.check_output(cmd, cwd=REPO, text=True).strip()
        return bool(out)
    except Exception:
        return False


def git_sha(mark_dirty=True):
    try:
        sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
        if mark_dirty and is_git_dirty():
            return sha + "-dirty"
        return sha
    except Exception:
        return "unknown"


def library_commit():
    """Latest commit touching library/non-benchmark/non-doc code, plus -dirty if any such file is modified."""
    try:
        sha = subprocess.check_output(
            ["git", "log", "-n", "1", "--format=%H", "--", ":^benchmarks/", ":^docs/"],
            cwd=REPO,
            text=True,
        ).strip()
        if not sha:
            sha = git_sha(mark_dirty=False)
        if is_git_dirty([":^benchmarks/", ":^docs/"]):
            return sha + "-dirty"
        return sha
    except Exception:
        return "unknown"


def collect_provenance():
    lib_dll = os.path.join(os.path.dirname(TOOL), "geometry3Sharp.dll")
    return {
        "commit": git_sha(mark_dirty=True),
        "library_commit": library_commit(),
        "harness_sha256": file_sha256(os.path.abspath(__file__)),
        "driver_sha256": file_sha256(os.path.join(HERE, "Program.cs")),
        "library_dll_sha256": file_sha256(lib_dll),
    }


def seeded_shuffle(items, seed):
    arr = list(items)
    rng = tp.SplitMix64(seed)
    for i in range(len(arr) - 1, 0, -1):
        j = rng.below(i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


def wilson(k, n):
    if n <= 0:
        return (0.0, 0.0)
    z = 1.959963984540054
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / denom
    return (max(0.0, 100.0 * (center - half)), min(100.0, 100.0 * (center + half)))


# ---- Raw binary exchange ("G3RF": magic + int32 nv + int32 nt + float64[nv,3] + int32[nt,3])

def write_raw_bin(path, V, F):
    V = np.ascontiguousarray(V, dtype="<f8").reshape(-1, 3)
    F = np.ascontiguousarray(F, dtype="<i4").reshape(-1, 3)
    with open(path, "wb") as f:
        f.write(b"G3RF")
        f.write(struct.pack("<ii", len(V), len(F)))
        f.write(V.tobytes())
        f.write(F.tobytes())


def read_raw_bin(path):
    with open(path, "rb") as f:
        header = f.read(12)
        if len(header) != 12 or header[:4] != b"G3RF":
            raise ValueError("invalid raw bin header")
        nv, nt = struct.unpack("<ii", header[4:])
        if nv < 0 or nt < 0:
            raise ValueError(f"negative raw bin counts: nv={nv}, nt={nt}")
        v_len = nv * 3 * 8
        f_len = nt * 3 * 4
        vb = f.read(v_len)
        fb = f.read(f_len)
        extra = f.read(1)
        if len(vb) != v_len or len(fb) != f_len or extra:
            raise ValueError(f"raw bin payload length mismatch: nv={nv}, nt={nt}")
    V = np.frombuffer(vb, dtype="<f8").reshape(nv, 3).astype(np.float64, copy=True)
    F = np.frombuffer(fb, dtype="<i4").reshape(nt, 3).astype(np.int64, copy=True)
    if nt > 0 and (int(F.min()) < 0 or int(F.max()) >= nv):
        raise ValueError("raw bin face index out of range")
    return V, F


# ---- Pure-numpy independent geometry & topology metrics (zero library code)

def _mat_is_mirroring(R):
    """Scale-invariant negative-determinant check (avoids underflow/overflow on tiny or huge scales)."""
    row_scales = np.max(np.abs(R), axis=1)
    if not np.all(row_scales > 0.0) or not np.all(np.isfinite(row_scales)):
        return False
    Rn = R / row_scales[:, None]
    return float(np.linalg.det(Rn)) < 0.0


def tri_areas_and_degen(T):
    if len(T) == 0:
        return np.zeros(0, dtype=np.float64), np.zeros(0, dtype=bool)
    e1 = T[:, 1] - T[:, 0]
    e2 = T[:, 2] - T[:, 0]
    cross = np.cross(e1, e2)
    areas = 0.5 * np.linalg.norm(cross, axis=1)
    rep = (
        np.all(T[:, 0] == T[:, 1], axis=1)
        | np.all(T[:, 1] == T[:, 2], axis=1)
        | np.all(T[:, 2] == T[:, 0], axis=1)
    )
    degen = rep | (areas == 0.0) | (~np.isfinite(areas))
    return areas, degen


def signed_volume_tris(T):
    if len(T) == 0:
        return 0.0
    c = T.reshape(-1, 3).mean(axis=0)
    a = T[:, 0] - c
    b = T[:, 1] - c
    d = T[:, 2] - c
    return float(np.einsum("ij,ij->i", a, np.cross(b, d)).sum() / 6.0)


def topology_closedness(T):
    """Exact-coordinate welded topology check: (non_degen_tris, boundary_edges, nonmanifold_edges, mod2_closed).
    Filters degenerate/collinear zero-area triangles consistently with tri_areas_and_degen.
    boundary_edges counts edges with incidence == 1; nonmanifold_edges counts edges with incidence > 2;
    mod2_closed is True iff non_degen_tris > 0 and no edge has odd incidence."""
    if len(T) == 0:
        return 0, 0, 0, False
    _, degen = tri_areas_and_degen(T)
    T_valid = T[~degen]
    if len(T_valid) == 0:
        return 0, 0, 0, False
    pts = (T_valid.reshape(-1, 3) + 0.0)
    _, inv = np.unique(pts, axis=0, return_inverse=True)
    W = inv.reshape(-1, 3)
    valid = (W[:, 0] != W[:, 1]) & (W[:, 1] != W[:, 2]) & (W[:, 2] != W[:, 0])
    W = W[valid]
    if len(W) == 0:
        return 0, 0, 0, False
    u = np.concatenate([W[:, 0], W[:, 1], W[:, 2]])
    v = np.concatenate([W[:, 1], W[:, 2], W[:, 0]])
    lo = np.minimum(u, v)
    hi = np.maximum(u, v)
    n_verts = int(W.max()) + 1
    keys = lo.astype(np.int64) * n_verts + hi.astype(np.int64)
    _, counts = np.unique(keys, return_counts=True)
    boundary_edges = int(np.sum(counts == 1))
    nonmanifold_edges = int(np.sum(counts > 2))
    odd_edges = int(np.sum((counts % 2) == 1))
    return len(W), boundary_edges, nonmanifold_edges, (odd_edges == 0)


# ---- Independent mesh readers (trimesh MIT, lib3mf BSD-2-Clause)

def _extract_trimesh_scene(scene):
    import trimesh

    V_list, F_list = [], []
    offset = 0
    for node in scene.graph.nodes_geometry:
        M, gname = scene.graph[node]
        g = scene.geometry[gname]
        if not isinstance(g, trimesh.Trimesh) or len(g.faces) == 0:
            continue
        M = np.asarray(M, dtype=np.float64)
        gv = np.asarray(g.vertices, dtype=np.float64)
        gf = np.asarray(g.faces, dtype=np.int64)
        vt = gv @ M[:3, :3].T + M[:3, 3]
        if _mat_is_mirroring(M[:3, :3]):
            gf = gf[:, [0, 2, 1]]
        V_list.append(vt)
        F_list.append(gf + offset)
        offset += len(vt)
    if not F_list:
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0, 3), dtype=np.int64)
    return np.concatenate(V_list, axis=0), np.concatenate(F_list, axis=0)


def load_with_trimesh(path, fmt):
    import trimesh

    if fmt in ("3mf", "gltf", "glb"):
        scene = trimesh.load(path, force="scene", process=False)
        return _extract_trimesh_scene(scene)

    obj = trimesh.load(path, force="mesh", process=False)
    if isinstance(obj, trimesh.Scene):
        return _extract_trimesh_scene(obj)
    if not isinstance(obj, trimesh.Trimesh):
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0, 3), dtype=np.int64)
    return np.asarray(obj.vertices, dtype=np.float64), np.asarray(obj.faces, dtype=np.int64)


def lib3mf_unit_name(unit_val):
    import lib3mf

    mapping = {
        lib3mf.ModelUnit.MicroMeter: "micron",
        lib3mf.ModelUnit.MilliMeter: "millimeter",
        lib3mf.ModelUnit.CentiMeter: "centimeter",
        lib3mf.ModelUnit.Inch: "inch",
        lib3mf.ModelUnit.Foot: "foot",
        lib3mf.ModelUnit.Meter: "meter",
    }
    return mapping.get(unit_val, f"unknown({int(unit_val)})")


def lib3mf_transform_to_mat4(xform):
    M = np.eye(4, dtype=np.float64)
    for i in range(4):
        for j in range(3):
            M[i, j] = float(xform.Fields[i][j])
    return M


def load_3mf_with_lib3mf(path):
    """Independent reference 3MF loader using 3MF Consortium lib3mf (BSD-2-Clause).
    Returns dict: unit, scale_mm, parts (list of T_mm arrays shape (nt,3,3)),
    has_mirror, has_transform, has_components, skipped_invalid.
    """
    import lib3mf

    wrapper = lib3mf.Wrapper()
    model = wrapper.CreateModel()
    reader = model.QueryReader("3mf")
    reader.ReadFromFile(path)

    unit = lib3mf_unit_name(model.GetUnit())
    scale_mm = UNIT_TO_MM.get(unit, 1.0)

    meta = {
        "has_mirror": False,
        "has_transform": False,
        "has_components": False,
        "has_non_mesh_object": False,
        "skipped_invalid": 0,
    }

    def collect_object(obj, M_parent, tris_acc, depth=0):
        if depth > 64:
            raise ValueError("component nesting exceeded 64")
        uid = obj.GetUniqueResourceID()
        if obj.IsMeshObject():
            mo = model.GetMeshObjectByID(uid)
            nv = mo.GetVertexCount()
            nt = mo.GetTriangleCount()
            if nt == 0 or nv == 0:
                return
            raw_v = mo.GetVertices()
            V = np.array([[p.Coordinates[0], p.Coordinates[1], p.Coordinates[2]] for p in raw_v], dtype=np.float64)
            raw_t = mo.GetTriangleIndices()
            F = np.array([[t.Indices[0], t.Indices[1], t.Indices[2]] for t in raw_t], dtype=np.int64)
            valid = (
                (F[:, 0] >= 0) & (F[:, 1] >= 0) & (F[:, 2] >= 0)
                & (F[:, 0] < nv) & (F[:, 1] < nv) & (F[:, 2] < nv)
                & (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
            )
            meta["skipped_invalid"] += int(np.sum(~valid))
            F = F[valid]
            if len(F) == 0:
                return
            R = M_parent[:3, :3]
            Tvec = M_parent[3, :3]
            Vt = (V @ R + Tvec) * scale_mm
            # 3MF Core Spec §3.3: negative-determinant transform turns triangles to keep outward winding
            if _mat_is_mirroring(R):
                meta["has_mirror"] = True
                F = F[:, [0, 2, 1]]
            tris_acc.append(Vt[F])
        elif obj.IsComponentsObject():
            meta["has_components"] = True
            co = model.GetComponentsObjectByID(uid)
            for ci in range(co.GetComponentCount()):
                comp = co.GetComponent(ci)
                cobj = comp.GetObjectResource()
                if comp.HasTransform():
                    meta["has_transform"] = True
                    M_comp = lib3mf_transform_to_mat4(comp.GetTransform())
                else:
                    M_comp = np.eye(4, dtype=np.float64)
                # Row-vector composition: child transform first, then parent
                collect_object(cobj, M_comp @ M_parent, tris_acc, depth + 1)
        else:
            meta["has_non_mesh_object"] = True

    parts = []
    it = model.GetBuildItems()
    while it.MoveNext():
        bi = it.GetCurrent()
        if bi.HasObjectTransform():
            meta["has_transform"] = True
            M_item = lib3mf_transform_to_mat4(bi.GetObjectTransform())
        else:
            M_item = np.eye(4, dtype=np.float64)
        tris_acc = []
        collect_object(bi.GetObjectResource(), M_item, tris_acc, 0)
        if tris_acc:
            parts.append(np.concatenate(tris_acc, axis=0))
        else:
            parts.append(np.zeros((0, 3, 3), dtype=np.float64))

    return {
        "unit": unit,
        "scale_mm": scale_mm,
        "parts": parts,
        **meta,
    }


# ---- Triangle-array comparison with orientation & per-coordinate precision bounds

def _min_cyclic_excess(T_out, T_ref, tol):
    """For each triangle k, return best cyclic shift's max(0, |T_out - T_ref| - tol) and raw max abs err."""
    best_excess = np.full(len(T_ref), np.inf, dtype=np.float64)
    best_abs = np.full(len(T_ref), np.inf, dtype=np.float64)
    for perm in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
        diff = np.abs(T_out[:, perm, :] - T_ref)
        ex = np.max(np.maximum(0.0, diff - tol), axis=(1, 2))
        ab = np.max(diff, axis=(1, 2))
        better = ex < best_excess
        best_excess = np.where(better, ex, best_excess)
        best_abs = np.where(better, ab, best_abs)
    return best_excess, best_abs


def _canonical_cyclic_rows(T):
    """For each triangle in T (nt, 3, 3), pick the lexicographically smallest cyclic shift (as (nt, 9) float64)."""
    T0 = T + 0.0  # normalize -0.0 to +0.0 for exact comparison
    r0 = T0.reshape(-1, 9)
    r1 = T0[:, [1, 2, 0], :].reshape(-1, 9)
    r2 = T0[:, [2, 0, 1], :].reshape(-1, 9)

    def _less(a, b):
        # Vectorized lexicographic comparison on 9 columns
        eq = np.ones(len(a), dtype=bool)
        lt = np.zeros(len(a), dtype=bool)
        for col in range(9):
            c_lt = eq & (a[:, col] < b[:, col])
            c_gt = eq & (a[:, col] > b[:, col])
            lt |= c_lt
            eq &= ~(c_lt | c_gt)
        return lt

    best = np.where(_less(r1, r0)[:, None], r1, r0)
    best = np.where(_less(r2, best)[:, None], r2, best)
    return best


def _multiset_match_oriented(T_out, T_ref, tol):
    """Fallback when triangles are reordered: match each output triangle to an unused
    reference triangle within per-coordinate tol (preserving orientation up to cyclic shift).
    Returns (ok, status, max_abs, perm_out_to_ref) where perm_out_to_ref[i] = j."""
    nt = len(T_ref)
    if nt == 0:
        return True, "ok", 0.0, np.zeros(0, dtype=np.int64)
    eps64 = float(np.finfo(np.float64).eps)
    # Necessary condition: per-axis bounding boxes must match within the maximum axis tolerance.
    max_tol_axis = np.max(tol, axis=(0, 1))
    ref_min = T_ref.min(axis=(0, 1))
    ref_max = T_ref.max(axis=(0, 1))
    out_min = T_out.min(axis=(0, 1))
    out_max = T_out.max(axis=(0, 1))
    margin_min = max_tol_axis * (1.0 + 1e-12) + 8.0 * eps64 * np.maximum(np.abs(ref_min), np.abs(out_min))
    margin_max = max_tol_axis * (1.0 + 1e-12) + 8.0 * eps64 * np.maximum(np.abs(ref_max), np.abs(out_max))
    if np.any(np.abs(out_min - ref_min) > margin_min) or np.any(np.abs(out_max - ref_max) > margin_max):
        return False, "bbox_mismatch", float("inf"), None

    # Exact O(nt log nt) canonical-sort fast path when tol == 0 everywhere (e.g. stl_bin)
    max_tol_global = float(np.max(max_tol_axis))
    if max_tol_global == 0.0:
        c_out_rows = _canonical_cyclic_rows(T_out)
        c_ref_rows = _canonical_cyclic_rows(T_ref)
        ord_out = np.lexsort(c_out_rows.T[::-1])
        ord_ref = np.lexsort(c_ref_rows.T[::-1])
        if not np.array_equal(c_out_rows[ord_out], c_ref_rows[ord_ref]):
            return False, "unmatched", float("inf"), None
        perm = np.empty(nt, dtype=np.int64)
        perm[ord_out] = ord_ref
        return True, "ok", 0.0, perm

    from scipy.spatial import cKDTree

    c_ref = T_ref.mean(axis=1)
    c_out = T_out.mean(axis=1)
    # Radius bound on centroid difference: <= max_coord_tol * sqrt(3) + float64 rounding of mean
    tree = cKDTree(c_ref)
    used = np.zeros(nt, dtype=bool)
    perm_out_to_ref = np.full(nt, -1, dtype=np.int64)
    max_abs = 0.0
    max_checks = max(200000, 64 * nt)
    checks = 0
    for i in range(nt):
        scale_i = max(float(np.abs(T_out[i]).max()), 1e-300)
        r = max_tol_global * 1.75 + 64.0 * eps64 * scale_i
        cand = tree.query_ball_point(c_out[i], r)
        best_j = -1
        best_err = float("inf")
        for j in cand:
            checks += 1
            if checks > max_checks:
                return False, "multiset_budget_exceeded", max_abs, None
            if used[j]:
                continue
            t_j = tol[j]
            for perm in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
                diff = np.abs(T_out[i, perm, :] - T_ref[j])
                if np.all(diff <= t_j):
                    err = float(diff.max())
                    if err < best_err:
                        best_err = err
                        best_j = j
                    break
        if best_j < 0:
            return False, "unmatched", max_abs, None
        used[best_j] = True
        perm_out_to_ref[i] = best_j
        max_abs = max(max_abs, best_err)
    return True, "ok", max_abs, perm_out_to_ref


def compare_triangle_arrays(T_out, T_ref, tol, check_multiset=True, return_perm=False):
    """Compare oriented triangle arrays T_out and T_ref (shape (nt, 3, 3)) within per-coordinate tol.
    Returns (ok, reason, bad_count, max_abs_err) or with return_perm=True appends perm_out_to_ref."""
    def _ret(ok, reason, bad_count, max_abs_err, perm=None):
        if return_perm:
            return ok, reason, bad_count, max_abs_err, perm
        return ok, reason, bad_count, max_abs_err

    if len(T_out) != len(T_ref):
        return _ret(False, f"tri_count_mismatch:{len(T_out)}!={len(T_ref)}", abs(len(T_out) - len(T_ref)), float("inf"))
    if len(T_ref) == 0:
        return _ret(True, "ok", 0, 0.0)
    if not np.isfinite(T_out).all():
        return _ret(False, "non_finite_output", int(np.sum(~np.isfinite(T_out).all(axis=(1, 2)))), float("inf"))
    if not np.isfinite(tol).all():
        return _ret(False, "non_finite_tolerance", len(T_ref), float("inf"))

    excess, abs_err = _min_cyclic_excess(T_out, T_ref, tol)
    bad_mask = excess > 0.0
    if not np.any(bad_mask):
        return _ret(True, "ok", 0, float(abs_err.max()))

    # Check if purely flipped orientation on the mismatched triangles
    T_out_flip = T_out[bad_mask][:, [0, 2, 1], :]
    flip_excess, _ = _min_cyclic_excess(T_out_flip, T_ref[bad_mask], tol[bad_mask])
    if np.all(flip_excess == 0.0):
        return _ret(False, "flipped_orientation", int(np.sum(bad_mask)), float(abs_err.max()))

    # Try exact oriented multiset match if triangles may have been reordered
    if check_multiset:
        ok_ms, ms_status, ms_abs, perm = _multiset_match_oriented(T_out, T_ref, tol)
        if ok_ms:
            return _ret(True, "ok_reordered", 0, ms_abs, perm)
        if ms_status == "multiset_budget_exceeded":
            return _ret(False, "multiset_budget_exceeded", int(np.sum(bad_mask)), float(abs_err.max()))
        # Check if reordered with flipped orientation
        ok_flip, _, _, _ = _multiset_match_oriented(T_out[:, [0, 2, 1], :], T_ref, tol)
        if ok_flip:
            return _ret(False, "flipped_orientation", int(np.sum(bad_mask)), float(abs_err.max()))

    # Distinguish precision error vs missing/different triangles:
    # Check if vertices match with a looser tolerance (1e-2 * diag) on 1-to-1 order
    diag = float(np.linalg.norm(T_ref.reshape(-1, 3).max(axis=0) - T_ref.reshape(-1, 3).min(axis=0)))
    loose = np.full_like(tol, max(1e-2 * diag, 1e-300))
    loose_ex, _ = _min_cyclic_excess(T_out[bad_mask], T_ref[bad_mask], loose[bad_mask])
    if np.all(loose_ex == 0.0):
        return _ret(False, "position_precision_exceeded", int(np.sum(bad_mask)), float(abs_err.max()))

    return _ret(False, "triangle_mismatch", int(np.sum(bad_mask)), float(abs_err.max()))


def format_reference_and_tol(fmt, V_in, F_in):
    """Compute (T_in, T_ref, T_quant, tol, diag) where T_quant is the best precision the format can store.
    Bounds and diagonal are computed over triangle-referenced vertices T_in so unused vertices cannot loosen tol."""
    T_in = V_in[F_in] if len(F_in) > 0 else np.zeros((0, 3, 3), dtype=np.float64)
    if len(V_in) == 0 or len(F_in) == 0:
        return T_in, T_in, T_in, np.zeros_like(T_in), 0.0

    pts = T_in.reshape(-1, 3)
    pmin = pts.min(axis=0)
    pmax = pts.max(axis=0)
    diag = float(np.linalg.norm(pmax - pmin))
    eps64 = np.finfo(np.float64).eps

    if fmt in DOUBLE_FORMATS:
        scale = np.maximum(np.abs(T_in), max(diag, 1e-300))
        tol = 1e-12 * scale
        return T_in, T_in, T_in, tol, diag

    if fmt == "stl_bin":
        T_f32 = T_in.astype(np.float32).astype(np.float64)
        tol = np.zeros_like(T_in)
        return T_in, T_f32, T_f32, tol, diag

    if fmt in GLTF_FORMATS:
        origin = 0.5 * (pmin + pmax)
        T_local = T_in - origin
        f32_max = float(np.finfo(np.float32).max)
        if not math.isfinite(diag) or diag > f32_max or float(np.max(np.abs(T_local))) > f32_max:
            return T_in, T_in, T_in, np.full_like(T_in, np.nan), diag
        T_gltf = T_local.astype(np.float32).astype(np.float64) + origin
        local_mag = np.maximum(np.abs(T_local), max(diag, 1e-37)).astype(np.float32)
        f32_ulp = np.spacing(local_mag).astype(np.float64)
        tol = 2.0 * f32_ulp + 16.0 * eps64 * np.maximum(np.abs(T_in), max(diag, 1e-300))
        return T_in, T_in, T_gltf, tol, diag

    raise ValueError(f"unknown format: {fmt}")


def judge_written_file(fmt, V_in, F_in, written_path, in_topo=None):
    """Independent judge for a single written mesh file."""
    t0 = time.time()
    try:
        V_out, F_out = load_with_trimesh(written_path, fmt)
    except Exception as e:
        return {
            "verdict": "wrong",
            "reason": "reader_error:" + type(e).__name__,
            "detail": sanitize_text(str(e)),
            "read_ms": round((time.time() - t0) * 1000.0, 2),
        }
    read_ms = round((time.time() - t0) * 1000.0, 2)

    # Extra official spec conformance check on written 3MF using lib3mf (BSD-2-Clause)
    lib3mf_ok = None
    lib3mf_err = ""
    if fmt == "3mf":
        try:
            ref3 = load_3mf_with_lib3mf(written_path)
            n_tri_l3 = sum(len(p) for p in ref3["parts"])
            unit_ok = (ref3["unit"] == "millimeter")
            lib3mf_ok = (n_tri_l3 == len(F_in)) and unit_ok
            if not lib3mf_ok:
                errs = []
                if n_tri_l3 != len(F_in):
                    errs.append(f"lib3mf_tris:{n_tri_l3}!={len(F_in)}")
                if not unit_ok:
                    errs.append(f"lib3mf_unit:{ref3['unit']}!=millimeter")
                lib3mf_err = "; ".join(errs)
        except Exception as e:
            lib3mf_ok = False
            lib3mf_err = sanitize_text(f"{type(e).__name__}:{e}")

    T_in, T_ref, T_quant, tol, diag = format_reference_and_tol(fmt, V_in, F_in)
    T_out = V_out[F_out] if len(F_out) > 0 else np.zeros((0, 3, 3), dtype=np.float64)

    ok, reason, bad_count, max_abs_err, perm = compare_triangle_arrays(T_out, T_ref, tol, return_perm=True)

    if ok and fmt == "3mf" and lib3mf_ok is False:
        ok = False
        reason = "lib3mf_conformance_failed"

    # Align T_out to T_in order when multiset matching found a valid reordering
    if perm is not None and len(perm) == len(T_in):
        T_out_aligned = np.empty_like(T_out)
        T_out_aligned[perm] = T_out
    else:
        T_out_aligned = T_out

    # Compute raw error vs unrounded T_in
    if len(T_out_aligned) == len(T_in) and len(T_in) > 0 and np.isfinite(T_out_aligned).all():
        # Best cyclic abs error vs T_in
        _, raw_abs_arr = _min_cyclic_excess(T_out_aligned, T_in, np.zeros_like(T_in))
        raw_max_abs = float(raw_abs_arr.max())
        denom = float(max(diag, float(np.max(np.abs(T_in))), 1e-300))
        max_rel_err = raw_max_abs / denom
    else:
        raw_max_abs = float("inf") if len(T_in) > 0 else 0.0
        max_rel_err = float("inf") if len(T_in) > 0 else 0.0

    # Rounding collapse and surface opening / non-manifold checks vs best format-achievable T_quant
    if in_topo is None:
        _, in_degen = tri_areas_and_degen(T_in)
        _, in_bnd, in_nm, in_closed = topology_closedness(T_in)
    else:
        in_degen, in_bnd, in_nm, in_closed = in_topo

    _, out_degen = tri_areas_and_degen(T_out_aligned)
    out_valid_tris, out_bnd, out_nm, out_closed = topology_closedness(T_out_aligned)

    if T_quant is T_in:
        quant_collapsed = 0
        quant_opened = False
        quant_nonmanifold = False
    else:
        _, q_degen = tri_areas_and_degen(T_quant)
        _, _, q_nm, q_closed = topology_closedness(T_quant)
        quant_collapsed = int(np.sum((~in_degen) & q_degen))
        quant_opened = bool(in_closed and (not q_closed))
        quant_nonmanifold = bool(in_closed and in_nm == 0 and q_nm > 0)

    if len(T_out_aligned) == len(T_in):
        new_collapsed = int(np.sum((~in_degen) & out_degen))
    else:
        new_collapsed = max(0, int(np.sum(out_degen)) - int(np.sum(in_degen)))
    surface_opened = bool(in_closed and (not out_closed))
    surface_nonmanifold = bool(in_closed and in_nm == 0 and out_nm > 0)

    # Collapse, surface opening, or non-manifold pinching beyond what the format requires is a writer precision defect
    if ok and new_collapsed > quant_collapsed:
        ok = False
        reason = "writer_precision_collapse"
        bad_count = new_collapsed - quant_collapsed
    elif ok and surface_opened and not quant_opened:
        ok = False
        reason = "writer_precision_opened"
        bad_count = max(1, int(out_bnd))
    elif ok and surface_nonmanifold and not quant_nonmanifold:
        ok = False
        reason = "writer_precision_nonmanifold"
        bad_count = max(1, int(out_nm))

    res = {
        "verdict": "right" if ok else "wrong",
        "reason": reason,
        "bad_tris": bad_count,
        "out_tris": int(len(F_out)),
        "max_abs_err": raw_max_abs if math.isfinite(raw_max_abs) else None,
        "max_rel_err": max_rel_err if math.isfinite(max_rel_err) else None,
        "collapsed_tris": new_collapsed,
        "format_limit_collapsed": bool(ok and new_collapsed > 0),
        "format_limit_opened": bool(ok and surface_opened),
        "format_limit_nonmanifold": bool(ok and surface_nonmanifold),
        "in_closed": bool(in_closed),
        "out_valid_tris": int(out_valid_tris),
        "out_boundary_edges": int(out_bnd),
        "out_nonmanifold_edges": int(out_nm),
        "read_ms": read_ms,
    }
    if fmt == "3mf":
        res["lib3mf_ok"] = lib3mf_ok
        if lib3mf_err:
            res["lib3mf_err"] = lib3mf_err
    return res


def _read_zip_bounded(z, name, max_bytes=MAX_XML_BYTES):
    info = z.getinfo(name)
    if info.file_size > max_bytes:
        raise ValueError(f"zip entry exceeds {max_bytes} bytes")
    return z.read(name)


def _inspect_3mf_xml(path_3mf):
    """Independent XML inspector (stdlib zipfile + ElementTree) for trimesh fallback.
    Returns (unit, n_build_items, has_external_paths). Matches 3MF 1.0 and 0.93 namespaces."""
    import xml.etree.ElementTree as ET

    rels_ns = "http://schemas.openxmlformats.org/package/2006/relationships"
    start_type = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"
    core_ns_set = {
        "http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
        "http://schemas.microsoft.com/3dmanufacturing/2013/01",
    }
    with zipfile.ZipFile(path_3mf, "r") as z:
        names = set(z.namelist())
        start_part = None
        if "_rels/.rels" in names:
            root = ET.fromstring(_read_zip_bounded(z, "_rels/.rels"))
            for rel in root.iter(f"{{{rels_ns}}}Relationship"):
                if rel.attrib.get("Type") == start_type:
                    start_part = rel.attrib.get("Target", "").lstrip("/")
                    break
        if not start_part and "3D/3dmodel.model" in names:
            start_part = "3D/3dmodel.model"
        if not start_part or start_part not in names:
            return None, None, False
        mroot = ET.fromstring(_read_zip_bounded(z, start_part))
        unit = mroot.attrib.get("unit", "millimeter")
        n_items = 0
        has_external_paths = False
        for el in mroot.iter():
            tag = el.tag
            if tag.startswith("{"):
                ns, local = tag[1:].split("}", 1)
            else:
                ns, local = "", tag
            if local == "item" and (ns in core_ns_set or "3dmanufacturing" in ns):
                n_items += 1
            if local == "item":
                for k, v in el.attrib.items():
                    if k.endswith("}path") and v:
                        has_external_paths = True
        return unit, n_items, has_external_paths


def _count_3mf_build_items_xml(path_3mf):
    """Independent XML build-item counter (stdlib zipfile + ElementTree) for trimesh fallback."""
    unit, n_items, _ = _inspect_3mf_xml(path_3mf)
    return unit, n_items


def _check_volume_match(our_vol, ref_vol, diag_mm, label):
    if not (math.isfinite(our_vol) and math.isfinite(ref_vol) and math.isfinite(diag_mm)):
        return f"{label}_non_finite:{our_vol}!={ref_vol}"
    if diag_mm >= 1e100:
        return f"{label}_scale_overflow:{diag_mm:.6g}"
    vol_floor = 1e-6 * (diag_mm ** 3)
    if abs(ref_vol) > vol_floor and (our_vol * ref_vol < 0.0):
        return f"{label}_sign:{our_vol:.6g}!={ref_vol:.6g}"
    v_tol = max(1e-4 * abs(ref_vol), vol_floor)
    if abs(our_vol - ref_vol) > v_tol:
        return f"{label}:{our_vol:.6g}!={ref_vol:.6g}"
    return None


def load_3mf_with_trimesh(path_3mf):
    """Independent fallback 3MF loader using trimesh (MIT) when lib3mf rejects non-core slicer OPC metadata."""
    import trimesh

    scene = trimesh.load(path_3mf, force="scene", process=False)
    xml_unit, n_build_items, has_external_paths = _inspect_3mf_xml(path_3mf)
    unit = (scene.units or xml_unit or "millimeter").lower()
    scale_mm = UNIT_TO_MM.get(unit, 1.0)
    has_mirror = False
    has_transform = False
    tris_list = []
    for node in scene.graph.nodes_geometry:
        M, gname = scene.graph[node]
        g = scene.geometry[gname]
        if not isinstance(g, trimesh.Trimesh) or len(g.faces) == 0:
            continue
        M = np.asarray(M, dtype=np.float64)
        if not np.allclose(M, np.eye(4)):
            has_transform = True
        gv = np.asarray(g.vertices, dtype=np.float64)
        gf = np.asarray(g.faces, dtype=np.int64)
        vt = (gv @ M[:3, :3].T + M[:3, 3]) * scale_mm
        if _mat_is_mirroring(M[:3, :3]):
            has_mirror = True
            gf = gf[:, [0, 2, 1]]
        tris_list.append(vt[gf])
    merged = np.concatenate(tris_list, axis=0) if tris_list else np.zeros((0, 3, 3), dtype=np.float64)
    ref_incomplete = ""
    if has_external_paths:
        # trimesh does not follow 3MF Production Extension p:path sub-models; never compare partially loaded files
        ref_incomplete = "trimesh_no_production_path_support"
    return {
        "unit": unit,
        "scale_mm": scale_mm,
        "n_build_items": n_build_items if n_build_items is not None else len(scene.graph.nodes_geometry),
        "merged_tris": merged,
        "has_mirror": has_mirror,
        "has_transform": has_transform,
        "has_components": None,
        "has_non_mesh_object": False,
        "skipped_invalid": 0,
        "ref_incomplete": ref_incomplete,
    }


def judge_3mf_import_case(path_3mf, our_info, our_parts):
    """Independent judge comparing ThreeMFReader output against lib3mf (BSD-2-Clause),
    with trimesh (MIT) fallback when lib3mf rejects non-core slicer OPC metadata."""
    t0 = time.time()
    ref_reader = "lib3mf"
    ref = None
    ref_tm = None
    ref_err = ""
    try:
        ref = load_3mf_with_lib3mf(path_3mf)
    except Exception as e_l3:
        ref_err = sanitize_text(f"{type(e_l3).__name__}: {e_l3}")
        try:
            ref_tm = load_3mf_with_trimesh(path_3mf)
            ref_reader = "trimesh_fallback"
        except Exception as e_tm:
            ref_err += " | trimesh: " + sanitize_text(f"{type(e_tm).__name__}: {e_tm}")
    ref_ms = round((time.time() - t0) * 1000.0, 2)

    our_ok = bool(our_info.get("ok"))

    if our_info.get("exception"):
        return {
            "verdict": "crash",
            "reason": "reader_exception:" + our_info.get("exception", ""),
            "ref_reader": ref_reader if (ref is not None or ref_tm is not None) else "none",
            "ref_err": ref_err,
            "ref_ms": ref_ms,
        }

    if ref is None and ref_tm is None:
        if not our_ok:
            return {
                "verdict": "refused_invalid",
                "reason": "both_refused_invalid",
                "ref_reader": "none",
                "ref_err": ref_err,
                "our_code": our_info.get("code", ""),
                "our_msg": our_info.get("message", ""),
                "ref_ms": ref_ms,
            }
        return {
            "verdict": "wrong",
            "reason": "accepted_ref_invalid",
            "ref_reader": "none",
            "ref_err": ref_err,
            "our_unit": our_info.get("unit", ""),
            "our_parts": len(our_parts),
            "our_tris": int(sum(len(p) for p in our_parts)),
            "ref_ms": ref_ms,
        }

    if ref_reader == "trimesh_fallback":
        if ref_tm.get("ref_incomplete"):
            return {
                "verdict": "ref_unsupported",
                "reason": ref_tm["ref_incomplete"],
                "ref_reader": ref_reader,
                "lib3mf_err": ref_err,
                "ref_unit": ref_tm["unit"],
                "ref_parts": int(ref_tm["n_build_items"]),
                "our_unit": our_info.get("unit", ""),
                "our_parts": len(our_parts),
                "our_tris": int(sum(len(p) for p in our_parts)),
                "ref_ms": ref_ms,
            }
        ref_merged = ref_tm["merged_tris"]
        ref_total_tris = int(len(ref_merged))
        ref_total_vol = float(signed_volume_tris(ref_merged))
        base = {
            "ref_reader": ref_reader,
            "lib3mf_err": ref_err,
            "ref_unit": ref_tm["unit"],
            "ref_parts": int(ref_tm["n_build_items"]),
            "ref_tris": ref_total_tris,
            "ref_vol": ref_total_vol,
            "has_mirror": ref_tm["has_mirror"],
            "has_transform": ref_tm["has_transform"],
            "has_components": ref_tm["has_components"],
            "has_non_mesh_object": False,
            "ref_skipped_invalid": 0,
            "ref_ms": ref_ms,
        }
        if not our_ok:
            return {
                **base,
                "verdict": "refused",
                "reason": "our_refused_valid:" + our_info.get("code", ""),
                "our_code": our_info.get("code", ""),
                "our_msg": our_info.get("message", ""),
            }
        mismatches = []
        our_unit = our_info.get("unit", "")
        if our_unit != ref_tm["unit"]:
            mismatches.append(f"unit_mismatch:{our_unit}!={ref_tm['unit']}")
        if len(our_parts) != int(ref_tm["n_build_items"]):
            mismatches.append(f"parts_mismatch:{len(our_parts)}!={ref_tm['n_build_items']}")
        our_merged = np.concatenate([p for p in our_parts if len(p) > 0], axis=0) if any(len(p) > 0 for p in our_parts) else np.zeros((0, 3, 3), dtype=np.float64)
        our_total_tris = int(len(our_merged))
        our_total_vol = float(signed_volume_tris(our_merged))
        max_pos_err = 0.0
        if our_total_tris != ref_total_tris:
            mismatches.append(f"total_tris_mismatch:{our_total_tris}!={ref_total_tris}")
        elif ref_total_tris > 0:
            pts = ref_merged.reshape(-1, 3)
            diag_mm = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
            max_abs_mm = float(np.max(np.abs(pts)))
            tol = np.full_like(ref_merged, 1e-5 * max(diag_mm, max_abs_mm, 1e-6))
            ok_m, reason_m, bad_m, err_m = compare_triangle_arrays(our_merged, ref_merged, tol)
            if math.isfinite(err_m):
                max_pos_err = err_m
            if not ok_m:
                mismatches.append(f"merged_{reason_m}({bad_m})")
            vol_err = _check_volume_match(our_total_vol, ref_total_vol, diag_mm, "total_vol")
            if vol_err:
                mismatches.append(vol_err)
        if mismatches:
            verdict = "wrong"
            reason = "; ".join(mismatches[:6])
        elif ref_total_tris == 0 and our_total_tris == 0:
            verdict = "no_mesh_geometry"
            reason = "zero_triangles_both"
        else:
            verdict = "right"
            reason = "ok"
        return {
            **base,
            "verdict": verdict,
            "reason": reason,
            "our_unit": our_unit,
            "our_parts": len(our_parts),
            "our_tris": our_total_tris,
            "our_vol": our_total_vol,
            "max_pos_err_mm": max_pos_err,
            "warnings": our_info.get("warnings", [])[:5],
        }

    ref_parts = ref["parts"]
    ref_total_tris = int(sum(len(p) for p in ref_parts))
    ref_total_vol = float(sum(signed_volume_tris(p) for p in ref_parts))

    base = {
        "ref_reader": ref_reader,
        "ref_unit": ref["unit"],
        "ref_parts": len(ref_parts),
        "ref_tris": ref_total_tris,
        "ref_vol": ref_total_vol,
        "has_mirror": ref["has_mirror"],
        "has_transform": ref["has_transform"],
        "has_components": ref["has_components"],
        "has_non_mesh_object": ref["has_non_mesh_object"],
        "ref_skipped_invalid": ref["skipped_invalid"],
        "ref_ms": ref_ms,
    }

    if not our_ok:
        return {
            **base,
            "verdict": "refused",
            "reason": "our_refused_valid:" + our_info.get("code", ""),
            "our_code": our_info.get("code", ""),
            "our_msg": our_info.get("message", ""),
        }

    mismatches = []
    our_unit = our_info.get("unit", "")
    if our_unit != ref["unit"]:
        mismatches.append(f"unit_mismatch:{our_unit}!={ref['unit']}")

    if len(our_parts) != len(ref_parts):
        mismatches.append(f"parts_mismatch:{len(our_parts)}!={len(ref_parts)}")

    our_total_tris = int(sum(len(p) for p in our_parts))
    our_total_vol = float(sum(signed_volume_tris(p) for p in our_parts))
    if our_total_tris != ref_total_tris:
        mismatches.append(f"total_tris_mismatch:{our_total_tris}!={ref_total_tris}")

    max_pos_err = 0.0
    if len(our_parts) == len(ref_parts):
        for pi, (T_our, T_ref) in enumerate(zip(our_parts, ref_parts)):
            if len(T_ref) == 0 and len(T_our) == 0:
                continue
            if len(T_our) != len(T_ref):
                mismatches.append(f"part{pi}_tris:{len(T_our)}!={len(T_ref)}")
                continue
            pts = T_ref.reshape(-1, 3)
            diag_mm = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
            max_abs_mm = float(np.max(np.abs(pts)))
            tol_scalar = 1e-5 * max(diag_mm, max_abs_mm, 1e-6)
            tol = np.full_like(T_ref, tol_scalar)
            ok_p, reason_p, bad_p, err_p = compare_triangle_arrays(T_our, T_ref, tol)
            if math.isfinite(err_p):
                max_pos_err = max(max_pos_err, err_p)
            if not ok_p:
                mismatches.append(f"part{pi}_{reason_p}({bad_p})")
            v_ref = signed_volume_tris(T_ref)
            v_our = signed_volume_tris(T_our)
            vol_err = _check_volume_match(v_our, v_ref, diag_mm, f"part{pi}_vol")
            if vol_err:
                mismatches.append(vol_err)

    # Check total volume across merged mesh as well
    all_ref = np.concatenate([p for p in ref_parts if len(p) > 0], axis=0) if ref_total_tris > 0 else np.zeros((0, 3, 3))
    if len(all_ref) > 0:
        pts_all = all_ref.reshape(-1, 3)
        diag_all = float(np.linalg.norm(pts_all.max(axis=0) - pts_all.min(axis=0)))
        vol_err_all = _check_volume_match(our_total_vol, ref_total_vol, diag_all, "total_vol")
        if vol_err_all:
            mismatches.append(vol_err_all)

    if mismatches:
        verdict = "wrong"
        reason = "; ".join(mismatches[:6])
    elif ref_total_tris == 0 and our_total_tris == 0:
        verdict = "no_mesh_geometry"
        reason = "zero_triangles_both_non_mesh_object" if ref["has_non_mesh_object"] else "zero_triangles_both"
    else:
        verdict = "right"
        reason = "ok"

    return {
        **base,
        "verdict": verdict,
        "reason": reason,
        "our_unit": our_unit,
        "our_parts": len(our_parts),
        "our_tris": our_total_tris,
        "our_vol": our_total_vol,
        "max_pos_err_mm": max_pos_err,
        "warnings": our_info.get("warnings", [])[:5],
    }


# ---- Self-check: known-answer canaries + 12 planted errors (exit != 0 on any miss)

def _box_mesh(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v_rows = [
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ]
    f_rows = [
        [0, 2, 1], [0, 3, 2],
        [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6],
        [1, 2, 6], [1, 6, 5],
        [3, 0, 4], [3, 4, 7],
    ]
    if np is None:
        return v_rows, f_rows
    return np.array(v_rows, dtype=np.float64), np.array(f_rows, dtype=np.int64)


def _write_canary_3mf(path):
    """2-part inch 3MF: part 1 translated by (2,3,4), part 2 mirrored nested component (-1,1,1) + (5,0,0)."""
    V, F = _box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    verts_xml = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in V)
    tris_xml = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in F)
    xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="inch" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
        '  <resources>\n'
        f'    <object id="1" type="model"><mesh><vertices>{verts_xml}</vertices><triangles>{tris_xml}</triangles></mesh></object>\n'
        '    <object id="2" type="model"><components>\n'
        '      <component objectid="1" transform="-1 0 0 0 1 0 0 0 1 5 0 0"/>\n'
        '    </components></object>\n'
        '  </resources>\n'
        '  <build>\n'
        '    <item objectid="1" transform="1 0 0 0 1 0 0 0 1 2 3 4"/>\n'
        '    <item objectid="2"/>\n'
        '  </build>\n'
        '</model>\n'
    )
    with zipfile.ZipFile(path, "w") as z:
        z.writestr(
            "[Content_Types].xml",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
            '</Types>',
        )
        z.writestr(
            "_rels/.rels",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            '</Relationships>',
        )
        z.writestr("3D/3dmodel.model", xml)


def run_selfcheck():
    """Verify known-answer canaries and all 12 planted errors. Returns list of failures (empty = PASS)."""
    failures = []
    if not os.path.exists(TOOL):
        return [f"C# tool not built: expected release binary"]

    with tempfile.TemporaryDirectory(prefix="g3_selfcheck_") as work:
        # --- Canary 1: Writer canary (asymmetric solid, local & UTM-shifted) ---
        V0, F0 = _box_mesh((0.123456789012, -0.234567890123, 0.345678901234), (1.765432109876, 2.654321098765, 1.543210987654))
        # Thin 0.01-unit box shifted to UTM (5e5, 5.6e6, 350): below X ULP (0.03125) and Y ULP (0.5), collapses all faces in binary STL
        V_tiny, _ = _box_mesh((0.0, 0.0, 0.0), (0.01, 0.01, 0.01))
        for tag, Vc, expect_stl_bin_collapse in (("local", V0, False), ("utm", V_tiny + np.array([500000.0, 5600000.0, 350.0]), True)):
            sub = os.path.join(work, "canary_" + tag)
            os.makedirs(sub, exist_ok=True)
            raw_in = os.path.join(sub, "in.bin")
            write_raw_bin(raw_in, Vc, F0)
            p = subprocess.run(["dotnet", TOOL, "write-raw", raw_in, sub], capture_output=True, text=True, timeout=60)
            if p.returncode != 0:
                failures.append(f"canary_writer_{tag}: C# tool failed rc={p.returncode}")
                continue
            info = json.loads(p.stdout.strip().splitlines()[-1])
            V_ref, F_ref = read_raw_bin(os.path.join(sub, "ref.bin"))
            for fmt in FORMATS:
                fi = info["formats"][fmt]
                if not fi["ok"]:
                    failures.append(f"canary_writer_{tag}_{fmt}: write refused {fi['code']}")
                    continue
                j = judge_written_file(fmt, V_ref, F_ref, os.path.join(sub, fi["file"]))
                if j["verdict"] != "right":
                    failures.append(f"canary_writer_{tag}_{fmt}: got {j['verdict']} ({j['reason']})")
                if expect_stl_bin_collapse and fmt == "stl_bin":
                    if not j["format_limit_collapsed"] or not j["format_limit_opened"]:
                        failures.append(f"canary_writer_utm_stl_bin: expected format_limit collapse+open, got {j}")

        # --- Canary 2: 3MF import canary (2 parts, inch, translation + mirrored component) ---
        c3_dir = os.path.join(work, "canary_3mf")
        os.makedirs(c3_dir, exist_ok=True)
        c3_file = os.path.join(c3_dir, "canary.3mf")
        _write_canary_3mf(c3_file)
        p = subprocess.run(["dotnet", TOOL, "read-3mf", c3_file, c3_dir], capture_output=True, text=True, timeout=60)
        if p.returncode != 0:
            failures.append(f"canary_3mf: C# tool failed rc={p.returncode}")
        else:
            info3 = json.loads(p.stdout.strip().splitlines()[-1])
            our_parts = []
            for pf in info3.get("part_files", []):
                vp, fp = read_raw_bin(os.path.join(c3_dir, pf))
                our_parts.append(vp[fp] if len(fp) > 0 else np.zeros((0, 3, 3)))
            j3 = judge_3mf_import_case(c3_file, info3, our_parts)
            want_vol = 2.0 * (25.4 ** 3)
            if j3["verdict"] != "right" or j3["ref_unit"] != "inch" or j3["ref_parts"] != 2 or abs(j3["our_vol"] - want_vol) > 1e-2:
                failures.append(f"canary_3mf: unexpected result {j3}")

        # --- 12 Planted Errors ---
        pdir = os.path.join(work, "plants")
        os.makedirs(pdir, exist_ok=True)
        # Helper to write simple OBJ directly in Python
        def write_obj_py(p, V, F):
            with open(p, "w") as f:
                for v in V:
                    f.write(f"v {float(v[0])!r} {float(v[1])!r} {float(v[2])!r}\n")
                for t in F:
                    f.write(f"f {int(t[0])+1} {int(t[1])+1} {int(t[2])+1}\n")

        # 1. plant_writer_missing_tri
        f1 = os.path.join(pdir, "p1.obj")
        write_obj_py(f1, V0, F0[:-1])
        j = judge_written_file("obj", V0, F0, f1)
        if j["verdict"] != "wrong":
            failures.append(f"plant_1_missing_tri missed: {j}")

        # 2. plant_writer_flipped_tri
        f2 = os.path.join(pdir, "p2.obj")
        F_flip = F0.copy()
        F_flip[3] = F_flip[3, [0, 2, 1]]
        write_obj_py(f2, V0, F_flip)
        j = judge_written_file("obj", V0, F0, f2)
        if j["verdict"] != "wrong" or "flipped" not in j["reason"]:
            failures.append(f"plant_2_flipped_tri missed: {j}")

        # 3. plant_writer_shifted_vertex
        f3 = os.path.join(pdir, "p3.obj")
        V_shift = V0.copy()
        V_shift[0, 0] += 1e-8  # well beyond double tolerance 1e-12
        write_obj_py(f3, V_shift, F0)
        j = judge_written_file("obj", V0, F0, f3)
        if j["verdict"] != "wrong":
            failures.append(f"plant_3_shifted_vertex missed: {j}")

        # 4. plant_writer_extra_tri (open mesh so only the triangle-count check catches the extra triangle, not non-manifold)
        V_open = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [2.0, 1.0, 0.0]], dtype=np.float64)
        F_open_in = np.array([[0, 1, 2]], dtype=np.int64)
        F_open_extra = np.array([[0, 1, 2], [3, 4, 5]], dtype=np.int64)
        f4 = os.path.join(pdir, "p4.obj")
        write_obj_py(f4, V_open, F_open_extra)
        j = judge_written_file("obj", V_open, F_open_in, f4)
        if j["verdict"] != "wrong" or not j["reason"].startswith("tri_count_mismatch"):
            failures.append(f"plant_4_extra_tri missed: {j}")

        # 5. plant_writer_trunc_precision (round coordinates to 1e-5 in OBJ)
        f5 = os.path.join(pdir, "p5.obj")
        write_obj_py(f5, np.round(V0, 5), F0)
        j = judge_written_file("obj", V0, F0, f5)
        if j["verdict"] != "wrong":
            failures.append(f"plant_5_trunc_precision missed: {j}")

        # 6. plant_writer_format_limit_vs_bug (stl_bin at float32 => right+format_limit; coarser => wrong)
        V_utm = V_tiny + np.array([500000.0, 5600000.0, 350.0])
        f6_bad = os.path.join(pdir, "p6_bad.stl")
        with open(f6_bad, "wb") as f:
            f.write(b"bad_stl".ljust(80, b"\0") + struct.pack("<I", len(F0)))
            V_coarse = np.round(V_utm / 2.0) * 2.0  # coarser than float32 ULP 0.5
            for t in F0:
                pts = V_coarse[t].astype(np.float32).ravel()
                f.write(struct.pack("<12fH", 0, 0, 1, *pts, 0))
        j = judge_written_file("stl_bin", V_utm, F0, f6_bad)
        if j["verdict"] != "wrong":
            failures.append(f"plant_6_coarser_stl_bin missed: {j}")

        # Plants 7-10: 3MF import planted errors against canary.3mf
        ref3 = load_3mf_with_lib3mf(c3_file)
        good_parts = [p.copy() for p in ref3["parts"]]
        good_info = {"ok": True, "code": "Ok", "unit": "inch", "warnings": []}

        # 7. plant_3mf_wrong_unit (unscaled inch coordinates + wrong unit)
        j7 = judge_3mf_import_case(c3_file, {**good_info, "unit": "millimeter"}, [p / 25.4 for p in good_parts])
        if j7["verdict"] != "wrong" or "unit_mismatch" not in j7["reason"]:
            failures.append(f"plant_7_3mf_wrong_unit missed: {j7}")

        # 8. plant_3mf_missing_part
        j8 = judge_3mf_import_case(c3_file, good_info, good_parts[:1])
        if j8["verdict"] != "wrong" or "parts_mismatch" not in j8["reason"]:
            failures.append(f"plant_8_3mf_missing_part missed: {j8}")

        # 9. plant_3mf_unflipped_mirror (reverse winding of mirrored part 2)
        p9 = [good_parts[0], good_parts[1][:, [0, 2, 1], :]]
        j9 = judge_3mf_import_case(c3_file, good_info, p9)
        if j9["verdict"] != "wrong" or ("flipped" not in j9["reason"] and "vol" not in j9["reason"]):
            failures.append(f"plant_9_3mf_unflipped_mirror missed: {j9}")

        # 10. plant_3mf_wrong_transform (omit translation of part 1)
        p10 = [good_parts[0] - np.array([2.0, 3.0, 4.0]) * 25.4, good_parts[1]]
        j10 = judge_3mf_import_case(c3_file, good_info, p10)
        if j10["verdict"] != "wrong":
            failures.append(f"plant_10_3mf_wrong_transform missed: {j10}")

        # 11. plant_writer_fixed_collapse (collapsing a 1e-16 edge to 0 in OFF despite full double being allowed)
        V_sliv = np.array([[0.0, 0.0, 1e-16], [10.0, 0.0, 0.0], [0.0, 0.0, 0.0]], dtype=np.float64)
        F_sliv = np.array([[0, 1, 2]], dtype=np.int64)
        f11 = os.path.join(pdir, "p11.off")
        with open(f11, "w") as f:
            f.write("OFF\n3 1 0\n")
            for v in V_sliv:
                f.write(f"{float(v[0]):.15f} {float(v[1]):.15f} {float(v[2]):.15f}\n")
            f.write("3 0 1 2\n")
        j11 = judge_written_file("off", V_sliv, F_sliv, f11)
        if j11["verdict"] != "wrong" or j11["reason"] != "writer_precision_collapse":
            failures.append(f"plant_11_writer_fixed_collapse missed: {j11}")

        # 12. plant_writer_nonmanifold_pinch (fixed decimals merge two boxes 2e-16 apart onto one 4-face edge, 0 collapses)
        Va, Fa = _box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
        Vb, Fb = _box_mesh((1.0 + 2e-16, 1.0 + 2e-16, 0.0), (2.0, 2.0, 1.0))
        V_nm = np.vstack([Va, Vb])
        F_nm = np.vstack([Fa, Fb + len(Va)])
        f12 = os.path.join(pdir, "p12.off")
        with open(f12, "w") as f:
            f.write(f"OFF\n{len(V_nm)} {len(F_nm)} 0\n")
            for v in V_nm:
                f.write(f"{float(v[0]):.15f} {float(v[1]):.15f} {float(v[2]):.15f}\n")
            for t in F_nm:
                f.write(f"3 {int(t[0])} {int(t[1])} {int(t[2])}\n")
        j12 = judge_written_file("off", V_nm, F_nm, f12)
        if j12["verdict"] != "wrong" or j12["reason"] != "writer_precision_nonmanifold":
            failures.append(f"plant_12_writer_nonmanifold_pinch missed: {j12}")

        # 13. plant_writer_reader_error (unreadable/corrupt GLB file)
        f13 = os.path.join(pdir, "p13_corrupt.glb")
        with open(f13, "wb") as f:
            f.write(b"NOT_A_VALID_GLB_FILE_BYTES")
        j13 = judge_written_file("glb", V0, F0, f13)
        if j13["verdict"] != "wrong" or not j13["reason"].startswith("reader_error:"):
            failures.append(f"plant_13_writer_reader_error missed: {j13}")

        # 14. plant_writer_3mf_lib3mf_conformance (missing _rels/.rels: trimesh loads matching geometry, lib3mf rejects)
        f14 = os.path.join(pdir, "p14_norels.3mf")
        v_xml0 = "".join(f'<vertex x="{float(v[0])!r}" y="{float(v[1])!r}" z="{float(v[2])!r}"/>' for v in V0)
        t_xml0 = "".join(f'<triangle v1="{int(t[0])}" v2="{int(t[1])}" v3="{int(t[2])}"/>' for t in F0)
        with zipfile.ZipFile(f14, "w") as z:
            z.writestr(
                "3D/3dmodel.model",
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                f'<resources><object id="1" type="model"><mesh><vertices>{v_xml0}</vertices>'
                f'<triangles>{t_xml0}</triangles></mesh></object></resources>'
                '<build><item objectid="1"/></build></model>',
            )
        j14 = judge_written_file("3mf", V0, F0, f14)
        if j14["verdict"] != "wrong" or j14["reason"] != "lib3mf_conformance_failed":
            failures.append(f"plant_14_writer_3mf_lib3mf_conformance missed: {j14}")

        # 15. plant_writer_surface_opened (vertex split by 1e-13 < tol opens closed box with 0 collapses & 0 non-manifold)
        V_open_box = np.vstack([Va, Va[:1] + np.array([[1e-13, 0.0, 0.0]])])
        F_open_box = Fa.copy()
        F_open_box[0, 0] = 8  # replace vertex 0 on one face only
        f15 = os.path.join(pdir, "p15_opened.obj")
        write_obj_py(f15, V_open_box, F_open_box)
        j15 = judge_written_file("obj", Va, Fa, f15)
        if j15["verdict"] != "wrong" or j15["reason"] != "writer_precision_opened":
            failures.append(f"plant_15_writer_surface_opened missed: {j15}")

        # 16. plant_writer_gltf_tight_tol (1e-5 shift in real glTF exceeds float32 ULP tol ~1e-7)
        import trimesh as _tm
        V_g_shift = Va.copy()
        V_g_shift[0, 0] += 1e-5
        f16 = os.path.join(pdir, "p16_shift.glb")
        with open(f16, "wb") as f:
            f.write(_tm.Trimesh(vertices=V_g_shift, faces=Fa, process=False).export(file_type="glb"))
        j16 = judge_written_file("glb", Va, Fa, f16)
        if j16["verdict"] != "wrong" or j16["reason"] != "position_precision_exceeded":
            failures.append(f"plant_16_writer_gltf_tight_tol missed: {j16}")

        # 17. plant_writer_non_finite_tol (coords > float32 max produce NaN glTF tol; must reject, never pass)
        f17 = os.path.join(pdir, "p17_box.glb")
        with open(f17, "wb") as f:
            f.write(_tm.Trimesh(vertices=Va, faces=Fa, process=False).export(file_type="glb"))
        j17 = judge_written_file("glb", Va * 1e39, Fa, f17)
        if j17["verdict"] != "wrong" or j17["reason"] != "non_finite_tolerance":
            failures.append(f"plant_17_writer_non_finite_tol missed: {j17}")

        # 18-22. trimesh_fallback 3MF branch: unit, part count, tri count, geometry, refused-valid
        f_fb2 = os.path.join(pdir, "p_fb2.3mf")
        v_xml_a = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in Va)
        t_xml_a = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in Fa)
        with zipfile.ZipFile(f_fb2, "w") as z:
            z.writestr(
                "3D/3dmodel.model",
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                f'<resources><object id="1" type="model"><mesh><vertices>{v_xml_a}</vertices>'
                f'<triangles>{t_xml_a}</triangles></mesh></object></resources>'
                '<build><item objectid="1"/><item objectid="1" transform="1 0 0 0 1 0 0 0 1 3 0 0"/></build></model>',
            )
        fb_p0 = Va[Fa]
        fb_p1 = (Va + np.array([3.0, 0.0, 0.0]))[Fa]
        fb_ok_info = {"ok": True, "code": "Ok", "unit": "millimeter", "warnings": []}
        j_fb_ok = judge_3mf_import_case(f_fb2, fb_ok_info, [fb_p0, fb_p1])
        if j_fb_ok["ref_reader"] != "trimesh_fallback" or j_fb_ok["verdict"] != "right":
            failures.append(f"plant_fb_baseline failed: {j_fb_ok}")
        # 18. trimesh_fallback wrong unit
        j18 = judge_3mf_import_case(f_fb2, {**fb_ok_info, "unit": "meter"}, [fb_p0, fb_p1])
        if j18["verdict"] != "wrong" or "unit_mismatch" not in j18["reason"]:
            failures.append(f"plant_18_fb_wrong_unit missed: {j18}")
        # 19. trimesh_fallback wrong part count (merged into 1 part)
        j19 = judge_3mf_import_case(f_fb2, fb_ok_info, [np.concatenate([fb_p0, fb_p1], axis=0)])
        if j19["verdict"] != "wrong" or "parts_mismatch" not in j19["reason"]:
            failures.append(f"plant_19_fb_wrong_parts missed: {j19}")
        # 20. trimesh_fallback wrong triangle count
        j20 = judge_3mf_import_case(f_fb2, fb_ok_info, [fb_p0[:-1], fb_p1])
        if j20["verdict"] != "wrong" or "total_tris_mismatch" not in j20["reason"]:
            failures.append(f"plant_20_fb_wrong_tris missed: {j20}")
        # 21. trimesh_fallback geometry shifted (same unit, parts, tris, volume)
        j21 = judge_3mf_import_case(f_fb2, fb_ok_info, [fb_p0 + np.array([5.0, 0.0, 0.0]), fb_p1])
        if j21["verdict"] != "wrong" or "merged_" not in j21["reason"]:
            failures.append(f"plant_21_fb_wrong_geom missed: {j21}")
        # 22. trimesh_fallback refused valid -> refused (never right)
        j22 = judge_3mf_import_case(f_fb2, {"ok": False, "code": "FileParsingError", "message": "refused"}, [])
        if j22["verdict"] != "refused":
            failures.append(f"plant_22_fb_refused_valid missed: {j22}")

        # 23. lib3mf branch refused valid -> refused (never right)
        j23 = judge_3mf_import_case(c3_file, {"ok": False, "code": "FileParsingError", "message": "refused"}, [])
        if j23["verdict"] != "refused":
            failures.append(f"plant_23_lib3mf_refused_valid missed: {j23}")

        # 24. lib3mf branch volume-only mismatch (thin box top face +0.001mm passes position tol 1.414e-3 but fails vol tol)
        V_thin, F_thin = _box_mesh((0.0, 0.0, 0.0), (100.0, 100.0, 0.05))
        f24 = os.path.join(pdir, "p24_thin.3mf")
        vx_t = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in V_thin)
        tx_t = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in F_thin)
        with zipfile.ZipFile(f24, "w") as z:
            z.writestr(
                "[Content_Types].xml",
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                '</Types>',
            )
            z.writestr(
                "_rels/.rels",
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
                '</Relationships>',
            )
            z.writestr(
                "3D/3dmodel.model",
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                f'<resources><object id="1" type="model"><mesh><vertices>{vx_t}</vertices>'
                f'<triangles>{tx_t}</triangles></mesh></object></resources>'
                '<build><item objectid="1"/></build></model>',
            )
        V_thin_pert = V_thin.copy()
        V_thin_pert[V_thin_pert[:, 2] > 0.0, 2] += 0.001  # < 1e-5 * 141.42 = 1.414e-3, yet dV = 10 > 2.83 mm^3
        j24 = judge_3mf_import_case(f24, {"ok": True, "code": "Ok", "unit": "millimeter", "warnings": []}, [V_thin_pert[F_thin]])
        if j24["verdict"] != "wrong" or "vol" not in j24["reason"]:
            failures.append(f"plant_24_lib3mf_volume_only missed: {j24}")

    return failures


# ---- Planning & Fetching

def plan_writers(data_dir, out_jsonl, n_pilot, n_main, n_stress):
    os.makedirs(data_dir, exist_ok=True)
    files = tp.file_list(data_dir)
    meta_csv = os.path.join(data_dir, "geometry_data.csv")
    tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta_csv)
    with open(meta_csv) as f:
        tris = {r["file_id"]: int(r["num_faces"] or 0) for r in csv.DictReader(f)}

    eligible = sorted(
        (k for k in files if k not in DEV_EXCLUDED_IDS and 1 <= tris.get(k, 0) <= MAX_TRIS_WRITERS),
        key=int,
    )
    order = seeded_shuffle(eligible, SEED_WRITERS)
    need = n_pilot + n_main + n_stress
    if len(order) < need:
        sys.exit(f"not enough eligible Thingi10K models: have {len(order)}, need {need}")

    rows = []
    for idx, k in enumerate(order[:n_pilot]):
        rows.append({"idx": idx, "split": "pilot", "id": k, "regime": "none", "file": files[k], "meta_tris": tris[k]})
    for idx, k in enumerate(order[n_pilot : n_pilot + n_main], start=n_pilot):
        rows.append({"idx": idx, "split": "main", "id": k, "regime": "none", "file": files[k], "meta_tris": tris[k]})
    for idx, k in enumerate(order[n_pilot + n_main : need], start=n_pilot + n_main):
        for reg in STRESS_REGIMES:
            rows.append({"idx": idx, "split": "stress", "id": k, "regime": reg, "file": files[k], "meta_tris": tris[k]})

    with open(out_jsonl, "w") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    print(f"Planned writers: {n_pilot} pilot + {n_main} main + {n_stress}x{len(STRESS_REGIMES)} stress ({len(rows)} cases) from {len(eligible)} eligible Thingi10K models (seed {SEED_WRITERS})")


def _read_jsonl(path):
    with open(path) as f:
        return [json.loads(l) for l in f if l.strip()]


def fetch_writers(data_dir, cases_jsonl, split="all"):
    cases = _read_jsonl(cases_jsonl)
    if split != "all":
        cases = [c for c in cases if c["split"] == split]
    todo = sorted({(c["id"], c["file"]) for c in cases})
    mesh_dir = os.path.join(data_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda x: tp.fetch_file(f"{tp.BASE}/resolve/main/{x[1]}", os.path.join(mesh_dir, os.path.basename(x[1]))), todo))
    print(f"Fetched {len(todo)} Thingi10K models (split={split})")


def plan_3mf(out_jsonl, n_pilot, n_main):
    seen_sha = set()
    pool = []
    for repo, commit, lic, pat, grp in THREEMF_GITHUB_SOURCES:
        tree_raw = subprocess.check_output(["gh", "api", f"repos/{repo}/git/trees/{commit}?recursive=1"], text=True)
        tree_json = json.loads(tree_raw)
        if tree_json.get("truncated"):
            sys.exit(f"GitHub git tree truncated for {repo}@{commit}; cannot enumerate files safely")
        tree = tree_json["tree"]
        for e in tree:
            if e.get("type") != "blob":
                continue
            p = e["path"]
            if not re.search(pat, p, re.I):
                continue
            if NEG_3MF_RE.search(p):
                continue
            sha = e["sha"]
            if sha in seen_sha:
                continue
            seen_sha.add(sha)
            pool.append({
                "source_type": "github",
                "repo": repo,
                "commit": commit,
                "path": p,
                "license": lic,
                "blob_sha": sha,
                "size": e.get("size", 0),
                "source_group": grp,
                "id": f"{repo}:{p}",
            })
    for ds, rev, lic, fname, grp in THREEMF_HF_SOURCES:
        pool.append({
            "source_type": "huggingface",
            "repo": ds,
            "commit": rev,
            "path": fname,
            "license": lic,
            "blob_sha": hashlib.sha256(f"{ds}:{rev}:{fname}".encode()).hexdigest()[:16],
            "size": 0,
            "source_group": grp,
            "id": f"hf:{ds}:{fname}",
        })

    pool.sort(key=lambda x: x["id"])
    order = seeded_shuffle(pool, SEED_3MF)
    total_avail = len(order)
    need = n_pilot + n_main
    if total_avail < need:
        sys.exit(f"not enough unique permissive 3MF files: have {total_avail}, need {need}")
    rows = []
    for idx, item in enumerate(order[:need]):
        split = "pilot" if idx < n_pilot else "main"
        rows.append({"idx": idx, "split": split, **item})

    with open(out_jsonl, "w") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    print(f"Planned 3MF import: {min(n_pilot, len(rows))} pilot + {max(0, len(rows) - n_pilot)} main (from {total_avail} unique permissive .3mf files, seed {SEED_3MF})")


def _threemf_local_name(case):
    h = hashlib.sha256(case["id"].encode("utf-8")).hexdigest()[:16]
    return f"{h}.3mf"


def fetch_3mf(data_dir, cases_jsonl, split="all"):
    cases = _read_jsonl(cases_jsonl)
    if split != "all":
        cases = [c for c in cases if c["split"] == split]
    out_dir = os.path.join(data_dir, "3mf")
    os.makedirs(out_dir, exist_ok=True)
    ok = 0
    for c in cases:
        dst = os.path.join(out_dir, _threemf_local_name(c))
        if os.path.exists(dst) and os.path.getsize(dst) > 0:
            ok += 1
            continue
        if c["source_type"] == "github":
            # Git blob API handles files up to 100 MB reliably without URL-encoding issues on unicode paths
            raw = subprocess.check_output(
                ["gh", "api", "-H", "Accept: application/vnd.github.raw", f"repos/{c['repo']}/git/blobs/{c['blob_sha']}"]
            )
            with open(dst + ".part", "wb") as f:
                f.write(raw)
            os.replace(dst + ".part", dst)
            ok += 1
        elif c["source_type"] == "huggingface":
            url = f"https://huggingface.co/datasets/{c['repo']}/resolve/{c['commit']}/{c['path']}"
            tp.fetch_file(url, dst)
            ok += 1
    print(f"Fetched {ok}/{len(cases)} 3MF files (split={split})")


# ---- Running measurements locally

def run_writers(
    data_dir,
    cases_jsonl,
    rows_jsonl,
    split="pilot",
    timeout_format=DEFAULT_TIMEOUT_FORMAT_S,
    timeout_model=DEFAULT_TIMEOUT_MODEL_S,
    allow_dirty=False,
):
    prov = collect_provenance()
    if prov["commit"].endswith("-dirty") and not allow_dirty:
        sys.exit("Refusing to run measurement on a dirty git working tree (commit changes first or pass --allow-dirty).")
    failures = run_selfcheck()
    if failures:
        sys.exit("SELFCHECK FAILED:\n" + "\n".join(failures))
    print(
        f"SELFCHECK OK (commit={prov['commit']}, library_commit={prov['library_commit']}, "
        f"harness_sha256={prov['harness_sha256'][:12]}); running writers split={split} "
        f"(limits: {timeout_format}s/format, {timeout_model}s/model)",
        flush=True,
    )

    cases = _read_jsonl(cases_jsonl)
    if split != "all":
        cases = [c for c in cases if c["split"] == split]

    done = set()
    if os.path.exists(rows_jsonl):
        for r in _read_jsonl(rows_jsonl):
            if r.get("status") != "missing_input":
                done.add((r["id"], r["regime"], r["split"]))

    mesh_dir = os.path.join(data_dir, "meshes")
    todo = [c for c in cases if (c["id"], c["regime"], c["split"]) not in done]
    print(f"Todo: {len(todo)}/{len(cases)} cases", flush=True)

    for ci, c in enumerate(todo, 1):
        src = os.path.join(mesh_dir, os.path.basename(c["file"]))
        t0 = time.monotonic()
        row = {
            **prov,
            "idx": c["idx"],
            "split": c["split"],
            "id": c["id"],
            "ext": os.path.splitext(c["file"])[1].lower().lstrip("."),
            "regime": c["regime"],
            "meta_tris": c["meta_tris"],
        }
        if not os.path.exists(src):
            row["status"] = "missing_input"
            row["case_s"] = round(time.monotonic() - t0, 2)
        else:
            with tempfile.TemporaryDirectory(prefix="g3_w_") as work:
                try:
                    p_load = subprocess.run(
                        ["dotnet", TOOL, "load-ref", src, work, "--regime", c["regime"]],
                        capture_output=True,
                        text=True,
                        errors="replace",
                        timeout=min(timeout_format, timeout_model),
                    )
                    lines = [l for l in p_load.stdout.splitlines() if l.startswith("{")]
                    if p_load.returncode != 0 or not lines:
                        row["status"] = "crash"
                        err_src = (p_load.stderr or "").strip() or (p_load.stdout or "").strip() or f"rc={p_load.returncode}"
                        row["error"] = sanitize_text(err_src[-240:])
                    else:
                        info = json.loads(lines[-1])
                        if not info.get("load_ok"):
                            row["status"] = "input_unreadable"
                            row["load_error"] = info.get("load_error", "")
                            row["load_ms"] = info.get("load_ms", 0.0)
                        else:
                            row["status"] = "ok"
                            row["load_ms"] = info.get("load_ms", 0.0)
                            row["verts"] = info["verts"]
                            row["tris"] = info["tris"]
                            ref_bin = os.path.join(work, "ref.bin")
                            rem_model = timeout_model - (time.monotonic() - t0)
                            with _time_limit(rem_model):
                                V_in, F_in = read_raw_bin(ref_bin)
                                T_in = V_in[F_in] if len(F_in) > 0 else np.zeros((0, 3, 3), dtype=np.float64)
                                _, in_degen = tri_areas_and_degen(T_in)
                                _, in_bnd, in_nm, in_closed = topology_closedness(T_in)
                            row["in_degen"] = int(np.sum(in_degen))
                            row["in_closed"] = bool(in_closed)
                            row["in_boundary_edges"] = int(in_bnd)
                            row["in_nonmanifold_edges"] = int(in_nm)
                            in_topo = (in_degen, in_bnd, in_nm, in_closed)

                            fmts_out = {}
                            for fmt in FORMATS:
                                rem_model = timeout_model - (time.monotonic() - t0)
                                if rem_model <= 0.0:
                                    fmts_out[fmt] = {
                                        "verdict": "timeout",
                                        "reason": f"model_timeout>{timeout_model}s",
                                    }
                                    continue
                                fmt_budget = min(float(timeout_format), rem_model)
                                t_fmt0 = time.monotonic()
                                fmt_dir = os.path.join(work, "fmt_" + fmt)
                                try:
                                    pf = subprocess.run(
                                        ["dotnet", TOOL, "write-raw", ref_bin, fmt_dir, "--formats", fmt, "--skip-ref"],
                                        capture_output=True,
                                        text=True,
                                        errors="replace",
                                        timeout=fmt_budget,
                                    )
                                except subprocess.TimeoutExpired:
                                    fmts_out[fmt] = {
                                        "verdict": "timeout",
                                        "reason": f"write_timeout>{timeout_format}s",
                                    }
                                    continue
                                flines = [l for l in pf.stdout.splitlines() if l.startswith("{")]
                                if pf.returncode != 0 or not flines:
                                    err_src = (pf.stderr or "").strip() or (pf.stdout or "").strip() or f"rc={pf.returncode}"
                                    fmts_out[fmt] = {
                                        "verdict": "crash",
                                        "reason": "driver_crash:" + sanitize_text(err_src[-200:]),
                                    }
                                    continue
                                finfo_wrap = json.loads(flines[-1])
                                fi = finfo_wrap["formats"][fmt]
                                if not fi["ok"]:
                                    if fi.get("exception"):
                                        fmts_out[fmt] = {
                                            "verdict": "crash",
                                            "reason": "writer_exception:" + fi["exception"],
                                            "code": fi["code"],
                                            "message": fi.get("message", ""),
                                            "write_ms": fi["write_ms"],
                                            "bytes": fi["bytes"],
                                        }
                                    else:
                                        fmts_out[fmt] = {
                                            "verdict": "refused",
                                            "code": fi["code"],
                                            "message": fi.get("message", ""),
                                            "write_ms": fi["write_ms"],
                                            "bytes": fi["bytes"],
                                        }
                                else:
                                    rem_judge = fmt_budget - (time.monotonic() - t_fmt0)
                                    try:
                                        with _time_limit(rem_judge):
                                            j = judge_written_file(
                                                fmt, V_in, F_in, os.path.join(fmt_dir, fi["file"]), in_topo=in_topo
                                            )
                                    except _CaseTimeout:
                                        fmts_out[fmt] = {
                                            "verdict": "timeout",
                                            "reason": f"judge_timeout>{timeout_format}s",
                                            "write_ms": fi["write_ms"],
                                            "bytes": fi["bytes"],
                                        }
                                        continue
                                    j["write_ms"] = fi["write_ms"]
                                    j["bytes"] = fi["bytes"]
                                    fmts_out[fmt] = j
                            row["formats"] = fmts_out
                except (subprocess.TimeoutExpired, _CaseTimeout):
                    row["status"] = "timeout"
            row["case_s"] = round(time.monotonic() - t0, 2)

        with open(rows_jsonl, "a") as out_f:
            out_f.write(json.dumps(row) + "\n")
        bad_fmts = [f for f, v in row.get("formats", {}).items() if v["verdict"] != "right"]
        print(f"[{ci}/{len(todo)}] id={c['id']} regime={c['regime']} status={row['status']} tris={row.get('tris', '-')} bad={bad_fmts} {row['case_s']:.1f}s", flush=True)


def run_3mf(data_dir, cases_jsonl, rows_jsonl, split="pilot", timeout_s=DEFAULT_TIMEOUT_3MF_S, allow_dirty=False):
    prov = collect_provenance()
    if prov["commit"].endswith("-dirty") and not allow_dirty:
        sys.exit("Refusing to run measurement on a dirty git working tree (commit changes first or pass --allow-dirty).")
    failures = run_selfcheck()
    if failures:
        sys.exit("SELFCHECK FAILED:\n" + "\n".join(failures))
    print(
        f"SELFCHECK OK (commit={prov['commit']}, library_commit={prov['library_commit']}, "
        f"harness_sha256={prov['harness_sha256'][:12]}); running 3MF import split={split} (limit: {timeout_s}s/file)",
        flush=True,
    )

    cases = _read_jsonl(cases_jsonl)
    if split != "all":
        cases = [c for c in cases if c["split"] == split]

    done = set()
    if os.path.exists(rows_jsonl):
        for r in _read_jsonl(rows_jsonl):
            if r.get("verdict") != "missing_input":
                done.add((r["id"], r["split"]))

    src_dir = os.path.join(data_dir, "3mf")
    todo = [c for c in cases if (c["id"], c["split"]) not in done]
    print(f"Todo: {len(todo)}/{len(cases)} 3MF files", flush=True)

    for ci, c in enumerate(todo, 1):
        src = os.path.join(src_dir, _threemf_local_name(c))
        t0 = time.monotonic()
        row = {
            **prov,
            "idx": c["idx"],
            "split": c["split"],
            "id": c["id"],
            "repo": c["repo"],
            "license": c["license"],
            "source_group": c["source_group"],
        }
        if not os.path.exists(src):
            row["verdict"] = "missing_input"
        else:
            with tempfile.TemporaryDirectory(prefix="g3_3mf_") as work:
                try:
                    p = subprocess.run(
                        ["dotnet", TOOL, "read-3mf", src, work],
                        capture_output=True,
                        text=True,
                        errors="replace",
                        timeout=timeout_s,
                    )
                    lines = [l for l in p.stdout.splitlines() if l.startswith("{")]
                    if p.returncode != 0 or not lines:
                        row["verdict"] = "crash"
                        err_src = (p.stderr or "").strip() or (p.stdout or "").strip() or f"rc={p.returncode}"
                        row["reason"] = sanitize_text(err_src[-240:])
                    else:
                        info = json.loads(lines[-1])
                        row["read_ms"] = info.get("read_ms", 0.0)
                        rem = float(timeout_s) - (time.monotonic() - t0)
                        with _time_limit(rem):
                            our_parts = []
                            if info.get("ok"):
                                for pf in info.get("part_files", []):
                                    vp, fp = read_raw_bin(os.path.join(work, pf))
                                    our_parts.append(vp[fp] if len(fp) > 0 else np.zeros((0, 3, 3), dtype=np.float64))
                            j = judge_3mf_import_case(src, info, our_parts)
                        row.update(j)
                except (subprocess.TimeoutExpired, _CaseTimeout):
                    row["verdict"] = "timeout"
                    row["reason"] = f"timeout>{timeout_s}s"
        row["case_s"] = round(time.monotonic() - t0, 2)
        with open(rows_jsonl, "a") as out_f:
            out_f.write(json.dumps(row) + "\n")
        print(f"[{ci}/{len(todo)}] {c['id']} verdict={row['verdict']} tris={row.get('ref_tris', '-')} {row['case_s']:.1f}s {row.get('reason', '')[:80]}", flush=True)


# ---- Summaries

def _median(xs):
    if not xs:
        return 0.0
    s = sorted(xs)
    m = len(s)
    return s[m // 2] if m % 2 == 1 else 0.5 * (s[m // 2 - 1] + s[m // 2])


def _dedup_rows(rows_files, split, key_fn, allow_mixed_commits=False):
    by_key = {}
    for path in rows_files:
        for r in _read_jsonl(path):
            if split == "all" or r["split"] == split:
                by_key[key_fn(r)] = r
    rows = list(by_key.values())
    commits = sorted({r.get("commit", "?") for r in rows})
    lib_commits = sorted({r.get("library_commit", "") for r in rows if r.get("library_commit")})
    harness_hashes = sorted({r.get("harness_sha256", "") for r in rows if r.get("harness_sha256")})
    if not allow_mixed_commits:
        if len(commits) > 1:
            raise ValueError(f"mixed commits in summary rows: {commits} (pass --allow-mixed-commits to override)")
        if len(lib_commits) > 1:
            raise ValueError(f"mixed library_commit values in summary rows: {lib_commits}")
        if len(harness_hashes) > 1:
            raise ValueError(f"mixed harness_sha256 values in summary rows: {[h[:12] for h in harness_hashes]}")
    return rows, commits


def summarize_writers(rows_files, split="main", allow_mixed_commits=False):
    rows, commits = _dedup_rows(
        rows_files,
        split,
        key_fn=lambda r: (r["id"], r["regime"], r["split"]),
        allow_mixed_commits=allow_mixed_commits,
    )
    lib_commits = sorted({r.get("library_commit", "?") for r in rows})
    h_hashes = sorted({r.get("harness_sha256", "?")[:12] for r in rows})

    regimes = sorted({r["regime"] for r in rows}, key=lambda x: (0 if x == "none" else 1, x))
    print(f"## Writers summary (split={split}, rows={len(rows)}, commits={commits}, library_commits={lib_commits}, harness_sha256={h_hashes})")
    for reg in regimes:
        sub = [r for r in rows if r["regime"] == reg]
        n_total = len(sub)
        n_unreadable = sum(1 for r in sub if r["status"] == "input_unreadable")
        n_missing = sum(1 for r in sub if r["status"] == "missing_input")
        n_timeout_m = sum(1 for r in sub if r["status"] == "timeout")
        n_crash_m = sum(1 for r in sub if r["status"] == "crash")
        n_ok_m = sum(1 for r in sub if r["status"] == "ok")
        n_closed_m = sum(1 for r in sub if r["status"] == "ok" and r.get("in_closed"))
        print(
            f"\n### Regime `{reg}` (models={n_total}, loaded={n_ok_m}, closed={n_closed_m}, input_unreadable={n_unreadable}, "
            f"timeout={n_timeout_m}, crash={n_crash_m}, missing_input={n_missing})"
        )
        print("| Format | Total | Right | Right % (95% Wilson) | Wrong | Refused | Timeout | Crash | Format-limit collapsed | Format-limit opened | Format-limit nonmanifold | Median write ms | Slowest write ms |")
        print("|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        wrong_cases = []
        for fmt in FORMATS:
            c = Counter()
            fl_col = fl_open = fl_nm = 0
            w_ms = []
            for r in sub:
                if r["status"] == "timeout":
                    c["timeout"] += 1
                    continue
                if r["status"] == "crash":
                    c["crash"] += 1
                    continue
                if r["status"] in ("input_unreadable", "missing_input"):
                    c[r["status"]] += 1
                    continue
                finfo = r["formats"][fmt]
                v = finfo["verdict"]
                c[v] += 1
                if finfo.get("format_limit_collapsed"):
                    fl_col += 1
                if finfo.get("format_limit_opened"):
                    fl_open += 1
                if finfo.get("format_limit_nonmanifold"):
                    fl_nm += 1
                if "write_ms" in finfo:
                    w_ms.append(float(finfo["write_ms"]))
                if v == "wrong":
                    wrong_cases.append((fmt, r["id"], r["regime"], r.get("tris"), finfo.get("reason"), finfo.get("max_rel_err"), finfo.get("bad_tris")))
            denom = n_total - c["input_unreadable"] - c["missing_input"]
            lo, hi = wilson(c["right"], denom)
            pct = f"{100.0 * c['right'] / denom:.1f}% ({lo:.1f}–{hi:.1f}%)" if denom > 0 else "n/a"
            med = _median(w_ms)
            slow = max(w_ms) if w_ms else 0.0
            print(f"| `{fmt}` | {denom} | {c['right']} | {pct} | {c['wrong']} | {c['refused']} | {c['timeout']} | {c['crash']} | {fl_col} | {fl_open} | {fl_nm} | {med:.1f} | {slow:.1f} |")
        if wrong_cases:
            print(f"\nWrong cases in regime `{reg}` ({len(wrong_cases)}):")
            for w in wrong_cases[:50]:
                print("  -", w)


def summarize_3mf(rows_files, split="main", allow_mixed_commits=False):
    rows, commits = _dedup_rows(
        rows_files,
        split,
        key_fn=lambda r: (r["id"], r["split"]),
        allow_mixed_commits=allow_mixed_commits,
    )
    lib_commits = sorted({r.get("library_commit", "?") for r in rows})
    h_hashes = sorted({r.get("harness_sha256", "?")[:12] for r in rows})

    readers = Counter(r.get("ref_reader", "unknown") for r in rows)
    n_unsup = sum(1 for r in rows if r["verdict"] == "ref_unsupported")
    n_nogeom = sum(1 for r in rows if r["verdict"] == "no_mesh_geometry")
    n_missing = sum(1 for r in rows if r["verdict"] == "missing_input")
    print(
        f"## 3MF import summary (split={split}, files={len(rows)}, commits={commits}, "
        f"library_commits={lib_commits}, harness_sha256={h_hashes}, "
        f"ref_readers={dict(readers)}, no_mesh_geometry={n_nogeom}, ref_unsupported={n_unsup}, missing_input={n_missing})"
    )

    def _print_table(title, key_label, buckets):
        print(f"\n### {title}")
        print(f"| {key_label} | Files | Compared mesh files | Right | Right % (95% Wilson) | Wrong | Refused (valid) | No mesh geom | Refused (invalid) | Ref unsupported | Missing | Timeout | Crash | Median read ms | Slowest read ms |")
        print("|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for bname, sub in buckets:
            c = Counter(r["verdict"] for r in sub)
            valid_n = len(sub) - c["refused_invalid"] - c["ref_unsupported"] - c["no_mesh_geometry"] - c["missing_input"]
            lo, hi = wilson(c["right"], valid_n)
            pct = f"{100.0 * c['right'] / valid_n:.1f}% ({lo:.1f}–{hi:.1f}%)" if valid_n > 0 else "n/a"
            ms = [float(r["read_ms"]) for r in sub if "read_ms" in r]
            print(
                f"| `{bname}` | {len(sub)} | {valid_n} | {c['right']} | {pct} | {c['wrong']} | "
                f"{c['refused']} | {c['no_mesh_geometry']} | {c['refused_invalid']} | {c['ref_unsupported']} | "
                f"{c['missing_input']} | {c['timeout']} | {c['crash']} | {_median(ms):.1f} | {(max(ms) if ms else 0.0):.1f} |"
            )

    groups = [("all", rows)] + [
        (g, [r for r in rows if r.get("source_group") == g])
        for g in sorted({r.get("source_group", "unknown") for r in rows})
    ]
    _print_table("By source group", "Group", groups)

    reader_buckets = [
        (rr, [r for r in rows if r.get("ref_reader", "unknown") == rr])
        for rr in sorted(readers.keys())
    ]
    _print_table("By reference reader", "Reference reader", reader_buckets)

    print("\nNon-right cases:")
    for r in rows:
        if r["verdict"] != "right":
            print(f"  - [{r['verdict']}] {r['id']} ({r['license']}, {r['source_group']}, ref={r.get('ref_reader', '?')}): {r.get('reason', '')} | ref_err={r.get('ref_err', '')}")


def main():
    p = argparse.ArgumentParser(description="Group A benchmark runner & independent judge (#3423)")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("selfcheck")

    pw = sub.add_parser("plan-writers")
    pw.add_argument("data_dir")
    pw.add_argument("out_jsonl")
    pw.add_argument("--pilot", type=int, default=10)
    pw.add_argument("--main", type=int, default=100)
    pw.add_argument("--stress", type=int, default=20)

    fw = sub.add_parser("fetch-writers")
    fw.add_argument("data_dir")
    fw.add_argument("cases_jsonl")
    fw.add_argument("--split", default="all")

    rw = sub.add_parser("run-writers")
    rw.add_argument("data_dir")
    rw.add_argument("cases_jsonl")
    rw.add_argument("rows_jsonl")
    rw.add_argument("--split", default="pilot")
    rw.add_argument("--timeout-format", type=int, default=DEFAULT_TIMEOUT_FORMAT_S)
    rw.add_argument("--timeout", type=int, default=DEFAULT_TIMEOUT_MODEL_S)
    rw.add_argument("--allow-dirty", action="store_true")

    p3 = sub.add_parser("plan-3mf")
    p3.add_argument("out_jsonl")
    p3.add_argument("--pilot", type=int, default=10)
    p3.add_argument("--main", type=int, default=100)

    f3 = sub.add_parser("fetch-3mf")
    f3.add_argument("data_dir")
    f3.add_argument("cases_jsonl")
    f3.add_argument("--split", default="all")

    r3 = sub.add_parser("run-3mf")
    r3.add_argument("data_dir")
    r3.add_argument("cases_jsonl")
    r3.add_argument("rows_jsonl")
    r3.add_argument("--split", default="pilot")
    r3.add_argument("--timeout", type=int, default=DEFAULT_TIMEOUT_3MF_S)
    r3.add_argument("--allow-dirty", action="store_true")

    sw = sub.add_parser("summary-writers")
    sw.add_argument("rows", nargs="+")
    sw.add_argument("--split", default="main")
    sw.add_argument("--allow-mixed-commits", action="store_true")

    s3 = sub.add_parser("summary-3mf")
    s3.add_argument("rows", nargs="+")
    s3.add_argument("--split", default="main")
    s3.add_argument("--allow-mixed-commits", action="store_true")

    a = p.parse_args()
    if a.cmd == "selfcheck":
        fails = run_selfcheck()
        if fails:
            print("SELFCHECK FAILED:")
            for f in fails:
                print(" -", f)
            sys.exit(1)
        print("SELFCHECK OK: all canaries and 24 planted errors verified")
    elif a.cmd == "plan-writers":
        plan_writers(a.data_dir, a.out_jsonl, a.pilot, a.main, a.stress)
    elif a.cmd == "fetch-writers":
        fetch_writers(a.data_dir, a.cases_jsonl, a.split)
    elif a.cmd == "run-writers":
        run_writers(a.data_dir, a.cases_jsonl, a.rows_jsonl, a.split, a.timeout_format, a.timeout, a.allow_dirty)
    elif a.cmd == "plan-3mf":
        plan_3mf(a.out_jsonl, a.pilot, a.main)
    elif a.cmd == "fetch-3mf":
        fetch_3mf(a.data_dir, a.cases_jsonl, a.split)
    elif a.cmd == "run-3mf":
        run_3mf(a.data_dir, a.cases_jsonl, a.rows_jsonl, a.split, a.timeout, a.allow_dirty)
    elif a.cmd == "summary-writers":
        summarize_writers(a.rows, a.split, a.allow_mixed_commits)
    elif a.cmd == "summary-3mf":
        summarize_3mf(a.rows, a.split, a.allow_mixed_commits)


if __name__ == "__main__":
    main()
