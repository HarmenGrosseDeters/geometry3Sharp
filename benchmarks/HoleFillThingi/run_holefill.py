#!/usr/bin/env python3
"""
HoleFillThingi — Real-data benchmark and independent exact judge for hole filling (#3423, G2).

Measures 6 hole-filling entry points on unseen Thingi10K holes:
  1. minimal      : MinimalHoleFill (CheckFill=true)
  2. liepa        : LiepaHoleFill (CheckFill=true, AvoidMeshIntersections=true, MaxLoopVertices=500)
  3. smoothed     : SmoothedHoleFill (KeepSurroundings=true, TargetEdgeLength=meanLoopEdge)
  4. smoothed_rf  : SmoothedHoleFill (ConstrainToHoleInterior=true, RefineAndFair=true, TargetEdgeLength=meanLoopEdge)
  5. biharmonic   : BiharmonicHoleFill (TargetEdgeLength=0 [meanLoopEdge], CheckFill=true)
  6. auto         : AutoHoleFill (TargetEdgeLength=meanLoopEdge)

The judge shares ZERO code with geometry3Sharp and uses ZERO GPL/LGPL libraries:
  - Hole punching and natural boundary-loop extraction run in pure Python on raw (V, F).
  - Topology, exact multi-precision BigInt orient2d/orient3d triangle-triangle intersections,
    degeneracy, symmetric BVH point-to-triangle Hausdorff distance, volume, and seam dihedral
    checks run in own C++17 (judge_holefill.cpp).
"""

import argparse
import array
import collections
import contextlib
import csv
import hashlib
import json
import math
import os
import re
import signal
import statistics
import struct
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BENCH_DIR = os.path.dirname(os.path.abspath(__file__))
DRIVER_CS = os.path.join(BENCH_DIR, "Program.cs")
JUDGE_CPP = os.path.join(BENCH_DIR, "judge_holefill.cpp")
DRIVER_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "HoleFillThingi.dll")
LIBRARY_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "geometry3Sharp.dll")
JUDGE_BIN = os.path.join(BENCH_DIR, "bin", "Release", "judge_holefill")

SEED_HOLEFILL = 2026122401
FILLERS = ("minimal", "liepa", "smoothed", "smoothed_rf", "biharmonic", "auto")

# Pre-registered eligibility & time limits (#3423)
MIN_TRIS_MAIN = 200
MAX_TRIS_MAIN = 30000
MIN_TRIS_NAT = 50
MAX_TRIS_NAT = 30000
HOLE_SIZE_TARGETS = (20, 100, 350)  # small, medium, large (capped at <= 15% of total faces)
HOLE_SIZE_NAMES = ("small", "medium", "large")
MAX_HOLE_FRACTION = 0.15

FILLER_TIMEOUT_S = 60.0
JUDGE_TIMEOUT_S = 120.0
MODEL_TIMEOUT_S = 300.0

# Shape thresholds (pre-registered on #3423)
MAX_HD_HOLE = 0.50
MIN_AREA_RATIO = 0.10
MAX_AREA_RATIO = 4.0
MAX_UNPROVOKED_SEAM_DEG = 175.0

THINGI_META_URL = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/metadata/geometry_data.csv"
THINGI_TREE_API = "https://huggingface.co/api/datasets/Thingi10K/Thingi10K/tree/main/raw_meshes"
THINGI_RAW_BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/"
EXPECTED_THINGI_RAW_FILES = 10000

# Thingi10K IDs referenced in tests/ or earlier development benchmarks (excluded from unseen splits)
DEV_EXCLUDED_IDS = frozenset({
    "36088", "36371", "38498", "40118", "42322", "42327", "59196", "59375",
    "79241", "84623", "97588", "99911", "100606", "105335", "116068", "119829",
    "119830", "135363", "140511", "196125", "239188", "357788", "472122",
    "814760", "1211691", "1514498",
})

_PROVENANCE_KEYS = (
    "commit",
    "library_commit",
    "harness_sha256",
    "driver_sha256",
    "judge_cpp_sha256",
    "library_dll_sha256",
)


class _CaseTimeout(BaseException):
    """Not an Exception: except Exception blocks must never turn a timeout into a verdict."""


@contextlib.contextmanager
def _time_limit(seconds):
    """Enforce a wall-clock timeout via POSIX SIGALRM (plus post-block deadline check)."""
    if seconds is None:
        yield
        return
    if seconds <= 0:
        raise _CaseTimeout("time budget already exhausted")
    deadline = time.monotonic() + float(seconds)
    has_sigalrm = hasattr(signal, "SIGALRM") and hasattr(signal, "setitimer")
    prev_handler = None
    prev_timer = None
    if has_sigalrm:
        def _handler(_signum, _frame):
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")
        prev_handler = signal.signal(signal.SIGALRM, _handler)
        prev_timer = signal.setitimer(signal.ITIMER_REAL, float(seconds))
    try:
        yield
        if time.monotonic() > deadline:
            raise _CaseTimeout(f"exceeded {seconds:.2f}s limit")
    finally:
        if has_sigalrm:
            signal.setitimer(signal.ITIMER_REAL, 0.0)
            signal.signal(signal.SIGALRM, prev_handler)
            if prev_timer and prev_timer[0] > 0.0:
                rem = max(0.001, prev_timer[0] - (time.monotonic() - (deadline - float(seconds))))
                signal.setitimer(signal.ITIMER_REAL, rem, prev_timer[1])


# =============================================================================
# 1. Deterministic RNG, Hashing, Provenance & Sanitization
# =============================================================================

def _splitmix64(x):
    x = (x + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
    z = x
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
    return x, (z ^ (z >> 31)) & 0xFFFFFFFFFFFFFFFF


def seeded_shuffle(items, seed):
    arr = list(items)
    state = seed & 0xFFFFFFFFFFFFFFFF
    for i in range(len(arr) - 1, 0, -1):
        state, r = _splitmix64(state)
        j = r % (i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


def sha256_file(path):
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


def git_head_commit():
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        return ""


def git_library_commit():
    """Latest commit touching library code (excluding benchmarks/ and docs/)."""
    try:
        out = subprocess.check_output(
            ["git", "log", "-n", "1", "--format=%H", "--", ".", ":!benchmarks", ":!docs"],
            cwd=REPO_ROOT, text=True, stderr=subprocess.DEVNULL,
        ).strip()
        return out or git_head_commit()
    except Exception:
        return ""


def is_git_dirty():
    """Fail closed (True) if git status cannot be checked or tree is dirty."""
    try:
        out = subprocess.check_output(
            ["git", "status", "--porcelain"], cwd=REPO_ROOT, text=True, stderr=subprocess.DEVNULL
        )
        return bool(out.strip())
    except Exception:
        return True


def collect_provenance():
    return {
        "commit": git_head_commit(),
        "library_commit": git_library_commit(),
        "harness_sha256": sha256_file(os.path.abspath(__file__)),
        "driver_sha256": sha256_file(DRIVER_CS),
        "judge_cpp_sha256": sha256_file(JUDGE_CPP),
        "library_dll_sha256": sha256_file(LIBRARY_DLL),
    }


def sanitize_text(s):
    if not s:
        return ""
    t = re.sub(r"[A-Za-z]:\\[^\s'\"]+", "<path>", str(s))
    t = re.sub(r"(/(?:home|tmp|var|usr|opt|etc|Users|mnt|private)[^\s'\"]*)", "<path>", t)
    return t.replace("\r", " ").replace("\n", " ").strip()


def wilson(k, n, z=1.959963984540054):
    if n <= 0:
        return (0.0, 0.0)
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    return (max(0.0, center - half), min(1.0, center + half))


# =============================================================================
# 2. Raw Binary Mesh I/O (G3HF v1)
# =============================================================================

def read_g3hf(path):
    """Read G3HF v1 binary -> (verts: list[(x,y,z)], tris: list[(a,b,c)])."""
    with open(path, "rb") as f:
        hdr = f.read(16)
        if len(hdr) != 16:
            raise ValueError("Truncated G3HF header")
        magic, ver, nv, nt = struct.unpack("<4sIii", hdr)
        if magic != b"G3HF" or ver != 1 or nv < 0 or nt < 0:
            raise ValueError(f"Invalid G3HF header: magic={magic!r} ver={ver} nv={nv} nt={nt}")
        vbytes = f.read(nv * 24)
        tbytes = f.read(nt * 12)
        if len(vbytes) != nv * 24 or len(tbytes) != nt * 12:
            raise ValueError("Truncated G3HF payload")
    vflat = array.array("d")
    vflat.frombytes(vbytes)
    tflat = array.array("i")
    tflat.frombytes(tbytes)
    if sys.byteorder != "little":
        vflat.byteswap()
        tflat.byteswap()
    verts = [(vflat[3 * i], vflat[3 * i + 1], vflat[3 * i + 2]) for i in range(nv)]
    tris = [(tflat[3 * i], tflat[3 * i + 1], tflat[3 * i + 2]) for i in range(nt)]
    return verts, tris


def write_g3hf(path, verts, tris):
    """Write G3HF v1 binary from (verts, tris)."""
    nv = len(verts)
    nt = len(tris)
    vflat = array.array("d")
    for x, y, z in verts:
        vflat.extend((float(x), float(y), float(z)))
    tflat = array.array("i")
    for a, b, c in tris:
        tflat.extend((int(a), int(b), int(c)))
    if sys.byteorder != "little":
        vflat.byteswap()
        tflat.byteswap()
    with open(path, "wb") as f:
        f.write(struct.pack("<4sIii", b"G3HF", 1, nv, nt))
        f.write(vflat.tobytes())
        f.write(tflat.tobytes())


def write_loop_txt(path, loop_verts):
    with open(path, "w", encoding="utf-8") as f:
        f.write(" ".join(str(int(v)) for v in loop_verts) + "\n")


def compact_submesh(verts, tris, keep_tri_indices):
    """Extract a compacted submesh containing only keep_tri_indices -> (sub_verts, sub_tris, old_to_new)."""
    old_to_new = {}
    sub_verts = []
    sub_tris = []
    for tid in keep_tri_indices:
        a, b, c = tris[tid]
        out = []
        for v in (a, b, c):
            nv = old_to_new.get(v)
            if nv is None:
                nv = len(sub_verts)
                old_to_new[v] = nv
                sub_verts.append(verts[v])
            out.append(nv)
        sub_tris.append((out[0], out[1], out[2]))
    return sub_verts, sub_tris, old_to_new


# =============================================================================
# 3. Independent Pure-Python Hole Punching & Boundary Loop Extraction
# =============================================================================

def extract_simple_boundary_loops(tris):
    """
    Extract all simple directed boundary loops from raw triangles.
    Returns (loops, total_boundary_edges, has_bowtie_boundary) where each loop is a list of
    vertex IDs oriented along the mesh boundary (such that every loop edge (u, v) is a directed
    half-edge of the single incident mesh triangle).
    """
    edge_counts = collections.Counter()
    directed_edges = {}
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            key = (u, v) if u < v else (v, u)
            edge_counts[key] += 1
            directed_edges[key] = (u, v)

    out_adj = collections.defaultdict(list)
    in_deg = collections.Counter()
    total_be = 0
    for key, cnt in edge_counts.items():
        if cnt == 1:
            total_be += 1
            u, v = directed_edges[key]
            out_adj[u].append(v)
            in_deg[v] += 1

    has_bowtie = any(len(vs) != 1 or in_deg[u] != 1 for u, vs in out_adj.items())

    visited = set()
    loops = []
    for start in sorted(out_adj.keys()):
        if start in visited:
            continue
        if len(out_adj[start]) != 1 or in_deg[start] != 1:
            continue
        loop = []
        cur = start
        ok = True
        while True:
            if cur in visited:
                ok = (cur == start)
                break
            if len(out_adj[cur]) != 1 or in_deg[cur] != 1:
                ok = False
                break
            visited.add(cur)
            loop.append(cur)
            cur = out_adj[cur][0]
        if ok and len(loop) >= 3:
            loops.append(loop)
    return loops, total_be, has_bowtie


def _is_connected_tris(tris, excluded_set):
    """Verify remaining triangles (indices not in excluded_set) form 1 edge-connected component."""
    edge_to_tris = collections.defaultdict(list)
    rem_count = 0
    first_tid = -1
    for tid, (a, b, c) in enumerate(tris):
        if tid in excluded_set:
            continue
        rem_count += 1
        if first_tid < 0:
            first_tid = tid
        for u, v in ((a, b), (b, c), (c, a)):
            key = (u, v) if u < v else (v, u)
            edge_to_tris[key].append(tid)
    if rem_count == 0:
        return False
    vis = {first_tid}
    q = collections.deque([first_tid])
    while q:
        cur = q.popleft()
        a, b, c = tris[cur]
        for u, v in ((a, b), (b, c), (c, a)):
            key = (u, v) if u < v else (v, u)
            for nb in edge_to_tris[key]:
                if nb not in vis:
                    vis.add(nb)
                    q.append(nb)
    return len(vis) == rem_count


def _tri_area(verts, tri):
    ax, ay, az = verts[tri[0]]
    bx, by, bz = verts[tri[1]]
    cx, cy, cz = verts[tri[2]]
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    return 0.5 * math.sqrt(nx * nx + ny * ny + nz * nz)


def punch_single_loop_hole(verts, tris, target_tris, seed):
    """
    Deterministically punch a single-loop topological disk hole from a closed manifold mesh.
    Maintains the exact topological disk invariant at every step so the boundary is guaranteed
    to be a single simple vertex loop and the remaining mesh stays 1 connected component.
    Returns dict {holed_verts, holed_tris, rem_verts, rem_tris, loop_verts, removed_count} or None.
    """
    nt = len(tris)
    if nt < 20:
        return None
    target = min(int(target_tris), max(4, int(MAX_HOLE_FRACTION * nt)))

    # Build undirected edge -> incident faces adjacency; require clean manifold closed input
    edge_faces = collections.defaultdict(list)
    for tid, (a, b, c) in enumerate(tris):
        if a == b or b == c or c == a:
            return None
        for u, v in ((a, b), (b, c), (c, a)):
            key = (u, v) if u < v else (v, u)
            edge_faces[key].append(tid)
    if any(len(fs) != 2 for fs in edge_faces.values()):
        return None

    face_adj = [[] for _ in range(nt)]
    for fs in edge_faces.values():
        f0, f1 = fs
        face_adj[f0].append(f1)
        face_adj[f1].append(f0)
    for tid in range(nt):
        face_adj[tid].sort()

    # Try up to 16 seeded starting triangles
    state = seed & 0xFFFFFFFFFFFFFFFF
    tried = set()
    for _attempt in range(16):
        state, r = _splitmix64(state)
        start = r % nt
        if start in tried:
            continue
        tried.add(start)
        if _tri_area(verts, tris[start]) <= 0.0:
            continue

        # Maintain removed disk R, its boundary edges set, and its boundary vertex multiset
        removed = {start}
        b_edges = set()
        b_verts = collections.Counter()
        a0, b0, c0 = tris[start]
        for u, v in ((a0, b0), (b0, c0), (c0, a0)):
            key = (u, v) if u < v else (v, u)
            b_edges.add(key)
            b_verts[u] += 1
            b_verts[v] += 1

        frontier = collections.deque(face_adj[start])
        in_frontier = set(face_adj[start])

        while len(removed) < target and frontier:
            cand = frontier.popleft()
            if cand in removed:
                continue
            ca, cb, cc = tris[cand]
            c_edges = [
                (ca, cb) if ca < cb else (cb, ca),
                (cb, cc) if cb < cc else (cc, cb),
                (cc, ca) if cc < ca else (ca, cc),
            ]
            shared = [e for e in c_edges if e in b_edges]
            if len(shared) == 1:
                # Ear addition: opposite vertex must NOT already lie on the boundary (else pinch/2 loops)
                s_u, s_v = shared[0]
                opp = (ca + cb + cc) - s_u - s_v
                if b_verts.get(opp, 0) > 0:
                    continue
            elif len(shared) == 2:
                # Filling a 2-edge corner: the shared vertex between the 2 edges must have boundary degree 2
                e0, e1 = shared
                common = set(e0).intersection(e1)
                if len(common) != 1:
                    continue
                mid_v = next(iter(common))
                if b_verts.get(mid_v, 0) != 2:
                    continue
            else:
                # 0 shared edges (not adjacent) or 3 shared edges (would close/disconnect!)
                continue

            # Accept cand into disk R
            removed.add(cand)
            for e in c_edges:
                u, v = e
                if e in b_edges:
                    b_edges.remove(e)
                    b_verts[u] -= 1
                    b_verts[v] -= 1
                    if b_verts[u] == 0:
                        del b_verts[u]
                    if b_verts[v] == 0:
                        del b_verts[v]
                else:
                    b_edges.add(e)
                    b_verts[u] += 1
                    b_verts[v] += 1
            for nb in face_adj[cand]:
                if nb not in removed and nb not in in_frontier:
                    in_frontier.add(nb)
                    frontier.append(nb)

        if len(removed) < 4:
            continue
        if not _is_connected_tris(tris, removed):
            continue

        keep_ids = [i for i in range(nt) if i not in removed]
        rem_ids = sorted(removed)
        h_verts, h_tris, old_to_new = compact_submesh(verts, tris, keep_ids)
        r_verts, r_tris, _ = compact_submesh(verts, tris, rem_ids)
        loops, total_be, has_bowtie = extract_simple_boundary_loops(h_tris)
        if len(loops) != 1 or has_bowtie or total_be != len(loops[0]):
            continue
        loop = loops[0]
        # Verify loop diagonal > 0 and removed area > 0
        xs = [h_verts[v][0] for v in loop]
        ys = [h_verts[v][1] for v in loop]
        zs = [h_verts[v][2] for v in loop]
        d_hole = math.sqrt((max(xs) - min(xs)) ** 2 + (max(ys) - min(ys)) ** 2 + (max(zs) - min(zs)) ** 2)
        if d_hole <= 0.0:
            continue
        rem_area = sum(_tri_area(r_verts, t) for t in r_tris)
        if rem_area <= 0.0:
            continue
        return {
            "holed_verts": h_verts,
            "holed_tris": h_tris,
            "rem_verts": r_verts,
            "rem_tris": r_tris,
            "loop_verts": loop,
            "removed_count": len(rem_ids),
            "d_hole": d_hole,
        }
    return None


def select_natural_target_loop(verts, tris):
    """Select the largest simple boundary loop in [3..500] vertices (else largest simple loop overall)."""
    loops, total_be, _ = extract_simple_boundary_loops(tris)
    if not loops:
        return None, 0, total_be
    # Filter loops with positive bounding-box diagonal
    valid = []
    for lp in loops:
        xs = [verts[v][0] for v in lp]
        ys = [verts[v][1] for v in lp]
        zs = [verts[v][2] for v in lp]
        d = math.sqrt((max(xs) - min(xs)) ** 2 + (max(ys) - min(ys)) ** 2 + (max(zs) - min(zs)) ** 2)
        if d > 0.0:
            valid.append(lp)
    if not valid:
        return None, len(loops), total_be
    in_cap = [lp for lp in valid if len(lp) <= 500]
    chosen = max(in_cap, key=lambda l: (len(l), l[0])) if in_cap else max(valid, key=lambda l: (len(l), l[0]))
    return chosen, len(loops), total_be


# =============================================================================
# 4. Independent Verdict Classifier
# =============================================================================

def classify_holefill_verdict(filler, driver_res, judge_res, expect_closed=True, has_removed_patch=True):
    """
    Classify one hole-fill run strictly against the filler's documented contract and
    pre-registered shape criteria (#3423).
    Returns (verdict, detail).
    """
    if filler not in FILLERS:
        return ("not_judged", f"unknown filler {filler!r}")
    if not isinstance(driver_res, dict) or not isinstance(judge_res, dict):
        return ("not_judged", "missing driver or judge payload")

    if driver_res.get("loop_found") is not True:
        return ("not_judged", "MeshBoundaryLoops did not match target loop")

    ok = driver_res.get("ok")
    if ok is not True and ok is not False:
        return ("not_judged", f"invalid ok flag: {ok!r}")

    def _req_bool(key):
        val = judge_res.get(key)
        return val if isinstance(val, bool) else None

    def _req_int(key):
        val = judge_res.get(key)
        return val if (isinstance(val, int) and not isinstance(val, bool)) else None

    all_finite = _req_bool("all_finite")
    valid_indices = _req_bool("valid_indices")
    if all_finite is None or valid_indices is None:
        return ("not_judged", "missing required judge finiteness/index keys")

    # Failed Apply(): must roll back cleanly to exact input mesh M_holed!
    if ok is False:
        rollback_ok = _req_bool("rollback_exact_match")
        if rollback_ok is None:
            return ("not_judged", "missing required judge rollback_exact_match key")
        if not all_finite or not valid_indices:
            return ("wrong_topology", "Apply() returned false and left non-finite/invalid mesh")
        if not rollback_ok:
            return (
                "wrong_topology",
                f"Apply() returned false but failed clean rollback "
                f"(missing_holed={judge_res.get('missing_holed_tris')}, new_tris={judge_res.get('new_tris')})",
            )
        reason = driver_res.get("failure_reason") or "declined"
        return ("refused", reason)

    # Apply() returned True: verify all required judge keys are present before judging.
    req_int_keys = (
        "out_duplicate_vertex_tris", "new_tris", "out_boundary_edges", "holed_boundary_edges",
        "target_loop_edges", "out_non_manifold_edges", "holed_non_manifold_edges",
        "out_orientation_mismatches", "holed_orientation_mismatches",
        "out_bowtie_vertices", "holed_bowtie_vertices", "missing_holed_tris",
        "si_pairs", "degen_zero_area",
    )
    vals = {}
    for k in req_int_keys:
        v = _req_int(k)
        if v is None:
            return ("not_judged", f"missing or invalid judge key: {k}")
        vals[k] = v
    target_loop_closed = _req_bool("target_loop_closed")
    if target_loop_closed is None:
        return ("not_judged", "missing or invalid judge key: target_loop_closed")

    # Verify finiteness, topology, contract, exact SI, degeneracy, shape.
    if not all_finite:
        return ("wrong_topology", "non-finite vertex coordinates in output")
    if not valid_indices:
        return ("wrong_topology", "out-of-range triangle vertex indices in output")
    if vals["out_duplicate_vertex_tris"] > 0:
        return ("wrong_topology", f"duplicate-vertex triangles ({vals['out_duplicate_vertex_tris']})")
    if vals["new_tris"] <= 0:
        return ("wrong_topology", "Apply() returned true but added 0 triangles")

    surroundings_remeshed = bool(driver_res.get("surroundings_remeshed", False))
    used_fill = driver_res.get("used_fill") or ""

    if expect_closed:
        if vals["out_boundary_edges"] != 0:
            return ("wrong_topology", f"output still open ({vals['out_boundary_edges']} boundary edges)")
    else:
        holed_be = vals["holed_boundary_edges"]
        out_be = vals["out_boundary_edges"]
        loop_edges = vals["target_loop_edges"]
        if surroundings_remeshed:
            if out_be > holed_be - loop_edges:
                return ("wrong_topology", f"target loop not closed after remesh (out_be={out_be} > {holed_be - loop_edges})")
        else:
            if not target_loop_closed or out_be != holed_be - loop_edges:
                return (
                    "wrong_topology",
                    f"target loop not cleanly closed (closed={target_loop_closed}, "
                    f"out_be={out_be}, expected={holed_be - loop_edges})",
                )

    if vals["out_non_manifold_edges"] > vals["holed_non_manifold_edges"]:
        return ("wrong_topology", f"introduced non-manifold edges ({vals['out_non_manifold_edges']})")
    if vals["out_orientation_mismatches"] > vals["holed_orientation_mismatches"]:
        return ("wrong_topology", f"introduced inverted/mismatched edge orientation ({vals['out_orientation_mismatches']})")
    if vals["out_bowtie_vertices"] > vals["holed_bowtie_vertices"]:
        return ("wrong_topology", f"introduced bowtie vertices ({vals['out_bowtie_vertices']})")

    # Surroundings-unchanged contract check (all fillers keep non-hole triangles unaltered unless SurroundingsRemeshed == true)
    missing_holed = vals["missing_holed_tris"]
    must_keep_surroundings = (
        filler in ("minimal", "liepa", "smoothed_rf", "biharmonic")
        or (filler in ("smoothed", "auto") and not surroundings_remeshed)
    )
    if must_keep_surroundings and missing_holed > 0:
        return ("wrong_topology", f"modified {missing_holed} non-hole triangles outside contract")

    # Exact self-intersection check (all 6 fillers promise CheckFill / no fill-mesh intersections!)
    si_pairs = vals["si_pairs"]
    if si_pairs > 0:
        return ("wrong_self_intersection", f"exact fill self-intersections: {si_pairs} pair(s)")

    # Degenerate zero-area fill triangle check
    degen = vals["degen_zero_area"]
    if degen > 0:
        return ("wrong_degenerate", f"zero-area/degenerate fill triangles: {degen}")

    # Shape checks (pre-registered)
    fill_area = judge_res.get("fill_area")
    if fill_area is None or isinstance(fill_area, bool) or not isinstance(fill_area, (int, float)):
        return ("not_judged", "missing or invalid judge key: fill_area")
    if not math.isfinite(fill_area) or fill_area <= 0.0:
        return ("wrong_shape", f"non-positive or non-finite fill area: {fill_area}")

    if has_removed_patch:
        hd_hole = judge_res.get("hd_hole")
        area_ratio = judge_res.get("area_ratio")
        vol_orig = judge_res.get("vol_orig")
        vol_out = judge_res.get("vol_out")
        if hd_hole is None or isinstance(hd_hole, bool) or not isinstance(hd_hole, (int, float)) or not math.isfinite(hd_hole):
            return ("not_judged", "non-finite or missing Hausdorff distance")
        if area_ratio is None or isinstance(area_ratio, bool) or not isinstance(area_ratio, (int, float)) or not math.isfinite(area_ratio):
            return ("not_judged", "non-finite or missing area ratio")
        if expect_closed and vol_orig is not None and vol_orig > 0.0:
            if vol_out is None or not math.isfinite(vol_out) or vol_out <= 0.0:
                return ("wrong_shape", f"inverted/non-positive signed volume (orig={vol_orig:.4g}, out={vol_out})")
        if hd_hole > MAX_HD_HOLE:
            return ("wrong_shape", f"surface deviation hd_hole={hd_hole:.4f} > {MAX_HD_HOLE}")
        if area_ratio > MAX_AREA_RATIO or area_ratio < MIN_AREA_RATIO:
            return ("wrong_shape", f"fill area ratio={area_ratio:.4f} outside [{MIN_AREA_RATIO}, {MAX_AREA_RATIO}]")

    if not surroundings_remeshed:
        if "max_unprovoked_seam_dihedral_deg" not in judge_res:
            return ("not_judged", "missing judge key: max_unprovoked_seam_dihedral_deg")
        unprov_seam = judge_res["max_unprovoked_seam_dihedral_deg"]
        if unprov_seam is None or isinstance(unprov_seam, bool) or not isinstance(unprov_seam, (int, float)) or not math.isfinite(unprov_seam):
            return ("not_judged", "non-finite or missing max_unprovoked_seam_dihedral_deg")
        if unprov_seam > MAX_UNPROVOKED_SEAM_DEG:
            return ("wrong_shape", f"unprovoked seam fold {unprov_seam:.2f} deg > {MAX_UNPROVOKED_SEAM_DEG} deg")

    return ("right", "ok")


# =============================================================================
# 5. Subprocess Wrappers (C# Driver + C++17 Independent Judge)
# =============================================================================

def run_driver_load(mesh_path, out_g3hf, timeout_s=FILLER_TIMEOUT_S):
    cmd = ["dotnet", DRIVER_DLL, "load", mesh_path, out_g3hf]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
    if p.returncode != 0:
        raise RuntimeError(f"driver load rc={p.returncode}: {sanitize_text(p.stderr or p.stdout)}")
    return json.loads(p.stdout.strip().splitlines()[-1])


def run_driver_fill(holed_g3hf, loop_txt, filler, out_g3hf, timeout_s=FILLER_TIMEOUT_S):
    cmd = ["dotnet", DRIVER_DLL, "fill", holed_g3hf, loop_txt, filler, out_g3hf]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
    if p.returncode != 0:
        raise RuntimeError(f"driver fill rc={p.returncode}: {sanitize_text(p.stderr or p.stdout)}")
    return json.loads(p.stdout.strip().splitlines()[-1])


def run_judge_cpp(holed_g3hf, out_g3hf, loop_txt, orig_g3hf=None, rem_g3hf=None, expect_closed=True, timeout_s=JUDGE_TIMEOUT_S):
    cmd = [
        JUDGE_BIN, "judge",
        "--holed", holed_g3hf,
        "--out", out_g3hf,
        "--loop", loop_txt,
        "--expect-closed", "1" if expect_closed else "0",
    ]
    if orig_g3hf:
        cmd.extend(["--orig", orig_g3hf])
    if rem_g3hf:
        cmd.extend(["--removed", rem_g3hf])
    with _time_limit(timeout_s):
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
    if p.returncode != 0:
        raise RuntimeError(f"judge_holefill rc={p.returncode}: {sanitize_text(p.stderr or p.stdout)}")
    return json.loads(p.stdout.strip().splitlines()[-1])


# =============================================================================
# 6. Canary & 13 Planted Wrong Results (Self-Check)
# =============================================================================

def make_unit_icosphere(subdiv=3):
    """Build a procedural closed, oriented, manifold unit icosphere in pure Python."""
    phi = (1.0 + math.sqrt(5.0)) / 2.0
    raw_v = [
        (-1, phi, 0), (1, phi, 0), (-1, -phi, 0), (1, -phi, 0),
        (0, -1, phi), (0, 1, phi), (0, -1, -phi), (0, 1, -phi),
        (phi, 0, -1), (phi, 0, 1), (-phi, 0, -1), (-phi, 0, 1),
    ]
    def norm3(p):
        l = math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2])
        return (p[0] / l, p[1] / l, p[2] / l)
    verts = [norm3(p) for p in raw_v]
    tris = [
        (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
        (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
        (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
        (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
    ]
    for _ in range(subdiv):
        mid_cache = {}
        new_tris = []
        def midpoint(i, j):
            key = (i, j) if i < j else (j, i)
            m = mid_cache.get(key)
            if m is None:
                p, q = verts[i], verts[j]
                m = len(verts)
                verts.append(norm3(((p[0] + q[0]) * 0.5, (p[1] + q[1]) * 0.5, (p[2] + q[2]) * 0.5)))
                mid_cache[key] = m
            return m
        for a, b, c in tris:
            ab = midpoint(a, b)
            bc = midpoint(b, c)
            ca = midpoint(c, a)
            new_tris.extend([(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)])
        tris = new_tris
    return verts, tris


def make_open_box_mesh():
    """Unit cube [0,1]^3 minus the top (+z) face -> 4-vertex hole loop (4,5,6,7)."""
    verts = [
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0), (1.0, 0.0, 1.0), (1.0, 1.0, 1.0), (0.0, 1.0, 1.0),
    ]
    holed_tris = [
        (0, 2, 1), (0, 3, 2),  # bottom (-z)
        (0, 1, 5), (0, 5, 4),  # -y
        (1, 2, 6), (1, 6, 5),  # +x
        (2, 3, 7), (2, 7, 6),  # +y
        (3, 0, 4), (3, 4, 7),  # -x
    ]
    rem_tris = [(4, 5, 6), (4, 6, 7)]
    orig_tris = holed_tris + rem_tris
    # Directed boundary edges of holed_tris around top: (5,4), (4,7), (7,6), (6,5)
    loops, _, _ = extract_simple_boundary_loops(holed_tris)
    assert len(loops) == 1
    return verts, orig_tris, holed_tris, rem_tris, loops[0]


def run_selfcheck(verbose=True):
    """
    Run mandatory self-check:
      - C++ predicate selftest
      - 1 procedural canary (unit icosphere with 24-tri cap removed) across all 6 fillers
      - 13 planted wrong results tested end-to-end through judge_holefill + classify_holefill_verdict
    Returns list of error strings (empty == all passed).
    """
    errors = []
    if not os.path.exists(JUDGE_BIN):
        return [f"judge binary missing: {JUDGE_BIN}"]
    if not os.path.exists(DRIVER_DLL):
        return [f"C# driver missing: {DRIVER_DLL}"]

    # 0. C++ exact predicate selftest
    p_sel = subprocess.run([JUDGE_BIN, "selftest_predicates"], capture_output=True, text=True, timeout=10)
    if p_sel.returncode != 0:
        errors.append(f"C++ selftest_predicates failed: {sanitize_text(p_sel.stderr)}")
        return errors

    with tempfile.TemporaryDirectory() as tmp:
        # 1. Canary: unit icosphere (subdiv=3 -> 1,280 tris) with a 24-tri cap hole
        ico_v, ico_f = make_unit_icosphere(subdiv=3)
        punched = punch_single_loop_hole(ico_v, ico_f, target_tris=24, seed=42)
        if punched is None:
            errors.append("canary: failed to punch unit icosphere")
            return errors
        orig_p = os.path.join(tmp, "ico_orig.g3hf")
        holed_p = os.path.join(tmp, "ico_holed.g3hf")
        rem_p = os.path.join(tmp, "ico_rem.g3hf")
        loop_p = os.path.join(tmp, "ico_loop.txt")
        write_g3hf(orig_p, ico_v, ico_f)
        write_g3hf(holed_p, punched["holed_verts"], punched["holed_tris"])
        write_g3hf(rem_p, punched["rem_verts"], punched["rem_tris"])
        write_loop_txt(loop_p, punched["loop_verts"])

        for fl in FILLERS:
            out_p = os.path.join(tmp, f"ico_{fl}.g3hf")
            dres = run_driver_fill(holed_p, loop_p, fl, out_p, timeout_s=30.0)
            jres = run_judge_cpp(holed_p, out_p, loop_p, orig_p, rem_p, expect_closed=True, timeout_s=30.0)
            verdict, detail = classify_holefill_verdict(fl, dres, jres, expect_closed=True, has_removed_patch=True)
            if verdict != "right":
                errors.append(f"canary ({fl}): expected right, got {verdict} ({detail})")
            elif jres.get("hd_hole", 1.0) > 0.15:
                errors.append(f"canary ({fl}): unexpected hd_hole={jres.get('hd_hole')} > 0.15")
            elif verbose:
                print(
                    f"  [PASS] canary/{fl}: right (hd_hole={jres['hd_hole']:.4f}, "
                    f"area_ratio={jres['area_ratio']:.3f}, {dres['elapsed_ms']:.1f} ms)"
                )

        # 2. 13 Planted Wrong Results (all judged through real judge_holefill + classify_holefill_verdict)
        bv, b_orig, b_holed, b_rem, b_loop = make_open_box_mesh()
        b_orig_p = os.path.join(tmp, "box_orig.g3hf")
        b_holed_p = os.path.join(tmp, "box_holed.g3hf")
        b_rem_p = os.path.join(tmp, "box_rem.g3hf")
        b_loop_p = os.path.join(tmp, "box_loop.txt")
        write_g3hf(b_orig_p, bv, b_orig)
        write_g3hf(b_holed_p, bv, b_holed)
        r_v, r_f, _ = compact_submesh(bv, b_rem, [0, 1])
        write_g3hf(b_rem_p, r_v, r_f)
        write_loop_txt(b_loop_p, b_loop)

        ok_drv = {"loop_found": True, "ok": True, "surroundings_remeshed": False, "used_fill": "liepa"}
        fail_drv = {"loop_found": True, "ok": False, "failure_reason": "test refusal"}

        def check_plant(name, out_v, out_f, drv, expected_verdict, filler="liepa"):
            op = os.path.join(tmp, f"plant_{name}.g3hf")
            write_g3hf(op, out_v, out_f)
            jr = run_judge_cpp(b_holed_p, op, b_loop_p, b_orig_p, b_rem_p, expect_closed=True, timeout_s=20.0)
            v, det = classify_holefill_verdict(filler, drv, jr, expect_closed=True, has_removed_patch=True)
            if v != expected_verdict:
                errors.append(f"plant {name}: expected {expected_verdict}, got {v} ({det})")
            elif verbose:
                print(f"  [PASS] plant/{name}: caught as {v} ({det})")

        # P01: Open hole (only 1 of 2 cap tris added)
        check_plant("P01_open_hole", bv, b_holed + [(4, 5, 6)], ok_drv, "wrong_topology")
        # P02: Non-manifold duplicate fill triangle
        check_plant("P02_nonmanifold_dup", bv, b_holed + [(4, 5, 6), (4, 6, 7), (4, 5, 6)], ok_drv, "wrong_topology")
        # P03: Flipped fill triangle orientation
        check_plant("P03_flipped_tri", bv, b_holed + [(4, 6, 5), (4, 6, 7)], ok_drv, "wrong_topology")
        # P04: Bowtie vertex (attach a dangling tetrahedron sharing only vertex 4)
        bv4 = bv + [(-0.5, -0.5, 1.5), (-0.5, 0.0, 1.5), (0.0, -0.5, 1.5)]
        bf4 = b_orig + [(4, 8, 9), (4, 9, 10), (4, 10, 8), (8, 10, 9)]
        check_plant("P04_bowtie_vertex", bv4, bf4, ok_drv, "wrong_topology")
        # P05: Failed rollback on Apply() == False (vertex 0 shifted)
        bv5 = list(bv)
        bv5[0] = (0.0, 0.0, -0.1)
        check_plant("P05_failed_rollback", bv5, b_holed, fail_drv, "wrong_topology")
        # P06: Exact disjoint self-intersection (fill cone pokes through bottom z=0 face to z=-0.5)
        bv6 = bv + [(0.5, 0.5, -0.5)]
        bf6 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P06_piercing_si", bv6, bf6, ok_drv, "wrong_self_intersection")
        # P07: Exact edge-sharing coplanar fold (fill vertex folds onto +x wall x=1, z=0.5)
        bv7 = bv + [(1.0, 0.5, 0.5)]
        bf7 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P07_coplanar_fold_si", bv7, bf7, ok_drv, "wrong_self_intersection")
        # P08: Exact vertex-sharing intersection (vertex 8 outside box so (4,8) crosses opposite wall (1,2,6)!)
        # Place v8 at (1.5, 0.5, 0.5): triangle (5,6,8) shares edge (5,6), while (4,5,8) shares vertex 5 with (1,2,6)
        # and edge (4,8) from (0,0,1) to (1.5,0.5,0.5) pierces x=1 wall at (1, 1/3, 2/3) inside (1,2,6)/(1,6,5)!
        bv8 = bv + [(1.5, 0.5, 0.5)]
        bf8 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P08_vertex_sharing_si", bv8, bf8, ok_drv, "wrong_self_intersection")
        # P09: Zero-area/degenerate fill triangle with 0 SI (vertex 8 at y=1e-13 -> area=5e-14 <= 1e-12*D^2)
        bv9 = bv + [(0.5, 1e-13, 1.0)]
        bf9 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P09_zero_area_degen", bv9, bf9, ok_drv, "wrong_degenerate")
        # P10: Shape deviation blow-up (closed, manifold, 0 SI, 0 degen, spike pulled to z=2.5 -> hd_hole > 1.0)
        bv10 = bv + [(0.5, 0.5, 2.5)]
        bf10 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P10_shape_spike_hd", bv10, bf10, ok_drv, "wrong_shape")
        # P11: Shape area blow-up (closed, manifold, 0 SI, 0 degen, tall accordion keeping hd_hole <= 0.5?
        # Build a 4x4 grid on z=1 with sawtooth ridges of height 0.45 (< 0.5 * sqrt(2) = 0.707) -> area_ratio > 4.0!)
        bv11 = list(bv)
        nx, ny = 12, 2
        grid = {}
        # Map boundary vertices to exact existing box vertices on edges (4,5), (5,6), (6,7), (7,4)
        # Simpler: build closed cap using a 1-ring subdivision around interior sawtooth vertices!
        # Wait: even cleaner: 4 triangles around a recessed inner square [0.05, 0.95]^2 subdivided into 20 sawtooth zigzags of height 0.40!
        # Let's construct a watertight triangulation of the top face [0,1]^2 with 24 interior vertices forming tall thin ridges (z=1.0 and z=1.40) -> hd_hole = 0.40/sqrt(2) = 0.283 <= 0.50, area_ratio > 5.0!
        # Build a regular grid (nx+1) x (ny+1) on [0,1]^2 where boundary connects to corners 4,5,6,7?
        # Wait: boundary of holed_tris only has edges (4,5),(5,6),(6,7),(7,4) (no mid-edge vertices)!
        # So connect corner 4=(0,0,1), 5=(1,0,1), 6=(1,1,1), 7=(0,1,1) to an inner 12x2 zigzag strip at x in [0.05..0.95], y in {0.1, 0.9}!
        strip_bot = []
        strip_top = []
        for k in range(25):
            x = 0.05 + 0.90 * (k / 24.0)
            z = 1.45 if (k % 2 == 1) else 1.02
            strip_bot.append(len(bv11))
            bv11.append((x, 0.1, z))
            strip_top.append(len(bv11))
            bv11.append((x, 0.9, z))
        bf11 = list(b_holed)
        # Inner strip quads
        for k in range(24):
            b0, b1 = strip_bot[k], strip_bot[k + 1]
            t0, t1 = strip_top[k], strip_top[k + 1]
            bf11.append((b0, b1, t1))
            bf11.append((b0, t1, t0))
        # Connect outer boundary (4,5,6,7) cleanly to strip perimeter
        # Bottom edge (4->5) connects to strip_bot[0..24]
        bf11.append((4, 5, strip_bot[0]))
        for k in range(24):
            bf11.append((5, strip_bot[k + 1], strip_bot[k]))
        # Right edge (5->6) connects to strip_bot[-1] -> strip_top[-1]
        bf11.append((5, 6, strip_top[-1]))
        bf11.append((5, strip_top[-1], strip_bot[-1]))
        # Top edge (6->7) connects to strip_top[24..0]
        bf11.append((6, 7, strip_top[-1]))
        for k in range(24, 0, -1):
            bf11.append((7, strip_top[k - 1], strip_top[k]))
        # Left edge (7->4) connects to strip_top[0] -> strip_bot[0]
        bf11.append((7, 4, strip_bot[0]))
        bf11.append((7, strip_bot[0], strip_top[0]))
        check_plant("P11_shape_area_blowup", bv11, bf11, ok_drv, "wrong_shape")

        # P12: Unprovoked >175 deg seam fold (without self-intersection: slight 1 deg tilt inward of +x wall)
        # Place interior vertex at (0.99, 0.5, 0.05) -> inside the box (no SI!), triangle (5,6,8) makes dihedral ~178.9 deg with +x wall (1,2,6)/(1,6,5)!
        bv12 = bv + [(0.99, 0.5, 0.05)]
        bf12 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        # Verify note: hd_hole is ~0.95/sqrt(2) = 0.67 > 0.50; to isolate seam fold specifically (hd_hole < 0.50, area_ratio < 4),
        # put v8 at (0.995, 0.5, 0.60): depth=0.40 -> hd_hole = 0.40/1.414 = 0.283 <= 0.50, angle with +x wall = 180 - atan(0.005/0.40) = 179.28 deg!
        bv12 = bv + [(0.995, 0.5, 0.60)]
        bf12 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P12_unprovoked_seam_fold", bv12, bf12, ok_drv, "wrong_shape")

        # P13: Non-finite NaN vertex coordinate
        bv13 = bv + [(float("nan"), 0.5, 1.0)]
        bf13 = b_holed + [(4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)]
        check_plant("P13_nan_vertex", bv13, bf13, ok_drv, "wrong_topology")

    return errors


# =============================================================================
# 7. Planning & Fetching Thingi10K Splits
# =============================================================================

def _download_file(url, dst_path):
    os.makedirs(os.path.dirname(dst_path), exist_ok=True)
    tmp_path = dst_path + ".tmp"
    req = urllib.request.Request(url, headers={"User-Agent": "geometry3Sharp-bench/1.0"})
    with urllib.request.urlopen(req, timeout=60) as resp, open(tmp_path, "wb") as out:
        while True:
            chunk = resp.read(65536)
            if not chunk:
                break
            out.write(chunk)
    os.replace(tmp_path, dst_path)


def _parse_next_link(link_header):
    """Extract the URL for rel="next" from an HTTP Link header, or return None."""
    if not link_header:
        return None
    for part in str(link_header).split(","):
        m_url = re.search(r"<([^>]+)>", part)
        m_rel = re.search(r';\s*rel=(?:"([^"]+)"|([^;\s,]+))', part, flags=re.IGNORECASE)
        if m_url and m_rel:
            rel = (m_rel.group(1) or m_rel.group(2) or "").strip().lower()
            if rel == "next":
                return m_url.group(1).strip()
    return None


def _fetch_thingi_raw_files(start_url=THINGI_TREE_API, expected_count=EXPECTED_THINGI_RAW_FILES, max_pages=50):
    """Fetch the complete paginated Thingi10K raw_meshes listing, failing if count != expected_count."""
    url = start_url
    seen_urls = set()
    fmap = {}
    pages = 0
    while url:
        if url in seen_urls:
            raise RuntimeError(f"Pagination cycle detected while fetching Thingi10K tree API: {url}")
        if pages >= max_pages:
            raise RuntimeError(f"Exceeded max_pages={max_pages} while fetching Thingi10K tree API")
        seen_urls.add(url)
        pages += 1
        req = urllib.request.Request(url, headers={"User-Agent": "geometry3Sharp-bench/1.0"})
        with urllib.request.urlopen(req, timeout=60) as resp:
            link_hdr = resp.headers.get("Link")
            entries = json.loads(resp.read().decode("utf-8"))
        if not isinstance(entries, list):
            raise RuntimeError(f"Unexpected Thingi10K tree API payload type on page {pages}: {type(entries).__name__}")
        for e in entries:
            p = e.get("path", "") if isinstance(e, dict) else ""
            base = os.path.basename(p)
            fid = os.path.splitext(base)[0]
            if fid.isdigit():
                fmap[fid] = p
        next_rel = _parse_next_link(link_hdr)
        url = urllib.parse.urljoin(url, next_rel) if next_rel else None
    if len(fmap) != expected_count:
        raise RuntimeError(
            f"Expected {expected_count} Thingi10K raw_meshes entries across {pages} page(s), got {len(fmap)}"
        )
    return fmap


def _ensure_metadata(data_dir, cache_dir=None):
    os.makedirs(data_dir, exist_ok=True)
    meta_csv = os.path.join(data_dir, "geometry_data.csv")
    raw_tsv = os.path.join(data_dir, "raw_files.tsv")
    if not os.path.exists(meta_csv):
        if cache_dir and os.path.exists(os.path.join(cache_dir, "geometry_data.csv")):
            os.symlink(os.path.abspath(os.path.join(cache_dir, "geometry_data.csv")), meta_csv)
        else:
            print("Downloading Thingi10K geometry_data.csv ...")
            _download_file(THINGI_META_URL, meta_csv)
    if not os.path.exists(raw_tsv):
        if cache_dir and os.path.exists(os.path.join(cache_dir, "raw_files.tsv")):
            os.symlink(os.path.abspath(os.path.join(cache_dir, "raw_files.tsv")), raw_tsv)
        else:
            print("Fetching paginated Thingi10K raw_meshes file listing ...")
            fmap = _fetch_thingi_raw_files(THINGI_TREE_API, expected_count=EXPECTED_THINGI_RAW_FILES)
            tmp_tsv = raw_tsv + ".tmp"
            with open(tmp_tsv, "w", encoding="utf-8") as f:
                for fid in sorted(fmap.keys(), key=int):
                    f.write(f"{fid}\t{fmap[fid]}\n")
            os.replace(tmp_tsv, raw_tsv)
    return meta_csv, raw_tsv


def _load_raw_file_map(raw_tsv):
    fmap = {}
    with open(raw_tsv, "r", encoding="utf-8") as f:
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            parts = ln.split("\t")
            if len(parts) == 2:
                fmap[parts[0]] = parts[1]
            elif len(parts) == 1:
                base = os.path.basename(parts[0])
                fid = os.path.splitext(base)[0]
                if fid.isdigit():
                    fmap[fid] = parts[0]
    return fmap


def _safe_int(val, default=-1):
    try:
        return int(float(val))
    except Exception:
        return default


def cmd_plan(args):
    meta_csv, raw_tsv = _ensure_metadata(args.data_dir, cache_dir=args.cache_dir)
    fmap = _load_raw_file_map(raw_tsv)
    if len(fmap) != EXPECTED_THINGI_RAW_FILES:
        raise RuntimeError(
            f"Incomplete raw_files.tsv: expected {EXPECTED_THINGI_RAW_FILES} entries, got {len(fmap)}. "
            "Remove raw_files.tsv and re-run plan."
        )

    elig_main = []
    elig_nat = []
    with open(meta_csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            fid = str(row.get("file_id", "")).strip()
            if fid in DEV_EXCLUDED_IDS or fid not in fmap:
                continue
            nf = _safe_int(row.get("num_faces"))
            nc = _safe_int(row.get("num_connected_components"))
            vm = _safe_int(row.get("vertex_manifold"))
            em = _safe_int(row.get("edge_manifold"))
            ori = _safe_int(row.get("oriented"))
            sol = _safe_int(row.get("solid"))
            be = _safe_int(row.get("num_boundary_edges"))
            si = _safe_int(row.get("num_self_intersections"))
            deg = _safe_int(row.get("num_geometrical_degenerated_faces"))

            if (MIN_TRIS_MAIN <= nf <= MAX_TRIS_MAIN and nc == 1 and vm == 1 and em == 1
                    and ori == 1 and sol == 1 and be == 0 and si == 0 and deg == 0):
                elig_main.append((int(fid), fid, nf))
            elif (MIN_TRIS_NAT <= nf <= MAX_TRIS_NAT and vm == 1 and em == 1
                  and ori == 1 and si == 0 and be >= 3):
                elig_nat.append((int(fid), fid, nf, be))

    elig_main.sort(key=lambda x: x[0])
    elig_nat.sort(key=lambda x: x[0])

    main_order = seeded_shuffle(elig_main, SEED_HOLEFILL)
    nat_order = seeded_shuffle(elig_nat, SEED_HOLEFILL ^ 0xA5A5A5A5A5A5A5A5)

    n_pilot, n_main, n_nat = 10, 100, 20
    if len(main_order) < n_pilot + n_main:
        sys.exit(f"Not enough eligible main models: {len(main_order)} < {n_pilot + n_main}")
    if len(nat_order) < n_nat:
        sys.exit(f"Not enough eligible natural-hole models: {len(nat_order)} < {n_nat}")

    plan_path = os.path.join(args.data_dir, "models_plan.csv")
    used_ids = set()
    rows = []
    for idx in range(n_pilot + n_main):
        _, fid, nf = main_order[idx]
        used_ids.add(fid)
        split = "pilot" if idx < n_pilot else "main"
        stratum_i = idx % 3
        rows.append({
            "idx": idx,
            "split": split,
            "id": fid,
            "file": fmap[fid],
            "meta_faces": nf,
            "meta_boundary_edges": 0,
            "hole_stratum": HOLE_SIZE_NAMES[stratum_i],
            "target_hole_tris": HOLE_SIZE_TARGETS[stratum_i],
        })
    nat_added = 0
    for _, fid, nf, be in nat_order:
        if fid in used_ids:
            continue
        rows.append({
            "idx": n_pilot + n_main + nat_added,
            "split": "natural_stress",
            "id": fid,
            "file": fmap[fid],
            "meta_faces": nf,
            "meta_boundary_edges": be,
            "hole_stratum": "natural",
            "target_hole_tris": 0,
        })
        nat_added += 1
        if nat_added == n_nat:
            break

    with open(plan_path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=[
            "idx", "split", "id", "file", "meta_faces", "meta_boundary_edges", "hole_stratum", "target_hole_tris"
        ])
        w.writeheader()
        w.writerows(rows)
    print(
        f"Planned {len(rows)} disjoint models (10 pilot, 100 main from {len(elig_main)} eligible, "
        f"20 natural_stress from {len(elig_nat)} eligible, seed={SEED_HOLEFILL})."
    )


def _load_plan(data_dir, split=None):
    plan_path = os.path.join(data_dir, "models_plan.csv")
    with open(plan_path, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["idx"] = int(r["idx"])
        r["meta_faces"] = int(r["meta_faces"])
        r["meta_boundary_edges"] = int(r["meta_boundary_edges"])
        r["target_hole_tris"] = int(r["target_hole_tris"])
    if split:
        rows = [r for r in rows if r["split"] == split]
    return rows


def cmd_fetch(args):
    rows = _load_plan(args.data_dir, args.split)
    mesh_dir = os.path.join(args.data_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    cache_meshes = os.path.join(args.cache_dir, "meshes") if args.cache_dir else None
    fetched = 0
    cached = 0
    for r in rows:
        rel = r["file"]
        base = os.path.basename(rel)
        dst = os.path.join(mesh_dir, base)
        if os.path.exists(dst):
            cached += 1
            continue
        if cache_meshes and os.path.exists(os.path.join(cache_meshes, base)):
            os.symlink(os.path.abspath(os.path.join(cache_meshes, base)), dst)
            cached += 1
            continue
        url = THINGI_RAW_BASE + rel
        _download_file(url, dst)
        fetched += 1
    print(f"Fetch ({args.split}): {fetched} downloaded, {cached} cached/linked ({len(rows)} total).")


# =============================================================================
# 8. Benchmark Runner & Provenance-Checked Deduplication
# =============================================================================

def _dedup_jsonl(path, key_fn, allow_mixed_commits=False):
    """Load JSONL, keep latest row per key, and verify single non-empty provenance across all rows."""
    if not os.path.exists(path):
        return [], {}
    by_key = {}
    provs = set()
    with open(path, "r", encoding="utf-8") as f:
        for line_no, ln in enumerate(f, 1):
            ln = ln.strip()
            if not ln:
                continue
            r = json.loads(ln)
            prov_tuple = tuple(r.get(k) for k in _PROVENANCE_KEYS)
            if not allow_mixed_commits:
                if any(not isinstance(v, str) or not v.strip() for v in prov_tuple):
                    raise RuntimeError(f"Missing/empty provenance key in {os.path.basename(path)} line {line_no}")
            provs.add(prov_tuple)
            by_key[key_fn(r)] = r
    if not allow_mixed_commits and len(provs) > 1:
        raise RuntimeError(
            f"Mixed provenance in {os.path.basename(path)}: {len(provs)} distinct tuples; "
            "pass --allow-mixed-commits only for exploratory inspection."
        )
    prov_dict = dict(zip(_PROVENANCE_KEYS, next(iter(provs)))) if provs else {}
    return list(by_key.values()), prov_dict


def _append_jsonl(path, obj):
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(obj, sort_keys=True) + "\n")


def _evaluate_model(row, data_dir, prov, fillers_to_run, done_keys, log_path, verbose=False):
    idx = row["idx"]
    fid = row["id"]
    split = row["split"]
    expect_closed = (split != "natural_stress")
    has_rem = (split != "natural_stress")
    mesh_path = os.path.join(data_dir, "meshes", os.path.basename(row["file"]))
    model_t0 = time.monotonic()

    pending = [fl for fl in fillers_to_run if (idx, fl) not in done_keys]
    if not pending:
        return

    def emit_not_judged(reason, setup_ms=0.0):
        for fl in pending:
            rec = dict(prov)
            rec.update({
                "idx": idx,
                "id": fid,
                "split": split,
                "hole_stratum": row["hole_stratum"],
                "target_hole_tris": row["target_hole_tris"],
                "filler": fl,
                "verdict": "not_judged",
                "detail": sanitize_text(reason),
                "elapsed_ms": None,
                "setup_ms": round(setup_ms, 3),
            })
            _append_jsonl(log_path, rec)
            done_keys.add((idx, fl))

    if not os.path.exists(mesh_path):
        emit_not_judged("mesh file missing")
        return

    with tempfile.TemporaryDirectory() as tmp:
        orig_g3hf = os.path.join(tmp, "orig.g3hf")
        holed_g3hf = os.path.join(tmp, "holed.g3hf")
        rem_g3hf = os.path.join(tmp, "rem.g3hf")
        loop_txt = os.path.join(tmp, "loop.txt")

        # Step 1: Load mesh via C# driver to raw G3HF
        try:
            load_res = run_driver_load(mesh_path, orig_g3hf, timeout_s=FILLER_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            emit_not_judged(f"load timeout (> {FILLER_TIMEOUT_S:.0f}s)", (time.monotonic() - model_t0) * 1000.0)
            return
        except Exception as e:
            emit_not_judged(f"load error: {e}", (time.monotonic() - model_t0) * 1000.0)
            return
        if not load_res.get("load_ok"):
            emit_not_judged(f"load failed: {load_res.get('load_error')}", (time.monotonic() - model_t0) * 1000.0)
            return

        # Step 2: Independent Python hole punch (main/pilot) or natural boundary loop selection (natural_stress)
        try:
            orig_v, orig_f = read_g3hf(orig_g3hf)
        except Exception as e:
            emit_not_judged(f"read_g3hf failed: {e}", (time.monotonic() - model_t0) * 1000.0)
            return

        if has_rem:
            hole_seed = (SEED_HOLEFILL ^ ((idx + 1) * 0x9E3779B97F4A7C15)) & 0xFFFFFFFFFFFFFFFF
            punched = punch_single_loop_hole(orig_v, orig_f, row["target_hole_tris"], hole_seed)
            if punched is None:
                emit_not_judged("could not punch clean single-loop disk hole", (time.monotonic() - model_t0) * 1000.0)
                return
            write_g3hf(holed_g3hf, punched["holed_verts"], punched["holed_tris"])
            write_g3hf(rem_g3hf, punched["rem_verts"], punched["rem_tris"])
            loop_verts = punched["loop_verts"]
            removed_tris_actual = punched["removed_count"]
            total_natural_loops = 1
        else:
            loop_verts, total_natural_loops, _ = select_natural_target_loop(orig_v, orig_f)
            if loop_verts is None:
                emit_not_judged("no valid simple boundary loop found", (time.monotonic() - model_t0) * 1000.0)
                return
            write_g3hf(holed_g3hf, orig_v, orig_f)
            rem_g3hf = None
            removed_tris_actual = 0

        write_loop_txt(loop_txt, loop_verts)
        setup_ms = (time.monotonic() - model_t0) * 1000.0

        # Step 3: Run each filler independently in its own subprocess, then judge independently
        for fl in pending:
            rem_budget = MODEL_TIMEOUT_S - (time.monotonic() - model_t0)
            if rem_budget <= 1.0:
                rec = dict(prov)
                rec.update({
                    "idx": idx, "id": fid, "split": split,
                    "hole_stratum": row["hole_stratum"], "target_hole_tris": row["target_hole_tris"],
                    "orig_tris": len(orig_f), "removed_tris": removed_tris_actual,
                    "loop_verts": len(loop_verts), "natural_loops": total_natural_loops,
                    "filler": fl, "verdict": "timeout",
                    "detail": f"model exceeded {MODEL_TIMEOUT_S:.0f}s budget",
                    "elapsed_ms": None, "setup_ms": round(setup_ms, 3),
                })
                _append_jsonl(log_path, rec)
                done_keys.add((idx, fl))
                continue

            out_g3hf = os.path.join(tmp, f"out_{fl}.g3hf")
            fill_budget = min(FILLER_TIMEOUT_S, rem_budget)
            try:
                dres = run_driver_fill(holed_g3hf, loop_txt, fl, out_g3hf, timeout_s=fill_budget)
            except subprocess.TimeoutExpired:
                rec = dict(prov)
                rec.update({
                    "idx": idx, "id": fid, "split": split,
                    "hole_stratum": row["hole_stratum"], "target_hole_tris": row["target_hole_tris"],
                    "orig_tris": len(orig_f), "removed_tris": removed_tris_actual,
                    "loop_verts": len(loop_verts), "natural_loops": total_natural_loops,
                    "filler": fl, "verdict": "timeout",
                    "detail": f"filler exceeded {fill_budget:.1f}s limit",
                    "elapsed_ms": None, "setup_ms": round(setup_ms, 3),
                })
                _append_jsonl(log_path, rec)
                done_keys.add((idx, fl))
                continue
            except Exception as e:
                rec = dict(prov)
                rec.update({
                    "idx": idx, "id": fid, "split": split,
                    "hole_stratum": row["hole_stratum"], "target_hole_tris": row["target_hole_tris"],
                    "orig_tris": len(orig_f), "removed_tris": removed_tris_actual,
                    "loop_verts": len(loop_verts), "natural_loops": total_natural_loops,
                    "filler": fl, "verdict": "crash",
                    "detail": sanitize_text(str(e)),
                    "elapsed_ms": None, "setup_ms": round(setup_ms, 3),
                })
                _append_jsonl(log_path, rec)
                done_keys.add((idx, fl))
                continue

            # Judge independently
            jt0 = time.monotonic()
            try:
                jres = run_judge_cpp(
                    holed_g3hf, out_g3hf, loop_txt,
                    orig_g3hf=(orig_g3hf if has_rem else None),
                    rem_g3hf=rem_g3hf,
                    expect_closed=expect_closed,
                    timeout_s=JUDGE_TIMEOUT_S,
                )
                judge_ms = (time.monotonic() - jt0) * 1000.0
            except (_CaseTimeout, subprocess.TimeoutExpired):
                rec = dict(prov)
                rec.update({
                    "idx": idx, "id": fid, "split": split,
                    "hole_stratum": row["hole_stratum"], "target_hole_tris": row["target_hole_tris"],
                    "orig_tris": len(orig_f), "removed_tris": removed_tris_actual,
                    "loop_verts": len(loop_verts), "natural_loops": total_natural_loops,
                    "filler": fl, "ok": dres.get("ok"),
                    "verdict": "not_judged",
                    "detail": f"judge exceeded {JUDGE_TIMEOUT_S:.0f}s limit",
                    "elapsed_ms": dres.get("elapsed_ms"),
                    "judge_ms": round((time.monotonic() - jt0) * 1000.0, 3),
                    "setup_ms": round(setup_ms, 3),
                })
                _append_jsonl(log_path, rec)
                done_keys.add((idx, fl))
                continue
            except Exception as e:
                rec = dict(prov)
                rec.update({
                    "idx": idx, "id": fid, "split": split,
                    "hole_stratum": row["hole_stratum"], "target_hole_tris": row["target_hole_tris"],
                    "orig_tris": len(orig_f), "removed_tris": removed_tris_actual,
                    "loop_verts": len(loop_verts), "natural_loops": total_natural_loops,
                    "filler": fl, "ok": dres.get("ok"),
                    "verdict": "not_judged",
                    "detail": f"judge error: {sanitize_text(str(e))}",
                    "elapsed_ms": dres.get("elapsed_ms"),
                    "judge_ms": round((time.monotonic() - jt0) * 1000.0, 3),
                    "setup_ms": round(setup_ms, 3),
                })
                _append_jsonl(log_path, rec)
                done_keys.add((idx, fl))
                continue

            verdict, detail = classify_holefill_verdict(
                fl, dres, jres, expect_closed=expect_closed, has_removed_patch=has_rem
            )
            rec = dict(prov)
            rec.update({
                "idx": idx,
                "id": fid,
                "split": split,
                "hole_stratum": row["hole_stratum"],
                "target_hole_tris": row["target_hole_tris"],
                "orig_tris": len(orig_f),
                "removed_tris": removed_tris_actual,
                "loop_verts": len(loop_verts),
                "natural_loops": total_natural_loops,
                "filler": fl,
                "ok": dres.get("ok"),
                "out_sha": sha256_file(out_g3hf) if os.path.exists(out_g3hf) else "",
                "verdict": verdict,
                "detail": sanitize_text(detail),
                "elapsed_ms": dres.get("elapsed_ms"),
                "judge_ms": round(judge_ms, 3),
                "setup_ms": round(setup_ms, 3),
                "used_fill": dres.get("used_fill", ""),
                "failure_reason": dres.get("failure_reason", ""),
                "surroundings_remeshed": dres.get("surroundings_remeshed", False),
                "refined_and_faired": dres.get("refined_and_faired", False),
                "avoidance_stopped": dres.get("avoidance_stopped", False),
                "flat_triangle_count": dres.get("flat_triangle_count", 0),
                "missing_holed_tris": jres.get("missing_holed_tris"),
                "new_tris": jres.get("new_tris"),
                "si_pairs": jres.get("si_pairs"),
                "degen_zero_area": jres.get("degen_zero_area"),
                "sliver_tris": jres.get("sliver_tris"),
                "hd_hole": jres.get("hd_hole"),
                "hd_model": jres.get("hd_model"),
                "area_ratio": jres.get("area_ratio"),
                "vol_delta_hole": jres.get("vol_delta_hole"),
                "vol_rel_err": jres.get("vol_rel_err"),
                "max_seam_dihedral_deg": jres.get("max_seam_dihedral_deg"),
                "max_unprovoked_seam_dihedral_deg": jres.get("max_unprovoked_seam_dihedral_deg"),
                "max_inner_dihedral_deg": jres.get("max_inner_dihedral_deg"),
                "min_fill_angle_deg": jres.get("min_fill_angle_deg"),
            })
            _append_jsonl(log_path, rec)
            done_keys.add((idx, fl))
            if verbose or verdict not in ("right", "refused"):
                hd_s = f" hd={jres['hd_hole']:.3f}" if jres.get("hd_hole") is not None else ""
                ar_s = f" ar={jres['area_ratio']:.2f}" if jres.get("area_ratio") is not None else ""
                print(
                    f"  idx={idx:3d} id={fid:>7s} [{row['hole_stratum']:7s}] {fl:11s} -> "
                    f"{verdict:23s} ({dres.get('elapsed_ms', 0):.1f}ms{hd_s}{ar_s}) {detail}"
                )


def cmd_selfcheck(_args):
    errs = run_selfcheck(verbose=True)
    if errs:
        for e in errs:
            print(f"  [FAIL] {e}", file=sys.stderr)
        sys.exit(1)
    print("Selfcheck OK: C++ exact predicates + 6/6 canary fillers + 13/13 planted wrong results caught.")


def cmd_run(args):
    if not args.allow_dirty and is_git_dirty():
        sys.exit("Refusing to run on a dirty git working tree; commit changes first or pass --allow-dirty.")
    if not args.skip_selfcheck:
        errs = run_selfcheck(verbose=False)
        if errs:
            for e in errs:
                print(f"[SELFCHECK FAIL] {e}", file=sys.stderr)
            sys.exit(1)
        print("Selfcheck passed (canary 6/6 + 13/13 planted errors).")

    prov = collect_provenance()
    for k in _PROVENANCE_KEYS:
        if not prov.get(k):
            sys.exit(f"Missing provenance field {k}; build driver, library, and judge_holefill first.")

    rows = _load_plan(args.data_dir, args.split)
    if args.limit is not None:
        rows = rows[: args.limit]
    fillers_to_run = tuple(args.fillers) if args.fillers else FILLERS
    log_path = os.path.join(args.data_dir, f"holefill_{args.split}.jsonl")

    done_rows, existing_prov = _dedup_jsonl(log_path, lambda r: (r["idx"], r["filler"]), allow_mixed_commits=False)
    if existing_prov and existing_prov != prov:
        sys.exit(
            f"Refusing to resume {os.path.basename(log_path)}: existing provenance "
            f"(commit={existing_prov.get('commit', '?')[:12]}, harness={existing_prov.get('harness_sha256', '?')[:12]}, "
            f"dll={existing_prov.get('library_dll_sha256', '?')[:12]}) differs from current "
            f"(commit={prov.get('commit', '?')[:12]}, harness={prov.get('harness_sha256', '?')[:12]}, "
            f"dll={prov.get('library_dll_sha256', '?')[:12]})."
        )
    done_keys = {(r["idx"], r["filler"]) for r in done_rows}
    t_start = time.monotonic()
    for r in rows:
        _evaluate_model(r, args.data_dir, prov, fillers_to_run, done_keys, log_path, verbose=args.verbose)
    print(f"Finished split={args.split} ({len(rows)} models) in {time.monotonic() - t_start:.1f}s -> {os.path.basename(log_path)}")


def cmd_summary(args):
    splits = args.splits if args.splits else ["main", "natural_stress"]
    for sp in splits:
        log_path = os.path.join(args.data_dir, f"holefill_{sp}.jsonl")
        if not os.path.exists(log_path):
            print(f"=== {sp}: no log file ===")
            continue
        rows, prov = _dedup_jsonl(
            log_path, lambda r: (r["idx"], r["filler"]), allow_mixed_commits=args.allow_mixed_commits
        )
        banner = (
            f"commit={prov.get('commit', '?')[:12]} lib={prov.get('library_commit', '?')[:12]} "
            f"harness={prov.get('harness_sha256', '?')[:12]} driver={prov.get('driver_sha256', '?')[:12]} "
            f"judge_cpp={prov.get('judge_cpp_sha256', '?')[:12]} dll={prov.get('library_dll_sha256', '?')[:12]}"
        )
        print(f"\n=== HoleFill ({sp}) (rows={len(rows)}, {banner}) ===")
        by_filler = collections.defaultdict(list)
        for r in rows:
            by_filler[r["filler"]].append(r)

        known_v = (
            "right", "refused", "wrong_topology", "wrong_self_intersection",
            "wrong_degenerate", "wrong_shape", "timeout", "crash", "not_judged",
        )
        for fl in FILLERS:
            rs = by_filler.get(fl, [])
            if not rs:
                continue
            n = len(rs)
            cnt = collections.Counter(r["verdict"] for r in rs)
            k = cnt["right"]
            lo, hi = wilson(k, n)
            ms_vals = sorted(r["elapsed_ms"] for r in rs if isinstance(r.get("elapsed_ms"), (int, float)))
            med_ms = statistics.median(ms_vals) if ms_vals else float("nan")
            max_ms = ms_vals[-1] if ms_vals else float("nan")
            over_20s = sum(1 for v in ms_vals if v > 20000.0)
            hd_vals = sorted(r["hd_hole"] for r in rs if r["verdict"] == "right" and isinstance(r.get("hd_hole"), (int, float)))
            med_hd = statistics.median(hd_vals) if hd_vals else float("nan")
            other = sum(v for key, v in cnt.items() if key not in known_v)
            print(
                f"  {fl:12s} | right={k:3d}/{n:<3d} ({100*k/n:5.1f}%, [{100*lo:5.1f}%, {100*hi:5.1f}%]) | "
                f"ref={cnt['refused']:2d} w_topo={cnt['wrong_topology']:2d} w_si={cnt['wrong_self_intersection']:2d} "
                f"w_deg={cnt['wrong_degenerate']:2d} w_shp={cnt['wrong_shape']:2d} "
                f"to={cnt['timeout']:2d} cr={cnt['crash']:2d} nj={cnt['not_judged']:2d} oth={other:2d} | "
                f"med {med_ms:6.1f} ms, max {max_ms:7.1f} ms (>20s={over_20s}) | med_hd={med_hd:.4f}"
            )
            if fl == "auto":
                uf = collections.Counter(r.get("used_fill") or "(none)" for r in rs if r["verdict"] == "right")
                print(f"    auto UsedFill (right): {dict(uf)}")
            if fl == "smoothed":
                sr = sum(1 for r in rs if r["verdict"] == "right" and r.get("surroundings_remeshed"))
                print(f"    smoothed SurroundingsRemeshed (right): {sr}/{k}")
            if fl == "smoothed_rf":
                rf = sum(1 for r in rs if r["verdict"] == "right" and r.get("refined_and_faired"))
                print(f"    smoothed_rf RefinedAndFaired (right): {rf}/{k}")

        # List all wrong/crash/timeout/not_judged cases
        bad = [r for r in rows if r["verdict"] not in ("right", "refused")]
        print(f"\n  Non-right/non-refused rows ({len(bad)}):")
        for r in sorted(bad, key=lambda x: (x["verdict"], x["filler"], x["idx"])):
            print(
                f"    idx={r['idx']:3d} id={r['id']:>7s} [{r['hole_stratum']:7s}] {r['filler']:11s} "
                f"v={r['verdict']:23s} ms={r.get('elapsed_ms')} detail={r.get('detail')}"
            )

        # Slowest 5 cases overall
        timed = [r for r in rows if isinstance(r.get("elapsed_ms"), (int, float))]
        timed.sort(key=lambda x: x["elapsed_ms"], reverse=True)
        print("\n  Top 5 slowest calls:")
        for r in timed[:5]:
            print(
                f"    {r['elapsed_ms']:8.1f} ms | idx={r['idx']:3d} id={r['id']:>7s} [{r['hole_stratum']:7s}] "
                f"tris={r.get('orig_tris')} loop={r.get('loop_verts')} {r['filler']:11s} v={r['verdict']}"
            )


def build_parser():
    p = argparse.ArgumentParser(
        description="HoleFillThingi — Group G2 real-data hole filling benchmark (#3423)",
        allow_abbrev=False,
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("selfcheck", help="Run mandatory canary (6 fillers) + 13 planted error checks", allow_abbrev=False)

    p_plan = sub.add_parser("plan", help="Generate deterministic pilot/main/natural_stress model plan", allow_abbrev=False)
    p_plan.add_argument("--data-dir", required=True)
    p_plan.add_argument("--cache-dir", default=None, help="Optional existing Thingi10K cache directory")

    p_fetch = sub.add_parser("fetch", help="Download Thingi10K meshes for a split", allow_abbrev=False)
    p_fetch.add_argument("--data-dir", required=True)
    p_fetch.add_argument("--split", required=True, choices=("pilot", "main", "natural_stress"))
    p_fetch.add_argument("--cache-dir", default=None)

    p_run = sub.add_parser("run", help="Run hole fillers and independent exact judge on a split", allow_abbrev=False)
    p_run.add_argument("--data-dir", required=True)
    p_run.add_argument("--split", required=True, choices=("pilot", "main", "natural_stress"))
    p_run.add_argument("--fillers", nargs="+", choices=FILLERS, default=None)
    p_run.add_argument("--limit", type=int, default=None)
    p_run.add_argument("--skip-selfcheck", action="store_true")
    p_run.add_argument("--allow-dirty", action="store_true")
    p_run.add_argument("--verbose", action="store_true")

    p_sum = sub.add_parser("summary", help="Print verdict tables with 95%% Wilson intervals and timings", allow_abbrev=False)
    p_sum.add_argument("--data-dir", required=True)
    p_sum.add_argument("--splits", nargs="+", choices=("pilot", "main", "natural_stress"), default=None)
    p_sum.add_argument("--allow-mixed-commits", action="store_true")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.cmd == "selfcheck":
        cmd_selfcheck(args)
    elif args.cmd == "plan":
        cmd_plan(args)
    elif args.cmd == "fetch":
        cmd_fetch(args)
    elif args.cmd == "run":
        cmd_run(args)
    elif args.cmd == "summary":
        cmd_summary(args)


if __name__ == "__main__":
    main()
