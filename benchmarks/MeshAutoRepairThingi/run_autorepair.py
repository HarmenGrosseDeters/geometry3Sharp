#!/usr/bin/env python3
"""Independent real-data benchmark harness for gs.MeshAutoRepair (#3423, G2).

Pure Python 3 standard library (zero external packages, zero geometry3Sharp logic,
zero GPL code). Loads broken Thingi10K meshes via the C# driver into raw G3AR
binary format, invokes gs.MeshAutoRepair in three modes (default, cleanup,
cleanup_liepa), and judges every output exclusively with the independent C++17
Boost-1.0 judge (judge_autorepair).
"""

import argparse
import csv
import hashlib
import json
import math
import os
import random
import re
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor

BENCH_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(BENCH_DIR, "..", ".."))
CSPROJ = os.path.join(BENCH_DIR, "MeshAutoRepairThingi.csproj")
DRIVER_CS = os.path.join(BENCH_DIR, "Program.cs")
JUDGE_CPP = os.path.join(BENCH_DIR, "judge_autorepair.cpp")
DRIVER_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "MeshAutoRepairThingi.dll")
LIBRARY_DLL = os.path.join(BENCH_DIR, "bin", "Release", "net10.0", "geometry3Sharp.dll")
JUDGE_BIN = os.path.join(BENCH_DIR, "bin", "Release", "judge_autorepair")

SEED_AUTOREPAIR = 2026122402
MODES = ["default", "cleanup", "cleanup_liepa"]
THINGI_CATS = [
    "Closed",
    "Edge manifold",
    "Vertex manifold",
    "No degenerate faces",
    "No duplicated faces",
    "PWN",
]
MAIN_STRATA = [
    ("Closed", 20),
    ("Edge manifold", 16),
    ("Vertex manifold", 16),
    ("No degenerate faces", 16),
    ("No duplicated faces", 16),
    ("PWN", 16),
]

HD_SYM_REL_MAX = 0.02
WN_IOU_MIN = 0.90
LOST_COMP_AREA_FRAC_MAX = 0.002
INVENTED_COMP_AREA_FRAC_MAX = 0.001
DEFAULT_DRIVER_TIMEOUT_S = 60.0
DEFAULT_JUDGE_TIMEOUT_S = 120.0
THINGI_BASE = "https://huggingface.co/datasets/Thingi10K/Thingi10K"
THINGI_TREE_API = "https://huggingface.co/api/datasets/Thingi10K/Thingi10K/tree/main/raw_meshes?limit=1000"
EXPECTED_THINGI_RAW_FILES = 10000

REQUIRED_JUDGE_KEYS = (
    "in_n_tris",
    "in_diag",
    "in_max_bdr_comp_diag",
    "in_exact_si_pairs",
    "in_si_capped",
    "out_n_tris",
    "out_all_finite",
    "out_valid_indices",
    "out_dup_vert_tris",
    "out_boundary_edges",
    "out_nonmanifold_edges",
    "out_bowtie_verts",
    "out_inconsistent_edges",
    "out_dup_tris",
    "out_degen_tris",
    "out_outer_inverted_components",
    "out_exact_si_pairs",
    "out_si_capped",
    "hd_in_to_out_rel",
    "hd_out_to_in_rel",
    "hd_out_to_in_outside_holes_rel",
    "hd_out_to_in_excess_rel",
    "hd_sym_rel",
    "wn_iou_valid",
    "wn_iou",
    "lost_comp_count",
    "lost_comp_area_frac",
    "invented_comp_count",
    "invented_comp_area_frac",
)


class _CaseTimeout(BaseException):
    """Raised on wall-clock timeout; inherits BaseException so broad Exception catches cannot mask it."""


def _sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(1 << 16)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _git_head(cwd):
    try:
        out = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=cwd, stderr=subprocess.DEVNULL)
        return out.decode("utf-8").strip()
    except Exception:
        return "unknown"


def _compute_provenance():
    return {
        "library_commit": _git_head(REPO_ROOT),
        "harness_sha256": _sha256_file(os.path.abspath(__file__)),
        "driver_sha256": _sha256_file(DRIVER_CS),
        "judge_cpp_sha256": _sha256_file(JUDGE_CPP),
        "library_dll_sha256": _sha256_file(LIBRARY_DLL) if os.path.exists(LIBRARY_DLL) else "missing",
    }


def _splitmix64_next(state):
    state = (state + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
    return state, (z ^ (z >> 31)) & 0xFFFFFFFFFFFFFFFF


def deterministic_shuffle(items, seed):
    arr = list(items)
    state = seed & 0xFFFFFFFFFFFFFFFF
    for i in range(len(arr) - 1, 0, -1):
        state, r = _splitmix64_next(state)
        j = r % (i + 1)
        arr[i], arr[j] = arr[j], arr[i]
    return arr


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
    by_id = {}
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
            if not isinstance(e, dict):
                continue
            p = e.get("path", "")
            base = os.path.basename(p)
            fid = os.path.splitext(base)[0]
            if fid.isdigit():
                by_id[fid] = (fid, p, int(e.get("size", 0)))
        next_rel = _parse_next_link(link_hdr)
        url = urllib.parse.urljoin(url, next_rel) if next_rel else None
    if len(by_id) != expected_count:
        raise RuntimeError(
            f"Expected {expected_count} Thingi10K raw_meshes entries across {pages} page(s), got {len(by_id)}"
        )
    return [by_id[fid] for fid in sorted(by_id.keys(), key=int)]


def _download_meta_file(url, dst_path):
    tmp_path = dst_path + ".part"
    for attempt in range(4):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "geometry3Sharp-bench/1.0"})
            with urllib.request.urlopen(req, timeout=120) as resp, open(tmp_path, "wb") as out:
                while True:
                    chunk = resp.read(1 << 18)
                    if not chunk:
                        break
                    out.write(chunk)
            os.replace(tmp_path, dst_path)
            return
        except Exception:
            if os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass
            if attempt == 3:
                raise
            time.sleep(2 ** attempt)


def _ensure_metadata(data_dir):
    os.makedirs(data_dir, exist_ok=True)
    geom_path = os.path.join(data_dir, "geometry_data.csv")
    summ_path = os.path.join(data_dir, "input_summary.csv")
    tsv_path = os.path.join(data_dir, "raw_files.tsv")
    for fname, dst in (("geometry_data.csv", geom_path), ("input_summary.csv", summ_path)):
        if not os.path.exists(dst):
            print(f"Downloading Thingi10K {fname} ...")
            _download_meta_file(f"{THINGI_BASE}/resolve/main/metadata/{fname}", dst)
    if not os.path.exists(tsv_path):
        print("Fetching paginated Thingi10K raw_meshes file listing ...")
        rows = _fetch_thingi_raw_files(THINGI_TREE_API, expected_count=EXPECTED_THINGI_RAW_FILES)
        tmp_tsv = tsv_path + ".part"
        with open(tmp_tsv, "w", encoding="utf-8") as f:
            for _fid, p, sz in rows:
                f.write(f"{p}\t{sz}\n")
        os.replace(tmp_tsv, tsv_path)
    return geom_path, summ_path, tsv_path


def _load_raw_file_map(tsv_path):
    files = {}
    with open(tsv_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split("\t")
            if len(parts) >= 2 and parts[0].isdigit() and "/" in parts[1]:
                fid, p = parts[0], parts[1]
            else:
                p = parts[0]
                fid = os.path.splitext(os.path.basename(p))[0]
            if fid.isdigit():
                files[fid] = p
    return files


def _mrb_excluded_ids(geom_map, summ_map, files_map):
    """Replicate MeshRepairBenchmark/fetch_data.py dev (42/7) and holdout (2026/2027) sets so we exclude them."""
    def faces(k):
        return int(geom_map[k]["num_faces"])

    def select(seed, seed_large, exclude):
        rng = random.Random(seed)
        ok = [k for k in summ_map if k in geom_map and k in files_map and faces(k) <= 100000 and k not in exclude]
        sel = set()
        for c in THINGI_CATS:
            pool = [k for k in ok if summ_map[k][c] == "FALSE" and k not in sel]
            for k in rng.sample(pool, min(60, len(pool))):
                sel.add(k)
        clean = [k for k in ok if all(summ_map[k][c] == "TRUE" for c in THINGI_CATS + ["Single Component"])]
        for k in rng.sample(clean, min(40, len(clean))):
            sel.add(k)
        rng_l = random.Random(seed_large)
        pool_l = [
            k for k in summ_map
            if k in geom_map and k in files_map and 100000 < faces(k) <= 1000000
            and k not in exclude and any(summ_map[k][c] == "FALSE" for c in THINGI_CATS)
        ]
        large = set(rng_l.sample(pool_l, min(30, len(pool_l))))
        return sel, large

    s1, l1 = select(42, 7, frozenset())
    s2, l2 = select(2026, 2027, s1 | l1)
    return s1 | l1 | s2 | l2


def plan_cases(data_dir, seed=SEED_AUTOREPAIR):
    geom_path, summ_path, tsv_path = _ensure_metadata(data_dir)
    with open(geom_path, "r", encoding="utf-8") as f:
        geom_map = {r["file_id"]: r for r in csv.DictReader(f)}
    with open(summ_path, "r", encoding="utf-8") as f:
        summ_map = {r["ID"]: r for r in csv.DictReader(f)}
    files_map = _load_raw_file_map(tsv_path)
    if len(files_map) != EXPECTED_THINGI_RAW_FILES:
        raise RuntimeError(
            f"Incomplete raw_files.tsv: expected {EXPECTED_THINGI_RAW_FILES} entries, got {len(files_map)}. "
            "Remove raw_files.tsv and re-run plan."
        )

    excluded = _mrb_excluded_ids(geom_map, summ_map, files_map)
    eligible = []
    for fid in sorted(summ_map.keys()):
        if fid in excluded or fid not in geom_map or fid not in files_map:
            continue
        nf = int(geom_map[fid]["num_faces"])
        if nf < 20 or nf > 30000:
            continue
        defects = [c for c in THINGI_CATS if summ_map[fid][c] == "FALSE"]
        if not defects:
            continue
        eligible.append(fid)

    shuffled = deterministic_shuffle(eligible, seed)
    used = set()
    cases = []

    def make_case(idx, split, fid, primary_cat, transform):
        defects = [c for c in THINGI_CATS if summ_map[fid][c] == "FALSE"]
        return {
            "idx": idx,
            "split": split,
            "file_id": fid,
            "raw_path": files_map[fid],
            "num_faces_meta": int(geom_map[fid]["num_faces"]),
            "primary_category": primary_cat,
            "thingi_defects": defects,
            "transform": transform,
        }

    # Pilot: 10 unseen broken models (stratified round-robin across the 6 categories)
    pilot_cats = ["Closed", "Edge manifold", "Vertex manifold", "No degenerate faces", "No duplicated faces", "PWN",
                  "Closed", "Vertex manifold", "No degenerate faces", "PWN"]
    idx = 0
    for cat in pilot_cats:
        pick = next((fid for fid in shuffled if fid not in used and summ_map[fid][cat] == "FALSE"), None)
        if pick is None:
            raise RuntimeError(f"Insufficient eligible models for pilot category {cat}")
        used.add(pick)
        cases.append(make_case(idx, "pilot", pick, cat, "none"))
        idx += 1

    # Unseen main: 100 unseen broken models across the 6 categories
    for cat, count in MAIN_STRATA:
        taken = 0
        for fid in shuffled:
            if fid in used or summ_map[fid][cat] != "FALSE":
                continue
            used.add(fid)
            cases.append(make_case(idx, "main", fid, cat, "none"))
            idx += 1
            taken += 1
            if taken >= count:
                break
        if taken < count:
            raise RuntimeError(f"Insufficient eligible models for main category {cat}: got {taken}/{count}")

    # Stress: 20 unseen broken models (10 utm + 10 tiny) preferring open/bowtie/non-PWN
    stress_cats = ["Closed", "Vertex manifold", "PWN", "Edge manifold", "No degenerate faces", "No duplicated faces"]
    for i in range(20):
        transform = "utm" if i < 10 else "tiny"
        cat = stress_cats[i % len(stress_cats)]
        pick = next((fid for fid in shuffled if fid not in used and summ_map[fid][cat] == "FALSE"), None)
        if pick is None:
            pick = next((fid for fid in shuffled if fid not in used), None)
        if pick is None:
            raise RuntimeError("Insufficient eligible models for stress split")
        used.add(pick)
        cases.append(make_case(idx, "stress", pick, cat, transform))
        idx += 1

    out_path = os.path.join(data_dir, "cases_autorepair.jsonl")
    with open(out_path, "w", encoding="utf-8") as f:
        for c in cases:
            f.write(json.dumps(c, separators=(",", ":")) + "\n")
    return out_path, len(eligible), len(excluded), len(cases)


def write_g3ar(path, verts, tris):
    with open(path, "wb") as f:
        f.write(b"G3AR")
        f.write(struct.pack("<iii", 1, len(verts), len(tris)))
        for x, y, z in verts:
            f.write(struct.pack("<ddd", float(x), float(y), float(z)))
        for a, b, c in tris:
            f.write(struct.pack("<iii", int(a), int(b), int(c)))


def _is_finite_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _is_nonneg_int(v):
    return isinstance(v, int) and not isinstance(v, bool) and v >= 0


def classify_shape_only(judge_rec):
    """Evaluate shape fidelity independently of topology/degeneracy/SI verdicts.

    Returns (shape_ok, detail) where shape_ok is True (pass), False (bad shape),
    or None (not judged: missing/malformed metrics or empty mesh).
    """
    if not isinstance(judge_rec, dict):
        return None, "missing_judge_rec"
    if not _is_nonneg_int(judge_rec.get("in_n_tris")) or judge_rec["in_n_tris"] <= 0:
        return None, "empty_input"
    if not _is_nonneg_int(judge_rec.get("out_n_tris")) or judge_rec["out_n_tris"] <= 0:
        return None, "empty_output"
    if judge_rec.get("out_all_finite") is not True or judge_rec.get("out_valid_indices") is not True:
        return None, "non_finite_or_invalid_output"

    in_diag = judge_rec.get("in_diag")
    in_bdr_diag = judge_rec.get("in_max_bdr_comp_diag")
    hd_in_rel = judge_rec.get("hd_in_to_out_rel")
    hd_out_rel = judge_rec.get("hd_out_to_in_rel")
    hd_out_outside_rel = judge_rec.get("hd_out_to_in_outside_holes_rel")
    hd_out_excess_rel = judge_rec.get("hd_out_to_in_excess_rel")
    hd_sym_rel = judge_rec.get("hd_sym_rel")
    lost_frac = judge_rec.get("lost_comp_area_frac")
    inv_frac = judge_rec.get("invented_comp_area_frac")
    wn_valid = judge_rec.get("wn_iou_valid")
    wn_iou = judge_rec.get("wn_iou")

    if not (
        _is_finite_number(in_diag)
        and in_diag > 0.0
        and _is_finite_number(in_bdr_diag)
        and _is_finite_number(hd_in_rel)
        and _is_finite_number(hd_out_rel)
        and _is_finite_number(hd_out_outside_rel)
        and _is_finite_number(hd_out_excess_rel)
        and _is_finite_number(hd_sym_rel)
        and _is_finite_number(lost_frac)
        and _is_finite_number(inv_frac)
        and isinstance(wn_valid, bool)
    ):
        return None, "non_finite_hausdorff_or_diag"

    if hd_in_rel > HD_SYM_REL_MAX:
        return False, f"hd_in_to_out_rel={hd_in_rel:.4f}>{HD_SYM_REL_MAX}"
    if hd_out_outside_rel > HD_SYM_REL_MAX:
        return False, f"hd_out_to_in_outside_holes_rel={hd_out_outside_rel:.4f}>{HD_SYM_REL_MAX}"
    if hd_out_excess_rel > 0.0:
        return False, f"hd_out_to_in_excess_rel={hd_out_excess_rel:.4f}>0"
    out_tol = max(HD_SYM_REL_MAX, 0.55 * (in_bdr_diag / in_diag))
    if hd_out_rel > out_tol:
        return False, f"hd_out_to_in_rel={hd_out_rel:.4f}>{out_tol:.4f}"

    if wn_valid:
        if not _is_finite_number(wn_iou):
            return None, "non_finite_wn_iou"
        if wn_iou < WN_IOU_MIN:
            return False, f"wn_iou={wn_iou:.4f}<{WN_IOU_MIN}"
        if lost_frac > LOST_COMP_AREA_FRAC_MAX:
            return False, f"lost_comp_area_frac={lost_frac:.4f}>{LOST_COMP_AREA_FRAC_MAX}"
        if inv_frac > INVENTED_COMP_AREA_FRAC_MAX:
            return False, f"invented_comp_area_frac={inv_frac:.4f}>{INVENTED_COMP_AREA_FRAC_MAX}"

    return True, "ok"


def classify_autorepair_verdict(
    driver_rec,
    judge_rec,
    *,
    timed_out=False,
    crashed=False,
    load_failed=False,
    judge_failed=False,
):
    if timed_out:
        return "timeout", "driver_timeout"
    if crashed:
        return "crash", "driver_crash"
    if load_failed:
        return "not_judged", "load_failed"
    if judge_failed or not isinstance(driver_rec, dict) or not isinstance(judge_rec, dict):
        return "not_judged", "judge_failed_or_missing"
    if "apply_ok" not in driver_rec or not isinstance(driver_rec["apply_ok"], bool):
        return "not_judged", "missing_apply_ok"

    for k in REQUIRED_JUDGE_KEYS:
        if k not in judge_rec:
            return "not_judged", f"missing_judge_key:{k}"

    for bk in ("in_si_capped", "out_si_capped", "out_all_finite", "out_valid_indices", "wn_iou_valid"):
        if not isinstance(judge_rec[bk], bool):
            return "not_judged", f"invalid_bool_key:{bk}"

    for ik in (
        "in_n_tris",
        "in_exact_si_pairs",
        "out_n_tris",
        "out_dup_vert_tris",
        "out_boundary_edges",
        "out_nonmanifold_edges",
        "out_bowtie_verts",
        "out_inconsistent_edges",
        "out_dup_tris",
        "out_degen_tris",
        "out_outer_inverted_components",
        "out_exact_si_pairs",
        "lost_comp_count",
        "invented_comp_count",
    ):
        if not _is_nonneg_int(judge_rec[ik]):
            return "not_judged", f"invalid_int_key:{ik}"

    if judge_rec["in_n_tris"] <= 0:
        return "not_judged", "empty_input"

    if not driver_rec["apply_ok"]:
        return "refused", "apply_returned_false"
    if judge_rec["out_n_tris"] == 0:
        return "wrong_empty", "output_zero_triangles"

    if not judge_rec["out_all_finite"]:
        return "wrong_topology", "non_finite_coordinates"
    if not judge_rec["out_valid_indices"]:
        return "wrong_topology", "invalid_indices"
    if judge_rec["out_dup_vert_tris"] > 0:
        return "wrong_topology", "duplicate_vertex_triangle"

    if judge_rec["out_boundary_edges"] > 0:
        return "open_unrepaired", f"boundary_edges={judge_rec['out_boundary_edges']}"

    topo_reasons = []
    if judge_rec["out_nonmanifold_edges"] > 0:
        topo_reasons.append(f"nonmanifold_edges={judge_rec['out_nonmanifold_edges']}")
    if judge_rec["out_bowtie_verts"] > 0:
        topo_reasons.append(f"bowtie_verts={judge_rec['out_bowtie_verts']}")
    if judge_rec["out_inconsistent_edges"] > 0:
        topo_reasons.append(f"inconsistent_edges={judge_rec['out_inconsistent_edges']}")
    if judge_rec["out_dup_tris"] > 0:
        topo_reasons.append(f"dup_tris={judge_rec['out_dup_tris']}")
    if judge_rec["out_outer_inverted_components"] > 0:
        topo_reasons.append(f"outer_inverted={judge_rec['out_outer_inverted_components']}")
    if topo_reasons:
        return "wrong_topology", ",".join(topo_reasons)

    if judge_rec["out_degen_tris"] > 0:
        return "wrong_degenerate", f"degen_tris={judge_rec['out_degen_tris']}"

    if judge_rec["in_si_capped"] or judge_rec["out_si_capped"]:
        return "not_judged", "exact_si_capped"

    if judge_rec["out_exact_si_pairs"] > judge_rec["in_exact_si_pairs"]:
        return (
            "wrong_self_intersection",
            f"new_si:{judge_rec['in_exact_si_pairs']}->{judge_rec['out_exact_si_pairs']}",
        )

    shape_ok, shape_detail = classify_shape_only(judge_rec)
    if shape_ok is None:
        return "not_judged", shape_detail
    if not shape_ok:
        return "wrong_shape", shape_detail

    return "right", "ok"


def _run_subprocess_json(cmd, timeout_s):
    t0 = time.perf_counter()
    try:
        proc = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return None, (time.perf_counter() - t0) * 1000.0, True, False, "timeout"
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    stdout_txt = proc.stdout.decode("utf-8", errors="replace").strip()
    stderr_txt = proc.stderr.decode("utf-8", errors="replace").strip()
    if proc.returncode != 0:
        # Try to parse structured exception JSON if emitted
        parsed = None
        if stdout_txt:
            try:
                parsed = json.loads(stdout_txt.splitlines()[-1])
            except Exception:
                parsed = None
        return parsed, elapsed_ms, False, True, (stderr_txt or stdout_txt)[:300]
    if not stdout_txt:
        return None, elapsed_ms, False, True, "empty_stdout"
    try:
        data = json.loads(stdout_txt.splitlines()[-1])
    except Exception as exc:
        return None, elapsed_ms, False, True, f"bad_json:{exc}"
    return data, elapsed_ms, False, False, ""


def _make_box_verts_tris(x0, y0, z0, x1, y1, z1, invert=False):
    verts = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    tris = [
        (0, 2, 1), (0, 3, 2),
        (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4),
        (2, 3, 7), (2, 7, 6),
        (1, 2, 6), (1, 6, 5),
        (3, 0, 4), (3, 4, 7),
    ]
    if invert:
        tris = [(a, c, b) for a, b, c in tris]
    return verts, tris


def _merge_meshes(v1, t1, v2, t2):
    off = len(v1)
    return list(v1) + list(v2), list(t1) + [(a + off, b + off, c + off) for a, b, c in t2]


def _make_subdivided_box(n=4):
    """Build an outward-oriented unit cube [0,1]^3 with an n x n quad grid per face (12*n*n tris)."""
    vmap = {}
    verts = []

    def get_v(ix, iy, iz):
        key = (ix, iy, iz)
        if key not in vmap:
            vmap[key] = len(verts)
            verts.append((ix / n, iy / n, iz / n))
        return vmap[key]

    tris = []
    # Six faces oriented outward
    for a in range(n):
        for b in range(n):
            # +z (iz = n): (a, b) -> (a+1, b) -> (a+1, b+1) -> (a, b+1)
            v00, v10, v11, v01 = get_v(a, b, n), get_v(a + 1, b, n), get_v(a + 1, b + 1, n), get_v(a, b + 1, n)
            tris.extend([(v00, v10, v11), (v00, v11, v01)])
            # -z (iz = 0)
            v00, v10, v11, v01 = get_v(a, b, 0), get_v(a + 1, b, 0), get_v(a + 1, b + 1, 0), get_v(a, b + 1, 0)
            tris.extend([(v00, v11, v10), (v00, v01, v11)])
            # +y (iy = n)
            v00, v10, v11, v01 = get_v(a, n, b), get_v(a + 1, n, b), get_v(a + 1, n, b + 1), get_v(a, n, b + 1)
            tris.extend([(v00, v11, v10), (v00, v01, v11)])
            # -y (iy = 0)
            v00, v10, v11, v01 = get_v(a, 0, b), get_v(a + 1, 0, b), get_v(a + 1, 0, b + 1), get_v(a, 0, b + 1)
            tris.extend([(v00, v10, v11), (v00, v11, v01)])
            # +x (ix = n)
            v00, v10, v11, v01 = get_v(n, a, b), get_v(n, a + 1, b), get_v(n, a + 1, b + 1), get_v(n, a, b + 1)
            tris.extend([(v00, v10, v11), (v00, v11, v01)])
            # -x (ix = 0)
            v00, v10, v11, v01 = get_v(0, a, b), get_v(0, a + 1, b), get_v(0, a + 1, b + 1), get_v(0, a, b + 1)
            tris.extend([(v00, v11, v10), (v00, v01, v11)])
    return verts, tris


def run_selfcheck():
    if not os.path.exists(DRIVER_DLL) or not os.path.exists(JUDGE_BIN):
        raise RuntimeError("Driver DLL or judge binary not built; build both before selfcheck")

    # 1. C++ predicate / solid-angle / hollow-cavity selftest
    st, _, to, cr, err = _run_subprocess_json([JUDGE_BIN, "selftest"], 30.0)
    if to or cr or not st or not st.get("selftest_ok"):
        raise RuntimeError(f"C++ judge selftest failed: {err}")

    with tempfile.TemporaryDirectory(prefix="g3ar_sc_") as td:
        # 2. Canary: broken 4x4-subdivided unit cube (1 missing top triangle + 1 flipped front triangle + 1 duplicate triangle)
        cv, ct = _make_subdivided_box(4)
        ct_broken = list(ct)
        # Flip one interior triangle on -y face, duplicate one triangle, and remove one triangle on +z face
        fa, fb, fc = ct_broken[50]
        ct_broken[50] = (fa, fc, fb)
        ct_broken.append(ct_broken[10])
        del ct_broken[0]
        canary_in = os.path.join(td, "canary_in.g3ar")
        write_g3ar(canary_in, cv, ct_broken)

        canary_results = {}
        for mode in MODES:
            canary_out = os.path.join(td, f"canary_out_{mode}.g3ar")
            drec, _, dto, dcr, derr = _run_subprocess_json(
                ["dotnet", DRIVER_DLL, "repair", canary_in, mode, canary_out], 30.0
            )
            if dto or dcr or not drec:
                raise RuntimeError(f"Canary driver failed for {mode}: {derr}")
            jrec, _, jto, jcr, jerr = _run_subprocess_json([JUDGE_BIN, canary_in, canary_out], 30.0)
            if jto or jcr or not jrec:
                raise RuntimeError(f"Canary judge failed for {mode}: {jerr}")
            verdict, detail = classify_autorepair_verdict(drec, jrec)
            if verdict != "right":
                raise RuntimeError(f"Canary mode {mode} expected right, got {verdict} ({detail})")
            if (jrec["hd_in_to_out_rel"] > 1e-6 or not jrec["wn_iou_valid"]
                    or jrec["wn_iou"] < 0.99 or jrec["out_exact_si_pairs"] != 0
                    or abs(jrec["out_signed_volume"] - 1.0) > 1e-6):
                raise RuntimeError(f"Canary mode {mode} metrics out of bounds: {jrec}")
            canary_results[mode] = {
                "verdict": verdict,
                "hd_in_to_out_rel": jrec["hd_in_to_out_rel"],
                "hd_out_to_in_rel": jrec["hd_out_to_in_rel"],
                "wn_iou": jrec["wn_iou"],
                "out_signed_volume": jrec["out_signed_volume"],
                "elapsed_ms": drec["elapsed_ms"],
            }

        # 3. Planted error cases through real judge_autorepair + classify_autorepair_verdict
        v_cube, t_cube = _make_box_verts_tris(0, 0, 0, 1, 1, 1, invert=False)
        ok_drv = {"apply_ok": True}

        # Hollow box input/output helpers
        vh_out, th_out = _make_box_verts_tris(0, 0, 0, 1, 1, 1, invert=False)
        vh_in, th_in = _make_box_verts_tris(0.2, 0.2, 0.2, 0.8, 0.8, 0.8, invert=True)
        v_hollow, t_hollow = _merge_meshes(vh_out, th_out, vh_in, th_in)
        t_hollow_holed = list(t_hollow)
        del t_hollow_holed[3]

        planted = []

        # P01: Open hole
        planted.append(("P01_open_hole", v_cube, t_cube, v_cube, t_cube[:-1], ok_drv, "open_unrepaired"))

        # P02: Non-manifold edge on a CLOSED mesh: two cubes sharing edge (1,5)
        v_c2, t_c2 = _make_box_verts_tris(1, -1, 0, 2, 0, 1, invert=False)
        v_nm_closed = list(v_cube)
        map_c2 = {}
        for i, p in enumerate(v_c2):
            if p == (1, 0, 0):
                map_c2[i] = 1
            elif p == (1, 0, 1):
                map_c2[i] = 5
            else:
                map_c2[i] = len(v_nm_closed)
                v_nm_closed.append(p)
        t_nm_closed = list(t_cube) + [(map_c2[a], map_c2[b], map_c2[c]) for a, b, c in t_c2]
        planted.append(("P02_nonmanifold_edge", v_cube, t_cube, v_nm_closed, t_nm_closed, ok_drv, "wrong_topology"))

        # P03: Bowtie vertex (two closed cubes sharing corner (1,1,1)=v6)
        v_b2, t_b2 = _make_box_verts_tris(1, 1, 1, 2, 2, 2, invert=False)
        v_bow = list(v_cube)
        map_b2 = {}
        for i, p in enumerate(v_b2):
            if p == (1, 1, 1):
                map_b2[i] = 6
            else:
                map_b2[i] = len(v_bow)
                v_bow.append(p)
        t_bow = list(t_cube) + [(map_b2[a], map_b2[b], map_b2[c]) for a, b, c in t_b2]
        planted.append(("P03_bowtie_vertex", v_cube, t_cube, v_bow, t_bow, ok_drv, "wrong_topology"))

        # P04: Inverted outer shell
        v_inv, t_inv = _make_box_verts_tris(0, 0, 0, 1, 1, 1, invert=True)
        planted.append(("P04_inverted_outer", v_cube, t_cube, v_inv, t_inv, ok_drv, "wrong_topology"))

        # P05: Inconsistent orientation seam on closed cube
        t_seam = list(t_cube)
        t_seam[0] = (0, 1, 2)
        planted.append(("P05_inconsistent_seam", v_cube, t_cube, v_cube, t_seam, ok_drv, "wrong_topology"))

        # P06: Duplicate triangle pair (standalone 2-tri oppositely oriented sheet added beside closed cube -> 0 boundary edges, dup_tris=1)
        v_dup = list(v_cube) + [(2.0, 0.0, 0.0), (2.5, 0.0, 0.0), (2.0, 0.5, 0.0)]
        t_dup = list(t_cube) + [(8, 9, 10), (8, 10, 9)]
        planted.append(("P06_dup_tri_pair", v_cube, t_cube, v_dup, t_dup, ok_drv, "wrong_topology"))

        # P07: Zero-area / degenerate triangle (area = 5e-14 <= 1e-12 * 3, 0 SI) on closed cube
        v_deg = list(v_cube) + [(0.5, 1e-13, 1.0)]
        t_deg = [t for t in t_cube if t not in ((4, 5, 6), (4, 6, 7))] + [
            (4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)
        ]
        planted.append(("P07_zero_area_degen", v_cube, t_cube, v_deg, t_deg, ok_drv, "wrong_degenerate"))

        # P08: Introduced exact self-intersection (second closed box overlapping unit cube)
        v_o2, t_o2 = _make_box_verts_tris(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, invert=False)
        v_si, t_si = _merge_meshes(v_cube, t_cube, v_o2, t_o2)
        planted.append(("P08_new_exact_si", v_cube, t_cube, v_si, t_si, ok_drv, "wrong_self_intersection"))

        # P09: Eroded half-cube (catches erosion / deleted half of mesh via hd + wn_iou)
        v_half, t_half = _make_box_verts_tris(0, 0, 0, 0.5, 1, 1, invert=False)
        planted.append(("P09_eroded_half_cube", v_cube, t_cube, v_half, t_half, ok_drv, "wrong_shape"))

        # P10: False extruded lid (top shifted to z = 1.5)
        v_lid, t_lid = _make_box_verts_tris(0, 0, 0, 1, 1, 1.5, invert=False)
        planted.append(("P10_false_extruded_lid", v_cube, t_cube, v_lid, t_lid, ok_drv, "wrong_shape"))

        # P11: Filled hollow cavity (hollow input -> solid cube output missing inner cavity)
        planted.append(("P11_filled_hollow_cavity", v_hollow, t_hollow, v_cube, t_cube, ok_drv, "wrong_shape"))

        # P12: Empty output (erosion wiped mesh)
        planted.append(("P12_empty_output", v_cube, t_cube, [], [], ok_drv, "wrong_empty"))

        # P13: NaN vertex coordinate
        v_nan = list(v_cube)
        v_nan[0] = (float("nan"), 0.0, 0.0)
        planted.append(("P13_nan_vertex", v_cube, t_cube, v_nan, t_cube, ok_drv, "wrong_topology"))

        # P14: Legitimate hollow cavity control (must pass as right!)
        planted.append(("P14_hollow_cavity_valid", v_hollow, t_hollow_holed, v_hollow, t_hollow, ok_drv, "right"))

        # P15: Open input with wild ballooned spike fill (catches bad fill exceeding 0.55 * hole_diag)
        v_spike = list(v_cube) + [(0.5, 0.5, 3.0)]
        t_spike = [t for t in t_cube if t != (4, 6, 7)] + [(4, 6, 8), (6, 7, 8), (7, 4, 8)]
        planted.append(("P15_open_balloon_fill", v_cube, [t for t in t_cube if t != (4, 6, 7)], v_spike, t_spike, ok_drv, "wrong_shape"))

        # P16-P20: Fine-mesh (24x24 = 6,912 tris) shape failure cases
        fv, ft = _make_subdivided_box(24)

        def _in_top_hole(tri):
            pts = [fv[i] for i in tri]
            if all(abs(p[2] - 1.0) < 1e-9 for p in pts):
                cx = sum(p[0] for p in pts) / 3.0
                cy = sum(p[1] for p in pts) / 3.0
                return 0.2 <= cx <= 0.8 and 0.2 <= cy <= 0.8
            return False

        ft_open = [t for t in ft if not _in_top_hole(t)]

        # P16: Open fine box -> hole filled flat + invented 0.4 cube beside box
        vc16, tc16 = _make_box_verts_tris(1.02, 0.3, 0.3, 1.42, 0.7, 0.7, invert=False)
        vo16, to16 = _merge_meshes(fv, ft, vc16, tc16)
        planted.append(("P16_fine_invented_cube", fv, ft_open, vo16, to16, ok_drv, "wrong_shape"))

        # P17: Open fine box -> hole filled flat + invented 1 x 1 x 0.1 plate beside box
        vc17, tc17 = _make_box_verts_tris(1.19, 0.0, 0.0, 1.29, 1.0, 1.0, invert=False)
        vo17, to17 = _merge_meshes(fv, ft, vc17, tc17)
        planted.append(("P17_fine_invented_plate", fv, ft_open, vo17, to17, ok_drv, "wrong_shape"))

        # P18: Open fine box -> 0.6 x 0.6 hole filled with a 0.25-high dome
        vo18 = list(fv)
        for idx_v, (x, y, z) in enumerate(vo18):
            if abs(z - 1.0) < 1e-9 and 0.21 < x < 0.79 and 0.21 < y < 0.79:
                dx = (x - 0.5) / 0.3
                dy = (y - 0.5) / 0.3
                r2 = dx * dx + dy * dy
                if r2 < 1.0:
                    vo18[idx_v] = (x, y, 1.0 + 0.25 * (1.0 - r2))
        planted.append(("P18_fine_domed_fill", fv, ft_open, vo18, ft, ok_drv, "wrong_shape"))

        # P19: Closed fine box + 12 small bars close to the box -> 12 bars lost
        vi19, ti19 = list(fv), list(ft)
        for k in range(12):
            y0 = 0.05 + k * 0.075
            vb, tb = _make_box_verts_tris(1.015, y0, 0.2, 1.027, y0 + 0.012, 0.6, invert=False)
            vi19, ti19 = _merge_meshes(vi19, ti19, vb, tb)
        planted.append(("P19_fine_lost_12_bars", vi19, ti19, fv, ft, ok_drv, "wrong_shape"))

        # P20: Closed fine box + 0.8 x 0.8 thin plate close to the box -> plate lost
        vp20, tp20 = _make_box_verts_tris(1.02, 0.1, 0.1, 1.03, 0.9, 0.9, invert=False)
        vi20, ti20 = _merge_meshes(fv, ft, vp20, tp20)
        planted.append(("P20_fine_lost_plate", vi20, ti20, fv, ft, ok_drv, "wrong_shape"))

        # P21: 12 zero-area input triangles across top face must NOT hide a new piercing box SI
        vi21, ti21 = list(v_cube), list(t_cube)
        for k in range(12):
            a = len(vi21)
            vi21.extend([(0.0, 0.5, 1.0), (1.0, 0.5, 1.0), (0.5, 0.5, 1.0)])
            ti21.append((a, a + 1, a + 2))
        planted.append(("P21_zero_area_input_hiding_si", vi21, ti21, v_si, t_si, ok_drv, "wrong_self_intersection"))

        planted_summary = []
        for name, vi, ti, vo, to_tris, drv, expected in planted:
            pin = os.path.join(td, f"{name}_in.g3ar")
            pout = os.path.join(td, f"{name}_out.g3ar")
            write_g3ar(pin, vi, ti)
            write_g3ar(pout, vo, to_tris)
            jrec, _, jto, jcr, jerr = _run_subprocess_json([JUDGE_BIN, pin, pout], 30.0)
            if jto or jcr or not jrec:
                raise RuntimeError(f"Planted case {name} judge execution failed: {jerr}")
            verdict, detail = classify_autorepair_verdict(drv, jrec)
            if verdict != expected:
                raise RuntimeError(
                    f"Planted case {name} FAILED: expected {expected}, got {verdict} ({detail}); judge={jrec}"
                )
            planted_summary.append({"name": name, "expected": expected, "got": verdict, "detail": detail})

    return {
        "selftest_ok": True,
        "canary": canary_results,
        "planted_count": len(planted_summary),
        "planted": planted_summary,
    }


def _download_one(url, dst):
    if os.path.exists(dst) and os.path.getsize(dst) > 0:
        return True
    tmp = dst + ".part"
    for attempt in range(4):
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(tmp, "wb") as w:
                while True:
                    chunk = r.read(1 << 20)
                    if not chunk:
                        break
                    w.write(chunk)
            os.replace(tmp, dst)
            return True
        except Exception:
            if os.path.exists(tmp):
                try:
                    os.remove(tmp)
                except OSError:
                    pass
            if attempt == 3:
                return False
            time.sleep(2 ** attempt)
    return False


def cmd_fetch(args):
    cases_path = os.path.join(args.data_dir, "cases_autorepair.jsonl")
    meshes_dir = os.path.join(args.data_dir, "meshes")
    os.makedirs(meshes_dir, exist_ok=True)
    with open(cases_path, "r", encoding="utf-8") as f:
        cases = [json.loads(line) for line in f if line.strip()]
    if args.splits:
        allowed = set(args.splits.split(","))
        cases = [c for c in cases if c["split"] in allowed]

    # Reuse any already-cached mesh files from sibling Thingi10K caches if provided
    cache_dirs = [d for d in (args.cache_dirs or []) if os.path.isdir(d)]

    def fetch_case(c):
        raw_path = c["raw_path"]
        base = os.path.basename(raw_path)
        dst = os.path.join(meshes_dir, base)
        if os.path.exists(dst) and os.path.getsize(dst) > 0:
            return c["file_id"], True
        for cd in cache_dirs:
            cand = os.path.join(cd, base)
            if os.path.exists(cand) and os.path.getsize(cand) > 0:
                shutil.copy2(cand, dst)
                return c["file_id"], True
        url = f"{THINGI_BASE}/resolve/main/{raw_path}"
        return c["file_id"], _download_one(url, dst)

    ok_count = 0
    failed = []
    with ThreadPoolExecutor(max_workers=8) as ex:
        for fid, ok in ex.map(fetch_case, cases):
            if ok:
                ok_count += 1
            else:
                failed.append(fid)
    print(f"Fetched {ok_count}/{len(cases)} meshes (failed: {len(failed)})")
    if failed:
        print("Failed IDs:", failed[:10])
        return 1
    return 0


def _load_existing_rows(out_path, current_prov, expected_split=None):
    done = set()
    if not os.path.exists(out_path):
        return done
    with open(out_path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            if expected_split is not None and row.get("split") != expected_split:
                raise RuntimeError(
                    f"Split mismatch on resume in {out_path} line {lineno}: "
                    f"file={row.get('split')} != current={expected_split}."
                )
            for k in ("library_commit", "harness_sha256", "driver_sha256", "judge_cpp_sha256", "library_dll_sha256"):
                if row.get(k) != current_prov.get(k):
                    raise RuntimeError(
                        f"Provenance mismatch on resume in {out_path} line {lineno} for {k}: "
                        f"file={row.get(k)} != current={current_prov.get(k)}. "
                        f"Use a fresh output file or remove the old one."
                    )
            done.add((row["idx"], row["mode"]))
    return done


def _alarm_handler(_signum, _frame):
    raise _CaseTimeout("wall_clock_case_timeout")


def cmd_run(args):
    if not os.path.exists(DRIVER_DLL) or not os.path.exists(JUDGE_BIN):
        raise RuntimeError("Driver DLL or judge binary missing; build first")

    prov = _compute_provenance()
    if not args.skip_canary:
        sc = run_selfcheck()
        print(f"Selfcheck + canary OK: {sc['planted_count']} planted checks, 3/3 canary modes passed.")

    cases_path = os.path.join(args.data_dir, "cases_autorepair.jsonl")
    meshes_dir = os.path.join(args.data_dir, "meshes")
    with open(cases_path, "r", encoding="utf-8") as f:
        cases = [json.loads(line) for line in f if line.strip()]
    cases = [c for c in cases if c["split"] == args.split]
    if args.limit > 0:
        cases = cases[: args.limit]

    out_path = args.out
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    done = _load_existing_rows(out_path, prov, expected_split=args.split) if args.resume else set()
    if not args.resume and os.path.exists(out_path):
        os.remove(out_path)

    driver_to = args.driver_timeout
    judge_to = args.judge_timeout
    modes = args.modes.split(",") if args.modes else MODES

    t_start = time.perf_counter()
    completed = 0
    with open(out_path, "a", encoding="utf-8") as out_f, tempfile.TemporaryDirectory(prefix="g3ar_run_") as td:
        for c in cases:
            idx = c["idx"]
            fid = c["file_id"]
            if all((idx, m) in done for m in modes):
                completed += len(modes)
                continue

            mesh_file = os.path.join(meshes_dir, os.path.basename(c["raw_path"]))
            in_g3ar = os.path.join(td, f"in_{idx}.g3ar")
            load_failed = False
            load_err = ""
            load_ms = 0.0

            if not os.path.exists(mesh_file):
                load_failed = True
                load_err = "mesh_file_missing"
            else:
                lrec, load_ms, lto, lcr, lerr = _run_subprocess_json(
                    ["dotnet", DRIVER_DLL, "load", mesh_file, c["transform"], in_g3ar], driver_to
                )
                if lto or lcr or not lrec or not lrec.get("load_ok"):
                    load_failed = True
                    load_err = lerr or (lrec.get("load_error", "load_failed") if isinstance(lrec, dict) else "load_failed")

            for mode in modes:
                if (idx, mode) in done:
                    completed += 1
                    continue
                out_g3ar = os.path.join(td, f"out_{idx}_{mode}.g3ar")
                if os.path.exists(out_g3ar):
                    os.remove(out_g3ar)

                drec = None
                jrec = None
                dto = False
                dcr = False
                jfail = False
                d_wall_ms = 0.0
                j_wall_ms = 0.0
                err_msg = load_err

                if not load_failed:
                    old_handler = None
                    in_judge_phase = False
                    case_budget = int(math.ceil(driver_to + judge_to + 15.0))
                    try:
                        if hasattr(signal, "SIGALRM"):
                            old_handler = signal.signal(signal.SIGALRM, _alarm_handler)
                            signal.alarm(case_budget)
                        drec, d_wall_ms, dto, dcr, derr = _run_subprocess_json(
                            ["dotnet", DRIVER_DLL, "repair", in_g3ar, mode, out_g3ar], driver_to
                        )
                        if derr:
                            err_msg = derr
                        if not dto and not dcr:
                            in_judge_phase = True
                            if not os.path.exists(out_g3ar):
                                jfail = True
                                err_msg = "missing_out_g3ar"
                            else:
                                jrec, j_wall_ms, jto, jcr, jerr = _run_subprocess_json(
                                    [JUDGE_BIN, in_g3ar, out_g3ar], judge_to
                                )
                                if jto or jcr or not jrec:
                                    jfail = True
                                    err_msg = "judge_timeout" if jto else (jerr or "judge_failed")
                    except _CaseTimeout:
                        if in_judge_phase:
                            jfail = True
                            err_msg = "wall_clock_judge_timeout"
                        else:
                            dto = True
                            err_msg = "wall_clock_case_timeout"
                    finally:
                        if hasattr(signal, "SIGALRM"):
                            signal.alarm(0)
                            if old_handler is not None:
                                signal.signal(signal.SIGALRM, old_handler)

                verdict, detail = classify_autorepair_verdict(
                    drec,
                    jrec,
                    timed_out=dto,
                    crashed=dcr,
                    load_failed=load_failed,
                    judge_failed=jfail,
                )
                shape_ok, shape_detail = classify_shape_only(jrec) if isinstance(jrec, dict) else (None, "no_judge_rec")

                row = {
                    "idx": idx,
                    "split": c["split"],
                    "file_id": fid,
                    "primary_category": c["primary_category"],
                    "thingi_defects": c["thingi_defects"],
                    "transform": c["transform"],
                    "mode": mode,
                    "verdict": verdict,
                    "detail": detail,
                    "shape_ok": shape_ok,
                    "shape_detail": shape_detail,
                    "load_ms": round(load_ms, 3),
                    "elapsed_ms": round(drec["elapsed_ms"], 3) if isinstance(drec, dict) and _is_finite_number(drec.get("elapsed_ms")) else round(d_wall_ms, 3),
                    "driver_wall_ms": round(d_wall_ms, 3),
                    "judge_wall_ms": round(j_wall_ms, 3),
                    "apply_ok": drec.get("apply_ok") if isinstance(drec, dict) else None,
                    "out_is_closed_driver": drec.get("out_is_closed") if isinstance(drec, dict) else None,
                    "eff_repair_tol": drec.get("eff_repair_tol") if isinstance(drec, dict) else None,
                    "eff_min_edge": drec.get("eff_min_edge") if isinstance(drec, dict) else None,
                    "error": err_msg if err_msg else None,
                }
                if isinstance(jrec, dict):
                    row.update(jrec)
                row.update(prov)
                out_f.write(json.dumps(row, separators=(",", ":")) + "\n")
                out_f.flush()
                completed += 1
                if os.path.exists(out_g3ar):
                    os.remove(out_g3ar)

            if os.path.exists(in_g3ar):
                os.remove(in_g3ar)

            if (completed % (len(modes) * 10) == 0) or (idx == cases[-1]["idx"]):
                dt = time.perf_counter() - t_start
                print(f"[{args.split}] completed {completed}/{len(cases)*len(modes)} runs in {dt:.1f}s (last idx={idx}, id={fid})")

    print(f"Done: {completed} rows written to {out_path} in {time.perf_counter() - t_start:.1f}s")
    return 0


def wilson_ci(k, n, z=1.959963984540054):
    if n <= 0:
        return 0.0, 0.0
    p = k / n
    denom = 1.0 + (z * z) / n
    center = (p + (z * z) / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + (z * z) / (4.0 * n)) / n)) / denom
    return max(0.0, center - half), min(1.0, center + half)


def _median(vals):
    if not vals:
        return float("nan")
    s = sorted(vals)
    m = len(s)
    return s[m // 2] if m % 2 == 1 else 0.5 * (s[m // 2 - 1] + s[m // 2])


def cmd_report(args):
    rows = []
    with open(args.rows, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    if not rows:
        print("No rows found.")
        return 1

    commits = sorted({r.get("library_commit", "?") for r in rows})
    h_hashes = sorted({r.get("harness_sha256", "?")[:12] for r in rows})
    print(f"Rows: {len(rows)} | library_commit={commits} | harness_sha256={h_hashes}")
    print("Note: Sample is stratified across the 6 Thingi10K defect flags (<= 30,000 faces) and over-represents harder defects; rates apply to this stratified sample, not to an unweighted average broken Thingi10K model.")

    by_mode = {}
    for r in rows:
        by_mode.setdefault(r["mode"], []).append(r)

    verdicts_order = [
        "right", "open_unrepaired", "wrong_topology", "wrong_degenerate",
        "wrong_self_intersection", "wrong_shape", "wrong_empty",
        "refused", "timeout", "crash", "not_judged",
    ]
    print("\n| Mode | Right | 95% Wilson CI | Clean 0-SI | Hole-Tol Right | Open | W.Topo | W.Degen | W.SI | W.Shape | Bad Shape (all) | W.Empty | Ref | TO | Crash | NJ | Med ms | Max ms | Med HD | Med IoU |")
    print("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for mode in MODES:
        mrows = by_mode.get(mode, [])
        if not mrows:
            continue
        n = len(mrows)
        counts = {v: sum(1 for r in mrows if r["verdict"] == v) for v in verdicts_order}
        r_cnt = counts["right"]
        lo, hi = wilson_ci(r_cnt, n)
        clean_0si = sum(1 for r in mrows if r["verdict"] == "right" and r.get("out_exact_si_pairs", 1) == 0)
        hole_tol_right = sum(
            1 for r in mrows
            if r["verdict"] == "right"
            and _is_finite_number(r.get("hd_out_to_in_rel"))
            and r["hd_out_to_in_rel"] > HD_SYM_REL_MAX
        )
        bad_shape_all = sum(1 for r in mrows if classify_shape_only(r)[0] is False)
        times = [r["elapsed_ms"] for r in mrows if _is_finite_number(r.get("elapsed_ms"))]
        hds = [r["hd_sym_rel"] for r in mrows if r["verdict"] == "right" and _is_finite_number(r.get("hd_sym_rel"))]
        ious = [r["wn_iou"] for r in mrows if r["verdict"] == "right" and r.get("wn_iou_valid") and _is_finite_number(r.get("wn_iou"))]
        print(
            f"| `{mode}` | {r_cnt}/{n} ({100.0*r_cnt/n:.1f}%) | [{100*lo:.1f}%, {100*hi:.1f}%] | "
            f"{clean_0si}/{n} ({100.0*clean_0si/n:.1f}%) | {hole_tol_right} | "
            f"{counts['open_unrepaired']} | {counts['wrong_topology']} | {counts['wrong_degenerate']} | "
            f"{counts['wrong_self_intersection']} | {counts['wrong_shape']} | {bad_shape_all}/{n} | {counts['wrong_empty']} | "
            f"{counts['refused']} | {counts['timeout']} | {counts['crash']} | {counts['not_judged']} | "
            f"{_median(times):.1f} | {max(times) if times else 0:.1f} | "
            f"{_median(hds):.4f} | {_median(ious):.4f} |"
        )

    # Also report subset of models that actually had pre-repair defects after StandardMeshReader load
    def had_in_defect(r):
        return (
            (r.get("in_boundary_edges") or 0) > 0
            or (r.get("in_nonmanifold_edges") or 0) > 0
            or (r.get("in_bowtie_verts") or 0) > 0
            or (r.get("in_inconsistent_edges") or 0) > 0
            or (r.get("in_dup_tris") or 0) > 0
            or (r.get("in_degen_tris") or 0) > 0
            or (r.get("in_outer_inverted_components") or 0) > 0
        )

    print("\nLoaded-with-defect subset (stratified sample, excluding models already topology+degen clean after STL vertex welding):")
    for mode in MODES:
        mrows = [r for r in by_mode.get(mode, []) if had_in_defect(r)]
        if not mrows:
            continue
        r_cnt = sum(1 for r in mrows if r["verdict"] == "right")
        c0_cnt = sum(1 for r in mrows if r["verdict"] == "right" and r.get("out_exact_si_pairs", 1) == 0)
        bs_cnt = sum(1 for r in mrows if classify_shape_only(r)[0] is False)
        lo, hi = wilson_ci(r_cnt, len(mrows))
        c0_lo, c0_hi = wilson_ci(c0_cnt, len(mrows))
        print(
            f"  {mode}: right {r_cnt}/{len(mrows)} ({100.0*r_cnt/len(mrows):.1f}%, 95% CI [{100*lo:.1f}%, {100*hi:.1f}%]), "
            f"clean 0-SI {c0_cnt}/{len(mrows)} ({100.0*c0_cnt/len(mrows):.1f}%, 95% CI [{100*c0_lo:.1f}%, {100*c0_hi:.1f}%]), "
            f"bad shape (all) {bs_cnt}/{len(mrows)}"
        )

    # Slowest 5 cases overall and > 20s count
    slow_20 = [r for r in rows if _is_finite_number(r.get("elapsed_ms")) and r["elapsed_ms"] > 20000.0]
    print(f"\nRuns > 20 s: {len(slow_20)}/{len(rows)}")
    top_slow = sorted(rows, key=lambda r: r.get("elapsed_ms") or 0.0, reverse=True)[:8]
    for r in top_slow:
        print(
            f"  slow: idx={r['idx']} id={r['file_id']} mode={r['mode']} {r['elapsed_ms']:.1f} ms "
            f"verdict={r['verdict']} ({r['detail']}) in_tris={r.get('in_n_tris')} out_tris={r.get('out_n_tris')}"
        )

    # Bad-shape rows across all verdicts
    bad_shape_rows = [r for r in rows if classify_shape_only(r)[0] is False]
    print(f"\nBad-shape rows across all verdicts ({len(bad_shape_rows)}/{len(rows)}):")
    for r in bad_shape_rows[:40]:
        _, sdet = classify_shape_only(r)
        print(
            f"  idx={r['idx']} id={r['file_id']} mode={r['mode']} verdict={r['verdict']} "
            f"shape_detail={sdet} hd_in={r.get('hd_in_to_out_rel')} hd_out_oh={r.get('hd_out_to_in_outside_holes_rel')} "
            f"iou={r.get('wn_iou')} lost={r.get('lost_comp_area_frac')} inv={r.get('invented_comp_area_frac')}"
        )

    # Non-right breakdown
    non_right = [r for r in rows if r["verdict"] != "right"]
    print(f"\nNon-right rows ({len(non_right)}/{len(rows)}):")
    for r in non_right[:40]:
        print(
            f"  idx={r['idx']} id={r['file_id']} xform={r['transform']} mode={r['mode']} "
            f"verdict={r['verdict']} detail={r['detail']} in_tris={r.get('in_n_tris')} "
            f"in_bdr={r.get('in_boundary_edges')} in_degen={r.get('in_degen_tris')} "
            f"in_si={r.get('in_exact_si_pairs')} out_si={r.get('out_exact_si_pairs')} "
            f"hd={r.get('hd_sym_rel')} iou={r.get('wn_iou')} ({r.get('elapsed_ms')} ms)"
        )
    return 0


def build_parser():
    p = argparse.ArgumentParser(
        description="Independent real-data benchmark harness for gs.MeshAutoRepair (#3423, G2). "
        "Reports rates with 95%% Wilson intervals, shape fidelity, and per-model runtimes."
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    p_plan = sub.add_parser("plan", help="Create deterministic pilot (10), unseen main (100), and stress (20) case list.")
    p_plan.add_argument("--data-dir", required=True)
    p_plan.add_argument("--seed", type=int, default=SEED_AUTOREPAIR)

    p_fetch = sub.add_parser("fetch", help="Download planned Thingi10K meshes into <data-dir>/meshes.")
    p_fetch.add_argument("--data-dir", required=True)
    p_fetch.add_argument("--splits", default="pilot,main,stress")
    p_fetch.add_argument("--cache-dirs", nargs="*", default=[])

    sub.add_parser("selfcheck", help="Run C++ predicate selftest, 3/3 canary, and 21 planted judge checks.")

    p_run = sub.add_parser("run", help="Run MeshAutoRepair benchmark on a planned split.")
    p_run.add_argument("--data-dir", required=True)
    p_run.add_argument("--split", choices=["pilot", "main", "stress"], required=True)
    p_run.add_argument("--out", required=True)
    p_run.add_argument("--modes", default=",".join(MODES))
    p_run.add_argument("--driver-timeout", type=float, default=DEFAULT_DRIVER_TIMEOUT_S)
    p_run.add_argument("--judge-timeout", type=float, default=DEFAULT_JUDGE_TIMEOUT_S)
    p_run.add_argument("--resume", action="store_true")
    p_run.add_argument("--skip-canary", action="store_true")
    p_run.add_argument("--limit", type=int, default=0)

    p_rep = sub.add_parser("report", help="Summarize JSONL results with 95%% Wilson intervals and failure breakdown.")
    p_rep.add_argument("--rows", required=True)
    return p


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.cmd == "plan":
        out, n_elig, n_excl, n_cases = plan_cases(args.data_dir, args.seed)
        print(f"Planned {n_cases} cases -> {out} (eligible={n_elig}, excluded_mrb={n_excl}, seed={args.seed})")
        return 0
    if args.cmd == "fetch":
        return cmd_fetch(args)
    if args.cmd == "selfcheck":
        res = run_selfcheck()
        print(json.dumps(res, indent=2))
        return 0
    if args.cmd == "run":
        return cmd_run(args)
    if args.cmd == "report":
        return cmd_report(args)
    return 2


if __name__ == "__main__":
    sys.exit(main())
