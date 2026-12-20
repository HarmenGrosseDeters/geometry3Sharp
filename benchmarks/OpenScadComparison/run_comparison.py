#!/usr/bin/env python3
"""Black-box comparison runner: geometry3Sharp (.csg evaluator) vs OpenSCAD (Manifold & CGAL).

Uses OpenSCAD strictly as a black-box CLI tool (never reads OpenSCAD source).
Exports each model's CSG tree (.csg) and every leaf primitive mesh (.off) at the same $fn
so both sides evaluate identical leaf tessellations.
Writes JSONL and a Markdown summary table with full git SHA, OpenSCAD version, and zero local paths.
"""
import argparse
import base64
import csv
import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import time

SUPPORTED_CONTAINERS = {
    "group", "union", "difference", "intersection", "hull", "minkowski", "multmatrix",
    "linear_extrude", "rotate_extrude", "color", "render"
}
SUPPORTED_2D_CONTAINERS = {
    "group", "union", "difference", "intersection", "multmatrix", "offset", "color", "render"
}
SUPPORTED_2D_LEAVES = {"circle", "square", "polygon"}
SUPPORTED_LEAVES = {"cube", "cylinder", "sphere", "polyhedron"}


def get_git_sha(repo_root: pathlib.Path) -> str:
    r = subprocess.run(["git", "-C", str(repo_root), "rev-parse", "HEAD"], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else "unknown"


def get_openscad_version(openscad_bin: str) -> str:
    r = subprocess.run([openscad_bin, "--version"], capture_output=True, text=True)
    out = (r.stdout + "\n" + r.stderr).strip()
    return out.splitlines()[0] if out else "unknown"


def extract_leaf_calls_from_csg(csg_text: str):
    """Find pre-order 3D leaf primitive calls matching CsgEvaluator's active traversal.

    Skips subtrees marked with '*' (disable) or '%' (background). Inside linear_extrude /
    rotate_extrude, validates 2D nodes without exporting 3D leaf meshes (evaluated directly
    through Csg2dEvaluator).
    """
    leaves = []
    unsupported = []
    i = 0
    n = len(csg_text)

    def skip_ws():
        nonlocal i
        while i < n:
            if csg_text[i].isspace():
                i += 1
            elif csg_text.startswith("//", i):
                nl = csg_text.find("\n", i)
                i = n if nl == -1 else nl + 1
            elif csg_text.startswith("/*", i):
                end = csg_text.find("*/", i + 2)
                i = n if end == -1 else end + 2
            else:
                break

    def read_balanced(open_ch, close_ch):
        nonlocal i
        start = i
        depth = 0
        in_str = False
        while i < n:
            c = csg_text[i]
            if in_str:
                if c == "\\":
                    i += 2
                    continue
                if c == '"':
                    in_str = False
            else:
                if c == '"':
                    in_str = True
                elif c == open_ch:
                    depth += 1
                elif c == close_ch:
                    depth -= 1
                    if depth == 0:
                        i += 1
                        return csg_text[start:i]
            i += 1
        return csg_text[start:i]

    def parse_stmts(stop_brace: bool, skip_subtree: bool, in_2d: bool):
        nonlocal i
        while True:
            skip_ws()
            if i >= n:
                break
            if csg_text[i] == "}":
                if stop_brace:
                    i += 1
                break
            if csg_text[i] == ";":
                i += 1
                continue
            mod = ""
            if csg_text[i] in "#%*!":
                mod = csg_text[i]
                i += 1
                skip_ws()
            m = re.match(r"[A-Za-z_$][A-Za-z0-9_$]*", csg_text[i:])
            if not m:
                break
            name = m.group(0)
            i += len(name)
            skip_ws()
            if i >= n or csg_text[i] != "(":
                break
            args_src = read_balanced("(", ")")
            skip_ws()
            is_block = i < n and csg_text[i] == "{"
            child_skip = skip_subtree or mod in ("*", "%")
            if is_block:
                i += 1
                if not child_skip:
                    allowed = SUPPORTED_2D_CONTAINERS if in_2d else SUPPORTED_CONTAINERS
                    if name not in allowed:
                        unsupported.append(name)
                next_2d = in_2d or name in ("linear_extrude", "rotate_extrude")
                parse_stmts(stop_brace=True, skip_subtree=child_skip, in_2d=next_2d)
            else:
                if i < n and csg_text[i] == ";":
                    i += 1
                if not child_skip:
                    if in_2d:
                        if name not in SUPPORTED_2D_LEAVES and name not in SUPPORTED_2D_CONTAINERS:
                            unsupported.append(name)
                    else:
                        if name in SUPPORTED_LEAVES:
                            leaves.append((name, f"{name}{args_src};"))
                        elif name not in SUPPORTED_CONTAINERS:
                            unsupported.append(name)

    parse_stmts(stop_brace=False, skip_subtree=False, in_2d=False)
    return leaves, unsupported


def run_openscad(openscad_bin: str, args: list, timeout_s: int):
    t0 = time.monotonic()
    try:
        r = subprocess.run([openscad_bin, *args], capture_output=True, text=True, timeout=timeout_s)
        dt_ms = round((time.monotonic() - t0) * 1000)
        return r.returncode == 0, dt_ms, r.returncode, None
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return False, dt_ms, None, "timeout"


def fetch_github_scad(repo: str, sha: str, path: str, dst: pathlib.Path) -> bool:
    r = subprocess.run(["gh", "api", f"repos/{repo}/contents/{path}?ref={sha}"], capture_output=True, text=True)
    if r.returncode != 0:
        return False
    obj = json.loads(r.stdout)
    if obj.get("encoding") != "base64":
        return False
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(base64.b64decode(obj["content"]))
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--openscad", default="openscad", help="Path to OpenSCAD binary (black box)")
    ap.add_argument("--manifest", required=True, help="CSV manifest (GitHub manifest_50.csv or local_path,license CSV)")
    ap.add_argument("--scad-dir", help="Local directory containing .scad files (for Thingiverse/Printables runs)")
    ap.add_argument("--dll", default="benchmarks/OpenScadComparison/bin/Release/net10.0/OpenScadComparison.dll")
    ap.add_argument("--fn", type=int, default=32, help="Shared $fn passed to OpenSCAD when exporting .csg and leaf meshes")
    ap.add_argument("--timeout", type=int, default=120, help="Per-model timeout in seconds")
    ap.add_argument("--out-jsonl", required=True)
    ap.add_argument("--out-md", required=True)
    ap.add_argument("--skip-cgal", action="store_true")
    args = ap.parse_args()

    repo_root = pathlib.Path(__file__).resolve().parents[2]
    sha = get_git_sha(repo_root)
    scad_ver = get_openscad_version(args.openscad)

    rows = list(csv.DictReader(open(args.manifest, newline="", encoding="utf-8")))
    results = []

    with tempfile.TemporaryDirectory(prefix="g3_openscad_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        for idx, row in enumerate(rows, 1):
            mid = row.get("id") or f"model_{idx:02d}"
            lic = row.get("license", "unknown")
            work = tmp_dir / mid
            work.mkdir(parents=True, exist_ok=True)
            scad_file = work / "model.scad"

            if args.scad_dir and row.get("local_path"):
                src = pathlib.Path(args.scad_dir) / row["local_path"]
                if not src.exists():
                    results.append({"id": mid, "license": lic, "status": "missing_input"})
                    continue
                scad_file.write_bytes(src.read_bytes())
            else:
                if not fetch_github_scad(row["repo"], row["commit_sha"], row["path"], scad_file):
                    results.append({"id": mid, "license": lic, "status": "fetch_failed"})
                    continue

            csg_file = work / "model.csg"
            ok_csg, _, _, err_csg = run_openscad(args.openscad, ["-D", f"$fn={args.fn}", "-o", str(csg_file), str(scad_file)], args.timeout)
            if not ok_csg or not csg_file.exists():
                results.append({"id": mid, "license": lic, "status": f"csg_export_{err_csg or 'failed'}"})
                continue

            csg_text = csg_file.read_text(encoding="utf-8", errors="replace")
            leaves, pre_unsupported = extract_leaf_calls_from_csg(csg_text)

            rec = {
                "id": mid,
                "license": lic,
                "stratum": row.get("stratum", ""),
                "size_bucket": row.get("size_bucket", ""),
                "leaf_count": len(leaves),
                "pre_unsupported": sorted(set(pre_unsupported)),
            }

            if pre_unsupported:
                # Run evaluator solely to record exact unsupported counts without exporting leaf meshes.
                eval_proc = subprocess.run(
                    ["dotnet", args.dll, "--eval", str(csg_file), "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000)],
                    capture_output=True, text=True, timeout=args.timeout + 15,
                )
                try:
                    ev = json.loads(eval_proc.stdout)
                except Exception:
                    ev = {"status": "failed", "unsupported_counts": {}}
                rec["g3_status"] = ev.get("status", "unsupported")
                rec["unsupported_counts"] = ev.get("unsupported_counts", {})
                results.append(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: unsupported {rec['unsupported_counts']}", flush=True)
                continue

            # Export every leaf primitive via OpenSCAD with identical $fn -> shared tessellation.
            leaf_dir = work / "leaves"
            leaf_dir.mkdir(exist_ok=True)
            for li, (_, snippet) in enumerate(leaves):
                lscad = leaf_dir / f"leaf_{li}.scad"
                loff = leaf_dir / f"leaf_{li}.off"
                lscad.write_text(f"$fn={args.fn};\n{snippet}\n", encoding="utf-8")
                run_openscad(args.openscad, ["--backend=Manifold", "-o", str(loff), str(lscad)], args.timeout)

            ref_m = work / "ref_manifold.off"
            ok_m, t_m, _, err_m = run_openscad(args.openscad, ["--backend=Manifold", "-D", f"$fn={args.fn}", "-o", str(ref_m), str(scad_file)], args.timeout)
            rec["manifold_ok"] = ok_m
            rec["manifold_ms"] = t_m
            rec["manifold_err"] = err_m

            ref_c = work / "ref_cgal.off"
            if not args.skip_cgal:
                ok_c, t_c, _, err_c = run_openscad(args.openscad, ["--backend=CGAL", "-D", f"$fn={args.fn}", "-o", str(ref_c), str(scad_file)], args.timeout)
                rec["cgal_ok"] = ok_c
                rec["cgal_ms"] = t_c
                rec["cgal_err"] = err_c

            eval_cmd = ["dotnet", args.dll, "--eval", str(csg_file), "--leaves", str(leaf_dir), "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000)]
            g3_mesh = work / "g3.g3mesh"
            eval_cmd += ["--output", str(g3_mesh)]
            if ok_m and ref_m.exists():
                eval_cmd += ["--compare", str(ref_m)]

            eval_proc = subprocess.run(eval_cmd, capture_output=True, text=True, timeout=args.timeout + 15)
            try:
                ev = json.loads(eval_proc.stdout)
            except Exception:
                ev = {"status": "failed"}

            rec["g3_status"] = ev.get("status")
            rec["g3_clean"] = ev.get("clean")
            rec["g3_ms"] = ev.get("elapsed_ms")
            rec["g3_volume"] = ev.get("volume")
            rec["unsupported_counts"] = ev.get("unsupported_counts", {})
            cmp_m = ev.get("comparison") or {}
            rec["manifold_clean"] = cmp_m.get("ref_clean")
            rec["manifold_vol_rel_diff"] = cmp_m.get("volume_rel_diff")
            rec["manifold_hausdorff_upper"] = cmp_m.get("hausdorff_upper")

            if not args.skip_cgal and ok_c and ref_c.exists() and g3_mesh.exists():
                cp = subprocess.run(["dotnet", args.dll, "--compare", str(g3_mesh), str(ref_c)], capture_output=True, text=True, timeout=args.timeout + 15)
                try:
                    cj = json.loads(cp.stdout)
                    rec["cgal_clean"] = cj.get("ref_clean")
                    rec["cgal_vol_rel_diff"] = cj.get("volume_rel_diff")
                    rec["cgal_hausdorff_upper"] = cj.get("hausdorff_upper")
                except Exception:
                    pass

            results.append(rec)
            print(f"[{idx:02d}/{len(rows)}] {mid}: g3={rec.get('g3_status')} clean={rec.get('g3_clean')} ({rec.get('g3_ms')}ms) vs M={rec.get('manifold_ok')} ({rec.get('manifold_ms')}ms) vol_rel={rec.get('manifold_vol_rel_diff')}", flush=True)

    with open(args.out_jsonl, "w", encoding="utf-8") as f:
        for r in results:
            f.write(json.dumps({"git_sha": sha, "openscad_version": scad_ver, **r}) + "\n")

    lines = [
        f"# OpenSCAD Comparison Results",
        "",
        f"- **geometry3Sharp SHA:** `{sha}`",
        f"- **OpenSCAD version:** `{scad_ver}`",
        f"- **Shared `$fn`:** `{args.fn}`, **timeout:** `{args.timeout} s`",
        "",
        "| ID | License | Stratum | g3 status | g3 clean | M clean | C clean | Vol rel diff (M) | Hausdorff upper (M) | g3 ms | M ms | C ms | Unsupported |",
        "|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in results:
        unsup = ",".join(f"{k}:{v}" for k, v in (r.get("unsupported_counts") or {}).items()) or "—"
        lines.append(
            f"| {r['id']} | {r['license']} | {r.get('stratum','')} | {r.get('g3_status', r.get('status',''))} | "
            f"{r.get('g3_clean','—')} | {r.get('manifold_clean','—')} | {r.get('cgal_clean','—')} | "
            f"{r.get('manifold_vol_rel_diff','—')} | {r.get('manifold_hausdorff_upper','—')} | "
            f"{r.get('g3_ms','—')} | {r.get('manifold_ms','—')} | {r.get('cgal_ms','—')} | {unsup} |"
        )
    pathlib.Path(args.out_md).write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
