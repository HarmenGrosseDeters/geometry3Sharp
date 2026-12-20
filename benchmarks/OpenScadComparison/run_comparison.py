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
SUPPORTED_LEAVES = {"cube", "cylinder", "sphere", "polyhedron", "import", "mesh"}
IDENT_RE = re.compile(r"[A-Za-z_$][A-Za-z0-9_$]*")


def get_git_sha(repo_root: pathlib.Path) -> str:
    r = subprocess.run(["git", "-C", str(repo_root), "rev-parse", "HEAD"], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else "unknown"


def get_openscad_version(openscad_bin: str) -> str:
    r = subprocess.run([openscad_bin, "--version"], capture_output=True, text=True)
    out = (r.stdout + "\n" + r.stderr).strip()
    return out.splitlines()[0] if out else "unknown"


def extract_leaf_calls_from_csg(csg_text: str):
    """Find pre-order 3D leaf primitive calls matching CsgEvaluator's active traversal.

    Honors the first non-disabled/non-background '!' root modifier, skips subtrees marked
    with '*' (disable) or '%' (background), and treats linear_extrude/rotate_extrude children
    as 2D nodes (evaluated directly through Csg2dEvaluator without 3D leaf meshes).
    """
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

    def parse_stmts(stop_brace: bool):
        nonlocal i
        nodes = []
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
            m = IDENT_RE.match(csg_text, i)
            if not m:
                break
            name = m.group(0)
            i = m.end()
            skip_ws()
            if i >= n or csg_text[i] != "(":
                break
            args_src = read_balanced("(", ")")
            skip_ws()
            is_block = i < n and csg_text[i] == "{"
            children = []
            if is_block:
                i += 1
                children = parse_stmts(stop_brace=True)
            elif i < n and csg_text[i] == ";":
                i += 1
            nodes.append((mod, name, args_src, is_block, children))
        return nodes

    def find_first_root(nodes):
        for node in nodes:
            mod, name, args_src, is_block, children = node
            if mod in ("*", "%"):
                continue
            if mod == "!":
                return node
            found = find_first_root(children)
            if found is not None:
                return found
        return None

    leaves = []
    unsupported = []

    def walk(node, in_2d: bool):
        mod, name, args_src, is_block, children = node
        if mod in ("*", "%"):
            return
        if is_block:
            allowed = SUPPORTED_2D_CONTAINERS if in_2d else SUPPORTED_CONTAINERS
            if name not in allowed:
                unsupported.append(name)
            next_2d = in_2d or name in ("linear_extrude", "rotate_extrude")
            for ch in children:
                walk(ch, next_2d)
        else:
            if in_2d:
                if name not in SUPPORTED_2D_LEAVES and name not in SUPPORTED_2D_CONTAINERS:
                    unsupported.append(name)
            else:
                if name in SUPPORTED_LEAVES:
                    leaves.append((name, f"{name}{args_src};"))
                elif name not in SUPPORTED_CONTAINERS:
                    unsupported.append(name)

    roots = parse_stmts(stop_brace=False)
    root_override = find_first_root(roots)
    active_roots = [root_override] if root_override is not None else roots
    for r in active_roots:
        walk(r, in_2d=False)
    return leaves, unsupported


def run_openscad(openscad_bin: str, args: list, timeout_s: int, cwd=None):
    t0 = time.monotonic()
    try:
        r = subprocess.run([openscad_bin, *args], capture_output=True, text=True, timeout=timeout_s, cwd=cwd)
        dt_ms = round((time.monotonic() - t0) * 1000)
        return r.returncode == 0, dt_ms, r.returncode, None
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return False, dt_ms, None, "timeout"


def run_dotnet(cmd: list, timeout_s: int):
    t0 = time.monotonic()
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
        dt_ms = round((time.monotonic() - t0) * 1000)
        return r.returncode, r.stdout, dt_ms, None
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return None, "", dt_ms, "timeout"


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


def run_canary_check(dll: str, timeout_s: int):
    rc, stdout, wall_ms, err = run_dotnet(["dotnet", dll, "--canary"], timeout_s)
    passed = err is None and rc == 0 and "CANARY OVERALL: PASS" in stdout
    return {
        "kind": "canary",
        "id": "canary",
        "canary_ok": passed,
        "canary_returncode": rc,
        "canary_wall_ms": wall_ms,
        "canary_error": err or (None if passed else "canary_failed"),
        "canary_summary": stdout.strip(),
    }


def write_outputs(out_jsonl: str, out_md: str, sha: str, scad_ver: str, fn: int, timeout_s: int, canary: dict, results: list):
    with open(out_jsonl, "w", encoding="utf-8") as f:
        f.write(json.dumps({"git_sha": sha, "openscad_version": scad_ver, **canary}) + "\n")
        for r in results:
            f.write(json.dumps({"git_sha": sha, "openscad_version": scad_ver, **r}) + "\n")

    canary_status = "PASS" if canary["canary_ok"] else f"FAIL ({canary.get('canary_error')}, rc={canary.get('canary_returncode')})"
    lines = [
        f"# OpenSCAD Comparison Results",
        "",
        f"- **geometry3Sharp SHA:** `{sha}`",
        f"- **OpenSCAD version:** `{scad_ver}`",
        f"- **Shared `$fn`:** `{fn}`, **timeout:** `{timeout_s} s`",
        f"- **Canary:** **{canary_status}** (`{canary['canary_wall_ms']} ms` wall)",
        f"- **Timing boundaries:** `M ms` / `C ms` measure full OpenSCAD subprocess wall time (startup, `.scad` parse, evaluate, `.off` write); `g3 eval ms` measures in-process `Evaluate()` (including `leaf_i.off` reads, excluding `.NET` startup, `.csg` parse, and output/compare); `g3 wall ms` measures full `dotnet` subprocess wall time.",
        "",
        "## Canary Output",
        "",
        "```text",
        canary["canary_summary"] or "(no output)",
        "```",
        "",
        "| ID | License | Stratum | g3 status | g3 clean | M clean | C clean | Vol rel diff (M) | Hausdorff upper (M) | H conv | g3 eval ms | g3 wall ms | M ms | C ms | Unsupported |",
        "|---|---|---|---|---:|---:|---:|---:|---:|:---:|---:|---:|---:|---:|---|",
    ]
    for r in results:
        unsup = ",".join(f"{k}:{v}" for k, v in (r.get("unsupported_counts") or {}).items()) or "—"
        lines.append(
            f"| {r['id']} | {r['license']} | {r.get('stratum','')} | {r.get('g3_status', r.get('status',''))} | "
            f"{r.get('g3_clean','—')} | {r.get('manifold_clean','—')} | {r.get('cgal_clean','—')} | "
            f"{r.get('manifold_vol_rel_diff','—')} | {r.get('manifold_hausdorff_upper','—')} | "
            f"{r.get('manifold_hausdorff_converged','—')} | {r.get('g3_ms','—')} | {r.get('g3_wall_ms','—')} | "
            f"{r.get('manifold_ms','—')} | {r.get('cgal_ms','—')} | {unsup} |"
        )
    pathlib.Path(out_md).write_text("\n".join(lines) + "\n", encoding="utf-8")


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

    canary = run_canary_check(args.dll, args.timeout + 15)
    print(f"[canary] ok={canary['canary_ok']} rc={canary['canary_returncode']} ({canary['canary_wall_ms']}ms)", flush=True)
    if not canary["canary_ok"]:
        write_outputs(args.out_jsonl, args.out_md, sha, scad_ver, args.fn, args.timeout, canary, [])
        print("Canary failed; aborting comparison run.", file=sys.stderr, flush=True)
        sys.exit(1)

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
                _, stdout, g3_wall_ms, err = run_dotnet(
                    ["dotnet", args.dll, "--eval", str(csg_file), "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000)],
                    args.timeout + 15,
                )
                rec["g3_wall_ms"] = g3_wall_ms
                if err == "timeout":
                    ev = {"status": "cancelled", "unsupported_counts": {}}
                else:
                    try:
                        ev = json.loads(stdout)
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
            missing_leaves = []
            for li, (lname, snippet) in enumerate(leaves):
                lscad = leaf_dir / f"leaf_{li}.scad"
                loff = leaf_dir / f"leaf_{li}.off"
                lscad.write_text(f"$fn={args.fn};\n{snippet}\n", encoding="utf-8")
                ok_leaf, _, _, err_leaf = run_openscad(
                    args.openscad, ["--backend=Manifold", "-o", str(loff), str(lscad)], args.timeout, cwd=str(work)
                )
                if not ok_leaf or not loff.exists():
                    missing_leaves.append({"index": li, "name": lname, "error": err_leaf or "export_failed"})
            rec["missing_leaves"] = len(missing_leaves)
            if missing_leaves:
                rec["g3_status"] = "leaf_export_failed"
                rec["missing_leaf_details"] = missing_leaves
                results.append(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: leaf_export_failed ({len(missing_leaves)}/{len(leaves)})", flush=True)
                continue

            ref_m = work / "ref_manifold.off"
            ok_m, t_m, _, err_m = run_openscad(args.openscad, ["--backend=Manifold", "-D", f"$fn={args.fn}", "-o", str(ref_m), str(scad_file)], args.timeout)
            rec["manifold_ok"] = ok_m
            rec["manifold_ms"] = t_m
            rec["manifold_err"] = err_m

            ref_c = work / "ref_cgal.off"
            ok_c = False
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

            _, stdout, g3_wall_ms, err_eval = run_dotnet(eval_cmd, args.timeout + 15)
            rec["g3_wall_ms"] = g3_wall_ms
            if err_eval == "timeout":
                ev = {"status": "cancelled"}
            else:
                try:
                    ev = json.loads(stdout)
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
            rec["manifold_hausdorff_converged"] = cmp_m.get("hausdorff_converged")

            if not args.skip_cgal and ok_c and ref_c.exists() and g3_mesh.exists():
                _, cp_out, _, err_cp = run_dotnet(["dotnet", args.dll, "--compare", str(g3_mesh), str(ref_c)], args.timeout + 15)
                if err_cp == "timeout":
                    rec["cgal_compare_err"] = "timeout"
                else:
                    try:
                        cj = json.loads(cp_out)
                        rec["cgal_clean"] = cj.get("ref_clean")
                        rec["cgal_vol_rel_diff"] = cj.get("volume_rel_diff")
                        rec["cgal_hausdorff_upper"] = cj.get("hausdorff_upper")
                        rec["cgal_hausdorff_converged"] = cj.get("hausdorff_converged")
                    except Exception:
                        rec["cgal_compare_err"] = "parse_error"

            results.append(rec)
            print(f"[{idx:02d}/{len(rows)}] {mid}: g3={rec.get('g3_status')} clean={rec.get('g3_clean')} ({rec.get('g3_ms')}ms eval / {rec.get('g3_wall_ms')}ms wall) vs M={rec.get('manifold_ok')} ({rec.get('manifold_ms')}ms) vol_rel={rec.get('manifold_vol_rel_diff')}", flush=True)

    write_outputs(args.out_jsonl, args.out_md, sha, scad_ver, args.fn, args.timeout, canary, results)


if __name__ == "__main__":
    main()
