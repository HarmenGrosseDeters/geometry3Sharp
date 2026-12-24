#!/usr/bin/env python3
"""Black-box comparison runner: geometry3Sharp (.csg evaluator) vs OpenSCAD (Manifold & CGAL).

Uses OpenSCAD strictly as a black-box CLI tool (never reads OpenSCAD source).
Exports each model's CSG tree (.csg) and every leaf primitive mesh (.off) at the same $fn
so both sides evaluate identical leaf tessellations.
Writes JSONL incrementally and a Markdown summary table with full git SHA, OpenSCAD version,
hypothesis summary, wasted-time share, and zero local paths.
"""
import argparse
import base64
import csv
import hashlib
import json
import math
import os
import pathlib
import re
import statistics
import subprocess
import sys
import tempfile
import time
import urllib.parse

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
MAX_CSG_BYTES = 16 * 1024 * 1024  # Matches Program.MaxCsgFileBytes
MAX_CSG_DEPTH = 512               # Matches CsgParser.MaxDepth

# Pinned library aliases whose repos and commit SHAs already appear in manifest_50.csv.
PINNED_LIB_ALIASES = {
    "BOSL": ("revarbat/BOSL", "4ce427a8a38786e5f74b728c1e33d9fe7d4904d2"),
    "BOSL2": ("BelfrySCAD/BOSL2", "e3d33174a6c971cccd78fd3d7913c18387b89a43"),
    "Round-Anything-1.0.4": ("Irev-Dev/Round-Anything", "061fef7c429628808e847696bb345a9b0ec6e279"),
}
INC_RE = re.compile(r'(?:^|;)\s*(?:include|use)\s*<([^>]+)>', re.M)
COMMENT_OR_STR_RE = re.compile(r'("(?:\\.|[^"\\])*")|//[^\n]*|/\*.*?\*/', re.S)


def get_git_sha(repo_root: pathlib.Path) -> str:
    r = subprocess.run(["git", "-C", str(repo_root), "rev-parse", "HEAD"], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else "unknown"


def get_openscad_version(openscad_bin: str) -> str:
    r = subprocess.run([openscad_bin, "--version"], capture_output=True, text=True)
    out = (r.stdout + "\n" + r.stderr).strip()
    return out.splitlines()[0] if out else "unknown"


def is_finite_nonneg(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v >= 0.0


def expand_sanitize_roots(roots) -> list:
    expanded = []
    seen = set()
    for label, p in roots:
        if not p:
            continue
        raw = str(p)
        for cand in (os.path.abspath(raw), str(pathlib.Path(raw).resolve())):
            norm = cand.rstrip(os.sep)
            if len(norm) >= 2 and (label, norm) not in seen:
                seen.add((label, norm))
                expanded.append((label, norm))
    expanded.sort(key=lambda item: len(item[1]), reverse=True)
    return expanded


def sanitize_text(text: str, roots=(), max_len: int = 400) -> str:
    if not text:
        return ""
    out = text
    for label, norm in expand_sanitize_roots(roots):
        out = out.replace(norm, label)
    home = os.environ.get("HOME", "")
    if home:
        for _, norm in expand_sanitize_roots([("<home>", home)]):
            out = out.replace(norm, "<home>")
    out = " ".join(out.split())
    if len(out) > max_len:
        out = out[:max_len - 3] + "..."
    return out


def select_rows(rows: list, ids_arg: str = "", max_models: int = 0) -> list:
    selected = list(rows)
    if ids_arg is not None and ids_arg != "":
        want = [x.strip() for x in ids_arg.replace(" ", ",").split(",") if x.strip()]
        if not want:
            raise ValueError("ids argument contained no valid model IDs")
        dups = sorted({x for x in want if want.count(x) > 1})
        if dups:
            raise ValueError(f"Duplicate model id(s): {', '.join(dups)}")
        by_id = {r.get("id"): r for r in selected}
        missing = [x for x in want if x not in by_id]
        if missing:
            raise ValueError(f"Unknown model id(s): {', '.join(missing)}")
        selected = [by_id[x] for x in want]
    if max_models and max_models > 0:
        selected = selected[:max_models]
    if not selected:
        raise ValueError("No models selected")
    return selected


def build_leaf_openscad_args(openscad_fn: int, loff: pathlib.Path, lscad: pathlib.Path) -> list:
    # Always pass -D $fn=... so explicit $fn inside a snippet cannot diverge from the full render.
    return ["--backend=Manifold", "-D", f"$fn={openscad_fn}", "-o", str(loff), str(lscad)]


def find_includes(scad_text: str) -> list:
    # Strip // and /* ... */ comments while keeping double-quoted string literals intact.
    stripped = COMMENT_OR_STR_RE.sub(lambda m: m.group(1) if m.group(1) is not None else "", scad_text)
    return INC_RE.findall(stripped)


def extract_leaf_calls_from_csg(csg_text: str):
    """Find pre-order 3D leaf primitive calls matching CsgEvaluator's active traversal.

    Honors the first non-disabled/non-background '!' root modifier, skips subtrees marked
    with '*' (disable) or '%' (background), and treats linear_extrude/rotate_extrude children
    as 2D nodes (evaluated directly through Csg2dEvaluator without 3D leaf meshes).
    Raises ValueError on malformed syntax or nesting deeper than MAX_CSG_DEPTH.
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
                if end == -1:
                    raise ValueError("unterminated block comment in .csg")
                i = end + 2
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
                elif csg_text.startswith("//", i):
                    nl = csg_text.find("\n", i)
                    i = n if nl == -1 else nl + 1
                    continue
                elif csg_text.startswith("/*", i):
                    end = csg_text.find("*/", i + 2)
                    if end == -1:
                        raise ValueError("unterminated block comment in .csg args")
                    i = end + 2
                    continue
                elif c == open_ch:
                    depth += 1
                elif c == close_ch:
                    depth -= 1
                    if depth == 0:
                        i += 1
                        return csg_text[start:i]
            i += 1
        raise ValueError(f"unbalanced '{open_ch}'/'{close_ch}' in .csg args")

    def parse_stmts(stop_brace: bool, depth: int):
        nonlocal i
        if depth > MAX_CSG_DEPTH:
            raise ValueError(f".csg nesting depth exceeds limit {MAX_CSG_DEPTH}")
        nodes = []
        while True:
            skip_ws()
            if i >= n:
                if stop_brace:
                    raise ValueError("unterminated '{' block in .csg")
                break
            if csg_text[i] == "}":
                if not stop_brace:
                    raise ValueError("unexpected '}' in .csg")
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
                raise ValueError(f"unexpected token in .csg near offset {i}")
            name = m.group(0)
            i = m.end()
            skip_ws()
            if i >= n or csg_text[i] != "(":
                raise ValueError(f"expected '(' after '{name}' in .csg near offset {i}")
            args_src = read_balanced("(", ")")
            skip_ws()
            is_block = i < n and csg_text[i] == "{"
            children = []
            if is_block:
                i += 1
                children = parse_stmts(stop_brace=True, depth=depth + 1)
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

    roots = parse_stmts(stop_brace=False, depth=0)
    root_override = find_first_root(roots)
    active_roots = [root_override] if root_override is not None else roots
    for r in active_roots:
        walk(r, in_2d=False)
    return leaves, unsupported


def run_openscad(openscad_bin: str, args: list, timeout_s: float, cwd=None, env=None, sanitize_roots=()):
    t0 = time.monotonic()
    eff_timeout = max(1.0, float(timeout_s))
    try:
        r = subprocess.run([openscad_bin, *args], capture_output=True, text=True, timeout=eff_timeout, cwd=cwd, env=env)
        dt_ms = round((time.monotonic() - t0) * 1000)
        stderr = sanitize_text((r.stderr or "") + ("\n" + r.stdout if r.returncode != 0 else ""), sanitize_roots)
        return r.returncode == 0, dt_ms, r.returncode, None, stderr
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return False, dt_ms, None, "timeout", ""


def run_dotnet(cmd: list, timeout_s: float, sanitize_roots=()):
    t0 = time.monotonic()
    eff_timeout = max(1.0, float(timeout_s))
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=eff_timeout)
        dt_ms = round((time.monotonic() - t0) * 1000)
        stderr = sanitize_text(r.stderr or "", sanitize_roots)
        return r.returncode, r.stdout, dt_ms, None, stderr
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return None, "", dt_ms, "timeout", ""


def fetch_github_scad(repo: str, sha: str, path: str, dst: pathlib.Path, timeout_s: int = 30) -> bool:
    qpath = urllib.parse.quote(path, safe="/")
    try:
        r = subprocess.run(
            ["gh", "api", f"repos/{repo}/contents/{qpath}?ref={sha}"],
            capture_output=True, text=True, timeout=timeout_s,
        )
        if r.returncode != 0:
            return False
        obj = json.loads(r.stdout)
        if obj.get("encoding") != "base64":
            return False
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(base64.b64decode(obj["content"]))
        return True
    except (subprocess.TimeoutExpired, ValueError, KeyError, OSError):
        return False


def repo_cache_key(repo: str, sha: str) -> str:
    h = hashlib.sha256(f"{repo}@{sha}".encode("utf-8")).hexdigest()[:16]
    safe = re.sub(r"[^A-Za-z0-9._-]", "_", repo)[:48]
    return f"{safe}__{h}"


def ensure_repo_checkout(repo: str, sha: str, cache_dir: pathlib.Path) -> pathlib.Path:
    dst = cache_dir / repo_cache_key(repo, sha)
    marker = dst / ".g3_checked_out"
    if marker.exists() and marker.read_text(encoding="utf-8").strip() == sha:
        return dst
    dst.mkdir(parents=True, exist_ok=True)
    url = f"https://github.com/{repo}.git"
    if not (dst / ".git").exists():
        subprocess.run(["git", "-C", str(dst), "init", "-q"], check=True, capture_output=True, text=True)
    remotes = subprocess.run(["git", "-C", str(dst), "remote"], capture_output=True, text=True, check=True).stdout.splitlines()
    if "origin" not in remotes:
        subprocess.run(["git", "-C", str(dst), "remote", "add", "origin", url], check=True, capture_output=True, text=True)
    else:
        subprocess.run(["git", "-C", str(dst), "remote", "set-url", "origin", url], check=True, capture_output=True, text=True)
    r = subprocess.run(["git", "-C", str(dst), "fetch", "-q", "--depth", "1", "origin", sha], capture_output=True, text=True, timeout=120)
    if r.returncode != 0:
        raise RuntimeError(f"git fetch failed for {repo}@{sha[:12]}: {r.stderr.strip()[:200]}")
    subprocess.run(["git", "-C", str(dst), "checkout", "-q", "--detach", "FETCH_HEAD"], check=True, capture_output=True, text=True)
    marker.write_text(sha + "\n", encoding="utf-8")
    return dst


def build_openscad_env(scad_text: str, repo_root: pathlib.Path, cache_dir: pathlib.Path, lib_dir: pathlib.Path) -> dict:
    paths = [str(repo_root)]
    libs_sub = repo_root / "libraries"
    if libs_sub.is_dir():
        paths.append(str(libs_sub))
    need_alias_dir = False
    for inc in find_includes(scad_text):
        top = inc.split("/", 1)[0]
        if top in PINNED_LIB_ALIASES:
            repo, sha = PINNED_LIB_ALIASES[top]
            target = ensure_repo_checkout(repo, sha, cache_dir)
            lib_dir.mkdir(parents=True, exist_ok=True)
            link = lib_dir / top
            if not link.exists() and not link.is_symlink():
                link.symlink_to(target)
            need_alias_dir = True
    if need_alias_dir:
        paths.append(str(lib_dir))
    env = dict(os.environ)
    existing = env.get("OPENSCADPATH", "")
    if existing:
        paths.append(existing)
    env["OPENSCADPATH"] = os.pathsep.join(paths)
    return env


def run_canary_check(dll: str, timeout_s: int, sanitize_roots=()):
    rc, stdout, wall_ms, err, stderr = run_dotnet(["dotnet", dll, "--canary"], timeout_s, sanitize_roots)
    passed = err is None and rc == 0 and "CANARY OVERALL: PASS" in stdout
    return {
        "kind": "canary",
        "id": "canary",
        "canary_ok": passed,
        "canary_returncode": rc,
        "canary_wall_ms": wall_ms,
        "canary_error": err or (None if passed else "canary_failed"),
        "canary_summary": sanitize_text(stdout.strip(), sanitize_roots, max_len=4000) if not passed else stdout.strip(),
        "canary_stderr": stderr,
    }


def ratio_or_none(num, den):
    if not is_finite_nonneg(num) or not is_finite_nonneg(den) or den <= 0:
        return None
    return round(num / den, 3)


def compute_summary(results: list) -> dict:
    status_counts = {}
    for r in results:
        st = r.get("g3_status") or r.get("status") or "unknown"
        status_counts[st] = status_counts.get(st, 0) + 1

    ok_rows = [r for r in results if r.get("g3_status") == "ok"]
    m_cmp_rows = [r for r in ok_rows if r.get("manifold_ok")]
    g3_clean_ok = sum(1 for r in ok_rows if r.get("g3_clean") is True)
    m_clean = sum(1 for r in m_cmp_rows if r.get("manifold_clean") is True)
    c_cmp_rows = [r for r in ok_rows if r.get("cgal_ok")]
    c_clean = sum(1 for r in c_cmp_rows if r.get("cgal_clean") is True)

    vol_diffs = [r["manifold_vol_rel_diff"] for r in m_cmp_rows if is_finite_nonneg(r.get("manifold_vol_rel_diff"))]
    vol_pass = sum(1 for v in vol_diffs if v <= 1e-6)
    h_uppers = [r["manifold_hausdorff_upper"] for r in m_cmp_rows if is_finite_nonneg(r.get("manifold_hausdorff_upper"))]
    eval_ratios = [r["time_ratio_eval"] for r in m_cmp_rows if is_finite_nonneg(r.get("time_ratio_eval"))]
    wall_ratios = [r["time_ratio_wall"] for r in m_cmp_rows if is_finite_nonneg(r.get("time_ratio_wall"))]
    slow_eval = sum(1 for x in eval_ratios if x > 4.0)
    slow_wall = sum(1 for x in wall_ratios if x > 4.0)

    total_ms = 0.0
    wasted_ms = 0.0
    for r in results:
        st = r.get("g3_status") or r.get("status") or "unknown"
        model_failed = st not in ("ok", "unsupported", "empty")
        for k in ("csg_ms", "leaf_export_ms", "g3_wall_ms", "manifold_ms", "cgal_ms"):
            v = r.get(k)
            if is_finite_nonneg(v):
                total_ms += v
                if model_failed:
                    wasted_ms += v
                elif k == "manifold_ms" and r.get("manifold_ok") is False:
                    wasted_ms += v
                elif k == "cgal_ms" and r.get("cgal_ok") is False:
                    wasted_ms += v
    wasted_pct = round(100.0 * wasted_ms / total_ms, 1) if total_ms > 0 else 0.0

    return {
        "total": len(results),
        "status_counts": dict(sorted(status_counts.items())),
        "ok_count": len(ok_rows),
        "m_cmp_count": len(m_cmp_rows),
        "c_cmp_count": len(c_cmp_rows),
        "g3_clean_ok": g3_clean_ok,
        "manifold_clean": m_clean,
        "cgal_clean": c_clean,
        "vol_compared": len(vol_diffs),
        "vol_pass_1e6": vol_pass,
        "vol_median": statistics.median(vol_diffs) if vol_diffs else None,
        "vol_max": max(vol_diffs) if vol_diffs else None,
        "h_median": statistics.median(h_uppers) if h_uppers else None,
        "h_max": max(h_uppers) if h_uppers else None,
        "eval_ratio_median": statistics.median(eval_ratios) if eval_ratios else None,
        "eval_ratio_max": max(eval_ratios) if eval_ratios else None,
        "eval_slow_gt4x": slow_eval,
        "wall_ratio_median": statistics.median(wall_ratios) if wall_ratios else None,
        "wall_ratio_max": max(wall_ratios) if wall_ratios else None,
        "wall_slow_gt4x": slow_wall,
        "total_ms": round(total_ms),
        "wasted_ms": round(wasted_ms),
        "wasted_pct": wasted_pct,
    }


def fmt_num(v, fmt="g"):
    if v is None:
        return "—"
    if isinstance(v, bool):
        return "yes" if v else "NO"
    if isinstance(v, float):
        return f"{v:{fmt}}" if math.isfinite(v) else "—"
    return str(v)


def write_markdown(out_md: str, sha: str, scad_ver: str, fn: int, timeout_s: int, canary: dict, results: list):
    canary_status = "PASS" if canary.get("canary_ok") else f"FAIL ({canary.get('canary_error')}, rc={canary.get('canary_returncode')})"
    s = compute_summary(results)
    lines = [
        "# OpenSCAD Comparison Results",
        "",
        f"- **geometry3Sharp SHA:** `{sha}`",
        f"- **OpenSCAD version:** `{scad_ver}`",
        f"- **Shared `$fn`:** `{fn}`, **timeout:** `{timeout_s} s`",
        f"- **Canary:** **{canary_status}** (`{canary.get('canary_wall_ms')} ms` wall)",
        f"- **Models:** `{s['total']}` — statuses: " + (", ".join(f"`{k}={v}`" for k, v in s["status_counts"].items()) or "none"),
        f"- **Clean (among `ok`):** g3 `{s['g3_clean_ok']}/{s['ok_count']}`, Manifold `{s['manifold_clean']}/{s['m_cmp_count']}`, CGAL `{s['cgal_clean']}/{s['c_cmp_count']}`",
        f"- **Volume rel diff vs Manifold:** `<= 1e-6`: `{s['vol_pass_1e6']}/{s['vol_compared']}`, median `{fmt_num(s['vol_median'], '.3e')}`, max `{fmt_num(s['vol_max'], '.3e')}`",
        f"- **Hausdorff upper vs Manifold:** median `{fmt_num(s['h_median'], '.3e')}`, max `{fmt_num(s['h_max'], '.3e')}`",
        f"- **Time ratio vs Manifold (`> 4x`):** eval median `{fmt_num(s['eval_ratio_median'], '.2f')}x` (max `{fmt_num(s['eval_ratio_max'], '.2f')}x`, `>4x`: `{s['eval_slow_gt4x']}`); wall median `{fmt_num(s['wall_ratio_median'], '.2f')}x` (max `{fmt_num(s['wall_ratio_max'], '.2f')}x`, `>4x`: `{s['wall_slow_gt4x']}`)",
        f"- **Time without a result (Rule 10):** `{s['wasted_ms']} / {s['total_ms']} ms` (`{s['wasted_pct']}%`)",
        "- **Timing boundaries:** `M ms` / `C ms` measure full OpenSCAD subprocess wall time (startup, `.scad` parse, evaluate, `.off` write); `g3 eval ms` measures in-process `Evaluate()` (including `leaf_i.off` reads, excluding `.NET` startup, `.csg` parse, and output/compare); `g3 wall ms` measures full `dotnet` subprocess wall time.",
        "",
        "## Canary Output",
        "",
        "```text",
        (canary.get("canary_summary") or "(no output)").replace("```", "` ` `"),
        "```",
        "",
        "| ID | License | Stratum | Status | g3 clean | M clean | C clean | Vol rel diff (M) | Hausdorff (M) | H conv | g3 eval ms | g3 wall ms | M ms | C ms | eval/M | Unsupported |",
        "|---|---|---|---|---:|---:|---:|---:|---:|:---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in results:
        unsup = ",".join(f"{k}:{v}" for k, v in (r.get("unsupported_counts") or {}).items()) or "—"
        lines.append(
            f"| {r['id']} | {r.get('license','')} | {r.get('stratum','')} | {r.get('g3_status', r.get('status',''))} | "
            f"{fmt_num(r.get('g3_clean'))} | {fmt_num(r.get('manifold_clean'))} | {fmt_num(r.get('cgal_clean'))} | "
            f"{fmt_num(r.get('manifold_vol_rel_diff'), '.3e')} | {fmt_num(r.get('manifold_hausdorff_upper'), '.3e')} | "
            f"{fmt_num(r.get('manifold_hausdorff_converged'))} | {fmt_num(r.get('g3_ms'))} | {fmt_num(r.get('g3_wall_ms'))} | "
            f"{fmt_num(r.get('manifold_ms'))} | {fmt_num(r.get('cgal_ms'))} | {fmt_num(r.get('time_ratio_eval'), '.2f')} | {unsup} |"
        )
    pathlib.Path(out_md).write_text("\n".join(lines) + "\n", encoding="utf-8")


def append_jsonl(out_jsonl: str, obj: dict):
    with open(out_jsonl, "a", encoding="utf-8") as f:
        f.write(json.dumps(obj) + "\n")
        f.flush()


def load_existing_jsonl(out_jsonl: str):
    p = pathlib.Path(out_jsonl)
    if not p.exists():
        return None, []
    canary = None
    results = []
    for line in p.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        obj = json.loads(line)
        if obj.get("kind") == "canary":
            canary = obj
        else:
            results.append(obj)
    return canary, results


def validate_resume_state(canary: dict, prev_results: list, sha: str, scad_ver: str, fn: int, timeout_s: int):
    checks = (
        ("git_sha", sha),
        ("openscad_version", scad_ver),
        ("fn", fn),
        ("timeout_s", timeout_s),
    )
    if canary is not None:
        if not canary.get("canary_ok"):
            raise ValueError("Cannot --resume from a JSONL whose canary failed; rerun without --resume.")
        for key, expected in checks:
            if key in canary and canary[key] != expected:
                raise ValueError(f"--resume metadata mismatch for {key}: existing={canary[key]!r}, current={expected!r}")
    seen_ids = set()
    for r in prev_results:
        rid = r.get("id")
        if rid:
            if rid in seen_ids:
                raise ValueError(f"--resume JSONL contains duplicate model id {rid!r}")
            seen_ids.add(rid)
        for key, expected in checks:
            if key in r and r[key] != expected:
                raise ValueError(f"--resume row {rid} mismatch for {key}: existing={r[key]!r}, current={expected!r}")


def write_outputs(out_jsonl: str, out_md: str, sha: str, scad_ver: str, fn: int, timeout_s: int, canary: dict, results: list):
    meta = {"git_sha": sha, "openscad_version": scad_ver, "fn": fn, "timeout_s": timeout_s}
    with open(out_jsonl, "w", encoding="utf-8") as f:
        f.write(json.dumps({**meta, **canary}) + "\n")
        for r in results:
            f.write(json.dumps({**meta, **r}) + "\n")
    write_markdown(out_md, sha, scad_ver, fn, timeout_s, canary, results)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--openscad", default="openscad", help="Path to OpenSCAD binary (black box)")
    ap.add_argument("--manifest", required=True, help="CSV manifest (GitHub manifest_50.csv or local_path,license CSV)")
    ap.add_argument("--scad-dir", help="Local directory containing .scad files (for Thingiverse/Printables runs)")
    ap.add_argument("--repo-cache", help="Optional directory to cache shallow GitHub repo checkouts (never committed)")
    ap.add_argument("--dll", default="benchmarks/OpenScadComparison/bin/Release/net10.0/OpenScadComparison.dll")
    ap.add_argument("--fn", type=int, default=32, help="Shared $fn passed to OpenSCAD via -D $fn=... for all exports")
    ap.add_argument("--timeout", type=int, default=120, help="Per-model timeout in seconds")
    ap.add_argument("--ids", default="", help="Comma-separated model IDs to run (e.g. pilot of 5)")
    ap.add_argument("--max-models", type=int, default=0, help="Run at most N models (0 = all)")
    ap.add_argument("--resume", action="store_true", help="Resume from existing --out-jsonl, skipping completed IDs")
    ap.add_argument("--out-jsonl", required=True)
    ap.add_argument("--out-md", required=True)
    ap.add_argument("--skip-cgal", action="store_true")
    args = ap.parse_args()

    repo_root = pathlib.Path(__file__).resolve().parents[2]
    sha = get_git_sha(repo_root)
    scad_ver = get_openscad_version(args.openscad)

    all_rows = list(csv.DictReader(open(args.manifest, newline="", encoding="utf-8")))
    rows = select_rows(all_rows, args.ids, args.max_models)

    meta = {"git_sha": sha, "openscad_version": scad_ver, "fn": args.fn, "timeout_s": args.timeout}
    results = []
    done_ids = set()
    canary = None
    if args.resume:
        canary, prev = load_existing_jsonl(args.out_jsonl)
        validate_resume_state(canary, prev, sha, scad_ver, args.fn, args.timeout)
        results.extend(prev)
        done_ids = {r.get("id") for r in prev if r.get("id")}

    sanitize_roots = [("<repo>", repo_root)]

    if canary is None:
        canary = run_canary_check(args.dll, args.timeout + 15, sanitize_roots)
        print(f"[canary] ok={canary['canary_ok']} rc={canary['canary_returncode']} ({canary['canary_wall_ms']}ms)", flush=True)
        pathlib.Path(args.out_jsonl).parent.mkdir(parents=True, exist_ok=True)
        pathlib.Path(args.out_md).parent.mkdir(parents=True, exist_ok=True)
        with open(args.out_jsonl, "w", encoding="utf-8") as f:
            f.write(json.dumps({**meta, **canary}) + "\n")
        write_markdown(args.out_md, sha, scad_ver, args.fn, args.timeout, canary, results)
        if not canary["canary_ok"]:
            print("Canary failed; aborting comparison run.", file=sys.stderr, flush=True)
            sys.exit(1)

    with tempfile.TemporaryDirectory(prefix="g3_openscad_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        cache_dir = pathlib.Path(args.repo_cache).resolve() if args.repo_cache else (tmp_dir / "repos")
        cache_dir.mkdir(parents=True, exist_ok=True)
        lib_dir = tmp_dir / "openscad_libs"
        sanitize_roots = [("<tmp>", tmp_dir), ("<cache>", cache_dir), ("<repo>", repo_root)]

        def record_and_flush(rec: dict):
            results.append(rec)
            append_jsonl(args.out_jsonl, {**meta, **rec})
            write_markdown(args.out_md, sha, scad_ver, args.fn, args.timeout, canary, results)

        for idx, row in enumerate(rows, 1):
            mid = row.get("id") or f"model_{idx:02d}"
            if mid in done_ids:
                print(f"[{idx:02d}/{len(rows)}] {mid}: skipped (already in --out-jsonl)", flush=True)
                continue
            lic = row.get("license", "unknown")
            work = tmp_dir / mid
            work.mkdir(parents=True, exist_ok=True)
            rec = {
                "id": mid,
                "license": lic,
                "stratum": row.get("stratum", ""),
                "size_bucket": row.get("size_bucket", ""),
            }
            scad_env = dict(os.environ)

            if args.scad_dir and row.get("local_path"):
                src = pathlib.Path(args.scad_dir) / row["local_path"]
                if not src.exists():
                    rec["g3_status"] = "missing_input"
                    record_and_flush(rec)
                    continue
                scad_file = src
                scad_cwd = str(src.parent)
            else:
                try:
                    checked_out = ensure_repo_checkout(row["repo"], row["commit_sha"], cache_dir)
                    scad_file = checked_out / row["path"]
                    if not scad_file.exists():
                        rec["g3_status"] = "missing_input"
                        record_and_flush(rec)
                        continue
                    scad_text = scad_file.read_text(encoding="utf-8", errors="replace")
                    scad_env = build_openscad_env(scad_text, checked_out, cache_dir, lib_dir)
                    scad_cwd = str(scad_file.parent)
                except Exception as ex:
                    fallback = work / "model.scad"
                    if not fetch_github_scad(row["repo"], row["commit_sha"], row["path"], fallback):
                        rec["g3_status"] = "fetch_failed"
                        rec["fetch_err"] = sanitize_text(str(ex), sanitize_roots)
                        record_and_flush(rec)
                        print(f"[{idx:02d}/{len(rows)}] {mid}: fetch_failed", flush=True)
                        continue
                    scad_file = fallback
                    scad_cwd = str(work)

            csg_file = work / "model.csg"
            ok_csg, t_csg, rc_csg, err_csg, stderr_csg = run_openscad(
                args.openscad, ["-D", f"$fn={args.fn}", "-o", str(csg_file), str(scad_file)],
                args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
            )
            rec["csg_ms"] = t_csg
            if not ok_csg or not csg_file.exists():
                rec["g3_status"] = f"csg_export_{err_csg or 'failed'}"
                rec["csg_rc"] = rc_csg
                rec["openscad_stderr"] = stderr_csg
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: {rec['g3_status']} ({stderr_csg[:120]})", flush=True)
                continue

            csg_size = csg_file.stat().st_size
            rec["csg_bytes"] = csg_size
            if stderr_csg:
                rec["openscad_stderr"] = stderr_csg
            if csg_size > MAX_CSG_BYTES:
                rec["g3_status"] = "csg_too_large"
                rec["g3_message"] = f"exported .csg exceeds limit ({csg_size} > {MAX_CSG_BYTES} bytes)"
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: csg_too_large ({csg_size} bytes)", flush=True)
                continue

            csg_text = csg_file.read_text(encoding="utf-8", errors="replace")
            if not csg_text.strip():
                rec["g3_status"] = "empty"
                rec["g3_message"] = "OpenSCAD exported empty .csg (library-only or no top-level geometry)"
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: empty (.csg 0 bytes)", flush=True)
                continue

            try:
                leaves, pre_unsupported = extract_leaf_calls_from_csg(csg_text)
            except ValueError as ex:
                rec["g3_status"] = "parse_error"
                rec["g3_message"] = sanitize_text(str(ex), sanitize_roots)
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: parse_error ({rec['g3_message'][:120]})", flush=True)
                continue

            rec["leaf_count"] = len(leaves)
            rec["pre_unsupported"] = sorted(set(pre_unsupported))

            if pre_unsupported:
                _, stdout, g3_wall_ms, err, g3_stderr = run_dotnet(
                    ["dotnet", args.dll, "--eval", str(csg_file), "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000)],
                    args.timeout + 15, sanitize_roots,
                )
                rec["g3_wall_ms"] = g3_wall_ms
                if err == "timeout":
                    ev = {"status": "cancelled", "unsupported_counts": {}}
                else:
                    try:
                        ev = json.loads(stdout)
                    except Exception:
                        ev = {"status": "failed", "message": sanitize_text(stdout or g3_stderr, sanitize_roots), "unsupported_counts": {}}
                rec["g3_status"] = ev.get("status", "unsupported")
                rec["g3_message"] = sanitize_text(ev.get("message") or "", sanitize_roots)
                rec["unsupported_counts"] = ev.get("unsupported_counts", {})
                rec["disabled_count"] = ev.get("disabled_count", 0)
                rec["background_count"] = ev.get("background_count", 0)
                rec["debug_count"] = ev.get("debug_count", 0)
                rec["root_override_count"] = ev.get("root_override_count", 0)
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: {rec['g3_status']} {rec['unsupported_counts']}", flush=True)
                continue

            # Export every leaf primitive via OpenSCAD with identical -D $fn=... under one total budget.
            leaf_dir = work / "leaves"
            leaf_dir.mkdir(exist_ok=True)
            missing_leaves = []
            leaf_export_ms = 0
            leaf_deadline = time.monotonic() + args.timeout
            for li, (lname, snippet) in enumerate(leaves):
                remaining = leaf_deadline - time.monotonic()
                if remaining <= 0:
                    missing_leaves.append({"index": li, "name": lname, "error": "leaf_budget_timeout", "stderr": ""})
                    break
                lscad = leaf_dir / f"leaf_{li}.scad"
                loff = leaf_dir / f"leaf_{li}.off"
                lscad.write_text(f"{snippet}\n", encoding="utf-8")
                ok_leaf, dt_leaf, _, err_leaf, stderr_leaf = run_openscad(
                    args.openscad, build_leaf_openscad_args(args.fn, loff, lscad),
                    min(args.timeout, remaining), cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
                )
                leaf_export_ms += dt_leaf
                if not ok_leaf or not loff.exists() or loff.stat().st_size == 0:
                    missing_leaves.append({"index": li, "name": lname, "error": err_leaf or "export_failed", "stderr": stderr_leaf[:200]})
            rec["leaf_export_ms"] = leaf_export_ms
            rec["missing_leaves"] = len(missing_leaves)
            if missing_leaves:
                timed_out = any(m["error"] in ("leaf_budget_timeout", "timeout") for m in missing_leaves)
                rec["g3_status"] = "leaf_export_timeout" if timed_out else "leaf_export_failed"
                rec["missing_leaf_details"] = missing_leaves[:10]
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: {rec['g3_status']} ({len(missing_leaves)}/{len(leaves)}, {leaf_export_ms}ms)", flush=True)
                continue

            ref_m = work / "ref_manifold.off"
            ok_m, t_m, _, err_m, stderr_m = run_openscad(
                args.openscad, ["--backend=Manifold", "-D", f"$fn={args.fn}", "-o", str(ref_m), str(scad_file)],
                args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
            )
            rec["manifold_ok"] = ok_m
            rec["manifold_ms"] = t_m
            rec["manifold_err"] = err_m
            if not ok_m and stderr_m:
                rec["manifold_stderr"] = stderr_m

            ref_c = work / "ref_cgal.off"
            ok_c = False
            if not args.skip_cgal:
                ok_c, t_c, _, err_c, stderr_c = run_openscad(
                    args.openscad, ["--backend=CGAL", "-D", f"$fn={args.fn}", "-o", str(ref_c), str(scad_file)],
                    args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
                )
                rec["cgal_ok"] = ok_c
                rec["cgal_ms"] = t_c
                rec["cgal_err"] = err_c
                if not ok_c and stderr_c:
                    rec["cgal_stderr"] = stderr_c

            eval_cmd = [
                "dotnet", args.dll, "--eval", str(csg_file),
                "--leaves", str(leaf_dir), "--base", scad_cwd,
                "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000),
            ]
            g3_mesh = work / "g3.g3mesh"
            eval_cmd += ["--output", str(g3_mesh)]
            if ok_m and ref_m.exists():
                eval_cmd += ["--compare", str(ref_m)]

            _, stdout, g3_wall_ms, err_eval, g3_stderr = run_dotnet(eval_cmd, args.timeout + 15, sanitize_roots)
            rec["g3_wall_ms"] = g3_wall_ms
            if err_eval == "timeout":
                ev = {"status": "cancelled", "message": "subprocess timeout"}
            else:
                try:
                    ev = json.loads(stdout)
                except Exception:
                    ev = {"status": "failed", "message": sanitize_text(stdout or g3_stderr, sanitize_roots)}

            rec["g3_status"] = ev.get("status")
            rec["g3_message"] = sanitize_text(ev.get("message") or "", sanitize_roots)
            rec["g3_clean"] = ev.get("clean")
            rec["g3_not_clean_reason"] = ev.get("not_clean_reason")
            rec["g3_ms"] = ev.get("elapsed_ms")
            rec["g3_volume"] = ev.get("volume")
            rec["g3_triangles"] = ev.get("triangles")
            rec["g3_missing_leaves"] = ev.get("missing_leaves", 0)
            rec["disabled_count"] = ev.get("disabled_count", 0)
            rec["background_count"] = ev.get("background_count", 0)
            rec["debug_count"] = ev.get("debug_count", 0)
            rec["root_override_count"] = ev.get("root_override_count", 0)
            rec["boolean_ops"] = ev.get("boolean_ops", 0)
            rec["hull_ops"] = ev.get("hull_ops", 0)
            rec["minkowski_ops"] = ev.get("minkowski_ops", 0)
            rec["extrude_ops"] = ev.get("extrude_ops", 0)
            rec["revolve_ops"] = ev.get("revolve_ops", 0)
            rec["unsupported_counts"] = ev.get("unsupported_counts", {})
            rec["warnings"] = [sanitize_text(w, sanitize_roots, 200) for w in (ev.get("warnings") or [])][:10]

            cmp_m = ev.get("comparison") or {}
            rec["manifold_clean"] = cmp_m.get("ref_clean")
            rec["manifold_not_clean_reason"] = cmp_m.get("ref_not_clean_reason")
            rec["manifold_vol_rel_diff"] = cmp_m.get("volume_rel_diff")
            rec["manifold_hausdorff_lower"] = cmp_m.get("hausdorff_lower")
            rec["manifold_hausdorff_upper"] = cmp_m.get("hausdorff_upper")
            rec["manifold_hausdorff_converged"] = cmp_m.get("hausdorff_converged")
            rec["manifold_triangles"] = cmp_m.get("ref_triangles")
            rec["time_ratio_eval"] = ratio_or_none(rec.get("g3_ms"), rec.get("manifold_ms")) if ok_m else None
            rec["time_ratio_wall"] = ratio_or_none(rec.get("g3_wall_ms"), rec.get("manifold_ms")) if ok_m else None

            if not args.skip_cgal and ok_c and ref_c.exists() and g3_mesh.exists():
                _, cp_out, _, err_cp, _ = run_dotnet(["dotnet", args.dll, "--compare", str(g3_mesh), str(ref_c)], args.timeout + 15, sanitize_roots)
                if err_cp == "timeout":
                    rec["cgal_compare_err"] = "timeout"
                else:
                    try:
                        cj = json.loads(cp_out)
                        rec["cgal_clean"] = cj.get("ref_clean")
                        rec["cgal_not_clean_reason"] = cj.get("ref_not_clean_reason")
                        rec["cgal_vol_rel_diff"] = cj.get("volume_rel_diff")
                        rec["cgal_hausdorff_lower"] = cj.get("hausdorff_lower")
                        rec["cgal_hausdorff_upper"] = cj.get("hausdorff_upper")
                        rec["cgal_hausdorff_converged"] = cj.get("hausdorff_converged")
                        rec["cgal_triangles"] = cj.get("ref_triangles")
                    except Exception:
                        rec["cgal_compare_err"] = "parse_error"

            record_and_flush(rec)
            print(
                f"[{idx:02d}/{len(rows)}] {mid}: g3={rec.get('g3_status')} clean={rec.get('g3_clean')} "
                f"({rec.get('g3_ms')}ms eval / {rec.get('g3_wall_ms')}ms wall) vs M={rec.get('manifold_ok')} "
                f"({rec.get('manifold_ms')}ms) vol_rel={rec.get('manifold_vol_rel_diff')} "
                f"ratio={rec.get('time_ratio_eval')} unsup={rec.get('unsupported_counts')}",
                flush=True,
            )


if __name__ == "__main__":
    main()
