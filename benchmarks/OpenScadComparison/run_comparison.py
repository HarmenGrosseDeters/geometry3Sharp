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
MAX_FN = 4096                     # Matches CsgEvaluator.MaxFn
MAX_INCLUDE_SCAN_FILES = 64
REPO_RE = re.compile(r"^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$")
SHA40_RE = re.compile(r"^[0-9a-fA-F]{40}$")
MODEL_ID_RE = re.compile(r"^[A-Za-z0-9._-]+$")

# Pinned library aliases whose repos and commit SHAs already appear in manifest_50.csv.
PINNED_LIB_ALIASES = {
    "BOSL": ("revarbat/BOSL", "4ce427a8a38786e5f74b728c1e33d9fe7d4904d2"),
    "BOSL2": ("BelfrySCAD/BOSL2", "e3d33174a6c971cccd78fd3d7913c18387b89a43"),
    "Round-Anything-1.0.4": ("Irev-Dev/Round-Anything", "061fef7c429628808e847696bb345a9b0ec6e279"),
}
INC_RE = re.compile(r"\b(?:include|use)\s*<([^>]+)>")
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


def has_nonempty_file(path: pathlib.Path) -> bool:
    return path.exists() and path.is_file() and path.stat().st_size > 0


def resolve_under_base(base: pathlib.Path, rel_path: str) -> pathlib.Path:
    base_res = base.resolve()
    cand = (base_res / rel_path).resolve()
    if cand == base_res or base_res not in cand.parents:
        raise ValueError(f"path escapes base directory: {rel_path!r}")
    return cand


def validate_model_id(mid: str) -> str:
    if not mid or mid in (".", "..") or not MODEL_ID_RE.fullmatch(mid):
        raise ValueError(f"invalid model id: {mid!r}")
    return mid


def validate_cli_args(fn: int, timeout_s: int, max_models: int):
    if not (3 <= fn <= MAX_FN):
        raise ValueError(f"--fn must be in 3..{MAX_FN}, got {fn}")
    if timeout_s <= 0:
        raise ValueError(f"--timeout must be > 0, got {timeout_s}")
    if max_models < 0:
        raise ValueError(f"--max-models must be >= 0, got {max_models}")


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


def strip_echo_lines(text: str) -> str:
    if not text:
        return ""
    return "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("ECHO:"))


def sanitize_text(text: str, roots=(), max_len: int = 400) -> str:
    if not text:
        return ""
    out = strip_echo_lines(text)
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


def md_cell(v) -> str:
    s = str(v) if v is not None else "—"
    return s.replace("\r", " ").replace("\n", " ").replace("|", "\\|")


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
    # Strip // and /* ... */ comments and empty out double-quoted strings so string contents never match.
    stripped = COMMENT_OR_STR_RE.sub(lambda m: '""' if m.group(1) is not None else " ", scad_text)
    return INC_RE.findall(stripped)


def scan_transitive_includes(entry_scad: pathlib.Path, search_roots: list) -> list:
    found = []
    seen_inc = set()
    visited_files = set()
    stack = [entry_scad.resolve()]
    while stack and len(visited_files) < MAX_INCLUDE_SCAN_FILES:
        cur = stack.pop()
        if cur in visited_files or not cur.is_file():
            continue
        visited_files.add(cur)
        try:
            txt = cur.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for inc in find_includes(txt):
            if inc not in seen_inc:
                seen_inc.add(inc)
                found.append(inc)
            top = inc.split("/", 1)[0]
            if top in PINNED_LIB_ALIASES:
                continue
            for base in [cur.parent, *search_roots]:
                try:
                    cand = resolve_under_base(base, inc)
                except ValueError:
                    continue
                if cand.is_file() and cand not in visited_files:
                    stack.append(cand)
                    break
    return found


def extract_leaf_calls_from_csg(csg_text: str, tree_out=None):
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
            else:
                raise ValueError(f"expected ';' or '{{' after '{name}(...)' in .csg near offset {i}")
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

    def to_source(node):
        mod, name, args_src, is_block, children = node
        body = "{ " + " ".join(to_source(c) for c in children) + " }" if is_block else ";"
        return f"{mod or ''}{name}{args_src}{body}"

    leaves = []
    unsupported = []

    def walk(node, in_2d: bool):
        mod, name, args_src, is_block, children = node
        if mod in ("*", "%"):
            return
        if not in_2d and name in ("linear_extrude", "rotate_extrude") and os.environ.get("G3_EXTRUDE_AS_LEAF") == "1":
            leaves.append((name, to_source(node)))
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
    if tree_out is not None:
        tree_out.extend((r, to_source) for r in active_roots)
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
        stderr = sanitize_text(r.stderr or "", sanitize_roots, 100000)
        return r.returncode, r.stdout, dt_ms, None, stderr
    except subprocess.TimeoutExpired:
        dt_ms = round((time.monotonic() - t0) * 1000)
        return None, "", dt_ms, "timeout", ""


def fetch_github_scad(repo: str, sha: str, path: str, dst: pathlib.Path, timeout_s: int = 30) -> bool:
    if not REPO_RE.fullmatch(repo) or not SHA40_RE.fullmatch(sha):
        return False
    qpath = urllib.parse.quote(path, safe="/")
    try:
        r = subprocess.run(
            ["gh", "api", f"repos/{repo}/contents/{qpath}?ref={sha}"],
            capture_output=True, text=True, timeout=timeout_s,
        )
        if r.returncode != 0:
            return False
        obj = json.loads(r.stdout)
        if not isinstance(obj, dict) or obj.get("encoding") != "base64":
            return False
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(base64.b64decode(obj["content"]))
        return True
    except (subprocess.TimeoutExpired, ValueError, KeyError, AttributeError, OSError):
        return False


def repo_cache_key(repo: str, sha: str) -> str:
    h = hashlib.sha256(f"{repo}@{sha}".encode("utf-8")).hexdigest()[:16]
    safe = re.sub(r"[^A-Za-z0-9._-]", "_", repo)[:48]
    return f"{safe}__{h}"


def ensure_repo_checkout(repo: str, sha: str, cache_dir: pathlib.Path) -> pathlib.Path:
    if not REPO_RE.fullmatch(repo):
        raise ValueError(f"invalid repository name: {repo!r}")
    if not SHA40_RE.fullmatch(sha):
        raise ValueError(f"invalid commit SHA (expected 40 hex chars): {sha!r}")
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
    subprocess.run(["git", "-C", str(dst), "checkout", "-q", "--force", "--detach", "FETCH_HEAD"], check=True, capture_output=True, text=True)
    head = subprocess.run(["git", "-C", str(dst), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    if head.lower() != sha.lower():
        raise RuntimeError(f"checked out HEAD {head} != expected {sha} for {repo}")
    marker.write_text(sha + "\n", encoding="utf-8")
    return dst


def base_openscad_env(repo_root: pathlib.Path) -> tuple:
    paths = [str(repo_root)]
    libs_sub = repo_root / "libraries"
    if libs_sub.is_dir():
        paths.append(str(libs_sub))
    env = dict(os.environ)
    existing = env.get("OPENSCADPATH", "")
    if existing:
        paths.append(existing)
    env["OPENSCADPATH"] = os.pathsep.join(paths)
    return env, [pathlib.Path(p) for p in paths if os.path.isdir(p)]


def build_openscad_env(entry_scad: pathlib.Path, repo_root: pathlib.Path, cache_dir: pathlib.Path, lib_dir: pathlib.Path) -> dict:
    paths = [str(repo_root)]
    search_roots = [repo_root]
    libs_sub = repo_root / "libraries"
    if libs_sub.is_dir():
        paths.append(str(libs_sub))
        search_roots.append(libs_sub)
    need_alias_dir = False
    for inc in scan_transitive_includes(entry_scad, search_roots):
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
        "canary_summary": sanitize_text(stdout.strip(), sanitize_roots, max_len=4000) if not passed else "\n".join(
            sanitize_text(line, sanitize_roots, max_len=500) for line in stdout.strip().splitlines()
        ),
        "canary_stderr": stderr,
    }


def export_leaves_with_budget(
    openscad_bin: str,
    leaves: list,
    leaf_dir: pathlib.Path,
    openscad_fn: int,
    timeout_s: float,
    scad_cwd: str,
    scad_env: dict,
    sanitize_roots=(),
) -> tuple:
    """Export leaves sequentially under one total budget; stop immediately on first failure."""
    leaf_dir.mkdir(exist_ok=True)
    missing_leaves = []
    leaf_export_ms = 0
    leaf_deadline = time.monotonic() + timeout_s
    for li, (lname, snippet) in enumerate(leaves):
        remaining = leaf_deadline - time.monotonic()
        if remaining <= 0:
            missing_leaves.append({"index": li, "name": lname, "error": "leaf_budget_timeout", "stderr": ""})
            break
        lscad = leaf_dir / f"leaf_{li}.scad"
        loff = leaf_dir / f"leaf_{li}.{'stl' if os.environ.get('G3_LEAF_STL') else 'off'}"
        lscad.write_text(f"{snippet}\n", encoding="utf-8")
        ok_leaf, dt_leaf, _, err_leaf, stderr_leaf = run_openscad(
            openscad_bin, build_leaf_openscad_args(openscad_fn, loff, lscad),
            min(timeout_s, remaining), cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
        )
        leaf_export_ms += dt_leaf
        if not ok_leaf or not has_nonempty_file(loff):
            missing_leaves.append({"index": li, "name": lname, "error": err_leaf or "export_failed", "stderr": stderr_leaf[:200]})
            break
    return missing_leaves, leaf_export_ms


def shared_leaf_csg(csg_text: str, leaf_dir: pathlib.Path, ext: str) -> str:
    """Diagnosis only: the .csg tree with every leaf replaced by an import of the leaf file g3 reads."""
    tree = []
    leaves, _ = extract_leaf_calls_from_csg(csg_text, tree)
    used = []

    def emit(node):
        mod, name, args_src, is_block, children = node
        if mod in ("*", "%"):
            return ""
        extrude = name in ("linear_extrude", "rotate_extrude") and os.environ.get("G3_EXTRUDE_AS_LEAF") == "1"
        if extrude or (not is_block and name in SUPPORTED_LEAVES):
            used.append(name)
            return f'import(file = "{(leaf_dir / f"leaf_{len(used) - 1}.{ext}").as_posix()}");'
        if is_block:
            return name + args_src + "{ " + " ".join(emit(c) for c in children) + " }"
        return name + args_src + ";"

    text = "\n".join(emit(r) for r, _ in tree)
    if used != [name for name, _ in leaves]:
        raise ValueError("shared .csg: leaf order differs from the exported leaves")
    return text + "\n"


def mesh_stats(path, digits=0):
    """Diagnosis only: numbers about a .off or .obj mesh (no coordinates)."""
    tok = path.read_text(encoding="utf-8", errors="replace").split("\n")
    verts, faces = [], []
    if path.suffix == ".obj":
        for ln in tok:
            f = ln.split()
            if f[:1] == ["v"]:
                verts.append(tuple(float(x) for x in f[1:4]))
            elif f[:1] == ["f"]:
                faces.append([int(x.split("/")[0]) - 1 for x in f[1:]])
    else:
        rows = [ln.split() for ln in tok if ln.strip() and not ln.startswith("#")]
        head = rows.pop(0)
        head[0] = head[0].replace("OFF", "")
        head = [w for w in head if w] or rows.pop(0)
        nv, nf = int(head[0]), int(head[1])
        verts = [tuple(float(x) for x in row[:3]) for row in rows[:nv]]
        faces = [[int(x) for x in row[1:1 + int(row[0])]] for row in rows[nv:nv + nf]]
    if digits:
        verts = [tuple(float(f"{x:.{digits}g}") for x in v) for v in verts]
    weld = {}
    remap = [weld.setdefault(v, len(weld)) for v in verts]
    pts = list(weld)
    tris = [(remap[f[0]], remap[f[a]], remap[f[a + 1]]) for f in faces for a in range(1, len(f) - 1)]
    parent = list(range(len(pts)))
    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    edges = {}
    for t in tris:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            edges[(a, b)] = edges.get((a, b), 0) + 1
            parent[find(a)] = find(b)
    bad_edges = sum(1 for (a, b), n in edges.items() if n != edges.get((b, a), 0))
    multi = sum(1 for n in edges.values() if n > 1)
    comp = {}
    for t in tris:
        p, q, r = (pts[i] for i in t)
        u = [q[i] - p[i] for i in range(3)]
        v = [r[i] - p[i] for i in range(3)]
        cr = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        c = comp.setdefault(find(t[0]), [0.0, 0.0, 0])
        c[0] += (p[0] * cr[0] + p[1] * cr[1] + p[2] * cr[2]) / 6.0
        c[1] += 0.5 * (cr[0] ** 2 + cr[1] ** 2 + cr[2] ** 2) ** 0.5
        c[2] += 1
    parts = sorted(comp.values(), key=lambda c: -abs(c[0]))[:12]
    return (f"tris={len(tris)} verts={len(pts)} unbalanced_edges={bad_edges} multi_edges={multi} parts={len(comp)} "
            f"volume={sum(c[0] for c in comp.values()):.6f} area={sum(c[1] for c in comp.values()):.4f} "
            + " ".join(f"[v={c[0]:.4g} a={c[1]:.4g} t={c[2]}]" for c in parts))


def face_stats(path):
    """Diagnosis only: face sizes of a .off mesh and how far its polygons are from flat."""
    rows = [ln.split() for ln in path.read_text().split("\n") if ln.strip() and not ln.startswith("#")]
    head = rows.pop(0)
    head[0] = head[0].replace("OFF", "")
    head = [w for w in head if w] or rows.pop(0)
    nv, nf = int(head[0]), int(head[1])
    v = [tuple(float(x) for x in row[:3]) for row in rows[:nv]]
    sizes, worst, bent = {}, 0.0, 0
    for row in rows[nv:nv + nf]:
        f = [int(x) for x in row[1:1 + int(row[0])]]
        sizes[len(f)] = sizes.get(len(f), 0) + 1
        if len(f) > 3:
            a, b, c = (v[i] for i in f[:3])
            u = [b[i] - a[i] for i in range(3)]
            w = [c[i] - a[i] for i in range(3)]
            n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
            ln = sum(x * x for x in n) ** 0.5 or 1.0
            dev = max(abs(sum((v[i][k] - a[k]) * n[k] for k in range(3))) / ln for i in f)
            worst = max(worst, dev)
            bent += dev > 1e-6
    return f"face_sizes={sizes} non_flat_faces={bent} worst_off_plane={worst:.4g}"


def bisect_diagnosis(mid, csg_text, work, args, scad_cwd, scad_env, sanitize_roots):
    """Diagnosis only: find the lowest .csg nodes where g3 and OpenSCAD disagree. Prints node names and numbers."""
    tree = []
    extract_leaf_calls_from_csg(csg_text, tree)
    budget = [60]
    if os.environ.get("G3_SNAP_BISECT"):
        os.environ["G3_SNAP"] = os.environ["G3_SNAP_BISECT"]

    def judge(node, to_source):
        budget[0] -= 1
        d = work / f"bisect_{budget[0]}"
        d.mkdir(parents=True, exist_ok=True)
        sub = to_source(node)
        csg, ref, out = d / "n.csg", d / "ref.off", d / "g3.obj"
        csg.write_text(sub, encoding="utf-8")
        ok = run_openscad(args.openscad, ["--backend=Manifold", "-o", str(ref), str(csg)],
                          args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots)[0]
        leaves, _ = extract_leaf_calls_from_csg(sub)
        export_leaves_with_budget(args.openscad, leaves, d / "leaves", args.fn, args.timeout, scad_cwd, scad_env, sanitize_roots)
        for leaf in sorted((d / "leaves").glob("*.off")):
            if len(leaves) <= 3:
                print(f"BISECT LEAF {mid} {node[1]}#{budget[0]} {leaf.stem} {face_stats(leaf)}", flush=True)
        stdout = run_dotnet(["dotnet", args.dll, "--eval", str(csg), "--leaves", str(d / "leaves"), "--base", scad_cwd,
                             "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000), "--output", str(out)]
                            + (["--compare", str(ref)] if ok and has_nonempty_file(ref) else []),
                            args.timeout + 15, sanitize_roots)[1]
        try:
            ev = json.loads(stdout)
        except Exception:
            ev = {}
        cmp_ = ev.get("comparison") or {}
        for label, m in (("g3", out), ("ref", ref)):
            if has_nonempty_file(m):
                print(f"BISECT STATS {mid} {node[1]}#{budget[0]} {label} {mesh_stats(m)}", flush=True)
        return ev.get("status"), cmp_.get("volume_rel_diff"), cmp_.get("hausdorff_upper"), ok, ev.get("triangles"), ev.get("volume")

    def visit(node, to_source, path):
        if budget[0] <= 0 or node[0] in ("*", "%"):
            return
        status, vol, h, ok, tris, g3vol = judge(node, to_source)
        kids = [c[1] for c in node[4]]
        bad = (vol is not None and vol > 1e-4) or (h is not None and h > 0.1)
        print(f"BISECT {mid} {path} {node[1]} bad={bad} status={status} ref={ok} vol_rel={vol} hausdorff={h} g3_tris={tris} children={len(kids)}:{','.join(kids[:12])}", flush=True)
        if bad or vol is None:
            for k, child in enumerate(node[4]):
                visit(child, to_source, f"{path}.{k}")

    if len(tree) > 1:
        source = tree[0][1]
        visit(("", "union", "()", True, [r for r, _ in tree]), source, "all")
        judge(("", "intersection", "()", True, [r for r, _ in tree]), source)
        print(f"BISECT {mid} intersection-of-roots done", flush=True)
    for k, (root, to_source) in enumerate(tree):
        visit(root, to_source, str(k))


def judge_ref_clean(dll: str, ref_path: pathlib.Path, prefix: str, rec: dict, timeout_s: float, sanitize_roots=()):
    """Judge a single exported reference mesh for cleanliness independent of g3's result."""
    rc, out, dt_ms, err, stderr = run_dotnet(
        ["dotnet", dll, "--compare", str(ref_path), str(ref_path)],
        timeout_s, sanitize_roots,
    )
    rec[f"{prefix}_judge_ms"] = dt_ms
    if err == "timeout":
        rec[f"{prefix}_judge_err"] = "timeout"
        return
    if rc != 0:
        rec[f"{prefix}_judge_err"] = sanitize_text(stderr or out or f"rc={rc}", sanitize_roots) or f"rc={rc}"
        return
    try:
        obj = json.loads(out)
    except Exception:
        rec[f"{prefix}_judge_err"] = "parse_error"
        return
    if not isinstance(obj, dict) or not isinstance(obj.get("ref_clean"), bool):
        rec[f"{prefix}_judge_err"] = "invalid_output"
        return
    rec[f"{prefix}_clean"] = obj["ref_clean"]
    rec[f"{prefix}_not_clean_reason"] = obj.get("ref_not_clean_reason")
    if obj.get("ref_triangles") is not None:
        rec[f"{prefix}_triangles"] = obj.get("ref_triangles")


def export_references(
    openscad_bin: str,
    scad_file: pathlib.Path,
    work: pathlib.Path,
    openscad_fn: int,
    timeout_s: float,
    skip_cgal: bool,
    rec: dict,
    scad_cwd: str,
    scad_env: dict,
    sanitize_roots=(),
) -> tuple:
    """Export Manifold (and optionally CGAL) reference .off meshes and record ok/ms/err/stderr."""
    ref_m = work / "ref_manifold.off"
    ok_m, t_m, _, err_m, stderr_m = run_openscad(
        openscad_bin, ["--backend=Manifold", "-D", f"$fn={openscad_fn}", "-o", str(ref_m), str(scad_file)],
        timeout_s, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
    )
    if ok_m and not has_nonempty_file(ref_m):
        ok_m = False
        err_m = err_m or "empty_output"
    rec["manifold_ok"] = ok_m
    rec["manifold_ms"] = t_m
    rec["manifold_err"] = err_m
    if not ok_m and stderr_m:
        rec["manifold_stderr"] = stderr_m

    ref_c = work / "ref_cgal.off"
    ok_c = False
    if not skip_cgal:
        ok_c, t_c, _, err_c, stderr_c = run_openscad(
            openscad_bin, ["--backend=CGAL", "-D", f"$fn={openscad_fn}", "-o", str(ref_c), str(scad_file)],
            timeout_s, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
        )
        if ok_c and not has_nonempty_file(ref_c):
            ok_c = False
            err_c = err_c or "empty_output"
        rec["cgal_ok"] = ok_c
        rec["cgal_ms"] = t_c
        rec["cgal_err"] = err_c
        if not ok_c and stderr_c:
            rec["cgal_stderr"] = stderr_c
    return ok_m, ref_m, ok_c, ref_c


def ratio_or_none(num, den):
    if not is_finite_nonneg(num) or not is_finite_nonneg(den) or den <= 0:
        return None
    return round(num / den, 3)


def compute_summary(results: list) -> dict:
    status_counts = {}
    for r in results:
        st = r.get("g3_status") or r.get("status") or "unknown"
        status_counts[st] = status_counts.get(st, 0) + 1

    # Hypothesis 1 covers EVERY supported model (everything except unsupported and empty).
    # Any g3 failure, timeout, cancel, parse_error, or export failure stays in the denominator as not clean.
    supported_rows = [r for r in results if (r.get("g3_status") or r.get("status")) not in ("unsupported", "empty")]
    supported_count = len(supported_rows)
    ok_rows = [r for r in supported_rows if r.get("g3_status") == "ok"]
    m_cmp_rows = [r for r in ok_rows if r.get("manifold_ok")]
    c_cmp_rows = [r for r in ok_rows if r.get("cgal_ok")]

    g3_clean_count = 0
    g3_not_clean_count = 0
    g3_not_judged_count = 0
    m_clean_count = 0
    m_not_clean_count = 0
    m_not_judged_count = 0
    c_clean_count = 0
    c_not_clean_count = 0
    c_not_judged_count = 0
    for r in supported_rows:
        st = r.get("g3_status") or r.get("status")
        if st == "ok":
            if r.get("g3_clean") is True:
                g3_clean_count += 1
            elif r.get("g3_clean") is False:
                g3_not_clean_count += 1
            else:
                g3_not_judged_count += 1
        else:
            g3_not_clean_count += 1

        if r.get("manifold_ok") is True and r.get("manifold_clean") is True:
            m_clean_count += 1
        elif r.get("manifold_ok") is False or (r.get("manifold_ok") is True and r.get("manifold_clean") is False):
            m_not_clean_count += 1
        else:
            m_not_judged_count += 1

        if r.get("cgal_ok") is True and r.get("cgal_clean") is True:
            c_clean_count += 1
        elif r.get("cgal_ok") is False or (r.get("cgal_ok") is True and r.get("cgal_clean") is False):
            c_not_clean_count += 1
        else:
            c_not_judged_count += 1

    m_solved_g3_failed = sum(1 for r in supported_rows if r.get("manifold_ok") is True and r.get("g3_status") != "ok")
    c_solved_g3_failed = sum(1 for r in supported_rows if r.get("cgal_ok") is True and r.get("g3_status") != "ok")
    ref_solved_g3_failed = sum(
        1 for r in supported_rows
        if (r.get("manifold_ok") is True or r.get("cgal_ok") is True) and r.get("g3_status") != "ok"
    )

    vol_diffs = [r["manifold_vol_rel_diff"] for r in m_cmp_rows if is_finite_nonneg(r.get("manifold_vol_rel_diff"))]
    vol_pass = sum(1 for v in vol_diffs if v <= 1e-6)
    h_uppers = [r["manifold_hausdorff_upper"] for r in m_cmp_rows if is_finite_nonneg(r.get("manifold_hausdorff_upper"))]
    h_converged = sum(1 for r in m_cmp_rows if r.get("manifold_hausdorff_converged") is True)
    eval_ratios = [r["time_ratio_eval"] for r in m_cmp_rows if is_finite_nonneg(r.get("time_ratio_eval"))]
    wall_ratios = [r["time_ratio_wall"] for r in m_cmp_rows if is_finite_nonneg(r.get("time_ratio_wall"))]
    slow_eval = sum(1 for x in eval_ratios if x > 4.0)
    slow_wall = sum(1 for x in wall_ratios if x > 4.0)

    total_ms = 0.0
    wasted_ms = 0.0
    for r in results:
        st = r.get("g3_status") or r.get("status") or "unknown"
        model_failed = st not in ("ok", "unsupported", "empty")
        for k in ("csg_ms", "leaf_export_ms", "g3_wall_ms", "manifold_ms", "cgal_ms", "cgal_compare_ms", "manifold_judge_ms", "cgal_judge_ms"):
            v = r.get(k)
            if is_finite_nonneg(v):
                total_ms += v
                if k == "manifold_judge_ms":
                    if r.get("manifold_judge_err"):
                        wasted_ms += v
                elif k == "cgal_judge_ms":
                    if r.get("cgal_judge_err"):
                        wasted_ms += v
                elif model_failed:
                    wasted_ms += v
                elif k == "manifold_ms" and r.get("manifold_ok") is False:
                    wasted_ms += v
                elif k == "cgal_ms" and r.get("cgal_ok") is False:
                    wasted_ms += v
                elif k == "cgal_compare_ms" and r.get("cgal_compare_err"):
                    wasted_ms += v
    wasted_pct = round(100.0 * wasted_ms / total_ms, 1) if total_ms > 0 else 0.0

    return {
        "total": len(results),
        "status_counts": dict(sorted(status_counts.items())),
        "supported_count": supported_count,
        "ok_count": len(ok_rows),
        "m_cmp_count": len(m_cmp_rows),
        "c_cmp_count": len(c_cmp_rows),
        "g3_clean_count": g3_clean_count,
        "g3_not_clean_count": g3_not_clean_count,
        "g3_not_judged_count": g3_not_judged_count,
        "manifold_clean": m_clean_count,
        "manifold_not_clean": m_not_clean_count,
        "manifold_not_judged": m_not_judged_count,
        "cgal_clean": c_clean_count,
        "cgal_not_clean": c_not_clean_count,
        "cgal_not_judged": c_not_judged_count,
        "m_solved_g3_failed": m_solved_g3_failed,
        "c_solved_g3_failed": c_solved_g3_failed,
        "ref_solved_g3_failed": ref_solved_g3_failed,
        "vol_compared": len(vol_diffs),
        "vol_pass_1e6": vol_pass,
        "vol_median": statistics.median(vol_diffs) if vol_diffs else None,
        "vol_max": max(vol_diffs) if vol_diffs else None,
        "h_compared": len(h_uppers),
        "h_converged": h_converged,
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
        f"- **Clean (over all supported models, excl. `unsupported`/`empty`):** g3 `{s['g3_clean_count']}/{s['supported_count']}` (not clean `{s['g3_not_clean_count']}`, not judged `{s['g3_not_judged_count']}`), Manifold `{s['manifold_clean']}/{s['supported_count']}` (not clean `{s['manifold_not_clean']}`, not judged `{s['manifold_not_judged']}`), CGAL `{s['cgal_clean']}/{s['supported_count']}` (not clean `{s['cgal_not_clean']}`, not judged `{s['cgal_not_judged']}`) (g3 `ok`: `{s['ok_count']}`, ref solved & g3 failed: `{s['ref_solved_g3_failed']}` [M:`{s['m_solved_g3_failed']}`, C:`{s['c_solved_g3_failed']}`])",
        f"- **Volume rel diff vs Manifold (among g3 `ok` & M `ok`):** `<= 1e-6`: `{s['vol_pass_1e6']}/{s['vol_compared']}`, median `{fmt_num(s['vol_median'], '.3e')}`, max `{fmt_num(s['vol_max'], '.3e')}`",
        f"- **Hausdorff upper vs Manifold:** `{s['h_compared']}/{s['m_cmp_count']}` bounded (`{s['h_converged']}` converged), median `{fmt_num(s['h_median'], '.3e')}`, max `{fmt_num(s['h_max'], '.3e')}`",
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
            f"| {md_cell(r['id'])} | {md_cell(r.get('license',''))} | {md_cell(r.get('stratum',''))} | {md_cell(r.get('g3_status', r.get('status','')))} | "
            f"{fmt_num(r.get('g3_clean'))} | {fmt_num(r.get('manifold_clean'))} | {fmt_num(r.get('cgal_clean'))} | "
            f"{fmt_num(r.get('manifold_vol_rel_diff'), '.3e')} | {fmt_num(r.get('manifold_hausdorff_upper'), '.3e')} | "
            f"{fmt_num(r.get('manifold_hausdorff_converged'))} | {fmt_num(r.get('g3_ms'))} | {fmt_num(r.get('g3_wall_ms'))} | "
            f"{fmt_num(r.get('manifold_ms'))} | {fmt_num(r.get('cgal_ms'))} | {fmt_num(r.get('time_ratio_eval'), '.2f')} | {md_cell(unsup)} |"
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


def validate_resume_state(canary: dict, prev_results: list, sha: str, scad_ver: str, fn: int, timeout_s: int, skip_cgal: bool = False):
    checks = (
        ("git_sha", sha),
        ("openscad_version", scad_ver),
        ("fn", fn),
        ("timeout_s", timeout_s),
        ("skip_cgal", skip_cgal),
    )
    if prev_results and canary is None:
        raise ValueError("Cannot --resume from a JSONL that has model rows but no canary record.")
    if canary is not None:
        if not canary.get("canary_ok"):
            raise ValueError("Cannot --resume from a JSONL whose canary failed; rerun without --resume.")
        for key, expected in checks:
            if key not in canary:
                raise ValueError(f"--resume canary missing required metadata key {key!r}")
            if canary[key] != expected:
                raise ValueError(f"--resume metadata mismatch for {key}: existing={canary[key]!r}, current={expected!r}")
    seen_ids = set()
    for r in prev_results:
        rid = r.get("id")
        if rid:
            if rid in seen_ids:
                raise ValueError(f"--resume JSONL contains duplicate model id {rid!r}")
            seen_ids.add(rid)
        for key, expected in checks:
            if key not in r:
                raise ValueError(f"--resume row {rid} missing required metadata key {key!r}")
            if r[key] != expected:
                raise ValueError(f"--resume row {rid} mismatch for {key}: existing={r[key]!r}, current={expected!r}")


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

    validate_cli_args(args.fn, args.timeout, args.max_models)

    repo_root = pathlib.Path(__file__).resolve().parents[2]
    sha = get_git_sha(repo_root)
    scad_ver = get_openscad_version(args.openscad)

    with open(args.manifest, newline="", encoding="utf-8") as mf:
        all_rows = list(csv.DictReader(mf))
    rows = select_rows(all_rows, args.ids, args.max_models)

    meta = {
        "git_sha": sha,
        "openscad_version": scad_ver,
        "fn": args.fn,
        "timeout_s": args.timeout,
        "skip_cgal": bool(args.skip_cgal),
    }
    results = []
    done_ids = set()
    canary = None
    if args.resume:
        canary, prev = load_existing_jsonl(args.out_jsonl)
        validate_resume_state(canary, prev, sha, scad_ver, args.fn, args.timeout, bool(args.skip_cgal))
        results.extend(prev)
        done_ids = {r.get("id") for r in prev if r.get("id")}

    sanitize_roots = [("<repo>", repo_root)]

    pathlib.Path(args.out_jsonl).parent.mkdir(parents=True, exist_ok=True)
    pathlib.Path(args.out_md).parent.mkdir(parents=True, exist_ok=True)

    if canary is None:
        canary = run_canary_check(args.dll, args.timeout + 15, sanitize_roots)
        print(f"[canary] ok={canary['canary_ok']} rc={canary['canary_returncode']} ({canary['canary_wall_ms']}ms)", flush=True)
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
        scad_dir_abs = pathlib.Path(args.scad_dir).resolve() if args.scad_dir else None
        sanitize_roots = [("<tmp>", tmp_dir), ("<cache>", cache_dir), ("<repo>", repo_root)]
        if scad_dir_abs is not None:
            sanitize_roots.append(("<scad_dir>", scad_dir_abs))

        def record_and_flush(rec: dict):
            results.append(rec)
            append_jsonl(args.out_jsonl, {**meta, **rec})
            write_markdown(args.out_md, sha, scad_ver, args.fn, args.timeout, canary, results)

        for idx, row in enumerate(rows, 1):
            mid = validate_model_id(row.get("id") or f"model_{idx:02d}")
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

            if scad_dir_abs is not None and row.get("local_path"):
                try:
                    src = resolve_under_base(scad_dir_abs, row["local_path"])
                except ValueError as ex:
                    rec["g3_status"] = "missing_input"
                    rec["fetch_err"] = sanitize_text(str(ex), sanitize_roots)
                    record_and_flush(rec)
                    continue
                if not src.exists():
                    rec["g3_status"] = "missing_input"
                    record_and_flush(rec)
                    continue
                scad_file = src
                scad_cwd = str(src.parent)
                try:
                    scad_env = build_openscad_env(scad_file, scad_dir_abs, cache_dir, lib_dir)
                except Exception as ex:
                    scad_env, _ = base_openscad_env(scad_dir_abs)
                    rec["include_env_err"] = sanitize_text(str(ex), sanitize_roots)
            else:
                checked_out = None
                scad_file = None
                try:
                    checked_out = ensure_repo_checkout(row["repo"], row["commit_sha"], cache_dir)
                    scad_file = resolve_under_base(checked_out, row["path"])
                    if not scad_file.exists():
                        rec["g3_status"] = "missing_input"
                        record_and_flush(rec)
                        continue
                    scad_cwd = str(scad_file.parent)
                except Exception as ex:
                    fallback = work / "model.scad"
                    if not fetch_github_scad(row["repo"], row["commit_sha"], row["path"], fallback):
                        rec["g3_status"] = "fetch_failed"
                        rec["fetch_err"] = sanitize_text(str(ex), sanitize_roots)
                        record_and_flush(rec)
                        print(f"[{idx:02d}/{len(rows)}] {mid}: fetch_failed", flush=True)
                        continue
                    scad_file = fallback.resolve()
                    scad_cwd = str(work)
                else:
                    try:
                        scad_env = build_openscad_env(scad_file, checked_out, cache_dir, lib_dir)
                    except Exception as ex:
                        scad_env, _ = base_openscad_env(checked_out)
                        rec["include_env_err"] = sanitize_text(str(ex), sanitize_roots)

            csg_file = work / "model.csg"
            ok_csg, t_csg, rc_csg, err_csg, stderr_csg = run_openscad(
                args.openscad, ["-D", f"$fn={args.fn}", "-o", str(csg_file), str(scad_file)],
                args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots,
            )
            rec["csg_ms"] = t_csg
            if not ok_csg or not has_nonempty_file(csg_file):
                if ok_csg and not csg_file.exists():
                    rec["g3_status"] = "csg_export_failed"
                    rec["csg_rc"] = rc_csg
                    rec["openscad_stderr"] = stderr_csg
                    record_and_flush(rec)
                    print(f"[{idx:02d}/{len(rows)}] {mid}: csg_export_failed (no output file)", flush=True)
                    continue
                if ok_csg and csg_file.exists() and csg_file.stat().st_size == 0:
                    rec["csg_bytes"] = 0
                    rec["g3_status"] = "empty"
                    rec["g3_message"] = "OpenSCAD exported empty .csg (library-only or no top-level geometry)"
                    if stderr_csg:
                        rec["openscad_stderr"] = stderr_csg
                    record_and_flush(rec)
                    print(f"[{idx:02d}/{len(rows)}] {mid}: empty (.csg 0 bytes)", flush=True)
                    continue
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
            def export_and_judge_refs():
                ok_m_loc, ref_m_loc, ok_c_loc, ref_c_loc = export_references(
                    args.openscad, scad_file, work, args.fn, args.timeout, args.skip_cgal,
                    rec, scad_cwd, scad_env, sanitize_roots,
                )
                if ok_m_loc and has_nonempty_file(ref_m_loc):
                    judge_ref_clean(args.dll, ref_m_loc, "manifold", rec, args.timeout + 15, sanitize_roots)
                if not args.skip_cgal and ok_c_loc and has_nonempty_file(ref_c_loc):
                    judge_ref_clean(args.dll, ref_c_loc, "cgal", rec, args.timeout + 15, sanitize_roots)

            if csg_size > MAX_CSG_BYTES:
                rec["g3_status"] = "csg_too_large"
                rec["g3_message"] = f"exported .csg exceeds limit ({csg_size} > {MAX_CSG_BYTES} bytes)"
                export_and_judge_refs()
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: csg_too_large ({csg_size} bytes)", flush=True)
                continue

            csg_text = csg_file.read_text(encoding="utf-8", errors="replace")
            if not csg_text.strip():
                rec["g3_status"] = "empty"
                rec["g3_message"] = "OpenSCAD exported empty .csg (library-only or no top-level geometry)"
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: empty (.csg whitespace only)", flush=True)
                continue

            try:
                leaves, pre_unsupported = extract_leaf_calls_from_csg(csg_text)
            except ValueError as ex:
                rec["g3_status"] = "parse_error"
                rec["g3_message"] = sanitize_text(str(ex), sanitize_roots)
                export_and_judge_refs()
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
                if rec["g3_status"] not in ("unsupported", "empty"):
                    export_and_judge_refs()
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: {rec['g3_status']} {rec['unsupported_counts']}", flush=True)
                continue

            if os.environ.get("G3_BISECT") == "1":
                bisect_diagnosis(mid, csg_text, work, args, scad_cwd, scad_env, sanitize_roots)
                continue

            leaf_dir = work / "leaves"
            missing_leaves, leaf_export_ms = export_leaves_with_budget(
                args.openscad, leaves, leaf_dir, args.fn, args.timeout, scad_cwd, scad_env, sanitize_roots
            )
            rec["leaf_export_ms"] = leaf_export_ms
            rec["missing_leaves"] = len(missing_leaves)
            if missing_leaves:
                timed_out = any(m["error"] in ("leaf_budget_timeout", "timeout") for m in missing_leaves)
                rec["g3_status"] = "leaf_export_timeout" if timed_out else "leaf_export_failed"
                rec["missing_leaf_details"] = missing_leaves[:10]
                export_and_judge_refs()
                record_and_flush(rec)
                print(f"[{idx:02d}/{len(rows)}] {mid}: {rec['g3_status']} ({len(missing_leaves)}/{len(leaves)}, {leaf_export_ms}ms)", flush=True)
                continue

            ok_m, ref_m, ok_c, ref_c = export_references(
                args.openscad, scad_file, work, args.fn, args.timeout, args.skip_cgal,
                rec, scad_cwd, scad_env, sanitize_roots,
            )

            eval_cmd = [
                "dotnet", args.dll, "--eval", str(csg_file),
                "--leaves", str(leaf_dir), "--base", scad_cwd,
                "--fn", str(args.fn), "--timeout-ms", str(args.timeout * 1000),
            ]
            g3_mesh = work / "g3.g3mesh"
            eval_cmd += ["--output", str(g3_mesh)]
            if ok_m and has_nonempty_file(ref_m):
                eval_cmd += ["--compare", str(ref_m)]

            _, stdout, g3_wall_ms, err_eval, g3_stderr = run_dotnet(eval_cmd, args.timeout + 15, sanitize_roots)
            rec["g3_wall_ms"] = g3_wall_ms
            for line in (g3_stderr or "").splitlines():
                if "DIAGCLEAN" in line or "DIAGTIME" in line or "JUDGE" in line:
                    print(f"{mid} {line.strip()}", flush=True)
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

            if os.environ.get("G3_CSG_REF") == "1" and ok_m:
                # diagnosis: does OpenSCAD render its own .csg export like the .scad file?
                ref_csg = work / "ref_from_csg.off"
                ok_x = run_openscad(args.openscad, ["--backend=Manifold", "-D", f"$fn={args.fn}", "-o", str(ref_csg), str(csg_file)],
                                    args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots)[0]
                for label, left, right in (("csg_vs_scad", ref_csg, ref_m), ("g3_vs_csg", g3_mesh, ref_csg)):
                    if ok_x and has_nonempty_file(left) and has_nonempty_file(right):
                        out = run_dotnet(["dotnet", args.dll, "--compare", str(left), str(right)], args.timeout + 15, sanitize_roots)[1]
                        try:
                            c = json.loads(out)
                            print(f"DIAG {mid} {label} vol_rel={c.get('volume_rel_diff')} hausdorff={c.get('hausdorff_upper')}", flush=True)
                        except Exception:
                            print(f"DIAG {mid} {label} unreadable", flush=True)
                    else:
                        print(f"DIAG {mid} {label} not available", flush=True)

            if os.environ.get("G3_SHARED_LEAVES") == "1" and ok_m:
                ext = "stl" if os.environ.get("G3_LEAF_STL") else "off"
                shared, ref_s = work / "shared.csg", work / "ref_shared.off"
                shared.write_text(shared_leaf_csg(csg_text, leaf_dir.resolve(), ext), encoding="utf-8")
                ok_s = run_openscad(args.openscad, ["--backend=Manifold", "-o", str(ref_s), str(shared)],
                                    args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots)[0]
                c = {}
                if ok_s and has_nonempty_file(ref_s) and has_nonempty_file(g3_mesh):
                    out = run_dotnet(["dotnet", args.dll, "--compare", str(g3_mesh), str(ref_s)], args.timeout + 15, sanitize_roots)[1]
                    try:
                        c = json.loads(out)
                    except Exception:
                        c = {}
                before = (ev.get("comparison") or {})
                print(f"SHARED {mid} g3={ev.get('status')} ref={ok_s} own_vol_rel={before.get('volume_rel_diff')} "
                      f"own_hausdorff={before.get('hausdorff_upper')} shared_vol_rel={c.get('volume_rel_diff')} "
                      f"shared_hausdorff={c.get('hausdorff_upper')}", flush=True)
                if ok_s:
                    obj = work / "g3b.obj"
                    again = [str(obj) if a == str(g3_mesh) else a for a in eval_cmd]
                    run_dotnet(again, args.timeout + 15, sanitize_roots)
                    cgal = work / "ref_shared_cgal.off"
                    ok_cg = run_openscad(args.openscad, ["--backend=CGAL", "-o", str(cgal), str(shared)],
                                         args.timeout, cwd=scad_cwd, env=scad_env, sanitize_roots=sanitize_roots)[0]
                    for label, path, digits in (("g3_full", obj, 0), ("g3_at_6_digits", obj, 6), ("manifold_same_leaves", ref_s, 0), ("cgal_same_leaves", cgal, 0)):
                        if has_nonempty_file(path):
                            words = mesh_stats(path, digits).split(" [")[0]
                            print(f"SHAREDVOL {mid} {label} {words}", flush=True)
                        else:
                            print(f"SHAREDVOL {mid} {label} unavailable", flush=True)
                    if ok_cg and has_nonempty_file(cgal):
                        out = run_dotnet(["dotnet", args.dll, "--compare", str(g3_mesh), str(cgal)], args.timeout + 15, sanitize_roots)[1]
                        try:
                            cg = json.loads(out)
                        except Exception:
                            cg = {}
                        print(f"SHAREDCGAL {mid} vol_rel={cg.get('volume_rel_diff')} hausdorff={cg.get('hausdorff_upper')}", flush=True)

            if os.environ.get("G3_DIGITS") == "1" and ok_m:
                judge = os.environ.pop("G3_JUDGE", None)
                obj = work / "g3d.obj"
                again = [str(obj) if a == str(g3_mesh) else a for a in eval_cmd]
                run_dotnet(again, args.timeout + 15, sanitize_roots)
                for label, path, digits in (("g3_full", obj, 0), ("g3_at_6_digits", obj, 6), ("manifold", ref_m, 0)):
                    words = mesh_stats(path, digits).split(" [")[0] if has_nonempty_file(path) else "unavailable"
                    print(f"DIGITS {mid} {label} {words}", flush=True)
                if judge:
                    os.environ["G3_JUDGE"] = judge

            if os.environ.get("G3_JUDGE") == "1":
                for label, ref in (("manifold", ref_m), ("cgal", ref_c)):
                    if has_nonempty_file(ref) and has_nonempty_file(g3_mesh):
                        err = run_dotnet(["dotnet", args.dll, "--linecompare", str(g3_mesh), str(ref)], 200, sanitize_roots)[4]
                        print(f"LINECOMPARE {mid} g3_against_{label} {err}", flush=True)
                        for side, path in (("g3", g3_mesh), (label, ref)):
                            if path.suffix in (".obj", ".off"):
                                print(f"LINESTATS {mid} {side} {mesh_stats(path).split(' [')[0]}", flush=True)

            cmp_m = ev.get("comparison") or {}
            rec["manifold_clean"] = cmp_m.get("ref_clean") if isinstance(cmp_m.get("ref_clean"), bool) else None
            rec["manifold_not_clean_reason"] = cmp_m.get("ref_not_clean_reason")
            rec["manifold_vol_rel_diff"] = cmp_m.get("volume_rel_diff")
            rec["manifold_hausdorff_lower"] = cmp_m.get("hausdorff_lower")
            rec["manifold_hausdorff_upper"] = cmp_m.get("hausdorff_upper")
            rec["manifold_hausdorff_converged"] = cmp_m.get("hausdorff_converged")
            rec["manifold_triangles"] = cmp_m.get("ref_triangles")
            rec["time_ratio_eval"] = ratio_or_none(rec.get("g3_ms"), rec.get("manifold_ms")) if ok_m else None
            rec["time_ratio_wall"] = ratio_or_none(rec.get("g3_wall_ms"), rec.get("manifold_ms")) if ok_m else None

            if ok_m and has_nonempty_file(ref_m) and not isinstance(rec.get("manifold_clean"), bool):
                judge_ref_clean(args.dll, ref_m, "manifold", rec, args.timeout + 15, sanitize_roots)

            if not args.skip_cgal and ok_c and has_nonempty_file(ref_c):
                if rec.get("g3_status") == "ok" and has_nonempty_file(g3_mesh):
                    _, cp_out, cp_ms, err_cp, _ = run_dotnet(["dotnet", args.dll, "--compare", str(g3_mesh), str(ref_c)], args.timeout + 15, sanitize_roots)
                    rec["cgal_compare_ms"] = cp_ms
                    if err_cp == "timeout":
                        rec["cgal_compare_err"] = "timeout"
                    else:
                        try:
                            cj = json.loads(cp_out)
                            rec["cgal_clean"] = cj.get("ref_clean") if isinstance(cj.get("ref_clean"), bool) else None
                            rec["cgal_not_clean_reason"] = cj.get("ref_not_clean_reason")
                            rec["cgal_vol_rel_diff"] = cj.get("volume_rel_diff")
                            rec["cgal_hausdorff_lower"] = cj.get("hausdorff_lower")
                            rec["cgal_hausdorff_upper"] = cj.get("hausdorff_upper")
                            rec["cgal_hausdorff_converged"] = cj.get("hausdorff_converged")
                            rec["cgal_triangles"] = cj.get("ref_triangles")
                        except Exception:
                            rec["cgal_compare_err"] = "parse_error"
                else:
                    judge_ref_clean(args.dll, ref_c, "cgal", rec, args.timeout + 15, sanitize_roots)

            record_and_flush(rec)
            print(
                f"[{idx:02d}/{len(rows)}] {mid}: g3={rec.get('g3_status')} clean={rec.get('g3_clean')} "
                f"({rec.get('g3_ms')}ms eval / {rec.get('g3_wall_ms')}ms wall) vs M={rec.get('manifold_ok')} "
                f"({rec.get('manifold_ms')}ms) vol_rel={rec.get('manifold_vol_rel_diff')} "
                f"ratio={rec.get('time_ratio_eval')} unsup={rec.get('unsupported_counts')}",
                flush=True,
            )

    # Always write Markdown at the end (covers all-done --resume runs where every loop iteration skipped).
    write_markdown(args.out_md, sha, scad_ver, args.fn, args.timeout, canary, results)


if __name__ == "__main__":
    main()
