#!/usr/bin/env python3
"""Fast documentation hygiene checks for geometry3Sharp (runs in < 1 s).

Checks:
1. Unresolved git merge conflict markers in all *.md files.
2. Broken relative file links (and out-of-repo paths) in all *.md files.
3. Broken #anchor links in user-facing and navigation Markdown files.
4. Index completeness across docs/, benchmarks/, and tools/ README indexes (fails closed if an index is missing).
5. Table row length limit (<= 500 chars) in user-facing docs (README, docs/README, OPERATIONS, UPSTREAM_CHANGES, docs/guides/, tools/g3cli/, addons/geometry3Sharp.Clipper2/README.md).
6. Paragraph / bullet length limit (<= 700 chars) in user-facing docs, ratcheted against PARAGRAPH_LENGTH_BASELINE (existing violators only shrink; new long paragraphs fail).
7. Root docs/*.md allowlist to keep new docs in their domain subdirectories.

Usage:
    python3 tools/check_docs.py [--root <path>] [--print-paragraph-baseline]
"""

import argparse
import glob
import os
import re
import sys

DOCS_ROOT_ALLOWLIST = frozenset({
    "OPERATIONS.md",
    "PREDICATES.md",
    "README.md",
    "ROBUSTNESS_SWEEP.md",
    "SOURCES.md",
    "UPSTREAM_CHANGES.md",
})

SKIP_DIRS = frozenset({".git", "bin", "obj", "artifacts", "node_modules", "TestResults", "test-results"})

TABLE_LINE_LIMIT = 500
PARAGRAPH_CHAR_LIMIT = 700

# Ratchet baseline of existing user-facing paragraphs/bullets over PARAGRAPH_CHAR_LIMIT.
# Counts may only shrink (or entries be deleted once a file reaches 0).
# Regenerate tightened numbers with: python3 tools/check_docs.py --print-paragraph-baseline
PARAGRAPH_LENGTH_BASELINE = {
    "docs/UPSTREAM_CHANGES.md": 5,
    "docs/guides/analysis-and-queries.md": 2,
    "docs/guides/booleans-and-imprint.md": 61,
    "docs/guides/contouring-and-offsets.md": 11,
    "docs/guides/file-formats.md": 2,
    "docs/guides/geodesics-and-uv.md": 3,
    "docs/guides/meshing-2d-and-tet.md": 9,
    "docs/guides/remeshing-and-deformation.md": 13,
    "docs/guides/terrain-and-pointclouds.md": 2,
    "tools/g3cli/README.md": 1,
    "tools/g3cli/docs/mcp-reference.md": 2,
    "tools/g3cli/docs/mesh-commands.md": 2,
}

CONFLICT_RE = re.compile(r"^(?:<{7}|>{7})(?:\s|$)|^\|{7} ")
LINK_RE = re.compile(r"\]\(([^)]+)\)")
INLINE_CODE_RE = re.compile(r"(`+)(?:(?!\1).)*?\1")
FENCE_OPEN_RE = re.compile(r"^\s*(?:(`{3,})[^`]*$|(~{3,}))")
HEADING_RE = re.compile(r"^#{1,6}(?:\s|$)")
LIST_ITEM_RE = re.compile(r"^(?:[-*+]\s+|\d+\.\s+)")
HR_RE = re.compile(r"^(?:(?:-\s*){3,}|(?:\*\s*){3,}|(?:_\s*){3,})$")


def iter_non_fenced_lines(lines):
    """Yield (1-based line_no, line) for lines outside fenced code blocks (supports indented ``` and ~~~ fences)."""
    fence_char = None
    fence_len = 0
    for idx, line in enumerate(lines, 1):
        m = FENCE_OPEN_RE.match(line)
        if fence_char is None:
            if m:
                marker = m.group(1) or m.group(2)
                fence_char = marker[0]
                fence_len = len(marker)
                continue
            yield idx, line
        else:
            stripped = line.strip()
            if stripped and all(ch == fence_char for ch in stripped) and len(stripped) >= fence_len:
                fence_char = None
                fence_len = 0


def parse_link_destination(raw):
    """Extract destination from Markdown (...) link target, stripping optional angle brackets and title."""
    s = raw.strip()
    if not s:
        return ""
    if s.startswith("<"):
        end = s.find(">")
        if end != -1:
            return s[1:end].strip()
    # Optional title separated by whitespace (e.g. `file.md "title"` or `file.md 'title'`)
    m = re.match(r"^(\S+)(?:\s+[\"'(].*)?$", s)
    if m:
        return m.group(1)
    return s


def slugify_gfm(heading):
    """GitHub Flavored Markdown heading slugifier."""
    h = heading.strip()
    # Strip optional closing ATX hashes (`## Heading ##`)
    h = re.sub(r"\s+#+\s*$", "", h).strip().lower()
    h = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", h)
    h = h.replace("`", "")
    h = re.sub(r"[^\w _-]", "", h, flags=re.UNICODE)
    h = h.replace(" ", "-")
    return h


def collect_markdown_files(root):
    result = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        for fn in sorted(filenames):
            if fn.endswith(".md"):
                result.append(os.path.relpath(os.path.join(dirpath, fn), root).replace("\\", "/"))
    return result


def get_anchors(abs_path, cache):
    key = os.path.normpath(abs_path)
    if key not in cache:
        anchors = set()
        seen = {}
        with open(key, encoding="utf-8") as fh:
            for _, line in iter_non_fenced_lines(fh):
                m = re.match(r"^#{1,6}\s+(.*)$", line)
                if m:
                    s = slugify_gfm(m.group(1))
                    cnt = seen.get(s, 0)
                    seen[s] = cnt + 1
                    anchors.add(s if cnt == 0 else f"{s}-{cnt}")
        cache[key] = anchors
    return cache[key]


def check_conflict_markers(root, md_files):
    errors = []
    for rel in md_files:
        path = os.path.join(root, rel)
        with open(path, encoding="utf-8") as fh:
            for idx, line in enumerate(fh, 1):
                if CONFLICT_RE.match(line):
                    errors.append(f"{rel}:{idx}: unresolved git conflict marker")
    return errors


def anchor_checked_files(root):
    fixed = [
        "README.md",
        "docs/README.md",
        "docs/OPERATIONS.md",
        "docs/internal/QA.md",
        "docs/SOURCES.md",
        "docs/UPSTREAM_CHANGES.md",
        "docs/internal/design/README.md",
        "docs/internal/archive/README.md",
        "tools/README.md",
        "benchmarks/README.md",
        "tools/g3cli/README.md",
    ]
    globs = [
        "docs/guides/*.md",
        "docs/algorithms/*.md",
        "docs/internal/qa/*.md",
        "docs/sources/*.md",
        "tools/g3cli/docs/*.md",
    ]
    files = set()
    for rel in fixed:
        if os.path.isfile(os.path.join(root, rel)):
            files.add(rel)
    for pattern in globs:
        for p in glob.glob(os.path.join(root, pattern)):
            files.add(os.path.relpath(p, root).replace("\\", "/"))
    return files


def check_links(root, md_files):
    errors = []
    root_real = os.path.normpath(os.path.abspath(root))
    anchor_files = anchor_checked_files(root)
    anchor_cache = {}
    for rel in md_files:
        path = os.path.normpath(os.path.join(root_real, rel))
        with open(path, encoding="utf-8") as fh:
            lines = fh.readlines()
        base = os.path.dirname(path)
        check_anchor = rel in anchor_files
        for _, line in iter_non_fenced_lines(lines):
            scrubbed = INLINE_CODE_RE.sub("", line)
            for m in LINK_RE.finditer(scrubbed):
                dest = parse_link_destination(m.group(1))
                if not dest or dest.startswith(("http://", "https://", "mailto:")):
                    continue
                if "#" in dest:
                    rel_target, anchor = dest.split("#", 1)
                else:
                    rel_target, anchor = dest, None
                if rel_target.startswith("/"):
                    errors.append(f"{rel}: absolute filesystem link '{dest}' (use a repository-relative path)")
                    continue
                target = path if not rel_target else os.path.normpath(os.path.join(base, rel_target))
                try:
                    in_repo = os.path.commonpath([root_real, target]) == root_real
                except ValueError:
                    in_repo = False
                if not in_repo:
                    errors.append(f"{rel}: link escapes repository root '{dest}'")
                    continue
                if not os.path.exists(target):
                    rel_disp = os.path.relpath(target, root_real).replace("\\", "/")
                    errors.append(f"{rel}: broken link '{dest}' (missing '{rel_disp}')")
                elif check_anchor and anchor and os.path.isfile(target) and target.endswith(".md"):
                    if anchor not in get_anchors(target, anchor_cache):
                        rel_disp = os.path.relpath(target, root_real).replace("\\", "/")
                        errors.append(f"{rel}: broken anchor '{dest}' (missing #{anchor} in '{rel_disp}')")
    return errors


def _user_facing_files(root):
    targets = [
        "README.md",
        "docs/README.md",
        "docs/OPERATIONS.md",
        "docs/UPSTREAM_CHANGES.md",
        "tools/g3cli/README.md",
        "addons/geometry3Sharp.Clipper2/README.md",
    ]
    for pattern in ("docs/guides/*.md", "tools/g3cli/docs/*.md"):
        for p in sorted(glob.glob(os.path.join(root, pattern))):
            targets.append(os.path.relpath(p, root).replace("\\", "/"))
    return targets


def check_table_row_lengths(root):
    errors = []
    for rel in _user_facing_files(root):
        path = os.path.join(root, rel)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as fh:
            for idx, line in iter_non_fenced_lines(fh):
                stripped = line.rstrip("\r\n")
                if stripped.lstrip().startswith("|") and len(stripped) > TABLE_LINE_LIMIT:
                    errors.append(
                        f"{rel}:{idx}: table row is {len(stripped)} chars (limit {TABLE_LINE_LIMIT}); move detail to a subsection"
                    )
    return errors


def iter_paragraphs(lines):
    """Yield (start_line_no, joined_text) for logical prose paragraphs, list items, and blockquote blocks."""
    buf = []
    start_ln = 0
    prev_ln = 0
    cur_depth = 0
    q_fence_char = None
    q_fence_len = 0
    q_fence_depth = 0

    def flush():
        nonlocal buf, start_ln, cur_depth
        if not buf:
            return None
        res = (start_ln, " ".join(buf))
        buf = []
        start_ln = 0
        cur_depth = 0
        return res

    for idx, raw in iter_non_fenced_lines(lines):
        if prev_ln and idx != prev_ln + 1:
            if buf:
                item = flush()
                if item is not None:
                    yield item
            q_fence_char = None
        prev_ln = idx
        s = raw.strip()
        depth = 0
        while s.startswith(">"):
            depth += 1
            s = s[1:].lstrip()
        if q_fence_char is not None:
            if depth < q_fence_depth:
                q_fence_char = None
            else:
                if s and all(ch == q_fence_char for ch in s) and len(s) >= q_fence_len:
                    q_fence_char = None
                continue
        if depth > 0:
            fm = FENCE_OPEN_RE.match(s)
            if fm:
                item = flush()
                if item is not None:
                    yield item
                marker = fm.group(1) or fm.group(2)
                q_fence_char = marker[0]
                q_fence_len = len(marker)
                q_fence_depth = depth
                continue
        if not s or HEADING_RE.match(s) or s.startswith("|") or HR_RE.match(s):
            item = flush()
            if item is not None:
                yield item
            continue
        if (buf and depth != cur_depth) or LIST_ITEM_RE.match(s):
            item = flush()
            if item is not None:
                yield item
            cur_depth = depth
            start_ln = idx
            buf.append(s)
        else:
            if not buf:
                cur_depth = depth
                start_ln = idx
            buf.append(s)
    item = flush()
    if item is not None:
        yield item


def measure_long_paragraphs(root, limit=PARAGRAPH_CHAR_LIMIT):
    """Return {rel_path: [(line_no, char_len), ...]} for user-facing files with paragraphs above limit."""
    counts = {}
    for rel in _user_facing_files(root):
        path = os.path.join(root, rel)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as fh:
            viols = [(ln, len(text)) for ln, text in iter_paragraphs(fh) if len(text) > limit]
        if viols:
            counts[rel] = viols
    return counts


def check_paragraph_lengths(root, baseline=None, limit=PARAGRAPH_CHAR_LIMIT):
    errors = []
    allowed = PARAGRAPH_LENGTH_BASELINE if baseline is None else baseline
    long_by_file = measure_long_paragraphs(root, limit=limit)
    for rel in sorted(long_by_file):
        viols = long_by_file[rel]
        cap = allowed.get(rel, 0)
        if len(viols) > cap:
            sample = ", ".join(f"L{ln} ({length}c)" for ln, length in viols[:5])
            if len(viols) > 5:
                sample += f", ... (+{len(viols) - 5} more)"
            errors.append(
                f"{rel}: {len(viols)} paragraph(s) over {limit} chars (baseline {cap}): {sample}; "
                f"split into shorter bullets/subsections or move derivations to docs/internal/design/"
            )
    return errors


def _contains_index_entry(text, item):
    pattern = r"(?:^|[^A-Za-z0-9_/-])" + re.escape(item) + r"(?:$|[^A-Za-z0-9_.-])"
    return re.search(pattern, text) is not None


def check_index_completeness(root):
    errors = []

    def require_indexed(index_rel, expected_items):
        if not expected_items:
            return
        idx_path = os.path.join(root, index_rel)
        if not os.path.isfile(idx_path):
            errors.append(f"{index_rel}: missing index file (expected {len(expected_items)} entries)")
            return
        with open(idx_path, encoding="utf-8") as fh:
            txt = fh.read()
        for item in sorted(expected_items):
            if not _contains_index_entry(txt, item):
                errors.append(f"{index_rel}: missing index entry for '{item}'")

    # Subdirectory README indexes listing sibling *.md files
    for subdir in ("docs/algorithms", "docs/internal/qa", "docs/sources", "docs/internal/perf", "docs/internal/research"):
        d = os.path.join(root, subdir)
        if os.path.isdir(d):
            items = [f for f in os.listdir(d) if f.endswith(".md") and f != "README.md"]
            require_indexed(f"{subdir}/README.md", items)

    # docs/internal/design/README.md lists every file in docs/internal/design/
    design_dir = os.path.join(root, "docs/internal/design")
    if os.path.isdir(design_dir):
        items = [f for f in os.listdir(design_dir) if f != "README.md" and os.path.isfile(os.path.join(design_dir, f))]
        require_indexed("docs/internal/design/README.md", items)

    # docs/internal/archive/README.md lists every archived *.md under docs/internal/archive/ (at any depth)
    archive_dir = os.path.join(root, "docs/internal/archive")
    if os.path.isdir(archive_dir):
        items = []
        for dirpath, dirnames, filenames in os.walk(archive_dir):
            dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
            for fn in sorted(filenames):
                if fn.endswith(".md"):
                    rel = os.path.relpath(os.path.join(dirpath, fn), archive_dir).replace("\\", "/")
                    if rel != "README.md":
                        items.append(rel)
        require_indexed("docs/internal/archive/README.md", items)

    # docs/guides/*.md listed in docs/OPERATIONS.md (except upstream-history-and-tutorials.md, indexed in docs/README.md)
    guides_dir = os.path.join(root, "docs/guides")
    if os.path.isdir(guides_dir):
        guide_files = [f for f in os.listdir(guides_dir) if f.endswith(".md")]
        ops_guides = [f"guides/{f}" for f in guide_files if f != "upstream-history-and-tutorials.md"]
        require_indexed("docs/OPERATIONS.md", ops_guides)
        if "upstream-history-and-tutorials.md" in guide_files:
            require_indexed("docs/README.md", ["guides/upstream-history-and-tutorials.md"])

    # tools/g3cli/docs/*.md listed in tools/g3cli/README.md
    g3cli_docs = os.path.join(root, "tools/g3cli/docs")
    if os.path.isdir(g3cli_docs):
        items = [f"docs/{f}" for f in os.listdir(g3cli_docs) if f.endswith(".md")]
        require_indexed("tools/g3cli/README.md", items)

    # benchmarks/*/README.md listed in benchmarks/README.md
    bench_readmes = [
        os.path.basename(os.path.dirname(p)) + "/README.md"
        for p in glob.glob(os.path.join(root, "benchmarks", "*", "README.md"))
    ]
    require_indexed("benchmarks/README.md", bench_readmes)

    # tools/*/README.md listed in tools/README.md
    tool_readmes = [
        os.path.basename(os.path.dirname(p)) + "/README.md"
        for p in glob.glob(os.path.join(root, "tools", "*", "README.md"))
    ]
    require_indexed("tools/README.md", tool_readmes)

    return errors


def check_docs_root_allowlist(root):
    errors = []
    docs_dir = os.path.join(root, "docs")
    if not os.path.isdir(docs_dir):
        return errors
    for fn in sorted(os.listdir(docs_dir)):
        if fn.endswith(".md") and fn not in DOCS_ROOT_ALLOWLIST:
            errors.append(
                f"docs/{fn}: unexpected file in docs/ root; place new docs in docs/guides/, docs/algorithms/, docs/internal/design/, docs/internal/qa/, docs/sources/, docs/internal/perf/, docs/internal/research/, or docs/internal/archive/"
            )
    return errors


NAMES_LINE_RE = re.compile(r"^\*\*Names\*\*")
TYPE_DECL_RE = re.compile(r"\b(?:class|struct|enum|interface|record)\s+(\w+)")
NAMES_SKIP_TOP = ("tests", "benchmarks", "tools")


def _library_sources(root):
    texts = {}
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS and not (dirpath == root and d in NAMES_SKIP_TOP)]
        for fn in filenames:
            if fn.endswith(".cs"):
                full = os.path.join(dirpath, fn)
                with open(full, encoding="utf-8", errors="replace") as fh:
                    texts[full] = fh.read()
    return texts


def check_named_code(root, md_files=None):
    """A line starting with **Names** lists code names in backticks; each must exist.

    A plain name must occur as a word in the library sources. A dotted name Type.Member must
    have Type declared as class/struct/enum/interface/record, and Member (and any further
    part) must occur as a word in the files that declare Type (partial classes included).
    Only Markdown that has such a line is read, so the library sources load lazily.
    """
    errors = []
    texts = None
    decl = None
    for rel in (md_files if md_files is not None else collect_markdown_files(root)):
        path = os.path.join(root, rel)
        try:
            with open(path, encoding="utf-8") as fh:
                lines = fh.read().splitlines()
        except OSError:
            continue
        names = [tok for line in lines if NAMES_LINE_RE.match(line) for tok in re.findall(r"`([^`]+)`", line)]
        if not names:
            continue
        if texts is None:
            texts = _library_sources(root)
            decl = {}
            for f, t in texts.items():
                for m in TYPE_DECL_RE.finditer(t):
                    decl.setdefault(m.group(1), set()).add(f)
        for name in sorted(set(names)):
            parts = [p for p in re.sub(r"\(.*\)", "", name).split(".") if p]
            if not parts:
                continue
            if len(parts) == 1:
                ok = any(re.search(r"\b" + re.escape(parts[0]) + r"\b", t) for t in texts.values())
                if not ok:
                    errors.append(f"{rel}: named code `{name}` not found in the library sources")
                continue
            if parts[0] not in decl:
                errors.append(f"{rel}: named code `{name}`: type `{parts[0]}` is not declared in the library sources")
                continue
            body = "\n".join(texts[f] for f in sorted(decl[parts[0]]))
            for part in parts[1:]:
                if not re.search(r"\b" + re.escape(part) + r"\b", body):
                    errors.append(f"{rel}: named code `{name}`: `{part}` not found in the files that declare `{parts[0]}`")
    return errors


def run_checks(root, paragraph_baseline=None):
    md_files = collect_markdown_files(root)
    errors = []
    errors.extend(check_conflict_markers(root, md_files))
    errors.extend(check_links(root, md_files))
    errors.extend(check_table_row_lengths(root))
    errors.extend(check_paragraph_lengths(root, baseline=paragraph_baseline))
    errors.extend(check_index_completeness(root))
    errors.extend(check_docs_root_allowlist(root))
    errors.extend(check_named_code(root, md_files))
    return md_files, errors


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check Markdown documentation hygiene.")
    parser.add_argument("--root", default=".", help="Repository root directory (default: .)")
    parser.add_argument(
        "--print-paragraph-baseline",
        action="store_true",
        help="Print current user-facing paragraph-length counts as a PARAGRAPH_LENGTH_BASELINE dict and exit.",
    )
    args = parser.parse_args(argv)
    root = os.path.abspath(args.root)
    if args.print_paragraph_baseline:
        long_by_file = measure_long_paragraphs(root)
        print("PARAGRAPH_LENGTH_BASELINE = {")
        for rel in sorted(long_by_file):
            print(f'    "{rel}": {len(long_by_file[rel])},')
        print("}")
        return 0
    md_files, errors = run_checks(root)
    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        print(f"check_docs: {len(errors)} error(s) across {len(md_files)} markdown files.", file=sys.stderr)
        return 1
    print(f"check_docs: OK ({len(md_files)} markdown files checked).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
