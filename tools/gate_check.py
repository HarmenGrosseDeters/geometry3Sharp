#!/usr/bin/env python3
"""The gate list: files that define or run the checks that judge a pull request (docs/internal/qa/ci-and-gates.md 2.8a).

Reads tools/gate_files.txt (`glob | reason` per line) and finds the changed files that match it. `tools/review_triggers.py`
uses it for the checklist class "Gate files" (docs/internal/REVIEW_CHECKLIST.md): a review of a diff that changes a gate file says
whether the change keeps, tightens or loosens a check, and a loosening is the owner's decision. Nothing here fails a PR.

Usage (a helper; exit code 0 always):
    python3 tools/gate_check.py PATH...      # prints the gate files among the paths, with their reason
"""

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GATE_FILES = os.path.join(HERE, "gate_files.txt")


def glob_to_regex(glob):
    """`*` and `?` stay in one path segment; `**/` is any number of directories (also none); `**` is anything."""
    out = []
    i = 0
    while i < len(glob):
        c = glob[i]
        if glob.startswith("**/", i):
            out.append("(?:.*/)?")
            i += 3
        elif glob.startswith("**", i):
            out.append(".*")
            i += 2
        elif c == "*":
            out.append("[^/]*")
            i += 1
        elif c == "?":
            out.append("[^/]")
            i += 1
        else:
            out.append(re.escape(c))
            i += 1
    return re.compile("".join(out) + r"\Z", re.DOTALL)


def parse_gates(text):
    """Return [(glob, reason, regex)]; a malformed line raises ValueError (a broken list must not pass silently)."""
    gates = []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        glob, sep, reason = (part.strip() for part in line.partition("|"))
        if not sep or not glob or not reason:
            raise ValueError(f"gate list line {number}: expected 'glob | reason'")
        if glob.startswith("/") or ".." in glob.split("/"):
            raise ValueError(f"gate list line {number}: the glob must be a repository-relative path")
        gates.append((glob, reason, glob_to_regex(glob)))
    if not gates:
        raise ValueError("the gate list is empty")
    return gates


def load_gates(path=GATE_FILES):
    with open(path, encoding="utf-8") as f:
        return parse_gates(f.read())


def find_hits(gates, files):
    """Return [(file, glob, reason)], one per changed file (the first matching glob), in input order, without duplicates."""
    hits = []
    seen = set()
    for f in files:
        if f in seen:
            continue
        seen.add(f)
        for glob, reason, rx in gates:
            if rx.match(f):
                hits.append((f, glob, reason))
                break
    return hits


def main(argv):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    for f, glob, reason in find_hits(load_gates(), argv[1:]):
        print(f"{f}: {reason} ({glob})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
