#!/usr/bin/env python3
"""The FreeCAD parts library (github.com/FreeCAD/FreeCAD-library, its README: every part CC BY 3.0) as a source of closed CAD exports for #2964. Files are fetched on the runner, used and deleted.
  parts_library.py count <clone without files>      licence texts, the STL files and their families: numbers and folder names only
A family is a folder and a file name without its numbers, so the sizes of one screw are one family."""
import collections
import os
import re
import subprocess
import sys

BYTES = (5_000, 50_000_000)
LICENCE = re.compile(r"licen[cs]e|copying|copyright|cc[- ]by|creative ?commons|gpl|public domain|non-?commercial|all rights reserved", re.I)


def files(clone):
    out = subprocess.run(["git", "-C", clone, "ls-tree", "-r", "-l", "-z", "HEAD"], capture_output=True, check=True).stdout.decode("utf-8", "replace")
    for row in out.split("\0"):
        head, _, path = row.partition("\t")
        f = head.split()
        if len(f) == 4 and f[0] in ("100644", "100755") and f[3].isdigit():
            yield path, int(f[3])


def family(path):
    folder, name = os.path.split(path)
    stem = re.sub(r"[^a-z]+", " ", os.path.splitext(name)[0].lower()).strip()
    # (a folder per size counts as one too)
    return re.sub(r"[\d.,xX_ -]+", " ", folder.lower()).strip() + "|" + stem


def text(clone, path):
    return subprocess.run(["git", "-C", clone, "show", "HEAD:" + path], capture_output=True, check=True).stdout.decode("utf-8", "replace")


def count(clone):
    print("commit", subprocess.run(["git", "-C", clone, "log", "-1", "--format=%H %cs"], capture_output=True, check=True, text=True).stdout.strip())
    every = list(files(clone))
    kinds = collections.Counter(os.path.splitext(p)[1].lower() for p, _ in every)
    print("files by kind:", kinds.most_common(15))
    stl = [(p, n) for p, n in every if p.lower().endswith(".stl")]
    fit = [(p, n) for p, n in stl if BYTES[0] <= n <= BYTES[1]]
    fam = collections.defaultdict(list)
    for p, n in fit:
        fam[family(p)].append(p)
    folders = {os.path.dirname(p) for p, _ in fit}
    print(f"STL files {len(stl)}, of 5 KB to 50 MB {len(fit)}, families {len(fam)}, folders {len(folders)}, families with more than one file {sum(len(v) > 1 for v in fam.values())}, largest {max(map(len, fam.values()), default=0)}")
    print("families per top folder:", collections.Counter(k.split("/")[0].split("|")[0] for k in fam).most_common(30))
    print("families per second folder:", collections.Counter("/".join(k.split("|")[0].split("/")[:2]) for k in fam).most_common(60))
    for p, n in every:
        name = os.path.basename(p).lower()
        if n < 200_000 and (re.search(r"licen[cs]e|copying|copyright|readme|notice|attribution", name) and os.path.splitext(name)[1] in ("", ".txt", ".md", ".rst", ".html")):
            hits = [x.strip()[:220] for x in text(clone, p).splitlines() if LICENCE.search(x)][:6]
            print("LICENCE", p[:150], n, hits)


if __name__ == "__main__":
    count(sys.argv[2])
