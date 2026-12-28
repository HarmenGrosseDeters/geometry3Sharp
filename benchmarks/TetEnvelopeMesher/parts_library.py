#!/usr/bin/env python3
"""The FreeCAD parts library (github.com/FreeCAD/FreeCAD-library, its README: every part CC BY 3.0; a file whose folder or FreeCAD model names another licence is left out) as a source of closed CAD exports for #2964. Files are fetched on the runner, used and deleted.
  parts_library.py count <clone>                    licence texts, the STL files and their families: numbers and folder names only
  parts_library.py select <clone> <out.txt>         one random file of each family in random order, at most PER_FOLDER of one group of folders: id, path
A family is a folder and a file name without its numbers, so the sizes of one screw are one family."""
import collections
import hashlib
import io
import os
import random
import re
import subprocess
import sys
import zipfile

BYTES = (5_000, 50_000_000)
LICENCE = re.compile(r"licen[cs]e|copying|copyright|cc[- ]by|creative ?commons|gpl|public domain|non-?commercial|all rights reserved", re.I)
SEED = 2026122705
PER_FOLDER = 8
# folders whose own note names another licence than CC BY or none that is clear: LGPL, CC BY-SA, "cc", a text of their own
OTHER_LICENCE = ("Mechanical Parts/Fasteners/Bolt Clearance Hole Cylinders/", "Mechanical Parts/Mountings/Gantry_plate/", "Medical Parts/Surgical mask strap/", "Medical Parts/01 Biomedical/")


# (the check of a file's licence is that of PR 4406, benchmarks/PartitionRealData/partition.py)
SPEAKS = re.compile(r"licen[cs]e|copying|copyright|\(c\)|\bcc[- ]?(by|0|zero)|creative ?commons|gpl|public domain|non-?commercial|rights reserved", re.I)
FREE = re.compile(r"\bcc[- ]?by\b|creative ?commons[- ]*attribution|\bcc[- ]?(0|zero)\b|public domain", re.I)
OTHER = re.compile(r"gpl|share[- ]?alike|non-?commercial|no-?deriv|by[- ](sa|nc|nd)\b|rights reserved|\bmit\b|\bbsd\b|apache|mozilla|\bmpl\b|\bcern\b|tapr|proprietary", re.I)
NOTE = re.compile(r"licen[cs]e|copying|copyright|readme|notice|attribution", re.I)


def licence_fits(text):
    """CC BY, CC0 and public domain fit; any other word about a licence does not"""
    return not OTHER.search(text) and (not SPEAKS.search(text) or bool(FREE.search(text)))


def model_licence(data):
    """the licence that a FreeCAD model names; "" when it names none, None when it can't be read"""
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as z, z.open("Document.xml") as f:
            m = re.search(rb'<Property name="License"[^>]*>\s*<String value="([^"]*)"', f.read(1 << 26))
    except (OSError, KeyError, RuntimeError, zipfile.BadZipFile):
        return None
    return m.group(1).decode("utf-8", "replace").strip() if m else ""


def not_licensed(clone, path, notes, models):
    """why a file is left out: a note about another licence in its folder or one above, or its model (that of the same name, else each model of the folder) names another one or can't be read. "" if it stays"""
    folder, stem = os.path.dirname(path), os.path.splitext(os.path.basename(path))[0].lower()
    above = [folder[:i] for i in range(1, len(folder) + 1) if folder[i:i + 1] in ("", "/")]
    if any(not licence_fits(blob(clone, n)[:1 << 20].decode("utf-8", "replace")) for f in above for n in notes.get(f, ())):
        return "a note in the folder"
    beside = models.get(folder, [])
    for m in [m for m in beside if os.path.splitext(os.path.basename(m))[0].lower() == stem] or beside:
        v = model_licence(blob(clone, m))
        if v is None:
            return "model not readable"
        if v and (not FREE.search(v) or OTHER.search(v)):
            return f"model says {v[:60]!r}"
    return ""


def blob(clone, path):
    return subprocess.run(["git", "-C", clone, "show", "HEAD:" + path], capture_output=True, check=True).stdout


def files(clone):
    out = subprocess.run(["git", "-C", clone, "ls-tree", "-r", "-l", "-z", "HEAD"], capture_output=True, check=True).stdout.decode("utf-8", "replace")
    for row in out.split("\0"):
        head, _, path = row.partition("\t")
        f = head.split()
        if len(f) == 4 and f[0] in ("100644", "100755") and f[3].isdigit():
            yield path, int(f[3]), f[2]


def family(path):
    folder, name = os.path.split(path)
    stem = re.sub(r"[^a-z]+", " ", os.path.splitext(name)[0].lower()).strip()
    # (a folder per size counts as one too)
    return re.sub(r"[\d.,xX_ -]+", " ", folder.lower()).strip() + "|" + stem


def text(clone, path):
    return subprocess.run(["git", "-C", clone, "show", "HEAD:" + path], capture_output=True, check=True).stdout.decode("utf-8", "replace")


def count(clone):
    print("commit", subprocess.run(["git", "-C", clone, "log", "-1", "--format=%H %cs"], capture_output=True, check=True, text=True).stdout.strip())
    every = [(p, n) for p, n, _ in files(clone)]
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


def select(clone, out):
    fam, notes, models, same_as = (collections.defaultdict(list) for _ in range(4))
    for p, n, sha in files(clone):
        folder, (stem, ext) = os.path.dirname(p), os.path.splitext(os.path.basename(p))
        if folder and ext.lower() in ("", ".txt", ".md", ".rst", ".html") and NOTE.search(stem):
            notes[folder].append(p)
        elif ext.lower() == ".fcstd":
            models[folder].append(p)
        same_as[p] = sha
        if p.lower().endswith(".stl") and BYTES[0] <= n <= BYTES[1] and not p.startswith(OTHER_LICENCE) and "\n" not in p:
            fam[family(p)].append(p)
    r, group, chosen, seen, why = random.Random(SEED), collections.Counter(), [], set(), collections.Counter()
    for k in r.sample(sorted(fam), len(fam)):
        p, g = r.choice(sorted(fam[k])), "/".join(k.split("|")[0].split("/")[:2])
        if group[g] < PER_FOLDER:
            reason = "the same file under another name" if same_as[p] in seen else not_licensed(clone, p, notes, models)
            why[reason or "used"] += 1
            if reason:
                continue
            seen.add(same_as[p])
            group[g] += 1
            chosen.append(p)
    with open(out, "w") as f:
        f.write("".join(f"{int(hashlib.sha256(p.encode()).hexdigest()[:8], 16):010d}\t{p}\n" for p in chosen))
    print(f"{len(fam)} families, {len(chosen)} files chosen from {len(group)} groups of folders")
    print("files looked at:", "; ".join(f"{k} {v}" for k, v in sorted(why.items(), key=lambda x: (-x[1], x[0]))))


if __name__ == "__main__":
    if sys.argv[1] == "select":
        select(sys.argv[2], sys.argv[3])
    else:
        count(sys.argv[2])
