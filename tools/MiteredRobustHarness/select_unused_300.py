#!/usr/bin/env python3
"""Select 300 strictly unused clean Thingi10K models (<= 10,000 tris) for Feature 1 (MeshMiteredOffset).

Excludes every clean-list ID previously used in:
  - Dec 24 full run (#2363): seeded(clean <= 10000, 20261211)[:300]
  - #3134 / #2764 <= 20,000 runs: seeded(clean <= 20000, 20261211)[:450]
  - benchmarks/MeshMiteredOffsetThingi/model_cost_seconds.csv
  - demos/PrintPrep/data/sample_500.csv and sample_50.csv (NOT random_order.csv / web_random_order.csv)
  - All clean-list IDs referenced in mitered docs, benchmark files, and mitered/offset tests
  - All clean-list IDs mentioned in GitHub issues #2363, #3134, #2764, #1806, #2640, #2641, #2642 (if cached in /tmp/issue_*.json/.txt)
  - The 40 models from bughunt-g5-boolean-damage results.csv (if branch exists)

Draws 300 models using SplitMix64(20261228) Fisher-Yates shuffle over the remaining clean <= 10,000 pool.
"""
import csv
import glob
import os
import re
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "data"))
import thingi_pairs as tp

SEED_DEC24 = 20261211
SEED_NEW = 20261228
MAX_TRIS = 10000
TARGET_COUNT = 300
OUT_CSV = os.path.join(HERE, "sample_300_unused.csv")

ID_RE = re.compile(r"\b\d{4,7}\b")


def seeded(ids, seed):
    pool = sorted(ids, key=int)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool


def extract_clean_ids_from_text(text, all_clean_ids):
    return {m for m in ID_RE.findall(text) if m in all_clean_ids}


def extract_csv_ids(path, all_clean_ids):
    out = set()
    if not os.path.exists(path):
        return out
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            for part in line.split(","):
                p = part.strip().strip('"')
                if p in all_clean_ids:
                    out.add(p)
                    break
    return out


def main():
    clean = tp.read_clean()
    tris_map = {k: n for k, n in clean}
    all_clean_ids = set(tris_map.keys())
    clean_10k = [k for k, n in clean if n <= MAX_TRIS]
    clean_20k = [k for k, n in clean if n <= 20000]

    excluded = {}

    def add(name, ids):
        s = set(ids) & all_clean_ids
        excluded[name] = s

    # 1. Dec 24 full run and #3134/#2764 runs
    dec24 = seeded(clean_10k, SEED_DEC24)[:300]
    add("dec24_s10_300", dec24)
    add("s20_450", seeded(clean_20k, SEED_DEC24)[:450])

    # 2. Benchmark cost CSV and PrintPrep samples
    add("model_cost_seconds", extract_csv_ids(os.path.join(ROOT, "benchmarks", "MeshMiteredOffsetThingi", "model_cost_seconds.csv"), all_clean_ids))
    add("printprep_sample_500", extract_csv_ids(os.path.join(ROOT, "demos", "PrintPrep", "data", "sample_500.csv"), all_clean_ids))
    add("printprep_sample_50", extract_csv_ids(os.path.join(ROOT, "demos", "PrintPrep", "data", "sample_50.csv"), all_clean_ids))

    # 3. Repo docs, benchmarks, tests
    doc_globs = [
        "docs/algorithms/MITERED_OFFSET_ALGORITHM.md",
        "docs/internal/research/MITERED_OFFSET_REFLECTION.md",
        "docs/guides/contouring-and-offsets.md",
        "docs/internal/design/MITERED_*.md",
        "benchmarks/MeshMiteredOffsetThingi/*",
        "tests/geometry3Sharp.Tests/**/*Mitered*",
        "tests/geometry3Sharp.Tests/**/*Offset*",
    ]
    doc_ids = set()
    for pat in doc_globs:
        for path in glob.glob(os.path.join(ROOT, pat), recursive=True):
            if os.path.isfile(path) and not path.endswith((".dll", ".exe", ".png")):
                try:
                    with open(path, encoding="utf-8", errors="ignore") as f:
                        doc_ids |= extract_clean_ids_from_text(f.read(), all_clean_ids)
                except OSError:
                    pass
    add("docs_and_tests", doc_ids)

    # 4. Cached GitHub issues
    issue_ids = set()
    for n in (2363, 3134, 2764, 1806, 2640, 2641, 2642):
        for ext in ("json", "txt"):
            p = f"/tmp/issue_{n}.{ext}"
            if os.path.exists(p):
                with open(p, encoding="utf-8", errors="ignore") as f:
                    issue_ids |= extract_clean_ids_from_text(f.read(), all_clean_ids)
    add("github_issues", issue_ids)

    # 5. G5 boolean damage 40 models (from branch if present)
    g5_ids = set()
    try:
        res = subprocess.run(
            ["git", "show", "bughunt-g5-boolean-damage:tests/geometry3Sharp.Tests/BugHuntG5/BooleanDamage/results.csv"],
            cwd=ROOT, capture_output=True, text=True, check=False
        )
        if res.returncode == 0:
            for row in csv.DictReader(res.stdout.splitlines()):
                for col in ("a", "b", "id_a", "id_b"):
                    v = (row.get(col) or "").strip()
                    if v in all_clean_ids:
                        g5_ids.add(v)
            if not g5_ids:
                g5_ids = extract_clean_ids_from_text(res.stdout, all_clean_ids)
    except OSError:
        pass
    add("g5_boolean_damage", g5_ids)

    all_excluded = set().union(*excluded.values())
    excluded_10k = all_excluded & set(clean_10k)
    remaining_10k = [k for k in clean_10k if k not in all_excluded]

    if len(remaining_10k) < TARGET_COUNT:
        sys.exit(f"ERROR: only {len(remaining_10k)} unused clean <= {MAX_TRIS} models left (need {TARGET_COUNT})")

    selected = seeded(remaining_10k, SEED_NEW)[:TARGET_COUNT]

    # Strict verification
    assert len(selected) == TARGET_COUNT
    assert len(set(selected)) == TARGET_COUNT
    assert not (set(selected) & all_excluded), "overlap detected!"
    assert all(tris_map[k] <= MAX_TRIS for k in selected)

    with open(OUT_CSV, "w", newline="") as f:
        f.write(f"# 300 strictly unused clean Thingi10K models (<= {MAX_TRIS} tris) for MeshMiteredOffset robustness (#3134)\n")
        f.write(f"# seed=SplitMix64({SEED_NEW}), excluded_10k={len(excluded_10k)}, remaining_pool={len(remaining_10k)}\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["id", "tris"])
        for k in selected:
            w.writerow([k, tris_map[k]])

    def stats(ids):
        vals = sorted(tris_map[k] for k in ids)
        return {
            "min": vals[0],
            "median": int(statistics.median(vals)),
            "mean": round(statistics.mean(vals)),
            "p90": vals[int(0.9 * (len(vals) - 1))],
            "max": vals[-1],
        }

    print("Exclusion breakdown (total clean IDs / <=10k clean IDs):")
    for name, s in excluded.items():
        print(f"  {name:24s}: {len(s):4d} / {len(s & set(clean_10k)):4d}")
    print(f"Total clean <=10k        : {len(clean_10k)}")
    print(f"Total excluded <=10k     : {len(excluded_10k)}")
    print(f"Remaining unused <=10k   : {len(remaining_10k)}")
    print(f"Selected                 : {len(selected)} (0 overlap with excluded)")
    print(f"Selected tris stats      : {stats(selected)}")
    print(f"Dec24 s10[:300] stats    : {stats(dec24)}")
    print(f"Wrote {OUT_CSV}")


if __name__ == "__main__":
    main()
