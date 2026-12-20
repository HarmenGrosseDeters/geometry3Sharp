#!/usr/bin/env python3
"""Summarize a PrintPrep Stage 1 JSONL run into a pre-registered checks table."""

import argparse
import csv
import json
import math
import sys
from collections import Counter


def percentile(values, p):
    if not values:
        return 0.0
    xs = sorted(values)
    k = (len(xs) - 1) * p
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return xs[int(k)]
    return xs[f] * (c - k) + xs[c] * (k - f)


def load_records(jsonl_path: str):
    by_id = {}
    with open(jsonl_path, encoding="utf-8") as rf:
        for line in rf:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            by_id[rec["model_id"]] = rec
    return by_id


def count_col(records, key):
    return Counter(r.get(key, "Skip") for r in records)


def fmt_counts(counter, keys):
    return " | ".join(str(counter.get(k, 0)) for k in keys)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--jsonl", required=True)
    parser.add_argument("--sample", help="Optional sample CSV to enforce zero silent skips.")
    parser.add_argument("--allow-partial", action="store_true")
    args = parser.parse_args()

    by_id = load_records(args.jsonl)
    if args.sample:
        with open(args.sample, encoding="utf-8") as sf:
            expected_ids = [r["file_id"] for r in csv.DictReader(sf)]
        missing = [i for i in expected_ids if i not in by_id]
        if missing and not args.allow_partial:
            print(f"ERROR: {len(missing)} sample IDs missing from JSONL (first 5: {missing[:5]})", file=sys.stderr)
            return 1
        records = [by_id[i] for i in expected_ids if i in by_id]
    else:
        records = list(by_id.values())

    if not records:
        print("No records found.", file=sys.stderr)
        return 1

    run_id = records[0].get("run_id", "")
    manifest_sha = records[0].get("manifest_sha256", "")
    print(f"# PrintPrep Stage 1 Checks Summary (`{run_id}`)")
    print()
    print(f"- Models accounted for: `{len(records)}`")
    print(f"- Manifest SHA-256: `{manifest_sha}`")
    print()

    cols = ["Pass", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Refused:InputContract", "Timeout", "Exception", "Skip"]
    print("## Stage & Check Counts")
    print()
    print("| Metric | " + " | ".join(cols) + " |")
    print("|---|" + "|".join("---:" for _ in cols) + "|")
    metrics = [
        ("Overall", "overall"),
        ("Load", "load_status"),
        ("Repair", "repair_status"),
        ("Hollow", "hollow_status"),
        ("Slice", "slice_status"),
        ("C1 Repair clean", "c1_repair_clean"),
        ("C1 Hollow clean", "c1_hollow_clean"),
        ("C2 Wall certified", "c2_wall_certified"),
        ("C2 Wall grid margin", "c2_wall_grid_margin"),
        ("C3 Hollow volume (1e-9)", "c3_hollow_volume"),
        ("C4 Slice area (1e-9)", "c4_slice_area"),
        ("C6 Scale 2^k bit-id", "c6_scale_invariance"),
        ("C7 Runtime <= 20s", "c7_runtime"),
    ]
    for label, key in metrics:
        c = count_col(records, key)
        print(f"| {label} | {fmt_counts(c, cols)} |")

    print()
    print("## Timing Distribution (seconds)")
    print()
    print("| Stage | p50 | p95 | max | > 20s |")
    print("|---|---:|---:|---:|---:|")
    for label, key in [
        ("Total", "total_seconds"),
        ("Load", "load_seconds"),
        ("Repair", "repair_seconds"),
        ("Hollow", "hollow_seconds"),
        ("Slice (op)", "slice_seconds"),
        ("Slice Oracle", "slice_oracle_seconds"),
    ]:
        vals = [float(r.get(key, 0.0) or 0.0) for r in records]
        over = sum(1 for v in vals if v > 20.0)
        print(f"| {label} | {percentile(vals, 0.50):.3f} | {percentile(vals, 0.95):.3f} | {max(vals):.3f} | {over} |")

    print()
    print("## Grazing vs Non-Grazing Layers")
    print()
    ng = sum(int(r.get("slice_non_grazing_count", 0) or 0) for r in records)
    gr = sum(int(r.get("slice_grazing_count", 0) or 0) for r in records)
    lf = sum(int(r.get("slice_cut_loop_failures", 0) or 0) for r in records)
    os_cnt = sum(int(r.get("slice_open_spans", 0) or 0) for r in records)
    print(f"- Non-grazing layers checked: `{ng}`")
    print(f"- Grazing layers (reported separately): `{gr}`")
    print(f"- `CutLoopsFailed` layers: `{lf}`")
    print(f"- `FoundOpenSpans` layers: `{os_cnt}`")

    sigs = Counter(r["failure_signature"] for r in records if r.get("failure_signature"))
    print()
    print("## Failure Signatures (by earliest failing stage)")
    print()
    if not sigs:
        print("None.")
    else:
        print("| Signature | Count | Sample IDs |")
        print("|---|---:|---|")
        for sig, cnt in sigs.most_common():
            ids = [r["model_id"] for r in records if r.get("failure_signature") == sig][:5]
            print(f"| `{sig}` | {cnt} | {', '.join(ids)} |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
