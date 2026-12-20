#!/usr/bin/env python3
"""Summarize a PrintPrep Stage 2 JSONL run into checks and failure tables."""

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
    return xs[int(k)] if f == c else xs[f] * (c - k) + xs[c] * (k - f)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--jsonl", required=True)
    parser.add_argument("--sample")
    parser.add_argument("--allow-partial", action="store_true")
    args = parser.parse_args()

    by_id = {}
    with open(args.jsonl, encoding="utf-8") as rf:
        for line in rf:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            by_id[r["model_id"]] = r

    if args.sample:
        with open(args.sample, encoding="utf-8") as sf:
            expected = [row["file_id"] for row in csv.DictReader(sf)]
        missing = [i for i in expected if i not in by_id]
        if missing and not args.allow_partial:
            print(f"ERROR: {len(missing)} IDs missing (first 5: {missing[:5]})", file=sys.stderr)
            return 1
        records = [by_id[i] for i in expected if i in by_id]
    else:
        records = list(by_id.values())

    print(f"# PrintPrep Stage 2 Checks Summary (`{records[0]['run_id']}`)")
    print()
    print(f"- Models accounted for: `{len(records)}`")
    print(f"- Manifest SHA-256: `{records[0]['manifest_sha256']}`")
    print()

    cols = ["Pass", "Pass:ReducedWall", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Timeout", "Exception", "Skip"]
    print("## Stage & Check Counts")
    print()
    print("| Metric | " + " | ".join(cols) + " |")
    print("|---|" + "|".join("---:" for _ in cols) + "|")
    for label, key in [
        ("Overall", "overall"),
        ("Repair (upstream)", "repair_status"),
        ("Hollow (upstream)", "hollow_status"),
        ("Drain holes (ExactBool Diff)", "drain_status"),
        ("Embossed text (ExactBool Union)", "text_status"),
        ("Reducer (PreventSI)", "reduce_status"),
        ("Toolpaths + C5 nesting", "toolpath_status"),
        ("Thin walls (InscribedSphere)", "wall_check_status"),
        ("C7 Runtime <= 20s", "c7_runtime"),
    ]:
        c = Counter(r.get(key, "Skip") for r in records)
        print(f"| {label} | " + " | ".join(str(c.get(k, 0)) for k in cols) + " |")

    print()
    print("## ExactQuantities Bracket Check")
    print()
    drain_br = [r["drain_vol_bracket_ok"] for r in records if r.get("drain_vol_bracket_ok") is not None]
    text_br = [r["text_vol_bracket_ok"] for r in records if r.get("text_vol_bracket_ok") is not None]
    print(f"- Drain holes `[ExactVolumeMin, ExactVolumeMax]` vs `ExactVolumeOracle`: `{sum(drain_br)} / {len(drain_br)}` pass")
    print(f"- Embossed text `[ExactVolumeMin, ExactVolumeMax]` vs `ExactVolumeOracle`: `{sum(text_br)} / {len(text_br)}` pass")

    print()
    print("## Timing Distribution (seconds)")
    print()
    print("| Stage | p50 | p95 | max | > 20s |")
    print("|---|---:|---:|---:|---:|")
    for label, key in [
        ("Total", "total_seconds"),
        ("Drain holes", "drain_seconds"),
        ("Embossed text", "text_seconds"),
        ("Reducer", "reduce_seconds"),
        ("Toolpaths", "toolpath_seconds"),
        ("Wall check", "wall_check_seconds"),
    ]:
        vals = [float(r.get(key, 0.0) or 0.0) for r in records]
        print(f"| {label} | {percentile(vals, 0.50):.3f} | {percentile(vals, 0.95):.3f} | {max(vals):.3f} | {sum(1 for v in vals if v > 20.0)} |")

    sigs = Counter(r["failure_signature"] for r in records if r.get("failure_signature"))
    print()
    print("## Failure Signatures (earliest failing stage)")
    print()
    if not sigs:
        print("None.")
    else:
        print("| Signature | Count | Sample IDs |")
        print("|---|---:|---|")
        for sig, cnt in sigs.most_common():
            ids = [r["model_id"] for r in records if r.get("failure_signature") == sig][:8]
            print(f"| `{sig}` | {cnt} | {', '.join(ids)} |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
