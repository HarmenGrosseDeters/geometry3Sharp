#!/usr/bin/env python3
"""Generate a per-module defect census and summary report from Stage 3 JSONL."""

import argparse
import csv
import json
import math
import sys
from collections import Counter, defaultdict


MODULE_MAP = {
    "load": "StandardMeshReader (io)",
    "repair": "MeshRobustRepair (pkg:repair)",
    "hollow": "MeshOffset (pkg:offset)",
    "drain": "SolidBooleanPipeline Diff (pkg:boolean)",
    "text": "SolidBooleanPipeline Union + PolygonFont2d (pkg:boolean)",
    "reduce": "Reducer (pkg:remesher)",
    "toolpath": "MeshPlaneCut + Clipper2 (pkg:demo)",
    "wall_check": "MeshWallThickness (pkg:demo)",
}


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
    parser.add_argument("--sample", required=True)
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

    with open(args.sample, encoding="utf-8") as sf:
        sample_rows = list(csv.DictReader(sf))
    expected = [row["file_id"] for row in sample_rows]
    missing = [i for i in expected if i not in by_id]
    if missing and not args.allow_partial:
        print(f"ERROR: {len(missing)} IDs missing (first 5: {missing[:5]})", file=sys.stderr)
        return 1
    records = [by_id[i] for i in expected if i in by_id]

    run_id = records[0]["run_id"]
    sha = records[0]["manifest_sha256"]
    print(f"# PrintPrep Stage 3 Defect Census (`{run_id}`)")
    print()
    print(f"- Models accounted for: `{len(records)} / {len(expected)}`")
    print(f"- Manifest SHA-256: `{sha}`")
    print()

    cols = ["Pass", "Pass:ReducedWall", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Timeout", "Exception", "Skip"]
    print("## Stage Counts")
    print()
    print("| Metric | " + " | ".join(cols) + " |")
    print("|---|" + "|".join("---:" for _ in cols) + "|")
    for label, key in [
        ("Overall", "overall"),
        ("Repair (`MeshRobustRepair`)", "repair_status"),
        ("Hollow (`MeshOffset` inward)", "hollow_status"),
        ("Drain holes (`SolidBooleanPipeline` Diff)", "drain_status"),
        ("Embossed text (`PolygonFont2d` + Union)", "text_status"),
        ("`Reducer` (`PreventSI`, `MinQual=0.05`)", "reduce_status"),
        ("Toolpaths (`MeshPlaneCut` + `Clipper2` + `C5`)", "toolpath_status"),
        ("Thin walls (`InscribedSphere`)", "wall_check_status"),
        ("`C7` Runtime `<= 20 s`", "c7_runtime"),
    ]:
        c = Counter(r.get(key, "Skip") for r in records)
        print(f"| {label} | " + " | ".join(str(c.get(k, 0)) for k in cols) + " |")

    print()
    print("## Per-Module Defect & Perf Census")
    print()
    mod_fails = defaultdict(list)
    mod_perf = defaultdict(list)
    for r in records:
        st = r.get("earliest_failure_stage")
        ov = r.get("overall")
        if st and ov in ("Fail", "Timeout", "Exception"):
            mod_fails[st].append((r["model_id"], r.get("failure_signature", "")))
        for pf in r.get("perf_flags", []):
            stage = pf.split(":", 1)[0]
            mod_perf[stage].append((r["model_id"], pf))

    print("| Module | Failures/Timeouts/Exceptions | `> 20 s` Flags | Top Signatures |")
    print("|---|---:|---:|---|")
    for key, name in MODULE_MAP.items():
        fl = mod_fails.get(key, [])
        pl = mod_perf.get(key, [])
        top = Counter(sig for _, sig in fl).most_common(3)
        top_str = ", ".join(f"`{s}` ({n})" for s, n in top) if top else "—"
        print(f"| {name} | {len(fl)} | {len(pl)} | {top_str} |")

    print()
    print("## `ExactQuantities` Bracket & `MeshOffset` Certification")
    print()
    drain_br = [r["drain_vol_bracket_ok"] for r in records if r.get("drain_vol_bracket_ok") is not None]
    text_br = [r["text_vol_bracket_ok"] for r in records if r.get("text_vol_bracket_ok") is not None]
    hollow_ok = [r for r in records if r.get("hollow_offset_status") == "Success"]
    uncert = [r for r in hollow_ok if not r.get("hollow_band_certified")]
    refined = sum(1 for r in hollow_ok if (r.get("hollow_refine_rounds") or 0) > 0)
    finer = sum(1 for r in hollow_ok if r.get("hollow_finer_cell_used"))
    print(f"- Drain holes `[ExactVolumeMin, ExactVolumeMax]` vs `ExactVolumeOracle`: `{sum(drain_br)} / {len(drain_br)}` pass")
    print(f"- Embossed text `[ExactVolumeMin, ExactVolumeMax]` vs `ExactVolumeOracle`: `{sum(text_br)} / {len(text_br)}` pass")
    print(f"- `MeshOffset` inward `BandCertified = false` (counted as `Uncertified`, not `Pass`): `{len(uncert)} / {len(hollow_ok)}` (refined: `{refined}`, finer-cell fallback: `{finer}`)")

    print()
    print("## Timing Distribution (seconds)")
    print()
    print("| Stage | p50 | p95 | max | > 20 s |")
    print("|---|---:|---:|---:|---:|")
    for label, key in [
        ("Total", "total_seconds"),
        ("Drain holes", "drain_seconds"),
        ("Embossed text", "text_seconds"),
        ("`Reducer`", "reduce_seconds"),
        ("Toolpaths", "toolpath_seconds"),
        ("Wall check", "wall_check_seconds"),
    ]:
        vals = [float(r.get(key, 0.0) or 0.0) for r in records]
        print(f"| {label} | {percentile(vals, 0.50):.3f} | {percentile(vals, 0.95):.3f} | {max(vals):.3f} | {sum(1 for v in vals if v > 20.0)} |")

    print()
    print("## Outcome by Input Stratum")
    print()
    strata = sorted({r.get("stratum", "") for r in records})
    scols = ["Pass", "Pass:ReducedWall", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Timeout", "Exception"]
    print("| Stratum | Total | " + " | ".join(scols) + " |")
    print("|---|---:|" + "|".join("---:" for _ in scols) + "|")
    for st in strata:
        sub = [r for r in records if r.get("stratum") == st]
        c = Counter(r.get("overall", "") for r in sub)
        print(f"| `{st}` | {len(sub)} | " + " | ".join(str(c.get(k, 0)) for k in scols) + " |")

    sigs = Counter(r["failure_signature"] for r in records if r.get("failure_signature"))
    print()
    print("## All Failure Signatures (earliest failing stage)")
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
