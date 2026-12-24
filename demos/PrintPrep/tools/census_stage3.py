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
    "reduce": "Reducer (pkg:remesher)",
    "toolpath": "MeshPlaneCut + Clipper2 (pkg:demo)",
    "wall_check": "MeshWallThickness (pkg:demo)",
    "usability": "Placement of holes (pkg:demo)",
}


def percentile(values, p):
    if not values:
        return 0.0
    xs = sorted(values)
    k = (len(xs) - 1) * p
    f = math.floor(k)
    c = math.ceil(k)
    return xs[int(k)] if f == c else xs[f] * (c - k) + xs[c] * (k - f)


def wilson(k, n, z=1.96):
    """95 % interval of a share k / n."""
    if n == 0:
        return 0.0, 1.0
    p = k / n
    mid, half = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (mid - half) / (1 + z * z / n), (mid + half) / (1 + z * z / n)


# the reasons of PrintableCheck that come after the thickness was measured and before it decides
SHAPE_REASONS = ("shape_not_measured", "shape_lost", "detail_lost", "large_cap", "shape_added")
MAX_THIN_AREA = 0.05   # PrintableCheck.MaxThinArea
MIN_SOLID = 0.5        # VisibleSurface.MinSolid


def printable_at(r, key):
    """The verdict with the thin share of another scale reading: shape and cleanliness do not change."""
    if r.get("printable"):
        ok = True
    else:
        ok = r.get("not_printable_reason") == "too_thin"
    return ok and r.get(key) is not None and r[key] <= MAX_THIN_AREA


CORRECTED = ("printable", "printable_scaled", "printable_thickened", "printable_scaled_thickened")
WRAPPED = ("printable_wrapped", "printable_scaled_wrapped")
HIDDEN = ("wrapped_visible_kept_strict", "scaled_wrapped_visible_kept_strict")   # every limit holds but for surface hidden inside


def by_skin(r, keys=WRAPPED + HIDDEN):
    """One of the skins passes and, where its volume was measured (#3248, comment 7981972918), the solid is in it. Old rows have no volume."""
    def solid(key):
        volume = "scaled_wrapped_volume" if key.startswith(("printable_scaled", "scaled")) else "wrapped_volume"
        return volume not in r or (r[volume] or {}).get("verdict") == "kept"
    return any(r.get(k) and solid(k) for k in keys)


def by_open_shell(r):
    """A skin that is refused only because it is no solid, and the file is open there (OpenSpace.cs)."""
    return any(r.get(k) and (r.get(("scaled_" if "scaled" in k else "") + "wrapped_volume_behind_gaps") or {}).get("verdict") == "kept" for k in WRAPPED + HIDDEN)


def in_c(r, flat_side, skins=WRAPPED + HIDDEN):
    # (a repaired part that lacks only hidden surface: no pass by the rule before 2026-12-22, like such a skin)
    hidden_gone = skins != WRAPPED and r.get("printable_hidden_gone")
    return any(r.get(k) for k in CORRECTED) or by_skin(r, skins) or bool(hidden_gone) or bool(flat_side and r.get("printable_flat_cap"))


def solids_lines(records, missing, rate):
    """Web models only: files whose visible surface bounds no solid (open sheets, cards) are counted apart. An unreadable or missing one stays in."""
    if not any(str(r.get("stratum", "")).startswith("web-") for r in records):
        return []
    sheet = lambda r: r.get("solid_share") is not None and r["solid_share"] < MIN_SOLID
    counted = [r for r in records if not r.get("left_out")]
    solids, sheets = [r for r in counted if not sheet(r)], [r for r in counted if sheet(r)]
    return [f"- **A over the files that are solids (at least half of the visible surface bounds a solid): {rate(sum(1 for r in solids if r.get('printable')), len(solids) + len(missing))}**",
            f"- A over the files that are none (open sheets): {rate(sum(1 for r in sheets if r.get('printable')), len(sheets))}"]


def printable_section(records, missing):
    """Markdown of the two registered numbers (#3248). A model without a row counts as not printable: its shard died or the fetch failed."""
    rate = lambda k, n: "{} / {} = {:.1f} % (95 %: {:.1f} to {:.1f} %)".format(k, n, 100.0 * k / max(n, 1), *(100 * x for x in wilson(k, n)))
    left = [r for r in records if r.get("left_out")]
    counted = [r for r in records if not r.get("left_out")]
    n = len(counted) + len(missing)
    a = [r for r in counted if r.get("printable")]
    b = Counter(r.get("overall", "") for r in counted)
    solid_only = bool(counted) and all(r.get("overall") in ("Skip", "Fail", "Timeout", "Exception") and r.get("cavities") is None for r in counted)
    out = ["## Printable", "",
           f"- **A, printable as a solid part: {rate(len(a), n)}**",
           *([f"- **C1, printable after scaling thin parts up to at most 200 mm: {rate(sum(1 for r in counted if r.get('printable') or r.get('printable_scaled')), n)}**"]
             if any(r.get("printable_scaled") is not None for r in counted) else []),
           *([f"- C2, printable after thickening the thin walls at the file's size, no scaling: {rate(sum(1 for r in counted if r.get('printable') or r.get('printable_thickened')), n)}",
              f"- **C, printable after scaling or thickening: {rate(sum(1 for r in counted if any(r.get(k) for k in CORRECTED)), n)}**"]
             if any(r.get("printable_thickened") is not None for r in counted) else []),
           *([f"- C3, printable with a closed skin of 0.21 mm around the raw file (a part below 100 mm also at 100 mm): {rate(sum(1 for r in counted if r.get('printable') or by_skin(r, WRAPPED)), n)}",
              f"- **C, printable after scaling, thickening or the skin; surface hidden inside does not count as lost (looked at from 2,048 directions): {rate(sum(in_c(r, False) for r in counted), n)}**",
              f"- **C, and a flat missing bottom may be closed (a change of the rule on 2026-12-23, no progress of the code): {rate(sum(in_c(r, True) for r in counted), n)}**",
              *([f"- Open files that would print as thin-walled shells (no solids, not in C): {sum(not in_c(r, True) and by_open_shell(r) for r in counted)}; C with them: {rate(sum(in_c(r, True) or by_open_shell(r) for r in counted), n)}"]
                if any(r.get(k) for r in counted for k in ("wrapped_volume_behind_gaps", "scaled_wrapped_volume_behind_gaps")) else []),
              f"- C by the rule before 2026-12-22 (hidden surface counts as lost), for comparison with older numbers: {rate(sum(in_c(r, False, WRAPPED) for r in counted), n)}",
              f"- Not in C because the skin leaves the solid empty, or no reference for it can be trusted: {sum(1 for r in counted if not in_c(r, False) and any(r.get(k) for k in WRAPPED + HIDDEN))}",
              f"- Not in C, but in it if 64 directions decided what is hidden: {sum(1 for r in counted if not any(r.get(k) for k in CORRECTED + WRAPPED + HIDDEN) and any(r.get(k) for k in ('wrapped_visible_kept', 'scaled_wrapped_visible_kept')))}",
              "- The corrections have time limits (60 s, the offset 120 s), so a slower runner can lose some of them. A has none of them."]
             if any(r.get("printable_wrapped") is not None for r in counted) else []),
           *solids_lines(records, missing, rate),
           *([f"- A without any thin feature (wire, leg or wall patch below 0.4 mm that reaches more than 2 mm, or 3 sample distances on a large part, from thick material): {rate(sum(1 for r in a if not r['thin_feature']), n)}"]
             if any("thin_feature" in r for r in counted) else []),
           *([f"- A with the shape tolerance from the smaller of the input's and the result's diagonal (debris far away widens the input's): {rate(sum(1 for r in a if r['shape_kept_at_result_size']), n)}"]
             if any("shape_kept_at_result_size" in r for r in counted) else []),
           f"- A without models that have a part off the bed (they need supports): {rate(sum(1 for r in a if not r.get('parts_off_bed')), n)}",
           *([] if solid_only else [f"- B, whole chain `Pass` (hollow, drain holes, toolpaths): {rate(b['Pass'], n)}; `Pass:ReducedWall` beside it: {b['Pass:ReducedWall']}"]),
           f"- Left out: {len(left)} (" + (", ".join(f"{k} {v}" for k, v in sorted(Counter(r["left_out"] for r in left).items())) or "none") + ("; IDs " + ", ".join(r["model_id"] for r in left[:20]) if left else "") + f"); A over all files: {rate(len(a), n + len(left))}",
           f"- Without a row (counted as not printable): {len(missing)}" + (f" ({', '.join(missing[:8])})" if missing else ""),
           f"- Files read as 100 mm because of an unlikely size: {sum(1 for r in counted if r.get('rescaled'))} of {len(counted)}",
           f"- A with the wall limit read at another size, every part 100 mm: {rate(sum(printable_at(r, 'thin_area_solid_100mm') for r in counted), n)}; 200 mm: {rate(sum(printable_at(r, 'thin_area_solid_200mm') for r in counted), n)}",
           f"- Printable with several parts: {sum(1 for r in a if (r.get('parts') or 0) > 1)}, with a part off the bed (supports): {sum(1 for r in a if (r.get('parts_off_bed') or 0) > 0)}, with closed voids: {sum(1 for r in a if (r.get('voids_in_solid') or 0) > 0)}",
           ""]
    why = Counter(r.get("not_printable_reason") or "unknown" for r in counted if not r.get("printable"))
    if missing:
        why["no_row"] = len(missing)
    if why:
        out += ["| Why not printable | Models | Share of all counted | of them open inputs | also too thin | Sample IDs |", "|---|---:|---:|---:|---:|---|"]
        for reason, k in why.most_common():
            sub = [r for r in counted if not r.get("printable") and (r.get("not_printable_reason") or "unknown") == reason]
            thin = sum(1 for r in sub if (r.get("thin_area_solid") or 0) > MAX_THIN_AREA) if reason in SHAPE_REASONS else 0
            ids = [r["model_id"] for r in sub][:8] or missing[:8]
            out.append(f"| `{reason}` | {k} | {100.0 * k / max(n, 1):.1f} % | {sum(1 for r in sub if r.get('input_open'))} | {thin} | {', '.join(ids)} |")
        out.append("")
    issues = Counter(i for r in counted for i in r.get("usability_issues") or [])
    # (not drain_status: it stays Skip where no hole could be placed, and those rows end as Unusable)
    reached = sum(1 for r in counted if r.get("cavities") is not None)
    if reached:
        out.append(f"- Whole chain `Unusable`: {b['Unusable']} of {reached} that reached the drain step" + (" (" + ", ".join(f"{k} {v}" for k, v in issues.most_common()) + ")" if issues else ""))
    mem = [r["peak_memory_mb"] for r in records if r.get("peak_memory_mb")]
    if mem:
        out.append(f"- Peak memory per model: p50 {percentile(mem, 0.5):.0f} MB, p95 {percentile(mem, 0.95):.0f} MB, max {max(mem):.0f} MB")
    ms, ts = (sum(r.get(k) or 0.0 for r in records) for k in ("measure_seconds", "total_seconds"))
    out.append(f"- Time: chain {ts:.0f} s, measurement of the verdict {ms:.0f} s")
    return "\n".join(out)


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

    if any("left_out" in r for r in records):   # rows since printprep-v2
        print(printable_section(records, missing))
        print()

    cols = ["Pass", "Pass:ReducedWall", "Unusable", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Timeout", "Exception", "Skip"]
    print("## Stage Counts")
    print()
    print("| Metric | " + " | ".join(cols) + " |")
    print("|---|" + "|".join("---:" for _ in cols) + "|")
    for label, key in [
        ("Overall", "overall"),
        ("Repair (`MeshRobustRepair`)", "repair_status"),
        ("Hollow (`MeshOffset` inward)", "hollow_status"),
        ("Drain holes (`SolidBooleanPipeline` Diff)", "drain_status"),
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
        if st and ov in ("Fail", "Timeout", "Exception", "Unusable"):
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
    hollow_ok = [r for r in records if r.get("hollow_offset_status") == "Success"]
    uncert = [r for r in hollow_ok if not r.get("hollow_band_certified")]
    refined = sum(1 for r in hollow_ok if (r.get("hollow_refine_rounds") or 0) > 0)
    finer = sum(1 for r in hollow_ok if r.get("hollow_finer_cell_used"))
    print(f"- Drain holes `[ExactVolumeMin, ExactVolumeMax]` vs `ExactVolumeOracle`: `{sum(drain_br)} / {len(drain_br)}` pass")
    print(f"- `MeshOffset` inward `BandCertified = false` (counted as `Uncertified`, not `Pass`): `{len(uncert)} / {len(hollow_ok)}` (refined: `{refined}`, finer-cell fallback: `{finer}`)")

    print()
    print("## Timing Distribution (seconds)")
    print()
    print("| Stage | p50 | p95 | max | > 20 s |")
    print("|---|---:|---:|---:|---:|")
    for label, key in [
        ("Total", "total_seconds"),
        ("Repair", "repair_seconds"),
        ("Verdict (not in the total)", "measure_seconds"),
        ("Drain holes", "drain_seconds"),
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
    scols = ["Pass", "Pass:ReducedWall", "Unusable", "Uncertified", "Fail", "Refused:TooThin", "Refused:NotResolved", "Refused:GridTooLarge", "Timeout", "Exception"]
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
