#!/usr/bin/env python3
"""Apply each PR #4750 hand-mutant one at a time and assert MeshAttributeBakerPbrTests kills it."""
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PBR_CS = os.path.join(ROOT, "mesh_ops", "MeshAttributeBaker.Pbr.cs")
BAKER_CS = os.path.join(ROOT, "mesh_ops", "MeshAttributeBaker.cs")

# Each mutant: (id, description, rel_path, target_substring, replacement_substring)
MUTANTS = [
    (
        "M01_review1_2_differ_certain",
        "Remove layerUncertain=true when outer.Tid != pbrHitTid differs from closest hit",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (diffFromClosest)\n                    layerUncertain = true;",
        "if (diffFromClosest)\n                    { }",
    ),
    (
        "M02_review3_invisible_closest",
        "Remove anchorSkippedInvisible uncertainty flag",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (anchorSkippedInvisible && visCount >= 1)\n                layerUncertain = true;",
        "if (anchorSkippedInvisible && visCount >= 1)\n                { }",
    ),
    (
        "M03_single_textured_mat_skipped",
        "Skip overlapping-layer check whenever SourceMaterials.Count == 1 even if textured",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "return mats.Count == 1\n                && mats[0].BaseColorTexture == null\n                && mats[0].MetallicRoughnessTexture == null\n                && mats[0].EmissiveTexture == null;",
        "return mats.Count == 1;",
    ),
    (
        "M04_blend_alpha_skip_removed",
        "Remove Blend alpha <= 0.01 invisible skip",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "|| (mat.AlphaMode == PbrAlphaMode.Blend && bc.w <= 0.01)",
        "|| (false)",
    ),
    (
        "M05_mr_compare_removed",
        "Remove MetallicRoughness comparison in PbrValuesDiffer",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (wantMr) {\n                if (Math.Abs(a.Roughness - b.Roughness)",
        "if (false && wantMr) {\n                if (Math.Abs(a.Roughness - b.Roughness)",
    ),
    (
        "M06_emissive_compare_removed",
        "Remove Emissive comparison in PbrValuesDiffer",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (wantEmissive) {\n                if (Math.Abs(BakeTexture.LinearToSrgbUnit(a.Emissive.x)",
        "if (false && wantEmissive) {\n                if (Math.Abs(BakeTexture.LinearToSrgbUnit(a.Emissive.x)",
    ),
    (
        "M07_color_tolerance_20_255",
        "Loosen LayerColorTolerance from 2/255 to 20/255",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "const double LayerColorTolerance = 2.0 / 255.0;",
        "const double LayerColorTolerance = 20.0 / 255.0;",
    ),
    (
        "M08_max_ray_dist_cap_removed",
        "Remove MaxRayDistance cap on layerDistLocal",
        "mesh_ops/MeshAttributeBaker.cs",
        "layerDistLocal = MaxRayDistance > 0.0 ? Math.Min(maxRayDistLocal, baseLayerDist) : baseLayerDist;",
        "layerDistLocal = baseLayerDist;",
    ),
    (
        "M09_ownership_radius_2x_gap",
        "Widen ownership radius from 0.5 * gap to 2.0 * gap",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "double halfGap = 0.5 * gapFromAnchor;",
        "double halfGap = 2.0 * gapFromAnchor;",
    ),
    (
        "M10_custom_bary_dropped",
        "Drop customBary and fall back to closest-point barycentrics on outer.Tid",
        "mesh_ops/MeshAttributeBaker.cs",
        "if (hasCustomBary) {",
        "if (false && hasCustomBary) {",
    ),
    (
        "M11_anchor_fallback_removed",
        "Remove anchor fallback when closest triangle is off the normal line",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (!foundAnchor) {",
        "if (false && !foundAnchor) {",
    ),
    (
        "M12_grazing_threshold_0_9",
        "Raise grazing threshold from 0.25 to 0.9 (both visitor and candidate index)",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "bool same = dot >= 0.25;",
        "bool same = dot >= 0.9;",
    ),
    (
        "M13_backface_lower_bound_removed",
        "Remove lower bound (sBack > loS) in back-face guard",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (sBack > loS && sBack < hiS) {",
        "if (sBack < hiS) {",
    ),
    (
        "M14_candidate_fastpath_wrong_skip",
        "Break CSR candidate fast path by returning early when sCount == 2",
        "mesh_ops/MeshAttributeBaker.Pbr.cs",
        "if (sCount < 2)\n                    return;",
        "if (sCount <= 2)\n                    return;",
    ),
]


def run(cmd):
    return subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def main():
    out_json = sys.argv[1] if len(sys.argv) > 1 else "mutant_report.json"
    only = [x.strip() for x in sys.argv[2].split(",") if x.strip()] if len(sys.argv) > 2 else []
    selected = [m for m in MUTANTS if not only or any(m[0].startswith(p) for p in only)]
    results = []
    survivors = 0

    for mid, desc, rel_path, target, repl in selected:
        abs_path = os.path.join(ROOT, rel_path)
        with open(abs_path, "r", encoding="utf-8") as f:
            orig = f.read()
        count = orig.count(target)
        expected = 2 if mid == "M12_grazing_threshold_0_9" else 1
        if count != expected:
            print(f"[ERROR] {mid}: expected {expected} match(es) for target in {rel_path}, got {count}")
            results.append({"id": mid, "desc": desc, "killed": False, "error": f"match_count={count}"})
            survivors += 1
            continue

        mutated = orig.replace(target, repl)
        try:
            with open(abs_path, "w", encoding="utf-8") as f:
                f.write(mutated)
            p = run([
                "dotnet", "test", "tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj",
                "-c", "Release", "--no-restore", "-p:RunAnalyzers=false",
                "--filter", "FullyQualifiedName~MeshAttributeBakerPbrTests",
            ])
            failed_tests = sorted(set(re.findall(r"Failed\s+(geometry3Sharp\.Tests\.[^\s\[]+)", p.stdout)))
            killed = p.returncode != 0 and len(failed_tests) > 0
            if not killed:
                survivors += 1
                print(f"[SURVIVED] {mid}: {desc} (rc={p.returncode})")
            else:
                short = [t.split(".")[-1] for t in failed_tests]
                print(f"[KILLED]   {mid}: {', '.join(short)}")
            results.append({"id": mid, "desc": desc, "file": rel_path, "killed": killed, "rc": p.returncode, "failed_tests": failed_tests})
        finally:
            with open(abs_path, "w", encoding="utf-8") as f:
                f.write(orig)

    # Restore clean state check
    summary = {"total": len(selected), "killed": len(selected) - survivors, "survivors": survivors, "mutants": results}
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"MUTANT SUMMARY: {summary['killed']}/{summary['total']} killed, {survivors} survived")
    if survivors > 0:
        sys.exit(1)


if __name__ == "__main__":
    main()
