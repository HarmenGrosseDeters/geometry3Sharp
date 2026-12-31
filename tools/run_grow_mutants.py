#!/usr/bin/env python3
"""Apply 6 hand-crafted mutants to MeshChartSegmentation.cs and verify ChartSegmentationGrowTests kills all 6."""
import json
import os
import subprocess
import sys

TARGET = "parameterization/MeshChartSegmentation.cs"
TEST_PROJ = "tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj"
FILTER = "FullyQualifiedName~ChartSegmentationGrowTests"

MUTANTS = [
    (
        "m1_omit_usedTop1_set",
        "if (j < 64) usedTop0 |= 1UL << j;\n                    else usedTop1 |= 1UL << (j - 64);",
        "if (j < 64) usedTop0 |= 1UL << j;\n                    else { /* mutant: omit usedTop1 set */ }",
    ),
    (
        "m2_break_nan_less",
        "if (c1 == c2) return t1 != t2 ? t1 < t2 : k1 < k2;\n                int r = c1.CompareTo(c2);\n                if (r != 0) return r < 0;\n                return t1 != t2 ? t1 < t2 : k1 < k2;",
        "if (c1 == c2) return t1 != t2 ? t1 < t2 : k1 < k2;\n                return false; /* mutant: break NaN fallback */",
    ),
    (
        "m3_break_spillover_check",
        "if (relEpoch[qt] != ep) {\n                                // kept triangle qt was reached earlier by a changed chart -> spillover",
        "if (false && relEpoch[qt] != ep) {\n                                // mutant: disable spillover detection",
    ),
    (
        "m4_skip_non_b_neworder",
        "++nextPrev;\n                        pt = pEntry.Tri;\n                        newOrder[newOrderCount++] = pEntry;",
        "++nextPrev;\n                        pt = pEntry.Tri;\n                        if (bEpoch[pt] == ep) newOrder[newOrderCount++] = pEntry; /* mutant: skip non-B */",
    ),
    (
        "m5_break_exact_vec_eq",
        "static bool ExactVecEq(in Vector3d a, in Vector3d b)\n            => ExactDoubleEq(a.x, b.x) && ExactDoubleEq(a.y, b.y) && ExactDoubleEq(a.z, b.z);",
        "static bool ExactVecEq(in Vector3d a, in Vector3d b)\n            => true; /* mutant: always equal */",
    ),
    (
        "m6_break_clear_usedTop1",
        "while (usedTop1 != 0) {\n                    clearWord(64 + lowestBit(usedTop1));\n                    usedTop1 &= usedTop1 - 1;\n                }",
        "/* mutant: Clear() leaves usedTop1 set */",
    ),
]


def run_tests():
    proc = subprocess.run(
        ["dotnet", "test", TEST_PROJ, "-c", "Release", "-p:RunAnalyzers=false", "--no-restore", "--nologo", "--filter", FILTER, "-v:minimal"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    return proc.returncode, proc.stdout


def main():
    with open(TARGET, "r", encoding="utf-8") as f:
        orig = f.read()

    results = []
    try:
        # Sanity: baseline must pass
        rc, out = run_tests()
        if rc != 0:
            print("BASELINE FAILED:\n" + out[-2000:], flush=True)
            sys.exit(2)
        print("Baseline ChartSegmentationGrowTests: PASS", flush=True)

        for name, old, new in MUTANTS:
            count = orig.count(old)
            if count != 1:
                raise RuntimeError(f"mutant {name}: expected 1 match, got {count}")
            mutated = orig.replace(old, new, 1)
            with open(TARGET, "w", encoding="utf-8") as f:
                f.write(mutated)
            rc, out = run_tests()
            killed = rc != 0
            # Extract first failing test name if present
            failing = [ln.strip() for ln in out.splitlines() if ln.strip().startswith("Failed ")][:3]
            print(f"MUTANT {name}: {'KILLED' if killed else 'SURVIVED'} (rc={rc}) {failing}", flush=True)
            results.append({"mutant": name, "killed": killed, "rc": rc, "failing": failing})
    finally:
        with open(TARGET, "w", encoding="utf-8") as f:
            f.write(orig)

    os.makedirs("results", exist_ok=True)
    with open("results/grow_mutants.json", "w", encoding="utf-8") as wf:
        json.dump(results, wf, indent=2)

    killed_count = sum(1 for r in results if r["killed"])
    print(f"MUTANT SUMMARY: {killed_count}/{len(results)} killed", flush=True)
    if killed_count != len(results):
        sys.exit(1)


if __name__ == "__main__":
    main()
