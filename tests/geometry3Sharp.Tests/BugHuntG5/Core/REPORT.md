# BugHuntG5 Core Features Real-Model Hunt — Progress Report

- **Branch:** `bughunt-g5-core` (from `origin/master` `ab3c3fafbdb4a5491dd280bb1cd09f515c7fe2df`)
- **Environment:** Remote Linux sandbox (4 cores; capped at 2 threads via `DOTNET_PROCESSOR_COUNT=2`), 10 random Thingi10K models per topic (seed `20261226`, temporary folder outside repo, deleted afterwards) plus procedural everyday-defect shapes (holes, doubled faces, flipped parts, thin walls, needle triangles, self-intersections, nested shells).
- **Checker:** `IndependentChecker.cs` (zero `g3`/`gs` dependencies: own centroid-split BVH with mixed 64-bit edge hash, signed ray-crossing count with 3+ clean irrational rays, direct van Oosterom–Strackee solid-angle winding, bidirectional Voronoi surface distance, per-part volume & area, closed/manifold/orientation topology, brute-force crossings on small meshes `<= 2500` tris and BVH pair crossings above).

## Independent Checker Validation Gate

- **20 known-good cases** (4 per topic across all 5 topics): **20 / 20 PASS, 0 false alarms**.
- **5 planted faults in 5 different library files** (private copy, deleted immediately after validation):
  - Clean baseline: `0 / 5` flagged.
  - Planted copy: all 5 returned unmarked library success and changed the output; **`5 / 5` caught** by `IndependentChecker`:
    1. `ExactMeshBoolean.Classification.cs` (`Difference` ignores `B`): vol `0.664 -> 1.0`, caught (`ray occupancy mismatches=64/398`).
    2. `MeshRobustRepair.cs` (clean result shifted by `+0.08` along X): center `(0,0,0) -> (0.08,0,0)`, caught (`repair occupancy mismatches=17/114`).
    3. `SolidPlaneCut.cs` (cut plane shifted `+0.08` along normal): vol `2.21673 -> 2.46093`, caught (`Kept vertex on positive side`, `plane-cut ray occupancy mismatches=9/400`).
    4. `MeshOffset.cs` (`Distance` scaled by `0.75` internally with `BandCertified=true`): vol `2.2199 -> 1.86382`, caught (`offset surface signed distance error=0.04024 > tol=0.0165`, `offset ray occupancy mismatches=14/365`).
    5. `ExactMeshMinkowskiSum.cs` (`MeshB` scaled by `0.8` internally): vol `2.197 -> 1.90662`, caught (`Brunn-Minkowski violated`, `support mismatch`, `vertex sums outside result=82/128`).

## Per-Topic Summary (Pass 1 + Deep Adversarial Pass & Blind Doubting)

| Topic | Total (Pass 1) | Right | Marked | Refused | Timed out | Adversarial Candidates | Blind-Doubter Confirmed | Status |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 1. Exact booleans | 134 | 122 | 6 | 6 | 0 | 2 | 1 (1 disproved: marked `SolidNotClean`) | Confirmed red test staged |
| 2. MeshRobustRepair -> boolean -> plane cut | 21 | 19 | 2 | 0 | 0 | 3 | 3 (3 distinct causes) | Confirmed red tests staged |
| 3. Plane cuts with caps -> boolean halves | 75 | 62 | 4 | 9 | 0 | 5 (all 1 cause) | 0 (5 disproved) | Ordinary-scale follow-up check running |
| 4. MeshOffset out/in -> boolean with original | 52 | 37 | 1 | 14 | 0 | 2 | 1 Confirmed (ordinary `S=128` repro) + 1 OpenContract | Confirmed & OpenContract tests staged |
| 5. Convex decomposition, winding numbers, Minkowski | 75 | 61 | 0 | 12 | 2 | 4 | 3 distinct causes (4 red tests; T2+T3 merged same cause) | Confirmed red tests staged |

Current verified red tests on `bughunt-g5-core`: **9 Confirmed** (representing **8 distinct root causes** across Topics 1, 2, 4, 5) + **1 OpenContract** (`MeshOffset` `thin_open` `1/32`-cell lateral cutoff). All 10/10 verified RED under C# 7.3 against clean `origin/master`.

Note on Topic 3 blind doubting (Round 1): all 5 adversarial candidates (far-from-origin `1e8`, feature `1.78e-7..3e-7`, 6–20 ULPs) shared a single documented cause (`MeshPlaneCut` `zeroTol = 16 * eps * maxAbs`) and were disproved under issue `#3930` (Rule 1 `coord <= 1e7`/`size >= 1e-6`, Rule 2 `change_per_ulp <= 20x < 100x`, and Rule 3 explicit doc disclaimers in `MeshPlaneCut.cs`, `SolidPlaneCut.cs`, and `remeshing-and-deformation.md`). None were committed. A focused ordinary-scale (`coord <= 1e7, size >= 1e-6, angle >= 1e-6 rad`) Topic 3 check is running before final build and reporting.

Note on Pass 1 triage: all raw Pass 1 checker flags were individually investigated before moving to the deep adversarial pass:
- Crossing flags on `SolidBooleanPipeline`, `SolidPlaneCut` Step-2 union, and `MeshConvexDecomposition` were checker `eps/sin(theta)` / sliver-normal false positives (subsequently fixed in `IndependentChecker.cs` and re-verified `20/20` on `validate20`) or pre-existing input fold in `MakeNeedleTrianglesBox` (fixed in `CoreMeshGenerator.cs`).
- Remaining Pass 1 flags were documented/marked behaviors: `ReadOneSide=true` on double-sided defect inputs, `Report.TurnedInputs` on `SolidBooleanPipeline`, `CutFacesMatch=false` ~`1e-16` rounding gap, and the documented nonzero winding rule (`#2609`).

### Refusal & Timeout Counts (Pass 1, Topics 1–5)
- **Topic 1 (Refused 6):** `OpenInput` (4), `InconsistentOrientation` (2). **Timeouts:** 0.
- **Topic 2 (Refused 0):** none. **Timeouts:** 0.
- **Topic 3 (Refused 9):** `SolidPlaneCut:OpenInput` (6), `SolidPlaneCut:InconsistentOrientation` (2), `MeshPlaneCut:openSpans=True` (1). **Timeouts:** 0.
- **Topic 4 (Refused 14):** `MeshOffset:InvalidInput` (8), `MeshOffset:NotClosed` (6). **Timeouts:** 0.
- **Topic 5 (Refused 12):** `MeshConvexDecomposition:NotCleanInput` (8), `ExactMeshMinkowskiSum:OpenInput` (2), `ExactMeshMinkowskiSum:InvalidInput` (1), `ExactMeshMinkowskiSum:InconsistentOrientation` (1). **Timeouts (2, 25s limit):**
  - `T5_Minkowski_Thingi10K_1_67992` (Thingi10K ID `67992`, 25014 ms)
  - `T5_Minkowski_Thingi10K_5_932612` (Thingi10K ID `932612`, 24998 ms)
