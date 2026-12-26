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

## Per-Topic Summary (Pass 1 — Base 10 Thingi10K + Defect Suite; Investigation & Adversarial Pass Pending)

| Topic | Total | Right | Marked | Refused | Timed out | Raw Checker Flags (Under Triage/Doubting) | Status |
|---|---:|---:|---:|---:|---:|---:|---|
| 1. Exact booleans | 134 | 107 | 6 | 6 | 0 | 15 (3 clean-input crossing/overlap + 2 pipeline flipped + 10 non-manifold/ReadOneSide baseline diffs) | Pass 1 done; under investigation |
| 2. MeshRobustRepair -> boolean -> plane cut | 21 | 16 | 2 | 0 | 0 | 3 (doubled opposite / flipped component / self-intersecting interior drop — baseline diffs under check) | Pass 1 done; adversarial pass next |
| 3. Plane cuts with caps -> boolean halves | 75 | 50 | 4 | 9 | 0 | 12 (2 Thingi10K Step2Union coplanar overlaps + 1 `MeshPlaneCut` clean needle-box coplanar overlap + 9 defect baseline diffs) | Pass 1 done; under investigation |
| 4. MeshOffset out/in -> boolean with original | 52 | 35 | 1 | 14 | 0 | 2 (both `defect_doubled_opposite` `ReadOneSide` baseline diffs) | Pass 1 done; adversarial pass next |
| 5. Convex decomposition, winding numbers, Minkowski | - | - | - | - | - | - | Running |

### Refusal Counts (Pass 1, Topics 1–4)
- **Topic 1 (6):** `OpenInput` (4), `InconsistentOrientation` (2)
- **Topic 2 (0):** none
- **Topic 3 (9):** `SolidPlaneCut:OpenInput` (6), `SolidPlaneCut:InconsistentOrientation` (2), `MeshPlaneCut:openSpans=True` (1)
- **Topic 4 (14):** `MeshOffset:InvalidInput` (8), `MeshOffset:NotClosed` (6)
- **Timeouts (Topics 1–4):** 0
