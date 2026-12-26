# BugHuntG5 Task A (Long Chains on Everyday Parts) — Progress Report

- **Branch:** `bughunt-g5-chains` (from `origin/master` `ab3c3fafbdb4a5491dd280bb1cd09f515c7fe2df`)
- **Environment:** Remote Linux sandbox (4 cores; capped at 2 threads via `DOTNET_PROCESSOR_COUNT=2`, `-m:2`).

## Pre-Task A Finer Checker Validation Gate

- **Checker:** `IndependentChecker.cs` + `FineCheckerExtensions.cs` (zero `g3`/`gs` dependencies; per-method tolerances from the guides: `1e-4` relative volume & `1e-4 * diag` surface distance on exact booleans/plane cuts/Minkowski, `5e-4` on exact repair, `MissingBound` on certified offsets, plus exact analytical SDF/inside-outside oracle checking and per-triangle `SourceMeshIndex`/`GroupID` provenance verification).
- **20 known-good cases** across booleans (including a `0.1%` disjoint part and group/source provenance), repair, plane cuts (including thin wall), offsets, remeshing, reducing, convex decomposition, winding numbers, and Minkowski sums: **`20 / 20 PASS, 0 false alarms`**.
- **5 small planted faults in 5 different library files** (private copy outside repo, deleted immediately afterwards):
  - Clean baseline: `0 / 5` flagged.
  - Planted copy (each returned unmarked success and altered the output): **`5 / 5` caught**:
    1. `mesh_ops/ExactMeshBoolean.cs` — lost part of `0.1%` of volume (`vol 1.001 -> 1.0`, `tris 24 -> 12`): caught (`BooleanFine ray occupancy mismatches=2/308`).
    2. `mesh_ops/MeshRobustRepair.cs` — hole of a single triangle (`tris 192 -> 191`): caught (`Not closed: BoundaryEdges=3`, volume & surface distance).
    3. `mesh_ops/SolidPlaneCut.cs` — thin wall vanishes (`keptTris 46 -> 35`): caught (`Kept:open boundary edges=9`, `PlaneCutFine volume sum error=0.08532`, `missing kept surface maxDist=0.16667`).
    4. `mesh_ops/ExactMeshMinkowskiSum.cs` — one face moved by `0.1%` of the size (`maxX 1.5 -> 1.5015`): caught (`Minkowski support mismatch max=0.0005772*diag`).
    5. `mesh_ops/ExactMeshBoolean.Sources.cs` — one wrong triangle source ID (`src0 0 -> 1` on 1 of 36 triangles): caught (`Wrong SourceMeshIndex count=1/36`).

## Task A Status
- 320+ procedural designer-part chains (10–20 steps each across brackets with many holes, housings with ribs, threads, gears, lattices, engraved text, exact face/edge touching parts) + 10 fresh Thingi10K models (seed `20261227`): running (`taska-sweep`).
- Adversarial CAD & provenance chains (`taska-adv-cad`): running.
- Adversarial Remesher/Reducer/HoleFill chains (`taska-adv-remesh`): complete (5 candidates submitted to fresh blind doubter `doubt-a-remesh`).
