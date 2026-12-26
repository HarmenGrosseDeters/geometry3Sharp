# BugHuntG5 Task B (Invariance & Determinism) — Progress Report

- **Branch:** `bughunt-g5-same` (from `origin/master` `11700e6b049a09d46e9b1aca0f75d570b22a23c7`)
- **Excluded:** `MeshMiteredOffset`, `QuadRemesher` (per user instructions).
- **Forms tested per feature:** permuted vertices/triangles, rotated 90° and odd angles, scaled 2x and 0.1x, translated to `x = 500000`, 1 thread vs 4 threads (bit-for-bit SHA-256), and twice in a row on the same object.

## Current Status (30-min Checkpoint)
- **Group 1 (`ExactMeshBoolean`, `SolidBooleanPipeline`, `ExactMeshImprint`, `SolidPlaneCut`, `MeshPlaneCut`/`PlanarHoleFiller`, `MeshLoopClosure`):** 1,093 cases run (`104/104` 1T vs 4T bit-identical, `18/18` `CutEach` bit-identical, `48/48` provenance/group invariant); 3 candidate findings submitted to blind doubter `doubt-b-bool-cut`.
- **Group 2 (`MeshRobustRepair`, `MeshAutoRepair`, `MeshOffset`, `MeshWindingNumberSolidify`, `MeshWindingNumberBoolean`):** running (`taskb-repair-offset`).
- **Group 3 (`Remesher`, `GuardedRemesh`, `Reducer`, `MeshConvexDecomposition`, `ExactMeshMinkowskiSum`, winding/batch queries):** running (`taskb-remesh-decomp-mink`).
