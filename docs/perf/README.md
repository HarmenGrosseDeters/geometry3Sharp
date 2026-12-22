# Performance Reports

Measured performance investigations, profiling studies, and scaling analyses for `geometry3Sharp`. Each report names the benchmark commands and datasets that produced its numbers (see [benchmarks/README.md](../../benchmarks/README.md)).

| Report | Topic & Scope |
|---|---|
| [ALPHA_DEFAULTS_800.md](ALPHA_DEFAULTS_800.md) | Evaluation of `MeshAlphaWrap` default parameters and feature/budget levers across an 800-mesh sample |
| [ALPHA_WRAP_RESUMABLE_AND_CLUSTERS.md](ALPHA_WRAP_RESUMABLE_AND_CLUSTERS.md) | No-Go measurements & design note for resumable carving in `MeshTetrahedralization.RefineAlpha` (Priority 3b) and per-cluster wrapping for `WrapTooCoarse` / `WrapPartNotKept` (Priority 5) |
| [BOOLEAN_COPLANAR_PREDECISION.md](BOOLEAN_COPLANAR_PREDECISION.md) | Analysis of coplanar pair pre-decision in `ExactMeshArrangement` for chained booleans (ABC chains) |
| [BOOLEAN_GAP_PROFILE_2026-12.md](BOOLEAN_GAP_PROFILE_2026-12.md) | Phase profile of ordinary booleans on 1k-1M triangle Thingi10K pairs against Manifold, rounding step shares, lever status (new, retried, dropped) |
| [BOOLEAN_PHASE_BOUNDS.md](BOOLEAN_PHASE_BOUNDS.md) | Per-phase lower bounds, measured decomposition, gaps and levers of `ExactMeshBoolean` on the Thingi10K reference set (rounding and simplify first) |
| [BOOLEAN_THREAD_SCALING.md](BOOLEAN_THREAD_SCALING.md) | Multi-core thread-scaling bottlenecks in `ExactMeshBoolean` |
| [EXACT_BOOLEAN_PERFORMANCE.md](EXACT_BOOLEAN_PERFORMANCE.md) | Profiling state and optimization handover for `ExactMeshBoolean` / `ExactMeshArrangement` |
| [EXTREME_RUNTIME_BOOLEANS.md](EXTREME_RUNTIME_BOOLEANS.md) | Inventory, GC impact, and stage breakdowns for extreme-runtime boolean pairs |
| [SAFE_ROUNDING_THINGI10K.md](SAFE_ROUNDING_THINGI10K.md) | `MeshRobustRepair` with `SafeRounding` off and on, on the 4476 self-intersecting Thingi10K models of at most 1M triangles, next to Valque and Lazard 2025 |
| [QUAD_REFERENCE_THINGI10K.md](QUAD_REFERENCE_THINGI10K.md) | `QuadRemesher` against Instant Meshes and QuadriFlow on 850 closed Thingi10K models: success, quality, failure modes (#2535) |
| [QUAD_REMESHER_THINGI10K.md](QUAD_REMESHER_THINGI10K.md) | `QuadRemesher` success rate on 850 closed Thingi10K models and the remeshed last run (#2535) |
| [REMESHER_PHASE2_MEASURED.md](REMESHER_PHASE2_MEASURED.md) | Measured cost and quality impact of `Remesher` quality and self-intersection safeguards (`ApplySafePreset`) |
| [REMESHER_DEFAULT_QUALITY.md](REMESHER_DEFAULT_QUALITY.md) | Real-data (Thingi10K) numbers behind the `MinTriangleQuality` 0.2 default (#2664): degenerate triangles 75 % to 0, self-intersecting results 97 % to 41 %, 1.6x time |
| [WORKFLOW_INVENTORY_2026-12.md](WORKFLOW_INVENTORY_2026-12.md) | Runner cost of all 60 workflows, measured on the last 1000 runs: where the time goes, dispatch guard, proposals for CI |
| [REAL_DATA_2D_THINGI10K.md](REAL_DATA_2D_THINGI10K.md) | Thingi10K real-data census and A/B benchmark for standalone `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2` (#2743) |
| [RUNTIME_FACTOR_AUDIT_2026-12.md](RUNTIME_FACTOR_AUDIT_2026-12.md) | Runtime cases closed or accepted under the 20 s rule, with expected time and factor, sorted by importance |
