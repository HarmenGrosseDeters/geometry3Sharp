# The quad remeshing pipeline of geometry3Sharp: algorithm

**Note of 2026-12-24:** work on quad remeshing is paused. This text was checked against the code at commit `e39ae43e` (2026-12-18) and has not been checked again since.

[code (read)] Audience: a geometry programmer who does not know the code. This text explains phases Q0 to Q6 of `QuadRemesher.Compute()` (`mesh_ops/QuadRemesher.cs`), including the cross field (`CrossField`, `mesh_ops/CrossField.cs`), optional integrable size/rotation field (`IntegrableFrames`, `mesh_ops/IntegrableFrames.cs`), multiresolution position field (`PositionField`, `mesh_ops/PositionField.cs`), polygon extraction and repairs (`mesh_ops/QuadRemesher.cs`), optional pure-quad repair (`QuadFlowRepair`, `mesh_ops/QuadFlowRepair.cs`), and the closed-output guard, hole-fill fallback (`QuadHoleFill`, `mesh_ops/QuadHoleFill.cs`), and retry ladder (`mesh_ops/QuadRemesher.cs`). Format and intent follow [BOOLEAN_ALGORITHM.md](BOOLEAN_ALGORITHM.md) and [REPAIR_ALGORITHM.md](REPAIR_ALGORITHM.md).

[code (read)] **Master SHA and verification basis.** Every code citation (file and `Type.Member` names; line numbers are deliberately omitted as in [BOOLEAN_ALGORITHM.md](BOOLEAN_ALGORITHM.md)) was verified by opening the source file at master commit `e39ae43eeffc69745e4b8731f5c0de8ed5f83101` (`2026-12-18`). No code claim is cited from memory.

[code (read)] **Evidence tags.** Every prose paragraph carries one tag: `[code (read)]` for facts read directly from the files at `e39ae43eeffc69745e4b8731f5c0de8ed5f83101`, `[issue (cited)]` for empirical figures and findings quoted verbatim from a linked GitHub issue or pull request comment URL, and `[inferred]` for structural synthesis or bibliographic provenance with an explicit `Why:` explanation.

[code (read)] **Conventions.** `s` is `TargetEdgeLength` (`mesh_ops/QuadRemesher.cs`), `D` is the bounding-box diagonal of the input mesh, and `chi = V - E + F` is the Euler characteristic: `PolyMeshMetrics.Compute` (`mesh_ops/PolyMeshMetrics.cs`) and `QuadHoleFill.TryClose` (`mesh_ops/QuadHoleFill.cs`) count used vertices, whereas `QuadRemesher.RemeshedRefusal` (`mesh_ops/QuadRemesher.cs`) compares `PolyMeshMetrics.Compute(result).EulerCharacteristic` against `caller.VertexCount - caller.EdgeCount + caller.TriangleCount`. When `Field == null && Frames == null`, `Compute()` scales the mesh and `TargetEdgeLength` by `2^-k` via `ExactPoint3.ScaleB` (`k = IntrinsicTriangulation.EdgeExponent(Mesh)`) before `ComputeCore()` and scales `Result` and `AdaptedEdgeLength` back by `2^k` (`mesh_ops/QuadRemesher.cs`), so power-of-two scalings produce the same polygon mesh up to scaling.

---

## 0. Overview

### 0.1 Pipeline and the data handed on

[code (read)] `QuadRemesher.Compute()` (`mesh_ops/QuadRemesher.cs`) runs a field-aligned quad-dominant pipeline (Q1–Q4), an optional pure-quad integer-map repair (Q5), and a closed/open output guard with escalating fallbacks and opt-in retries (Q6).

```
 input DMesh3 (manifold triangle mesh) + TargetEdgeLength s + options
   |
 Q0 frame & checks         HasEdgeDisparity (> 2^200), 2^-k ExactPoint3.ScaleB frame,
   |                       option validation (PreserveCreases && PureQuads -> InvalidInput)
   v
 Q1 CrossField             4-RoSy complex vertex field z = u^4 on ParamMesh;
   |                       Lanczos eigenproblem / Sherman-Morrison curvature / hard constraints
   v
 Q2 IntegrableFrames       [opt-in: SizeAdaptation != Off || SizeFunction != null]
   |                       damped Gauss-Newton for per-vertex spacing & rotation; applied if
   |                       SizeTargetApplied || CurlAfter <= (1 - SizeAdaptationMinGain) * CurlBefore
   v
 Q3 PositionField          multiresolution hierarchy (N > 64, <= 32 levels), colour-parallel
   |                       Gauss-Seidel sweeps of per-vertex tangential lattice origins o_i
   v
 Q4 Extract & repairs      union-find on (dq, dt) == (0, 0), unit links (mismatch <= MismatchLimit),
   |                       CleanupGraph, optional CreaseIndex snap/repair/split, BuildFaces;
   |                       if dropped > 0: TryPlanarize (3D crossings), SurfaceRotationRepair
   v
 Q5 QuadFlowRepair         [opt-in: PureQuads = true, closed meshes only]
   |                       integer edge-offset MinCostFlow + subdivision + Greedy + local GroupSatSolver
   |                       + SparseCholesky positions + quad pairing; retry once with FreeFrozenEdges
   |                       on failure if FrozenEdges > 0; never silent (falls back to Q4 result)
   v
 Q6 guard & retry ladder   [ClosedOutputGuard = true; retries require Field == null && Frames == null]
                           1. RefinedCopy (midpoint splits to 0.5 s) if closed->open/NoFaces or open < 0.9
                           2. QuadHoleFill.TryClose (A2/A3/A4 hole split/merge/unblock, closed only)
                           3. TryRemeshedRun (20 Remesher passes at 0.5 s, closed only, default on)
                           4. TryFinerRun ({0.85, 0.7} * s, closed only, opt-in RetryFinerScales)
                           5. TryAdaptedRun (2 * p05 inscribed-sphere thickness, opt-in RetryAdaptedEdge)
                           6. TryAlignCreasesLadder ({60, 45} deg, opt-in RetryAlignCreases)
                           7. Final backstop: open closed-result or coverage < MinOpenCoverage (0.5) -> NoFaces
                           8. CheckResult (ResultCheck = RefuseFolded, default): measures FoldedFaces, ResultDistance,
                              SelfIntersections, and VolumeRatio (neither in NotCleanReason); unclean -> TryCleanRun
                              ({0.85, 0.75} * s, RetryNotClean, default on), then TryCreaseAlignedCopyClean (when
                              RemeshedCopyKeepsWalls is on: wall-keeping copy, AlignCreases/CurvatureAlignment=1.0,
                              guarded extract and 4 coarsen/transport variants unless PureQuads; accepts only
                              SelfIntersections == 0 and VolumeRatio >= 0.75); still folded or inside out -> NotClean
```

### 0.2 The central idea: local field-aligned extraction plus verified fallbacks

[code (read)] The core remesher (Q1–Q4) decouples global smoothness of the 4-RoSy orientation field (`CrossField`, `mesh_ops/CrossField.cs`) from local multiresolution lattice smoothing (`PositionField`, `mesh_ops/PositionField.cs`) and direct graph-based face tracing (`Extract` / `BuildFaces`, `mesh_ops/QuadRemesher.cs`). Unlike global seamless parametrization methods, Q1–Q4 does not cut the surface into a topological disk or solve a global mixed-integer system; instead, it absorbs curvature-induced frame curl into local position-field dislocations (typically triangles paired with valence-5 vertices) and relies on the closed-output guard and retry ladder (Q6) so failures become explicit `NoFaces` refusals rather than silent open meshes (`mesh_ops/QuadRemesher.cs`).

[inferred] This architecture trades global injectivity guarantees for speed, simplicity, and deterministic parallelism, while compensating for raw-triangulation fragility with an isotropic remesh retry and optional target-edge / crease-angle rescue tiers. Why: Q1–Q4 operates directly on input edges and tangent planes (`mesh_ops/PositionField.cs`; `mesh_ops/QuadRemesher.cs`), so long thin CAD triangles and sharp thin-wall rims break local lattice links and rotation systems, which explains why `ComputeCore()` layers `RefinedCopy` (`mesh_ops/QuadRemesher.cs`), `QuadHoleFill.TryClose`, `TryRemeshedRun`, `TryFinerRun`, `TryAdaptedRun`, and `TryAlignCreasesLadder` after the first extraction.

### 0.3 The output specification

[code (read)] `QuadRemesher.Compute()` returns a `QuadRemeshStatus` (`Success`, `InvalidInput`, `FieldFailed`, `PositionFieldFailed`, `NoFaces`, `NotClean`, `NotComputed`; `mesh_ops/QuadRemesher.cs`) without modifying the caller's `DMesh3` (`mesh_ops/QuadRemesher.cs`). On `Success`, `Result` is a `DPolyMesh` (`mesh/SimpleQuadMesh.cs`) with face sides in `[3, MaxFaceSides]` (default `MaxFaceSides = 6`, `mesh_ops/QuadRemesher.cs`).

[code (read)] When `ClosedOutputGuard` is true (default, `mesh_ops/QuadRemesher.cs`), `Success` on a closed input guarantees two properties checked before return (`mesh_ops/QuadRemesher.cs`): `OpenReason(Result) == null` (zero polygon boundary vertices AND zero skipped faces and zero boundary edges after `DPolyMesh.ToDMesh3`), and area coverage `>= MinOpenCoverage` (`0.5`, `mesh_ops/QuadRemesher.cs`). On an open input, `Success` guarantees total area coverage `>= MinOpenCoverage` (`mesh_ops/QuadRemesher.cs`).

[code (read)] The result is then checked (`CheckResult`, `mesh_ops/QuadRemesher.cs`; `PolyRemeshCheck`): by default (`ResultCheck = RefuseFolded`, `RetryNotClean`) a closed input whose result is not clean (folded, degenerate faces, inside out or farther than `MaxResultDistance`) is run again at 0.85 and 0.75 of the edge (`TryCleanRun`), and `Success` on a closed input also means no folded face found. Degenerate faces and the distance are reported, not refused. Every checked result also records `SelfIntersections` (`MeshRepairMetrics.SelfIntersections` on `Result.ToDMesh3`; `-1` when unchecked) and `VolumeRatio` (volume of `Result` over `Mesh`; `NaN` when unchecked or open); neither is part of `NotCleanReason`, so a `Success` from the older paths can still cross itself or lose volume. When the result is still not clean and `RemeshedCopyKeepsWalls` is true (and not a pure-quad `Success`), `TryCreaseAlignedCopyClean` (`mesh_ops/QuadRemesher.Retries.cs`) builds one wall-keeping copy (feature-preserving at 45° when creases exist) and tries `AlignCreases = true` then `CurvatureAlignment = 1.0` at the requested `TargetEdgeLength` (with guarded extraction and four coarsening/transport position-field variants unless `PureQuads` is true), accepting a candidate only when clean, `SelfIntersections == 0`, and `VolumeRatio >= 0.75` (one with less than 0.75 of the input's volume is refused too); if all fail, cross, or lose too much volume, the earlier result stays bit for bit. The runs of one `Compute()` take common steps from each other (`SharedRuns`: the input's cross field, the state before the remeshed copies, the run on the plain copy), and with `Parallel` the runs that an unclean first result needs start side by side (`StartAhead`); the order in which they are judged stays, so the result is that of separate serial runs bit for bit (#3308).

[code (read)] When `PureQuads` is true (`mesh_ops/QuadRemesher.cs`), `PureQuadStatus` reports `Success` only if every face is a quad, the polygon mesh is closed and manifold (`PolyMeshMetrics.IsManifold && QuadFraction == 1 && BoundaryVertices == 0`), all vertices are finite, `InvertedTriangles == 0`, and `FlippedQuads == 0` (`mesh_ops/QuadFlowRepair.cs`). Otherwise `Result` stays the Q4 quad-dominant mesh and `PureQuadStatus` names the first failed check of the first attempt (`mesh_ops/QuadRemesher.cs`).

[code (read)] Determinism and invariance: `CrossField`, `MeshPrincipalCurvature`, `IntegrableFrames`, `PositionField`, and `QuadRemesher` import `g3.CoreMathPort` for platform-independent transcendental calls (`mesh_ops/CrossField.cs`, `mesh_ops/MeshPrincipalCurvature.cs`, `mesh_ops/IntegrableFrames.cs`, `mesh_ops/PositionField.cs`, `mesh_ops/QuadRemesher.cs`), while `QuadFlowRepair` (`mesh_ops/QuadFlowRepair.cs`) and `QuadHoleFill` (`mesh_ops/QuadHoleFill.cs`) use serial integer/algebraic routines without transcendental calls. Colour-partitioned loops in `PositionField` (`mesh_ops/PositionField.cs`) and power-of-two scaling (`mesh_ops/QuadRemesher.cs`) give bit-identical output across serial and parallel runs and across `2^k` scalings when `Field == null && Frames == null` (`mesh_ops/QuadRemesher.cs`).

### 0.4 Corpus numbers at a glance (Thingi10K, 850 closed clean models, `#2535`)

[issue (cited)] All corpus figures below come from the stratified 850-model closed clean Thingi10K suite tracked in `#2535` at target edge `0.04` of the bounding-box diagonal (except where `0.02`, held-out 417, or ABC 287 is explicitly stated), judged strictly by closed, manifold, and matching input Euler characteristic:

| Configuration / tool | Measured result (quoted) | Source URL |
|---|---|---|
| Default before `#2576` (`0.04` / `0.02`) | `"at 0.04 of the diagonal 119 (14.0 %) to 453 (53.3 %), at 0.02 154 (18.1 %) to 576 (67.8 %)"` | [`#2535` comment 7611892999](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7611892999) |
| Default today (`#2576` `RemeshedCopy`, `0.04`) | `"QuadRemesher 453 (53.3 %)"`, `"Genus 0: 94.2 / 75.1 / 37.8 %"` | [`#2535` comment 7621888850](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7621888850) |
| Black-box references (`0.04`, same strict judge) | `"QuadriFlow 597 (70.2 %), QuadRemesher 453 (53.3 %), Instant Meshes 188 (22.1 %). Genus 0: 94.2 / 75.1 / 37.8 %."` | [`#2535` comment 7621888850](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7621888850) |
| Opt-in `RetryFinerScales` (`0.04`) | `"Successes 453 (53.3 %) to 567 (66.7 %); 52 gained at 0.85, 62 at 0.7."` | [PR `#2619`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2619) |
| Opt-in `RetryFinerScales` + `RetryAdaptedEdge` (`0.04`) | `"687 of 850 close (80.8 %), against 567 with RetryFinerScales alone; 0 lost."` | [PR `#2652` comment 7651236761](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2652#issuecomment-7651236761) |
| Plus opt-in `RetryAlignCreases` `{60, 45}` (`0.04`, 850 list) | `"687 of 687 old successes unchanged"`, `"Closures: 49 (rung 60: 41, 45: 8)"`, `"Census of the 114 remaining failures"` | [PR `#2792` comment 7716988550](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2792#issuecomment-7716988550), [`#2535` comment 7721104608](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7721104608) |
| Same opt-in stack on held-out 417 Thingi10K (`0.04`) | `"Baseline successes (no rung): 345 of 417 (82.7 %; the 850 gave 80.8 %)"`, `"Closed at a rung: 22 of 72 baseline failures = 30.6 %"`, `"With the ladder 88.0 % of the 417 close (345 + 22 = 367)."` | [`#2535` comment 7699486411](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7699486411) |
| Same opt-in stack on ABC chunk 0000 (287 clean, `0.04`) | `"Without the ladder (rung 0 = default path success): 257 of 287 succeed (89.5 %), 30 fail."`, `"The ladder closes 10 of 30 failures (33 %, rungs 60: 9, 45: 1); 20 stay NoFaces."` | [`#2535` comment 7715171666](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7715171666) |
| Opt-in `PureQuads` on Thingi10K (`0.04` / `0.02`) | `"Success 32 of 850 (3.8 %) at 0.04 and 36 (4.2 %) at 0.02"`, `"Status: BudgetExceeded 786 (92 %)"` | [`#2535` comment 7604882446](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7604882446) |

---

## 1. Q0 Input validation, power-of-two frame, and option checks

### Contract

[code (read)] In: `Mesh`, `TargetEdgeLength`, optional precomputed `Field` and `Frames`, and public option properties (`mesh_ops/QuadRemesher.cs`). Out: either an immediate `InvalidInput` refusal with `Error` set and all result fields cleared by `ResetResults()` (`mesh_ops/QuadRemesher.cs`), or entry into `ComputeStages()` in the normalized power-of-two working frame (`mesh_ops/QuadRemesher.cs`).

### Invariants after the phase

[code (read)] Every previous run's output field is cleared by `ResetResults()` (`mesh_ops/QuadRemesher.cs`), so repeated calls to `Compute()` on the same `QuadRemesher` instance never leak stale timings, statuses, or counters. When `Field == null && Frames == null`, `ComputeScaled(k)` (`mesh_ops/QuadRemesher.cs`) restores `Mesh`, `TargetEdgeLength`, and `SizeFunction` in a `finally` block (`mesh_ops/QuadRemesher.cs`), so a throw leaves the caller's properties unchanged and `Status == NotComputed` (`mesh_ops/QuadRemesher.cs`).

### Algorithm

```
Compute():                                                        # mesh_ops/QuadRemesher.cs
  if Mesh != null and Mesh.TriangleCount > 0 and Field == null
     and Frames == null and TargetEdgeLength > 0 and finite:
    if IntrinsicTriangulation.HasEdgeDisparity(Mesh):             # > 2^200 apart -> InvalidInput
      ResetResults(); return Fail(InvalidInput)
    k = IntrinsicTriangulation.EdgeExponent(Mesh)
    if k != 0: return ComputeScaled(k)                            # ExactPoint3.ScaleB(-k), restore & ScaleB(+k)
  return ComputeCore()

ComputeCore() validation:                                         # mesh_ops/QuadRemesher.cs
  ResetResults()
  reject InvalidInput if:
    Mesh == null || Mesh.TriangleCount == 0
    !(TargetEdgeLength > 0) || IsInfinity(TargetEdgeLength)
    CornerAngleDegrees not in [0, 180] || CreaseAngleDegrees not in [0, 180]
    !(CurvatureAlignment >= 0) || IsInfinity(CurvatureAlignment)
    MaxFaceSides < 3 || Sweeps < 0 || !(MiddleRegularization >= 1e-6)
    !(MismatchLimit >= 0) || !(CollapseLength >= 0) || IsNaN(SizeAdaptationMinGain)
    PreserveCreases && PureQuads
    SizeAdaptation not in {Off, Scale, ScaleAndRotation}
```

**Names** [code (read)]: `QuadRemesher.Compute`, `QuadRemesher.ComputeScaled`, `QuadRemesher.ResetResults`, `QuadRemesher.ComputeCore`, `IntrinsicTriangulation.HasEdgeDisparity`, `IntrinsicTriangulation.EdgeExponent`, `ExactPoint3.ScaleB`.

### Known failure modes

[code (read)] A supplied `Field` or `Frames` disables both the `2^-k` scaling frame (`mesh_ops/QuadRemesher.cs`) and all Q6 retries (`guarded = ClosedOutputGuard && Field == null && Frames == null`, `mesh_ops/QuadRemesher.cs`), because precomputed fields are indexed by the caller's vertex and triangle IDs (`SameIndexing`, `mesh_ops/QuadRemesher.cs`). If `ComputeCore()` fails on a coarse closed mesh with a supplied `Field` or `Frames`, `Error` appends an explicit hint (`mesh_ops/QuadRemesher.cs`).

[issue (cited)] Issue `#2094` documented this behaviour on coarse Boolean outputs: `"QuadRemesher with a given Field on a coarse closed input (the long cap-fan triangles of a raw Boolean result) reports NoFaces ('no face was extracted', 1 to 4 ms), where Field = null runs a second time on a copy refined to half the target (#1797) and succeeds with a closed result"` ([`#2094`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2094)).

### Decisions and dropped ideas

[code (read)] `PreserveCreases && PureQuads` is refused up front as `InvalidInput` (`mesh_ops/QuadRemesher.cs`) because `QuadFlowRepair` does not constrain feature curves (`mesh_ops/QuadFlowRepair.cs`).

---

## 2. Q1 Cross field and principal curvature

### Contract

[code (read)] In: manifold `DMesh3` and options (`CurvatureAlignment`, `AlignBoundary`, `AlignCreases`, `CreaseAngleDegrees`, `ConstraintWeight`, `CurvatureSmoothing`, `MaxIterations`, `Tolerance`, `Seed`; `mesh_ops/CrossField.cs`). Out: `CrossFieldStatus` (`Success`, `InvalidMesh`, `NotManifold`, `SolverFailed`, `NotComputed`, `InvalidInput`; `mesh_ops/CrossField.cs`), stored per-vertex unit normals `vN` and tangent axes `vE` (`VertexDirection` forms the orthogonal axis `vN[vid].Cross(vE[vid])` on demand), 4-RoSy angles `vAngle` and magnitudes `vMag`, per-face singularity indices `FaceIndex(tid)` in quarter-turns (`SingularFaces`, `IndexHistogram`, `IndexSum`), and `HalfTurnTies` (`mesh_ops/CrossField.cs`).

### Invariants after the phase

[code (read)] Every vertex with `HasField(v)` has a unit normal, unit tangent axis `vE` (built from the lowest-ID non-collinear neighbour so storage order does not matter, `mesh_ops/CrossField.cs`), and a deterministic 4-RoSy direction `VertexDirection(v, k)` (`mesh_ops/CrossField.cs`). `CrossField` enforces a canonical gauge per connected component (`Gauge`, `mesh_ops/CrossField.cs`) and computes face indices with `WrapOdd` (`mesh_ops/CrossField.cs`) so `WrapOdd(-a) == -WrapOdd(a)` exactly on half-turn ties (`+-pi`), making opposite half-edges cancel in the closed-surface index sum.

### Algorithm

[code (read)] `CrossField.Compute()` (`mesh_ops/CrossField.cs`) implements the vertex-based complex line-bundle representation `z_i = u_i^4` and Levi-Civita parallel transport of Knöppel, Crane, Pinkall, and Schröder (2013, §§2–3, 6.1, 6.1.3) using one Hermitian connection Laplacian per connected component (`SparseHermitianCholesky`, `mesh_ops/CrossField.cs`):

```
CrossField.Compute():                                             # mesh_ops/CrossField.cs
  validate options -> InvalidInput; build ParamMesh(Mesh)
  if non-manifold bowtie -> NotManifold; non-finite -> InvalidMesh
  compute area-weighted vertex normals and lumped masses
  build unique edges and clamped mollified cotangent weights      # clamped [1e-3, 1e4]
  propagate normals across degenerate-only vertices via BFS;
    fail InvalidMesh if any vertex lacks a normal or tangent edge
  build deterministic vertex frames (vE_, vB) and edge transport
    rho[e] = theta_ji + pi - theta_ij, r_e = exp(i * 4 * rho[e])
  LabelComponents(pm, comp) and per-component local indexing
  collect hard constraints: open boundary tangents (AlignBoundary)
    and dihedral crease edges > CreaseAngleDegrees (AlignCreases)
  if CurvatureAlignment > 0: compute MeshPrincipalCurvature
    (Rusinkiewicz 2004, §§3.1-3.4; CurvatureSmoothing rounds)
  per component c pick mode[c]:
    mode 2 (hard boundary/crease constraints): solve (K + W + eps M) z = W b
    mode 1 (soft curvature alignment, no hard constraints):
      solve with Sherman-Morrison rank-1 update against weighted curvature vector
    mode 0 (unconstrained smoothest field):
      Lanczos iteration with full reorthogonalization on (K + eps M)^-1 M
  Gauge(x, comp, mass, mode, sign, pm)
  extract vAngle, vMag, FaceDirection; compute face indices via
    WrapOdd(arg z_j - arg z_i - 4 rho_ij) and 4 * Wrap(sum rho)
```

[code (read)] When `CurvatureAlignment > 0`, `MeshPrincipalCurvature.Compute()` (`mesh_ops/MeshPrincipalCurvature.cs`) follows Rusinkiewicz (2004, §§3.1–3.4): angle-weighted vertex normals, per-triangle least-squares fit of the second fundamental tensor `II` over its three edges, Rodrigues rotation of the vertex basis into each triangle plane (`Rotate`), Voronoi mixed corner-area averaging (`CornerAreas`), optional `smoothingRounds` of 3x3 ambient tensor averaging, and 2x2 eigen-decomposition.

**Names** [code (read)]: `CrossField.Compute`, `CrossField.Gauge`, `CrossField.WrapOdd`, `CrossField.FaceIndex`, `MeshPrincipalCurvature.Compute`, `MeshPrincipalCurvature.CornerAreas`, `SparseHermitianCholesky`.

### Known failure modes

[code (read)] `CrossField` requires a 2-manifold mesh without bowtie vertices (`NotManifold`, `mesh_ops/CrossField.cs`). Vertices whose incident triangles are all degenerate receive normals only if a non-degenerate neighbour is reachable by BFS; an isolated degenerate component fails with `InvalidMesh` (`mesh_ops/CrossField.cs`).

[issue (cited)] On real Thingi10K meshes with thin walls and sharp rims, the default smoothest field (`AlignCreases = false`, `CurvatureAlignment = 0`) suffers dense singularity dipoles and index-sum inconsistency. In the stage-0 census of `#2535`: `"The index sum equals chi on only 55 of 163 failures (576 of 687 closed ones). Median failing model: 662 singular faces against a minimum of 40; 86 % of them have an opposite-sign partner within three rings (dipoles)"` ([`#2535` comment 7669233008](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7669233008)). The follow-up location check showed `"Dipoles: 52 % thin, 64 % at a crease"` ([`#2535` comment 7670340714](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7670340714)).

### Decisions and dropped ideas

[code (read)] Unlike Knöppel et al. (2013, §6.1.1), which assembles curvature-dependent Chebyshev-expanded finite-element matrices, `CrossField` uses clamped mollified cotangent weights `[1e-3, 1e4]` with lumped vertex areas (`mesh_ops/CrossField.cs`) and replaces fixed-count inverse power iteration (Knöppel et al. 2013, §7) with Lanczos iteration with full reorthogonalization (`mesh_ops/CrossField.cs`).

---

## 3. Q2 Optional integrable size and rotation field

### Contract

[code (read)] In: `Mesh`, a successful `CrossField`, `TargetEdgeLength`, `SizeAdaptation` (`Off`, `Scale`, `ScaleAndRotation`), and optional `SizeFunction` (`Func<Vector3d, double>`) (`mesh_ops/QuadRemesher.cs`; `mesh_ops/IntegrableFrames.cs`). Out: per-vertex `Spacing` (positive factors) and `Rotation` (radians), `CurlBefore`, `CurlAfter`, `internal bool SizeTargetApplied` (`mesh_ops/IntegrableFrames.cs`), and sample counts (`ValidSizeSamples`, `InvalidSizeSamples`, `ClampedSizeSamples`; `mesh_ops/IntegrableFrames.cs`); `QuadRemesher` records whether Q2 was accepted in `SizeAdaptationApplied` (`mesh_ops/QuadRemesher.cs`).

### Invariants after the phase

[code (read)] `QuadRemesher` applies the solved spacing and rotation to `PositionField` only when `fr.Success` and either `fr.SizeTargetApplied` (valid `SizeFunction` sample on a used vertex with `SizeWeight > 0`) or `SizeAdaptation != Off && CurlBefore > 0 && CurlAfter <= (1 - SizeAdaptationMinGain) * CurlBefore` (default `SizeAdaptationMinGain = 0.2`, `mesh_ops/QuadRemesher.cs`). Without `SizeFunction`, the mean of log-spacing `sigma` over used vertices is enforced to `0` (`mesh_ops/IntegrableFrames.cs`), and open-boundary vertices keep `phi = 0` (`mesh_ops/IntegrableFrames.cs`).

### Algorithm

[code (read)] `IntegrableFrames.Compute()` (`mesh_ops/IntegrableFrames.cs`) minimizes the squared triangle curl residual `1/2 sum_t |w_t|^2` over non-singular triangles, where each edge vector `a_e` in the averaged compatible cross frame is scaled by `exp(-0.5 * (sig_i + sig_j))` and optionally rotated by `0.5 * (phi_i + phi_j)` (`EdgeFactors`, `mesh_ops/IntegrableFrames.cs`):

```
IntegrableFrames.Compute():                                       # mesh_ops/IntegrableFrames.cs
  collect non-singular triangles; compute frame-aligned edge
    vectors a[t][e] = (V[j] - V[i]) / s in CompatOrient frame
  evaluate optional SizeFunction -> targetSig clamped to +-log(MaxSpacingRatio)
  compute initial Cost and CurlBefore (with ws = 0)
  u = (UseRotation && MaxRotationDegrees > 0) ? 2 : 1             # 1 unknown/vertex for Scale
  for step = 0 .. Iterations - 1 (default 40):
    Linearize -> residual w, Jacobian blocks B (boundary phi = 0)
    assemble rhs (+ SizeWeight target + BoundarySpacingWeight)
    if first step or refactor (every RefactorEvery = 8 or backtrack):
      assemble J^T J + Damping I -> SparseCholesky.Factorize()
      if ws == 0 && wb > 0: solve KKT gauge vector H^-1 1
    solve H d = rhs; project d onto sum(d_sigma) = 0 if ws == 0
    backtrack up to 8 halvings (clamping sig, phi) until cost < prev
    stop if relative cost gain < StopTolerance (0.001)
  if ws == 0: shift sig to mean 0 and recompute CurlAfter
  Spacing[v] = Exp(sig[i]); Rotation[v] = phi[i]
```

**Names** [code (read)]: `IntegrableFrames.Compute`, `IntegrableFrames.EdgeFactors`, `IntegrableFrames.Linearize`, `IntegrableFrames.Cost`, `SparseCholesky`.

### Known failure modes

[issue (cited)] Supplying a wall-thickness sizing field (`SizeFunction`) into `IntegrableFrames` did not close the Thingi10K gap: comment `7666017793` notes `"a wall-thickness size field and a 0.005 edge floor do not help either"` ([`#2535` comment 7666017793](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7666017793)), and the kill audit addendum reports `"the strong wall-thickness size field (fraction 1, floor 0.25 of the edge; run 49102462302) as a retry on the 162 refused models closes 7 (4.3 %), median run time 30 s. With the mild field (4) and the 0.005 floor (2) that is still far below the roughly 155 models needed for 99 %, so the kill of these levers for the 99 % goal stands"` ([`#2535` comment 7673044648](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7673044648)).

### Decisions and dropped ideas

[code (read)] Scale-only mode (`SizeAdaptationMode.Scale`) allocates one unknown per vertex (`u = 1`) instead of two (`mesh_ops/IntegrableFrames.cs`), halving the linear system size. Open-boundary `phi` columns are zeroed in `Linearize` (`mesh_ops/IntegrableFrames.cs`) and boundary log-spacing is regularized by `BoundarySpacingWeight = 0.05` (`mesh_ops/IntegrableFrames.cs`) with an exact KKT projection (`mesh_ops/IntegrableFrames.cs`) to prevent rim expansion on open meshes.

---

## 4. Q3 Multiresolution position field

### Contract

[code (read)] In: `Mesh`, a successful `CrossField`, `TargetEdgeLength`, optional `SpacingFactors` and `RotationAngles` from Q2, and options (`Sweeps = 20`, `Parallel = true`, `CornerAngleDegrees = 30`, `PreserveCreases = false`, `CreaseAngleDegrees = 30`, `MiddleRegularization = 0.05`; `mesh_ops/PositionField.cs`). Out: `PositionFieldStatus` (`Success` or `InvalidInput`), finest level `L0` with per-vertex lattice origin `Origins[i]` in the tangent plane of vertex `i`, vertex feature kind `Kind[i]` (`0` interior, `1` smooth boundary/crease, `2` corner/junction), and `SlotOffset` for integer lattice steps (`mesh_ops/PositionField.cs`).

### Invariants after the phase

[code (read)] Every vertex in `L0` has its lattice origin `o_i` rounded to the nearest lattice point to `V[i]` (`Round`, `mesh_ops/PositionField.cs`): `Kind == 2` corners are never merged in `Coarsen` and stay fixed in `Update`, and `Kind == 1` smooth boundary/crease vertices stay on a lattice line passing through `V[i]` by projecting out `Nrm[i]` and `Cb[i]` in `Update` (and during prolongation, `Nrm[i]` plus `Cb[i]` when `PreserveCreases`). Every hierarchy level is greedily coloured in compact-index order so no two adjacent vertices share a colour, and `Smooth` processes one colour at a time, making serial and parallel runs bit-identical.

### Algorithm

[code (read)] `PositionField.Compute()` (`mesh_ops/PositionField.cs`) implements a paper-only multiresolution extrinsic position-field solver derived from Jakob, Tarini, Panozzo, and Sorkine-Hornung (2015, §§3.3, 3.5):

```
PositionField.Compute():                                          # mesh_ops/PositionField.cs
  validate Field, TargetEdgeLength, SpacingFactors, RotationAngles
  L0 = BuildFinest(n):
    apply optional RotationAngles to CrossField direction 0
    collect feature edges: open boundary edges (+ MeshTopology.CreaseEdges if PreserveCreases)
    classify vertices: degree 0 -> Kind 0; degree 2 & turn <= CornerAngleDegrees -> Kind 1;
      else (degree != 2, sharp turn, or boundary-crease junction) -> Kind 2
  build coarse hierarchy by greedy closest-pair Coarsen():
    while top.N > 64 and levels.Count < 32:
      c = Coarsen(top)  # Kind 2 never merges; Kind 1 merges only along feature edges AB
      if c.N > 0.9 * top.N: break
  foreach level L: Prepare(L):
    snap Kind 1 orientation Q[i] to nearest cross direction to feature tangent D[i]
    precompute per-edge MiddlePoint(V[i], Nrm[i], V[j], Nrm[j], MiddleRegularization)
      and CompatOrient(Q[i], Nrm[i], Q[j], Nrm[j])
    deterministic greedy graph colouring (ColorStart, ColorOrder)
  initialize coarsest level O[i] = L.V[i]; Smooth(top, O, s)
  for level lv = top - 1 down to 0:
    prolong O[i] from parent O_coarse[ToCoarse[i]] onto tangent plane
      (& Cb if PreserveCreases && Kind == 1), Round()
    Smooth(L, O, s)  # Sweeps = 20 colour-by-colour Gauss-Seidel passes
```

[code (read)] In `Update` (`mesh_ops/PositionField.cs`) and `SlotOffset`, two neighbouring lattices are compared at `x = MiddlePoint(p_0, n_0, p_1, n_1, eps)` (the Tikhonov-regularized nearest point to the edge midpoint in both tangent planes, solving `[1 + eps, c; c, 1 + eps]` with `eps = MiddleRegularization = 0.05`). `x` is rounded first to the nearest lattice point `a` of vertex `i`, then `a` is rounded to the nearest lattice point `bb` of vertex `j`; the integer lattice offset is `(kq0 - kq1, kt0 - kt1)` and `mismatch = (a - bb).Length / s_i` (`s = Spacing(L, i, s0)`).

**Names** [code (read)]: `PositionField.Compute`, `PositionField.BuildFinest`, `PositionField.Coarsen`, `PositionField.Prepare`, `PositionField.MiddlePoint`, `PositionField.CompatOrient`, `PositionField.Smooth`, `PositionField.SlotOffset`.

### Known failure modes

[code (read)] Because `MiddlePoint` and `CompatOrient` operate independently on each mesh edge (`mesh_ops/PositionField.cs`), input edges longer than `s` skip lattice lines (`mesh_ops/QuadRemesher.cs`). On open meshes, interior lattice rows do not always align with the constrained boundary row (`Kind == 1`), leaving short edges along the boundary.

[issue (cited)] In the `#2535` stage-0 census and location check, `"The position field's quarter-turn matching disagrees with the field on 12 % of the faces of a failing model (0.4 % on closed ones)"` ([`#2535` comment 7669233008](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7669233008)), and `"Inconsistencies of the position field: 47 % thin, 90 % at a crease"` ([`#2535` comment 7670340714](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7670340714)).

### Decisions and dropped ideas

[code (read)] Instead of Jakob et al. (2015, §3.3)'s `s_p^2` brute-force search around `q_ij`, `PositionField` uses two sequential nearest-lattice roundings at `MiddlePoint` (`mesh_ops/PositionField.cs`). Instead of Jakob et al. (2015, §3.4)'s randomized vertex traversal, `PositionField` uses a fixed greedy graph colouring so parallel and serial runs produce identical bits (`mesh_ops/PositionField.cs`).

---

## 5. Q4 Polygon graph extraction, cleanup, crease repair, and planar/surface repairs

### Contract

[code (read)] In: `PositionField` (`L0`, `Origins`, `SlotOffset`), `Mesh`, and extraction options (`MaxFaceSides = 6`, `Cleanup = true`, `CollapseLength = 0.6`, `MismatchLimit = 0.5`, `PreserveCreases`, `CreaseAngleDegrees`, `CornerAngleDegrees`; `mesh_ops/QuadRemesher.cs`). Out: a `DPolyMesh` with counters `CollapsedEdges`, `RemovedValence2`, and `DroppedFaces` (`mesh_ops/QuadRemesher.cs`). If `Result.FaceCount == 0`, `ComputeStages()` fails with `NoFaces` (`mesh_ops/QuadRemesher.cs`).

### Invariants after the phase

[code (read)] Every kept face in `BuildFaces` (`mesh_ops/QuadRemesher.cs`) has `3 <= sides <= MaxFaceSides` and either positive projected area against the sum of its vertex normals or rescue by `SurfaceFaceDeviation` (`BuildFaces` itself does not filter repeated vertices, which are rejected by `SurfaceRebuildAccepted` via `HasNoRepeatedVertex`). Every vertex whose kept faces split into multiple edge-connected fans is duplicated once per fan, preventing non-manifold pinch vertices in the extracted polygon mesh. Both `TryPlanarize` and `SurfaceRotationRepair` run only when `dropped > 0`, so runs with zero dropped faces are untouched bit for bit.

### Algorithm

```
Extract(pf):                                                      # mesh_ops/QuadRemesher.cs
  union-find over L0 edges with (dq, dt) == (0, 0) and mismatch <= MismatchLimit (0.5)
  build PolyGraph cluster nodes (Kind 2 > Kind 1 > Kind 0):
    average origin & spacing Spc over members of highest Kind;
    average normal over all members (!PreserveCreases) or highest Kind (PreserveCreases)
  link cluster pairs across edges with |dq| + |dt| == 1 and mismatch <= MismatchLimit
  if Cleanup: CleanupGraph(g, s, CollapseLength = 0.6):
    up to 8 rounds:
      collapse shortest edge < CollapseLength * s * min(Spc[a], Spc[b]) (
        skip two Kind == 2 corners; higher Kind keeps position)
      remove interior (Kind == 0) valence-2 vertices
      PruneDangling(g) (iteratively unlink degree <= 1 vertices)
  if PreserveCreases:
    build CreaseIndex from MeshTopology.CreaseEdges
    BuildWithCreaseRepair:
      Snap Kind 2 to crease corners (<= 0.35 s) and Kind 1 to chains (<= 0.25 s)
      RepairLinks along crease chains
      SplitLongEdges deviating > SplitTolerance (0.08 s) up to
        CreaseSplitBudget (0.03 * faceCount)
      if dropped > 0 and !SkipCrossingRepair: TryPlanarize over candidate graphs
  else:
    poly = BuildFaces(g, MaxFaceSides, out dropped)
    if dropped > 0 and !SkipCrossingRepair:
      poly = TryPlanarize(g, MaxFaceSides, poly, ref dropped, out repaired)
    if dropped > 0 and !SkipCrossingRepair and !SkipSurfaceRepair:
      poly = SurfaceRotationRepair(repaired, Mesh, MaxFaceSides, poly, ref dropped)
```

[code (read)] `BuildFaces` (`mesh_ops/QuadRemesher.cs`) sorts each vertex's neighbours counter-clockwise in its tangent plane, traces every directed half-edge to the face on its left, votes majority orientation across vertex normals, drops loops outside `[3, MaxFaceSides]` or facing away (`!(a > 0)` unless rescued), and splits multi-fan vertices.

[code (read)] `TryPlanarize` calls `RemoveCrossings` (`mesh_ops/QuadRemesher.cs`), which removes the longer non-chain edge of any proper 2D crossing in the mean-normal plane whose 3D segments pass within `CrossingDistance` (`0.2`) of the shorter edge, keeping the rebuilt mesh only if it drops strictly fewer faces.

[code (read)] `SurfaceRotationRepair` (`mesh_ops/QuadRemesher.cs`) collects vertices on bad loops (up to `SurfaceMaxLoop = 32` vertices, skipping pure input-boundary loops, capped at `SurfaceMaxVertices = 256`). For each bad vertex, it unfolds shortest triangle strips (Dijkstra up to `SurfaceMaxTriangles = 24`, `SurfaceMaxExpanded = 400`) to reorder neighbours by surface direction (`SurfaceRotations`), passes a sliver rescue predicate (`SurfaceFaceDeviation <= SurfaceSliverTolerance = pi/180` plus `IsSimpleInChart` and empty-wedge check), and if bad loops remain, also removes surface-crossing non-chain links (`SurfaceCrossings`, capped at `SurfaceMaxCrossingVertices = 32`). A rebuild is accepted only by `SurfaceRebuildAccepted`: strictly fewer dropped faces, no more boundary edges, and `HasNoRepeatedVertex`.

**Names** [code (read)]: `QuadRemesher.Extract`, `QuadRemesher.CleanupGraph`, `QuadRemesher.PruneDangling`, `QuadRemesher.BuildFaces`, `QuadRemesher.BuildWithCreaseRepair`, `QuadRemesher.TryPlanarize`, `QuadRemesher.RemoveCrossings`, `QuadRemesher.SurfaceRotationRepair`, `QuadRemesher.SurfaceCrossings`, `QuadRemesher.SurfaceFaceDeviation`, `QuadRemesher.IsSimpleInChart`, `QuadRemesher.CreaseIndex`.

### Known failure modes

[issue (cited)] Missing unit links, folded loops, and non-planar tangent-plane neighbour orders at sharp folds drop faces and open holes. Before `RemoveCrossings` and `SurfaceRotationRepair`, `#1674` found `"DroppedFaces = 1 and 5 to 7 boundary vertices in the output (the inputs are closed)"` ([`#1674`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1674)), `#1689` found `"drops a face in 18 of the 72 default configurations of the pass-count sweep, even after the crossing repair"` ([`#1689`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1689)), and `#1696` traced the last fold-corner crossings where `"the 3D chords pass about 0.4 of the shorter link apart, and its limit is 0.2"` ([`#1696`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1696)).

[issue (cited)] On narrow open strips, `#1179` documented degenerate stars (`"19 triangles around one boundary vertex at w = 0.1, s = 0.04"`): splitting multi-fan vertices in `BuildFaces` restored manifoldness, `"so the star itself, the off-surface vertex and the poor quads remain"` ([`#1179`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1179)).

### Decisions and dropped ideas

[code (read)] Default `CollapseLength` is `0.6` (`mesh_ops/QuadRemesher.cs`), relative to the minimum cluster spacing `min(Spc[a], Spc[b])` so `SizeAdaptation` cells are not collapsed prematurely. Global crossing rejection at linking time (option A1 of `docs/internal/design/QUAD_EXTRACTION_GUARANTEE.md`) was not built because crossing repair and `QuadHoleFill` handle dropped faces locally without disturbing closed runs (`mesh_ops/QuadRemesher.cs`).

---

## 6. Q5 Optional pure-quad repair

### Contract

[code (read)] In: closed `Mesh`, `CrossField`, `PositionField`, `TargetEdgeLength`, and `SignPenalty` (default `true`; `mesh_ops/QuadRemesher.cs`; `mesh_ops/QuadFlowRepair.cs`). Out: `PureQuadStatus` (`NotRequested`, `Success`, `OrientationFolds`, `FlippedFaces`, `NotManifold`, `FlowInfeasible`, `BudgetExceeded`; `mesh_ops/QuadRemesher.cs`), `Result` (replaced only on `PureQuadStatus.Success`), `InvertedTriangles`, `FlippedQuads`, `FlowSeconds`, `RepairSeconds`, and diagnostic-only `PureQuadAreaRatio` / `PureQuadAreaRatioAfterFlow` (`mesh_ops/QuadRemesher.cs`; `mesh_ops/QuadFlowRepair.cs`).

### Invariants after the phase

[code (read)] Every triangle offset `D[0], D[1], D[2]` is an integer pair (`Off`), so triangle orientation `det(D[0], D[1])` is an exact integer test (`mesh_ops/QuadFlowRepair.cs`). `Run()` accepts an extracted mesh only if `MapCloses()` passes (`D[0] + D[1] + D[2] == 0` on every triangle and `D_nb == -R^rot D` on every shared edge), `InvertedTriangles == 0`, `SolvePositions()` succeeds with finite coordinates, and `CheckExtracted()` confirms zero bad/unpaired triangles, finite vertices, `IsManifold`, `QuadFraction == 1`, `BoundaryVertices == 0`, and `FlippedQuads == 0`. Every budget is counted deterministically, never timed (`SatTotalBudget = 300000`, `SatAttemptBudget = 100000`, `SatMaxAttempts = 20000`, `MaxSplits = 400000`, `MaxFlowCapacity = 40`, `GreedyWorkLimit = 400000000`).

### Algorithm

[code (read)] `QuadFlowRepair.Run()` (`mesh_ops/QuadFlowRepair.cs`) executes eight serial steps, and `QuadRemesher.ComputeStages()` retries once with `FreeFrozenEdges = true` when the first attempt fails and `FrozenEdges > 0` (`mesh_ops/QuadRemesher.cs`):

```
QuadFlowRepair.Run():                                             # mesh_ops/QuadFlowRepair.cs
  1. BuildOffsets(): per mesh edge e = (u < v), compute compatible
       quarter-turn gA[e], rounded offset dA[e], real offset rA[e],
       and geometric frame projection rGeoA[e] (using local spacing s * spc[v])
     BuildTriangles(): store per-triangle D, Dr, Dg, Nb, NbS, Rot
     reject FlowInfeasible if any triangle has a boundary (Nb < 0)
  2. SolveFlow() prep: BFS equation rotation rho[f]; identify
       balanced edges (+1/-1 network columns) vs frozen holonomy edges;
       clamp initial Dv to [-2, 2]
     if FreeFrozenEdges && FrozenEdges > 0:
       FreeFixedVariables() via MinCostFlow on doubled 2*NN skew-symmetric
       network (capacity [-2, 2]), rounding half-steps via RoundHalfStep()
     cost-guided lazy min-heap balancing of frozen edges to zero
       component imbalance (fallback: zero frozen edges if tot > 0)
  3. SolveFlow() network: MinCostFlow successive shortest paths   # solvers/MinCostFlow.cs
       with growing capacity H = 2, 4, ..., MaxFlowCapacity (40);
       StepCost: c = MarginalCost(a, b, r); if SignPenalty && |b| > |a|
       && b * rGeo < 0 && |rGeo| > SignTolerance: c = max(c, 5) * 100
  4. Subdivide(): binary min-heap (|d|inf desc, tri, slot) splits
       every edge with |d|inf > 1 up to MaxSplits (400000)
  5. Greedy(): up to 100 passes moving vertex lattice points
       around closed zero-holonomy fans to reduce negative det sum
  6. RepairSat(): for each inverted seed triangle (up to 10000    # solvers/GroupSatSolver.cs
       rounds), BFS rings 1..SatMaxRing (6), solve 9-value-per-edge
       implication CNF via GroupSatSolver (chronological DPLL + 2WL)
  7. SolvePositions(): contract d == 0 edges via union-find;
       SparseCholesky least squares with anchor = 0.5
  8. Extract(): group non-degenerate triangles by hypotenuse
       clusters, cancel 2-gons (PairQuad), project vertices onto
       input mesh, check unprojected/projected/nearest-tri normals
       (IsQuadFlipped) and CheckExtracted()
```

**Names** [code (read)]: `QuadFlowRepair.Run`, `QuadFlowRepair.SolveFlow`, `QuadFlowRepair.FreeFixedVariables`, `QuadFlowRepair.RoundHalfStep`, `QuadFlowRepair.Subdivide`, `QuadFlowRepair.Greedy`, `QuadFlowRepair.RepairSat`, `QuadFlowRepair.SolvePositions`, `QuadFlowRepair.Extract`, `QuadFlowRepair.IsQuadFlipped`, `QuadFlowRepair.PairQuad`, `QuadFlowRepair.CheckExtracted`, `MinCostFlow.Solve`, `GroupSatSolver.Solve`.

### Known failure modes

[code (read)] Open meshes fail immediately with `FlowInfeasible` (`mesh_ops/QuadFlowRepair.cs`), and `PreserveCreases && PureQuads` is rejected as `InvalidInput` (`mesh_ops/QuadRemesher.cs`). On walls thinner than `s`, the nearest-triangle orientation test at a quad midpoint (`mesh_ops/QuadFlowRepair.cs`) can pick the opposite wall and flag a valid quad as `FlippedFaces`, causing a conservative fallback to Q4.

[issue (cited)] While `PureQuads` improved on the 54-run procedural gate from `"25 / 54 (46.3%) to 43 / 54 (79.6%) with uniform spacing and 48 / 54 (88.9%) with SizeAdaptation = ScaleAndRotation"` ([PR `#1293`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/1293)) and `"10 of the 11 fallbacks become clean"` (`"| SizeAdaptation Off | 43 | 52 | 10 / 1 | 53 | 0 |"` under columns `library clean | jumps clean | gained / lost | clean with either | undetected bad`, [PR `#1389`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/1389)) with the doubled-network `FreeFrozenEdges` second attempt, on the 850 Thingi10K models it closed only `"32 of 850 (3.8 %) at 0.04 and 36 (4.2 %) at 0.02"` with `"BudgetExceeded 786 (92 %)"` ([`#2535` comment 7604882446](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7604882446)).

### Decisions and dropped ideas

[code (read)] `PureQuadAreaRatio` and `PureQuadAreaRatioAfterFlow` (`mesh_ops/QuadFlowRepair.cs`) are diagnostic-only and do not trigger fallback. `FreeFrozenEdges` runs only as a second attempt after a failed first attempt (`mesh_ops/QuadRemesher.cs`) so already-clean runs remain bit-identical.

---

## 7. Q6 Closure guard, hole-fill fallback, and retry ladder

### Contract

[code (read)] In: the Q4/Q5 result, caller `Mesh`, `closed = caller.IsClosed()`, and guard/retry flags (`ClosedOutputGuard = true`, `HoleFallback = true`, `RemeshRetry = true`, opt-in `RetryFinerScales = false`, `RetryAdaptedEdge = false`, `RetryAlignCreases = false`; `mesh_ops/QuadRemesher.cs`). Out: either a verified `Success` (closed polygon and triangulated mesh covering `>= MinOpenCoverage` for closed inputs, or total coverage `>= MinOpenCoverage` for open inputs) or an explicit refusal keeping the `Result` for diagnosis: `NoFaces` (open or partial), or `NotClean` from the check after these steps (closed, but folded or inside out) (`mesh_ops/QuadRemesher.cs`).

### Invariants after the phase

[code (read)] Every tier in Q6 is strictly failure-only: an input that already satisfies the guard on an earlier tier never enters a later tier and is unchanged bit for bit (`mesh_ops/QuadRemesher.cs`). Tier 1 (`RefinedCopy`) accepts a closed result on `openOf(second.Result) == null` without checking Euler characteristic; tier 2 (`QuadHoleFill.TryClose`, `mesh_ops/QuadHoleFill.cs`) enforces closure, manifoldness, used-vertex Euler characteristic, facing, vertex retention, area `<= 1.1 * input`, and coverage `>= 0.5`; tiers 3–6 enforce `RemeshedRefusal(result, caller, open)` (`mesh_ops/QuadRemesher.cs`): `open == null`, `PolyMeshMetrics.Compute(result).EulerCharacteristic == caller.VertexCount - caller.EdgeCount + caller.TriangleCount`, and `CoversEnough(cover)` (`>= 0.5`).

### Algorithm

```
Q6 guard & retry ladder (ComputeCore, after first ComputeStages): # mesh_ops/QuadRemesher.cs
  guarded = ClosedOutputGuard && Field == null && Frames == null
  openOf(r) = memoized OpenReason(r):
    BoundaryVertices > 0 -> open; else ToDMesh3 -> skipped > 0 or BoundaryEdges > 0 -> open
  1. RefinedCopy retry (closed: NoFaces or open; open: NoFaces or leastCompCov < 0.9):
       fine = RefinedCopy(caller, 0.5 * s)                        # midpoint splits, budget 4*T+250000, needle cap, stop at a standstill (#3342)
       run clone on fine; keep if closed (or higher coverage on open)
  2. QuadHoleFill.TryClose (closed & open != null & PureQuadStatus != Success):  # mesh_ops/QuadHoleFill.cs
       extract boundary hole cycles (splitting figure-8 revisits) # mesh_ops/QuadHoleFill.cs
       cap: <= MaxHoles (64) holes, <= MaxHoleSides * maxSides (48 at default MaxFaceSides = 6)
       A2/A3 loop: split each hole via SplitInto (BestChord in Newell plane + ExactPredicates.Orient2d
         or ShortestFacingChord); if !SplitInto (facing failure, no chord, or split guard 4 * loop.Length
         exceeded), MergeWithNeighbour (<= MaxMerges = 4)
       A4 loop: split faces blocked in ToDMesh3 (<= MaxBlockedSplits = 64)
       accept iff OpenReason == null, IsManifold, MaxSides <= maxSides, used-vtx Euler == input,
         all added faces face nearest input tri, no vertex dropped, area <= 1.1 * input, leastCov >= 0.5
  3. TryRemeshedRun (default on, closed & open/NoFaces):
       copy = RemeshedCopy(caller, 0.5 * s, RemeshedCopyFeatureAngle)  # 20 Remesher passes
       run clone with RemeshRetry/RetryAdaptedEdge/RetryAlignCreases = false (RetryFinerScales inherited)
       accept iff Status == Success && RemeshedRefusal == null
       (default on, RemeshedCopyKeepsWalls: the same first with a copy made with SeparateSweeps and KeepNarrowGaps; if a run on it is taken and the end is not clean, the run with false decides)
  4. TryFinerRun (opt-in RetryFinerScales, closed & open/NoFaces):
       for scale in {0.85, 0.7}: run clone at scale * s (with retries 1-3); accept first RemeshedRefusal == null
  5. TryAdaptedRun (opt-in RetryAdaptedEdge, closed & open/NoFaces):
       edge = clamp(2 * p05(InscribedSphere MeshWallThickness), [AdaptedEdgeFloor * diag, s])
       if edge <= 0.97 * s: run clone at edge with RetryAdaptedEdge/RetryAlignCreases = false
         (retaining retries 1-4 when RetryFinerScales is set); accept iff RemeshedRefusal == null
  6. TryAlignCreasesLadder (opt-in RetryAlignCreases, closed &
       !AlignCreases & !PreserveCreases, open/NoFaces or coverage < 0.5):
       for angle in AlignCreasesLadder ({60, 45}):
         run clone with AlignCreases = true, CreaseAngleDegrees = angle, RetryAlignCreases = false
           (FeaturePreservingRemeshedCopy keeps the caller's setting, default false)
         accept first RemeshedRefusal == null
  7. Final backstop:
       if open != null -> Fail(NoFaces)
       if closed and Coverage < MinOpenCoverage (0.5) -> Fail(NoFaces)
       if !closed and totalCoverage < MinOpenCoverage (0.5) -> Fail(NoFaces)
  8. CheckResult & MeasureResult (ResultCheck != Off):
       MeasureResult records FoldedFaces, ResultDistance, NotCleanReason, SelfIntersections (-1 if unchecked), and VolumeRatio (NaN if unchecked or open)
       TryCleanRun ({0.85, 0.75} * s) if RetryNotClean && closed && NotCleanReason != null
       if still not clean && RemeshedCopyKeepsWalls && RetryNotClean && !(PureQuads && PureQuadStatus == Success):
         TryCreaseAlignedCopyClean: one wall-keeping copy (45 deg features if creases exist)
           attempt 1 (if creases & caller left crease options off): AlignCreases = true
           attempt 2 (if CurvatureAlignment == 0): CurvatureAlignment = 1.0
           each tries plain extract, and if !PureQuads: guarded extract (dot >= 0.0) and
           4 PositionField variants (coarsenDot 0.0 plain; 0.5, 0.0, 0.7 with parallel transport & safe midpoint)
           AcceptIfClean accepts only RemeshedRefusal == null && NotCleanReason == null && SelfIntersections == 0 && !(VolumeRatio < 0.75)
           if all fail, cross, or lose too much volume, earlier result stays bit for bit
       if Status == Success && NotCleanReason == null && VolumeRatio < 0.90 && RemeshedCopyKeepsWalls && RetryNotClean && ClosedOutputGuard && !PureQuads:
         TryVolumeCopyClean: evaluates all TryCreaseAlignedCopyClean variants on one shared wall-keeping copy
           checks volume ratio before MeasureResult (ties still proceed to distance for tie-break)
           picks candidate closest to VolumeRatio == 1.0 (tie-break: smaller ResultDistance, then variant order)
           accepted iff clean (NotCleanReason == null, FoldedFaces == 0), manifold with identical per-component Euler/count,
             SelfIntersections == 0, VolumeRatio in [0.75, 1.10], >= 0.02 closer to 1.0, ResultDistance <= MaxResultDistance,
             and FaceCount in [0.5, 2.0] * targetFaces (from SizeFunction on copy when set); otherwise earlier result stays bit for bit
```

[code (read)] Underneath `OpenReason`, `DPolyMesh.ToDMesh3` (`mesh/SimpleQuadMesh.cs`) ear-clips faces of `4..MaxEarClipVertices` (`256`) in the Newell-normal plane and passes over any ear cut that already exists as a mesh edge or earlier cut (`avoid`) so a closed manifold polygon mesh does not lose triangles to non-manifold cuts in `DMesh3`. Larger faces get a fan or, with an inward corner, `ConstrainedDelaunayMesh2`, without that rule.

**Names** [code (read)]: `QuadRemesher.OpenReason`, `QuadRemesher.Coverage`, `QuadRemesher.RefinedCopy`, `QuadRemesher.TryRemeshedRun`, `QuadRemesher.RemeshedCopy`, `QuadRemesher.TryFinerRun`, `QuadRemesher.TryAdaptedRun`, `QuadRemesher.TryAlignCreasesLadder`, `QuadRemesher.RemeshedRefusal`, `QuadHoleFill.TryClose`, `DPolyMesh.ToDMesh3`, `PolyMeshMetrics.Compute`.

### Known failure modes

[issue (cited)] `RefinedCopy` uses midpoint splits, which preserve sliver aspect ratios on needle triangles; `#2227` caught `"47 s on a 52-triangle input in the frame 'rotated, 1e-3, utm'"` and `"Success whose result covers only 0.05-0.3 of the area of a closed input"` ([`#2227`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2227)), fixed by adding the needle cap in `RefinedCopy` (`mesh_ops/QuadRemesher.cs`) and the closed-input `MinOpenCoverage` guard.

[issue (cited)] `QuadHoleFill` cannot rescue globally torn or multi-fragment extractions: `"After capping every hole with a disk, only 6 of the 157 have the input's Euler characteristic"` and `"Reasons the existing QuadHoleFill gives up, last attempt per model: no valid split after 4 merges 49, too many holes 27, a new face faces away 20, Euler mismatch after the fill 38, a hole above 48 sides 14"` ([`#2535` comment 7666017793](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7666017793)).

[issue (cited)] `RetryAlignCreases` runs a full remesher pipeline (including `RetryFinerScales` and `RetryAdaptedEdge` when enabled) per rung and exceeds the 20 s per-input rule: `"median 43 s, up to 144 s per model on the 50 closed models of the 850 list, max 199 s on ABC. Diagnosis (run 49572338524, 6 slow models): every model builds 15 to 18 remeshed copies in three groups (feature angle -1, 60, 45), each copy under 1 s for small meshes but 345 s wall on 188498 (1108 triangles)"` ([`#2535` comment 7806625019](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7806625019), folding [`#2809`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2809)).

### Decisions and dropped ideas

[issue (cited)] Three opt-in retries (`RetryFinerScales`, `RetryAdaptedEdge`, `RetryAlignCreases`) were kept default-off because they change face density (`RetryFinerScales`: `"about 1.4 to 2.1 times the faces"`, [PR `#2619`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2619); `RetryAdaptedEdge`: `"within [AdaptedEdgeFloor (0.01) x diagonal, TargetEdgeLength]"`, `mesh_ops/QuadRemesher.cs`, [PR `#2652`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2652)) or runtime (`RetryAlignCreases`: `"the 50 closures take a median 43 s per model (up to 144 s, ABC up to 199 s)"`, [PR `#2792`](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2792)). Crease lattice lines without corner pins in `PositionField` were tested and dropped by coordinator decision: `"no opt-in tier, no held-out or ABC runs"` ([`#2535` comment 7725829411](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7725829411)).

---

## 8. Literature placement

[inferred] **Cross field (Q1) vs. Knöppel et al. (2013) and MIQ (Bommes et al. 2009).** Knöppel et al. (2013, §§2–3, 6.1) eliminate integer period jumps by representing an `n`-RoSy field as `u = z^n` on a complex line bundle and solving a generalized Hermitian eigenvalue problem (`A u = lambda M u`, Eq. (15)) or a single aligned linear system (`Eq. (16)`), whereas MIQ (Bommes et al. 2009, §§4.1–4.2) minimizes squared angle differences with integer edge period jumps via greedy rounding (§2.1). `CrossField` (`mesh_ops/CrossField.cs`) adopts Knöppel et al.'s complex line-bundle representation and index formula (§6.1.3 Eq. (19)), using clamped cotangent weights, Lanczos iteration, and Rusinkiewicz (2004, §§3.1–3.4) principal curvatures (`mesh_ops/MeshPrincipalCurvature.cs`). Why: this comparison maps the implementation read at `e39ae43eeffc69745e4b8731f5c0de8ed5f83101` onto the formulations read in full in Knöppel et al. (2013), Bommes et al. (2009), and Rusinkiewicz (2004).

[inferred] **Position field and extraction (Q3–Q4) vs. Instant Field-Aligned Meshes (Jakob et al. 2015).** Jakob et al. (2015, §§3.3, 3.5–3.6) optimize discontinuous per-vertex tangential lattices by local Gauss-Seidel on a multiresolution vertex hierarchy, allowing position singularities (T-junctions, triangles, pentagons) whose count grows with mesh resolution (§3.6). `PositionField` (`mesh_ops/PositionField.cs`) and `QuadRemesher.Extract` (`mesh_ops/QuadRemesher.cs`) implement this local-lattice architecture from the paper, substituting deterministic graph colouring, Tikhonov-regularized `MiddlePoint`, two-step rounding, and post-extraction crossing/surface/hole repairs (`TryPlanarize`, `SurfaceRotationRepair`, `QuadHoleFill`). Why: this comparison contrasts the code read at `e39ae43eeffc69745e4b8731f5c0de8ed5f83101` with the full text of Jakob et al. (2015, §§3.3–3.6).

[inferred] **Why Q1–Q5 differs from global seamless parametrization (QuadCover 2007, MIQ 2009, IGM 2013).** QuadCover (Kälberer, Nieser, and Polthier 2007, §§2.1–2.5, 3.1, 4.1) lifts a frame field onto a 4-sheeted branched covering, extracts an integrable field by Hodge decomposition (§4), and rounds harmonic cut-graph periods (`2Z` for pure quads, §4.1 Eq. (11)); MIQ (Bommes et al. 2009, §§5, 5.4) cuts the mesh to a disk with singularities on the boundary and enforces integer singularity coordinates and grid-automorphism cut transitions via greedy mixed-integer rounding (§2.1) plus iterative local stiffening (§5.4); IGM (Bommes et al. 2013, §§2, 3.1–3.3) shows that greedy rounding plus stiffening still produces folded or collapsed triangles when target edge length approaches singularity spacing, and adds convex Fermat-point orientation constraints (§3.1), parametric complexity reduction (§3.2), and singularity separation constraints `|Delta u| >= 1` or `|Delta v| >= 1` (§3.3). Why: `geometry3Sharp` has no global cut-graph mixed-integer parametrization solver (`IntegrableFrames` borrows only the scale/rotation freedom of MIQ's global map in a local curl-minimization solve, `mesh_ops/IntegrableFrames.cs`), and the `#2535` rounding spike reproduced IGM's scale-dependent flip behaviour on real Thingi10K models (Section 9).

---

## 9. Known limits and open problems

### 9.1 The 99 % target (`#2535`) and current measured closed rates

[issue (cited)] The package tracker [`#2535`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535) sets a **99 %** closure target on the 850 closed clean Thingi10K models at target edge `0.04` of the bounding-box diagonal (`"Reaching 99 %"`, [`#2535` comment 7660920444](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7660920444); `"What it means for the 99 % goal"`, [`#2535` comment 7790637316](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7790637316)).

[issue (cited)] **Current measured rates** (strict judge: closed, manifold, matching input Euler characteristic, target `0.04 * diag`):
- [issue (cited)] **Default path** (`RemeshRetry = true`, opt-ins off): `"453 (53.3 %)"` of 850 at `0.04` and `"576 (67.8 %)"` at `0.02`, up from `"119 (14.0 %)"` and `"154 (18.1 %)"` before `#2576` ([`#2535` comment 7611892999](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7611892999)).
- [issue (cited)] **Opt-in `RetryFinerScales` + `RetryAdaptedEdge`**: `"687 of 850 close (80.8 %), against 567 with RetryFinerScales alone; 0 lost"` ([PR `#2652` comment 7651236761](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2652#issuecomment-7651236761)).
- [issue (cited)] **Full opt-in stack** (adding `RetryAlignCreases` with default rungs `{60, 45}`, PR `#2792`): on the 850 list, `"687 of 687 old successes unchanged"` plus `"Closures: 49 (rung 60: 41, 45: 8)"` ([PR `#2792` comment 7716988550](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2792#issuecomment-7716988550)), leaving `"114 remaining failures"` ([`#2535` comment 7721104608](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7721104608)); on 417 unseen Thingi10K models, `"With the ladder 88.0 % of the 417 close (345 + 22 = 367)"` ([`#2535` comment 7699486411](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7699486411)); on 287 clean ABC models (chunk 0000), `"257 of 287 succeed (89.5 %), 30 fail"` and `"The ladder closes 10 of 30 failures (33 %, rungs 60: 9, 45: 1); 20 stay NoFaces"` ([`#2535` comment 7715171666](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7715171666)).

### 9.2 Open failure classes

[issue (cited)] **1. Observable strata of the 114 remaining Thingi10K failures (full opt-in stack).** Comment `7721104608` reports (`"Descriptive, no cause is claimed"`), with table columns `class (input components, mean genus per component) | failing | of models in class | class success rate`: `"| single component, genus < 4 | 32 | 543 | 94 % |"`, `"| single component, genus >= 4 | 45 | 168 | 73 % |"`, `"| several components, genus < 4 | 26 | 120 | 78 % |"`, `"| several components, genus >= 4 | 11 | 19 | 42 % |"`. Across the 114 failures: `"Thin share (inward ray < 0.5 edge) >= 25 %: 71 of the 114 (thin < 25 %: 43)"`; `"Failure messages: 108 'faces do not close up' (open result), 5 'no face extracted', 1 coverage refusal"`; `"Field index sum equals the Euler characteristic on 29 of the 114 only; 85 have a mismatch (singularities that do not add up to chi)"` ([`#2535` comment 7721104608](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7721104608)).

[issue (cited)] **2. Thin-wall rims and sharp-crease field/position defects.** Before the crease ladder (163 failures), `"140 of the 163 failures are thin models. Without thin walls, genus 8 or more fails 3 of 40 (7.5 %); with them, 46 of 46"` ([`#2535` comment 7669233008](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7669233008)), and `"thin with 25 % or more crease faces: 97 of 104 fail; thin with under 10 % creases: 23 of 47; creased without thin walls: 8 of 57; neither: about 3 %"` ([`#2535` comment 7670340714](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7670340714)).

[issue (cited)] **3. Global greedy rounding + stiffening is insufficient for the 99 % target (paused).** A global MIQ-style rounding spike (S1–S5 with stiffening and 32 batches) on 32 single-component genus `< 4` targets and 32 controls measured flipped area share across grid scales (`grid edge f x h | targets median | targets <0.1 % | targets <1 % | controls median | controls <0.1 % | controls <1 %`): `"| 1 | 3.4 % | 0 | 10 | 0.10 % | 17 | 26 |"` and `"| 0.25 (finer) | 0.92 % | 6 | 16 | 0.005 % | 27 | 31 |"`. The comment concludes: `"Stopped, cause understood: the flips after S5 are rounding error relative to the local feature size, not an implementation fault"`, `"even there only 6 of 31 targets and 27 of 31 controls pass the 0.1 % bar. Gate 2 (controls 90 % at 0.1 % at the asked scale) is not met at f=1 (17 of 31)"`, and `"Making rounding injective needs a method change (per-triangle orientation constraints and cone separators with an integer solver, or quantizing integer edge lengths of a motorcycle-graph T-mesh), which is a package of its own"` ([`#2535` comment 7790637316](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7790637316)). Black-box QuadWild (`cgg-bern/quadwild-bimdf`) on those 64 models closed `"15 (47 %)"` of the 32 targets and `"20 (62.5 %)"` of the 32 controls, with `"7 of 64 timed out (600 s), which counts as failure here."` ([`#2535` comment 7728798977](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7728798977)).

[issue (cited)] **4. Local hole-fill ceiling and large lost regions (`#2399`).** Capping open boundaries with disks cannot fix lost handles or fragmented extractions: `"Ceiling of any local hole-filling tier: about 6 models (0.7 %)"` ([`#2535` comment 7666017793](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7666017793)); on the nightly sweep `#2399` noted `"this class of 'large lost regions' is 102 of the 215 refusals that remain after the fallback"` ([`#2399`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2399)).

[issue (cited)] **5. `PureQuads` on real data, open meshes, and sharp creases.** On Thingi10K, `PureQuads` closed `"32 of 850 (3.8 %) at 0.04 and 36 (4.2 %) at 0.02"` with `"BudgetExceeded 786 (92 %)"` ([`#2535` comment 7604882446](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7604882446)). By code design, `PureQuads` rejects open meshes (`FlowInfeasible`, `mesh_ops/QuadFlowRepair.cs`) and refuses combination with `PreserveCreases` (`InvalidInput`, `mesh_ops/QuadRemesher.cs`).

[issue (cited)] **6. `RetryAlignCreases` runtime above the 20 s rule (`#2809`, folded into `#2535`).** `"opt-in RetryAlignCreases ladder (PR #2792) runs a whole pipeline per rung: median 43 s, up to 144 s per model on the 50 closed models of the 850 list, max 199 s on ABC. Diagnosis (run 49572338524, 6 slow models): every model builds 15 to 18 remeshed copies in three groups (feature angle -1, 60, 45), each copy under 1 s for small meshes but 345 s wall on 188498 (1108 triangles)"` ([`#2535` comment 7806625019](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7806625019); [`#2809`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2809)).

[issue (cited)] **7. Rare wrong-genus successes on the default path, triangulation tie-break sensitivity, and open-strip stars.** On the default path (which checks `OpenReason` and `MinOpenCoverage` but not Euler characteristic when Q4 closes on the first try or on `RefinedCopy`; `mesh_ops/QuadRemesher.cs`), held-out Thingi10K recorded `"One default-path success (79241, no rung) has Euler characteristic 2 against the input's -2: a default-path property"` ([`#2535` comment 7699486411](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7699486411)) and ABC chunk 0000 recorded `"(2 of the 257 default successes do not; that is the default path's existing property.)"` ([`#2535` comment 7715171666](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7715171666)). Triangulation tie-breaks and triangle order also affect `QuadRemesher` (`"master's plate, random tie flips, seeds 1 to 7 (149 to 183 flips each) | NoFaces"`, [`#2338`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2338); `"0 splits in 3 seeds; 3344 to 3584 splits in 3; NoFaces in 2 (seeds 1 and 8)"`, [`#2339`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2339)), and narrow open strips can retain off-surface degenerate stars (`"the star itself, the off-surface vertex and the poor quads remain"`, [`#1179`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1179)).

---

## 10. Tests and oracles

[code (read)] The unit and nightly test files under `tests/geometry3Sharp.Tests/` pin each phase independently, with similarity-invariance tests (`Similarity` helper) in the suites cited below:
- [code (read)] **Q1 (`CrossField`, `MeshPrincipalCurvature`):** `tests/geometry3Sharp.Tests/CrossFieldTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/CrossFieldDegenerateVertexTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/CrossFieldHalfTurnTieTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/CrossFieldWrapOddTests.cs` (`Similarity`).
- [code (read)] **Q2 (`IntegrableFrames`):** `tests/geometry3Sharp.Tests/QuadSizeAdaptationTests.cs` (`Similarity`).
- [code (read)] **Q3–Q4 (`PositionField`, `Extract`, cleanup, creases, crossings, surface repair):** `tests/geometry3Sharp.Tests/QuadRemesherTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherDefaultOutputTests.cs`, `tests/geometry3Sharp.Tests/QuadCollapseDefaultTests.cs`, `tests/geometry3Sharp.Tests/QuadCreasePreservationTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadCreaseRepairTests.cs`, `tests/geometry3Sharp.Tests/QuadRemesherCrossingTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherTryPlanarizeTests.cs`, `tests/geometry3Sharp.Tests/QuadRemesherSurfaceRepairTests.cs`, `tests/geometry3Sharp.Tests/QuadRemesherSurfaceRepairSweepTests.cs`, `tests/geometry3Sharp.Tests/QuadNonManifoldVertexTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadExtractionInvariantsTests.cs`, `tests/geometry3Sharp.Tests/QuadPipelineCoreMathTests.cs` (`Similarity`).
- [code (read)] **Q5 (`QuadFlowRepair`):** `tests/geometry3Sharp.Tests/PureQuadTests.cs` (`Similarity`).
- [code (read)] **Q6 (guard, `QuadHoleFill`, retries, `DPolyMesh`):** `tests/geometry3Sharp.Tests/QuadRemesherClosedOutputTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherClosedResultTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherOpenReasonTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherTriangulatedResultTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherCoarseInputTests.cs`, `tests/geometry3Sharp.Tests/QuadRemesherCoarseInputGuardTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherOpenCoverageTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherOpenCoverageGuardTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherRefinementCapTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadHoleFillTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadHoleFillSweepTests.cs`, `tests/geometry3Sharp.Tests/QuadRemesherRemeshRetryTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherFinerScaleTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherAdaptedEdgeTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/QuadRemesherAlignCreasesLadderTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/PolyMeshTests.cs` (`Similarity`), `tests/geometry3Sharp.Tests/DPolyMeshAvoidEdgesTests.cs`.

---

## 11. References

[inferred] Every paper listed below was read in full during the preparation of this document, with cited sections verified against the full PDF text. Why: bibliographic provenance is external to the C# source files at `e39ae43eeffc69745e4b8731f5c0de8ed5f83101` and to the GitHub issue tracker:
- [inferred] D. Bommes, H. Zimmer, L. Kobbelt, *Mixed-Integer Quadrangulation*, ACM Trans. Graph. 28(3), SIGGRAPH 2009 — §§2 (2.1), 4 (4.1–4.2), 5 (5.1–5.4), 6. Why: full PDF read and section numbers verified for Sections 8 and 9.
- [inferred] D. Bommes, M. Campen, H.-C. Ebke, P. Alliez, L. Kobbelt, *Integer-Grid Maps for Reliable Quad Meshing*, ACM Trans. Graph. 32(4), SIGGRAPH 2013 — §§2 (2.1), 3 (3.1–3.3). Why: full PDF read and section numbers verified for Section 8.
- [inferred] W. Jakob, M. Tarini, D. Panozzo, O. Sorkine-Hornung, *Instant Field-Aligned Meshes*, ACM Trans. Graph. 34(6), SIGGRAPH Asia 2015 — §§3.1–3.6. Why: full PDF read and section numbers verified for Sections 4 and 8.
- [inferred] F. Kälberer, M. Nieser, K. Polthier, *QuadCover — Surface Parameterization using Branched Coverings*, Computer Graphics Forum 26(3), Eurographics 2007 — §§2.1–2.5, 3.1, 4.1–4.4. Why: full PDF read and section numbers verified for Section 8.
- [inferred] F. Knöppel, K. Crane, U. Pinkall, P. Schröder, *Globally Optimal Direction Fields*, ACM Trans. Graph. 32(4), SIGGRAPH 2013 — §§2, 3, 4, 5, 6 (6.1, 6.1.1–6.1.3), 7. Why: full PDF read and section numbers verified for Sections 2 and 8.
- [inferred] S. Rusinkiewicz, *Estimating Curvatures and Their Derivatives on Triangle Meshes*, Proc. 3DPVT 2004 — §§3.1–3.4. Why: full PDF read and section numbers verified for Sections 2 and 8.

[inferred] **Omission note.** The full text of Huang, Zhou, Nießner, Shewchuk, and Guibas (2018), *QuadriFlow: A Scalable and Robust Method for Quadrangulation*, could not be retrieved in full during this session (only the abstract/project page was reachable), so it is intentionally omitted from the paper references above. All descriptions of `QuadFlowRepair` come directly from reading `mesh_ops/QuadFlowRepair.cs`, `solvers/MinCostFlow.cs`, and `solvers/GroupSatSolver.cs` at `e39ae43eeffc69745e4b8731f5c0de8ed5f83101`, and the Thingi10K black-box tool numbers come from [`#2535` comment 7621888850](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7621888850). Why: records session retrieval limits rather than a repository code fact or issue measurement.
