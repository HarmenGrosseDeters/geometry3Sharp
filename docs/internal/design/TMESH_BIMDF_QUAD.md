# Clean-Room T-Mesh / Bi-MDF Quad Remeshing Design (`#2535`)

Status: Stage 0 design specification (2026-12-20, no library code yet). Pre-registration on [`#2535`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2535#issuecomment-7885710801), anchored on `origin/master` commit `e6dd5c11d3aa08fcdece0c486ae24c0fcf4ef797`. Implements [QUAD_REMESHER_REFLECTION.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/5236e5c4bcfe501f87bfd9454726c41b0561fa7f/docs/internal/research/QUAD_REMESHER_REFLECTION.md) section 5 Rank 1.

Licence rule: papers only. Zero GPL source code (`quadwild`, `quadwild-bimdf`, `libQEx`, `libSatsuma`, `CoMISo`, `CGAL`, `Triangle`) may be read, opened, or ported. Sources are recorded in [sources/meshing-and-repair.md](../../sources/meshing-and-repair.md).

## 1. Motivation & Baseline

Our local pipeline (`CrossField`, `PositionField`, chord-graph extraction, fine-edge `QuadFlowRepair`) hits a structural ceiling on thin walls and high-genus models. On `benchmarks/MeshRepairBenchmark/cases/quad_thingi_list850.txt` (850 closed clean Thingi10K models, `TargetEdgeLength = 0.04 * diag`, strict closed + manifold + input Euler judge):

| Configuration | Closed / 850 | Rate | Notes |
|---|---:|---:|---|
| Default, no `RemeshRetry` | 119 | 14.0 % | Historical raw baseline |
| Default (`RemeshRetry = true`) | 453 | 53.3 % | `origin/master` (`452` if PR #3078 merges) |
| + `RetryFinerScales` | 567 | 66.7 % | Opt-in (#2619) |
| + `RetryAdaptedEdge` | 687 | 80.8 % | Opt-in (#2652) |
| + `RetryAlignCreases` `{60, 45}` | 736 | 86.6 % | Opt-in (#2792; 114 remain unclosed) |
| `PureQuads` (`QuadFlowRepair`) | 32 / 60 | 3.8 / 7.1 % | Pre- / post-remesh (#2711) |
| `QuadriFlow` (MIT, black box) | 597 | 70.2 % | Single-shot, 1.2 s median, pure quads |
| `Instant Meshes` (BSD-3, black box) | 188 | 22.1 % | Single-shot, 0.23 s median, pure quads |
| `QuadWild-BiMDF` (GPL, black box) | n/a | 47 / 62.5 % | 64-model subset (15/32 targets, 20/32 controls, 7/64 timeouts) |

Realistic ceiling: black-box `QuadWild-BiMDF` closes only 62.5 % of our controls and 47 % of our `genus < 4` failures. Every census therefore reports both standalone T-mesh/Bi-MDF closure and the combined union rate with the existing pipeline toward 99 % (`842 / 850`).

Note against [week-2026-12-21.md](../plans/week-2026-12-21.md) section 12: Rank 1 is intentionally scheduled ahead of the Rank 2 one-day diagnostic bundle per owner request; Censuses 1 to 3 log `IndexSum == chi` per model as a zero-cost side column.

## 2. Clean-Room Paper Sources

1. **QuadWild:** Pietroni, Nuvoli, Alderighi, Cignoni, Tarini, *Reliable Feature-Line Driven Quad-Remeshing*, ACM TOG 40(4), SIGGRAPH 2021 (`doi:10.1145/3450626.3459941`), sections 4 to 6.
2. **Bi-MDF:** Heistermann, Warnett, Bommes, *Min-Deviation-Flow in Bi-directed Graphs for T-Mesh Quantization*, ACM TOG 42(4), SIGGRAPH 2023 (`doi:10.1145/3592437`), sections 3 to 4 and Appendices A to C.
3. **IGM:** Bommes, Campen, Ebke, Alliez, Kobbelt, *Integer-Grid Maps for Reliable Quad Meshing*, ACM TOG 32(4) 98, SIGGRAPH 2013 (`doi:10.1145/2461912.2462014`), sections 3 to 4.
4. **QEx:** Ebke, Bommes, Campen, Kobbelt, *QEx: Robust Quad Mesh Extraction*, ACM TOG 32(6), SIGGRAPH Asia 2013 (`doi:10.1145/2508363.2508372`), sections 3 to 5.
5. **QGP:** Campen, Bommes, Kobbelt, *Quantized Global Parametrization*, ACM TOG 34(6), SIGGRAPH Asia 2015 (`doi:10.1145/2816795.2818140`), sections 6 to 9.

## 3. Existing Building Blocks Reused

- `solvers/MinCostFlow.cs`: deterministic integer min-cost flow (successive shortest paths with node potentials).
- `mesh_ops/QuadFlowRepair.cs`: doubled-network bi-directed relaxation pattern (`FreeFixedVariables`) and `RoundHalfStep`.
- `mesh_ops/CrossField.cs`: 4-RoSy field with `AlignCreases`, `CreaseAngleDegrees`, `SingularFaces`, `FaceIndex`, `WrapOdd`, `HalfTurnTies`.
- `mesh_ops/MeshTopology.cs`: crease detection, junction vertices, loops, and spans.
- `mesh/Remesher.cs` and `mesh/MeshConstraintUtil.cs`: feature-preserving isotropic pre-remeshing.
- `solvers/SparseCholesky.cs`: harmonic/Tutte patch-interior vertex solves.
- `math/ExactPredicates.cs`: `Orient2d` for patch-plane and anti-flip orientation checks.
- `mesh/SimpleQuadMesh.cs` (`DPolyMesh`) and `mesh_ops/PolyMeshMetrics.cs`: output representation and metrics.
- `mesh_ops/QuadRemesher.cs`: `ExactPoint3.ScaleB` `2^-k` work frame and `ClosedOutputGuard`.

Open PR coordination: `#3078` (topology guard) and `#2961` (work cap and copy reuse) both touch `mesh_ops/QuadRemesher.cs`. All new T-mesh / Bi-MDF types live in standalone files (`TMeshLayout.cs`, `BiMdfQuantizer.cs`, `TMeshTracer.cs`, `TMeshQuadrangulator.cs`) until Stage 3 wires the opt-in property.

## 4. Pipeline Architecture

```
DMesh3 + TargetEdgeLength s (inside 2^-k ExactPoint3.ScaleB frame)
  |
  1. Feature & isotropic pre-remesh   (TMeshTracer, QuadWild §4)
     Crease/corner classification -> bounded feature-preserving Remesher
  |
  2. Crease-aligned cross field       (existing CrossField, AlignCreases = true)
  |
  3. Coarse polygonal T-mesh tracing  (TMeshTracer, QuadWild §5)
     4-sheeted stratified graph G + signed two-step virtual edges
     Deterministic Dijkstra traces from singularities/corners/junctions
     Recursive convexity / loop / border splits -> disk patches
  |
  4. Bi-MDF arc quantization          (TMeshLayout + BiMdfQuantizer, Bi-MDF §3.6)
     x_e >= 1, even perimeter sum per patch, target l_e / s
     Asymmetric double-cover on MinCostFlow + MST T-join parity fix
     (Stage 4 option: half-arc separation paths §4.3/App. A, exact M=2 matching)
  |
  5. Patch quadrangulation & stitch   (TMeshQuadrangulator, QuadWild §6)
     Closed-form 2..6-sided patterns + guaranteed even k-gon fallback
     Harmonic/Tutte interior map (SparseCholesky) + surface projection
     Exact Orient2d / normal anti-flip verification
  |
  6. Strict output guard              (QuadRemesher.ClosedOutputGuard)
     Closed polygons, closed ToDMesh3 (0 skipped faces), manifold, finite,
     out_euler == in_euler, out_components == in_components,
     per-component Euler multiset match, QuadFraction == 1.0
```

## 5. Data Structures, Invariants & Determinism

### 5.1 `TMeshLayout` (Stage 1)
- **Vertices:** indexed `0..V-1` with surface position (optional for pure graph tests), vertex kind (`Interior`, `Crease`, `Corner`, `Singularity`, `TJunction`), and deterministic creation order.
- **Arcs:** indexed `0..E-1` connecting two endpoints `(u, v)` with continuous length `l_e > 0`, lower bound `minCount >= 1`, optional upper bound, weight `w_e > 0`, and quantized integer count `x_e`.
- **Half-arcs & patches:** each arc has two oriented half-arcs `2e` and `2e+1`. Each patch `p` holds a cyclic list of oriented half-arcs grouped into logical sides (separating corners / non-T-junction transitions from straight T-junction continuations).
- **Validity invariants (`Validate()`):** every half-arc belongs to one patch (closed mesh) or at most one (open mesh); twin pairing is an involution; every patch cycle is closed with positive length; `sum_{a in p} x_{arc(a)} ≡ 0 (mod 2)` holds after quantization.

### 5.2 `BiMdfQuantizer` (Stage 1)
- **Formulation (Bi-MDF §3.6):** given continuous targets `t_e = max(minCount, l_e / s)` and piecewise-linear convex deviation costs around `t_e`, assign integers `x_e >= minCount` satisfying patch parity `sum x_e ≡ 0 (mod 2)` and (for quad/4-sided side-balance constraints when flagged) opposite-side equality `sum_L x_e == sum_R x_e`.
- **Initial solve:** skew-symmetric doubled network on `solvers/MinCostFlow.cs` (reusing the `QuadFlowRepair.FreeFixedVariables` construction). Half-integral values are rounded deterministically toward `t_e`.
- **Parity repair:** build the constraint-violation graph over odd-perimeter patches; compute a minimum-cost spanning forest (deterministic Kruskal by `(weight, u, v)`) and toggle odd-parity paths (`T-join`) by `±1` while maintaining `x_e >= minCount`.
- **Exactness staging:** Stage 1 ships §3.6 approximation + MST T-join parity (reported ~24 % energy above exact in Bi-MDF §5.4.1, fast). Exact `M = 2` weighted perfect matching refinement (Bi-MDF §§3.7–3.9) is deferred to Stage 4/1b unless Census 1/3 shows a density or quality blocker.

### 5.3 Determinism, Scale Invariance & Budgets
- No hash-table iteration order; all queues and sorts break ties by integer ID.
- Serial execution initially (zero parallel floating-point reductions).
- Any transcendental call uses `g3.CoreMathPort`.
- All lengths and costs are normalized relative to `TargetEdgeLength` inside `ExactPoint3.ScaleB`'s `2^-k` frame so `Similarity.All()` `2^k` scales yield bit-identical topology and quantization.
- Hard deterministic work budgets prevent hangs (targeting `<= 20 s` median, never `600 s`).

## 6. Public API (Stage 3, Opt-In & Default Off)

```csharp
/// <summary>Opt-in coarse T-mesh / Bi-MDF pure-quad path (#2535).</summary>
public enum TMeshBiMdfMode
{
    /// <summary>Disabled (default). Existing QuadRemesher output is bit-identical.</summary>
    Off = 0,
    /// <summary>Runs only when the existing pipeline fails to produce a valid closed result.</summary>
    FallbackOnFailure = 1,
    /// <summary>Runs only the T-mesh / Bi-MDF pipeline (used for standalone corpus census).</summary>
    Only = 2
}
```

Added on `QuadRemesher` in Stage 3:
- `public TMeshBiMdfMode TMeshBiMdf = TMeshBiMdfMode.Off;`
- Diagnostic fields (populated when `TMeshBiMdf != Off`, default zero/`NotComputed` otherwise): patch count, arc count, quantization status/time, trace time, quadrangulation time, and failure reason string.
- When `TMeshBiMdf == Off`, zero new code executes and existing outputs stay bit-identical.
- Compatibility: purely additive; validated by `dotnet pack` against upstream `1.0.324`.

## 7. Staged PR Plan & Kill Rules

One unstacked PR per stage (`master` merged between stages), followed by an 850-model Thingi10K census via `.github/workflows/quad-reference.yml` (`BENCH_QUAD_*` in `cases/quad_ours_env.txt`, no workflow edits):

| Stage | Deliverable | Census (850 models) | Kill / Go Rule |
|---|---|---|---|
| **0** | This design doc + sources PR + `#2535` pre-reg | none | `check_docs.py` green, owner sign-off |
| **1** | `TMeshLayout.cs`, `BiMdfQuantizer.cs`, unit tests | Census 1: quantizer feasibility | Stop if `< 7/10` failures or `< 90 %` valid layouts quantize in `< 0.5 s` median |
| **2** | `TMeshTracer.cs` (remesh, field, 4-sheeted graph, split) | Census 2: Trace + Quantize | Stop/escalate if `> 40 %` fail or median `> 20 s` |
| **3** | `TMeshQuadrangulator.cs`, opt-in API, full tests | Census 3: End-to-end vs baseline | `0` regressions in fallback; beat QuadWild `20/32` controls (no `600 s` timeouts) and `>= 12/32` targets; beat `736/850` in union |
| **4** | Failure-driven PRs (Bi-MDF half-arc sep. paths §4.3/App. A, IGM/QGP anti-flip, adaptive crease angle) | Census 4: Final vs `842/850` (99 %) | Driven strictly by Census 3 failure taxonomy |

Procedural canaries (unit tests `<= 5 s` each): thin-walled genus-9 perforated box and thin flanged bracket (where `0.04 * diag` exceeds flange thickness), unit sphere, torus, capped cylinder, L-bracket, and noisy-normal curved-rim plate. Every stage includes `Similarity.All()` `2^k` bit-identity, reuse, determinism, and mutation checks.

## 8. Weakest Points Named in Advance

1. Black-box `QuadWild-BiMDF` hits `62.5 %` on controls and `47 %` on failures; noisy STL rims may fragment patches before quantization runs.
2. Deferring exact `M = 2` weighted perfect matching leaves Stage 1 quantization energy ~24 % above exact (Bi-MDF §5.4.1).
3. Stage 4 half-arc separation paths and IGM/QGP-style patch refinement may be required to preserve thin walls and prevent interior folds.
4. `TMeshTracer` relies on `CrossField` and `Remesher`; if `IndexSum != chi` dominates on noisy Thingi10K rims (Rank 2), Census 2 will surface that directly via the `IndexSum == chi` side column.
