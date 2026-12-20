# Grade-Limited Geodesics on Terrain Meshes (Design Study, #2971)

> **Status:** Study, **docs only** (no library code in `math/` or `mesh_ops/`).
> **Issue:** #2971 (`pkg:geodesics`, feature request — not a defect).
> **Prerequisite (#2970):** `MeshGeodesicPath` triangulation reuse is proposed in PR #3107 (**still open / unmerged**; measured up to 2,037× faster on short repeat queries on real Thingi10K meshes; 23 ms for 31 queries on the 720k-triangle Hambach mesh).

---

## 1. Problem Statement & Measured Baseline

Haul roads and crawler routes on open-pit terrain obey a **hard gradient contract** (`TerrainPlanner.MaxGradeDeg`: `6°` for crawlers / `1:18`, `10°` for haul-road tests, `16°` for conveyors; measured over a `6 m` arc-length baseline with `0.75°` sampling tolerance).

From #2971 on the real Hambach `DGM1 2022` `10 m` mesh (80 random pairs; grid A* at `8 m` cells solved 13 of 80 pairs):

| Method | Satisfies grade limit | Length vs A* | Notes |
|---|---:|---:|---|
| Grid A* (`TerrainPlanner`, `8 m` cells) | `13 / 13` (3.0–10.6°) | `1.00×` (0–0.5% longer than own surface length) | Current production baseline |
| Unconstrained `MeshGeodesicPath` (FlipOut) | **`0 / 13`** (8–54°) | `0.77–0.84×` (16–23% shorter, illegal) | Valid lower bound only |
| Greedy grade-aware geodesic shortening | `4 / 13` | `0.974×` (2.6% median saving) | Required 10–120 geodesic calls per route (addressed by #2970 / PR #3107) |

**Key structural property:** Unlike a Riemannian metric cost, a **hard grade bound** `|dz/ds| <= tan(alpha_max)` is **non-convex and directional** relative to gravity `+Z`. On slopes steeper than `alpha_max`, legal paths cannot go straight uphill/downhill; they must **traverse diagonally at `±alpha` and switchback** along contour-hugging zigzags.

---

## 2. Options Evaluated (Paper First)

### Option (a): Anisotropic Fast Marching / Ordered Upwind Method (OUM)
- **Papers:**
  - R. Kimmel, J. A. Sethian, *Computing geodesic paths on manifolds*, Proc. Nat. Acad. Sci. 95(15), 8431–8435, 1998.
  - J. A. Sethian, A. Vladimirsky, *Ordered upwind methods for static Hamilton–Jacobi equations: theory and algorithms*, SIAM J. Numer. Anal. 41(1), 325–363, 2003.
- **How it maps to #2971:** Replace the isotropic unit speed `F = 1` with a direction-dependent speed `F(x, d)` that equals `1` when `|d · ẑ| <= sin(alpha_max)` and drops to `0` (or large penalty) outside the allowed grade cone.
- **Strengths:** Works directly on unstructured triangle meshes (including steep pit faces where a 2D height grid cannot represent overhangs); produces a single-source distance field.
- **Weaknesses / risks:**
  1. **Anisotropy ratio is infinite** for a *hard* grade cutoff (`F = 0` outside the cone). OUM's stencil width scales linearly with the anisotropy ratio `Upsilon = F_max / F_min`, so a hard cutoff either degenerates into a soft penalty (which can still violate the grade limit on narrow steep bands) or blows up the upwind neighborhood.
  2. **Switchback resolution:** Sharp hairpin turns of minimum radius (`>= 50 m` for bucket-wheel crawlers) are not naturally enforced by a point-wise Hamilton–Jacobi viscosity solution.
  3. **Determinism & `2^k` invariance:** Requires careful tie-breaking and floating-point handling (see `docs/design/GEODESICS.md`); not yet prototyped in this repo.

### Option (b): Grade-Constrained Visibility / Continuous-Cone Graph (or Multi-State A*)
- **Basis:** Mitchell, Mount & Papadimitriou (1987) window-propagation concept combined with a **slope-cone reachability filter** (classic road/mine-haul switchback graph).
- **How it maps to #2971:**
  - Edges `(u, v)` in a mesh/heightfield visibility graph or 3D multi-heading lattice `(x, y, heading)` are admitted only when `|z(v) - z(u)| / dist_xy(u, v) <= tan(alpha_max)`.
  - Adding a heading state (Hybrid A* / Dubins switchbacks) simultaneously enforces both **hard grade limits** and **minimum turning radius** (`>= 50 m`).
- **Strengths:** Guarantees feasibility strictly by construction (0% illegal edges); handles switchbacks cleanly; reuses exact `MeshGeodesicPath` (`#3107`) on flat/legal sub-segments for smoothing.
- **Weaknesses / risks:** Dense visibility graphs grow as `O(n²)` on large DEMs (`720k` triangles), so they require spatial pruning, hierarchical corridors, or limiting the graph to the region between source and goal.

### Option (c): Keep Grid A* + Cached `MeshGeodesicPath` Lower Bound (Current Baseline)
- **What we have today:** `TerrainPlanner` (`8 m` grid A*) handles the `6°`/`10°` hard limit and creates switchbacks, losing only `0–0.5%` to grid discretization relative to its own polyline length. Cached `MeshGeodesicPath` (`#3107`) computes the unconstrained geodesic lower bound in `0–7 ms` for `20–200 m` routes and `115–118 ms` for `2000 m` routes on the 720k-triangle Hambach mesh.
- **Strengths:** Zero new library complexity; already deterministic and tested on real Hambach DGM1; paired with `CorridorAlignment` (this PR) it also delivers graded vertical profiles and cut/fill daylight templates.
- **Weaknesses:** Only operates on the height grid (cannot route across multi-valued overhangs inside `ExactDigWorld` 3D cuts), and solves only `13/80` random pairs because random pit endpoints often sit inside steep local craters without legal ramp exits.

---

## 3. Recommendation & Go / No-Go Criteria

1. **Stay on Option (c) for the demo now** (backed by PR #3107 triangulation reuse and `CorridorAlignment` for final horizontal/vertical grading and cross-section earthwork).
2. **Next experiment (separate future library PR, only if triggered by real multi-valued overhangs or switchback failures):** prototype **Option (b)** as a **local corridor-scoped grade-constrained graph** around an initial A* / coarse DEM path (and compare against a soft-penalized OUM only on synthetic analytic ramps where the exact switchback optimal length is known).
3. **Pre-registered go/no-go criteria for any future #2971 code PR:**
   - **Real route set:** replace the 80 random pairs with actual excavator-to-excavator / ramp-to-bench origin-destination pairs from the mine coordinator.
   - **Pass bar:** `100%` of returned paths satisfy `MaxGradeDeg <= limit + GradeToleranceDeg` (checked independently on the mesh surface), beat grid A* by **>= 3% median length** (or solve >= 20% more real pit pairs), and complete in **<= 1 s** on the 720k-triangle Hambach mesh.
   - **Invariance:** bit-exact on `2^k` `Similarity.All()` scales, deterministic across runs.
   - **API / licensing:** opt-in class only (zero change to upstream `1.0.324` signatures), implemented from papers only (no GPL/AGPL code).

## 4. Sketch of Potential Future API (Not Implemented)

```csharp
// Future opt-in library API sketch (requires separate design sign-off before any mesh_ops/ code):
public sealed class GradeConstrainedPathOptions {
    public double MaxGradeDeg { get; set; } = 6.0;
    public double MinTurnRadiusM { get; set; } = 0.0; // optional Dubins/Hybrid-A* smoothing
    public int MaxExpandedNodes { get; set; } = 250_000;
}
```

## 5. Open Weak Points

- The #2971 baseline rests on 13 solved routes out of 80 **random** pairs on Hambach DGM1, not actual operational haul routes.
- Whether `8 m` grid A* misses legal routes solely due to discretization (vs truly unreachable cliffed craters) has not been measured yet.
- Full texts of Sethian & Vladimirsky (2003) and Kimmel & Sethian (1998) should be verified before writing any OUM implementation code.
