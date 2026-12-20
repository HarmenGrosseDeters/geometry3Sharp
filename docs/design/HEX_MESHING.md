# Hexahedral Meshing — Stage 0 Design & Verdict (`#3092`)

Status: **Stage 0 complete — verdict: PARKED / NO-GO for Stage 1 library promotion now.**
Pre-registration issue: [#3092](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3092).
Spike project: [benchmarks/HexMeshSpike](../../benchmarks/HexMeshSpike/README.md).
Zero library files were modified.

## 1. Decisions & Pre-Registration

- **Route chosen:** **Option B (adaptive strongly-balanced, paired octree-dual all-hex)** after Livesu, Pitzalis, and
  Cherchi (*ACM TOG* 41(2), 2021). Option A (polycube; `tue-alga/DualCube`, MIT license verified) is deferred.
  Frame-field all-hex (AlgoHex / CubeCover) is a **No-Go** due to robustness and licensing.
- **v1 input contract:** clean, closed, orientable, self-intersection-free `DMesh3` only
  (`MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true) == ""`). Dirty inputs are refused cleanly with
  `NotCleanInput`; repair or wrapping stays a separate caller choice.
- **Stage 0 scope:** standalone spike in `benchmarks/HexMeshSpike/` only, with locked Go/Kill thresholds written in
  `#3092` before any real-data run. No thresholds were adjusted after seeing results.
- **Licensing:** no GPL, LGPL, AGPL, or MPL code was read or ported. MIT-licensed routines from `mlivesu/cinolib`
  (commit `b042a267eb4d9da309e836cdad9c969cd674734d`) are logged in
  [docs/sources/meshing-and-repair.md](../sources/meshing-and-repair.md) with headers preserved.
- **Open consumer gap:** no active feature in `geometry3Sharp` requires all-hex meshes yet (the FEM part-check project
  would be the first consumer).

## 2. Spike Architecture

1. **Exact `2^k` working frame (`OctreeDualMesher.cs`):** divides input coordinates by an exact power of two via
   `Math.ScaleB`, shifts by an exact integer floor, and restores coordinates via `Math.ScaleB` at exit.
2. **Strongly-balanced paired octree:** refines to `BaseDepth = 3` inside the domain and `SurfaceDepth = 5` near the
   surface (retrying up to `MaxOctreeDepth = 7` on topology or manifold failure), enforcing 2:1 vertex/edge/face
   balancing and sibling pairing.
3. **Exact-integer transition engine (`TransitionSchemesData.cs`, `TransitionSchemes.cs`):** scales all 13 MIT
   `cinolib` transition schemes (8 core + 5 `_WB`) by `20` into exact integers in `[0, 20]^3`, removing floating-point
   `1e-6` coordinate matching. Marks only paired `2x2`-to-`4x4` face centers (`oddCount == 2` in units of
   `coarseSize`, excluding the outer domain boundary).
4. **Dualization & exact inside selection:** dualizes interior primal vertices (`with_clipped_cells = false`) verifying
   8 incident polys and 6 valence-4 edges, selects inside hexes via `DMeshAABBTree3.WindingNumber(centroid) > 0.5`
   (`ExactWindingCache`), and repairs edge/vertex pinches before compaction.
5. **Conditional inward pillowing & 3D Garanzha fitter (`GaranzhaUntangler3D.cs`):** skips pillowing iff
   `maxBoundaryDist <= 1e-12 * diag` and raw `MSJ >= 0.999`; otherwise inserts one inward layer (MIT
   `cinolib/padding.cpp`) and runs a 3D Garanzha et al. (2021) regularized barrier untangler with crease snapping and
   exact `ExactPredicates.Orient3d(pd, pa, pb, pc) > 0` guards on all 8 corner tets per hex.
6. **Independent exact oracle (`HexMeshOracle`):** checks finite vertices, unique valid indices, all 8 corner tets
   `Orient3d > 0`, paired internal quads with opposite orientation, closed edge- and vertex-manifold quad skin,
   positive hex volumes, and exact `components / shells / chi` match against the input surface.

## 3. Measured Stage 0 Results

### 3.1 Self-Tests & Procedural Canaries

Reproduced by:

```bash
dotnet build benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --canaries
```

- **Oracle self-test:** `PASS` (all 7 valid/mutant checks).
- **Transition unit tests:** `PASS` — `paired-single` (`48` schemes, `489` dual hexes, `0` non-hex),
  `paired-concave-edge` (`94` schemes, `709` dual hexes, `0` non-hex), `paired-concave-corner` (`142` schemes,
  `1059` dual hexes, `0` non-hex).
- **Clean-input refusals:** open box -> `NotCleanInput` (`not closed`); overlapping boxes -> `NotCleanInput`
  (`self-intersections`).
- **Bit-identity:** `11/11` canaries are bit-identical under `2^-10`, `2^10`, and repeat runs.

| Canary | Status | Hexes | D | Sch | NH | Pil | MSJ | ASJ | P01 | HD % | VolE % | Time (s) | Gate |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|
| `cube-n4` | Success | 64 | 4 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.30 | PASS |
| `cube-n8` | Success | 512 | 4 | 30 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.45 | PASS |
| `L-block-k2` | Success | 24 | 4 | 12 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.05 | PASS |
| `stepped-boss` | Success | 2409 | 5 | 832 | 0 | Y | 0.2091 | 0.9152 | 0.4705 | 3.079 | 2.755 | 1.99 | PASS |
| `hollow-cube` | Success | 56 | 4 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.12 | PASS |
| `sphere` | Success | 521 | 4 | 176 | 0 | Y | 0.5304 | 0.8216 | 0.5463 | 1.706 | 1.458 | 0.48 | PASS |
| `torus` | Success | 2356 | 5 | 680 | 0 | Y | 0.3721 | 0.8258 | 0.4247 | 1.619 | 0.884 | 1.42 | PASS |
| `filleted-box` | Success | 919 | 4 | 56 | 0 | Y | 0.1314 | 0.7856 | 0.3562 | 2.411 | 0.870 | 0.51 | MISS (`MSJ<0.25`) |
| `rotated-cube-45` | Success | 175 | 4 | 178 | 0 | Y | 0.4160 | 0.6810 | 0.4274 | 6.836 | 9.345 | 0.16 | PASS |
| `flange-hole` | Success | 1044 | 5 | 608 | 0 | Y | 0.3111 | 0.8453 | 0.4226 | 2.223 | 5.319 | 0.86 | PASS |
| `thin-L-bracket` | Success | 681 | 5 | 726 | 0 | Y | 0.4013 | 0.8672 | 0.4696 | 3.140 | 13.561 | 0.86 | PASS |

### 3.2 Real-Data Corpora (HexMe & Thingi10K)

Reproduced with external cache `~/.cache/g3_hex_spike` (fetched via `benchmarks/HexMeshSpike/fetch_data.py`, no mesh
files committed; Thingi10K models 1–79 ran in one pass and 80–100 via `--skip 79` after the 600 s runner cap):

```bash
python3 benchmarks/HexMeshSpike/fetch_data.py --cache-dir ~/.cache/g3_hex_spike
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --hexme ~/.cache/g3_hex_spike --out hexme.csv
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --thingi ~/.cache/g3_hex_spike --out thingi.csv
```

- **HexMe (63 CAD models):** `1` `NotCleanInput` (`i16_s9`, degenerate triangles), `0` `HexBudgetExceeded`, `62`
  resolvable, **`59/62` (`95.2%`) `Success`**, `3` `TopologyMismatch` (`i28_gc_tire_1218`, `i29_bracket`,
  `i31_dlr_f6`, all at `MaxOctreeDepth = 7`). Zero `nonHex` dual cells, zero `DualizationFailed`, zero
  `ManifoldRepairFailed`, zero `UntangleFailed`, zero `Timeout`, zero `OracleFailed`. Max `36,811` hexes (median
  `2,568`). Three runs exceeded `20 s` (`i05_m5`, `i08_m8`, `i13_s6`; max `27.19 s`).
- **Thingi10K (100 clean models, seed `42`):** `0` `NotCleanInput`, `0` `HexBudgetExceeded`, `100` resolvable,
  **`80/100` (`80.0%`) `Success`**, `19` `TopologyMismatch` (all at `MaxOctreeDepth = 7`), `1` `Timeout` (`636818`,
  `67,849` hexes, `60.88 s`). Zero `DualizationFailed`, zero `ManifoldRepairFailed`, zero `UntangleFailed`, zero
  `OracleFailed`. By triangle stratum: `<=5k` `35/40` (`87.5%`), `5k–25k` `33/40` (`82.5%`), `25k–100k` `12/20`
  (`60.0%`). Eight `Success` runs exceeded `20 s`; `101864` (`67,803` hexes) hit `60.01 s` during Hausdorff check
  (`hd = 0.00%` placeholder).
- **Exact precision check on the 6 Thingi10K models that printed `msj = 0.000` or `-0.022`:**
  - `129936`: `MSJ = 7.2164497e-16` (`p01 = 0.2601`, `nonHex = 0`)
  - `509319`: `MSJ = 1.1469992e-14` (`p01 = 0.1736`, `nonHex = 0`)
  - `509320`: `MSJ = 2.0237658e-05` (`p01 = 0.1966`, `nonHex = 0`)
  - `102294`: `MSJ = 1.0756438e-14` (`p01 = 0.2422`, `nonHex = 0`)
  - `37289`: `MSJ = 5.4651622e-16` (`p01 = 0.2858`, `nonHex = 0`)
  - `88579`: **`MSJ = -0.022210878`** (`p01 = 0.1142`, `nonHex = 0`) — all 8 exact corner-tet checks passed, while
    Verdict's 9th principal-axes subtet (`Det(X[0], X[1], X[2])`) went negative.
- **Thingi10K `p01(SJ) >= 0.25` caveat:** the first pass (models 1–79) hit the 600 s runner cap before flushing its
  CSV, so `p01` was recorded only for models 80–100 (`5/13` = `38.5%`) plus the 3 re-checked models (`1/3`). It is
  reported only for those measured subsets and not extrapolated.

## 4. Verdict Against Locked `#3092` Gates & Kill Rules

| Criterion | Locked `#3092` Gate / Kill | HexMe (`62` resolvable) | Thingi10K (`100` resolvable) | Result |
|---|---|---|---|---|
| Exact oracle pass | `100.0%` (kill if any fail) | `59/59` (`100.0%`) | `80/80` (`100.0%`)* | **PASS*** |
| Resolvable `Success` | `>= 95%` (kill `< 90%`) | `59/62` (`95.2%`) | `80/100` (`80.0%`) | HexMe PASS / **Thingi KILL** |
| `MSJ > 0` on `Success` | `100.0%` | `59/59` (`100.0%`) | `79/80` (`98.8%`) | HexMe PASS / **Thingi MISS** |
| Median `MSJ` | `>= 0.15` (kill `< 0.10`) | `0.1745` | `0.1115` | HexMe PASS / Thingi MISS |
| Median `ASJ` | `>= 0.65` (kill `< 0.55`) | `0.8473` | `0.7720` | **PASS** |
| `p01(SJ) >= 0.25` | `>= 90%` | `47/59` (`79.7%`) | `5/13` (80–100 only) | **MISS** |
| Median Hausdorff %diag | `<= 0.5%` | `2.302%` | `2.510%` | **MISS** |
| p95 Hausdorff %diag | `<= 2.0%` | `4.322%` | `7.098%` | **MISS** |
| Median RelVolErr | `<= 1.0%` | `1.336%` | `1.535%` | **MISS** |
| Median wall time | `<= 10 s` (kill `> 20 s` `<=50k`) | `2.16 s` (`3 > 20 s`) | `2.05 s` (`<=50k`: `2.00 s`) | **PASS** |
| `2^k` & repeat identity | `100%` on canaries | `11/11` bit-identical | — | **PASS** |

\*Thingi10K `88579` passed all 8 exact `Orient3d > 0` corner-tet checks yet had Verdict `MSJ = -0.022210878` on the 9th
principal-axes subtet. This exposes a genuine gap in the 8-corner validity oracle.

### Final Verdict

**PARKED / NO-GO at Stage 0.** The exact-integer Option B transition engine itself is strongly validated (`0` non-hex
dual cells across all 11 canaries, all 3 unit tests, and all 63 HexMe models; `0` dualization or untangling failures
across all 163 real models; `95.2%` on HexMe at `2.16 s` median). However, **two locked `#3092` kill/miss conditions
triggered** on Thingi10K (`80.0% < 90%` due to depth-7 `TopologyMismatch`, plus `88579`'s 9th-subtet `MSJ < 0`), and
both corpora missed the geometric accuracy gates (`Hausdorff` `2.3–2.5%` vs `<= 0.5%`, `RelVolErr` `1.3–1.5%` vs
`<= 1.0%`, `p01(SJ)` `79.7%` vs `>= 90%`). With no active FEM consumer yet, do not open a Stage 1 library PR.

## 5. Concrete Path If Reopened

If a concrete FEM consumer later justifies reopening hex meshing, four targeted upgrades close every measured gap:

1. **Local thin-feature & multi-component refinement (depth `8–9`):** drive octree splitting by local feature size,
   multi-sheet proximity, and disconnected-component boxes instead of uniform `SurfaceDepth = 5`. This targets all `22`
   `TopologyMismatch` failures (`3` HexMe, `19` Thingi10K).
2. **Stronger validity oracle & barrier:** add Verdict's 9th principal-axes subtet (and full trilinear injectivity
   check) to `HexMeshOracle` and the barrier energy, closing the `88579` gap and lifting the five `1e-16..2e-5`
   near-degenerate corners.
3. **Accuracy & quality fitting:** add curvature/crease-adaptive surface refinement, topological crease edge-chain
   snapping, and a coupled full `3x3` Newton / `SparseCholesky` 3D Garanzha solver (replacing per-vertex diagonal
   sweeps) to bring Hausdorff below `0.5%`, volume error below `1.0%`, and `p01(SJ) >= 0.25` above `90%`.
4. **Standalone Stage 2 opportunity:** **3D Garanzha et al. (2021) barrier untangling** is valuable independently of
   all-hex meshing (for `MeshTetrahedralization` quality and volumetric deformation) and can be built as its own small
   package before revisiting hex meshing.
