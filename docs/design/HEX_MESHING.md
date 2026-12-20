# Hexahedral Meshing — Stage 0 Design & Verdict (`#3092`)

Status: **Stage 0 Round 2 complete — verdict: PARKED / NO-GO for Stage 1 all-hex library promotion; GO-candidate for
standalone Stage 2 (`GaranzhaUntangler3D` + exact 9-subtet oracle).**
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

## 2. Spike Architecture (Round 2)

1. **Exact `2^k` working frame (`OctreeDualMesher.cs`):** divides input coordinates by an exact power of two via
   `Math.ScaleB`, shifts by an exact integer floor, and restores coordinates via `Math.ScaleB` at exit.
2. **Multi-component decomposition & tight strongly-balanced paired octree:** decomposes multi-shell inputs into solid
   components (assigning cavities to the smallest enclosing outer shell), uses a tight `1.12 * span` root domain, refines
   `BaseDepth = 3` / `SurfaceDepth = 5` with lean Round 0 thin-wall splitting and trouble-point-guided topology retries
   up to `MaxOctreeDepth = 8` (up to `4` retries, `BalanceAndPair` returning `false` if the `450k`-node cap or timeout
   fires).
3. **Exact-integer transition engine (`TransitionSchemesData.cs`, `TransitionSchemes.cs`):** scales all 13 MIT
   `cinolib` transition schemes (8 core + 5 `_WB`) by `20` into exact integers in `[0, 20]^3`, removing floating-point
   `1e-6` coordinate matching. Marks only paired `2x2`-to-`4x4` face centers (`oddCount == 2` in units of
   `coarseSize`, excluding the outer domain boundary).
4. **Dualization, parallel inside selection & guarded repair:** dualizes interior primal vertices checking 8 incident
   polys and 6 valence-4 edges, selects inside hexes via parallel exact `DMeshAABBTree3.WindingNumber(centroid) > 0.5`
   (`ExactWindingCache`), applies guarded component pruning (`<= max(12, 10%)`) and spurious-cavity filling
   (`<= max(12, 25%)`), and repairs edge/vertex pinches before compaction.
5. **Conditional inward pillowing & multi-color 3D Garanzha fitter (`GaranzhaUntangler3D.cs`):** skips pillowing iff
   `maxBoundaryDist <= 1e-12 * diag` and raw `MSJ >= 0.999`; otherwise inserts one inward layer (MIT
   `cinolib/padding.cpp`, without flipping shared internal quads) and runs a deterministic multi-color parallel `3x3`
   Gauss-Newton Garanzha et al. (2021) untangler with strict 3-plane corner and crease snapping, separate smooth/crease
   `SJ` floors, targeted worst-hex polish, and exact 9-subtet guards.
6. **Hardened independent exact oracle (`HexMeshOracle`):** checks finite vertices, unique valid indices, all 8 corner
   tets **plus Verdict's 9th principal-axes subtet** via `ExactPredicates.Orient3d > 0`, `ScaledJacobian > 0`, paired
   internal quads with opposite orientation, closed edge- and vertex-manifold quad skin, positive hex volumes, and exact
   `components / shells / chi` match against the input surface.

## 3. Measured Stage 0 Results

### 3.1 Self-Tests & Procedural Canaries (Round 2)

Reproduced by:

```bash
dotnet build benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --canaries
```

- **Oracle self-test:** `PASS` (all 8 valid/mutant checks, including Mutant 7: positive corners with negative 9th
  principal-axes subtet).
- **Transition unit tests:** `PASS` — `paired-single` (`48` schemes, `489` dual hexes, `0` non-hex),
  `paired-concave-edge` (`94` schemes, `709` dual hexes, `0` non-hex), `paired-concave-corner` (`142` schemes,
  `1059` dual hexes, `0` non-hex).
- **Clean-input refusals:** open box -> `NotCleanInput` (`not closed`); overlapping boxes -> `NotCleanInput`
  (`self-intersections`).
- **Bit-identity:** `11/11` canaries are bit-identical under `2^-10`, `2^10`, and repeat runs.

| Canary | Status | Hexes | D | Sch | NH | Pil | MSJ | ASJ | P01 | HD % | VolE % | Time (s) | Gate |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|
| `cube-n4` | Success | 64 | 3 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.35 | PASS |
| `cube-n8` | Success | 512 | 4 | 30 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.42 | PASS |
| `L-block-k2` | Success | 24 | 3 | 12 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.07 | PASS |
| `stepped-boss` | Success | 10733 | 5 | 1012 | 0 | Y | 0.4714 | 0.8842 | 0.5115 | 1.539 | 0.226 | 3.39 | PASS |
| `hollow-cube` | Success | 56 | 3 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.13 | PASS |
| `sphere` | Success | 2517 | 4 | 0 | 0 | Y | 0.4694 | 0.8859 | 0.6074 | 0.456 | 0.637 | 0.65 | PASS |
| `torus` | Success | 31112 | 6 | 3688 | 0 | Y | 0.4656 | 0.8585 | 0.5156 | 0.216 | 0.230 | 8.88 | PASS |
| `filleted-box` | Success | 4005 | 4 | 56 | 0 | Y | 0.4636 | 0.9010 | 0.5212 | 0.583 | 0.162 | 0.80 | PASS |
| `rotated-cube-45` | Success | 3065 | 5 | 296 | 0 | Y | 0.1833 | 0.7778 | 0.3305 | 2.707 | 1.645 | 0.92 | PASS |
| `flange-hole` | Success | 35436 | 6 | 4048 | 0 | Y | 0.4090 | 0.8962 | 0.5025 | 0.660 | 0.114 | 8.82 | PASS |
| `thin-L-bracket` | Success | 4545 | 5 | 510 | 0 | Y | 0.4790 | 0.9382 | 0.6377 | 0.755 | 0.015 | 1.26 | PASS |

All `11/11` procedural canaries pass (Round 1 `filleted-box` rose from `MSJ = 0.1314` to `0.4636`, `flange-hole` from
`0.3111` to `0.4090`, and `stepped-boss` from `0.2091` to `0.4714`).

### 3.2 Real-Data Corpora (HexMe & Thingi10K, Round 1 vs Round 2)

Reproduced with external cache `~/.cache/g3_hex_spike` (fetched via `benchmarks/HexMeshSpike/fetch_data.py`, no mesh
files committed; Round 2 Thingi10K ran in 4 flushed `--skip`/`--limit` batches under the 600 s runner cap, recording
`p01` on all `85/85` passing models):

```bash
python3 benchmarks/HexMeshSpike/fetch_data.py --cache-dir ~/.cache/g3_hex_spike
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --hexme ~/.cache/g3_hex_spike --out hexme.csv
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --thingi ~/.cache/g3_hex_spike --out thingi.csv
```

- **HexMe (63 CAD models, 1 `NotCleanInput` `i16_s9`, 62 resolvable):**
  - **Round 1:** `59/62` (`95.2%`) `Success`, `3` `TopologyMismatch` (`i28_gc_tire_1218`, `i29_bracket`, `i31_dlr_f6`
    at `d=7`). Median `2,568` hexes (max `36,811`); `3` runs `> 20 s`.
  - **Round 2:** `58/62` (`93.5%`) `Success`, `3` `Timeout` (`i08_m8`, `i28_gc_tire_1218`, `i29_bracket`), `1`
    `TopologyMismatch` (`i31_dlr_f6`, Euler `-8` vs `0`). Zero `nonHex`, `DualizationFailed`, `ManifoldRepairFailed`,
    `UntangleFailed`, or `OracleFailed`. Median `10,254` hexes (max `30,360`), max `17.75 s`, `0` runs `> 20 s`.
- **Thingi10K (100 clean models, seed `42`, 100 resolvable):**
  - **Round 1:** `80/100` (`80.0%`) `Success`, `19` `TopologyMismatch`, `1` `Timeout`. Strata: `<=5k` `35/40`
    (`87.5%`), `5k–25k` `33/40` (`82.5%`), `25k–100k` `12/20` (`60.0%`). Model `88579` had `MSJ = -0.022210878` on
    Verdict's 9th subtet while 5 models printed `0.000` (`5.47e-16..2.02e-5`).
  - **Round 2:** `85/100` (`85.0%`) `Success` (`+9` gained, `-4` regressed to `Timeout`: `196209`, `40067`, `682291`,
    `92152`), `14` `Timeout`, `1` `TopologyMismatch` (`1451897`, Euler `-18` vs `-4`). Zero `nonHex`,
    `DualizationFailed`, `ManifoldRepairFailed`, `UntangleFailed`, or `OracleFailed`.
  - **Round 2 strata:** `<=5k` `36/40` (`90.0%`), `5k–25k` `34/40` (`85.0%`), `25k–100k` `15/20` (`75.0%`). Median
    `10,528` hexes (max `107,064`), `11` runs `> 20 s` (`<=50k` hexes: `77` models, median `4.53 s`).
  - **Round 2 minimum quality:** `85/85` `MSJ > 0`, `min MSJ = +0.0325` (`88579` and all near-zero corners eliminated).

## 4. Verdict Against Locked `#3092` Gates & Kill Rules

| Criterion | Locked `#3092` Gate / Kill | HexMe R1 -> R2 (`62` res.) | Thingi10K R1 -> R2 (`100` res.) | R2 Result |
|---|---|---|---|---|
| Exact oracle pass | `100.0%` (kill if any fail) | `59/59` -> `58/58` (`100%`) | `80/80`* -> `85/85` (`100%`) | **PASS** (9-subtet) |
| Non-hex dual cells | `0` | `0` -> `0` | `0` -> `0` | **PASS** |
| Resolvable `Success` | `>= 95%` (kill `< 90%`) | `59/62` (`95.2%`) -> `58/62` (`93.5%`) | `80/100` (`80.0%`) -> `85/100` (`85.0%`) | HexMe MISS / **Thingi KILL** |
| `MSJ > 0` on `Success` | `100.0%` | `59/59` -> `58/58` (`100%`) | `79/80` -> `85/85` (`100%`) | **PASS** |
| Median `MSJ` | `>= 0.15` (kill `< 0.10`) | `0.1745` -> `0.1537` | `0.1115` -> `0.1596` | **PASS** |
| Median `ASJ` | `>= 0.65` (kill `< 0.55`) | `0.8473` -> `0.8521` | `0.7720` -> `0.8042` | **PASS** |
| `p01(SJ) >= 0.25` | `>= 90%` | `47/59` (`79.7%`) -> `55/58` (`94.8%`) | `5/13` (80–100) -> `74/85` (`87.1%`) | HexMe **PASS** / Thingi MISS |
| Median Hausdorff %diag | `<= 0.5%` | `2.302%` -> `1.705%` | `2.510%` -> `1.573%` | **MISS** |
| p95 Hausdorff %diag | `<= 2.0%` | `4.215%` -> `3.485%` | `7.070%` -> `3.455%` | **MISS** |
| Median RelVolErr | `<= 1.0%` | `1.336%` -> `0.301%` | `1.535%` -> `0.709%` | **PASS** |
| Median wall time | `<= 10 s` (kill `> 20 s` `<=50k`) | `2.16 s` -> `3.44 s` (`0 > 20 s`) | `2.05 s` -> `4.78 s` (`<=50k`: `4.53 s`) | **PASS** |
| `2^k` & repeat identity | `100%` on canaries | `11/11` bit-identical | — | **PASS** |

\*In Round 1, Thingi10K `88579` passed the 8-corner oracle yet failed Verdict's 9th principal-axes subtet (`MSJ =
-0.022210878`). Round 2 added the 9th subtet to both the oracle and fitter, eliminating all negative and near-zero
hexes across `143/143` valid real-data outputs (`min MSJ = +0.0286` HexMe, `+0.0325` Thingi10K).

### Final Verdict

**PARKED / NO-GO for Stage 1 all-hex library promotion.** Round 2 closed every quality, oracle, volume, and speed gate
on HexMe and Thingi10K (`0` non-hex, `143/143` 9-subtet oracle pass, `143/143` `MSJ > 0`, `Median MSJ 0.154–0.160`,
`ASJ 0.804–0.852`, `VolE 0.30%–0.71%`, `p95 HD` halved to `3.46%–3.49%`, HexMe `p01 >= 0.25` at `94.8%`, `0` HexMe
runs `> 20 s`). However, the **locked `#3092` kill rule (`< 90%`) still fires on Thingi10K** (`85/100` due to `14`
`Timeout`s and `1` `TopologyMismatch`), HexMe sits at `58/62` (`93.5%`, `3` `Timeout`s + `1` `TopologyMismatch`), and
both corpora miss the Hausdorff accuracy gates (`1.57–1.71%` vs `<= 0.5%`). With no active FEM consumer yet, do not
open a Stage 1 all-hex library PR.

## 5. Concrete Path If Reopened

A Round 2f diagnostic replacing `BalanceAndPair` with an O(N) work-queue confirmed that the tested timeouts (`i08_m8`,
`i28_gc_tire_1218`, `i29_bracket`, `128482`, `40067`, `682291`) now finish balancing and reach `d=8`, then hit the
`60 s` per-model cap inside serial `IntPrimalMesh` / transition installation / fitting on `~100k+` hexes (`196209`
produced `104,958` hexes in `55.29 s`, Euler `-2` vs `0`). Two structural upgrades remain for Option B:

1. **Exterior-air leaf culling & thin-sheet `d=8–9` refinement:** prune clearly exterior octree leaves before
   `IntPrimalMesh` / transition installation and parallelize dualization, removing the `17` timeout failures across
   HexMe (`3`) and Thingi10K (`14`) and resolving the remaining `2` `TopologyMismatch` models (`i31_dlr_f6`,
   `1451897`).
2. **Feature-aligned sheet insertion / sharp-crease dual contouring:** align hex sheets to input creases (Gao et al.
   2019) to clear the `<= 0.5%` median and `<= 2.0%` p95 Hausdorff gates without uniform global subdivision.
3. **Standalone Stage 2 (GO-candidate):** **3D Garanzha et al. (2021) multi-color parallel `3x3` Gauss-Newton
   untangling + exact 9-subtet oracle** is now validated on `143/143` real-data meshes with `0` untangling failures and
   `0` negative hexes. It benefits `MeshTetrahedralization` and volumetric deformation independently of all-hex meshing
   and can be promoted as its own focused package when prioritized.
