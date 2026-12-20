# Hexahedral Meshing — Stage 0 Design & Verdict (`#3092`)

Status: **Stage 0 Round 3 (final `3b`) complete — verdict: PARKED / NO-GO for Stage 1 all-hex library promotion;
standalone Stage 2 (`gs.VolumetricMeshUntangler` + `gs.HexMeshQuality`) extracted and open as PR
[#3109](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3109).**
Pre-registration issue: [#3092](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3092).
Spike project: [benchmarks/HexMeshSpike](../../benchmarks/HexMeshSpike/README.md).
Zero library files were modified on this branch.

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

## 2. Spike Architecture (Round 3b)

1. **Exact `2^k` working frame (`OctreeDualMesher.cs`):** divides input coordinates by an exact power of two via
   `Math.ScaleB`, shifts by an exact integer floor, and restores coordinates via `Math.ScaleB` at exit.
2. **Multi-component decomposition & tight strongly-balanced paired octree:** decomposes multi-shell inputs into solid
   components (assigning cavities to the smallest enclosing outer shell), uses a tight `1.12 * span` root domain, refines
   `BaseDepth = 3` / `SurfaceDepth = 5` with lean Round 0 thin-wall splitting and trouble-point-guided topology retries
   up to `MaxOctreeDepth = 9` (up to `4` retries, `bestSuccessRes` never regressing a valid `Success`, and one
   non-regressing quality refinement round with `maxLeavesToSplit = 400`, `qualMaxD <= 7`, kept only if `MinSJ >= 0.12`).
   `BalanceAndPair()` uses an O(N) deterministic FIFO work-queue with 26 face/edge/corner neighbor offsets and sibling
   pairing, returning `false` if the `450k`-node cap (`Math.Min(450_000, MaxHexes * 5)`) or timeout fires.
   `FindErrorPointsSorted` also samples boundary edge midpoints.
3. **2-ring exterior-air culling & exact-integer transition engine (`TransitionSchemesData.cs`,
   `TransitionSchemes.cs`):** prunes exterior octree leaves outside a 2-ring shell (`coreKeep -> keep1 -> keep2`) expanded
   via O(1) `MarkLeafSiblings` guarded by `bool[] parentDone`, keeping only `tVerts` whose incident polys lie inside
   `keep1` (`polyInKeep1`) without running `ComputeSurfaceVerts()` before transition installation. Scales all 13 MIT
   `cinolib` transition schemes (8 core + 5 `_WB`) by `20` into exact integers in `[0, 20]^3`, uses zero-allocation
   inline `FaceVertKey` for 3- and 4-vertex faces, and adds single-pass `IntPrimalMesh.ComputeSurfaceVerts()`. Marks
   only paired `2x2`-to-`4x4` face centers (`oddCount == 2` in units of `coarseSize`, excluding the outer domain
   boundary).
4. **Parallel deterministic dualization, inside selection & guarded repair:** computes dual vertices in parallel, runs
   single-pass `conforming.ComputeSurfaceVerts()`, dualizes interior primal vertices in parallel into per-vertex slots
   compacted in canonical `vid` order (checking 8 incident polys and 6 valence-4 edges), selects inside hexes via
   parallel exact `DMeshAABBTree3.WindingNumber(centroid) > 0.5` (`ExactWindingCache`), applies guarded component pruning
   (`<= max(12, 10%)`) and spurious-cavity filling (`<= max(12, 25%)`), and runs `RepairManifoldPinches` with
   adjacency maps filtered to selected hexes plus vertex-adjacent unselected hexes.
5. **Conditional inward pillowing & multi-color 3D Garanzha fitter (`GaranzhaUntangler3D.cs`):** skips pillowing iff
   `maxBoundaryDist <= 1e-12 * diag` and raw `MSJ >= 0.999`; otherwise inserts one inward layer (MIT
   `cinolib/padding.cpp`, without flipping shared internal quads) and runs a deterministic multi-color parallel `3x3`
   Gauss-Newton Garanzha et al. (2021) untangler using hypot-scaled cancellation-free `EvalChi(det, eps)`, strict
   3-plane corner and `isHexCreaseVtx` crease snapping (`le * 0.65`, `creaseFloor = 0.20`), `4`-pass Phase 4 worst-hex
   polish (`SJ < 0.28`, `surfWeight = 3.5`), a final guarded non-degrading zero-drift boundary projection pass
   (`floor = Math.Max(curSJ, isFeature ? 0.20 : 0.16)`), and exact 9-subtet guards.
6. **Hardened independent exact oracle (`HexMeshOracle`):** checks finite vertices, unique valid indices, all 8 corner
   tets **plus Verdict's 9th principal-axes subtet** via `ExactPredicates.Orient3d > 0`, `ScaledJacobian > 0`, paired
   internal quads with opposite orientation, closed edge- and vertex-manifold quad skin, positive hex volumes, and exact
   `components / shells / chi` match against the input surface.

## 3. Measured Stage 0 Results

### 3.1 Self-Tests & Procedural Canaries (Round 3b)

Reproduced by:

```bash
dotnet build benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --canaries
```

- **Oracle self-test:** `PASS` (all 8 valid/mutant checks, including Mutant 7: positive corners with negative 9th
  principal-axes subtet).
- **Transition unit tests:** `PASS` — `paired-single`, `paired-concave-edge`, and `paired-concave-corner` (`0`
  non-hex).
- **Clean-input refusals:** open box -> `NotCleanInput` (`not closed`); overlapping boxes -> `NotCleanInput`
  (`self-intersections`).
- **Bit-identity:** `11/11` canaries are bit-identical under `2^-10`, `2^10`, and repeat runs.

| Canary | Status | Hexes | D | Sch | NH | Pil | MSJ | ASJ | P01 | HD % | VolE % | Time (s) | Gate |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|
| `cube-n4` | Success | 64 | 3 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.35 | PASS |
| `cube-n8` | Success | 512 | 4 | 30 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.45 | PASS |
| `L-block-k2` | Success | 24 | 3 | 12 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.09 | PASS |
| `stepped-boss` | Success | 11538 | 6 | 756 | 0 | Y | 0.3862 | 0.8776 | 0.4958 | 1.074 | 0.165 | 4.93 | PASS |
| `hollow-cube` | Success | 56 | 3 | 0 | 0 | N | 1.0000 | 1.0000 | 1.0000 | 0.000 | 0.000 | 0.12 | PASS |
| `sphere` | Success | 2517 | 4 | 0 | 0 | Y | 0.5887 | 0.8860 | 0.6079 | 0.390 | 0.640 | 0.60 | PASS |
| `torus` | Success | 31112 | 6 | 1984 | 0 | Y | 0.4656 | 0.8585 | 0.5156 | 0.216 | 0.230 | 6.75 | PASS |
| `filleted-box` | Success | 4005 | 4 | 56 | 0 | Y | 0.4636 | 0.9010 | 0.5212 | 0.583 | 0.162 | 0.75 | PASS |
| `rotated-cube-45` | Success | 5867 | 5 | 1205 | 0 | Y | 0.1802 | 0.7494 | 0.3822 | 1.838 | 0.593 | 2.06 | PASS |
| `flange-hole` | Success | 35436 | 6 | 2368 | 0 | Y | 0.4090 | 0.8962 | 0.5023 | 0.660 | 0.114 | 6.93 | PASS |
| `thin-L-bracket` | Success | 4545 | 5 | 120 | 0 | Y | 0.4790 | 0.9382 | 0.6377 | 0.755 | 0.015 | 1.03 | PASS |

All `11/11` procedural canaries pass. Compared with Round 2, 2-ring exterior-air culling reduced installed transition
schemes by `46%` on `torus` (`3688 -> 1984`, `8.88 s -> 6.75 s`), `42%` on `flange-hole` (`4048 -> 2368`,
`8.82 s -> 6.93 s`), and `76%` on `thin-L-bracket` (`510 -> 120`, `1.26 s -> 1.03 s`); quality refinement improved
`sphere` (`MSJ 0.4694 -> 0.5887`, `HD 0.456% -> 0.390%`), `stepped-boss` (`HD 1.539% -> 1.074%`), and `rotated-cube-45`
(`HD 2.707% -> 1.838%`, `VolE 1.645% -> 0.593%`, `P01 0.3305 -> 0.3822`).

### 3.2 Real-Data Corpora (HexMe & Thingi10K, Round 1 -> Round 2 -> Round 3b)

Reproduced sequentially (uncontended, 4 vCPUs) with external cache `~/.cache/g3_hex_spike` (fetched via
`benchmarks/HexMeshSpike/fetch_data.py`, no mesh files committed; Thingi10K ran in flushed `--skip`/`--limit` batches
under the 600 s runner cap, zero duplicates, `N=100` unique models):

```bash
python3 benchmarks/HexMeshSpike/fetch_data.py --cache-dir ~/.cache/g3_hex_spike
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --hexme ~/.cache/g3_hex_spike --out hexme.csv
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --thingi ~/.cache/g3_hex_spike --out thingi.csv
```

- **HexMe (63 CAD models, 1 `NotCleanInput` `i16_s9`, 62 resolvable):**
  - **Round 1:** `59/62` (`95.2%`) `Success`, `3` `TopologyMismatch` (`i28_gc_tire_1218`, `i29_bracket`, `i31_dlr_f6`
    at `d=7`). Median `2,568` hexes (max `36,811`); `3` runs `> 20 s`.
  - **Round 2:** `58/62` (`93.5%`) `Success`, `3` `Timeout` (`i08_m8`, `i28_gc_tire_1218`, `i29_bracket`), `1`
    `TopologyMismatch` (`i31_dlr_f6`, Euler `-8` vs `0`). Median `10,254` hexes (max `30,360`), max `17.75 s`, `0`
    runs `> 20 s`.
  - **Round 3b:** `58/62` (`93.5%`) `Success` (`gained=[]`, `lost=[]`), `3` `Timeout` (`i08_m8` d=8 `84,563` hexes
    `63.04 s` fitting, `i28_gc_tire_1218` d=0 `68.19 s` before balance/extract, `i29_bracket` d=9 `60.04 s` primal
    assembly), `1` `TopologyMismatch` (`i31_dlr_f6` d=9 `116,952` hexes `39.66 s`, Euler `-22` vs `0`). Zero
    `nonHex`, `DualizationFailed`, `ManifoldRepairFailed`, `UntangleFailed`, or `OracleFailed`. Median `11,548` hexes
    (max `30,360`), max `14.11 s`, `0` runs `> 20 s`.
- **Thingi10K (100 clean models, seed `42`, 100 resolvable):**
  - **Round 1:** `80/100` (`80.0%`) `Success`, `19` `TopologyMismatch`, `1` `Timeout`. Strata: `<=5k` `35/40`
    (`87.5%`), `5k–25k` `33/40` (`82.5%`), `25k–100k` `12/20` (`60.0%`). Model `88579` had `MSJ = -0.022210878` on
    Verdict's 9th subtet while 5 models printed `0.000` (`5.47e-16..2.02e-5`).
  - **Round 2:** `85/100` (`85.0%`) `Success` (`+9` gained, `-4` regressed to `Timeout`: `196209`, `40067`, `682291`,
    `92152`), `14` `Timeout`, `1` `TopologyMismatch` (`1451897`, Euler `-18` vs `-4`). Strata: `<=5k` `36/40`
    (`90.0%`), `5k–25k` `34/40` (`85.0%`), `25k–100k` `15/20` (`75.0%`). Median `10,528` hexes (max `107,064`), `11`
    runs `> 20 s` (`<=50k` hexes: `77` models, median `4.53 s`).
  - **Round 3b:** `85/100` (`85.0%`) `Success` (gained `196209`, `94016`; lost `1120778` Euler `-44` vs `-38` at d=9,
    `509319` fitting timeout at d=8), `11` `Timeout` (`128482`, `40067`, `94018`, `92152`, `124336`, `636818`, `636816`,
    `50881`, `509319`, `50879`, `398304`), `4` `TopologyMismatch` (`682291` Euler `-46` vs `0`, `1451897` Euler `-10`
    vs `-4`, `1120778` Euler `-44` vs `-38`, `58933` Euler `-10` vs `-4`). Strata: `<=5k` `37/40` (`92.5%`), `5k–25k`
    `33/40` (`82.5%`), `25k–100k` `15/20` (`75.0%`). Median `11,150` hexes (max `107,064`), `12` runs `> 20 s`
    (`<=50k` hexes: `77` models, median `6.70 s`). Zero `nonHex`, `DualizationFailed`, `ManifoldRepairFailed`,
    `UntangleFailed`, or `OracleFailed`.

### 3.3 Reverted Round 3a Experiment (Why Blanket Crease Refinement Was Rejected)

An intermediate Round 3a variant added blanket Round 0 crease/corner refinement (`surfD+1`/`surfD+2`) and relaxed
`creaseFloor = 0.14` / `cornerFloor = 0.10`. On a 9-model hard HexMe spot run it recovered `i31_dlr_f6` (`37,353`
hexes, `19.28 s`, `HD = 10.73%`) and cut HD on sharp parts (`i01_m1` `0.86%`, `i19_s24` `0.99%`, `i27_gc_turbo_vol2`
`1.28%`, `n04_transition_prism` `2.29%`, `n13_acute_line` `3.70%`), **but** expanded hex counts `3x–8x`, pushed wall
times up to `20–37 s`, dropped `filleted-box` `MSJ` (`0.4636 -> 0.1402`) and hard HexMe `MSJ` (`~0.09–0.13`), and
still stayed well above the `<= 0.5%` HD gate. Round 3b reverted blanket crease refinement and restored
`creaseFloor = 0.20`, confirming that octree-dual fitting alone cannot hit `<= 0.5%` HD on sharp creases without
crease-aligned topological sheet insertion or dual contouring.

## 4. Verdict Against Locked `#3092` Gates & Kill Rules

| Criterion | Locked `#3092` Gate / Kill | HexMe R1 -> R2 -> R3b (`62` res.) | Thingi10K R1 -> R2 -> R3b (`100` res.) | R3b Result |
|---|---|---|---|---|
| Exact oracle pass | `100.0%` (kill if any fail) | `59/59` -> `58/58` -> `58/58` (`100%`) | `80/80`* -> `85/85` -> `85/85` (`100%`) | **PASS** (9-subtet) |
| Non-hex dual cells | `0` | `0` -> `0` -> `0` | `0` -> `0` -> `0` | **PASS** |
| Resolvable `Success` | `>= 95%` (kill `< 90%`) | `59/62` (`95.2%`) -> `58/62` (`93.5%`) -> `58/62` (`93.5%`) | `80/100` (`80.0%`) -> `85/100` (`85.0%`) -> `85/100` (`85.0%`) | HexMe MISS / **Thingi KILL** |
| `MSJ > 0` on `Success` | `100.0%` | `59/59` -> `58/58` -> `58/58` (`100%`) | `79/80` -> `85/85` -> `85/85` (`100%`) | **PASS** |
| Median `MSJ` | `>= 0.15` (kill `< 0.10`) | `0.1745` -> `0.1537` -> `0.1544` | `0.1115` -> `0.1596` -> `0.1505` | **PASS** |
| Median `ASJ` | `>= 0.65` (kill `< 0.55`) | `0.8473` -> `0.8521` -> `0.8421` | `0.7720` -> `0.8042` -> `0.8034` | **PASS** |
| `p01(SJ) >= 0.25` | `>= 90%` | `47/59` (`79.7%`) -> `55/58` (`94.8%`) -> `56/58` (`96.6%`) | `5/13` (80–100) -> `74/85` (`87.1%`) -> `75/85` (`88.2%`) | HexMe **PASS** / Thingi MISS |
| Median Hausdorff %diag | `<= 0.5%` | `2.302%` -> `1.705%` -> `1.668%` | `2.510%` -> `1.573%` -> `1.380%`† | **MISS** |
| p95 Hausdorff %diag | `<= 2.0%` | `4.215%` -> `3.488%` -> `3.511%` | `7.070%` -> `3.451%` -> `3.104%`† | **MISS** |
| Median RelVolErr | `<= 1.0%` | `1.336%` -> `0.301%` -> `0.326%` | `1.535%` -> `0.709%` -> `0.655%` | **PASS** |
| Median wall time | `<= 10 s` (kill `> 20 s` `<=50k`) | `2.16 s` -> `3.44 s` -> `5.24 s` (`0 > 20 s`) | `2.05 s` -> `4.78 s` -> `7.13 s` (`<=50k`: `6.70 s`) | **PASS** |
| `2^k` & repeat identity | `100%` on canaries | `11/11` bit-identical | — | **PASS** |

\*In Round 1, Thingi10K `88579` passed the 8-corner oracle yet failed Verdict's 9th principal-axes subtet (`MSJ =
-0.022210878`). Round 2 and Round 3b enforce the 9th subtet in both the oracle and fitter, eliminating all negative and
near-zero hexes across `143/143` valid real-data outputs (`min MSJ = +0.0289` HexMe, `+0.0193` Thingi10K).

†Thingi10K `71316` (`107,064` hexes) finished fitting at `61.595 s`, cancelling `MeshHausdorffDistance` and recording
`hausdorff_rel = 0`; excluding `71316` (`n=84`), Round 3b Thingi10K median HD is `1.413%` and p95 HD is `3.109%`.

### Final Verdict

**PARKED / NO-GO for Stage 1 all-hex library promotion.** Round 3b met every oracle, quality, volume, and median-speed
gate across both corpora (`0` non-hex, `143/143` 9-subtet oracle pass, `143/143` `MSJ > 0`, `Median MSJ 0.150–0.154`,
`ASJ 0.803–0.842`, `VolE 0.326%–0.655%`, HexMe `p01 >= 0.25` at `96.6%` with `0` runs `> 20 s`), and improved Thingi10K
median HD (`1.573% -> 1.380%`, `1.413%` excl. `71316`), p95 HD (`3.451% -> 3.104%`, `3.109%` excl. `71316`), and
`p01 >= 0.25` (`87.1% -> 88.2%`). However, the **locked `#3092` kill rule (`< 90%`) still fires on Thingi10K**
(`85/100`: `11` `Timeout`s + `4` `TopologyMismatch`es), HexMe remains at `58/62` (`93.5%`: `3` `Timeout`s + `1`
`TopologyMismatch`), and both corpora miss the Hausdorff gates (`1.38–1.67%` vs `<= 0.5%`). With no active FEM consumer
yet, do not open a Stage 1 all-hex library PR.

## 5. Concrete Path If Reopened

With `BalanceAndPair()` now O(N) and 2-ring exterior-air leaf culling in place, the remaining `14` timeouts (`3` HexMe,
`11` Thingi10K) occur inside `TransitionInstaller.Install`, `IntPrimalMesh.AddCube`, and fitting on `~85k–120k+` hexes
at `d=8–9`. Two structural upgrades remain for Option B:

1. **Incremental/parallel primal & transition assembly + thin-sheet handling:** parallelize or sparse-index
   `IntPrimalMesh` / `TransitionInstaller.Install` and address the remaining `5` `TopologyMismatch` models (`i31_dlr_f6`,
   `682291`, `1451897`, `1120778`, `58933`) to clear the `>= 95%` `Success` gate.
2. **Feature-aligned sheet insertion / sharp-crease dual contouring:** align hex sheets to input creases (Gao et al.
   2019) to clear the `<= 0.5%` median and `<= 2.0%` p95 Hausdorff gates without uniform global subdivision or MSJ loss.
3. **Standalone Stage 2 (PR OPEN):** **3D Garanzha et al. (2021) multi-color parallel `3x3` Gauss-Newton untangling +
   exact 9-subtet oracle** (`gs.VolumetricMeshUntangler` and `gs.HexMeshQuality`) has been extracted as an unstacked
   library PR: [#3109](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3109).

