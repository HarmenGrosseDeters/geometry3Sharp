# `MeshMiteredOffset` Strategy & Architectural Review

Status: design note only — **no library code** (`docs` PR, `coordinator-review`).  
Baseline: `origin/master` `54e2fe16` (2026-12-08, after `#2296`, `#2330`, `#2368`, `#2373`; with `#2416` at final review head `8ad8c744` and `#2424` / `#2363` split paused pending this strategy).

---

## 1. Architecture & Pipeline Stages

`gs.MeshMiteredOffset` ([`mesh_ops/MeshMiteredOffset.cs`](../../mesh_ops/MeshMiteredOffset.cs), ~4,820 lines) computes exact feature-preserving mitered/beveled offsets (`Outward`, `Inward`) of closed solids and symmetric double-sided thickenings (`DoubleSided`) of open sheets or closed shells. Unlike `gs.MeshOffset` (dual contouring of a signed distance field on a grid, see [MESH_OFFSET.md](MESH_OFFSET.md)), `MeshMiteredOffset` follows the explicit polyhedral union paradigm of Cao et al. (2024/2026): build local convex offset polyhedra per mesh element, unite/subtract them with an exact arrangement/winding boolean, round cleanly to IEEE-754 doubles, and simplify redundant coplanar subdivisions.

Every call flows through four distinct stages (plus a convex-only fast path for `Inward` that bypasses stages 2–4):

| Stage | Code in `MeshMiteredOffset.cs` | What it does | Failure modes produced here |
|---|---|---|---|
| **0. Frame & validation** | `Compute` (`L248–648`), `canonicalize_coplanar_normals` | Per-axis Sterbenz-exact (`TwoDiff`) origin shift + `2^k` scaling (`#2214`); exact position weld; sliver/zero-volume rejection; coplanar patch normal averaging (`CoplanarDotThreshold = 1 - 1e-10`, ~`1.4e-5 rad`). On convex `Inward`, `try_convex_inset` (`#2022`) intersects shifted half-spaces directly. | `InvalidInput`, `NotClosed`, `InsideOut`; coplanar patch averaging can tilt normals on near-antiparallel blades (`#2062`). |
| **1. Construction** | Face prisms (`L697–717`), `emit_edge_wedge` (`L722–806`, `L2678–2884`), `emit_vertex_corner_clipped` (`L810–838`, `L2891–3143`), `ConvexPolyhedron` (`L3234–3567`) | Emits per-face prisms (`append_prism`), per-convex-edge miter/bevel wedges (optionally clipped by endpoint planes via `CreateExtrudedPrism` + `Clip`), and per-umbrella clipped corner polyhedra in local double coordinates. `CancelExactOppositeTriangles` (`#2296`) removes bit-identical opposite triangle pairs before the boolean. | Piece explosion from unpartitioned overlapping prisms (`#1806`, `#2040`, `#2299`, open sheets); double-precision seam cracks, diagonal mismatches, endpoint over-clipping (`#2363` Causes 1, 2, 4; `#2355`; `#2213`); `!hasBackStop` / spurious `dualCone` axis on thin blades and knife edges (`#2062`, `#2363` Cause 3). |
| **2. Union (exact boolean)** | `ExactMeshBoolean` (`L873–1036`): arrangement intersections, triangulation, cell-graph classification (`#2040`), mesh assembly | Computes exact arrangement of `workMesh` and `combined` (single-mesh 2-cycle for clean `Outward`; `Difference(workMesh, combined)` for `Inward`; single-mesh `Union` for `DoubleSided`) and extracts boundary via generalized winding numbers. | Superlinear / cubic arrangement triangulation & classification (`#1806`, `#2040`, `#2299`, `#2114`, open sheets); `BudgetExceeded` at `MaxPieces`; `OpenInput` if Stage 1 emits a non-closed polyhedron (`#2355` / `#2368`). |
| **3. Rounding & verification** | `MeshRoundingRepair` inside `ExactMeshBoolean` (`StrictRounding = SafeRounding`, `RoundingMaxDisplacement <= min(1e-5, 0.05*d/diag)`), small-offset retry (`#2145`), `verify_result_distances` (`L1518–1588`) | Rounds exact arrangement vertices to doubles without crossing or degenerate triangles, then verifies result vertices lie within `[0.90*d, 1.05*sqrt(3)*M*d]` and `NotCleanReason == ""`. | `RoundingNotClean` on small offsets (`d^2/2 < 1e-12*diag^2`, `#2145`), dense rounding defect clusters (`#2114`), or thin double-split membranes / zip-strip carry (`#2355`, `#2363`); `Failed` (`< 0.9*d`) when Stage 1 left a notch or membrane. |
| **4. Cleanup** | `try_simplify_coplanar_faces` & `CoplanarSimplifier` (`L3637–4816`, `#2178`, `#2416`) | Flood-fills flat offset patches, removes interior and straight-crease vertices using exact 2D `Orient2d`/`InCircle`, verifies closedness, volume, distances, and `NotCleanReason`, and rolls back on failure (or locks & retries up to 2× in `#2416`). | Sub-ULP flip of localized candidate self-intersection triggering binary rollback (`#2345`, 4.7× triangle swing, and `CubeSphere(ev=16) Outward` rollback to `114,920` tris); `SafeRounding` id-order sensitivity. |

---

## 2. Issue & Nightly Failure Inventory

All open `MeshMiteredOffset` issues, recently closed `MeshMiteredOffset` issues that constrain the design, and all 15 nightly seeds (`#2363`, `#2355`, `#2345`, `#2213`, `#2214`, `#2114`) are catalogued below. (Sister class `MeshOffset` has one unrelated open issue `#2191` on acute-edge closing grid refinement; upstream exact-kernel issues `#2257`, `#2230`, and `#1630` affect Stage 2/3 broadly and are noted where relevant.)

### 2.1 Issue Catalogue

| Issue | State (2026-12-08) | Primary Stage | Root Cause(s) | Minimal Reproducer | Shared Root Cause ID |
|---|---|---|---|---|---|
| **#1806** | Open (convex fast path `#2022` merged; Option C `#2428` closed) | Construction -> Union | Unpartitioned inward face prisms cross the axis at any sharp tip where `d > r_tip`, creating `O(n)` mutual prism overlap (`k_loc = n`) and cubic piece growth (`11.9k -> 60.2k -> 178.8k -> >40 s` timeout at `n=8..32`). Convex fast path skips the arrangement on convex cones (`7 ms` at `n=32`), but any non-convexity (`FlangedCone`, `BoredCone`, `SteppedPin`) falls back to the cubic general path. | `FlangedCone(24/32)` or `BoredCone(24/32)`, `Inward`, `d = 0.05` (`19.7–22.8 s` at 24; `>40 s` timeout at 32) | **R1** |
| **#2040** | Closed (`#2046` cell graph + [MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md)) | Construction -> Union | `Sphere3Generator_NormalizedCube` has shallow reflex diagonals, rejecting `try_convex_inset`. Unpartitioned inward prisms overlap in lenses across every convex edge (`17.7k -> 156k -> 448k -> 913k` pieces for `ev = 4, 8, 12, 16`; `>98%` dead interior pieces). | `CubeSphere(ev=16)`, `Inward`, `d = 0.1` (`18.2 s`, `913k` pieces) | **R1** |
| **#2299** | Open (`#2424` paused) | Construction -> Union | `DoubleSided` emits both `+n` and `-n` prisms plus wedges and corners without occlusion culling or bisector trimming; overlapping prisms on both sides generate `~2–4×` the pieces of `Inward` (`915k` pcs / `25.3 s` at `ev=12`, `1.81M` pcs / `>35.8 s` timeout at `ev=16`), and floating-point seam mismatches on closed shells leave off-plane notch facets (`3.3e-6–2.7e-4` area). Corpus sweep also exposes the same cliff on **open sheets** (`WaveSheet(24x24)`: `795k` pcs, `30.0 s`). | `CubeSphere(ev=12/16)` (`d=0.02`) and open `WaveSheet(24x24)` (`d=0.05`), `DoubleSided` | **R1**, **R2** |
| **#2114** | Closed (`#2296` 2-chain cancellation) | Construction -> Union -> Rounding | Dense miter-clamped (`ML=1.5`) overlaps on `SeededSolid` kind 7 took 27–28 s before `#2296`. Exact 2-chain shared-wall cancellation (`15,556` pairs cancelled) brought total time to `15.0–15.3 s` (`463k–464k` pieces); **49–51%** of the remaining runtime (`7.3–7.9 s`) sits in `MeshRoundingRepair` on non-cancelled wedge/corner/prism overlap seams. | `SeededSolid(1030101)` / `SeededSolid(1030113)`, `Outward`, `d ≈ 0.045*diag`, `ML = 1.5` (`15.0–15.3 s`) | **R1**, **R4** |
| **#2062** | Open (refusal contract merged) | Construction | On thin blades (`t <= 1e-6`), `dualCone` finds a spurious strict axis `nAvg` aligned with the `1e-5`-rad coplanar-patch tilt (`n_0 + n_1`) and clips `W(a, c)`'s end-cap at `0.2373*d`; at `t = 1e-9`, `hasBackStop` flips to `false` and the un-clamped corner apex exceeds `boundLimit = 8.0`, dropping the corner and leaving a `0*d` notch. Currently refused via `ThinBladeRefusal` (also triggered on nightly `N2214_cyl5_44` and `N2363_1013682`). | 4-vertex `ThinBlade(t=1e-6)` / `(t=1e-8)`, `Outward`, `d = 0.05` (`ThinBladeRefusal`) | **R3** |
| **#2363** (Cause 1) | Open (split paused) | Construction | `ConvexPolyhedron.CreateExtrudedPrism` starts `capA` at vertex `k-1` (`[k-1..0]`) while unclipped `emit_edge_wedge` and `capB` fan from vertex `0`. When one wedge on a subdivided convex crease is clipped and its neighbor is unclipped, their shared interior cap uses **crossing fan diagonals**, defeating 2-chain cancellation and creating a 1-ULP crease membrane (`0*d` vertex). | 7-vertex `MakeSubdividedHipRoof`, `Outward`, `d = 0.4` (also nightly `N2363_1013621`) | **R2** |
| **#2363** (Cause 2) | Open (split paused) | Construction | When a subdivided straight convex crease `A--M--B` has an endpoint plane at `B` that clips wedge `W(M, B)` so far back that it slices across the interior cap at `M`, the adjacent wedge `W(A, M)` is not clipped by `B`'s plane, leaving an uncovered wedge-cap step / air crack at `M` (`0*d` or `RoundingNotClean`). | `MakeSubdividedHipRoof(1.46)`, `Outward` (also nightly `N2363_1013602`, `N2363_1013644`, `N2363_1013652`) | **R2** |
| **#2363** (Cause 3) | Open (split paused) | Construction | Acute knife-edge blade where two antiparallel faces meet a perpendicular cap face: `hasBackStop == false` skips Step 3 edge-plane relaxation in `emit_vertex_corner_clipped`, so the incident edge half-space (`rhs = 0.02`) truncates the valid miter apex and leaves a `0.50–0.58*d` notch. | `MakeKnifeEdgeBlade(0.45, 1e-8)`, `Outward` (also nightly `N2363_1013515`, `N2363_1013578`) | **R3** |
| **#2363** (Cause 4) | Open (split paused) | Construction -> Rounding | Two collinear crease splits `M1, M2` separated by `5e-10..1e-8` (from `NearDegenerateExactBoolean` / `SolidBoolean`) create two clipped wedges whose opposite-normal caps sit `~1e-9` apart, producing degenerate sliver triangles that exceed `RoundingMaxDisplacement` (`RoundingNotClean`). | `MakeDoubleSplitHipRoof(1.46, 5e-10)`, `Outward` (also nightly `N2363_1013602`, `N2363_1013644`, `N2363_1013652`) | **R2**, **R4** |
| **#2355** | Fixed on `54e2fe16` (`#2368` + `#2373` merged) | Construction (`#2368`) & Rounding (`#2373`) | Two separate bugs: (1) `ConvexPolyhedron.EmitScaled` dropped a face triangle when a fan diagonal existed in `DMesh3` (`OpenInput` on `1013515` full chain, fixed in `#2368`); (2) `MeshRoundingRepair` `zip_strip` left a 1-triangle degenerate carry (`RoundingNotClean` on `1013233`, fixed in `#2373`). | Nightly `N2355_1013233` (now `CLEAN`, `5.78 s`, `3,446` tris) | **R2**, **R4** |
| **#2145** | Closed (fallback merged) | Rounding | `MeshRoundingRepair` uses `DegenerateArea = 1e-12 * diag^2`, whereas `Outward` keeps `d`-wide strips and `d×d` corner facets of area `~d^2/2`; below `d ≈ 1.4e-6 * diag`, valid offset facets are flagged degenerate and cannot be collapsed within `0.05*d`. Merged fallback repeats the entire offset (`14–16×` slower on `BoxSmall(1e-6)`: `416 ms` vs `26 ms`), still failing on `RotBoxSmall(1e-6)` (`degenerate triangles`, `405 ms`) because final `NotCleanReason` still checks `1e-12 * diag^2`. | `BoxSmall(1e-6)` (`416 ms`, `16×` slower) and `RotBoxSmall(1e-6)` (`Failed: degenerate triangles`) | **R4** |
| **#2213** | Closed (`#2330` merged) | Construction | `emit_vertex_corner_clipped` zeroed `edgePlanes` overlap (`rhs = 0`) when `!hasBackStop`, putting `C(v)`'s side wall nominally coplanar with `W(e)`'s end-cap in a different local double frame and opening a 1-ULP winding-0 air crack (`0*d` / `0.4974*d`). Fixed by keeping `min(0.02, 0.25*lenNorm)` overlap on `!hasBackStop`. | `N2213_torus9` and `N2213_box1_98` (both now `CLEAN` on `54e2fe16`) | **R2**, **R3** |
| **#2214** | Closed (`#2330` merged) | Frame (Stage 0) -> Construction | Non-exact work-frame origin subtraction (`v - center`) rounded near-coplanar vertices differently by 1 ULP, flipping a clean input's orientation locally into an inside-out work mesh (`InsideOut`). Fixed by per-axis `TwoDiff`-exact origin selection; on `54e2fe16`, the original seed `N2214_cyl5_44` passes Stage 0 and now exposes `ThinBladeRefusal` (R3) in Stage 1. | `N2214_cyl5_44` (`cylinder 5 44 \| Remesh 122460 \| MiteredOffset 10395`) | **R2**, **R3** |
| **#2345** | Open (`#2416` at head `8ad8c744`, N1/N2 fixed) | Cleanup (Stage 4) & Rounding (Stage 3) | Sub-ULP origin shifts flip whether 4–8 localized triangles in `CoplanarSimplifier`'s candidate cross an unlocked `1e-5`-altitude 180° foldback pleat; binary rollback reverted all ~15,000 removed triangles (`19,108` tris, `4.7×` swing on `N2345_sph3_16`, and `114,920` tris on `CubeSphere(ev=16) Outward`). `#2416` adds bounded targeted lock-and-retry; underlying id-order sensitivity of `SafeRounding` remains open. | `N2345_sph3_16` (`rev=True`, `19,108` tris), `CubeSphere(ev=16) Outward` (`rev=True`, `114,920` tris), fast `PortableRotatedSphere10x6` | **R5**, **R4** |

### 2.2 Nightly Seeds on `origin/master` `54e2fe16` (Post-`#2373`, Pre-`#2416`)

Every nightly chain from `#2355`, `#2363`, `#2345`, `#2213`, `#2214`, and `#2114` was executed directly on unmodified `origin/master` (`54e2fe16`, Release, `.NET 10`, 2-vCPU Linux VM). **9 of 15 seeds** still fail or trigger full cleanup rollback on `54e2fe16` (8 `Failed` + 1 `CLEAN` with `rev=True`, including **7 of 8** `#2363` shrunk chains):

| Seed | Chain / Generator | Mode | `inT` | `d` | `ML` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rev`) | Status on `54e2fe16` | Stage & Shared Cause |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `N2355_1013233` | `torus 7 46 \| ExactBoolean 655243 \| MiteredOffset 634695 \| AlphaWrap 54621 \| SimilarityTransform 106747 \| MiteredOffset 276749` | Outward | 452 | 0.0455 | 5.0 | 111,404 | 5,784 | 2,686 | 1,844 | 1,254 | 3,446 (`F`) | **CLEAN** (fixed by `#2373`) | Rounding (`zip_strip` R4) |
| `N2363_1013515` | `box 1 0 \| NearDegenerateSolidBoolean 270980 \| MiteredOffset 648892` | Outward | 68 | 0.0505 | 3.4 | 6,122 | 191 | 151 | 40 | 0 | 0 (`F`) | **Failed** (`0.5077*d < 0.9*d`) | Construction (**R3** Cause 3) |
| `N2363_1013544` | `patch 3 0 \| AlphaWrap 499922 \| Remesh 452541 \| MiteredOffset 168574` | Outward | 416 | 0.0370 | 4.9 | 116,568 | 4,097 | 3,027 | 821 | 249 | 3,510 (`F`) | **CLEAN** (shrunk chain passes) | — |
| `N2363_1013578` | `box 1 0 \| NearDegenerateExactBoolean 764817 \| Reduce 671390 \| MiteredOffset 664888` | Outward | 46 | 0.0268 | 3.5 | 7,840 | 308 | 223 | 85 | 0 | 0 (`F`) | **Failed** (`0.5793*d < 0.9*d`) | Construction (**R3** Cause 3) |
| `N2363_1013602` | `sphere 3 0 \| ExactBoolean 250943 \| NearDegenerateExactBoolean 659891 \| MiteredOffset 615362` | Outward | 250 | 0.0299 | 3.2 | 10,090 | 790 | 364 | 426 | 0 | 0 (`F`) | **Failed** (`RoundingNotClean`) | Construction -> Rounding (**R2**, **R4** Causes 2+4) |
| `N2363_1013621` | `profile 6 0 \| SimilarityTransform 130047 \| SimilarityTransform 23952 \| SolidBoolean 135793 \| MiteredOffset 333235` | Outward | 136 | 0.0195 | 2.1 | 9,350 | 335 | 272 | 63 | 0 | 0 (`F`) | **Failed** (`0*d < 0.9*d`) | Construction (**R2** Cause 1 `capA`) |
| `N2363_1013644` | `sphere 3 0 \| SolidBoolean 83489 \| NearDegenerateExactBoolean 182016 \| MiteredOffset 97525` | Outward | 290 | 0.0311 | 3.7 | 10,978 | 612 | 224 | 388 | 0 | 0 (`F`) | **Failed** (`RoundingNotClean`) | Construction -> Rounding (**R2**, **R4** Causes 2+4) |
| `N2363_1013652` | `torus 6 0 \| MiteredOffset 818424 \| SolidBoolean 840460 \| MiteredOffset 561331` | Outward | 406 | 0.0797 | 3.2 | 35,370 | 1,409 | 943 | 466 | 0 | 0 (`F`) | **Failed** (`0*d < 0.9*d`) *(was `RoundingNotClean` pre-`#2373`)* | Construction (**R2** Causes 2+4) |
| `N2363_1013682` | `profile 24 31 \| NearDegenerateSolidBoolean 890992 \| ExactBoolean 871365 \| SolidBoolean 934196 \| SimilarityTransform 465782 \| MiteredOffset 791590` | Outward | 480 | 0.0272 | 4.0 | 54,166 | 2,079 | 1,205 | 874 | 0 | 0 (`F`) | **Failed** (`ThinBladeRefusal`) | Construction (**R3** thin blade) |
| `N2345_sph3_16` | `sphere 3 16 \| Remesh 997324 \| MiteredOffset 664940` | Outward | 462 | 0.0784 | 4.5 | 115,950 | 5,707 | 2,016 | 1,529 | 2,162 | 19,108 (**`T`**) | **CLEAN (`rev=True`, 4.7× bloat)** *(fixed by `#2416`)* | Cleanup (**R5**) |
| `N2213_torus9` | `torus 9 0 \| CertifiedRemesh 417218 \| MiteredOffset 894062` | Outward | 84 | 0.0552 | 3.1 | 18,730 | 584 | 295 | 225 | 64 | 910 (`F`) | **CLEAN** (fixed by `#2330`) | Construction (R2, R3) |
| `N2213_box1_98` | `box 1 98 \| Smooth 945148 \| Remesh 444168 \| MiteredOffset 120966` | Outward | 132 | 0.0447 | 3.6 | 24,740 | 757 | 408 | 355 | 0 | 1,192 (`F`) | **CLEAN** (fixed by `#2330`) | Construction (R2, R3) |
| `N2214_cyl5_44` | `cylinder 5 44 \| Remesh 122460 \| MiteredOffset 10395` | Outward | 222 | 0.1100 | 4.2 | 38,930 | 1,186 | 713 | 473 | 0 | 0 (`F`) | **Failed** (`ThinBladeRefusal`) *(post-`#2330` Stage 0 fix)* | Construction (**R3** thin blade) |
| `N2114_1030101` | `MetamorphicGapHelpers.SeededSolid(1030101, false)` | Outward | 2,730 | 0.0986 | 1.5 | 463,896 | 15,035 | 7,020 | 7,303 | 712 | 22,838 (`F`) | **CLEAN** (`48.6%` time in rounding) | Union + Rounding (**R1**, **R4**) |
| `N2114_1030113` | `MetamorphicGapHelpers.SeededSolid(1030113, false)` | Outward | 2,730 | 0.1050 | 1.5 | 463,048 | 15,347 | 7,101 | 7,901 | 345 | 22,774 (`F`) | **CLEAN** (`51.5%` time in rounding) | Union + Rounding (**R1**, **R4**) |

*Key interaction observed:* Merging `#2373` cleanly fixed `N2355_1013233`, and on `N2363_1013652` cleared `RoundingNotClean` only to expose an underlying `0*d` Stage-1 crease-cap defect. Similarly, `#2330` cleared `InsideOut` on `N2214_cyl5_44` only to expose Stage-1 `ThinBladeRefusal`. Fixing Stage 3/0 symptoms before Stage 1 construction guarantees whack-a-mole.

---

## 3. Fixed Corpus Measurements (Per Stage & Resolution Scaling)

### 3.1 Methodology & Baseline

- **Binary:** Unmodified `origin/master` `54e2fe16` compiled in `Release` (`net10.0`, 2-vCPU Linux VM, warm JIT on a unit box before timing). No library code was modified.
- **Stage timing decomposition:** Each case ran (1) full pipeline (`SafeRounding = true, SimplifyFlatRegions = true`) -> `tot`, (2) `SimplifyFlatRegions = false` -> `cln = max(0, tot - t_noClean)`, and (3) `SafeRounding = false, SimplifyFlatRegions = false` -> `rnd = max(0, t_noClean - t_noRound)` and `con+uni = t_noRound`. For `Inward` and `DoubleSided` cases under `8 s`, an additional `MaxPieces = 1` probe measured `con` (polyhedron build + initial pair scan) separately from `uni` (exact arrangement + classification). On `Outward` rows, `MaxPieces = 1` triggers `OutwardPreCheckFellBack` and runs the unrounded boolean, so `con+uni` is reported together; construction alone is `< 20 ms` (`< 2%` of total) on `< 2,000`-triangle meshes. Because stages are subtracted across separate single-shot runs on a 2-vCPU host, run-to-run jitter (typically `~3–15%`, up to `~31%` on noisy rows such as `Torus(24x12) DoubleSided` or `BoxSmall(1e-6)`) can make `con+uni + rnd + cln` exceed `tot`.
- **Timeout cap:** `30–40 s` cancellation token (`Cancelled`).
- **Columns:** `inT` = input triangles; `poly` = emitted convex polyhedra (`PolyhedraCount`); `canc` = cancelled exact-opposite triangle pairs (`CancelledTrianglePairs`); `pcs` = exact arrangement pieces (`BooleanPieces`); `outT` = output triangles (`0` on failure/timeout); `rem` = vertices removed by `CoplanarSimplifier`; `rev` = `SimplifyReverted` (`T`/`F`); `Status` = `CLEAN` (`NotCleanReason == ""`) or failure reason.

### 3.2 Procedural Families (`Outward` / `Inward` / `DoubleSided`, `origin/master` `54e2fe16`)

#### A. Canonical Solids & Smooth Closed Shells

| Case | Mode | `inT` | `d` | `ML` | `poly` | `canc` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rem`, `rev`) | Status |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `Box` | Outward | 12 | 0.10 | 4.0 | 32 | 72 | 1,328 | 141 | 117 | 17 | 7 | 12 (108, `F`) | CLEAN |
| `Box` | Inward | 12 | 0.10 | 4.0 | 12 | 0 | 0 | 17 | 17 | 0 | 0 | 12 (0, `F`) | CLEAN *(convex fast path)* |
| `Box` | DoubleSided | 12 | 0.10 | 4.0 | 44 | 84 | 2,276 | 285 | 67 | 80 | 138 | 24 (108, `F`) | CLEAN |
| `RotBox` | Outward | 12 | 0.10 | 4.0 | 32 | 72 | 1,152 | 360 | 52 | 90 | 218 | 12 (140, `F`) | CLEAN |
| `RotBox` | Inward | 12 | 0.10 | 4.0 | 12 | 0 | 0 | 6 | 6 | 0 | 0 | 12 (0, `F`) | CLEAN *(convex fast path)* |
| `Cyl(16)` | Outward | 96 | 0.08 | 1.5 | 192 | 544 | 6,044 | 1,404 | 249 | 698 | 457 | 60 (536, `F`) | CLEAN |
| `Cyl(16)` | Inward | 96 | 0.08 | 1.5 | 96 | 0 | 0 | 5 | 5 | 0 | 0 | 60 (0, `F`) | CLEAN *(convex fast path)* |
| `Cyl(16)` | DoubleSided | 96 | 0.05 | 1.5 | 288 | 704 | 11,544 | 920 | 430 | 441 | 49 | 134 (538, `F`) | CLEAN |
| `Cyl(32)` | Outward | 192 | 0.08 | 1.5 | 384 | 1,088 | 11,460 | 714 | 202 | 207 | 305 | 124 (981, `F`) | CLEAN |
| `Cyl(32)` | Inward | 192 | 0.08 | 1.5 | 192 | 0 | 0 | 54 | 54 | 0 | 0 | 124 (0, `F`) | CLEAN *(convex fast path)* |
| `Cyl(32)` | DoubleSided | 192 | 0.05 | 1.5 | 576 | 1,408 | 22,476 | 588 | 420 | 158 | 10 | 248 (1,031, `F`) | CLEAN |
| `Cyl(64)` | Outward | 384 | 0.08 | 1.5 | 768 | 2,176 | 23,788 | 833 | 427 | 311 | 95 | 252 (2,093, `F`) | CLEAN |
| `Cyl(64)` | Inward | 384 | 0.08 | 1.5 | 384 | 0 | 0 | 52 | 52 | 0 | 0 | 252 (0, `F`) | CLEAN *(convex fast path)* |
| `Cyl(64)` | DoubleSided | 384 | 0.05 | 1.5 | 1,152 | 2,816 | 45,380 | 1,020 | 678 | 348 | 0 | 504 (2,180, `F`) | CLEAN |
| `CubeSphere(ev=4)` | Outward | 108 | 0.10 | 4.0 | 284 | 648 | 14,428 | 441 | 202 | 191 | 48 | 628 (1,642, `F`) | CLEAN |
| `CubeSphere(ev=4)` | Inward | 108 | 0.10 | 4.0 | 124 | 108 | 17,728 | 313 | 301 | 5 | 7 | 244 (96, `F`) | CLEAN |
| `CubeSphere(ev=4)` | DoubleSided | 108 | 0.02 | 4.0 | 408 | 756 | 45,256 | 920 | 688 | 257 | 0 | 808 (1,811, `F`) | CLEAN |
| `CubeSphere(ev=8)` | Outward | 588 | 0.10 | 4.0 | 1,580 | 3,528 | 94,012 | 2,915 | 1,386 | 1,429 | 100 | 4,880 (9,366, `F`) | CLEAN |
| `CubeSphere(ev=8)` | Inward | 588 | 0.10 | 4.0 | 756 | 588 | 156,348 | 2,380 | 2,277 | 58 | 45 | 1,812 (791, `F`) | CLEAN |
| `CubeSphere(ev=8)` | DoubleSided | 588 | 0.02 | 4.0 | 2,336 | 4,116 | 332,696 | 6,322 | 4,794 | 1,507 | 21 | 7,180 (9,885, `F`) | CLEAN |
| `CubeSphere(ev=12)` | Outward | 1,452 | 0.10 | 4.0 | 3,932 | 8,712 | 239,468 | 8,144 | 3,711 | 4,084 | 349 | 14,284 (23,348, `F`) | CLEAN |
| `CubeSphere(ev=12)` | Inward | 1,452 | 0.10 | 4.0 | 1,964 | 1,452 | 447,830 | 6,327 | 6,146 | 177 | 4 | 4,916 (2,069, `F`) | CLEAN |
| `CubeSphere(ev=12)` | DoubleSided | 1,452 | 0.02 | 4.0 | 5,896 | 10,164 | 915,216 | **25,328** | 17,574 | 8,098 | 0 | 20,024 (23,743, `F`) | CLEAN **(>20 s cliff)** |
| `CubeSphere(ev=16)` | Outward | 2,700 | 0.10 | 4.0 | 7,340 | 16,200 | 461,044 | **23,603** | 11,041 | 10,938 | 1,624 | **114,920** (0, **`T`**) | CLEAN **(>20 s + `#2345` rollback!)** |
| `CubeSphere(ev=16)` | Inward | 2,700 | 0.10 | 4.0 | 3,748 | 2,700 | 913,054 | 18,162 | 18,525 | 341 | 0 | 9,582 (3,938, `F`) | CLEAN |
| `CubeSphere(ev=16)` | DoubleSided | 2,700 | 0.02 | 4.0 | 11,088 | 18,900 | **1,808,212** | **>35,808** | 35,808 | — | — | 0 (0, `F`) | **Cancelled** (35 s timeout) |
| `Torus(12x8)` | Outward | 192 | 0.05 | 4.0 | 432 | 960 | 25,418 | 1,411 | 928 | 393 | 90 | 226 (1,858, `F`) | CLEAN |
| `Torus(12x8)` | Inward | 192 | 0.05 | 4.0 | 276 | 384 | 25,012 | 1,031 | 1,173 | 0 | 135 | 192 (549, `F`) | CLEAN |
| `Torus(12x8)` | DoubleSided | 192 | 0.05 | 4.0 | 708 | 1,344 | 66,402 | 2,807 | 2,276 | 204 | 327 | 430 (2,402, `F`) | CLEAN |
| `Torus(24x12)` | Outward | 576 | 0.05 | 4.0 | 1,296 | 2,880 | 76,682 | 3,866 | 3,018 | 941 | 0 | 668 (5,362, `F`) | CLEAN |
| `Torus(24x12)` | Inward | 576 | 0.05 | 4.0 | 840 | 1,152 | 79,750 | 3,072 | 2,774 | 599 | 0 | 584 (1,593, `F`) | CLEAN |
| `Torus(24x12)` | DoubleSided | 576 | 0.05 | 4.0 | 2,136 | 4,032 | 201,266 | 8,161 | 6,298 | 4,404 | 0 | 1,254 (6,956, `F`) | CLEAN |
| `Torus(32x16)` | Outward | 1,024 | 0.05 | 4.0 | 2,304 | 5,120 | 137,734 | 7,630 | 4,803 | 1,935 | 892 | 1,308 (9,877, `F`) | CLEAN |
| `Torus(32x16)` | Inward | 1,024 | 0.05 | 4.0 | 1,504 | 2,048 | 145,074 | 6,216 | 5,425 | 30 | 761 | 1,052 (2,955, `F`) | CLEAN |
| `Torus(32x16)` | DoubleSided | 1,024 | 0.05 | 4.0 | 3,808 | 7,168 | 363,422 | 15,338 | 12,620 | 2,465 | 253 | 2,376 (12,829, `F`) | CLEAN |

#### B. Sharp Tips (`#1806`), Non-Convex CAD Solids & Open Sheets

| Case | Mode | `inT` | `d` | `ML` | `poly` | `canc` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rem`, `rev`) | Status |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `ConvexCone(8..32)` | Inward | 32–128 | 0.05 | 4.0 | 32–128 | 0 | 0 | **0–7** | 0–7 | 0 | 0 | 14–62 (0, `F`) | CLEAN *(convex fast path)* |
| `FlangedCone(8)` | Outward | 64 | 0.05 | 4.0 | 128 | 320 | 5,252 | 189 | 111 | 60 | 18 | 60 (470, `F`) | CLEAN |
| `FlangedCone(16)` | Outward | 128 | 0.05 | 4.0 | 256 | 640 | 9,748 | 319 | 182 | 116 | 21 | 132 (932, `F`) | CLEAN |
| `FlangedCone(24)` | Outward | 192 | 0.05 | 4.0 | 384 | 960 | 15,818 | 492 | 307 | 199 | 0 | 198 (1,438, `F`) | CLEAN |
| `FlangedCone(32)` | Outward | 256 | 0.05 | 4.0 | 512 | 1,280 | 20,118 | 647 | 379 | 244 | 24 | 272 (1,895, `F`) | CLEAN |
| `FlangedCone(8)` | Inward | 64 | 0.05 | 4.0 | 80 | 128 | 11,862 | 550 | 516 | 55 | 0 | 46 (76, `F`) | CLEAN |
| `FlangedCone(16)` | Inward | 128 | 0.05 | 4.0 | 160 | 256 | 60,236 | 5,273 | 5,249 | 0 | 83 | 118 (181, `F`) | CLEAN |
| `FlangedCone(24)` | Inward | 192 | 0.05 | 4.0 | 240 | 384 | **178,808** | **19,736** | 20,954 | 0 | 229 | 172 (262, `F`) | CLEAN *(cubic tip blow-up)* |
| `FlangedCone(32)` | Inward | 256 | 0.05 | 4.0 | 320 | 512 | — | **>40,667** | 40,667 | — | — | 0 (0, `F`) | **Cancelled** (40 s timeout) |
| `BoredCone(8)` | Inward | 64 | 0.05 | 4.0 | 88 | 160 | 10,526 | 544 | 574 | 0 | 5 | 46 (129, `F`) | CLEAN |
| `BoredCone(16)` | Inward | 128 | 0.05 | 4.0 | 176 | 320 | 55,514 | 5,619 | 5,556 | 2 | 61 | 94 (259, `F`) | CLEAN |
| `BoredCone(24)` | Inward | 192 | 0.05 | 4.0 | 264 | 480 | **167,714** | **22,778** | 22,636 | 65 | 77 | 142 (388, `F`) | CLEAN *(cubic tip blow-up)* |
| `BoredCone(32)` | Inward | 256 | 0.05 | 4.0 | 352 | 640 | — | **>40,108** | 40,108 | — | — | 0 (0, `F`) | **Cancelled** (40 s timeout) |
| `BoxUnionCyl(12)` | Outward | 112 | 0.05 | 1.5 | 208 | 528 | 8,136 | 261 | 177 | 133 | 0 | 156 (548, `F`) | CLEAN |
| `BoxUnionCyl(12)` | Inward | 112 | 0.05 | 1.5 | 160 | 260 | 14,469 | 687 | 426 | 35 | 226 | 108 (194, `F`) | CLEAN |
| `BoxUnionCyl(24)` | Outward | 208 | 0.05 | 1.5 | 376 | 960 | 14,262 | 632 | 413 | 205 | 14 | 252 (968, `F`) | CLEAN |
| `BoxUnionCyl(24)` | Inward | 208 | 0.05 | 1.5 | 304 | 500 | 27,156 | 945 | 807 | 0 | 208 | 204 (374, `F`) | CLEAN |
| `BoxUnionCyl(36)` | Outward | 304 | 0.05 | 1.5 | 544 | 1,392 | 20,842 | 677 | 529 | 94 | 54 | 348 (1,438, `F`) | CLEAN |
| `BoxUnionCyl(36)` | Inward | 304 | 0.05 | 1.5 | 448 | 740 | 40,109 | 1,602 | 1,455 | 81 | 66 | 300 (567, `F`) | CLEAN |
| `WaveSheet(8x8)` *(open)* | DoubleSided | 128 | 0.05 | 4.0 | 524 | 832 | 72,882 | 2,765 | 2,163 | 407 | 195 | 1,688 (1,711, `F`) | CLEAN |
| `WaveSheet(16x16)` *(open)* | DoubleSided | 512 | 0.05 | 4.0 | 2,164 | 3,456 | 329,230 | 13,486 | 10,450 | 1,086 | 1,950 | 6,240 (7,492, `F`) | CLEAN |
| `WaveSheet(24x24)` *(open)* | DoubleSided | 1,152 | 0.05 | 4.0 | 4,924 | 7,872 | **795,024** | **30,041** | 25,253 | 4,013 | 775 | 14,982 (17,340, `F`) | CLEAN **(>20 s open-sheet cliff!)** |
| `StarPrism(7)` | Outward | 56 | 0.05 | 4.0 | 119 | 280 | 6,184 | 200 | 185 | 54 | 0 | 192 (376, `F`) | CLEAN |
| `StarPrism(7)` | Outward | 56 | 0.05 | 1.5 | 119 | 280 | 7,370 | 249 | 184 | 64 | 1 | 434 (437, `F`) | CLEAN |
| `StarPrism(7)` | Inward | 56 | 0.05 | 4.0 | 63 | 112 | 3,370 | 113 | 101 | 0 | 29 | 108 (2, `F`) | CLEAN |

#### C. Stress Cases: Small Offsets (`#2145`), Thin Blades (`#2062`), Subdivided Crease (`#2363`)

| Case | Mode | `inT` | `d` | `ML` | `poly` | `canc` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rem`, `rev`) | Status |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `BoxSmall(1e-4)` | Outward | 12 | `1.73e-4` | 4.0 | 32 | 72 | 1,328 | 26 | 23 | 5 | 0 | 12 (108, `F`) | CLEAN |
| `BoxSmall(1e-6)` | Outward | 12 | `1.73e-6` | 4.0 | 32 | 72 | 1,328 | **416** | 25 | **461** | 0 | 12 (108, `F`) | CLEAN *(16× retry penalty)* |
| `BoxSmall(1e-8)` | Outward | 12 | `1.73e-8` | 4.0 | 32 | 72 | 1,328 | **368** | 26 | **320** | 22 | 12 (108, `F`) | CLEAN *(14× retry penalty)* |
| `RotBoxSmall(1e-5)` | Outward | 12 | `2.62e-5` | 4.0 | 32 | 72 | 1,364 | 56 | 24 | 26 | 6 | 12 (78, `F`) | CLEAN |
| `RotBoxSmall(1e-6)` | Outward | 12 | `2.62e-6` | 4.0 | 32 | 72 | 1,232 | 405 | 23 | 382 | 0 | 0 (0, `T`) | **Failed** (`degenerate triangles`) |
| `ThinBlade(t=1e-4)` | Outward | 4 | 0.05 | 4.0 | 14 | 28 | 794 | 32 | 17 | 14 | 1 | 56 (80, `F`) | CLEAN |
| `ThinBlade(t=1e-6)` | Outward | 4 | 0.05 | 4.0 | 9 | 24 | 72 | 3 | 2 | 1 | 0 | 0 (0, `F`) | **Failed** (`ThinBladeRefusal`) |
| `ThinBlade(t=1e-8)` | Outward | 4 | 0.05 | 4.0 | 9 | 24 | 56 | 1 | 1 | 0 | 0 | 0 (0, `F`) | **Failed** (`ThinBladeRefusal`) |
| `SubdivHipRoof` | Outward | 12 | 0.35 | 4.0 | 31 | 70 | 1,532 | 66 | 32 | 34 | 0 | 146 (91, `F`) | CLEAN *(baseline steep=1.5; fails at 1.46/d=0.4)* |

### 3.3 Resolution Growth & Bottleneck Summary

| Family | Mode | Sweep | `inT` ratio | `pcs` ratio | Empirical `pcs` law | `tot` ratio | Dominant stage at top resolution |
|---|---|---|---:|---:|---|---:|---|
| `Cyl` | Outward | `16 -> 64` | `4.0×` | `3.94×` | `O(F^1.0)` (`~62` pcs/tri) | `0.59×` (`1.17×` from 32; noisy `Cyl(16)` run) | Union (`51%`) + Rounding (`37%`) |
| `Cyl` | DoubleSided | `16 -> 64` | `4.0×` | `3.93×` | `O(F^1.0)` (`~118` pcs/tri) | `1.11×` (`1.73×` from 32) | Union (`66%`) + Rounding (`34%`) |
| `BoxUnionCyl` | Outward / Inward | `12 -> 36` | `2.71×` | `2.56×` / `2.77×` | `O(F^1.0)` (`69` / `132` pcs/tri) | `2.6×` / `2.3×` | Union (`78–91%`) |
| `Torus` | Out / In / DS | `12x8 -> 32x16` | `5.33×` | `5.42×` / `5.80×` / `5.47×` | `O(F^1.0..1.05)` (`135` / `142` / `355` pcs/tri) | `5.4×` / `6.0×` / `5.5×` | Union (`63–87%`) + Rounding (`16–25%` Out/DS) |
| `CubeSphere` | Outward | `ev=4 -> 16` | `25.0×` | `32.0×` | `O(F^1.08)` (`171` pcs/tri) | `53.5×` (`23.6 s`) | **50/50 Union (`47%`) + Rounding (`46%`)**, plus `#2345` rollback (`114,920` tris) |
| `CubeSphere` | Inward | `ev=4 -> 16` | `25.0×` | `51.5×` | `O(F^1.22)` (`338` pcs/tri) | `58.0×` (`18.2 s`) | **Union (`98%`)** (`913k` pieces) |
| `CubeSphere` | DoubleSided | `ev=4 -> 16` | `25.0×` | `40.0×` | `O(F^1.15)` (`670` pcs/tri) | **`>38.9×` (>35.8 s timeout)** | **Union** (`1.81M` pieces) |
| `WaveSheet` *(open)* | DoubleSided | `8x8 -> 24x24` | `9.0×` | `10.9×` | `O(F^1.09)` (**`690` pcs/tri**) | **`10.9×` (`30.0 s`)** | **Union (`84%`)** + Rounding (`13%`) |
| `FlangedCone` | Outward | `8 -> 32` | `4.0×` | `3.83×` | `O(F^1.0)` (`79` pcs/tri) | `3.4×` (`0.65 s`) | Union (`59%`) + Rounding (`38%`) |
| `FlangedCone` | Inward | `8 -> 24` (`32`) | `3.0×` (`4.0×`) | **`15.1×`** (`timeout`) | **`O(n^2.5..3)` (`931` pcs/tri at 24)** | **`35.9×` (`19.7 s`; >40 s at 32)** | **Union (`99%`)** (mutual tip prism intersections) |
| `BoredCone` | Inward | `8 -> 24` (`32`) | `3.0×` (`4.0×`) | **`15.9×`** (`timeout`) | **`O(n^2.5..3)` (`874` pcs/tri at 24)** | **`41.9×` (`22.8 s`; >40 s at 32)** | **Union (`99%`)** (mutual tip prism intersections) |

**Three headline empirical takeaways from the fixed corpus:**
1. **Huge per-triangle piece multiplier (`355–931` pieces per input triangle), not just `Inward` tips:** Even without a sharp tip, `WaveSheet(24x24) DoubleSided` (`1,152` tris) creates **`795,024` pieces (`690` pcs/tri, `30.0 s`)** and `CubeSphere(ev=16) DoubleSided` (`2,700` tris) creates **`1,808,212` pieces (`670` pcs/tri, `>35.8 s` timeout)**. Closed-shell bisector caps (`#2424`) cut smooth closed shells dramatically, but **do not apply to open sheets** like `WaveSheet(24x24)`.
2. **Sharp non-convex `Inward` tips blow up cubically (`#1806`):** `FlangedCone` and `BoredCone` grow `15–16×` in pieces and `36–42×` in time for a `3×` increase in slices (`n = 8 -> 24`) and time out at `n = 32`, while `ConvexCone(32) Inward` takes `7 ms` (`0` pieces) and `FlangedCone(32) Outward` takes `647 ms`.
3. **Rounding is half the cost on dense `Outward` meshes:** On `CubeSphere(ev=16) Outward` (`10.94 s` / `23.60 s` = `46%`), `N2114_1030101` (`7.30 s` / `15.04 s` = `49%`), and `N2114_1030113` (`7.90 s` / `15.35 s` = `51%`), Stage 3 (`MeshRoundingRepair`) equals Stage 2 (`ExactMeshBoolean`) — and on `BoxSmall(1e-6)` / `RotBoxSmall(1e-6)` (`#2145`), the small-`d` fallback adds a `14–16×` penalty and still fails on rotated boxes.

---

## 4. Literature Check (Papers Only)

This review covers published papers only (no third-party source code read; licenses of referenced papers' ecosystems are noted solely for awareness, and GPL code such as CGAL is never read or ported).

| Family | Key Papers | Core Idea | How Tips & Thin Parts Behave | Strengths & Gaps vs `MeshMiteredOffset` |
|---|---|---|---|---|
| **Exact Minkowski / Boolean Superset** | Rossignac & Requicha, *Offsetting operations in solid modelling*, CAGD 3(2), 1986; Hachenberger, *Exact Minkowski sums of polyhedra and exact and efficient decomposition of polyhedra into convex pieces*, Algorithmica 55, 2009; Campen & Kobbelt, *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5) / SGP 2010 | Decompose solid into convex pieces or generate boundary superset (`VF`, `EE`, `FV`), cull locally non-supporting faces, and extract outer boundary via exact arrangement / BSP / Nef polyhedra. | Exact for arbitrarily thin walls and sharp tips (no grid floor); rolling-ball offsets round tips rather than mitering. | Worst-case $O(n^6)$ non-convex Minkowski union; Campen & Kobbelt's **local occlusion / supporting-face culling** and **localized spatial arrangement** avoid building dead interior intersections (directly relevant to R1). |
| **Explicit Mitered Polyhedra + Exact Arrangement** | Cao, Xu, Gu, Xu, Zhang, Rabczuk, Luo, Gao, *Robust and Feature-Preserving Offset Meshing*, arXiv:2412.15564 / ACM TOG (SIGGRAPH 2026); Zhou, Grinspun, Zorin, Jacobson, *Mesh Arrangements for Solid Geometry*, ACM TOG 35(4), 2016; Trettner, Nehring-Wirxel, Kobbelt, *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements*, ACM TOG 41(4), 2022 | Cao et al. compute vertex offset points (multiple points at saddle/non-manifold vertices via local QP / dynamic programming), build convex hulls per vertex/edge/triangle, **conservatively prune non-contributing triangles before the exact arrangement** (spatial domain decomposition + hole-boundary recovery), and build connectivity in exact rationals. EMBER uses plane-based exact representation + adaptive octree subdivision with early-out culling so interior regions are never arranged. | Preserves sharp planar features and handles variable/tiny offsets (`0.001%` of diag) without grid floors; tips with high overlap still require spatial/visibility pruning so dead interior faces never enter the arrangement. | Closest match to `MeshMiteredOffset`'s semantics. Highlights **two missing pillars** in our current class: (a) **pre-arrangement culling / spatial domain decomposition** (Cao §3.3/§3.5, EMBER) to eliminate dead interior pieces (R1); (b) **exact plane-based / shared-vertex polyhedra** instead of independently rounded double-precision shells (R2). |
| **3D Straight Skeletons & Face Offsetting** | Barequet, Eppstein, Goodrich, Vaxman, *Straight Skeletons of Three-Dimensional Polyhedra*, ESA 2008 / arXiv:0805.0022; Ross & Hambleton, *Exact Face-Offsetting for Polygonal Meshes*, ACADIA 2015; Held & Palfrader, *Straight Skeletons and Mitered Offsets of Polyhedral Terrains in 3D*, CAD&A 16(4), 2019 | Propagates face planes continuously at unit speed, tracking combinatorial topology events (edge/face collapse, split, pierce) in a priority queue; mitered offset at any `d` is a slice of the skeleton. | Mathematically exact definition of mitered offsetting at tips and thin features (edges/faces disappear cleanly at exact collapse times rather than generating cubic overlap). | General 3D non-convex straight skeletons have notoriously intricate simultaneous degeneracy events and no known simple, general, fast exact algorithm for arbitrary 3D meshes (Held & Palfrader restrict to 2.5D terrains; Ross & Hambleton handle local vertex-cone splitting). Useful as a **local construction concept** (e.g., bisector-bounded prism cells and tip collapse clipping), not as a drop-in global engine. |
| **Adaptive Distance-Field / Tetrahedral Plane-Slicing Offsets** | Pavić & Kobbelt, *High-Resolution Volumetric Computation of Offset Surfaces with Feature Preservation*, CGF 27(2) / EG 2008; Liu & Wang, *Fast Intersection-Free Offset Surface Generation*, IEEE T-ASE 8(2), 2011; Zint, Maruani, Rouxel-Labbé, Alliez, *Feature-Preserving Offset Mesh Generation from Topology-Adapted Octrees*, CGF 42(5) / SGP 2023; Wang et al., *PCO: Precision-Controllable Offset Surfaces with Sharp Features*, ACM TOG (SIGGRAPH Asia 2024) | Pavić & Kobbelt / Zint et al. refine an octree where offset topology is complex and run Dual Contouring + feature-aware remeshing. **PCO (Wang et al. 2024)** tetrahedralizes a narrow band around the offset surface, approximates each triangle's smooth distance field linearly per tetrahedron, and slices each tetrahedron by active planes (plus maximal-clique simplification). | PCO handles thin plates and sharp concave/convex features robustly without self-intersections, but like all octree/band methods has a grid-resolution floor for very small `d` and produces rounded (Euclidean) rather than strictly planar mitered convex offsets (unless planar faces are sliced directly). | Already complemented in this repo by `gs.MeshOffset` (certified SDF dual contouring). Confirms why `MeshMiteredOffset` should stay **explicit plane-based** (for exact planar CAD faces and tiny `d`), while adopting **spatial localization / early-out pruning** from EMBER, Campen & Kobbelt, and Cao et al. |
| **Combinatorial Volumetric Offsets & Implicit Polyhedral Envelopes** | Zint, Chen, Zhu, Zorin, Schneider, Panozzo, *Topological Offsets*, ACM TOG (SIGGRAPH 2025); Wang, Schneider, Hu, Attene, Panozzo, *Exact and Efficient Polyhedral Envelope Containment Check*, ACM TOG 39(4) / SIGGRAPH 2020 | *Topological Offsets* embeds the input in a tet mesh, inserts an infinitesimal offset combinatorially, and optimizes it toward distance `d` under strict non-inversion invariants. *Fast-Envelope* constructs bounded-distance convex prisms per triangle (explicitly cutting acute corners by orthogonal bevel planes to guarantee distance $\le \epsilon$) and avoids explicit union via implicit exact containment queries. | *Topological Offsets* guarantees watertight, manifold, intersection-free output on thin parts and non-manifold inputs, but does not guarantee exact miter distance `d` (best-effort inflation) and changes semantics. *Fast-Envelope*'s acute-vertex bevel cut (Proposition 3.1) cleanly bounds distance on arbitrarily acute triangles/blades. | *Topological Offsets* is a different semantic contract (approximate non-mitered cage). *Fast-Envelope*'s **explicit acute-corner bevel cutting** directly informs clean distance-bounded corner/rim construction (R3). |

### Key Takeaways from the Literature
1. **Why naive union-of-prisms blows up (R1):** Every exact arrangement paper (Campen & Kobbelt 2010; Trettner et al. 2022 EMBER; Cao et al. 2024/2026) stresses that **most generated offset faces lie strictly inside the final volume** (`91–99%` in our measurements) and must be culled or spatially localized *before* exact 3D arrangement triangulation — otherwise local overlap degree $k$ produces $\Theta(k^3)$ dead arrangement pieces.
2. **Why double-precision polyhedron assembly cracks (R2):** Building adjacent polyhedra independently in floating-point (`double`) guarantees 1-ULP mismatches along shared walls, caps, and subdivided creases. Robust systems either (a) represent polyhedra by **exact shared planes / shared indexed vertices** (EMBER, Cao et al., [MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md) §4), (b) merge collinear crease segments into a single continuous element before clipping so no artificial interior caps exist, or (c) guarantee bit-identical shared walls by construction.
3. **Why tips and thin blades need dedicated geometry (R3):** Strictly-pointed 3D normal cones fail on near-antiparallel blades (`|n1 + n2| -> 0`) and acute knife edges; both *Fast-Envelope* (2020) and Cao et al. (2024/2026) explicitly construct **in-plane supporting bevel/rim cuts** (or multi-point vertex offsets) rather than relying on a single 3D normal-cone average.

---

## 5. Root Causes Ranked by Issue Coverage

| Rank | Root Cause | Issues & Nightly Failures Explained | Count | Primary Symptom |
|---:|---|---|---:|---|
| **1** | **R2: Independent double-precision polyhedron assembly with seam/diagonal/clip asymmetry** | `#2363` (Causes 1, 2, 4 — 4/7 failing chains: `1013602`, `1013621`, `1013644`, `1013652`), `#2355` (`#2368`), `#2213`, `#2214`, `#2299` (off-plane notches) | **5 issues (7 distinct bugs)** | `0*d` distance failures, `OpenInput`, `RoundingNotClean` from 1-ULP membranes, off-plane notch facets |
| **2** | **R4: Scale mismatch (`diag` vs `d`) and rounding-defect density in `MeshRoundingRepair`** | `#2145` (`14–16×` retry penalty on `BoxSmall(1e-6)`, `RotBoxSmall(1e-6)` degenerate failure), `#2355` (`1013233` zip-strip `#2373`), `#2363` (Cause 4 `RoundingNotClean`), `#2114` (`49–51%` = `7.3–7.9 s` in rounding; `46%` = `10.9 s` on `CubeSphere(ev=16) Outward`), `#2345` (`SafeRounding` id-order sensitivity) | **5 issues (3 primary + 2 secondary)** | `RoundingNotClean` refusals on small offsets or thin membranes; ~50% of dense `Outward` runtime in rounding |
| **3** | **R1: Unpartitioned overlapping polyhedra dumped into one monolithic exact arrangement** | `#1806` (`FlangedCone`, `BoredCone` cubic tip blow-up), `#2040` (`CubeSphere` `Inward`), `#2299` (`DoubleSided` closed shells + open `WaveSheet(24x24)` `30.0 s` cliff), `#2114` (`SeededSolid` `ML=1.5` arrangement + rounding density) | **4 issues (+ open-sheet cliff)** | `O(n^3)` / `O(F·k^2)` arrangement piece blow-up (`355–931` pcs/input tri, `91–99%` dead interior pieces), >20 s timeouts |
| **4** | **R3: Strictly-pointed normal-cone (`hasBackStop`) dichotomy & coplanar-patch tilt on thin blades / knife edges** | `#2062` (`ThinBlade` `t <= 1e-6`), `#2363` (3/7 failing chains: `1013515`, `1013578` Cause 3 knife-edge + `1013682` `ThinBladeRefusal`), `#2213` (shared `!hasBackStop` path), `#2214` (`N2214_cyl5_44` `ThinBladeRefusal` post-`#2330`) | **4 issues (4/8 failed nightly seeds)** | `0.50–0.58*d` knife-edge notches; `ThinBladeRefusal` on thin CAD / remeshed features |
| **5** | **R5: Post-boolean `CoplanarSimplifier` fragility & binary rollback** | `#2345` (`N2345_sph3_16` `4.7×` rollback to `19,108` tris; `CubeSphere(ev=16) Outward` rollback to `114,920` tris; `#2416` fixes rollback) | **1 issue** | All-or-nothing rollback & triangle-count instability across sub-ULP shifts / frames |

---

## 6. Alternatives per Root Cause

### R2 — Independent Double-Precision Polyhedron Assembly (Rank 1: 5 issues, 7 bugs)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R2-A: Patch-level crease merging + canonical triangulation** | Fix `CreateExtrudedPrism` `capA` diagonal (`0`-fan), merge collinear convex crease chains `v_0--v_1--...--v_k` between the same two coplanar patches into **one** continuous multi-segment wedge tube (eliminating interior caps and double-split membranes while keeping per-segment `append_canonical_quad` side walls bit-identical to face prisms), and clip only at the true crease endpoints `v_0, v_k`. | **M** (~250–400 LOC) | **Low–Med** (local to wedge emission; must preserve 2-chain wall cancellation and non-manifold edges) | **Yes** on subdivided creases (fixes failing chains cleanly; unchanged on unsubdivided meshes). |
| **R2-B: Exact indexed plane/vertex cache for all offset polyhedra** | Compute every polyhedron vertex once in exact arithmetic (`ExactPoint3` / plane-triple cache keyed by sorted plane IDs) and triangulate every shared wall/cap by a vertex-ID-only rule ([MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md) §4), so adjacent prisms/wedges/corners share bit-identical walls by construction before rounding to `double`. | **L** (~1,000+ LOC, tier L exact code) | **High** (degenerate concurrency of >3 planes, 2^k invariance, exact-code review + bounds proofs) | **Yes** across all inputs (new exact vertex rounding & wall triangulation). |
| **R2-C: Pointwise patching of individual `ConvexPolyhedron` bugs** | Fix `capA` diagonal (PR A), propagate endpoint `clipPlanes` across collinear wedges (PR B), merge near-coincident splits separately. | **S–M** (3 PRs) | **Med** (propagating `clipPlanes` still suffers 0.5-ULP `Clip` asymmetry on reversed edges; leaves double-split membranes fragile) | **Yes** on subdivided creases. |

**Recommendation for R2:** **R2-A** (merged multi-segment crease tubes + `capA` `0`-fan) directly eliminates Causes 1, 2, AND 4 by removing interior crease caps altogether while keeping `append_canonical_quad` bit-exact with face prisms — achieving R2-B's seam cleanliness on creases at a fraction of the cost and risk.

---

### R4 — Rounding Scale Mismatch (`diag` vs `d`) & Rounding Cost (Rank 2: 5 issues)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R4-A: Make `MeshRoundingRepair` degeneracy threshold scale-aware up front + clean small-`d` post-simplify check** | Instead of running the entire offset twice when `d < 1e-4 * diag` (`#2145`, `14–16×` penalty on `BoxSmall(1e-6)`), select the `d`-aware `RoundingDegenerateArea` before the boolean (or only in `MeshRoundingRepair`), and run `CoplanarSimplifier` *before* the final `1e-12 * diag^2` degenerate-area gate so `d`-wide strips merge into full-face polygons cleanly in one pass (fixing `RotBoxSmall(1e-6)` too). | **S–M** (~100–200 LOC) | **Low–Med** (must verify normal-`d` outputs remain bit-identical; preserves strict `NotCleanReason == ""` contract on final returned mesh) | **Only for `d < 1e-4 * diag`** (identical for all normal `d`; eliminates `14–16×` retry cost). |
| **R4-B: Reduce input defect density entering `MeshRoundingRepair` via R1 + R2** | Most rounding failures (`#2355`, `#2363` Cause 4) and rounding time (`N2114_1030101`/`1030113` `7.3–7.9 s`, `CubeSphere(ev=16) Outward` `10.9 s`) are **downstream symptoms** of 1-ULP membranes (R2) and dense overlap seams (R1). Fixing R2 + R1 removes the pathological sliver clusters before `MeshRoundingRepair` ever sees them. | **0 extra** (paid by R1 + R2) | **Low** | Same as R1 + R2. |
| **R4-C: Adopt `ExactMeshPartition` / [ROUNDING_BUDGET_LEVERS_2026-12.md](../research/ROUNDING_BUDGET_LEVERS_2026-12.md) cluster rounding** | Leverage the exact-kernel rounding improvements (witness ordering, cluster joint moves, parallel exact pair tests) once they land in `MeshRoundingRepair`. | **0 in `MeshMiteredOffset`** (shared kernel work) | **Low** | **No** (same clean solid contract). |

**Recommendation for R4:** Do **R4-B** first (eliminate self-inflicted sliver membranes via R2 and dense overlaps via R1), then **R4-A** if small-offset (`d < 1e-4 * diag`) workflows (e.g. `ToleranceBandBoolean`) need single-pass speed and lower `d/diag` floors.

---

### R1 — Monolithic Arrangement of Overlapping Polyhedra (Rank 3: 4 issues + open-sheet cliff)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R1-A: Conservative pre-arrangement occlusion / interior-face culling (Cao §3.3 / Campen & Kobbelt 2010)** | Before `ExactMeshBoolean`, discard (or spatially defer) prism/wedge/corner triangles provably strictly inside the union of other offset polyhedra (or strictly outside `workMesh` for `Inward`) using exact/interval conservative containment checks against a BVH of convex offset polyhedra (plus hole-boundary recovery if an optimistic pass is used, or strictly sound 100% conservative culling with zero holes). | **M–L** (~400–700 LOC) | **Med** (soundness proof required: must NEVER cull a triangle that contributes to winding boundary; works uniformly across `Outward`, `Inward`, `DoubleSided`, **open sheets** like `WaveSheet(24x24)`, tips `FlangedCone`/`BoredCone`, `CubeSphere`, and `SeededSolid`) | **No** (exact same geometric solid; only interior dead faces dropped — output triangulation may differ slightly unless exact 2-chain invariant is preserved). |
| **R1-B: Bisector-trimmed prisms + exact shared-wall 2-chain cancellation ([MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md) + `#2424` generalized to `Inward`/`Outward`)** | Trim adjacent face prisms along convex-edge bisector planes (`Inward`) / reflex-edge bisector planes (`Outward`) / both (`DoubleSided`), sharing bit-identical triangulated bisector walls so `CancelExactOppositeTriangles` eliminates internal walls *before* the boolean. On sharp tips (`FlangedCone`/`BoredCone`), also clip inward prisms by opposing cone planes (or nearest-plane bisectors in the star/tip neighborhood). | **L** (~800–1,200 LOC) | **High** (non-convex proof obligation: nearest-plane bisector is exact only locally; `#2424` helps smooth **closed** shells but **does not apply to open sheets** like `WaveSheet(24x24)` (`30.0 s`, `795k` pcs); tip `BoredCone` needs non-adjacent opposing-face cuts too) | **Yes** (different boundary triangulation and removes off-plane notch facets on smooth closed shells, as measured on `#2424`). |
| **R1-C: Spatial domain decomposition / hierarchical exact union (EMBER / Cao §3.5)** | Partition space via adaptive octree / BVH tiles; run exact arrangement independently per tile only on polyhedra overlapping that tile, skipping tiles completely inside a single prism/solid (winding >= 1 everywhere) or completely outside; stitch shared tile-boundary exact vertices without intermediate rounding. | **L+** (~1,500+ LOC in `ExactMeshBoolean` / `ExactMeshArrangement`, tier L) | **High** (major exact-kernel architecture change; cross-tile stitching must remain exact to avoid `#1806` intermediate-rounding cracks) | **No** (exact same geometric solid; tile-boundary seams removed by `CoplanarSimplifier`). |

**Recommendation for R1:** Prioritize **R1-A (strictly sound conservative culling of triangles strictly inside another convex offset polyhedron / strictly outside `workMesh` for `Inward`)** as the first general, mode-agnostic lever — it is the only low/medium-risk option that attacks **all four** piece-explosion families simultaneously (`FlangedCone`/`BoredCone` tips, `CubeSphere` smooth shells, `SeededSolid` `ML=1.5`, AND open `WaveSheet(24x24)` `DoubleSided`). Re-evaluate **R1-B (`#2424` bisector caps)** only after measuring WP4 on the Section 3 corpus, since `#2424` is closed-shell only. Keep **R1-C** (spatial tile decomposition in `ExactMeshArrangement`) as a library-wide exact-kernel initiative (`#2040` / `#2409` / `#1047`).

---

### R3 — Thin Blades & Acute Knife Edges (`hasBackStop` Dichotomy) (Rank 4: 4 issues)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R3-A: Unified sheet-rim corner construction for near-antiparallel pairs (`#2062` + `#2363` Cause 3)** | In `emit_vertex_corner_clipped`, detect near-antiparallel normal pairs (`|n_a + n_b| <= NearRazorSumLength`, e.g. `1e-3`): force `hasBackStop = false`, compute the in-plane rim supporting bisector `uRim` from rim/bevel normals (verified convex against incident edges), apply in-plane back-stop `-uRim . p <= backStopRhs` and in-plane bevel cap `+uRim . p <= MiterLimit` *before* `boundLimit`, and relax incident `edgePlanes` for valid in-plane rim apices (fixing `#2363` Cause 3 simultaneously!). Guard `canonicalize_coplanar_normals` from merging faces across a near-antiparallel crease. | **M** (~150–250 LOC) | **Low–Med** (isolated to near-antiparallel / `!hasBackStop` knife vertices; ordinary corners stay bit-identical) | **Only on thin blades / knife edges** (previously failed with `ThinBladeRefusal` on `#2062`, `N2363_1013682`, `N2214_cyl5_44`, or `0.5*d` notch on `1013515`/`1013578`; now succeed cleanly). |
| **R3-B: Keep `ThinBladeRefusal` for `t <= 1e-6`, fix only `#2363` Cause 3 (`!hasBackStop` apex relaxation)** | Relax `edgePlanes` on `!hasBackStop` corners when a bounded outer apex (satisfying `n_i . p <= 1 + eps` for all incident face planes and `|p| <= MiterLimit * sqrt(3)`) lies beyond `rhs = 0.02`, while keeping `#2062`'s documented refusal for sub-`1e-5` blades. | **S** (~40–80 LOC) | **Low** (narrow change; must ensure saddle corners cannot protrude past neighboring walls) | **Only on failing knife-edge corners** (`1013515`, `1013578`); `#2062`, `1013682`, and `N2214_cyl5_44` stay refused. |
| **R3-C: Replace `emit_vertex_corner_clipped` with Cao et al. multi-point vertex offset + convex hull** | At saddle / razor vertices, split the vertex umbrella into convex sub-clusters, solve per-cluster offset points via constrained QP, and emit their convex hull. | **L** (~600+ LOC) | **High** (changes bevel/miter semantics on every non-convex corner; hard to guarantee `<= MiterLimit * sqrt(3) * d` and `2^k` bit-identity) | **Yes** across non-convex/saddle meshes. |

**Recommendation for R3:** **R3-A** (unified sheet-rim corner construction) cleanly solves **both** `#2062` (including nightly `N2363_1013682` and `N2214_cyl5_44`) AND `#2363` Cause 3 (`N2363_1013515`, `N2363_1013578`) with one geometric model and keeps all non-razor corners bit-identical.

---

### R5 — Cleanup Stability & Binary Rollback (Rank 5: 1 issue)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R5-A: Ship `#2416` bounded targeted lock-and-retry** | Complete merge of `#2416` (head `8ad8c744`, coordinator N1/N2 addressed) so localized self-intersections lock only their 1-ring instead of rolling back the whole mesh (`N2345_sph3_16` `19,108 -> ~4,100` tris; `CubeSphere(ev=16) Outward` avoids `114,920`-tri rollback). | **S** (already implemented in `#2416`) | **Low** | Only on previously-reverting meshes (`4.7×` swing eliminated; `320/324` ordinary inputs bit-identical). |
| **R5-B: Exact-plane provenance pass-through from Stage 1/2 to Stage 4** | Carry the exact source plane ID (`inputFaceId` or `bevelPlaneId`) through `ExactMeshBoolean` onto output triangles so `CoplanarSimplifier` groups triangles by **exact plane ID** instead of double-precision normal/distance tolerances (`planTol`, `lineTol`). | **M–L** (~300–500 LOC across `ExactMeshBoolean` provenance + `CoplanarSimplifier`) | **Med** (eliminates tolerance-driven patch-merge flips completely, but requires `ExactMeshBoolean` provenance tracking for `MeshMiteredOffset` and still needs self-intersection locking after rounding) | **Yes** (cleaner, frame-invariant planar patches). |

**Recommendation for R5:** Ship **R5-A (`#2416`)** now; consider **R5-B** only if exact-plane provenance is also needed by downstream consumers (e.g. `ExactMeshPartition` / CAD B-Rep export).

---

## 7. Ordered Work Packages

After `#2373` (merged in `54e2fe16`) and `#2416` (pushed at `8ad8c744`, awaiting merge), work should proceed in strict architectural order — fixing Stage-1 construction soundness first so later performance and rounding work does not build on top of broken seams:

| Order | Work Package | Root Cause | Issues Addressed | Dependencies & Gate |
|---:|---|---|---|---|
| **WP1** | **Merge `#2416`** (targeted lock-and-retry in `CoplanarSimplifier`, head `8ad8c744`) | R5 | `#2345` (`N2345_sph3_16` rollback & `CubeSphere(ev=16) Outward` `114,920`-tri rollback) | Ready for `full-ci` & merge. |
| **WP2** | **Crease-tube wedge construction + `capA` canonical diagonal** (R2-A) | R2 | `#2363` Causes 1, 2, 4 (4/7 failing nightly chains: `1013602`, `1013621`, `1013644`, `1013652`; eliminates double-split membranes) | Standalone, zero exact-kernel changes; gate: all 4 R2 `#2363` chains + minimal `SubdivHipRoof`/`DoubleSplitHipRoof` reproducers pass cleanly (failing on base), unsubdivided ordinary outputs bit-identical. |
| **WP3** | **Unified sheet-rim & knife-edge corner construction** (R3-A) | R3 | `#2062` + `#2363` Cause 3 & thin-blade chains (remaining 3/7 `#2363` chains `1013515`, `1013578`, `1013682` + `N2214_cyl5_44`) | Independent of WP2 (both touch Stage 1); gate: `ThinBlade(1e-6..1e-11)` + `KnifeEdgeBlade` + all 4 nightly seeds pass cleanly; non-razor outputs bit-identical. Together WP2+WP3 close **all 8** `#2363` chains and `#2062`. |
| **WP4** | **Conservative pre-arrangement occlusion / interior-face culling** (R1-A, spike first) | R1 (+ R4-B) | `#1806` (`FlangedCone`, `BoredCone`), `#2040` (`CubeSphere`), `#2299` (closed shells + open `WaveSheet(24x24)` `30.0 s` cliff), `#2114` (`SeededSolid`) | **Spike & measure on the Section 3 fixed corpus first** before library PR: must cut `FlangedCone(32)` / `BoredCone(32)` / `CubeSphere(16)` / `WaveSheet(24x24)` pieces by >= 5× and bring `DoubleSided` shells + open `WaveSheet(24x24)` + `CubeSphere(16) Outward` under 20 s without changing exact solids. |
| **WP5** | **Re-evaluate `#2424` (bisector caps for smooth closed `DoubleSided` / `Inward`)** (R1-B) | R1, R2 | `#2299` (closed smooth shells only, if WP4 alone does not bring `DoubleSided` spheres/tori well under budget or eliminate off-plane notches) | Decide only after WP4 corpus measurements (remember `#2424` does not help open sheets like `WaveSheet`); if taken up, finish `#2424`'s 3 coordinator test findings (N1–N3). |
| **WP6** | **Single-pass small-offset rounding + post-simplify cleanliness** (R4-A) | R4 | `#2145` (`14–16×` retry penalty on `BoxSmall(1e-6)` & `RotBoxSmall(1e-6)` degenerate failure) | Low priority until `ToleranceBandBoolean` needs `d < 1e-5 * diag` faster; benefits automatically from WP2 + WP4. |
| **WP7** | **Exact-plane provenance for `CoplanarSimplifier` & spatial tiling in `ExactMeshArrangement`** (R5-B, R1-C) | R5, R1 | `#2345` (id-order sensitivity), `#2040` (`ev=32`), `#2409` / `#1047` | Cross-cutting exact-kernel track; coordinate with exact-boolean roadmap rather than building inside `MeshMiteredOffset`. |
