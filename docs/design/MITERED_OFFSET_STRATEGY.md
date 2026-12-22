# `MeshMiteredOffset` Strategy & Architectural Review

Status: design note only — **no library code** (`docs` PR, `coordinator-review`).  
Baseline: `origin/master` `54e2fe16` (corpus measurements) / `6c57b33b` (code references after `#2416` merged; `#2424` and `#2363` fixes paused pending Steps 0–2).  
Revised after independent second-model cross-check on `#2459`.

---

## 1. Architecture & Pipeline Stages

`gs.MeshMiteredOffset` ([`mesh_ops/MeshMiteredOffset.cs`](../../mesh_ops/MeshMiteredOffset.cs), ~4,926 lines) computes exact feature-preserving mitered/beveled offsets (`Outward`, `Inward`) of closed solids and symmetric double-sided thickenings (`DoubleSided`) of open sheets or closed shells. Unlike `gs.MeshOffset` (dual contouring of a signed distance field on a grid, see [MESH_OFFSET.md](MESH_OFFSET.md)), `MeshMiteredOffset` follows the explicit polyhedral union paradigm of Cao et al. (2024/2026): build local convex offset polyhedra per mesh element, unite/subtract them with an exact arrangement/winding boolean, round cleanly to IEEE-754 doubles, simplify redundant coplanar subdivisions, and verify/repair world-coordinate cleanliness.

Every call flows through six stages (plus a convex-only fast path for `Inward` that bypasses stages 2–4):

| Stage | Code in `MeshMiteredOffset.cs` (`6c57b33b`) | What it does | Failure modes produced here |
|---|---|---|---|
| **0. Frame & validation** | `Compute` (`L252–279`), `compute_once` (`L280–410`, `L530–660`), `canonicalize_coplanar_normals` | Per-axis Sterbenz-exact (`TwoDiff`) origin shift + `2^k` scaling (`#2214`); exact position weld; sliver/zero-volume rejection; coplanar patch normal averaging (`CoplanarDotThreshold = 1 - 1e-10`, ~`1.4e-5 rad`). On convex `Inward`, `try_convex_inset` (`#2022`) intersects shifted half-spaces directly. | `InvalidInput`, `NotClosed`, `InsideOut`; coplanar patch averaging can tilt normals on near-antiparallel blades (`#2062`). |
| **1. Construction** | Face prisms (`L705–725`, `append_prism` `L2658`), `emit_edge_wedge` (`L730–814`, `L2683–2889`), `emit_vertex_corner_clipped` (`L818–846`, `L2896–3148`), `ConvexPolyhedron` (`L3239–3572`) | Emits per-face prisms, per-convex-edge miter/bevel wedges (optionally clipped by endpoint planes via `CreateExtrudedPrism` + `Clip`), and per-umbrella clipped corner polyhedra in local double coordinates. `CancelExactOppositeTriangles` (`#2296`) removes bit-identical opposite triangle pairs before the boolean. | Piece explosion from unpartitioned overlapping prisms, deliberate overlap slabs, and high-face corners (`#1806`, `#2040`, `#2299`, `#2464`); per-primitive double-precision vertex drift, `capA` diagonal mismatch, endpoint over-clipping (`#2363` Causes 1, 2, 4; `#2355`; `#2213`); `!hasBackStop` / spurious `dualCone` axis on thin blades and knife edges (`#2062`, `#2363` Cause 3). |
| **2. Union (exact boolean)** | `ExactMeshBoolean` (`L880–1044`): arrangement intersections, triangulation, cell-graph classification (`#2040`), mesh assembly | Computes exact arrangement of `workMesh` and `combined` (single-mesh 2-cycle for clean `Outward`; `Difference(workMesh, combined)` for `Inward`; single-mesh `Union` for `DoubleSided`) and extracts boundary via generalized winding numbers. | Superlinear / cubic arrangement triangulation & classification (`#1806`, `#2040`, `#2299`, `#2114`, `#2464`); `BudgetExceeded` at `MaxPieces`; `OpenInput` if Stage 1 emits a non-closed polyhedron (`#2355` / `#2368`). |
| **3. Rounding & verification** | `MeshRoundingRepair` inside `ExactMeshBoolean` (`StrictRounding = SafeRounding`, `RoundingMaxDisplacement <= min(1e-5, 0.05*d/diag)`), small-offset retry (`#2145`), `verify_result_distances` (`L1523–1593`) | Rounds exact arrangement vertices to doubles without crossing or degenerate triangles, then verifies result vertices lie within `[0.90*d, 1.05*sqrt(3)*M*d]` and `NotCleanReason == ""`. | Downstream symptoms: `RoundingNotClean` when thin membranes / dense overlap seams (R1/R2) overload repair (`#2355`, `#2363`, `#2114`) or on small offsets (`d^2/2 < 1e-12*diag^2`, `#2145`); `Failed` (`< 0.9*d`) when Stage 1 left a notch or membrane. *(Note: the `[0.90*d, ...]` vertex band alone lets a `0.9–1.0*d` notch pass undetected — motivating the Step 0 oracle.)* |
| **4. Cleanup** | `try_simplify_coplanar_faces` & `CoplanarSimplifier` (`L3643–4924`, `#2178`, `#2416`) | Flood-fills flat offset patches, removes interior and straight-crease vertices using exact 2D `Orient2d`/`InCircle`, verifies closedness, volume, distances, and `NotCleanReason`, and locks offending 1-rings for up to 2 bounded retries (`#2416`) before reverting. | Pre-`#2416` sub-ULP binary rollback (`#2345`, 4.7× triangle swing, and `CubeSphere(ev=16) Outward` rollback to `114,920` tris); `SafeRounding` id-order sensitivity. |
| **5. World-coordinate verification & repair** | `compute_once` (`L412–523`), `extreme_world_shift` (`L1633`), `has_new_false_contact` | When `origin == 0`, verifies `NotCleanReason` in normalized work coordinates before exact `ScaleB` unscaling (`L417–434`). When `origin != 0` (e.g. UTM), records pre-unscale point IDs (`build_point_ids`), unscales, checks for newly snapped false contacts or `NotCleanReason` on an exponent-shifted copy (`extreme_world_shift`), runs a world-coordinate `MeshRoundingRepair` (`SharedPositionsTouch = true`, `MaxDisplacement <= min(1e-5, 0.05*dCheck/checkDiag)`, `PointIdF`), and re-verifies distances in normalized work coordinates (`L508–515`). | World-space false-contact snaps or degeneracies introduced by UTM unscaling; `Failed` if world-coordinate rounding repair cannot clear defects within `worldMaxDisp` or if post-repair vertices violate the distance band; `Empty` if `Inward` repair collapses all triangles (`L495`). |

---

## 2. Issue & Nightly Failure Inventory

All open `MeshMiteredOffset` issues, recently closed `MeshMiteredOffset` issues that constrain the design, the new 20-s-rule issue `#2464`, and all 15 nightly seeds (`#2363`, `#2355`, `#2345`, `#2213`, `#2214`, `#2114`) are catalogued below. (Sister class `MeshOffset` has one unrelated open issue `#2191` on acute-edge closing grid refinement; upstream exact-kernel issues `#2257`, `#2230`, and `#1630` affect Stage 2/3 broadly and are noted where relevant.)

### 2.1 Issue Catalogue

| Issue | State (2026-12-09) | Primary Stage | Root Cause(s) | Minimal Reproducer | Shared Root Cause ID |
|---|---|---|---|---|---|
| **#1806** | Open (convex fast path `#2022` merged; Option C `#2428` closed) | Construction -> Union | Unpartitioned inward face prisms cross the axis at any sharp tip where `d > r_tip`, creating `O(n)` mutual prism overlap (`k_loc = n`) and cubic piece growth (`11.9k -> 60.2k -> 178.8k -> >40 s` timeout at `n=8..32`). Convex fast path skips the arrangement on convex cones (`7 ms` at `n=32`), but any non-convexity (`FlangedCone`, `BoredCone`, `SteppedPin`) falls back to the cubic general path. | `FlangedCone(24/32)` or `BoredCone(24/32)`, `Inward`, `d = 0.05` (`19.7–22.8 s` at 24; `>40 s` timeout at 32) | **R1** |
| **#2040** | Closed (`#2046` cell graph + [MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md)) | Construction -> Union | `Sphere3Generator_NormalizedCube` has shallow reflex diagonals, rejecting `try_convex_inset`. Unpartitioned inward prisms overlap in lenses across every convex edge (`17.7k -> 156k -> 448k -> 913k` pieces for `ev = 4, 8, 12, 16`; `98.7%` dead interior pieces measured on `CubeSphere Inward`). | `CubeSphere(ev=16)`, `Inward`, `d = 0.1` (`18.2 s`, `913k` pieces) | **R1** |
| **#2299** | Open (`#2424` paused) | Construction -> Union | `DoubleSided` emits both `+n` and `-n` prisms plus wedges and corners without bisector trimming or construction-time pruning; overlapping prisms/slabs on both sides generate `~2–4×` the pieces of `Inward` (`915k` pcs / `25.3 s` at `ev=12`, `1.81M` pcs / `>35.8 s` timeout at `ev=16`), and per-primitive double-precision seam mismatches leave off-plane notch facets (`3.3e-6–2.7e-4` area). | `CubeSphere(ev=12/16)` (`d=0.02`), `DoubleSided` | **R1**, **R2** |
| **#2464** | Open (new 20-s-rule issue from corpus) | Construction -> Union | Open procedural `WaveSheet(24x24)` (`1,152` input triangles) in `DoubleSided` mode creates `795,024` pieces and takes `30.0 s` on 2 vCPUs (above the 20 s rule). Whether `#2424` (which excludes only open rims, not interior vertices) accelerates `WaveSheet(24x24)` is **to be measured** in Step 2 alongside primitive-pair piece provenance. | Open `WaveSheet(24x24)`, `DoubleSided`, `d = 0.05` (`795k` pcs, `30.0 s`) | **R1** |
| **#2114** | Closed (`#2296` 2-chain cancellation) | Construction -> Union -> Rounding | Dense miter-clamped (`ML=1.5`) overlaps on `SeededSolid` kind 7 took 27–28 s before `#2296`. Exact 2-chain shared-wall cancellation (`15,556` pairs cancelled) brought total time to `15.0–15.3 s` (`463k–464k` pieces); **49–51%** of the remaining runtime (`7.3–7.9 s`) is downstream `MeshRoundingRepair` load on non-cancelled overlap seams. | `SeededSolid(1030101)` / `SeededSolid(1030113)`, `Outward`, `d ≈ 0.045*diag`, `ML = 1.5` (`15.0–15.3 s`) | **R1** *(symptom: R4)* |
| **#2062** | Solved by the joins of [MITERED_BLADE_JOINS.md](MITERED_BLADE_JOINS.md) (R3-A), which replace the refusal; the rest of this row is the state before | Construction | On thin blades (`t <= 1e-6`), `dualCone` finds a spurious strict axis `nAvg` aligned with the `1e-5`-rad coplanar-patch tilt (`n_0 + n_1`) and clips `W(a, c)`'s end-cap at `0.2373*d`; at `t = 1e-9`, `hasBackStop` flips to `false` and the un-clamped corner apex exceeds `boundLimit = 8.0`, dropping the corner and leaving a `0*d` notch. Currently refused via `ThinBladeRefusal` (also triggered on nightly `N2214_cyl5_44` and `N2363_1013682`). | 4-vertex `ThinBlade(t=1e-6)` / `(t=1e-8)`, `Outward`, `d = 0.05` (`ThinBladeRefusal`) | **R3** |
| **#2363** (Cause 1) | Open (split paused; `capA` fix is Step 1) | Construction | `ConvexPolyhedron.CreateExtrudedPrism` starts `capA` at vertex `k-1` (`[k-1..0]`) while unclipped `emit_edge_wedge` and `capB` fan from vertex `0`. When one wedge on a subdivided convex crease is clipped and its neighbor is unclipped, their shared interior cap uses **crossing fan diagonals**, defeating 2-chain cancellation and creating a 1-ULP crease membrane (`0*d` vertex). | 7-vertex `MakeSubdividedHipRoof`, `Outward`, `d = 0.4` (also nightly `N2363_1013621`) | **R2** |
| **#2363** (Cause 2) | Open (split paused) | Construction | When a subdivided straight convex crease `A--M--B` has an endpoint plane at `B` that clips wedge `W(M, B)` so far back that it slices across the interior cap at `M`, the adjacent wedge `W(A, M)` is not clipped by `B`'s plane, leaving an uncovered wedge-cap step / air crack at `M` (`0*d` or `RoundingNotClean`). | `MakeSubdividedHipRoof(1.46)`, `Outward` (also nightly `N2363_1013602`, `N2363_1013644`, `N2363_1013652`) | **R2** |
| **#2363** (Cause 3) | Open (split paused) | Construction | Acute knife-edge blade where two antiparallel faces meet a perpendicular cap face: `hasBackStop == false` skips Step 3 edge-plane relaxation in `emit_vertex_corner_clipped`, so the incident edge half-space (`rhs = 0.02`) truncates the valid miter apex and leaves a `0.50–0.58*d` notch. | `MakeKnifeEdgeBlade(0.45, 1e-8)`, `Outward` (also nightly `N2363_1013515`, `N2363_1013578`) | **R3** |
| **#2363** (Cause 4) | Open (split paused) | Construction -> Rounding | Two crease splits `M1, M2` separated by `5e-10..1e-8` (from `NearDegenerateExactBoolean` / `SolidBoolean`) create two independently computed clipped wedges whose opposite-normal caps sit `~1e-9` apart, producing degenerate sliver triangles that exceed `RoundingMaxDisplacement` (`RoundingNotClean`). | `MakeDoubleSplitHipRoof(1.46, 5e-10)`, `Outward` (also nightly `N2363_1013602`, `N2363_1013644`, `N2363_1013652`) | **R2** *(symptom: R4)* |
| **#2355** | Fixed on `54e2fe16` (`#2368` + `#2373` merged) | Construction (`#2368`) & Rounding (`#2373`) | Two separate bugs: (1) `ConvexPolyhedron.EmitScaled` dropped a face triangle when a fan diagonal existed in `DMesh3` (`OpenInput` on `1013515` full chain, fixed in `#2368`); (2) `MeshRoundingRepair` `zip_strip` left a 1-triangle degenerate carry (`RoundingNotClean` on `1013233`, fixed in `#2373`). | Nightly `N2355_1013233` (now `CLEAN`, `5.78 s`, `3,446` tris) | **R2** *(symptom: R4)* |
| **#2145** | Closed (fallback merged) | Rounding (Stage 3) | `MeshRoundingRepair` uses `DegenerateArea = 1e-12 * diag^2`, whereas `Outward` keeps `d`-wide strips and `d×d` corner facets of area `~d^2/2`. On `BoxSmall(1e-6)` (`416 ms` vs `26 ms`), pass-1 `MeshRoundingRepair` grinds to failure (`rnd = 461 ms`, while `con+uni = 25 ms`) before the fallback triggers with `d`-scaled `DegenerateArea`. `RotBoxSmall(1e-6)` (`degenerate triangles`) lies **below the documented `Distance` limit** for rotated faces (`MeshMiteredOffset.cs` `L1727–1746`), so its refusal is **contract behaviour**. | `BoxSmall(1e-6)` (`416 ms`, pass-1 rounding grind); `RotBoxSmall(1e-6)` (contract refusal) | *(Symptom: R4)* |
| **#2213** | Closed (`#2330` merged) | Construction | `emit_vertex_corner_clipped` zeroed `edgePlanes` overlap (`rhs = 0`) when `!hasBackStop`, putting `C(v)`'s side wall nominally coplanar with `W(e)`'s end-cap in a different local double frame and opening a 1-ULP winding-0 air crack (`0*d` / `0.4974*d`). Fixed by keeping `min(0.02, 0.25*lenNorm)` overlap on `!hasBackStop`. | `N2213_torus9` and `N2213_box1_98` (both now `CLEAN` on `54e2fe16`) | **R2**, **R3** |
| **#2214** | Closed (`#2330` merged) | Frame (Stage 0) -> Construction | Non-exact work-frame origin subtraction (`v - center`) rounded near-coplanar vertices differently by 1 ULP, flipping a clean input's orientation locally into an inside-out work mesh (`InsideOut`). Fixed by per-axis `TwoDiff`-exact origin selection; on `54e2fe16`, the original seed `N2214_cyl5_44` passes Stage 0 and now exposes `ThinBladeRefusal` (R3) in Stage 1. | `N2214_cyl5_44` (`cylinder 5 44 \| Remesh 122460 \| MiteredOffset 10395`) | **R2**, **R3** |
| **#2345** | Mitigated (`#2416` **merged** `2026-12-08`) | Cleanup (Stage 4) & Rounding (Stage 3) | Pre-`#2416`, sub-ULP origin shifts flipped whether 4–8 localized triangles in `CoplanarSimplifier`'s candidate crossed an unlocked `1e-5`-altitude 180° foldback pleat; binary rollback reverted all ~15,000 removed triangles (`19,108` tris, `4.7×` swing on `N2345_sph3_16`, and `114,920` tris on `CubeSphere(ev=16) Outward`). `#2416` adds bounded targeted lock-and-retry; underlying id-order sensitivity of `SafeRounding` remains open. | `N2345_sph3_16` (`rev=True` on `54e2fe16`), `CubeSphere(ev=16) Outward`, fast `PortableRotatedSphere10x6` | **R5** *(symptom: R4)* |

### 2.2 Nightly Seeds on `origin/master` `54e2fe16` (Post-`#2373`, Pre-`#2416`)

Every nightly chain from `#2355`, `#2363`, `#2345`, `#2213`, `#2214`, and `#2114` was executed directly on unmodified `origin/master` (`54e2fe16`, Release, `.NET 10`, 2-vCPU Linux VM). **9 of 15 seeds** failed or triggered full cleanup rollback on `54e2fe16` (8 `Failed` + 1 `CLEAN` with `rev=True`, now mitigated by `#2416`; **7 of 8** `#2363` shrunk chains still fail):

| Seed | Chain / Generator | Mode | `inT` | `d` | `ML` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rev`) | Status on `54e2fe16` | Stage & Shared Cause |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `N2355_1013233` | `torus 7 46 \| ExactBoolean 655243 \| MiteredOffset 634695 \| AlphaWrap 54621 \| SimilarityTransform 106747 \| MiteredOffset 276749` | Outward | 452 | 0.0455 | 5.0 | 111,404 | 5,784 | 2,686 | 1,844 | 1,254 | 3,446 (`F`) | **CLEAN** (fixed by `#2373`) | Rounding (`zip_strip` symptom R4) |
| `N2363_1013515` | `box 1 0 \| NearDegenerateSolidBoolean 270980 \| MiteredOffset 648892` | Outward | 68 | 0.0505 | 3.4 | 6,122 | 191 | 151 | 40 | 0 | 0 (`F`) | **Failed** (`0.5077*d < 0.9*d`) | Construction (**R3** Cause 3) |
| `N2363_1013544` | `patch 3 0 \| AlphaWrap 499922 \| Remesh 452541 \| MiteredOffset 168574` | Outward | 416 | 0.0370 | 4.9 | 116,568 | 4,097 | 3,027 | 821 | 249 | 3,510 (`F`) | **CLEAN** (shrunk chain passes) | — |
| `N2363_1013578` | `box 1 0 \| NearDegenerateExactBoolean 764817 \| Reduce 671390 \| MiteredOffset 664888` | Outward | 46 | 0.0268 | 3.5 | 7,840 | 308 | 223 | 85 | 0 | 0 (`F`) | **Failed** (`0.5793*d < 0.9*d`) | Construction (**R3** Cause 3) |
| `N2363_1013602` | `sphere 3 0 \| ExactBoolean 250943 \| NearDegenerateExactBoolean 659891 \| MiteredOffset 615362` | Outward | 250 | 0.0299 | 3.2 | 10,090 | 790 | 364 | 426 | 0 | 0 (`F`) | **Failed** (`RoundingNotClean`) | Construction -> Rounding (**R2** Causes 2+4; symptom R4) |
| `N2363_1013621` | `profile 6 0 \| SimilarityTransform 130047 \| SimilarityTransform 23952 \| SolidBoolean 135793 \| MiteredOffset 333235` | Outward | 136 | 0.0195 | 2.1 | 9,350 | 335 | 272 | 63 | 0 | 0 (`F`) | **Failed** (`0*d < 0.9*d`) | Construction (**R2** Cause 1 `capA`) |
| `N2363_1013644` | `sphere 3 0 \| SolidBoolean 83489 \| NearDegenerateExactBoolean 182016 \| MiteredOffset 97525` | Outward | 290 | 0.0311 | 3.7 | 10,978 | 612 | 224 | 388 | 0 | 0 (`F`) | **Failed** (`RoundingNotClean`) | Construction -> Rounding (**R2** Causes 2+4; symptom R4) |
| `N2363_1013652` | `torus 6 0 \| MiteredOffset 818424 \| SolidBoolean 840460 \| MiteredOffset 561331` | Outward | 406 | 0.0797 | 3.2 | 35,370 | 1,409 | 943 | 466 | 0 | 0 (`F`) | **Failed** (`0*d < 0.9*d`) *(was `RoundingNotClean` pre-`#2373`)* | Construction (**R2** Causes 2+4) |
| `N2363_1013682` | `profile 24 31 \| NearDegenerateSolidBoolean 890992 \| ExactBoolean 871365 \| SolidBoolean 934196 \| SimilarityTransform 465782 \| MiteredOffset 791590` | Outward | 480 | 0.0272 | 4.0 | 54,166 | 2,079 | 1,205 | 874 | 0 | 0 (`F`) | **Failed** (`ThinBladeRefusal`) | Construction (**R3** thin blade) |
| `N2345_sph3_16` | `sphere 3 16 \| Remesh 997324 \| MiteredOffset 664940` | Outward | 462 | 0.0784 | 4.5 | 115,950 | 5,707 | 2,016 | 1,529 | 2,162 | 19,108 (**`T`**) | **CLEAN (`rev=True`, 4.7× bloat)** *(fixed by `#2416`, merged)* | Cleanup (**R5**) |
| `N2213_torus9` | `torus 9 0 \| CertifiedRemesh 417218 \| MiteredOffset 894062` | Outward | 84 | 0.0552 | 3.1 | 18,730 | 584 | 295 | 225 | 64 | 910 (`F`) | **CLEAN** (fixed by `#2330`) | Construction (R2, R3) |
| `N2213_box1_98` | `box 1 98 \| Smooth 945148 \| Remesh 444168 \| MiteredOffset 120966` | Outward | 132 | 0.0447 | 3.6 | 24,740 | 757 | 408 | 355 | 0 | 1,192 (`F`) | **CLEAN** (fixed by `#2330`) | Construction (R2, R3) |
| `N2214_cyl5_44` | `cylinder 5 44 \| Remesh 122460 \| MiteredOffset 10395` | Outward | 222 | 0.1100 | 4.2 | 38,930 | 1,186 | 713 | 473 | 0 | 0 (`F`) | **Failed** (`ThinBladeRefusal`) *(post-`#2330` Stage 0 fix)* | Construction (**R3** thin blade) |
| `N2114_1030101` | `MetamorphicGapHelpers.SeededSolid(1030101, false)` | Outward | 2,730 | 0.0986 | 1.5 | 463,896 | 15,035 | 7,020 | 7,303 | 712 | 22,838 (`F`) | **CLEAN** (`48.6%` time in rounding) | Union + Rounding (**R1**; symptom R4) |
| `N2114_1030113` | `MetamorphicGapHelpers.SeededSolid(1030113, false)` | Outward | 2,730 | 0.1050 | 1.5 | 463,048 | 15,347 | 7,101 | 7,901 | 345 | 22,774 (`F`) | **CLEAN** (`51.5%` time in rounding) | Union + Rounding (**R1**; symptom R4) |

*Key interaction observed:* Merging `#2373` cleanly fixed `N2355_1013233`, and on `N2363_1013652` cleared `RoundingNotClean` only to expose an underlying `0*d` Stage-1 crease-cap defect. Similarly, `#2330` cleared `InsideOut` on `N2214_cyl5_44` only to expose Stage-1 `ThinBladeRefusal`. Fixing Stage 3/0 symptoms before Stage 1 construction guarantees whack-a-mole.

---

## 3. Fixed Corpus Measurements (Per Stage & Resolution Scaling)

### 3.1 Methodology, Baseline & Measurement Caveats

- **Binary:** Unmodified `origin/master` `54e2fe16` compiled in `Release` (`net10.0`, 2-vCPU Linux VM, warm JIT on a unit box before timing). No library code was modified.
- **Reliability caveat:** **Piece counts (`poly`, `canc`, `pcs`, `outT`, `rem`, `rev`) are deterministic and reliable.** Wall-clock timings under `~2 s` are single shots on a 2-vCPU VM and should be treated as noisy orders of magnitude rather than precise benchmarks.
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
| `CubeSphere(ev=16)` | Outward | 2,700 | 0.10 | 4.0 | 7,340 | 16,200 | 461,044 | **23,603** | 11,041 | 10,938 | 1,624 | **114,920** (0, **`T`**) | CLEAN **(>20 s + pre-`#2416` rollback)** |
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

#### B. Sharp Tips (`#1806`), Non-Convex CAD Solids & Open Sheets (`#2464`)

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
| `WaveSheet(24x24)` *(open)* | DoubleSided | 1,152 | 0.05 | 4.0 | 4,924 | 7,872 | **795,024** | **30,041** | 25,253 | 4,013 | 775 | 14,982 (17,340, `F`) | CLEAN **(`#2464`, >20 s open-sheet cliff)** |
| `StarPrism(7)` | Outward | 56 | 0.05 | 4.0 | 119 | 280 | 6,184 | 200 | 185 | 54 | 0 | 192 (376, `F`) | CLEAN |
| `StarPrism(7)` | Outward | 56 | 0.05 | 1.5 | 119 | 280 | 7,370 | 249 | 184 | 64 | 1 | 434 (437, `F`) | CLEAN |
| `StarPrism(7)` | Inward | 56 | 0.05 | 4.0 | 63 | 112 | 3,370 | 113 | 101 | 0 | 29 | 108 (2, `F`) | CLEAN |

#### C. Stress Cases: Small Offsets (`#2145`), Thin Blades (`#2062`), Subdivided Crease (`#2363`)

| Case | Mode | `inT` | `d` | `ML` | `poly` | `canc` | `pcs` | `tot` (ms) | `con+uni` | `rnd` | `cln` | `outT` (`rem`, `rev`) | Status |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `BoxSmall(1e-4)` | Outward | 12 | `1.73e-4` | 4.0 | 32 | 72 | 1,328 | 26 | 23 | 5 | 0 | 12 (108, `F`) | CLEAN |
| `BoxSmall(1e-6)` | Outward | 12 | `1.73e-6` | 4.0 | 32 | 72 | 1,328 | **416** | 25 | **461** | 0 | 12 (108, `F`) | CLEAN *(pass-1 rounding repair grind before fallback)* |
| `BoxSmall(1e-8)` | Outward | 12 | `1.73e-8` | 4.0 | 32 | 72 | 1,328 | **368** | 26 | **320** | 22 | 12 (108, `F`) | CLEAN *(pass-1 rounding repair grind before fallback)* |
| `RotBoxSmall(1e-5)` | Outward | 12 | `2.62e-5` | 4.0 | 32 | 72 | 1,364 | 56 | 24 | 26 | 6 | 12 (78, `F`) | CLEAN |
| `RotBoxSmall(1e-6)` | Outward | 12 | `2.62e-6` | 4.0 | 32 | 72 | 1,232 | 405 | 23 | 382 | 0 | 0 (0, `T`) | **Failed** *(contract behaviour: below documented `Distance` limit for rotated faces)* |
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
| `CubeSphere` | Outward | `ev=4 -> 16` | `25.0×` | `32.0×` | `O(F^1.08)` (`171` pcs/tri) | `53.5×` (`23.6 s`) | **50/50 Union (`47%`) + Rounding (`46%`)**, plus pre-`#2416` rollback (`114,920` tris) |
| `CubeSphere` | Inward | `ev=4 -> 16` | `25.0×` | `51.5×` | `O(F^1.22)` (`338` pcs/tri) | `58.0×` (`18.2 s`) | **Union (`98%`)** (`913k` pieces) |
| `CubeSphere` | DoubleSided | `ev=4 -> 16` | `25.0×` | `40.0×` | `O(F^1.15)` (`670` pcs/tri) | **`>38.9×` (>35.8 s timeout)** | **Union** (`1.81M` pieces) |
| `WaveSheet` *(open)* | DoubleSided | `8x8 -> 24x24` | `9.0×` | `10.9×` | `O(F^1.09)` (**`690` pcs/tri**) | **`10.9×` (`30.0 s`)** | **Union (`84%`)** + Rounding (`13%`) |
| `FlangedCone` | Outward | `8 -> 32` | `4.0×` | `3.83×` | `O(F^1.0)` (`79` pcs/tri) | `3.4×` (`0.65 s`) | Union (`59%`) + Rounding (`38%`) |
| `FlangedCone` | Inward | `8 -> 24` (`32`) | `3.0×` (`4.0×`) | **`15.1×`** (`timeout`) | **`O(n^2.5..3)` (`931` pcs/tri at 24)** | **`35.9×` (`19.7 s`; >40 s at 32)** | **Union (`99%`)** (mutual tip prism intersections) |
| `BoredCone` | Inward | `8 -> 24` (`32`) | `3.0×` (`4.0×`) | **`15.9×`** (`timeout`) | **`O(n^2.5..3)` (`874` pcs/tri at 24)** | **`41.9×` (`22.8 s`; >40 s at 32)** | **Union (`99%`)** (mutual tip prism intersections) |

**Three headline empirical takeaways from the fixed corpus:**
1. **Huge per-triangle piece multiplier (`355–931` pieces per input triangle), not just `Inward` tips:** Even without a sharp tip, `WaveSheet(24x24) DoubleSided` (`1,152` tris) creates **`795,024` pieces (`690` pcs/tri, `30.0 s`, `#2464`)** and `CubeSphere(ev=16) DoubleSided` (`2,700` tris) creates **`1,808,212` pieces (`670` pcs/tri, `>35.8 s` timeout)**. Whether `#2424`'s bisector caps (which exclude only open rims, not interior vertices) accelerate open sheets like `WaveSheet(24x24)` is **to be measured** in Step 2 (`#2464`), alongside primitive-pair provenance counters showing which pairs (prism-prism, prism-wedge, corners, deliberate overlap slabs) dominate piece creation.
2. **Sharp non-convex `Inward` tips blow up cubically (`#1806`):** `FlangedCone` and `BoredCone` grow `15–16×` in pieces and `36–42×` in time for a `3×` increase in slices (`n = 8 -> 24`) and time out at `n = 32`, while `ConvexCone(32) Inward` takes `7 ms` (`0` pieces) and `FlangedCone(32) Outward` takes `647 ms`.
3. **Downstream rounding load on dense `Outward` meshes & pass-1 small-`d` grind:** On `CubeSphere(ev=16) Outward` (`10.94 s` / `23.60 s` = `46%`), `N2114_1030101` (`7.30 s` / `15.04 s` = `49%`), and `N2114_1030113` (`7.90 s` / `15.35 s` = `51%`), Stage 3 (`MeshRoundingRepair`) equals Stage 2 (`ExactMeshBoolean`). On `BoxSmall(1e-6)`, `MeshRoundingRepair` grinds to failure on pass 1 (`rnd = 461 ms`, `con+uni = 25 ms`) before the `#2145` fallback succeeds, while `RotBoxSmall(1e-6)` is a documented contract refusal.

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
1. **Why naive union-of-prisms blows up (R1):** Exact arrangement papers (Campen & Kobbelt 2010; Trettner et al. 2022 EMBER; Cao et al. 2024/2026) note that a large share of generated offset faces lie strictly inside the final volume (e.g., `98.7%` measured on `CubeSphere Inward` in `#2040`; exact fractions across `Outward`, `DoubleSided`, and open sheets are to be measured by Step 0/2 provenance counters) — otherwise local overlap degree $k$ produces $\Theta(k^3)$ dead arrangement pieces.
2. **Why per-primitive double-precision assembly cracks (R2):** Building adjacent polyhedra independently in floating-point (`double`) guarantees 1-ULP mismatches along shared walls, caps, and subdivided creases. Robust systems either (a) compute vertices once in a **shared vertex pool** keyed by `(inputVertex, sortedPlaneIds)` (either in double precision as `#2424` does locally, or in exact rationals as EMBER / Cao et al. / [MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md) §4) and triangulate shared walls/caps by vertex ID only, or (b) guarantee bit-identical shared walls by construction.
3. **Why tips and thin blades need dedicated geometry (R3):** Strictly-pointed 3D normal cones fail on near-antiparallel blades (`|n1 + n2| -> 0`) and acute knife edges; both *Fast-Envelope* (2020) and Cao et al. (2024/2026) explicitly construct **in-plane supporting bevel/rim cuts** (or multi-point vertex offsets) rather than relying on a single 3D normal-cone average.

---

## 5. Root Causes Ranked by Issue Coverage (plus Downstream Symptom R4)

| Rank | Root Cause | Issues & Nightly Failures Explained | Count | Primary Symptom |
|---:|---|---|---:|---|
| **1** | **R2: Per-primitive double-precision vertex computation & seam/diagonal/clip asymmetry** | `#2363` (Causes 1, 2, 4 — 4/7 failing chains: `1013602`, `1013621`, `1013644`, `1013652`), `#2355` (`#2368`), `#2213`, `#2214`, `#2299` (off-plane notches) | **5 issues (7 distinct bugs)** | `0*d` distance failures, `OpenInput`, `RoundingNotClean` from 1-ULP membranes, off-plane notch facets |
| **2** | **R1: Unpartitioned overlapping polyhedra, deliberate overlap slabs & high-face corners dumped into one arrangement** | `#1806` (`FlangedCone`, `BoredCone` cubic tip blow-up), `#2040` (`CubeSphere` `Inward`), `#2299` (`DoubleSided` closed shells), `#2464` (`WaveSheet(24x24)` `30.0 s` open-sheet cliff), `#2114` (`SeededSolid` `ML=1.5` arrangement + downstream rounding load) | **5 issues** | `O(n^3)` / `O(F·k^2)` arrangement piece blow-up (`355–931` pcs/input tri), >20 s timeouts |
| **3** | **R3: Strictly-pointed normal-cone (`hasBackStop`) dichotomy & coplanar-patch tilt on thin blades / knife edges** | `#2062` (`ThinBlade` `t <= 1e-6`), `#2363` (3/7 failing chains: `1013515`, `1013578` Cause 3 knife-edge + `1013682` `ThinBladeRefusal`), `#2213` (shared `!hasBackStop` path), `#2214` (`N2214_cyl5_44` `ThinBladeRefusal` post-`#2330`) | **4 issues (4/8 failed nightly seeds)** | `0.50–0.58*d` knife-edge notches; `ThinBladeRefusal` on thin CAD / remeshed features |
| **4** | **F (Path sprawl): Accumulation of mode-specific fast paths, fallbacks, and parallel builders** | Cross-cutting across `MeshMiteredOffset.cs` (~4,926 lines): `try_convex_inset`, `OutwardPreCheckFellBack`, small-`d` retry, clipped (`CreateExtrudedPrism`) vs unclipped wedge paths, `hasBackStop` vs `!hasBackStop` corner branches, origin-0 vs UTM world-repair paths | **Cross-cutting** | Every new patch risks divergence between parallel builders (e.g. `capA` diagonal mismatch between clipped and unclipped wedges); **next construction changes should remove paths, not add them** |
| **5** | **R5: Post-boolean `CoplanarSimplifier` binary rollback** | `#2345` (`N2345_sph3_16` `4.7×` rollback to `19,108` tris; `CubeSphere(ev=16) Outward` rollback to `114,920` tris) | **1 issue** *(mitigated by `#2416`, merged)* | Pre-`#2416` all-or-nothing rollback & triangle-count instability across sub-ULP shifts / frames |

**Downstream symptom — R4 (Rounding pressure & small-`d` scale mismatch):** Rounding failures (`#2355` `zip_strip`, `#2363` Cause 4 `RoundingNotClean`) and dense `Outward` rounding times (`N2114_1030101`/`1030113` `7.3–7.9 s`, `CubeSphere(ev=16) Outward` `10.9 s`) are **symptoms** of Stage-1 thin membranes (R2) and overlapping primitives (R1), not an independent root cause. On `#2145`, `BoxSmall(1e-6)`'s `416 ms` is pass-1 `MeshRoundingRepair` grinding to failure (`rnd = 461 ms`, `con+uni = 25 ms`) before the fallback runs, and `RotBoxSmall(1e-6)`'s refusal is **contract behaviour** below the documented rotated-face `Distance` limit. R4 is therefore deferred to Step 6 after R2, R3, and R1.

**Missing instrumentation (prerequisite Step 0):**
1. **Independent correctness oracle:** `verify_result_distances`'s `[0.95*d, 1.05*sqrt(3)*M*d]` vertex band (0.90 d before #2740) lets a `0.95–1.0*d` notch or interior bulge pass silently. Before touching construction, add a test-only oracle combining (a) **sampled containment** via `FastWindingTree` + `DMeshAABBTree3` distance against the offset surface, and (b) an **exact convex reference** via `ConvexPolyhedron` half-space intersection for rotated boxes, cylinders, and prisms.
2. **Piece provenance counters by primitive-pair type:** Before choosing an R1 optimization, measure which primitive pairs (`prism-prism`, `prism-wedge`, `prism-corner`, `wedge-wedge`, `wedge-corner`, `corner-corner`, `workMesh-*`, plus overlap-slab contribution) actually generate the pieces on `WaveSheet(24x24)`, `CubeSphere`, `FlangedCone`/`BoredCone`, and `SeededSolid`.

---

## 6. Alternatives per Root Cause

### R2 — Per-Primitive Double-Precision Vertex Computation & Seam Asymmetry (Rank 1: 5 issues, 7 bugs)

*Immediate bugfix (Step 1):* The `CreateExtrudedPrism` `capA` fan diagonal mismatch (`#2363` Cause 1) is a plain bug and ships immediately as an **S** PR.

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R2-B' (Recommended): Shared double vertex pool keyed by `(inputVertex, sortedPlaneIds)`** | Compute every offset vertex once in one shared **double** vertex pool keyed by `(inputVertex, sortedPlaneIds)` (used uniformly by prisms, wedges, and corners), and triangulate every shared wall and cap by **vertex ID only** (`#2424` already applies this pattern locally). Not exact code — avoids tier-L complexity while eliminating per-primitive double drift and collapsing parallel clipped/unclipped builders (also reducing Root Cause F). | **M–L** (~400–650 LOC) | **Med** (plane-ID canonicalization, `2^k` invariance, and ensuring 2-chain wall cancellation works across prism/wedge/corner boundaries) | **Yes** on seams/creases (fixes failing `#2363` chains and off-plane notches; removes duplicate paths). |
| **R2-A: Patch-level crease merging (crease tubes)** | Merge collinear convex crease chains `v_0--v_1--...--v_k` into one continuous wedge tube. **Limitation:** fixes only *exactly* collinear creases; failing nightly chains (`1013602`, `1013644`, `1013652`) have splits `5e-10..1e-8` apart, so adding a collinearity tolerance would introduce a new `#2345`-style flip point without fixing the underlying per-primitive vertex drift. | **M** (~250–400 LOC) | **Med** (tolerance flip hazard; adds another special-case path, worsening Root Cause F) | **Yes** on subdivided creases. |
| **R2-B: Exact indexed plane/vertex cache (`ExactPoint3`)** | Compute every polyhedron vertex in exact rational arithmetic keyed by sorted plane IDs ([MITERED_SHELL_CELLS.md](MITERED_SHELL_CELLS.md) §4). | **L** (~1,000+ LOC, tier L exact code) | **High** (degenerate >3-plane concurrency, `2^k` invariance, tier-L bounds proofs) | **Yes** across all inputs. |

**Recommendation for R2:** Fix the `capA` diagonal bug immediately (Step 1), then build **R2-B' (shared double vertex pool)** in Step 3 so prisms, wedges, and corners share bit-identical vertices and vertex-ID-keyed wall/cap triangulations without introducing collinearity tolerances or tier-L exact arithmetic.

---

### R1 — Unpartitioned Overlapping Polyhedra, Overlap Slabs & High-Face Corners (Rank 2: 5 issues)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R1-B (Construction-time reduction, guided by Step 2 spike): Bisector-trimmed prisms / smaller corners / overlap-slab reduction** | Use Step 2 provenance counters to target the dominant piece-producing primitive pairs directly **at construction time** — e.g. `#2424`-style bisector caps (measuring `#2424` on `WaveSheet(24x24)`, `CubeSphere`, and `SeededSolid` first!), simplifying deliberate overlap slabs (`rhs = 0.02`) once the shared vertex pool (Step 3) guarantees watertight seams, and reducing 47-triangle corner polyhedra where simpler exact caps suffice. | **M–L** (scoped by Step 2 provenance) | **Med** (keeps closed 2-cycle intact by construction; non-convex bounds verified by Step 0 oracle) | **Yes** (cleaner boundary triangulation, fewer notches; exact solid preserved within oracle bounds). |
| **R1-A: Pre-arrangement triangle occlusion culling (Cao §3.3 / Campen & Kobbelt 2010)** | Discard triangles provably strictly inside other offset polyhedra before `ExactMeshBoolean`. **Caveat:** **NOT output-neutral** — dropping individual triangles from closed polyhedra **breaks the closed 2-cycle** that generalized winding classification requires (requiring either whole-polyhedron culling, open-surface winding repair, or hole-boundary recovery). Speedup cannot be claimed (`>= 5×` is unsupported) until Step 2 provenance shows which primitive pairs dominate. | **M–L** (~400–700 LOC) | **Med–High** (breaks closed 2-cycle unless restricted to whole closed shells or paired with boundary recovery) | **Yes** (breaks closed 2-cycle unless whole-shell; requires winding/hole handling). |
| **R1-C: Spatial domain decomposition / hierarchical exact union (EMBER / Cao §3.5)** | Partition space via adaptive octree / BVH tiles inside `ExactMeshArrangement`; skip tiles completely inside one solid or completely outside; stitch tile-boundary exact vertices without intermediate rounding. | **L+** (~1,500+ LOC in exact kernel, tier L) | **High** (major exact-kernel architecture change; cross-tile exact stitching) | **No** (exact same geometric solid; tile-boundary seams simplified). |

**Recommendation for R1:** Do **NOT** guess an R1 fix before Step 2. Measure primitive-pair provenance and `#2424` on `WaveSheet(24x24)`, `CubeSphere`, and `SeededSolid` first (Step 2 / `#2464`), then apply **construction-time reduction** (Step 5) targeting the proven dominant pairs while preserving closed 2-cycles (preferring construction reduction over triangle culling).

---

### R3 — Thin Blades & Acute Knife Edges (`hasBackStop` Dichotomy) (Rank 3: 4 issues)

| Option | Design | Effort | Risk | Default Output Changes? |
|---|---|---|---|---|
| **R3-A (Recommended): Unified sheet-rim corner construction for near-antiparallel pairs (`#2062` + `#2363` Cause 3)** | In `emit_vertex_corner_clipped`, detect near-antiparallel normal pairs (`|n_a + n_b| <= NearRazorSumLength`, e.g. `1e-3`): force `hasBackStop = false`, compute the in-plane rim supporting bisector `uRim` from rim/bevel normals (verified convex against incident edges), apply in-plane back-stop `-uRim . p <= backStopRhs` and in-plane bevel cap `+uRim . p <= MiterLimit` *before* `boundLimit`, and relax incident `edgePlanes` for valid in-plane rim apices. Guard `canonicalize_coplanar_normals` from merging faces across a near-antiparallel crease. | **M** (~150–250 LOC) | **Low–Med** (isolated to near-antiparallel / `!hasBackStop` knife vertices; ordinary corners stay bit-identical) | **Only on thin blades / knife edges** (`#2062`, `N2363_1013682`, `N2214_cyl5_44`, `1013515`, `1013578` now succeed cleanly). |
| **R3-B (Early-green stepping stone): Keep `ThinBladeRefusal` for `t <= 1e-6`, fix only `#2363` Cause 3 (`!hasBackStop` apex relaxation)** | Relax `edgePlanes` on `!hasBackStop` corners when a bounded outer apex lies beyond `rhs = 0.02`, while keeping `#2062`'s documented refusal for sub-`1e-5` blades. Can land first for early green on `1013515`/`1013578`, followed by R3-A. | **S** (~40–80 LOC) | **Low** (narrow change; must ensure saddle corners cannot protrude past neighboring walls) | **Only on failing knife-edge corners** (`1013515`, `1013578`). |
| **R3-C: Replace `emit_vertex_corner_clipped` with Cao et al. multi-point vertex offset + convex hull** | At saddle / razor vertices, split the vertex umbrella into convex sub-clusters, solve per-cluster offset points via constrained QP, and emit their convex hull. | **L** (~600+ LOC) | **High** (changes bevel/miter semantics on every non-convex corner; hard to guarantee `2^k` bit-identity) | **Yes** across non-convex/saddle meshes. |

**Recommendation for R3:** **R3-A** (unified sheet-rim corner construction; optionally landing **R3-B** first for early green on `1013515`/`1013578`), verified with the Step 0 oracle.

---

### Root Cause F — Path Sprawl (Rank 4: Cross-Cutting)

Every construction change in Steps 3–5 must **net-reduce** branching paths in `MeshMiteredOffset.cs` rather than layering new special cases:
- **Step 3 (shared vertex pool)** unifies clipped and unclipped edge wedges (`CreateExtrudedPrism` vs hand-triangulated `emit_edge_wedge`) and aligns prism/wedge/corner shared walls onto one vertex-ID triangulation path.
- **Step 4 (R3-A)** unifies thin-blade rim corners and acute knife-edge corners under one in-plane supporting-bisector rule rather than maintaining separate `ThinBladeRefusal` / `!hasBackStop` workarounds.
- **Step 5 (R1)** removes deliberate overlap slabs (`rhs = 0.02`) where Step 3's shared vertex pool makes seams bit-exact, instead of adding another pre-pass fallback.

---

### R5 — Cleanup Binary Rollback (Rank 5: 1 issue, Mitigated) & Downstream Symptom R4

- **R5 (`#2345`):** `#2416` (bounded targeted lock-and-retry) is **merged** (`2026-12-08`). Exact-plane provenance pass-through into `CoplanarSimplifier` (`R5-B`) remains a low-priority optional track only if downstream B-Rep consumers need it.
- **R4 (Downstream symptom, Step 6 if still needed):** Once Steps 3–5 eliminate thin seam membranes and overlapping-primitive density, rounding pressure drops automatically (`R4-B`). Only if small-offset callers (`d < 1e-4 * diag`, e.g. `ToleranceBandBoolean`) still suffer from pass-1 `MeshRoundingRepair` grinding on `BoxSmall(1e-6)` (`416 ms`), consider **R4-A** (select `d`-aware `RoundingDegenerateArea` up front below `SmallOffsetLimit` while preserving the `1e-12 * diag^2` final contract) or shared exact-kernel cluster rounding ([ROUNDING_BUDGET_LEVERS_2026-12.md](../research/ROUNDING_BUDGET_LEVERS_2026-12.md)).

---

## 7. Ordered Work Packages (Owner-Approved Sequence)

| Step | Work Package | Root Cause | Scope & Deliverables | Gate |
|---:|---|---|---|---|
| **0** | **Correctness oracle & primitive-pair piece provenance counters** *(merged `#2484`)* | Foundation | (1) Independent correctness oracle: sampled containment via `FastWindingTree` + `DMeshAABBTree3` distance, plus exact convex reference via `ConvexPolyhedron` for rotated boxes, cylinders, and prisms. (2) Piece provenance counters by primitive-pair type (`WorkMesh`, `Prism`, `Wedge`, `CornerOuter`, `CornerSlab`). | Merged in `#2484`; zero library behaviour change; oracle catches `0.9–1.0*d` notches and verifies convex references; provenance counters sum to `BooleanPieces`. |
| **1** | **`#2416` (merged) + `capA` canonical fan diagonal fix** *(merged `#2487`)* | R5, R2 | `#2416` merged (`2026-12-08`); `#2487` merged (`2026-12-09`) fixing `ConvexPolyhedron.CreateExtrudedPrism` `capA` fan diagonal to match `capB` / unclipped wedge (`0`-fan). | Merged in `#2487`; fixes `#2363` Cause 1 (`MakeSubdividedHipRoof` + nightly `N2363_1013621`); Step 0 oracle green. |
| **2** | **Provenance & `#2424` measurement spike (`#2464`)** *(completed; Owner Option C selected)* | R1 | Measured Step 0 provenance counters across `WaveSheet(8..24)`, `CubeSphere(8..16)`, `SeededSolid(1030101/1030113)` and interleaved `#2424` vs `origin/master`. Owner chose Option C: finish `#2424` gated to closed qualifying `DoubleSided` solids, design `R2-B'` (§8 below) before writing code, keep `#1806` `Inward` tips separate. | Posted in `#2464` (comment `7546967062`); provenance numbers anchor §8 below. |
| **3** | **Shared double vertex/plane pool (`R2-B'`)** *(design & spike in §8; restaged: Stage 1 mixed/saddle brainstorm -> PRs 3a/3b/3c)* | R2, R1 (`CornerSlab`), F | One shared double vertex pool keyed by canonical geometric entities across prisms, wedges, and corners, with vertex-ID-only wall/cap triangulation; removes duplicate clipped/unclipped wedge builders and eliminates `CornerSlab` (`rhs = 0.02` + `backStop`) on qualifying convex, mixed-sector, and saddle corners. | Cross-model brainstorm on §8.3.4 mixed/saddle design before any code; closes remaining R2 `#2363` chains (`1013602`, `1013644`, `1013652`), cuts `CornerSlab` per measured §8.1b bounds, passes Step 0 oracle, net-reduces construction paths. |
| **4** | **Unified sheet-rim & knife-edge corners (`R3-A`; optional `R3-B` first for early green)** *(S -> M)* | R3, F | Unified in-plane supporting-bisector corner construction for thin blades (`#2062`) and acute knife edges (`#2363` Cause 3). | Closes `#2062`, `N2363_1013515`, `N2363_1013578`, `N2363_1013682`, `N2214_cyl5_44`; non-razor outputs bit-identical; Step 0 oracle green. |
| **5** | **Remaining construction-time piece reduction (`R1`, if still needed after Step 3)** *(M–L)* | R1, F | Target remaining dominant primitive pairs (`Prism-Prism` on `#1806` non-convex `Inward` tips and `CubeSphere Inward`, plus residual `CornerOuter` on `Outward`/`WaveSheet`). | Re-measured interleaved against `origin/master` on Section 3 fixed corpus (`WaveSheet(24x24)`, `FlangedCone`/`BoredCone`, `CubeSphere`, `SeededSolid`); Step 0 oracle green. |
| **6** | **Small-offset single-pass rounding (`R4-A`)** *(S–M, optional)* | Symptom R4 | Only if small-`d` callers still hit pass-1 `MeshRoundingRepair` grind (`BoxSmall(1e-6)`) after Steps 3–5. | Single-pass small-`d` without changing normal-`d` outputs or final `1e-12 * diag^2` contract. |

---

## 8. Design Note: Shared Vertex Pool (`R2-B'`)

Status: **design + read-only corner-classification spike — zero library code** until the cross-model brainstorm on mixed and saddle corners (§8.3.4, §8.7 Stage 1) completes (Owner Option C on `#2464`; `#2497` cross-model check).

### 8.1 Quantitative Motivation & Per-Class Corner Attribution

#### Table 8.1a — Overall Primitive-Pair Piece Provenance (Step 2 on `#2464`)

Step 2 (`benchmarks/MeshMiteredOffsetProvenance` on `origin/master` `6c57b33b`, `#2464` comment `7546967062`; re-verified on `origin/master` `fe6e3a2f` after `#2487`, where `WaveSheet16x16_DS = 329,078` and `WaveSheet24x24_DS = 794,744`) measured exact arrangement piece provenance by primitive-pair type (`WorkMesh`, `Prism`, `Wedge`, `CornerOuter`, `CornerSlab`, where `CornerSlab` tags the `backStop` and `edgePlanes` overlap-slab faces emitted by `emit_vertex_corner_clipped`):

| Case | Mode | Total pieces | Corners (mean / max tris) | `Prism-CornerSlab` | `Wedge-CornerSlab` | `CornerSlab-CornerSlab` | **`CornerSlab` total** | `Wedge-CornerOuter` | `Prism-CornerOuter` | **All Corner-involved (split)** |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `WaveSheet8x8_DS` *(open)* | DoubleSided | 72,882 | 92 (35.6 / 40) | 29.3% | 15.3% | 3.4% | **48.0%** | 13.9% | 8.2% | **70.2%** |
| `WaveSheet16x16_DS` *(open)* | DoubleSided | 329,230 | 404 (37.7 / 40) | 31.0% | 12.3% | 3.8% | **47.2%** | 15.7% | 9.0% | **71.9%** |
| `WaveSheet24x24_DS` *(open)* | DoubleSided | **795,024** | 940 (38.4 / 40) | **31.4%** | **10.8%** | **4.1%** | **46.4%** | 16.2% | 10.1% | **72.7%** |
| `CubeSphere16_Out` | Outward | **461,044** | 1,352 (38.7 / 40) | **24.0%** | **18.4%** | 0.0% | **42.4%** | **40.3%** | 6.9% | **89.7%** |
| `N2114_1030101_Out` | Outward | **463,896** | 1,209 (39.0 / 60) | **23.0%** | **19.5%** | 0.8% | **43.4%** | 36.8% | 5.5% | **85.6%** |
| `N2114_1030113_Out` | Outward | **463,048** | 1,209 (39.0 / 60) | **23.0%** | **19.7%** | 0.9% | **43.6%** | 36.0% | 5.3% | **85.0%** |
| `CubeSphere12_DS` | DoubleSided | **915,216** | 940 (38.5 / 40) | **33.1%** | **8.7%** | 1.9% | **43.6%** | 12.8% | 4.3% | **60.7%** |

#### Table 8.1b — Measured Corner-Class & Per-Class Piece Attribution (`origin/master` `fe6e3a2f`)

To establish exact piece-reduction upper bounds per tier before writing any library code, `MiteredOffsetCornerClassifier` (wired into `benchmarks/MeshMiteredOffsetProvenance`, zero library changes) replays the work-frame umbrellas, classifies every emitted corner into six disjoint classes, verifies 1-to-1 triangle-count alignment against `ArrangementProvenanceSnapshot.CornerTriCounts` (**`exactMatch=True`, `mismatches=0` on every row**), and attributes both `CornerSlab` pieces and all corner-involved pieces (split + unsplit corner pieces, conserving exact integer totals) per class:

- **`Tier1`:** Strictly convex pointed manifold umbrella (0 reflex edges, 0 boundary edges, `max_{e, p} dir_e . p <= 1e-6`, all convex edge caps unclipped by `VertexBevel` / other `EdgeBevel` / `OpenRim`).
- **`Tier1Blocked`:** Strictly convex pointed umbrella blocked only by `VertexBevel` / `EdgeBevel` / endpoint clip (0 corners on the seven cases below; tested separately on `Cyl(16) Outward ML=1.1`).
- **`MixedConvexLike`:** Interior manifold corner with `>= 1` reflex edge where all convex edges still satisfy `max_p dir_e . p <= 1e-6` (no saddle bulge on convex edges).
- **`Saddle`:** Interior manifold corner with at least one convex edge satisfying `max_p dir_e . p > 1e-6` (`K < 0` smooth saddle where `rhs = 0` on convex edges is geometrically infeasible).
- **`Rim`:** Corner touching an open-sheet boundary edge.
- **`Other`:** Multi-umbrella non-manifold or `!hasBackStop` corner (`0` on all seven cases below).

Command (`net10.0` Release, `origin/master` `fe6e3a2f`):
```bash
dotnet build benchmarks/MeshMiteredOffsetProvenance/MeshMiteredOffsetProvenance.csproj -c Release
for c in WaveSheet8x8_DS WaveSheet16x16_DS WaveSheet24x24_DS CubeSphere8_Out CubeSphere16_Out N2114_1030101_Out N2114_1030113_Out; do
  dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --case "$c"
done
```

| Case | Total pieces | Corners | `Tier1` corners (`slab%` / `all%`) | `MixedConvexLike` corners (`slab%` / `all%`) | `Saddle` corners (`slab%` / `all%`) | `Rim` corners (`slab%` / `all%`) | Exact sum (`slab%` / `all%`) |
|---|---:|---:|---|---|---|---|---|
| `Box_Out` *(unit test)* | 1,356 | 8 | 8 / 100.0% (16.5% / 100.0%) | 0 | 0 | 0 | 16.5% / 100.0% |
| `WaveSheet8x8_DS` | 72,882 | 92 | 2 / 2.2% (1.3% / 1.6%) | 20 / 21.7% (11.3% / 15.4%) | 62 / 67.4% (33.8% / 50.0%) | 8 / 8.7% (2.0% / 3.7%) | 48.4% / 70.6% |
| `WaveSheet16x16_DS` | 329,078 | 404 | 26 / 6.4% (3.4% / 4.5%) | 60 / 14.9% (7.5% / 10.4%) | 302 / 74.8% (36.0% / 56.2%) | 16 / 4.0% (0.8% / 1.4%) | 47.7% / 72.5% |
| **`WaveSheet24x24_DS`** | **794,744** | **940** | **82 / 8.7% (4.3% / 5.8%)** | **140 / 14.9% (7.1% / 10.1%)** | **694 / 73.8% (34.8% / 56.4%)** | **24 / 2.6% (0.5% / 1.0%)** | **46.7% / 73.3%** |
| `CubeSphere8_Out` | 94,012 | 296 | 140 / 47.3% (20.9% / 40.2%) | 156 / 52.7% (27.7% / 53.5%) | 0 | 0 | 48.6% / 93.8% |
| **`CubeSphere16_Out`** | **461,044** | **1,352** | **636 / 47.0% (20.5% / 40.5%)** | **716 / 53.0% (24.4% / 52.9%)** | **0** | **0** | **44.9% / 93.4%** |
| **`N2114_1030101_Out`** | **463,896** | **1,209** | **567 / 46.9% (20.3% / 38.9%)** | **642 / 53.1% (25.2% / 49.9%)** | **0** | **0** | **45.5% / 88.8%** |
| `N2114_1030113_Out` | 463,048 | 1,209 | 567 / 46.9% (20.6% / 38.4%) | 642 / 53.1% (25.3% / 49.9%) | 0 | 0 | 45.9% / 88.3% |

*(Exact integer piece attributions for the three top targets: `WaveSheet24x24_DS` [794,744 total]: `Tier1` slab `34,403` / all `45,750`, `MixedConvexLike` slab `56,716` / all `80,279`, `Saddle` slab `276,240` / all `448,623`, `Rim` slab `3,856` / all `7,791`; `CubeSphere16_Out` [461,044 total]: `Tier1` slab `94,705` / all `186,914`, `MixedConvexLike` slab `112,298` / all `243,678`; `N2114_1030101_Out` [463,896 total]: `Tier1` slab `94,136` / all `180,479`, `MixedConvexLike` slab `117,126` / all `231,550`. Note: Table 8.1b's `all%` includes unsplit corner triangles whereas Table 8.1a's rightmost column sums split crossing pieces only — e.g. `73.3%` vs `72.7%` on `WaveSheet24x24_DS`.)*

**Exact piece-reduction upper bounds per tier (runtime drops less than piece count because non-corner pairs and downstream rounding remain):**

| Mechanism scope | `WaveSheet24x24_DS` (`#2464` target) | `CubeSphere16_Out` | `N2114_1030101_Out` |
|---|---|---|---|
| **Tier 1 alone** | **8.7%** of corners — at most **`4.3%`** slab / **`5.8%`** all-corner pieces | **47.0%** of corners — at most **`20.5%`** slab / **`40.5%`** all-corner pieces | **46.9%** of corners — at most **`20.3%`** slab / **`38.9%`** all-corner pieces |
| **Tier 1 + `MixedConvexLike`** | **23.6%** of corners — at most **`11.5%`** slab / **`15.9%`** all-corner pieces | **100.0%** of corners — up to **`44.9%`** slab / **`93.4%`** all-corner pieces | **100.0%** of corners — up to **`45.5%`** slab / **`88.8%`** all-corner pieces |
| **Tier 1 + `MixedConvexLike` + `Saddle`** | **97.4%** of corners (`916/940`) — up to **`46.2%`** slab / **`72.3%`** all-corner pieces *(leaving only `24` `Rim` corners = `0.5%` / `1.0%`)* | **100.0%** (`44.9%` / `93.4%`) | **100.0%** (`45.5%` / `88.8%`) |

**Key conclusion:** Tier 1 alone reaches less than **6%** of pieces on `WaveSheet24x24_DS` (`#2464`) and at most **39–41%** on `CubeSphere16_Out` / `N2114_1030101_Out`. Reaching the full corner share (`72.3%` / `93.4%` / `88.8%`) **requires** a concrete `MixedConvexLike` construction (for `CubeSphere16_Out` and `N2114`) and a concrete `Saddle` construction (for `WaveSheet24x24_DS`). Meanwhile, open PR `#2424` (closed-only bisector caps) accelerates closed smooth `DoubleSided` shells (`CubeSphere8/12/16_DS`), while `Inward` sharp tips (`#1806`) are dominated by `Prism-Prism` (`98.3%`) and stay separate.

### 8.2 Why `CornerSlab` Exists Today (and Why It Causes Both Piece Blow-Up and R2 Cracks)

In current `MeshMiteredOffset.cs`, the three Stage-1 builders compute boundary coordinates in **three independent floating-point paths**:

1. **Face prism `Q(f)` (`append_prism`, `L2755`):** top vertices are `workVerts[v] + dWork * faceNormal[f]`.
2. **Edge wedge `W(e)` (`emit_edge_wedge`, `L2780`):**
   - Unclipped path computes `pa + (d * miterRatio) * u` (or bevel points `b1, b2`) directly in work coordinates and fans end-caps from `va[0]` / `vb[0]`.
   - Clipped path (`clipPlanes != null`, `L2882`) builds `ConvexPolyhedron.CreateExtrudedPrism` and clips against violated endpoint planes in work coordinates via sequential half-space clipping (`ConvexPolyhedron.Clip`).
3. **Vertex corner `C(v)` (`emit_vertex_corner_clipped`, `L2993`):** clips an initial box `[-B, +B]^3` in **normalized local coordinates** `p = (x - workVerts[v]) / dWork` against `planes` (`n_i . p <= 1`, bevel planes), `backStop` (`-nAvg . p <= min(0.01, 0.25 * minLenNorm)`), `rimPlanes` (`rimOut . p <= 0`), and `edgePlanes` (`dir_e . p <= min(0.02, 0.25 * lenNorm)`), then scales back to work coordinates via `vPos + d * p` (`EmitScaled`).

Because `W(e)`'s end-cap on `dir_e . (x - v) = 0` and `C(v)`'s `edgePlane` face at `rhs = 0` compute the same nominal plane intersections via different floating-point operations (direct normal formula vs sequential 3D clipping + rescaling), their vertices disagree by `1–4` ULP. Setting `edgePlanes` to `rhs = 0` therefore opened a `1`-ULP winding-0 air crack (`#2213`). The current workaround shifts `edgePlanes` outward by `0.02` and `backStop` backward by `0.01` so `C(v)` penetrates `W(e)` and `Q(f)` and relies on `ExactMeshBoolean` to discard the internal slab. That overlap slab is precisely what generates `42–48%` of all exact arrangement pieces and feeds downstream `MeshRoundingRepair` load (`49–51%` of runtime on `N2114_1030101`).

### 8.3 Core Geometric Mechanism & Soundness Conditions

Consider a manifold umbrella `U(v)` at input vertex `v` (with `workVerts[v] = vPos`) and offset side `s ∈ {+1, -1}` (`n_k = s * faceNormal[f_k]` for each distinct coplanar patch `k` in `U(v)`):

#### 1. Exact End-Cap Plane Identity

For any incident convex edge `e = (v, w)` between faces `f_1, f_2` (`patchId[f_1] != patchId[f_2]`), `dir_e = normalize(w - vPos)` is orthogonal to both `n_1` and `n_2` (`dir_e . n_1 = dir_e . n_2 = 0`). Hence every vertex of `W(e)`'s unclipped end-cap at `v` — `V0 = vPos`, `vPos + d * n_1`, `vPos + d * n_2`, the miter point `vPos + (d / cos alpha) * u`, and any edge-bevel points `vPos + b_1, vPos + b_2` — lies identically on the perpendicular plane `EdgeCap(e, v): dir_e . (x - vPos) = 0`.

*(Exclusion of internal flat-patch edges)*: `rawEdgePlanes` in current `emit_vertex_corner_clipped` (`L3024–3027`) includes every triangle edge touching `v`, including internal flat-patch diagonals (`patchId[t_1] == patchId[t_2]`). At `rhs = 0`, an internal flat-patch edge plane grazes the entire vertical segment `[0, n_patch]` and creates clip degeneracies; `R2-B'` collects `EdgeCap` planes **only for non-coplanar incident edges** (`patchId[t_1] != patchId[t_2]` or boundary edges).

#### 2. Tier 1 — Zero-Slab Shared-Wall Convex Corners (Direct EdgeCap Assembly + Closure & Cap-Match Guards)

On a strictly convex pointed umbrella `U(v)` where every non-coplanar incident edge is convex on side `s` (`Box`, `Cyl`, `47.0%` of `CubeSphere16_Out`, `46.9%` of `N2114_1030101_Out`, `8.7%` of `WaveSheet24x24_DS`):

- **Two concrete failure modes that Tier 1 explicitly prevents:**
  1. **Cap truncation by `VertexBevel`, another `EdgeBevel(e')`, or `OpenRim`:** Even on a strictly convex rim such as `Cyl(16) Outward` at `MiterLimit = 1.1` (where `K(v)` is strictly pointed at `p = 0` and `max_p dir_e . p <= 0`), the symmetric vertex bevel `nAvg . p <= 1.1` can strictly cut `W(e_rim)`'s end-cap vertex `b_2` (`nAvg . b_2 ≈ 1.126 > 1.1`). When `C(v)`'s face on `EdgeCap(e, v)` is truncated to a proper subset of `W(e)`'s end-cap, the unmatched coplanar-opposite polygons do **not** cancel in `CancelExactOppositeTriangles` and sit `±0.5–1 ULP` apart at `rhs = 0`, re-opening `#2213` air cracks. The same truncation occurs when `OpenRim` cuts an edge cap (`DoubleSided_OpenFanAroundOneVertex`).
  2. **Concurrent `k`-plane clip degeneracy at `p = 0` on shallow domes (`k >= 4`):** On a shallow dome where `dir_e . nAvg = -eps` (`eps << 1`, cf. `ShallowOpenDome` at `L3060`), clipping a box sequentially by `k >= 4` `EdgeCap` planes all meeting at `p = 0` with `clipEps = 1e-11` scatters micro-vertices by `O(clipEps / eps)` around `p = 0` and can fail `capNext.ContainsKey(b)`.

- **Tier-1 construction (direct EdgeCap assembly in cyclic umbrella order):**
  1. **Build the outer cap polytope away from `p = 0`:** Clip `[-B, +B]^3` against `ShiftedFace`, `EdgeBevel`, `OpenRim`, `VertexBevel`, and `EdgeCap(e, v)` (`rhs = 0`) together with an open bottom bound above the origin (e.g., `nAvg . p >= 0.5 * min_k (n_k . nAvg) > 0`), so only outer-cap faces (`n_k . p = 1` and bevel faces, all strictly at `||p|| >= 1`) are produced and the `k` `EdgeCap` planes never meet concurrently at `p = 0`. *(Note: interior outer-cap vertices — intersections of `ShiftedFace` and `VertexBevel` planes that do not lie on any `EdgeCap` — touch no other primitive and therefore need no cross-primitive pool keys; only boundary vertices shared with `W(e)` and `Q(f)` are resolved from `SharedOffsetVertexPool`.)*
  2. **Assemble the closed Tier-1 cell directly from the `EdgeCap` faces in cyclic umbrella order:** For each non-coplanar incident edge `e_i = (f_i, f_{i+1})` around `U(v)`, emit the exact `EdgeCap(e_i, v)` polygon `[V0, ShiftedFacePoint(v, f_i), (EdgeMiterPoint or EdgeBevelPoint chain for e_i), ShiftedFacePoint(v, f_{i+1})]` directly from `W(e_i)`'s shared pool vertices (reversed relative to `W(e_i)`'s end-cap), stitched to the outer-cap boundary cycle along the shared `[ShiftedFacePoint(v, f_i), miter/bevel..., ShiftedFacePoint(v, f_{i+1})]` chains.
  3. **Explicit exact cap-match guard (mandatory per edge `e` before accepting Tier 1):**
     - Every non-coplanar incident edge `e` of `U(v)` must be strictly convex on side `s`, with `W(e)` unclipped at `v`, and
     - Every vertex of `W(e)`'s end-cap profile (`[V0, ShiftedFacePoint(v, f_1), miter/bevel..., ShiftedFacePoint(v, f_2)]`) must satisfy all active outer planes of `C(v)` (`n_j . p <= rhs_j + 1e-12`, including `VertexBevel`, other `EdgeBevel`, and `OpenRim`), AND the outer-cap boundary chain on `EdgeCap(e, v)` must match `W(e)`'s `poolVid` outer chain **vertex-for-vertex**.
  4. **Mandatory pre-append topological closure & positive-volume proof:** Before appending any Tier-1 candidate to `combined`, verify **both**:
     - **Topological closure & manifold orientation:** Using the candidate's integer `poolVid` (plus local interior outer-cap IDs), every undirected edge `{min(a, b), max(a, b)}` across all assembled triangles must occur **exactly twice: once as directed half-edge `(a -> b)` and once as `(b -> a)`** (zero unmatched boundary edges, zero duplicate same-direction half-edges, zero non-manifold edges).
     - **Strict positive volume:** Every assembled triangle has strictly positive `ExactPredicates.Orient3d` against a strictly interior reference point (and overall signed volume `> 0`).
     - Any candidate failing cap-match, closure, or `Orient3d` falls back cleanly per-vertex to Tier 3 **without** setting `nonPositivePolyhedron = true`.
  5. **Outcome when Tier 1 engages:** Every `EdgeCap(e, v)` face of `C(v)` has the **exact same `poolVid` loop** as `W(e)`'s end-cap with opposite orientation. `CancelExactOppositeTriangles` cancels 100% of `W(e)`–`C(v)` end-caps bit-for-bit before `ExactMeshBoolean`, driving **`CornerSlab` to 0** on every qualifying convex vertex.

#### 3. Hip-Roof / Subdivided Crease Propagation (`#2363` Causes 2 & 4 — PR 3a)

On asymmetric convex corners and subdivided creases `A--M_1--M_2--...--B` (`#2363` Causes 2 & 4):

- **Same-orientation overlap vs cancellation:** When an endpoint capping plane `P_B` clips `W(e)`, `W(e)`'s clipped face on `P_B` and `C(B)`'s face on `P_B` have the **same** outward normal `+n_B` (they do not cancel in `CancelExactOppositeTriangles`; they overlap on `P_B`). What caused `#2363` Cause 2 (`0*d` crack) and Cause 4 (`RoundingNotClean` from `5e-10` double-split slivers) was:
  1. `W(A, M_1)` not receiving `P_B` when `P_B` clipped past `M_2` and `M_1` (leaving an unclipped step at `M_1`),
  2. `W(M_1, M_2)` and `W(A, M_1)` evaluating `P_B` in different vertex frames (drifting by `1–2` ULP on a `5e-10`-long segment), and
  3. `collect_violated_umbrella_planes`'s `tol = d * (1 + 1e-3)` (`L2957`) disagreeing with `C(v)`'s `1.0` clipping threshold.
- **Why a transitive `patchAnchor` on `dot > 1 - 1e-10` patches is UNSAFE (explicit drift bound):**
  `canonicalize_coplanar_normals` merges adjacent faces transitively whenever `n_a . n_b > 1 - 1e-10`, which allows a dihedral angle up to `theta_edge <= arccos(1 - 1e-10) ≈ 1.414e-5 rad` per edge hop. Across a transitive patch of diameter `L` spanning `k` hops, the surface can drift off-plane by up to `delta_drift <= k * 1.414e-5 * L` (already `~1.4e-5 * L` after a single hop — roughly `10^10` ULPs!). Anchoring a cross-vertex plane `P_B` at a distant canonical patch vertex `patchAnchor` is therefore **unsafe** and can shift the plane at a split vertex `M` far outside tolerance.
- **Safe PR 3a plane-evaluation design (with explicit drift bounds):**
  1. **Option A (Default — Evaluate `P_B` directly at the shared split vertex `M`):** Key cross-vertex capping intersections at split vertex `M` by **`SplitPlane(planeId, splitVertexId = M)`**, evaluating `P_B` once in `M`'s local frame using `P_B`'s own defining face `(n_B, p_B)` (from the incident face at `B`, projected to `M` as `rhs_M = n_B . (p_B - workVerts[M]) + dWork`). Both `W(A, M)` and `W(M, B)` share the exact same `SplitPlane(P_B, M)` key and solve `(EdgeCap(e, M), ShiftedFace, SplitPlane(P_B, M))` **once** in `SharedOffsetVertexPool`.
     - **Drift bound:** **0 ULP relative drift** between `W(A, M)` and `W(M, B)` along their shared cap at `M` (bit-identical `poolVid`s -> 100% exact cancellation at `M`), and **`<= 2 * ulp(|M| + |p_B|)`** absolute evaluation error (zero transitive angle × distance drift).
  2. **Option B (Optional optimization — Exact-coplanar patches only):** Allow a single patch-wide anchor `patchAnchor[patchId]` **only** when every vertex `w` of every triangle in `patchId` satisfies **`ExactPredicates.Orient3d(t0.A, t0.B, t0.C, w) == 0`** against the patch's seed triangle `t0` (true for exact flat CAD faces such as boxes/prisms). Any patch failing `Orient3d == 0` uses Option A.
     - **Drift bound:** **`0` geometric angular drift** across arbitrary hop count `k`, with **`<= 2 * ulp(L)`** floating-point plane-evaluation error.
  3. **Multi-hop crease propagation:** Walk collinear / near-collinear incident convex crease chains `B -> M_k -> ... -> M_1 -> A` (bounded by chain length) whenever `P_B` violates any profile vertex at `M_k` (`n_B . (p - p_B) > dWork * (1 + 1e-9)` — aligned tightly with `C(v)`'s plane test rather than `1e-3`), propagating `P_B` across `M_k` even if an intermediate short wedge `W(M_2, B)` is completely clipped away.

#### 4. Concrete Design for Mixed (`MixedConvexLike`) & Saddle (`Saddle`) Corners (Prior Art, Measurements & Upper Bounds)

**Prior art:** Representing solid offsets as unions of face, edge, and vertex primitives goes back to **Rossignac & Requicha (1986)**; decomposing non-convex Minkowski-sum / offset neighbourhoods into pairwise convex sector contributions follows **Varadhan & Manocha (2006)** (exact Minkowski sums via unions of pairwise convex sums) and **Campen & Kobbelt (2010)** (exact boundary evaluation of Minkowski sums), paired here with a **normal-cone sector partition** around each non-convex umbrella `U(v)`.

As Table 8.1b shows, **Tier 1 alone covers only `8.7%` of corners (`5.8%` of pieces) on `WaveSheet24x24_DS`, `47.0%` (`40.5%` of pieces) on `CubeSphere16_Out`, and `46.9%` (`38.9%` of pieces) on `N2114_1030101_Out`**. The remaining interior corners split cleanly into two geometrically distinct classes that require two distinct mechanisms:

##### A. `MixedConvexLike` Corners (`53.0%` of `CubeSphere16_Out`, `53.1%` of `N2114_1030101_Out`, `14.9%` of `WaveSheet24x24_DS`)

- **Measured root cause why a single global convex corner fails 100% of `MixedConvexLike` vertices:**
  Running `MiteredOffsetCornerClassifier` on `origin/master` (`fe6e3a2f`) measured **`convCapMatchOk = 0 / 716`** on `CubeSphere16_Out`, **`0 / 642`** on `N2114_1030101_Out`, and **`0 / 140`** on `WaveSheet24x24_DS`. Even though every convex edge at these vertices has `max_p dir_e . p <= 0`, intersecting **all** faces of `U(v)` into one convex polytope `C(v)` lets a reflex-valley neighbour face `f_{r}` strictly clip the unclipped miter `p_miter(e_c)` of an adjacent convex edge `e_c` (whenever `n_{f_r} . p_miter(e_c) > 1`, i.e. `cos(phi) * tan(theta_conv / 2) > tan(theta_refl / 2)`). That truncation breaks cap-match on `EdgeCap(e_c, v)` on **100%** of mixed corners and is why `Wedge-CornerOuter` alone accounts for `40.3%` of pieces on `CubeSphere16_Out`!
- **Measured reflex topology of `MixedConvexLike` corners (`origin/master` `fe6e3a2f`):**
  - `CubeSphere16_Out` (`716` mixed corners): `256` with `1` reflex edge, `460` with `2` reflex edges, **`0` with `>= 3` reflex edges**; **`posReflProj = 0.0000` on 100%** (`0/716` corners have a reflex edge with `dir_{e_r} . p* > 0`).
  - `N2114_1030101_Out` (`642` mixed corners): `297` with `1` reflex edge, `345` with `2` reflex edges, **`0` with `>= 3` reflex edges**; **`posReflProj = 0.0000` on 100%**.
- **Concrete construction — Normal-Cone Convex-Sector Partition (sketch for Stage-1 brainstorm):**
  1. **Partition `U(v)` across its reflex edges** into maximal cyclically-contiguous convex face sectors `S_1, ..., S_m` (on `CubeSphere16_Out` and `N2114_1030101_Out`, `m ∈ {1, 2}` for 100% of mixed corners; every sector `S_a` has strictly convex internal edges and begins/ends at reflex boundary faces `f_start`, `f_end`).
  2. **Per-sector outer cap without cross-reflex clipping:** For each sector `S_a` containing `>= 1` convex edge, construct a sector corner `C_a(v)` bounded **only** by the shifted face planes of `S_a` (plus `EdgeBevel` / `VertexBevel` of `S_a`), never by faces across a reflex edge. Because no reflex-valley neighbour truncates `S_a`, every internal convex edge `e_c ∈ S_a` passes the exact `rhs = 0` cap-match guard and cancels bit-for-bit with `W(e_c)`!
  3. **Close each reflex boundary directly onto the adjacent face prism column `Q(f)` (no global `-nAvg` back-stop slab):** At the two reflex boundary faces `f_start`, `f_end` of sector `S_a`, close `C_a(v)` using the shared pool vertices `V0 = BasePoint(v)` and `V_f = ShiftedFacePoint(v, f)` (`vPos + d * n_f`), together with the sector's adjacent `EdgeCap` boundary edge `[V0, V_f]`. Each closing wall lies on the vertical plane spanned by `V0`, `V_f`, and the sector's reflex boundary direction (meeting `Q(f)` cleanly along the exact shared prism column edge `[V0, V_f]` without penetrating `Q(f)` or `W(e)` with a `backStop` slab).
  4. **Exact closure + positive-`Orient3d` validation:** Validate the same half-edge closure (each pool edge twice, opposite orientation) and strict positive `Orient3d` per sector `C_a(v)` before append; fall back per-vertex to Tier 3 on any failure.
- **Piece-reduction upper bound:** `Tier1 + MixedConvexLike` covers **100% of corners** on `CubeSphere16_Out` (`44.9%` `CornerSlab` / `93.4%` all-corner pieces) and `N2114_1030101_Out` (`45.5%` `CornerSlab` / `88.8%` all-corner pieces), and `23.6%` of corners (`11.5%` slab / `15.9%` all-corner) on `WaveSheet24x24_DS`.

##### B. `Saddle` Corners (`73.8%` of `WaveSheet24x24_DS` = `34.8%` slab / `56.4%` all-corner pieces)

- **Why `rhs = 0` on convex edges CANNOT work at smooth `K < 0` saddles (`WaveSheet` interior saddles, `Torus` inner equator):**
  On `z = 0.2(x^2 - y^2)` at `v = (0, 0, 0)` on the `+z` side, the **convex** ridge edges along `±x` bend *toward* `+nAvg` (`dir_{±x} = (±0.9806, 0, +0.1961)`), so the corner apex `p* = (0, 0, 1.039)` satisfies `dir_{+x} . p* = dir_{-x} . p* = +0.2038 > 0`. Clipping `C(v)` by `dir_{±x} . p <= 0` yields `z <= 0` (empty polytope). Therefore, `rhs = 0` on convex edges is geometrically infeasible at `K < 0` saddles.
- **Concrete construction — Matched-Plane `s_e` Trimming:**
  For each convex edge `e = (u, v)` at a saddle corner, compute the exact positive trim distance `s_e(v) = max(0, max_{p ∈ OuterCap(v)} dir_e . p)` (where `OuterCap(v)` is the sector/umbrella outer cap bounded by shifted face + bevel planes). When both endpoints satisfy `s_e(u) + s_e(v) < (1 - margin) * lenNorm(e)` (e.g. `margin = 0.1`):
  - Clip `W(e)`'s start at `v` back to `dir_e . (x - vPos) >= s_e(v) * dWork`,
  - Clip `C(v)` on `e` to `dir_e . (x - vPos) <= s_e(v) * dWork`,
  - Evaluate both faces through the **same shared pool plane `ShiftedEdgeCap(e, v, s_e(v))`** so `W(e)` and `C(v)` meet on a single shared vertex loop at `s_e(v)` and cancel **bit-for-bit** in `CancelExactOppositeTriangles` with zero overlap slab!
- **Measured `s_e(u) + s_e(v) < lenNorm` proof on `WaveSheet` (`origin/master` `fe6e3a2f`, `MiteredOffsetCornerClassifier`):**

| Case | Saddle corners | Convex edges touching saddles | Feasible `< lenNorm` | Strictly feasible `< 0.9 * lenNorm` | Ratio `(s_e(u)+s_e(v))/lenNorm` (median / p95 / max) | Saddle corners 100% edge-feasible |
|---|---:|---:|---:|---:|---|---:|
| `WaveSheet8x8_DS` | 62 | 130 | **130 / 130 (100.0%)** | **130 / 130 (100.0%)** | `0.043` / `0.111` / **`0.121`** | **62 / 62 (100.0%)** |
| `WaveSheet16x16_DS` | 302 | 546 | **546 / 546 (100.0%)** | **546 / 546 (100.0%)** | `0.071` / `0.144` / **`0.200`** | **302 / 302 (100.0%)** |
| `WaveSheet24x24_DS` | 694 | 1,186 | **1,186 / 1,186 (100.0%)** | **1,186 / 1,186 (100.0%)** | `0.082` / `0.170` / **`0.224`** | **694 / 694 (100.0%)** |

- **Analytic coverage argument (resolution-independent `h -> 0` bound):**
  Along a convex edge `e = (u, v)` of length `h` sampled from a smooth surface with normal curvature `kappa_e`, the edge chord direction `dir_e` tilts toward `+n` by `(1/2) |kappa_e| h + O(h^2)`. Because `||p*|| = O(1)` (bounded by `MiterLimit`), the normalized projection is `s_e(v) = dir_e . p* ≈ (1/2) |kappa_e| h` while `lenNorm(e) = h / d`. The trim fraction:
  $$\frac{s_e(u) + s_e(v)}{\text{lenNorm}(e)} \approx c \cdot |\kappa_e| \cdot d$$
  (with `c <= 2` on bounded-aspect triangles) is **independent of mesh spacing `h -> 0`**, which explains the measured saturation `0.121 -> 0.200 -> 0.224` converging near `2 |kappa| d ≈ 0.247` on `z = 0.25 sin(pi x) cos(pi y)` at `d = 0.05`. Consequently, `s_e(u) + s_e(v) < (1 - margin) * lenNorm` holds uniformly across arbitrarily fine tessellations whenever the offset distance stays strictly below the local principal radius of curvature (`d < R_min = 1 / |kappa|`, i.e., before the medial axis / focal surface). Where a sharp fold or medial-axis contact violates `s_e(u) + s_e(v) < 0.9 * lenNorm`, that edge falls back cleanly to Tier 3.
- **Two open trade-offs explicitly flagged for the Stage-1 cross-model brainstorm:**
  1. *Reflex edges with `posReflProj > 0` on `WaveSheet24x24_DS`:* Unlike `CubeSphere16_Out` and `N2114` (`posReflProj = 0` everywhere), `WaveSheet24x24_DS` has `834` mixed/saddle corners with `reflEdges(1: 60, 2: 382, 3+: 392)`, `reflSectors(1: 60, 2+: 774)`, and **`478 / 834` corners where a reflex edge has `dir_{e_r} . p* > 0` (max `0.2706`)** along inflection diagonals. The brainstorm must decide how a reflex sector boundary behaves when `dir_{e_r} . p* > 0` (e.g., whether reflex sectors close onto `Q(f)` at a matching positive `s_r` or stay clipped to the sector's `Q(f)` plane without intruding into the reflex neighbour).
  2. *Face prism `Q(f)` side-wall interface at `s_e > 0`:* Moving `W(e)`'s start from `v` to `v + s_e * d * dir_e` means `C(v)` covers `[0, s_e]` along `e` and `W(e)` covers `[s_e, lenNorm - s_e']`. On `Q(f)`'s side wall along `e`, the brainstorm must choose between (a) splitting `Q(f)`'s side-wall quad at the shared pool points `v + s_e * d * dir_e` and `v + s_e * d * dir_e + d * n_f` (so `Q(f)`–`C(v)` and `Q(f)`–`W(e)` both cancel bit-for-bit, zero `Prism-CornerOuter` splits on the side wall), or (b) keeping `Q(f)` unsplit and letting `ExactMeshBoolean` resolve the coplanar side-wall touch (simpler code, zero `CornerSlab`, small residual `Prism-CornerOuter`).
- **Piece-reduction upper bound:** `Tier1 + MixedConvexLike + Saddle` covers **`97.4%` of corners (`916/940`), `46.2%` `CornerSlab`, and `72.3%` all-corner pieces** on `WaveSheet24x24_DS` (leaving only `24` `Rim` corners = `0.5%` slab / `1.0%` all-corner).

- **Tier 3 (Explicit per-vertex fallback):** Any `!hasBackStop` / near-antiparallel thin-blade vertex (`#2062`, `#2363` Cause 3 — addressed in Step 4 `R3-A`), non-manifold cross-shell vertex (`#1956`, `vertUmbrellas[v].Count > 1`), open-sheet rim (`Rim`, `2.6%` of corners on `WaveSheet24x24_DS`), any edge violating `s_e(u) + s_e(v) < 0.9 * lenNorm`, or any candidate failing exact cap-match, half-edge closure, or pre-append `Orient3d` validation falls back per-vertex to existing `emit_vertex_corner_clipped`.

### 8.4 Exact Data Structures & Invariants

#### 1. Canonical Plane Table (`OffsetPlane` & `PlaneKey`)

All Stage-1 construction runs in the normalized work frame (`workVerts`, `dWork`, `faceNormal`, `patchId`). Every plane is defined purely from geometry (never `triId`, `vertId`, or hash-table iteration order):

| Plane Kind | Normal `n` (unit, canonical) | Anchor / `rhs` | Shared Between |
|---|---|---|---|
| `ShiftedFace(patchKey, side)` | `side * faceNormal[rep(patchId)]` | Local `rhs = +1.0` at any incident `v` on the patch. For cross-vertex clipping at split vertex `M`: **`SplitPlane(P_B, M)`** evaluated at `M` itself (`0` ULP relative drift, `<= 2 * ulp(|M| + |p_B|)` absolute); a shared patch anchor is allowed **only** on exact-coplanar patches (`ExactPredicates.Orient3d == 0` across all patch vertices, §8.3.3). | `Q(f)`, `W(e)`, `C(v)` (and cross-vertex clipped wedges) |
| `EdgeBevel(edgeKey, side)` | canonical `normalize(n_lo + n_hi)` (or `n_lo x edgeUnit` on razor fold, `#2051`) | `MiterLimit` (local at `u`, `v`) | `W(e)`, `C(u)`, `C(v)` |
| `EdgeCap(edgeKey, v)` | `normalize(workVerts[other] - workVerts[v])` | `0.0` (Tier 1 & `MixedConvexLike` convex edges) or matched `s_e(v)` (`Saddle`), non-coplanar edges only | `W(e)` end-cap at `v`, `C(v)` side face |
| `VertexBevel(v, umb, dir)` | canonical unit `clipDir` (sorted by `lex_compare_vec`) | `MiterLimit` | `C(v)` outer bevel faces |
| `OpenRim(bndEdge, v)` | `rimOut = normalize((side * nFace) x edgeUnit)`, flipped if `rimOut . (workVerts[opp] - vPos) > 0` (`L3105–3106`) | `0.0` | `Q(f)` rim, `C(v)` rim |

*(Coplanar deduplication note)*: Non-edge-adjacent coplanar triangles incident to `v` can carry distinct `patchId`s in `canonicalize_coplanar_normals` while `emit_vertex_corner_clipped` (`L3010`) merges them by `CoplanarDotThreshold`. `patchKey` at `v` must therefore group incident umbrella faces by the same canonical normal equivalence class (`CoplanarDotThreshold`, anchored to the lexicographically smallest normal) so `W(e)` and `C(v)` agree on distinct face planes.

**Determinism, iteration-order & `2^k` invariance rules:**
- **Zero hash-table iteration dependence:** Emission order, polygon vertex loops, plane-clipping order, and fan anchors must **never** depend on `Dictionary` or `HashSet` iteration order. Every collection iterated during Stage 1 is either an indexed list populated in deterministic geometric/mesh order or explicitly sorted by canonical geometric/index key before iteration.
- Under an exact `2^k` power-of-two scale (`ScaleB`), `workVerts[v]` and `dWork` scale by exact `2^k`, normalized local coordinates `p_norm` are **bit-identical**, and `workVerts[v] + dWork * p_norm` scales by exact `2^k` bit-for-bit.
- All `long`-keyed dictionaries/sets use `PairKeys.Comparer` (enforced by `MeshMiteredOffsetTests_EdgeKeyHash`).

#### 2. Symbolic Shared Double Vertex Pool (`SharedOffsetVertexPool`) — No Coarse Radius Welding

Instead of a `1e-6 * d` Euclidean weld (which would collapse valid bevel pairs down to `s ~ 2e-7` at `L2809` and violate `ClampedBoxes_MatchTheShiftedFacesCutByEdgeAndCornerBevels`'s `1e-9` check at `MeshMiteredOffsetTests.cs:1813`), the pool uses **exact symbolic keys** with **single evaluation**:

- **Symbolic key variants** (all keyed strictly by canonical geometric entities, never triangle/vertex IDs):
  1. `BasePoint(v)` -> `workVerts[v]` (exact, `poolVid = 0`).
  2. `ShiftedFacePoint(v, patchKey, side)` -> `workVerts[v] + dWork * n_patch` (shared bit-for-bit by `Q(f)`, `W(e)`'s `d*n1`/`d*n2`, `C(v)`'s `EdgeCap` boundary, and `MixedConvexLike` reflex-sector prism-column closures).
  3. `EdgeMiterPoint(v, edgeKey, side)` -> `workVerts[v] + (dWork * miterRatio) * u` (canonical `lex_compare(n1, n2)` order from `#2051`; shared bit-for-bit by `W(e)` and `C(v)`).
  4. `EdgeBevelPoint(v, edgeKey, side, sideOfSmallNormal)` -> `workVerts[v] + dWork * (M * u ± s * w)` (canonical `#2051` order; shared bit-for-bit by `W(e)` and `C(v)`).
  5. `ClipPlaneTriple(canonicalPlaneA < canonicalPlaneB < canonicalPlaneC)` -> solved **once** via exact 3×3 linear solve in canonical plane-normal order (`lex_compare_vec`), used for cross-vertex endpoint-clipped wedge vertices `(EdgeCap(e, M), ShiftedFace, SplitPlane(P_B, M))` and saddle `ShiftedEdgeCap(e, v, s_e)` intersections. *(Interior outer-cap vertices of `C(v)` that lie on no `EdgeCap` or `Q(f)` column touch no other primitive and do not need cross-primitive pool entries.)*
- **Pipeline ordering & `TaggedConvexPoly` provenance:**
  - `ConvexPolyhedron` (`L3338`) currently tracks only `Verts` and `Faces` (not per-face `PlaneId`s or per-vertex defining `PlaneId` triples). PR 3a extends it (or adds an internal `PlaneTaggedPoly`) so every face carries its `PlaneId` and every created clip vertex carries its defining 3-plane key (with symbolic substitution for known `ShiftedFacePoint` / `EdgeMiterPoint` / `EdgeBevelPoint` corners on `EdgeCap` faces).
  - Stage 1 builds the shared plane table and evaluates edge wedges + corner candidates (Tier 1 / `MixedConvexLike` / `Saddle` / Tier 3 decision) **before** appending final triangles into `combined`, so `W(e)` and `C(v)` agree on whether each edge `e` cancels at `rhs = 0` or `s_e` before either emits triangles.

#### 3. Canonical Wall & Cap Triangulation (Bit-Exact Cancellation)

To avoid breaking existing `-n` side-wall cancellation and preserve permutation invariance + bevel-dart safety:

- **Prism-facing side quads (`Q(f)` side walls and `W(e)` side walls on both `+n` and `-n`):** Keep `append_canonical_quad` (matched bit-for-bit to `append_prism` at `L2733` / `L748`), pulling all 4 corner coordinates from `SharedOffsetVertexPool`. Because `append_prism` passes `(a - off, b - off, b, a)` on `-n` with `(idA, idB)`, keeping `append_canonical_quad` guarantees 100% `Q(f)`–`W(e)` cancellation on both `+n` and `-n`.
- **Polygonal caps (`W(e)` end-caps, `C(v)` `EdgeCap` faces, and clipped wedge caps):**
  1. First **deduplicate consecutive identical `poolVid`s and prune zero-area collinear vertices** (`Orient3d` / cross-product guard) so fanning can never emit a degenerate zero-area triangle that triggers `nonPositivePolyhedron = true` (`Cancel2ChainInternals.cs:351`).
  2. Choose the canonical fan anchor **`u_anchor`** (never from dictionary or vertex-ID order):
     - **Rule 1 (`V0` priority):** If `BasePoint(v)` (`V0 = workVerts[v]`) belongs to the cap loop (true for every unclipped `W(e)` end-cap and every `rhs = 0` `EdgeCap` face), ALWAYS anchor at `V0`. This guarantees bit-exact cancellation across reversed cyclic loops AND preserves 1-ULP-concave bevel-fallback darts (`[0, d*n1, (d*M)*u, d*n2]`, cf. `Cancel2ChainInternals.cs:370`) without ever inverting a dart triangle.
     - **Rule 2 (non-`V0` clipped caps):** If `V0` is not on the cap (e.g. a wedge cap clipped away from `v` by `SplitPlane(P_B, M)` or trimmed to `s_e > 0`), anchor at `argmin_i lex_compare_vec(WorkPos[u_i])` (purely geometric, 100% invariant under vertex-ID and triangle-ID permutations and reversed loop orientation).
  3. Both clipped and unclipped `emit_edge_wedge` emit through this single `poolVid`-anchored polygon emitter, removing the parallel `CreateExtrudedPrism` vs hand-triangulated wedge divergence (**Root Cause F**).

#### 4. Handling Edge Cases

| Edge Case | Behavior under `R2-B'` |
|---|---|
| **Bevel clamping (`MiterLimit`)** | `EdgeBevel(e, side)` is shared by `W(e)` and `C(u), C(v)` via `EdgeBevelPoint` symbolic keys. If `VertexBevel` (Step 3a/3b/6) does not strictly cut `W(e)`'s cap, the beveled end-cap cancels bit-for-bit at `rhs = 0`. If `VertexBevel` strictly cuts `W(e)`'s cap (e.g. `Cyl(16)` at `ML = 1.1`), the cap-match guard detects the mismatch and retains Tier-3 fallback on that corner — never opening a `#2213` crack. |
| **Mixed (`MixedConvexLike`) & `Saddle` corners** | `MixedConvexLike` corners partition `U(v)` across reflex edges into convex sectors `S_a` (keeping `rhs = 0` caps on convex edges and closing reflex boundaries onto `Q(f)` via shared `[V0, v + d * n_f]` columns). Smooth `K < 0` `Saddle` corners use matched-plane `s_e` trimming (`ShiftedEdgeCap(e, v, s_e)`) whenever `s_e(u) + s_e(v) < 0.9 * lenNorm`, falling back per-vertex to Tier 3 otherwise (details finalized in Stage-1 brainstorm). |
| **Open-sheet flush rims (`#2062`, `WaveSheet` border)** | `OpenRim(bndEdge, v)` includes the sign-flip guard `if (rimOut . (opp - vPos) > 0) rimOut = -rimOut`. Open-sheet `Rim` vertices (`2.6%` of `WaveSheet24x24_DS`) fall back per-vertex to Tier 3. Thin blades (`t <= 1e-6`, `#2062`) remain refused until Step 4 (`R3-A`). |
| **Tiny `d` (`#2145`, `d = 1e-12 * extent`)** | Normalized local coordinates stay `O(1)`; `WorkPos` is computed once in the pool; every corner candidate validates both half-edge closure and strict positive `Orient3d` **before** appending to `combined`, so any `d`-collapse falls back cleanly per-vertex to Tier 3 (instead of setting `nonPositivePolyhedron = true` and forcing a whole-mesh two-mesh fallback). |
| **Non-manifold touching shells (`#1956`, `vertUmbrellas[v].Count > 1`)** | Manifold vertices (`vertUmbrellas[v].Count == 1`) participate; non-manifold multi-umbrella vertices (where cross-shell wedges bridge `uiA != uiB` with `partnerNormals`) fall back to Tier 3 so separate touching solids never cross-weld across a gap. |
| **Coplanar patches (`patchId`)** | Internal flat-patch edges (`patchId[t_1] == patchId[t_2]`) are excluded from `EdgeCap` planes; non-adjacent coplanar triangles at `v` share one canonical `patchKey` normal class; cross-vertex patch anchoring requires exact `Orient3d == 0` (§8.3.3). |

### 8.5 Effect on Pinned Outputs, Rounding Output & Existing Tests

Because `R2-B'` eliminates `CornerSlab` overlap intersections inside `ExactMeshBoolean` and unifies vertex coordinates across prisms, wedges, and corners, **not only exact mesh hashes (`MeshSha256`) and provenance assertions will change — downstream `MeshRoundingRepair` triangulation/output and non-exact-frame similarity tolerances (`Similarity.All()` on rotated/non-`2^k` frames) may also shift within geometric tolerance**, while the **geometric solid is preserved (and improved on `#2363` / off-plane slab cases)** and exact `2^k` frames remain bit-identical (`Invariance.Difference == ""`):

| Test / Output Family | Bit-Identical or Updated? | Reason & Expected Delta |
|---|---|---|
| **Convex `Inward` fast path** (`box_in_ml4`, `cyl16_in_ml15`, `wedge_in_ml15`, `ConvexCone`) | **Bit-identical** (unchanged hashes) | Bypasses Stage 1 completely (`try_convex_inset`). |
| **Open PR `#2424` (if merged before Step 3)** (`CubeSphere8/12/16_DS`, `Icosphere`, `Torus`, `TwoSpheres ev=6..12`) | **Bit-identical** on 100%-interior closed smooth meshes (`CubeSphere8/12_DS`, `Icosphere`, `Torus`); **cleaner** on `#2424` border rings (`CubeSphere16_DS`'s 12 rejected vertices + `TwoSpheres`) | `#2424` skips `emit_vertex_corner_clipped` at interior core vertices; border-ring corners benefit from `R2-B'`. |
| **`MeshMiteredOffsetOracleTests.cs:463` & `L475`** (`Provenance_BoxOutward` asserting `prov.CornerOverlapSlabTris > 0`, and `WaveSheet4x4_DS`) | **Updated in PR 3b** | `L463` explicitly asserts `Box_Out` has `CornerOverlapSlabTris > 0`; under Tier 1, `Box_Out` has `CornerOverlapSlabTris == 0`. Update `L463` to assert `== 0` (and keep a Tier-3 / rim case verifying `CornerOverlapSlabTris` provenance tagging still works). |
| **`PolyhedraCount` assertions** (`MeshMiteredOffsetTests.cs`: `L1771`, `L1964` `DoubleSided_OpenFanAroundOneVertex`, `L2066` `RazorFold_DoubleSided_IsTheSlabExtendedByTheClampedMiter`, `L2203`) | **Unchanged** on Tier-1/Tier-3 shapes; **check sector count** if `MixedConvexLike` emits `m > 1` sector cells per vertex | `L1964` keeps `PolyhedraCount == 13` because `OpenRim`-truncated caps fall back to Tier 3 via the cap-match guard. If a `MixedConvexLike` vertex splits into `m` sector polyhedra, verify none of the four pinned `PolyhedraCount` tests contain mixed vertices (all four are strictly convex or open-rim). |
| **`Cancel2Chain.cs` 10 distinct pinned SHA-256 hashes (`Outward` & `DoubleSided`)**: `box_out_ml4`, `box_out_ml15`, `box_dbl_ml15`, `cyl16_out_ml15`, `wedge_out_ml15`, `wedge_dbl_ml15`, `twinbox_out_ml15`, `boxcyl_out_ml15` (checked at `L88` & `L154`), `Nightly_Seeds1030101And1030113` (2 seeds) *(note: `rotbox_out_ml15` at `L128` is volume-checked only, not hash-pinned)* | **Re-pinned** (and possibly 1-ULP shifted in PR 3a if `W(e)` switches from `(d * miterRatio) * u` to `vPos + d * (miterRatio * u)` — verified against Step 0 oracle before re-pinning) | Eliminating `CornerSlab` removes thousands of internal boolean intersections, changing boolean triangle ordering, `MeshRoundingRepair` rounding decisions, and simplification order while preserving exact solid volume/area (`< 1e-12` on polyhedral solids `box`/`wedge`/`twinbox`). |
| **`MeshRoundingRepair` & non-exact-frame `Similarity.All()` tolerances** | **May shift within tolerance** (must stay well within existing geometric bounds; exact `2^k` frames stay bit-identical) | Fewer arrangement splits change the rounding graph and coplanar simplification trace on rotated/non-`2^k` frames. |
| **`Cancel2ChainInternals.cs` counters** (`CancelledTrianglePairs`, `BooleanPieces`, `BooleanPatches`) | **Improved** (more cancelled pairs, fewer pieces & patches) | Every cancelled `W(e)`–`C(v)` end-cap adds `2–4` pairs to `CancelledTrianglePairs` and removes `CornerSlab` pieces. Existing bounds stay satisfied (and can be tightened). |
| **Nightly `#2363` R2 chains** (`1013602`, `1013644`, `1013652`, plus new `MakeDoubleSplitHipRoof` test) | **Fixed** (`Failed` -> `CLEAN`) in PR 3a | Split-vertex plane evaluation + multi-hop crease propagation removes `5e-10` double-split cap slivers and crease steps. |
| **`EdgeKeyHash` & power-of-two scale tests** (`FarFromOrigin_PowerOfTwoScales_GiveTheScaledResultBitForBit`, `SimilarityAll_Wedge_BitIdenticalAtPowerOfTwo`) | **Must stay bit-identical** | `PairKeys.Comparer` everywhere; exact `2^k` invariance (`Invariance.Difference == ""`) enforced as a hard gate. |

### 8.6 Oracle & Verification Gates (Required for Every `R2-B'` PR)

No `R2-B'` PR may re-pin a hash or merge without passing **every** check below:

1. **Exact Convex Reference Oracle (`MiteredOffsetOracle.CheckConvexReference`):**
   - Run on **genuinely convex** un-beveled solids (`RotBox`, `Cyl(16/32)` at `ML = 4.0`, convex prisms, convex-hull sphere / subdivided `Icosphere Outward`):
     - Volume and surface area match `BuildConvexReference` within `relVolAreaTol <= 1e-5` (polyhedra `< 1e-10`),
     - Two-sided surface distance `< 1e-4 * d`,
     - **Zero off-plane notch facets:** `MaxOffPlaneDist < 1e-6 * d` (note: `Sphere3Generator_NormalizedCube` has shallow reflex diagonals as noted in §2.1, so `CubeSphere Outward` is gated by `CheckSampledContainment` rather than `CheckConvexReference`).
2. **Sampled Containment Oracle (`MiteredOffsetOracle.CheckSampledContainment`):**
   - Must return `Passed == true` (`0` inside/outside/surface-distance violations) on:
     - All `Cancel2Chain.cs` shapes (`box`, `rotBox`, `cyl16`, `wedge`, `twin-box`, `box-cyl`, `N2114_1030101`, `N2114_1030113`),
     - **Explicit Tier-1 / Tier-3 mixed-boundary coverage:** `CubeSphere16_Out` (and `CubeSphere 8 / 12 / 16` across `Outward`, `Inward`, `DoubleSided`),
     - **`SeededSolid` bevel-limit sweep:** `N2114_1030101` and `N2114_1030113` at **`MiterLimit ∈ {1.0, 1.1, 1.5}`**,
     - `WaveSheet 8x8 / 16x16 / 24x24` (`DoubleSided`),
     - `Torus 12x8 / 24x12` (`Outward`, `Inward`, `DoubleSided`),
     - Tight-`MiterLimit` convex rims (`Cyl(16)` at `ML = 1.0, 1.1, 1.5`, `ClampedBoxes` at `ML = sqrt(3)*(1 - 5e-6)`),
     - All `#2363` Causes 1, 2, 4 reproducers (`MakeSubdividedHipRoof`, new `MakeDoubleSplitHipRoof`, nightly `1013602`, `1013621`, `1013644`, `1013652`),
     - All thin-wall / saddle / non-manifold / open-rim tests in `MeshMiteredOffsetTests*.cs`.
3. **Invariance, Determinism, Reuse & Cancellation:**
   - **`Invariance.Permuted` and `Similarity.All()` exact `2^k` bit-identity (`Invariance.Difference == ""`) on a mixed Tier-1 / Tier-3 mesh (`CubeSphere8_Out`)** as well as polyhedral (`wedge`, `box`) and smooth (`Torus`) meshes across `Outward`, `Inward`, `DoubleSided`,
   - Serial == parallel bit-identity, repeated `Compute()` instance reuse across modes/meshes, and cancellation + bit-identical post-cancel recovery,
   - Zero `Dictionary` / `HashSet` iteration dependence in emission, clipping, or fan-anchor selection.
4. **Provenance & Interleaved Performance Verification (Corrected Targets from Table 8.1b):**
   - Re-run `benchmarks/MeshMiteredOffsetProvenance` (including per-class corner attribution) before vs after against `origin/master` (same machine, interleaved):
     - **If Tier 1 is measured alone:** piece reduction is bounded above by **`4.3%` slab / `5.8%` all-corner** on `WaveSheet24x24_DS`, **`20.5%` / `40.5%`** on `CubeSphere16_Out`, and **`20.3%` / `38.9%`** on `N2114_1030101_Out` (`0` regressions on any case; `Box_Out` `CornerOverlapSlabTris == 0`).
     - **With `Tier 1 + MixedConvexLike`:** target eliminating `CornerSlab` across **100% of corners** on `CubeSphere16_Out` (upper bound `44.9%` slab / `93.4%` all-corner) and `N2114_1030101_Out` (upper bound `45.5%` slab / `88.8%` all-corner), plus `23.6%` of corners (`11.5%` / `15.9%`) on `WaveSheet24x24_DS`.
     - **With `+ Saddle` (`s_e` trimming):** target `97.4%` of corners (`46.2%` slab / `72.3%` all-corner upper bound) on `WaveSheet24x24_DS`, evaluated against the `#2464` `20 s` rule interleaved against `origin/master`.
5. **Hand-Applied Mutants (Listed in Each PR):**
   - **1-ULP single-piece pool drift mutant:** shift one shared pool vertex coordinate by `1 ULP` (`BitIncrement`) in **only one** emitted primitive (e.g., `C(v)`'s `EdgeCap` face but not `W(e)`'s end-cap) -> killed by `CancelledTrianglePairs` drop and `#2213` / `ZeroOffPlaneNotchFacets` / `CheckSampledContainment`.
   - Mutant disabling shared-pool lookup (recomputing per primitive) -> killed by `CancelledTrianglePairs` drop and `#2363` Cause 4 / `ZeroOffPlaneNotchFacets` on convex `Icosphere Outward`.
   - Mutant removing the cap-match guard (allowing `VertexBevel`-truncated caps at `rhs = 0`) -> killed by `Cyl(16) Outward` at `ML = 1.1` and `SeededSolid` at `ML = 1.0, 1.1`.
   - Mutant removing the pre-append half-edge closure check -> killed by synthetic open/reversed-edge candidate test.
   - Mutant removing `V0` priority on single-vertex caps -> killed by `Cancel2ChainInternals` bevel-fallback dart test (`L370`) and end-cap cancellation count.
   - Mutant skipping positive-`Orient3d` pre-append guard -> killed by shallow-dome / tiny-`d` regression tests.

### 8.7 Restaged Work Plan (Post `#2497` Cross-Model Check)

> Note (2026-12-09): Following the GX brainstorm measurement spike (§8.8.1–§8.8.4) and exact Aurenhammer–Walzl rational audit (§8.8.5–§8.8.7), the owner finalized **Saddle Contract A** and restaged the immediate next PR to **C1 strictly convex (`Tier1`) only**; see **§8.8.9** below for the binding 2026-12-09 scope, output contract, and PR sequence.

Because Table 8.1b shows Tier 1 alone reaches at most `5.8%` of pieces on `WaveSheet24x24_DS` and `38.9–40.5%` on `CubeSphere16_Out` / `N2114_1030101_Out`, implementation is **restaged** so no pool infrastructure is built before the mixed/saddle design is settled:

1. **Stage 0 (Done in `#2497` — zero library code):**
   - Corner classification + per-class piece attribution spike (`MiteredOffsetCornerClassifier`, integrated into `benchmarks/MeshMiteredOffsetProvenance`, verified 1-to-1 with `mismatches=0` across all 8 corpus cases) + concrete `MixedConvexLike` and `Saddle` sketches in §8.3.4.
2. **Stage 1 (Next — short cross-model brainstorm before any library code):**
   - Review and lock the `MixedConvexLike` normal-cone sector construction (prism-column `[V0, v + d * n_f]` reflex closure) and the `Saddle` matched-plane `s_e` trimming design, resolving the two `WaveSheet24x24_DS` trade-offs in §8.3.4 (`posReflProj > 0` reflex boundaries and `Q(f)` side-wall splitting at `s_e`).
   - Decide explicitly whether **Tier 1 alone** (`PR 3b`) is worth shipping as a standalone intermediate PR (for the `~40%` piece slice on `CubeSphere16_Out` / `N2114`) or should be built together with `MixedConvexLike` (`100%` of corners on both).
3. **Stage 2 — PR 3a (`Shared Symbolic Pool & Split-Vertex Wedge Emitter`, `R2`, `F`):**
   - Introduce `OffsetPlane`, `SharedOffsetVertexPool` (symbolic keys, zero `1e-6` radius welding), `PlaneTaggedPoly`, and the canonical cap emitter (`V0`-priority + `argmin(lex(WorkPos))` on non-`V0` caps; `append_canonical_quad` kept on prism-facing side quads; zero dictionary iteration order).
   - Unify unclipped and clipped `emit_edge_wedge` onto the shared pool + add multi-hop crease propagation using **split-vertex plane evaluation `SplitPlane(P_B, M)`** (and exact-coplanar `Orient3d == 0` patch anchors only), closing `#2363` Causes 2 & 4.
   - Keep `emit_vertex_corner_clipped` unchanged in PR 3a; verify any 1-ULP hash shift against Step 0 oracle and update `EdgeKeyHash` checks if any new `long`-keyed maps are added.
4. **Stage 3 — PR 3b (`Shared-Wall Convex & Mixed-Sector Corners`, scoped per Stage-1 decision):**
   - Reorder Stage 1 to evaluate corner candidates before emission; implement direct-`EdgeCap` Tier-1 convex corners (with exact cap-match, half-edge closure, and positive-`Orient3d` pre-append proofs) and — if Stage 1 folds them together — `MixedConvexLike` normal-cone convex-sector corners.
   - Re-pin `Cancel2Chain.cs` hashes and update `MeshMiteredOffsetOracleTests.cs:463` under full §8.6 oracle & invariance verification (`CubeSphere16_Out` containment, `SeededSolid` `ML ∈ {1.0, 1.1, 1.5}`, `CubeSphere8_Out` `Permuted` + `2^k` bit-identity); measure interleaved against `origin/master`.
5. **Stage 4 — PR 3c (`Matched-Plane s_e Saddle Corners`, `#2464 WaveSheet`):**
   - Implement the Stage-1-chosen `Saddle` construction targeting the `73.8%` saddle corners (`34.8%` slab / `56.4%` all-corner) on `WaveSheet24x24_DS`, and measure the full `#2464` corpus (`WaveSheet 8/16/24`, `CubeSphere 8/12/16`, `SeededSolid 1030101/1030113`) interleaved against `origin/master` with Step 0 oracle on every result.

---

### 8.8 GX Brainstorm Measurement Spike Results (2026-12-09, Zero Library Code)

Following the Stage-1 cross-model brainstorm on `#2497`, the owner approved a four-part measurement spike (zero changes in `mesh_ops/`) to decide (a) whether Voronoi-cone **C1** (`C(v) = P_v ∩ {n_i · q <= 1} ∩ bevels ∩ miter clamp`, `rhs = 0`, no back-stop, snapped to `[BasePoint(v), v + d·n_f, emit_edge_wedge miter/bevel]`) is sound at mixed vertices, and (b) what happens to the saddle contract on `WaveSheet24` when saddle corners are omitted.

All four measurements are reproducible with zero library code via `tests/geometry3Sharp.Tests/Harness/MiteredOffsetC1Spike.cs` and:
```bash
dotnet build benchmarks/MeshMiteredOffsetProvenance/MeshMiteredOffsetProvenance.csproj -c Release
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-pv
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-mixed --case CubeSphere16_Out --reps 3
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-mixed --case N2114_1030101_Out --reps 3
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-mixed --case N2114_1030113_Out --reps 3
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-saddle --reps 3
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-drift
```

#### 8.8.1 Exact `BigInteger` Voronoi-Cone Classification (`P_v = {0}`, Zero Tolerance)

For each emitted corner umbrella `U(v)`, `ClassifyVoronoiConeExact` converts exact edge differences `u_i = workVerts[w_i] - workVerts[v]` bit-exactly from IEEE-754 doubles into `BigInteger` vectors (zero tolerance) and tests `P_v = {q ∈ R^3 : u_i · q <= 0 ∀ i}` via exact Minkowski-Weyl extreme rays (`rank <= 2` subspace or `±(u_i × u_j)`), machine-certifying every `P_v = {0}` result with an exact `BigInteger` Farkas dual certificate (size-4, size-5, or size-6 positive basis proving `0 ∈ int(conv{u_i})`). We also ran the exact solver on `double`-normalized `dir_e = (w_i - v).Normalized` to measure floating-point normalization error:

| Case | Emitted corners | `Saddle` corners | Exact `P_v = {0}` (`exactDiff`, Farkas-certified) | `P_v != {0}`: strict interior / boundary-only | `P_v != {0}`: positive-side ray (`s·nAvg·r > 0`) / opposite-side-only | `P_v ∩ {+side} = ∅` (`P_v={0}` + opp-side-only) | `exactDiff` vs `dblNorm` disagreements | `MixedConvexLike` (`P_v={0}` / pos-side) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `WaveSheet8x8_DS` | 92 | 62 | **30 / 62 (48.4%)** (`30/30` cert) | 16 / 16 | **12** / **20** | **50 / 62 (80.6%)** | **4** | 20 (`0` / `20`) |
| `WaveSheet16x16_DS` | 404 | 302 | **90 / 302 (29.8%)** (`90/90` cert) | 176 / 36 | **94** / **118** | **208 / 302 (68.9%)** | **4** | 60 (`0` / `60`) |
| **`WaveSheet24x24_DS`** | **940** | **694** | **294 / 694 (42.4%)** (`294/294` cert) | **378 / 22** | **160 / 240** | **534 / 694 (76.9%)** | **16** | 140 (`0` / `140`) |
| `CubeSphere16_Out` | 1,352 | 0 | 0 | — | — | — | 0 | 716 (`0` / `716`) |
| `N2114_1030101_Out` | 1,209 | 0 | 0 | — | — | — | 0 | 642 (`0` / `642`) |

**Key findings:**
1. Only **`29.8%–48.4%`** of `WaveSheet` `Saddle` corners (`294 / 694 = 42.4%` on `WaveSheet24x24_DS`) have exact `P_v = {0}`. Another `240 / 694` (`34.6%`) have `P_v != {0}` strictly on the **opposite side `-s` only** (giving `534 / 694 = 76.9%` with `P_v ∩ {+side} = ∅`), while **`160 / 694` (`23.1%`)** still have a genuine positive-side Voronoi ray (`P_v ∩ {+side} != ∅`) despite a convex-edge apex bulge.
2. Normalizing `dir_e` in `double` before the exact test **misclassifies 16 vertices** on `WaveSheet24x24_DS` (`4` on `8x8` and `16x16`); exact unnormalized `BigInteger` `w_i - v` is required.
3. `100%` of `MixedConvexLike` corners (`716/716` on `CubeSphere16_Out`, `642/642` on `N2114_1030101_Out`, `140/140` on `WaveSheet24x24_DS`) have `P_v != {0}` with a strict positive-side ray.

#### 8.8.2 Scratch C1 Prototype (`CubeSphere16_Out`, `N2114_1030101_Out`, `N2114_1030113_Out`)

Using `MeshMiteredOffset.append_prism`, `emit_edge_wedge`, `ConvexPolyhedron`, `CancelExactOppositeTriangles`, and `ExactMeshBoolean` directly, interleaved (median of 3 reps) against `MeshMiteredOffset` with `SimplifyFlatRegions = false` (note: `master` with `SimplifyFlatRegions = false` also runs post-boolean distance/cleanliness checks [`~0.5–1.5 s` out of `15–25 s`], whereas the prototype stops after `ExactMeshBoolean.Compute()`; baseline legacy harness parity `delta = -668 / +446 / -460` pieces `< 0.15%`, identical `CancelledPairs = 16,200 / 15,556 / 15,556`, `nonPos = False`):

| Case & Mode | C1 succeeded (`fb` / `unsnapSlab`) | Total pieces (`Δ%`) | `CornerSlab` removed (`% tot`) | `CornerOuter` removed (`% tot`) | `CancelPairs` | Interleaved ms (`master -> proto`, speedup) | `ExactMeshBoolean` & Oracle | Exact `SymDiff` volume (`Old\New` / `New\Old`) |
|---|---|---|---|---|---|---|---|---|
| **`CubeSphere16_Out` — `C1Tier1Only`** | **636/636** (`0` / **`0`**) | `460,376 -> 290,368` (**`-36.9%`**) | `-86,741` (**`-18.8%`**) | `-89,351` (**`-19.4%`**) | `16,200 -> 23,432` (`+7,232`) | `25,211 -> 12,165 ms` (**`2.07×`**) | **`Success`, `PASS`**, `minVtxD/d = 1.0000`, `0` notches | **`1.30e-10`** (`4.71e-11` / `8.28e-11`, `relV = 6.45e-12`, pure rounding film `maxD <= 3.5e-7`) |
| **`CubeSphere16_Out` — `C1MixedOnly`** | 716/716 (`0` / **`4,676`**) | `460,376 -> 281,838` (`-38.8%`) | `-87,836` (`-19.1%`) | `-96,067` (`-20.9%`) | `16,200 -> 17,472` (`+1,272`) | `21,627 -> 15,014 ms` (`1.44×`) | **`FAIL` (`1,435` vertices at `dist = 0*d`!)** | `1.55e-8` (`1.34e-8` / `2.07e-9`, `relV = 2.04e-9`) |
| **`CubeSphere16_Out` — `C1Tier1AndMixed`** | 1,352/1,352 (`0` / **`4,676`**) | `460,376 -> 111,830` (`-75.7%`) | `-175,213` (`-38.1%`) | `-185,727` (`-40.3%`) | `16,200 -> 24,704` (`+8,504`) | `21,879 -> 5,306 ms` (`4.12×`) | **`FAIL` (`1,435` vertices at `dist = 0*d`!)** | `1.56e-8` (`1.35e-8` / `2.11e-9`, `relV = 2.06e-9`) |
| **`N2114_1030101_Out` — `C1Tier1Only`** | **567/567** (`0` / **`0`**) | `464,342 -> 288,072` (**`-38.0%`**) | `-90,821` (**`-19.6%`**) | `-83,389` (**`-18.0%`**) | `15,556 -> 21,860` (`+6,304`) | `15,604 -> 7,704 ms` (**`2.03×`**) | **`Success`, `PASS`**, `minVtxD/d = 1.0000`, `0` notches | **`2.36e-10`** (`3.08e-11` / `2.05e-10`, `relV = 8.52e-11`, pure rounding film `maxD <= 1.26e-6`) |
| **`N2114_1030101_Out` — `C1MixedOnly`** | 642/642 (`0` / **`3,918`**) | `464,342 -> 291,406` (`-37.2%`) | `-90,860` (`-19.6%`) | `-85,170` (`-18.3%`) | `15,556 -> 17,026` (`+1,470`) | `15,871 -> 12,343 ms` (`1.29×`) | **`FAIL` (`RoundingNotClean`)** | n/a (boolean failed rounding repair) |
| **`N2114_1030101_Out` — `C1Tier1AndMixed`** | 1,209/1,209 (`0` / **`3,918`**) | `464,342 -> 117,654` (`-74.7%`) | `-180,002` (`-38.8%`) | `-168,941` (`-36.4%`) | `15,556 -> 23,330` (`+7,774`) | `16,060 -> 5,337 ms` (`3.01×`) | **`FAIL` (`RoundingNotClean`)** | n/a (boolean failed rounding repair) |
| **`N2114_1030113_Out` — `C1Tier1Only`** | **567/567** (`0` / **`0`**) | `462,588 -> 288,614` (**`-37.6%`**) | `-92,620` (**`-20.0%`**) | `-78,327` (**`-16.9%`**) | `15,556 -> 21,860` (`+6,304`) | `15,055 -> 7,351 ms` (**`2.05×`**) | **`Success`, `PASS`**, `minVtxD/d = 1.0000`, `0` notches | **`2.23e-10`** (`3.55e-11` / `1.88e-10`, `relV = 7.26e-11`, pure rounding film `maxD <= 1.34e-6`) |
| **`N2114_1030113_Out` — `C1MixedOnly`** | 642/642 (`0` / **`3,918`**) | `462,588 -> 290,448` (`-37.2%`) | `-90,800` (`-19.6%`) | `-84,339` (`-18.2%`) | `15,556 -> 17,026` (`+1,470`) | `14,928 -> 12,026 ms` (`1.24×`) | **`FAIL` (`RoundingNotClean`)** | n/a (boolean failed rounding repair) |
| **`N2114_1030113_Out` — `C1Tier1AndMixed`** | 1,209/1,209 (`0` / **`3,918`**) | `462,588 -> 119,482` (`-74.2%`) | `-181,288` (`-39.2%`) | `-162,970` (`-35.2%`) | `15,556 -> 23,330` (`+7,774`) | `15,545 -> 5,769 ms` (`2.69×`) | **`FAIL` (`RoundingNotClean`)** | n/a (boolean failed rounding repair) |

**Decisive finding on C1 at mixed vertices:**
- **C1 on `Tier1` (`C1Tier1Only`) is 100% sound and already gives a `~2.0×` Stage 1+2 speedup:** `unsnapSlab = 0` on every single Tier-1 corner, `100%` of `W(e)`–`C(v)` end-caps cancel bit-for-bit (`+6,304` to `+7,232` cancelled pairs), `CornerSlab` and `CornerOuter` pieces drop by `-36.9%` to `-38.0%`, `minVtxD/d = 1.00000`, `oracle = PASS`, and `SymDiff = 1.3e-10..2.4e-10` (pure `SafeRounding` film; `relV <= 8.5e-11`).
- **Plain C1 at `MixedConvexLike` vertices FAILS correctness on all three targets** (`1,435` vertices at `dist = 0*d` on `CubeSphere16_Out`, `RoundingNotClean` on both `N2114` seeds with `"1 components kept that the bound took as thin (scale disparity); 2–4 intersecting pairs, 2–4 degenerate triangles"`). The smoking gun is **`unsnapSlab = 4,676` (`CubeSphere16_Out`) and `3,918` (`N2114`)** vs `0` on `Tier1`: because C1 intersects all face planes including reflex neighbours across reflex edges, `C(v)`'s `EdgeCap` faces are truncated (`convCapMatchOk = 0%`), creating unsnapped `q_cut` vertices that sit `±0.5–1 ULP` off `W(e)`'s end-cap / `Q(f)`'s wall at `rhs = 0` — re-opening `#2213` `0*d` air slits and `1-ULP` rounding slivers.
- **Implication for the owner's decision:** Plain C1 MUST fail closed whenever `unsnapSlab > 0` (the exact cap-match guard), which keeps the clean `~2.0×` Tier-1 win. Capturing the second half (`4.1×` on `CubeSphere16_Out`, `3.0×` on `N2114`) requires eliminating `unsnapSlab > 0` on mixed edges — either via **C2 convex-sector partitioning** (no cross-reflex truncation on convex edges, so `unsnapSlab = 0` on convex caps) or by **splitting `W(e)`'s end-cap / `Q(f)`'s wall at the shared `ClipPlaneTriple` vertex `q_cut`** so the truncated cap still cancels bit-for-bit.

#### 8.8.3 Lost Saddle Miter Fill on `WaveSheet24x24_DS` (Does It Lie Entirely Above `d`?)

Comparing `solidOld` (legacy `WaveSheet24x24_DS`, `Vol = 0.45644833`) against three saddle-omission rules (interleaved 3 reps; `lost = ExactMeshBoolean(old, new, Difference)`, `gained = ExactMeshBoolean(new, old, Difference)`):

| Omission Rule | Corners omitted | Pieces (`old -> new`) | Interleaved ms (`speedup`) | `Vol(lost)` (`% of old`, per saddle) | `Vol(gained)` | `lost` `dist / d` (`min` / `p01` / `med` / `max`) | `lost` samples `< 0.999*d` | Entirely above `d`? & Oracle |
|---|---:|---|---|---:|---:|---|---:|---|
| **`WaveSheet8x8_DS` `[PvZero]`** | 30 | `72,882 -> 55,666` (`-23.6%`) | `2,207 -> 1,374 ms` (`1.61×`) | `2.21e-11` (`0.0000%`, `7.4e-13`) | `8.77e-12` | `0` / `1.000` / `1.0007` / **`1.0541`** | `37 / 5,138` | **No** — `FAIL` (2 `0*d` interior pinholes) |
| **`WaveSheet16x16_DS` `[PvZero]`** | 90 | `329,078 -> 276,984` (`-15.8%`) | `7,513 -> 6,156 ms` (`1.22×`) | `3.29e-10` (`0.0000%`, `3.7e-12`) | `3.68e-10` | `0.9982` / `1.000` / `1.0002` / **`1.0102`** | `2 / 11,177` | **No** (`2` samples at `0.9982*d`) — oracle `PASS` (`0` interior notches) |
| **`WaveSheet24x24_DS` `[PvZero]`** (exact `P_v={0}`) | **294** | `794,744 -> 615,616` (**`-22.5%`**) | `18,569 -> 13,780 ms` (**`1.35×`**) | **`6.34e-11`** (`0.0000%`, `2.2e-13`) | `1.11e-10` | `0` / `1.000` / `1.00004` / **`1.00889`** | **`313 / 42,035`** | **No** — `FAIL` (**20** `0*d` interior pinholes) |
| **`WaveSheet24x24_DS` `[NoPosPv]`** (`P_v ∩ {+side} = ∅`) | **534** | `794,744 -> 429,214` (**`-46.0%`**) | `18,319 -> 9,905 ms` (**`1.85×`**) | **`6.43e-11`** (`0.0000%`, `1.2e-13`) | `1.21e-10` | `0` / `1.000` / `1.00003` / **`1.00887`** | **`313 / 42,273`** | **No** — `FAIL` (identical **20** `0*d` pinholes) |
| **`WaveSheet24x24_DS` `[AllSaddle]`** (all `694` incl. `160` pos-side `P_v`) | **694** | `794,744 -> 336,242` (**`-57.7%`**) | `18,539 -> 7,211 ms` (**`2.57×`**) | **`1.138e-5`** (`0.0025%`, `1.64e-8`) | `2.69e-10` | `0` / **`0.5001`** / `1.00024` / **`1.00889`** | **`5,136 / 165,027`** | **No** — `FAIL` (`871` vertices `< 0.999*d`, real sub-`d` wedges!) |

**Answer to the owner's saddle question:**
1. **Macroscopic miter fill above `d`:** On `WaveSheet24x24_DS`, dropping the `294` exact `P_v = {0}` corners (or all `534` `NoPosPv` corners) loses virtually **zero volume** (`6.34e-11` / `6.43e-11`, `0.000000014%` of the solid, `maxDist = 1.0089*d`, `p01 = 1.0000*d`). In contrast, dropping the remaining `160` saddle corners that have positive-side Voronoi rays (`[AllSaddle]`) jumps lost volume by **180,000×** to **`1.138e-5`** (`0.0025%` of the solid, `p01 = 0.500*d`) because those `160` corners genuinely cover `P_v ∩ B(v, d)`.
2. **Does it lie entirely above `d`? No — even under `[PvZero]` and `[NoPosPv]`:** On `WaveSheet24x24_DS`, omitting exact `P_v = {0}` corners opens **20 hair-thin `dist = 0*d` interior pinholes** (`313` samples `< 0.999*d`, total volume `6.34e-11`, failing `CheckSampledContainment` and `verify_result_distances`) at symmetric antiparallel ridge saddles where two opposing convex edge wedges `W(e_+)` and `W(e_-)` meet along the same end-cap plane with `1-ULP`-disagreeing miter vertices and no corner seals the `1-ULP` gap at `V0`. Adding the `240` opposite-side-only corners (`[NoPosPv]`) introduces **zero** extra pinholes (`313 -> 313`) and **zero** extra lost volume (`6.34e-11 -> 6.43e-11`) while cutting pieces by **`-46.0%`** (`1.85×`). Thus dropping `[NoPosPv]` saddle corners is viable **only if** antiparallel ridge-wedge pairs either share their end-cap vertices or keep a fallback corner when two incident convex edges are antiparallel.

#### 8.8.4 Drift `d · |n_f · dir_e|` vs `clipEps` on Sliver Faces (Fallback Firing Rate)

Measured across all incident `(corner, face f, edge e)` pairs with `clipEpsNorm = 1e-11` (`clipEpsWork = 1e-11 * dWork`), separating raw triangle normals (before `canonicalize_coplanar_normals`) from canonicalized `faceNormal[f]`:

| Case | `dWork` | Corners / Pairs | Raw `max |n_f·dir_e|` (`max d·|n·dir|`) | Raw fallback (`> 1e-11`) | Canon `max |n_f·dir_e|` (`max d·|n·dir|`) | Canon fallback (`> 1e-11`) |
|---|---:|---:|---|---|---|---|
| `WaveSheet24x24_DS` | `0.025` | `940 / 11,136` | `1.67e-16` (`4.16e-18`) | `0 / 940` (**`0.00%`**) | `1.67e-16` (`4.16e-18`) | `0 / 940` (**`0.00%`**) |
| `CubeSphere16_Out` | `0.10` | `1,352 / 16,200` | `2.22e-16` (`2.22e-17`) | `0 / 1,352` (**`0.00%`**) | `2.22e-16` (`2.22e-17`) | `0 / 1,352` (**`0.00%`**) |
| `FlangedCone24_In` | `0.025` | `24 / 288` | `1.50e-15` (`3.75e-17`) | `0 / 24` (**`0.00%`**) | `1.11e-16` (`2.78e-18`) | `0 / 24` (**`0.00%`**) |
| `BoredCone24_In` | `0.025` | `24 / 240` | `1.11e-16` (`2.78e-18`) | `0 / 24` (**`0.00%`**) | `1.11e-16` (`2.78e-18`) | `0 / 24` (**`0.00%`**) |
| `N2114_1030101_Out` | `0.0986` | `1,209 / 14,946` | `2.61e-14` (`2.57e-15`) | `0 / 1,209` (**`0.00%`**) | `7.72e-15` (`7.61e-16`) | `0 / 1,209` (**`0.00%`**) |
| `N2114_1030113_Out` | `0.1053` | `1,209 / 14,946` | `2.20e-13` (`2.31e-14`) | `0 / 1,209` (**`0.00%`**) | `1.73e-14` (`1.82e-15`) | `0 / 1,209` (**`0.00%`**) |
| **`SeededSlivers` (20 seeds, `allowSlivers: true`)** | `~0.08–0.12` | **`2,464 / 29,390`** | **`2.61e-14`** (`2.26e-15`) | **`0 / 2,464` (`0.00%`)** | **`7.72e-15`** (`9.61e-16`) | **`0 / 2,464` (`0.00%`)** |
| `SliverBox` (`aspect 10^2`, `10^4`) | `0.05` | `9 / 84` | `<= 4.34e-19` (`2.17e-20`) | `0 / 9` (`0.00%`) | `<= 4.34e-19` (`2.17e-20`) | `0 / 9` (`0.00%`) |
| `SliverBox` (`aspect 10^6`, `10^8`, adjacent top faces tilted `< 1.4e-5 rad`) | `0.05` | `9 / 84` | `<= 1.32e-23` (`6.62e-25`) | `0 / 9` (**`0.00%`**) | **`2.0e-7` / `2.0e-9`** (`1.0e-8` / `1.0e-10`) | **`5 / 9` (`55.6%`)** |

**Key finding:** Because `MeshMiteredOffset` pre-scales triangle edge vectors by `Pow2Exp(maxEdgeComp)` before crossing, raw floating-point cross-product drift on sliver triangles stays `<= 2.2e-13` (`0.00%` fallback across all corpus meshes, all `2,464` corners of 20 `SeededSolid(allowSlivers: true)` meshes, and synthetic `10^8`-aspect slivers). The **only** case where `|n_f · dir_e|` exceeds `clipEps = 1e-11` is when `canonicalize_coplanar_normals` merges near-coplanar tilted top faces adjacent to the sliver (`theta < arccos(1 - 1e-10) = 1.414e-5 rad` in `SliverBox 10^6 / 10^8`: `2e-7` / `2e-9`, firing on `55.6%` of corners) — directly confirming §8.3.3's finding that transitive patch canonicalization, not sliver cross-product error, drives plane drift.

---

#### 8.8.5 Exact Rational Four-Fill Comparison on `WaveSheet24` Saddles (Aurenhammer & Walzl 2016)

Background: Aurenhammer & Walzl (2016), *Discrete & Computational Geometry* 56(3), Def. 3.1 / Thm. 3.3 characterize the lattice of valid mitered vertex offsets around a polyhedral vertex cone $K_v$, with unique smallest valid offset $\Sigma^-$ (downward closure of faces touching $\operatorname{int}(T_i^\infty)$ or the origin) and unique largest valid offset $\Sigma^+$ (complement of upward closure of cells with positive-volume recession cone in $K_v$). On 10 representative `WaveSheet24x24_DS` saddle corners spanning all exact $P_v$ classes (`Pv={0}`, `OppSideOnly`, `PosSide`) and both `+1`/`-1` sides, `tests/geometry3Sharp.Tests/Harness/MiteredOffsetC1Spike.Aurenhammer.cs` computes all four fills in exact arbitrary-precision rational arithmetic (`BigRat`, zero tolerances, exact edge-orthogonal triangle normals $N_i = (e_i \times e_{i+1}) / L_i$):

```bash
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-aw-fills --count 10
```

All 10 vertices pass every exact invariant (`inv=True`: $\Sigma^- \subseteq \Sigma^+$, $\Sigma^- \cap U_{\text{ext}} = \emptyset$, $U_{\text{fill}} \subseteq \Sigma^+$) and independent ray-by-ray radial visibility (`rad=True`). Volumes are in normalized $q^3$ units (multiply by $d_{\text{work}}^3 = 1.5625 \times 10^{-5}$ for work units); `C1` = prisms $\cup$ convex wedges (no corner fill):

| Vertex & side | Exact $P_v$ | Edge signs | `cells` (`min`/`max`) | `diffBoxInd` | $\Sigma^- \setminus \text{C1}$ | $\text{C1} \setminus \Sigma^-$ (`Prisms\Min` / `ClipWedges\Min`) | $\Sigma^+ \setminus \text{C1}$ | $\Sigma^+ \setminus \Sigma^-$ | `#2424` cap (`ok`, vs $\Sigma^-$/$\Sigma^+$, `distWelds`) | $d$-ball / all PW in $\Sigma^-$? |
|---|---|---|---|---:|---:|---|---:|---:|---|---|
| `v=156, +1` | `Pv={0}` | `-+-+-+` | `110` (`30`/`51`) | `False` | `0` | `3.480e-14` (`3.477e-14` / `2.030e-17`) | `0` | `3.480e-14` | `ok=True`: `#2424\Min = 3.480e-14`, `Max\#2424 = 7.56e-30`, `6` | `dBall=True`, **prisms trimmed** |
| `v=168, +1` | `Pv={0}` | `+-+-+-` | `110` (`35`/`64`) | `False` | `0` | `2.920e-13` (`2.918e-13` / `4.536e-17`) | `3.103e-16` | `2.923e-13` | `ok=True`: `#2424\Min = 2.920e-13`, `Max\#2424 = 3.10e-16`, `6` | `dBall=True`, **prisms trimmed** |
| `v=156, -1` | `Pv={0}` | `+-+-+-` | `110` (`30`/`50`) | `False` | `0` | `8.102e-12` (`8.099e-12` / `1.577e-15`) | `3.607e-17` | `8.102e-12` | `ok=True`: `#2424\Min = 8.102e-12`, `Max\#2424 = 3.61e-17`, `6` | `dBall=True`, **prisms trimmed** |
| `v=144, -1` | `Pv={0}` | `-+---+` | `109` (`81`/`83`) | `True` | `0` | **`0`** (`0` / `0`) | `9.526e-10` | `9.526e-10` | `ok=True`: **`#2424 == Σ⁻ == C1` EXACT**, `0` | `dBall=True`, **all PW in $\Sigma^-$** |
| `v=84, +1` | `OppSideOnly` | `-+---+` | `112` (`82`/`90`) | `False` | `0` | **`0`** (`0` / `0`) | `3.140e-4` | `3.140e-4` | `ok=True`: `#2424\Min = 1.50e-45`, `Max\#2424 = 3.140e-4`, `6` | `dBall=True`, **all PW in $\Sigma^-$** |
| `v=2, -1` | `OppSideOnly` | `+--+--` | `119` (`92`/`100`) | `True` | `0` | **`0`** (`0` / `0`) | `6.966e-6` | `6.966e-6` | `ok=True`: **`#2424 == Σ⁻ == C1` EXACT**, `0` | `dBall=True`, **all PW in $\Sigma^-$** |
| `v=528, +1` | `OppSideOnly` | `--+-+-` | `111` (`84`/`91`) | `False` | `0` | **`0`** (`0` / `0`) | `3.140e-4` | `3.140e-4` | `ok=True`: `#2424\Min = 2.19e-49`, `Max\#2424 = 3.140e-4`, `8` | `dBall=True`, **all PW in $\Sigma^-$** |
| `v=4, -1` | `OppSideOnly` | `+--+--` | `119` (`92`/`96`) | `True` | `0` | **`0`** (`0` / `0`) | `1.762e-7` | `1.762e-7` | `ok=True`: **`#2424 == Σ⁻ == C1` EXACT**, `0` | `dBall=True`, **all PW in $\Sigma^-$** |
| `v=2, +1` | `PosSide` | `-++-++` | `117` (`16`/`16`) | `True` | **`4.615e-4`** | `5.797e-8` (**`0`** / **`0`**) | `4.615e-4` | **`0`** ($\Sigma^- = \Sigma^+$) | `ok=True`: **`#2424 == Σ⁻ == Σ⁺` EXACT**, `0` | `dBall=True`, **all prisms + clipped wedges in $\Sigma^-$** |
| `v=22, -1` | `PosSide` | `+-+++-` | `109` (`18`/`18`) | `True` | `1.169e-12` | `1.796e-4` (**`0`** / **`0`**) | `1.169e-12` | **`0`** ($\Sigma^- = \Sigma^+$) | `ok=False` (fails cap build) | `dBall=True`, **all prisms + clipped wedges in $\Sigma^-$** |

**Key AW-1 findings (does $\Sigma^-$ contain all prisms and wedges, i.e., the $d$-band?):**
1. **Euclidean $d$-ball $B(v, d)$:** `dBallInMin = True` on **10/10** vertices ($\bigcap_p H_p \subseteq \Sigma^-$ always).
2. **Prisms and wedges ($d$-band):** Three exact geometric regimes occur:
   - **2 convex / 4 reflex (`v=144 -1`, `v=84 +1`, `v=2 -1`, `v=528 +1`, `v=4 -1`):** $\Sigma^- = \text{DNF} = \text{C1}$ identically (`0` fill above `C1`, `0` prisms/wedges outside $\Sigma^-$). Meanwhile $\Sigma^+$ adds `9.53e-10 .. 3.14e-4 q^3` of miter fill above $d$. `#2424` matches $\Sigma^- = \text{C1}$ (exact on `-1`, within `1.5e-45` on `+1`).
   - **4 convex / 2 reflex (`PosSide`: `v=2 +1`, `v=22 -1`):** Unique valid offset ($\Sigma^- = \Sigma^+ = \text{CNF}$, `Σ⁺\Σ⁻ = 0`). **100% of prisms AND 100% of `emit_edge_wedge`-clipped wedges lie inside $\Sigma^-$** (`Prisms\Min = 0`, `ClipWedges\Min = 0`; only unclipped wedges overhang by `5.80e-8` / `1.80e-4 q^3` before `collect_violated_endpoint_planes`). On `v=2 +1`, `#2424` matches $\Sigma^- = \Sigma^+$ identically, whereas Legacy ($\bigcap_p H_p$) misses `1.385e-8 q^3`.
   - **3-ridge / 3-valley alternating (`pat = -+-+-+` / `+-+-+-`, `Pv={0}`: `v=156 +1`, `v=168 +1`, `v=156 -1`):** **$\Sigma^-$ does NOT strictly contain all prisms!** A non-adjacent convex ridge plane dips slightly below $n_i \cdot q = 1$ right over the inner corner of $P_\infty(T_i)$, cutting `3.48e-14 .. 8.10e-12 q^3` out of the prism corner (and `2.03e-17 .. 1.58e-15 q^3` out of clipped wedges), while both $\Sigma^+$ and `#2424` DO contain 100% of prisms and wedges (`C1 \ Σ⁺ = 0`).

---

#### 8.8.6 Mixed Vertices of `CubeSphere16` and `N2114`: Does Old Fill Equal $\Sigma^-$?

```bash
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-aw-mixed --max-verts 30 --verbose
```

We ran (a) an exact pattern census across **all 2,000** `MixedConvexLike` corners, (b) an exact `BigRat` per-vertex audit on a stratified sample of **30 mixed corners per mesh** (`15` with `r=1` reflex run, `15` with `r=2` reflex runs; `90` total, `invFail=0`, `radFail=0`), and (c) the full-mesh `ExactMeshBoolean` symmetric-difference check (`MeasureSymDiffAndOracle`, reusing §8.8.2's oracle) comparing `master` (`Old = Legacy`) against the single-shell `#2424` Outward distributive-cap solid (which equals $\Sigma^-$ identically on 100% of Tier-1 and `r=1` mixed vertices and sits within `~1e-13` of $\Sigma^-$ on `r=2` mixed vertices — 6–7 orders of magnitude smaller than $\Sigma^- \setminus \text{Old}$):

| Case | Mixed corners census (`r=1` / `r=2`) | Exact `BigRat` audit (`30`/mesh): `r=1` `Min==Max==CNF` | Exact `max==CNF` / `min==DNF` | Exact `Old == Σ⁻` (`Old < Σ⁻` / `Both`) | Exact `max(Old\Min)` / `max(Min\Old)` ($q^3$) | Full-mesh `ExactMeshBoolean` `Old` vs `#2424`-Out (`capV`, `coreF`): `Old\New` / `New\Old` / `SymDiff` (`relV`) | Oracle & `minVtxD/d` |
|---|---|---|---|---|---|---|---|
| `CubeSphere16_Out` | `716` (`256` / `460`: `np=6,r=1:96`, `np=5,r=1:160`, `np=6,r=2:460`) | **`15/15`** (`Min==Max: 16/30`) | `30/30` / `0/30` | **`0/30`** (`26` / `4`) | `1.425e-15` / **`1.952e-6`** | `1340/1352`, `2628/2700`: `1.149e-9` / **`3.440e-7`** / **`3.452e-7`** (`relV = 6.18e-8`) | **`PASS`**, `1.0000`, `0` `<0.999d` |
| `N2114_1030101_Out` | `642` (`297` / `345`: `np=6,r=1:111`, `np=5,r=1:186`, `np=6,r=2:345`) | **`15/15`** (`Min==Max: 17/30`) | `30/30` / `0/30` | **`0/30`** (`27` / `3`) | `1.082e-12` / **`9.090e-6`** | `1194/1367`, `2287/2730`: `1.386e-11` / **`9.134e-7`** / **`9.134e-7`** (`relV = 4.47e-7`) | **`PASS`**, `1.0000`, `0` `<0.999d` |
| `N2114_1030113_Out` | `642` (`297` / `345`: `np=6,r=1:111`, `np=5,r=1:186`, `np=6,r=2:345`) | **`15/15`** (`Min==Max: 17/30`) | `30/30` / `0/30` | **`0/30`** (`22` / `8`) | `2.294e-12` / **`9.090e-6`** | `1194/1367`, `2287/2730`: `4.583e-12` / **`1.112e-6`** / **`1.112e-6`** (`relV = 5.30e-7`) | **`PASS`**, `1.0000`, `0` `<0.999d` |

**Direct answer (does Old equal $\Sigma^-$ at mixed vertices?):**
- **No — `Old` (`C_legacy`, and equally §8.8.2's `C1`) is strictly smaller than $\Sigma^-$ (`0/90` exact matches, `Old ⊊ Σ⁻`) on all three meshes.**
- **Mechanism:** At every mixed vertex with a reflex edge between adjacent patches $(a, b)$, Aurenhammer–Walzl's valid miter offset takes the **union** along each reflex chain — for `r=1` (`256/716` on `CubeSphere16_Out`, `297/642` on `N2114`), $\Sigma^- = \Sigma^+ = \text{CNF} = (H_a \cup H_b) \cap \bigcap_{q \notin \{a,b\}} H_q$ (`3` arrangement cells: `allNeg` plus two reflex-crease pockets). For `r=2` (`460/716` on `CubeSphere16_Out`, `345/642` on `N2114`), $\Sigma^-$ adds `4`–`5` reflex-crease pockets beyond `allNeg` (with `Σ⁺ \ Σ⁻ ~ 1e-13`). Because `C_legacy` intersects **all** patch half-spaces ($\bigcap_p H_p = \text{allNeg}$), `Old` omits those reflex-crease miter pockets (`New \ Old = 3.44e-7 .. 1.11e-6` work units, `relV = 6.2e-8 .. 5.3e-7`, matching the per-vertex exact `BigRat` pocket sum). Both `Old` and $\Sigma^-$ contain 100% of the Euclidean $d$-band (`oracle = PASS`, `minVtxD/d = 1.0000`). Note also why naively emitting `2,353` overlapping pocket polyhedra directly into `ExactMeshBoolean` failed with `RoundingNotClean`: on `~179°` sphere reflex edges, the pocket height is `~7.5e-6` work units (right at `RoundingMaxDisplacement = 1e-5`), whereas `#2424`'s single stitched outer cap succeeds cleanly (`StrictRounding = true`).

---

#### 8.8.7 `#2424` `build_vertex_distributive_cap` Saddle Firing & Exact Rational Weld Audit

We mirrored `TaggedCapPoly` and `build_vertex_distributive_cap` (`mesh_ops/MeshMiteredOffset.BisectorCaps.cs:713-726`, `weldTolSq = 1e-12` normalized, radius `1e-6`) in exact parallel `double` + `BigRat` arithmetic (`AuditedTaggedCapPoly`, verified **0 audit mismatches** against `MeshMiteredOffset.build_vertex_distributive_cap` and **0 degenerate exact cuts** across all `8,900+` interior vertex calls on all 9 spike inputs):

```bash
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --spike-aw-2424
```

| Case | Closed | `#2424` prod gate (`coreV`) | Direct OK / Calls | **Saddle OK / Calls** (`preFilt`) | Mixed OK / Calls | Tier1 OK / Calls | PhA `Weld` calls / merges | **PhA exact-distinct merges `[saddle]`** (dist range) | PhB splits / **distinct** (`maxD`) | Caps w/ distinct `[saddle]` | Top saddle failure reasons |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `WaveSheet8x8_DS` | No | `False` (`0`) | `36/98` | **`18/62`** (`62`) | `10/20` | `1/2` | `1,250 / 1,044` | **`119 [119]`** (`1.22e-18..1.70e-15`) | `0 / 0` | `22 [22]` | `Prod>8=18`, `BrokenChain=15`, `MissingEntryExit=7`, `ExceedsMaxNormR=4` |
| `WaveSheet16x16_DS` | No | `False` (`0`) | `148/450` | **`74/302`** (`302`) | `30/60` | `13/26` | `6,102 / 5,086` | **`111 [111]`** (`4.66e-18..2.63e-15`) | `0 / 0` | `25 [25]` | `Prod>8=122`, `BrokenChain=43`, `MissingEntryExit=43`, `ExceedsMaxNormR=12`, `ExtraLoop=8` |
| `WaveSheet24x24_DS` | No | `False` (`0`) | `356/1,058` | **`182/694`** (`694`) | `70/140` | `41/82` | `14,606 / 12,202` | **`240 [240]`** (`2.83e-17..2.50e-13`) | `0 / 0` | `45 [45]` | `Prod>8=302`, `MissingEntryExit=107`, `BrokenChain=71`, `ExtraLoop=24`, `ExceedsMaxNormR=8` |
| `CubeSphere16_Out` | Yes | `False` (`0`) | `1,340/1,352` | `0/0` (`0`) | `704/716` | `636/636` | `42,520 / 36,018` | **`100 [0]`** (`1.74e-17..5.99e-15`) | `2 / 0` | `25 [0]` | — |
| `CubeSphere8_DS` | Yes | **`True` (`296`)** | `592/592` | **`60/60`** (`60`) | `156/156` | `140/140` | `15,840 / 13,440` | **`177 [133]`** (`7.34e-17..3.34e-15`) | `3 / 0` | `22 [11]` | — |
| `CubeSphere12_DS` | Yes | **`True` (`728`)** | `1,456/1,456` | **`212/212`** (`212`) | `388/388` | `340/340` | `43,232 / 36,656` | **`158 [118]`** (`2.61e-18..3.42e-15`) | `9 / 0` | `20 [10]` | — |
| `CubeSphere16_DS` | Yes | **`True` (`1,268`)** | `2,680/2,704` | **`448/460`** (`460`) | `704/716` | `636/636` | `84,392 / 71,512` | **`423 [323]`** (`2.05e-19..5.99e-15`) | `2 / 0` | `53 [28]` | `ExtraLoop=12` |
| `N2114_1030101_Out` | Yes | `False` (`0`) | `1,194/1,367` | `0/0` (`0`) | `633/642` | `561/567` | `36,072 / 30,556` | **`96 [0]`** (`1.31e-16..6.78e-15`) | `14 / 8` (`2.14e-13`) | `32 [0]` | — |
| `N2114_1030113_Out` | Yes | `False` (`0`) | `1,194/1,367` | `0/0` (`0`) | `633/642` | `561/567` | `36,072 / 30,556` | **`198 [0]`** (`4.53e-17..1.10e-14`) | `12 / 12` (`2.74e-13`) | `42 [0]` | — |

**Key AW-3 findings:**
1. **Saddle firing rate:** Under `#2424`'s production gate (`Closed && DoubleSided`), `build_vertex_distributive_cap` fires on `60/60` (`CubeSphere8_DS`), `212/212` (`CubeSphere12_DS`), and `448/460` (`CubeSphere16_DS`) saddles, and does not engage on open `WaveSheet` or `Outward` meshes. When invoked directly on `WaveSheet24x24_DS`, it succeeds on only **`182 / 694` (`26.2%`)** of saddles (`302` fail `Prod>8` because 3+ reflex chains exceed the 8-term distributive product cap; `107` `MissingEntryExit`; `71` `BrokenChain`).
2. **Exact rational weld audit (`weldTolSq = 1e-12`, radius `1e-6`):** Across **`278,186`** Phase-A `Weld()` calls (`237,058` merges), **`1,622`** merges (`925` on saddles) combine two points that are **strictly distinct in exact rational arithmetic** (plus `20` in Phase B on `N2114`). **Crucially, 100% of those distinct-point merges lie in `[2.05e-19 .. 2.74e-13]`** — sub-picometer 1–1,000-ULP splits of geometrically 4-way concurrent planes caused by 53-bit `double` normal rounding. **Zero** merges across all 9 inputs exceed `2.74e-13` (more than 6 orders of magnitude below the `1e-6` weld radius).

---

#### 8.8.8 Decision Summary for Owner (Post-Spike + Aurenhammer–Walzl Audit)

1. **Tier-1 convex corners (`C1`):** 100% sound (`unsnapSlab = 0`, `SymDiff = 1.3e-10..2.4e-10` pure rounding film, `oracle = PASS`, `~2.0×` Stage 1+2 speedup on `CubeSphere16_Out` and `N2114`). Ready to build with the exact cap-match guard.
2. **Mixed corners (`CubeSphere16_Out`, `N2114`):**
   - Plain `C1` (`∩_p H_p` at `rhs = 0`) fails closed because of `unsnapSlab = 3,918..4,676` (`0*d` slits / `RoundingNotClean`).
   - Exact Aurenhammer–Walzl audit proves `Old` (`C_legacy`, `∩_p H_p`) **does not equal $\Sigma^-$** (`0/90` exact matches; `New(Σ⁻) \ Old = 3.44e-7 .. 1.11e-6` work units of reflex-crease miter pockets above $d$).
   - `#2424`'s single-shell distributive cap already handles **`704/716` (`CubeSphere16_Out`)** and **`633/642` (`N2114`)** mixed corners cleanly (`boolOk = True`, `StrictRounding = true`, `oracle = PASS`, `0` distinct welds above `2.74e-13`) — opening `#2424` to closed `Outward` meshes (accepting the `+3.4e-7..1.1e-6` `Σ⁻` reflex-crease fill change) would cover `98.6%–99.1%` of `CubeSphere16_Out` and `87.3%` of `N2114` without building a second mixed-corner emitter, whereas preserving `SymDiff = 0` vs `master` requires a `C2`/split-cap `∩_p H_p` emitter.
3. **Saddle corners (`WaveSheet24`):**
   - Omitting `[NoPosPv]` (`534/694`) loses virtually zero volume (`6.43e-11`, `-46%` pieces, `1.85×`) **except** for 20 `0*d` antiparallel-ridge pinholes (which must be sealed by shared wedge end-caps or an antiparallel fallback). The `160` `PosSide` saddles genuinely cover $P_v \cap B(v, d)$ (`1.14e-5` sub-$d$ loss if omitted) and have a unique valid offset $\Sigma^- = \Sigma^+$.
   - `#2424` only solves `26.2%` of `WaveSheet24` saddles (`Prod>8 = 302`), and on 3-ridge/3-valley saddles $\Sigma^-$ trims `3.5e-14..8.1e-12 q^3` off prism corners while $\Sigma^+$ / `#2424` retain all prisms.

---

#### 8.8.9 Owner Decisions & Saddle Contract A (2026-12-09)

Following the GX brainstorm measurements (§8.8.1–§8.8.4) and exact Aurenhammer–Walzl rational audit (§8.8.5–§8.8.7), the owner locked the following contract and staged delivery order:

1. **Saddle Contract A:** *"The smallest valid miter fill that contains all prisms and wedges."* In the Aurenhammer & Walzl (2016, *DCG* 56(3), Def. 3.1 / Thm. 3.3) lattice $[\Sigma^-, \Sigma^+]$:
   - Contract A equals the minimal valid miter offset $\Sigma^-$ wherever $\Sigma^-$ contains every incident prism and clipped edge wedge (all 2-convex/4-reflex `Pv={0}` and `OppSideOnly` saddles where $\Sigma^- = \text{DNF} = \text{C1}$, and all 4-convex/2-reflex `PosSide` saddles where $\Sigma^- = \Sigma^+ = \text{CNF}$; `7/10` measured `WaveSheet24` saddles).
   - At alternating 3-ridge/3-valley saddles (`v=156 +1`, `v=168 +1`, `v=156 -1`), where $\Sigma^-$ trims `3.48e-14..8.10e-12 q^3` from prism corners and `2.03e-17..1.58e-15 q^3` from clipped wedges, Contract A selects the smallest valid fill in $[\Sigma^-, \Sigma^+]$ that still contains all prisms and wedges.
   - Closed `DoubleSided` interior vertices via `#2424` (`MeshMiteredOffset.BisectorCaps.cs`) **already satisfy Contract A on all measured saddles** (exact $\Sigma^- = \text{C1}$ on `v=144 -1`, `v=2 -1`, `v=4 -1`; within `1.5e-45..2.2e-49 q^3` on `v=84 +1`, `v=528 +1`; exact $\Sigma^- = \Sigma^+$ on `v=2 +1`; retaining 100% of prisms and wedges at alternating 3/3 saddles), and nothing in `#2424` (including its `weldTolSq = 1e-12` normalized weld) is changed.

2. **Where today's output deviates from Contract A:**
   - **Open-mesh saddles (e.g., `DoubleSided` open sheets such as `WaveSheet24`) and non-`#2424` vertices** still run `emit_vertex_corner_clipped` ($\bigcap_p H_p$ with `0.02` overlap slabs):
     - On positive-Voronoi-ray saddles (`PosSide`: `v=2 +1`, `v=22 -1`), $\bigcap_p H_p$ omits the reflex-crease miter pockets above $d$ belonging to $\Sigma^- = \Sigma^+$ (`1.39e-8 q^3` on `v=2 +1`, `1.17e-12 q^3` on `v=22 -1`).
     - Similarly, on mixed convex/reflex vertices (`MixedConvexLike` on `CubeSphere16_Out`, `N2114`), $\bigcap_p H_p$ omits `3.44e-7..1.11e-6` work units of reflex-crease pockets above $d$ (`Old ⊊ Σ⁻` on `0/90` sampled vertices), while still containing 100% of the Euclidean $d$-band (`oracle = PASS`, `minVtxD/d = 1.0000`).
     - On `Pv={0}` and `OppSideOnly` saddles, `emit_vertex_corner_clipped` emits a `0.02`-overlap slab corner (differing from Contract A only by `~1e-10` rounding film on `WaveSheet`, while sealing antiparallel ridge pairs against `1-ULP` `0*d` pinholes).

3. **Updated Restaged Delivery Order (Owner 2026-12-09):**
   - **Step 1 — Standalone C1 Strictly Convex PR (next):**
     - Enable Voronoi-cone **C1** corners **only at strictly convex (`Tier1`) vertices** with the exact cap-match guard (`unsnapSlab == 0` and 1-to-1 `EdgeCap` match), failing closed to `emit_vertex_corner_clipped` everywhere else.
     - Zero changes at saddles, zero changes at mixed vertices, and zero changes in `#2424` (`MeshMiteredOffset.BisectorCaps.cs`).
     - Binding output contract: exact unrounded `SymDiff` against `master` bounded by a stated & justified `k · ulp · area`, `MiteredOffsetOracle` `PASS`, `Similarity.All()` bit-identical on exact `2^k` frames, every non-C1 path bit-identical to `master` (pinned), re-pinned C1 hashes recorded with justification in `docs/guides/contouring-and-offsets.md` and `docs/UPSTREAM_CHANGES.md`, plus interleaved before/after numbers on `CubeSphere16_Out` and `N2114` (`1030101`, `1030113`).
   - **Step 2 — Exact Shared Point Pool + Mixed Vertices + Reflex Miter Pockets (following PR):**
     - Mixed vertices move together with the reflex miter pockets ($\Sigma^-$ fill) into the exact shared-point-pool step, eliminating `unsnapSlab > 0` (`3,918..4,676` on `N2114` / `CubeSphere16_Out`) cleanly and aligning mixed vertices to Contract A; open-mesh saddle alignment to Contract A follows under the same contract.

