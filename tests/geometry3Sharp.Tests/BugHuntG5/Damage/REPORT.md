# BugHuntG5 — `MeshRobustRepair` Controlled Damage Reliability Study

- **Branch:** `bughunt-g5-damage`
- **Base `origin/master`:** `270c28cf8fcaa8b17e9ce4a576d55779aae7307c`
- **GitHub Issue:** `#4098` (plan and pilot calibration amendment posted before the sweep; final report posted here)
- **Dataset:** 40 random closed, clean Thingi10K solids (seed `20261227`, `1,020–34,012` triangles, all passing both `MeshRobustRepair.NotCleanReason(m, true) == ""` and the independent judge's topology check; temporary STLs deleted after the sweep and never committed)
- **Total cases:** `1,840` (`40` models × `46` damage/amount combinations; defaults `MarkLostSurface = true`, 30 s `CancelF` cap, at most 2 cores)
- **Overall outcomes:** `1,279` right, `157` unclear, `161` wrong with a mark (`ResultLosses`), `203` wrong without a mark (see breakdown below: `115` confirmed library unmarked cases across 4 merged causes, `80` `moved_verts`/`mix_move_double` input-defined self-fold cases disproved on review, `4` multi-body `PassThrough` generator artifacts, `4` remaining non-split/split edge rows), `7` refused, `33` timeout

## 1. Independent Judge Gate (Zero Library Code)

The judge shares no code with `geometry3Sharp` (independent AABB-BVH, exact Ericson point-to-triangle distance, 3–5 ray Möller-Trumbore parity and nesting-depth body/hollow counter, Neumaier signed volume, and exact IEEE-754 `BigInteger` `Orient3d` crossing confirmation).

- **Known-good pairs:** `10 / 10` Right (`0` false alarms), plus `40 / 40` undamaged Thingi10K solids verified clean (`0` false alarms).
- **Planted faults:** `7 / 7` caught:
  1. `1.0%` uniform volume error (`vol_err = 0.01114`)
  2. `1.5%` surface bulge
  3. `0.1%`-volume lost satellite body (`bodies = 1 vs 2`)
  4. Filled interior hollow (`hollows = 0 vs 1`)
  5. Single-triangle hole (open boundary edge)
  6. Self-intersection (confirmed via exact `BigInteger` `Orient3d`)
  7. Inside-out orientation flip

## 2. Full 40-Model Reliability Table (1,840 Cases, Seed `20261227`)

| Damage Type | Target | Med Actual | Right | Wrong (Mark) | Wrong (No Mark) | Refused | Timeout | Unclear |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `patch_hole` | 0.1% | 0.11% | 39 | 0 | 1 | 0 | 0 | 0 |
| `patch_hole` | 1.0% | 1.02% | 35 | 0 | 3 | 0 | 0 | 2 |
| `patch_hole` | 5.0% | 5.03% | 8 | 2 | 9 | 0 | 1 | 20 |
| `patch_hole` | 15.0% | 15.04% | 0 | 8 | 10\* | 0 | 1 | 21 |
| `patch_hole` | 35.0% | 35.03% | 0 | 25 | 6\* | 5 | 2 | 2 |
| `scattered_holes` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 1.0% | 1.03% | 40 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 5.0% | 5.03% | 37 | 0 | 1 | 0 | 0 | 2 |
| `scattered_holes` | 15.0% | 15.03% | 22 | 3 | 1 | 0 | 0 | 14 |
| `scattered_holes` | 35.0% | 35.04% | 0 | 35 | 1 | 0 | 1 | 3 |
| `flipped_tris` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 1.0% | 1.01% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 5.0% | 5.03% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 15.0% | 15.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 35.0% | 35.05% | 40 | 0 | 0 | 0 | 0 | 0 |
| `moved_verts`† | 0.1% | 0.11% | 38 | 0 | 2† | 0 | 0 | 0 |
| `moved_verts`† | 1.0% | 1.01% | 36 | 0 | 4† | 0 | 0 | 0 |
| `moved_verts`† | 5.0% | 5.02% | 35 | 0 | 5† | 0 | 0 | 0 |
| `moved_verts`† | 15.0% | 15.03% | 25 | 0 | 15† | 0 | 0 | 0 |
| `moved_verts`† | 35.0% | 35.05% | 13 | 1 | 26† | 0 | 0 | 0 |
| `overlapping_body` | 1.0% | 1.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 5.0% | 5.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 15.0% | 15.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 35.0% | 35.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 1.0% | 1.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 5.0% | 5.07% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 15.0% | 15.04% | 32 | 2 | 6 | 0 | 0 | 0 |
| `doubled_tris` | 50.0% | 50.02% | 21 | 9 | 5 | 0 | 5 | 0 |
| `cutout_wall` | 1.0% | 1.01% | 38 | 0 | 1 | 0 | 0 | 1 |
| `cutout_wall` | 5.0% | 5.06% | 18 | 3 | 2 | 0 | 0 | 17 |
| `cutout_wall` | 15.0% | 15.04% | 0 | 17 | 8 | 1 | 0 | 14 |
| `cutout_wall` | 35.0% | 35.04% | 0 | 31 | 9 | 0 | 0 | 0 |
| `t_junctions` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 1.0% | 1.02% | 40 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 5.0% | 5.03% | 39 | 0 | 1 | 0 | 0 | 0 |
| `t_junctions` | 15.0% | 15.05% | 7 | 0 | 30 | 0 | 3 | 0 |
| `t_junctions` | 35.0% | 35.04% | 19 | 0 | 7 | 0 | 14 | 0 |
| `mix_patch_flip` | 5%+5% | 10.08% | 2 | 2 | 4 | 0 | 1 | 31 |
| `mix_patch_flip` | 15%+15% | 30.14% | 0 | 15 | 8 | 1 | 0 | 16 |
| `mix_scat_tjunc` | 5%+5% | 10.11% | 33 | 1 | 2 | 0 | 1 | 3 |
| `mix_scat_tjunc` | 15%+15% | 30.24% | 14 | 3 | 8 | 0 | 4 | 11 |
| `mix_move_double`† | 5%+5% | 10.09% | 24 | 0 | 16† | 0 | 0 | 0 |
| `mix_move_double`† | 15%+15% | 30.27% | 24 | 4 | 12† | 0 | 0 | 0 |
| `mix_overlap_flip` | 5%+5% | 10.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `mix_overlap_flip` | 15%+15% | 30.21% | 40 | 0 | 0 | 0 | 0 | 0 |

*\*Includes 4 multi-body `patch_hole` cases (`914675` at 15% and 35%, `70058` at 35%, `1489599` at 35%) where BFS deleted 100% of a smaller closed body, leaving a genuinely clean undamaged mesh that `MeshRobustRepair` correctly passed through (`PassThrough`).*

*†`moved_verts` and the vertex-fold component of `mix_move_double` were **disproved** as silent library defects by the blind doubter and direct Thingi10K verification (see §4).*

### Refusals, Marked Losses, and Timeouts
- **Refused (`7`):** All 7 refused with `scale disparity: an open part of the input is lost (parts apart compared to their size)` — `patch_hole 35%` (`5`), `cutout_wall 15%` (`1`), `mix_patch_flip 15%` (`1`).
- **Wrong with a mark (`161`):** `OpenSurface|ThickenedSurface` (`76`), `OpenSurface` (`65`), `OuterSurface` (`8`), `ThickenedSurface` (`8`), `OuterSurface|OpenSurface` (`3`), `OuterSurface|OpenSurface|ThickenedSurface` (`1`).
- **Timeouts (`33` at 30 s `CancelF`):** `t_junctions 35%` (`14`), `doubled_tris 50%` (`5`), `mix_scat_tjunc 15%` (`4`), `t_junctions 15%` (`3`), `patch_hole 35%` (`2`), `patch_hole 15%` (`1`), `patch_hole 5%` (`1`), `scattered_holes 35%` (`1`), `mix_patch_flip 5%` (`1`), `mix_scat_tjunc 5%` (`1`).

### Reliability Envelope Summary
- **100% reliable up to 35% surface share:** `flipped_tris` (`200/200`), `overlapping_body` (`160/160`), `mix_overlap_flip` (`80/80`).
- **100% reliable at small/moderate damage:** `scattered_holes <= 1%` (`80/80`), `doubled_tris <= 5%` (`120/120`), `t_junctions <= 1%` (`80/80`; `39/40` at `5%`).

## 3. Confirmed Merged Causes (Sorted by Ordinary Models Hit)

All 4 causes below were independently verified by a fresh blind doubter (`doubt-damage`) against the tests, guide, source code, and open issues. Each has a minimal deterministic procedural red test in `tests/geometry3Sharp.Tests/BugHuntG5/Damage/Confirmed/MeshRobustRepairDamageTests.cs`.

### 1. Bent multi-edge T-junction loops shatter in Stage 1 and emit spurious cavities/bodies & bridging chords unmarked — **33 / 40 ordinary models** (`48` cases: `32/40` on `t_junctions`, `9/40` on `mix_scat_tjunc`)
- **Cause (`file:line`):**
  - `mesh_ops/MeshRobustRepairCore.cs:152` sets `KeepIntersectingFills = true` on Stage 1's `MeshAutoRepair`, which disables `zip_flat_loops()` (`mesh_ops/MeshAutoRepair.cs:881`); moreover `zip_flat_loops()` (`mesh_ops/MeshAutoRepair.cs:878-897`) only zips strictly collinear loops (`Array.TrueForAll(p, OnLine)`), so bent multi-edge T-junction loops formed when adjacent subdivided triangles meet at `15%–35%` cannot be zipped even when `KeepIntersectingFills = false`.
  - `MinimalHoleFill` (`mesh_ops/MeshAutoRepair.cs:641`) + `disconnect_bowties_final` (`mesh_ops/MeshAutoRepair.cs:518`) emit folded self-intersecting components with interior `w = -1` pockets and bridging chords.
  - `ExactResolve` (`mesh_ops/MeshRobustRepairExactResolve.cs:136`) sums `w = 1 + (-1) = 0`, carving spurious interior cavities and detached bodies while passing `NotCleanReason` (cavities allowed) and `MinVolumeIoU = 0.99`, returning `Apply() == true` with `ResultLosses == Losses.None` (`mesh_ops/MeshRobustRepair.cs:561,1763-1768`).
- **Checked on 3+ other Thingi10K models:**
  - `1514904` (`t_junctions 15%`, `ExactResolve`): `bodies 1 -> 24`, `hollows 0 -> 11`, `inverted_orientation`
  - `636819` (`t_junctions 15%`, `ExactResolve`): `bodies 1 -> 22`, `hollows 0 -> 5`
  - `65149` (`t_junctions 15%`, `ExactResolve`): `bodies 1 -> 22`, `hollows 0 -> 3`, `rep_far = 3.74%`
  - `257593` (`t_junctions 15%`, `ExactResolve`): `bodies 2 -> 15`, `hollows 0 -> 4`
  - `472030` (`t_junctions 35%`, `ExactResolve`): `bodies 1 -> 9`, `hollows 0 -> 4`, `rep_far = 2.66%`
- **Procedural red test:** `BentTJunctionLoops_ExactResolveEmitsSpuriousCavityUnmarked` (100-triangle star prism with 25% T-junctions -> `ExactResolve`, `ResultLosses == None`, outputs `2` components including a spurious interior cavity `vol = -0.2209`, `diag = 3.81`).
- **Open issues:** Broadly overlaps `#3733` (detecting unmarked wrong shapes); no dedicated open issue for bent T-junctions.

### 2. `Solidify` fallback on open/cut solids emits detached floating grid islands (and bulging lids) unmarked — **28 / 40 ordinary models** (`46` cases: `cutout_wall` 19, `patch_hole` 16, `mix_patch_flip` 8, `scattered_holes` 3)
- **Cause (`file:line`):**
  - When Stage 1's clean hole fill fails `volume_check` against the open input's `{W > 0.5}` solid (`mesh_ops/MeshRobustRepairCore.cs:202`, `mesh_ops/MeshRobustRepairVolumeChecks.cs:82`), `MeshRobustRepair` falls back to `MeshWindingNumberSolidify` (`mesh_ops/MeshRobustRepairCore.cs:359`).
  - Near open boundary rims, `Solidify` contours detached floating grid islands in empty space (with input winding `|w| < 0.25`) and bulging false lids, yet returns `Apply() == true` with `ResultLosses == Losses.None` (`mesh_ops/MeshRobustRepair.cs:561,1763-1768`).
- **Checked on 3+ other Thingi10K models:**
  - `38643` (`patch_hole 35%`, `Solidify`): `bodies 1 -> 11`, `rep_far = 13.45%`, `vol_err = 19.17%`
  - `113420` (`cutout_wall 35%`, `Solidify`): `bodies 1 -> 6`, `rep_far = 17.07%`, `vol_err = 31.87%`
  - `47851` (`cutout_wall 35%`, `Solidify`): `bodies 1 -> 6`, `rep_far = 3.78%`, `vol_err = 38.06%`
  - `1514904` (`cutout_wall 35%`, `Solidify`): `bodies 1 -> 4`, `vol_err = 35.72%`
  - `76907` (`cutout_wall 35%`, `Solidify`): `bodies 1 -> 2`, `rep_far = 15.48%`, `vol_err = 33.36%`
- **Procedural red test:** `OpenPatchHole_SolidifyEmitsFloatingIslandsUnmarked` (480-triangle torus with a single-component 15% patch hole -> `Solidify`, `ResultLosses == None`, outputs `4` disconnected bodies including `3` detached floating specks in empty space).
- **Open issues:** Directly overlaps **`#3719`** (`MeshRobustRepair: Solidify fills narrow gaps and closes open shells with a false lid, without a mark in ResultLosses`) and **`#3733`**.

### 3. `apply_readings` / `apply_two_readings` skips `Drop` on mixed-winding `doubled_tris`, accepting Stage-1 chord/hollow corruption unmarked — **10 / 40 ordinary models** (`11` cases on pure `doubled_tris` `15%–50%`)
- **Cause (`file:line`):**
  - `MeshRobustRepairRepeats.Drop()` (`mesh_ops/MeshRobustRepairRepeats.cs:27-36,173-218`) already drops mixed opposite/same-winding duplicate patches cleanly (`PassThrough`).
  - However, `apply_readings()` (`mesh_ops/MeshRobustRepair.cs:1272`) calls only `DropMistakes()` (`mesh_ops/MeshRobustRepairRepeats.cs:43-80`), which ignores `bothWays` and returns `0` whenever any opposite-winding duplicate leaves `open != 0` (`mesh_ops/MeshRobustRepairRepeats.cs:77`).
  - Stage 1 (`MeshAutoRepair`) then turns the remaining duplicate triangles into folded ribbons (`oriented_as_given` at `mesh_ops/MeshRobustRepairVolumeChecks.cs:116` / `OrientedByReference` at `mesh_ops/MeshRobustRepairClean.cs:109` flips a ribbon, creating an interior `w = -1` pocket that `ExactResolve` carves into a hollow) or giant bridging chords.
  - `apply_two_readings()` (`mesh_ops/MeshRobustRepair.cs:1298-1306`) measures `loss_before <= MeshRobustRepairLoss.MaxShare` (`0.01`) and skips `FullReading` (`mesh_ops/MeshRobustRepair.cs:1472`), returning the corrupted result with `RepeatedTrianglesDropped == 0` and `ResultLosses == Losses.None`.
- **Checked on 3+ other Thingi10K models (verified 4/4 return exact `PassThrough` with `FullReading = true`):**
  - `47851` (`doubled_tris 15%`, `ExactResolve`): `rep_far = 5.88%` bridging chords
  - `472004` (`doubled_tris 15%`, `ExactResolve`): `rep_far = 1.81%` bridging chords
  - `1036464` (`doubled_tris 50%`, `ExactResolve`): `rep_far = 1.71%` bridging chords
  - `49378` (`doubled_tris 15%`, `ExactResolve`): `bodies 1 -> 2`
  - `65149` (`doubled_tris 15%`, `ExactResolve`): `bodies 1 -> 2`
  - `188499` (`doubled_tris 50%`, `Solidify`): `hollows 0 -> 1`, `vol_err = 1.96%`
- **Procedural red test:** `DoubledTrianglesMixedWinding_DefaultRepairSkipsDropAndEmitsSpuriousHollowUnmarked` (320-triangle torus with 40 connected alternating opposite/same-winding duplicate triangles -> `RepeatedTrianglesDropped == 0`, `ExactResolve`, `ResultLosses == None`, outputs `2` components with a `vol = -0.5238` spurious interior hollow spanning `21%` of torus diagonal).
- **Open issues:** Broadly overlaps `#3733` (and `#3693` for slowness on doubled triangles); no dedicated open issue for `DropMistakes` / `apply_two_readings` skipping `Drop` on mixed-winding repeats.

### 4. `KeepIntersectingFills = true` disables `replace_intersecting_fills()` (`LiepaHoleFill`), sending self-intersecting `MinimalHoleFill` caps to `ExactResolve` — **8 / 40 ordinary models** (`10` cases on non-split small open holes `0.1%–5%`; `10/40` models / `14` cases including 2 split-body 35% rows)
- **Cause (`file:line`):**
  - `mesh_ops/MeshRobustRepairCore.cs:152` hardcodes `KeepIntersectingFills = true` on Stage 1's `MeshAutoRepair`, bypassing `replace_intersecting_fills()` (`mesh_ops/MeshAutoRepair.cs:657,664-701`).
  - On small curved/thin-walled open holes where `MinimalHoleFill { CheckFill = false }` (`mesh_ops/MeshAutoRepair.cs:599,641`) cuts across the surface or through an intact opposing wall, standalone `MeshAutoRepair` (`KeepIntersectingFills = false`) replaces the fill with a clean non-intersecting `LiepaHoleFill` (`NotCleanReason == ""`, 1 component, original genus).
  - `MeshRobustRepair` keeps the self-intersecting fill and hands it to `ExactResolve` (`mesh_ops/MeshRobustRepairExactResolve.cs:136`), which carves spurious extra bodies/cavities or punches through intact opposing walls while returning `Apply() == true` with `ResultLosses == Losses.None`.
- **Checked on 3+ other Thingi10K models:**
  - `232909` (`patch_hole 1%`, `ExactResolve`): `hollows 0 -> 1` (`28`-tri interior hollow `vol = -0.168`), while standalone `MeshAutoRepair` yields `comps = 1, hollows = 0, NotCleanReason == ""`
  - `1514904` (`patch_hole 0.1%`, `ExactResolve`): `bodies 1 -> 3`
  - `100339` (`patch_hole 1%`, `ExactResolve`): `bodies 1 -> 3`
  - `472136` (`cutout_wall 1%`, `ExactResolve`): `bodies 1 -> 3` (and `mix_patch_flip 5%`: `bodies 1 -> 2, hollows 0 -> 2`)
  - `1411169` (`patch_hole 5%`, `ExactResolve`): `bodies 1 -> 2`, `rep_far = 2.17%`, `vol_err = 2.94%`
- **Procedural red test:** `SmallOuterHoleOnThinCurvedShell_KeepIntersectingFillsPunchesThroughIntactWallUnmarked` (1,152-triangle genus-0 thin wavy dome with a `0.50%`-area single-loop outer-wall hole and intact inner wall -> standalone `MeshAutoRepair { PostRepairCleanup = true }` closes cleanly with `Euler = 2`, `NotCleanReason == ""`, whereas `MeshRobustRepair` punches 2 through-holes through the intact inner wall: `Euler = -2`, genus 2, `ResultLosses == None`).
- **Open issues:** Broadly overlaps `#3733`; no dedicated open issue for `KeepIntersectingFills = true` skipping `LiepaHoleFill` in `MeshRobustRepairCore.cs:152`.

## 4. Disproved Findings & Non-Bug Artifacts (Counted & Deleted)

- **Disproved (`1` proposed cause, test deleted):** `moved_verts` (`29/40` models, `52` cases) and the vertex-fold component of `mix_move_double` (`28` cases).
  - The blind doubter disproved the 3-vertex folded-box test (`ResolveLostParts`, default on per `#3413`, intentionally re-resolves `|w| > 0` and sets `ResolvedOpenInput = true` when a closed folded `w = -1` blister exceeds 1% area).
  - Follow-up verification on the Thingi10K hits (`188499` `moved_verts 5%`, `65149` `moved_verts 35%`) confirmed that the volume drops (`188499`: `refVol = 5778.4` -> `dmgSignedVol = 4527.8`, `-21.6%` already in the damaged mesh, `rrVol = 4556.1`) and micro-pockets (`1e-6–8e-4` volume) are **defined by the self-folded damaged input's own `{w > 0}` solid**, not silent `MeshRobustRepair` errors.
- **Generator artifacts (`4` rows):** Multi-body `patch_hole` whole-body deletions (`914675` x2, `70058`, `1489599`) where the damaged input was already clean (`PassThrough`).

## 5. Weakest Point of `MeshRobustRepair`

- **Sharpest reliability cliff (unmarked errors + timeouts): `t_junctions` above 5% surface share.** Reliability drops abruptly from **`39/40` right at `5%`** (`0` timeouts) to **`7/40` right, `30/40` unmarked wrong, `3/40` timeout at `15%`**, and **`14/40` timeouts at `35%`** (42% of all timeouts in the entire 1,840-case study). Once adjacent split triangles form bent multi-edge T-junction loops, `zip_flat_loops` is both disabled (`KeepIntersectingFills = true`) and restricted to collinear loops, causing Stage 1 to shatter the mesh and `ExactResolve` to emit 2–35 spurious bodies/cavities and bridging chords unmarked.
- **Largest macroscopic silent shape distortion:** **`Solidify` on `15%–35%` `patch_hole` / `cutout_wall`** (`28/40` models, up to `11` bodies via detached floating grid islands, `17%` far surface, `38–61%` volume deviation unmarked, overlapping `#3719`).

## 6. Relevant Open Issues (Cross-Checked, Excluding `#3898`)

- `#3719` — `MeshRobustRepair: Solidify fills narrow gaps and closes open shells with a false lid, without a mark in ResultLosses` (directly hit by Cause 2)
- `#3733` — `Repair: notice a wrong shape without knowing the right one (test of new checks)` (broadly overlaps Causes 1–4)
- `#3195` — `Repair fidelity: model 888456 keeps Hausdorff 0.0144 after ExactResolve`
- `#3494` — `Repair: alpha wrap reports success although it is only a thin skin (up to 98 % of the solid missing)`
- `#3693` — `20 s rule: MeshRobustRepair takes 26-29 s on 312-600 triangles stored twice` (relates to our 5 `doubled_tris 50%` timeouts)
- `#4322`, `#2429`, `#2431`, `#2221` — 20 s rule and `MeshRobustRepair` runtime/exact-stage performance (relates to our 33 timeouts at 30 s, led by `t_junctions 35%` [14] and `doubled_tris 50%` [5])
- `#3968` — `Quick test selection skips the RobustRepair test classes for a change in MeshRobustRepair`

## 7. Build & Test Verification

- `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 -m:2` — `0 Error(s)`
- `DOTNET_PROCESSOR_COUNT=2 dotnet test tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 --no-build --filter "FullyQualifiedName~BugHuntG5.Damage" --verbosity normal` — **`4 / 4 Failed` (100% RED, 0 passed)**
- `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net48 -p:TestNet48=true -m:2` — `0 Error(s)`
- Temporary Thingi10K STL directory deleted; `git diff origin/master --name-only` contains only `tests/geometry3Sharp.Tests/BugHuntG5/Damage/REPORT.md` and `tests/geometry3Sharp.Tests/BugHuntG5/Damage/Confirmed/MeshRobustRepairDamageTests.cs`.
