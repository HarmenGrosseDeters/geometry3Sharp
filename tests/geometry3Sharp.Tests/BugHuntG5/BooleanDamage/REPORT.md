# BugHuntG5 — `SolidBooleanPipeline` Controlled Damage Reliability Study

- **Branch:** `bughunt-g5-boolean-damage` (branched from `bughunt-g5-damage` at `8a5e6c1f`, merged `origin/master` `efdea005`)
- **Operation under test:** `SolidBooleanPipeline` with all **new defaults** on `efdea005` (`RepairOnRefusal = true`, `RepairOnRefusalNewSurface = false`, `RepairOnRefusalRefuseNotConfirmed = true`, `RepairOnRefusalRemember = false` in the harness so each case runs cold)
- **Dataset:** The same 40 random closed, clean Thingi10K solids from the repair study (seed `20261227`, `1,020–34,012` triangles, all passing `MeshRobustRepair.NotCleanReason(m, true) == ""`), paired into `40` verified overlapping pairs:
  - `14 Union` (`7` damage `A`, `7` damage `B`)
  - `13 Difference` (`6` damage `A`, `7` damage `B` so sheet-routing is exercised)
  - `13 Intersection` (`7` damage `A`, `6` damage `B`)
  - All 40 undamaged baseline pairs passed both `SolidBooleanPipeline` (`Solid` / `SolidWithContacts`, `35–1,064 ms`) and the independent boolean judge (`Right`).
  - Real models were stored only under a temporary directory outside the repository and deleted after diagnosis.
- **Damage grid:** Exact same `12` damage types and `46` `(type, step)` combinations as `bughunt-g5-damage` (`40 × 46 = 1,840` cases, `<= 2,000`, `30 s` `CancellationToken` cap, `DOTNET_PROCESSOR_COUNT=2 taskset -c 0,1`).
- **Overall outcomes (`1,840` cases):**
  - **Right:** `1,069` (`1,018` unmarked + `51` marked)
  - **Refused:** `661` (`488` with `RepairResultRefused = true`, `173` with `RepairResultRefused = false`)
  - **Marked (all verdicts):** `72` (`51` right + `13` wrong + `8` unclear; marks are `ClosedOpeningNotConfirmed` [65], `RoundingRemoved=1` [7], with 1 overlap)
  - **Wrong without a mark:** `81` (`50` `moved_verts`/`mix_move_double`, `16` `t_junctions` confirmed Cause 1, `8` `patch_hole`/`cutout_wall`/`mix_patch_flip`, `4` BFS whole-body generator artifacts, `2` `p=8` judge QMC false alarms, `1` `p=19` `SheetRole` on a 34.4%-open `Difference` tool)
  - **Unclear (unmarked):** `7`
  - **Timeout (`30 s`):** `1` (`p=21`, `130015 Union 472136`, `t_junctions@0.15`, `33.1 s`)

By operation (`1,840` cases):
- `Union` (`644`): `365` right, `7` right (marked), `225` refused, `4` wrong (marked), `35` wrong (no mark), `5` unclear, `2` unclear (marked), `1` timeout
- `Difference` (`598`): `333` right, `18` right (marked), `217` refused, `6` wrong (marked), `22` wrong (no mark), `0` unclear, `2` unclear (marked)
  - Damaged `A`: `129` right, `12` right (marked), `110` refused, `4` wrong (marked), `19` wrong (no mark), `2` unclear (marked)
  - Damaged `B`: `204` right, `6` right (marked), `107` refused, `2` wrong (marked), `3` wrong (no mark)
- `Intersection` (`598`): `320` right, `26` right (marked), `219` refused, `3` wrong (marked), `24` wrong (no mark), `2` unclear, `4` unclear (marked)

## 1. Independent Judge Gate (Zero Library Code)

`tools/BooleanDamageHarness/BooleanJudge.cs` reuses `IndependentJudge.cs`'s AABB-BVH, Ericson point-to-triangle distance, 3–5 ray parity, Neumaier volume, and exact `BigInteger` `Orient3d` crossing check, evaluating `inA <op> inB` directly on the undamaged reference solids `refA`, `refB` (and `addedBody` for `overlapping_body`).

- **Synthetic gate (`--gate`):** `3 / 3` good (`Union`, `Difference`, `Intersection` `volErr = 0.00000, iou = 1.0000`), `4 / 4` planted faults caught (`return A unchanged`, `union as intersection`, `flipped orientation`, `single-triangle hole`).
- **5-pair Thingi10K gate (`--pilot5`):** `5 / 5` clean pairs `Right` (`volErr <= 0.00217, iou = 1.0000, repFar = 0.0000, undamLost = 0.0000`), `5 / 5` planted wrong results `Wrong`:
  - Pair 0 (`229599 Union 1411169`): `planted_return_A_unchanged` → `Wrong` (`volErr = 0.9294, iou = 0.0652`)
  - Pair 1 (`1411169 Difference 113420`): `planted_1.5pct_vol_scale` → `Wrong` (`volErr = 0.0147, iou = 0.9576`)
  - Pair 2 (`113420 Intersection 103142`): `planted_inside_out` → `Wrong` (`inverted_orientation`)
  - Pair 3 (`103142 Union 472030`): `planted_open_hole` → `Wrong` (`open_boundary_edges=3`)
  - Pair 4 (`257593 Difference 472030`): `planted_floating_speck` → `Wrong` (`bodies=3_vs_2; rep_far=0.0198`)

## 2. Full 40-Pair Reliability Table (1,840 Cases, Seed `20261227`)

| Damage Type | Step | Med Actual | Right | Right (Mark) | Refused | Wrong (Mark) | Wrong (No Mark) | Unclear | Unclear (Mark) | Timeout |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `patch_hole` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `patch_hole` | 1.0% | 1.02% | 26 | 9 | 4 | 0 | 0 | 0 | 1 | 0 |
| `patch_hole` | 5.0% | 5.05% | 5 | 8 | 24 | 0 | 2 | 1 | 0 | 0 |
| `patch_hole` | 15.0% | 15.04% | 5 | 0 | 33 | 0 | 1 | 1 | 0 | 0 |
| `patch_hole` | 35.0% | 35.03% | 1 | 0 | 31 | 0 | 6\* | 0 | 2 | 0 |
| `scattered_holes` | 0.1% | 0.12% | 38 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 1.0% | 1.02% | 37 | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 5.0% | 5.02% | 33 | 7 | 0 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 15.0% | 15.03% | 9 | 2 | 29 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 35.0% | 35.04% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 0.1% | 0.12% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 1.0% | 1.01% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 5.0% | 5.02% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 15.0% | 15.10% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 35.0% | 35.04% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `moved_verts`† | 0.1% | 0.11% | 38 | 0 | 0 | 0 | 2† | 0 | 0 | 0 |
| `moved_verts`† | 1.0% | 1.03% | 36 | 0 | 0 | 0 | 4† | 0 | 0 | 0 |
| `moved_verts`† | 5.0% | 5.03% | 30 | 0 | 0 | 1 | 9† | 0 | 0 | 0 |
| `moved_verts`† | 15.0% | 15.01% | 26 | 0 | 0 | 1 | 13† | 0 | 0 | 0 |
| `moved_verts`† | 35.0% | 35.02% | 17 | 0 | 0 | 2 | 21† | 0 | 0 | 0 |
| `overlapping_body` | 1.0% | 1.00% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 5.0% | 5.00% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 15.0% | 15.00% | 39 | 0 | 0 | 0 | 1‡ | 0 | 0 | 0 |
| `overlapping_body` | 35.0% | 35.00% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 0.1% | 0.12% | 21 | 0 | 19 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 1.0% | 1.03% | 5 | 0 | 35 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 5.0% | 5.06% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 15.0% | 15.04% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 50.0% | 50.02% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `cutout_wall` | 1.0% | 1.01% | 33 | 3 | 1 | 0 | 1 | 1 | 1 | 0 |
| `cutout_wall` | 5.0% | 5.03% | 12 | 4 | 22 | 0 | 2 | 0 | 0 | 0 |
| `cutout_wall` | 15.0% | 15.04% | 3 | 0 | 37 | 0 | 0 | 0 | 0 | 0 |
| `cutout_wall` | 35.0% | 35.03% | 0 | 0 | 39 | 0 | 0 | 1 | 0 | 0 |
| `t_junctions` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 1.0% | 1.01% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 5.0% | 5.03% | 38 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `t_junctions` | 15.0% | 15.04% | 12 | 2 | 7 | 6 | 12 | 0 | 0 | 1 |
| `t_junctions` | 35.0% | 35.03% | 0 | 0 | 37 | 1 | 2 | 0 | 0 | 0 |
| `mix_patch_flip` | 5%+5% | 10.06% | 6 | 1 | 27 | 2 | 0 | 2 | 2 | 0 |
| `mix_patch_flip` | 15%+15% | 30.06% | 2 | 0 | 36 | 0 | 1 | 1 | 0 | 0 |
| `mix_scat_tjunc` | 5%+5% | 10.11% | 27 | 10 | 1 | 0 | 0 | 0 | 2 | 0 |
| `mix_scat_tjunc` | 15%+15% | 30.40% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `mix_move_double`† | 5%+5% | 10.08% | 0 | 0 | 39 | 0 | 1† | 0 | 0 | 0 |
| `mix_move_double`† | 15%+15% | 30.19% | 0 | 0 | 40 | 0 | 0 | 0 | 0 | 0 |
| `mix_overlap_flip` | 5%+5% | 10.01% | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `mix_overlap_flip` | 15%+15% | 30.20% | 39 | 0 | 0 | 0 | 1‡ | 0 | 0 | 0 |

*\*Includes 4 BFS whole-body deletions (`p=9`, `p=10` on `70058`; `p=29`, `p=30` on `1489599`) where the damaged input was already closed (`openShare = 0.0000`, `route = ""`), plus `p=19` (`188499 Diff 130015`, `SheetRole` on a 34.4%-open tool).*
*†`moved_verts` (`49` unmarked, `46` with empty route) is winding-closed self-folded input geometry; see §4.*
*‡Both `p=8` `overlapping_body@0.15` and `mix_overlap_flip@0.15` are judge QMC variance on a tiny intersection volume (`0.0577`); exact cross-check on `overlapping_body@0.15` gave `diff = 1.924e-15`.*

### Comparison vs `MeshRobustRepair` Damage Study (`bughunt-g5-damage`, `1,840` cases each)

| Metric | `MeshRobustRepair` (`bughunt-g5-damage`) | `SolidBooleanPipeline` default (`efdea005`) |
|---|---:|---:|
| Right (unmarked + marked) | `1,279` | `1,069` (`1,018` + `51` marked) |
| Refused | `7` | `661` (`488` `RepairResultRefused=1`, `173` `=0`) |
| Wrong (marked) | `161` | `13` (`7` `ClosedOpeningNotConfirmed`, `6` `RoundingRemoved=1`) |
| Wrong (no mark) | `203` (`115` confirmed library) | `81` (`50` `moved_verts`/`mix_move_double`, `16` confirmed Cause 1) |
| Unclear (unmarked + marked) | `157` | `15` (`7` + `8` marked) |
| Timeout (`30 s`) | `33` | `1` |

The new default eliminates almost all `Solidify` errors and cuts timeouts from `33` to `1`, by refusing `661` cases instead of returning uncertain new-surface fallbacks.

## 3. Confirmed Causes (Failing Test + Blind Second Reader + 3+ Other Models)

### Cause 1: Bent multi-edge T-junction loops (`t_junctions`) invent chordal fills and spurious cavities/bodies via `ExactResolve`, accepted unmarked by `SolidBooleanPipeline` — **15 / 40 pairs unmarked** (`16` cases across `12` distinct damaged models; `22 / 40` pairs / `23` cases including `7` marked, plus `1` timeout)

- **Blind second reader:** **Confirmed defect** (in `MeshAutoRepair` / `MeshRobustRepair` Stage 1 + `ExactResolve`, exposed by default `SolidBooleanPipeline` `RepairOnRefusal = true`). Note: the confirmation marks themselves (`RepairVolumeNotConfirmed`, `ClosedOpeningNotConfirmed`, `RepairResultError`, `DividedSpaceVolumeShare`) behave per their 1% documented contract; the defect is that repair invents chordal faces `> 0.005 * diag` away from zero-width T-junction slits and turns them into spurious interior cavities and detached bodies.
- **Exact mechanism (`file:line`):**
  1. `damaged` is not winding-closed (unsplit edges do not share midpoint vertices), so `SolidBooleanPipeline` refuses with `OpenInput` and enters `RepairOnRefusal` (`mesh_ops/SolidBooleanPipeline.RepairOnRefusal.cs:639`, `MarkLostSurface = false`, `NewSurfaceFallback = false`).
  2. `MeshRobustRepairCore.cs:152` runs `MeshAutoRepair` with `KeepIntersectingFills = true`, disabling both `zip_flat_loops()` (`mesh_ops/MeshAutoRepair.cs:882-883`) and `replace_intersecting_fills()` (`mesh_ops/MeshAutoRepair.cs:669-670`). Even if enabled, `zip_flat_loops()` rejects non-collinear loops (`mesh_ops/MeshAutoRepair.cs:897-898`).
  3. `MinimalHoleFill { CheckFill = false }` (`mesh_ops/MeshAutoRepair.cs:600, 642`) bridges bent loops across dihedral corners; `resolve_exactly(...)` (`mesh_ops/MeshRobustRepairCore.cs:255`, `mesh_ops/MeshRobustRepairExactResolve.cs:50+`) converts those self-intersecting fills into closed, manifold spurious cavities and detached bodies (`ResultLosses == None`).
  4. `volume_check` (`MinVolumeIoU = 0.99`) passes, and downstream `SolidBooleanPipeline` checks stay below `0.01` (`RepairResultError <= 0.0037`, `ClosedOpeningVolumeShare <= 0.0097`, `RepairLostParts == 0`), returning `ResultKind = SolidWithContacts` (on Thingi10K) or `Solid` (on the star prism) with zero marks.
- **Checked on 12 distinct damaged Thingi10K models (`15` pairs unmarked; `>= 3` extra models):**
  - `p=3` (`103142 Union 472030`, dmg `B=472030`, `@0.35`): `comps=19, negComps=16, minNeg=-0.2603, contacts=84, repErr=0.0009, closedOpen=0.0097`
  - `p=4` (`257593 Difference 472030`, dmg `A=257593`, `@0.15`): `comps=17, negComps=2, contacts=176, repErr=0.0012, closedOpen=0.0063`
  - `p=24` (`636819 Union 55963`, dmg `A=636819`, `@0.15`): `comps=26, negComps=5, contacts=206, repErr=0.0009, closedOpen=0`
  - `p=30` (`1489599 Union 49378`, dmg `A=1489599`, `@0.15`): `comps=6, negComps=2, contacts=50, repErr=0.0005, closedOpen=0.0046`
  - `p=33` (`40915 Union 77922`, dmg `B=77922`, `@0.15`): `comps=12, negComps=5, contacts=45, repErr=0, closedOpen=0.0067`
  - `p=35` (`71264 Intersection 996813`, dmg `B=996813`, `@0.15`): `comps=9, negComps=2, contacts=36, repErr=0.0037, closedOpen=0.0004`
  - `p=18` (`76907 Union 188499`, dmg `A=76907`, `@0.35`): `comps=6, negComps=3, contacts=33, repErr=0.0031, closedOpen=0.0023`
  - Additional unmarked pairs: `p=3 @0.15` (`472030`, `comps=4`), `p=6 @0.15` (`196188`, `comps=3`), `p=8 @0.15` (`91610`, `b=3->4`), `p=21 @0.05` (`472136`, `b=1->4, h=0->1`), `p=22 @0.05` (`472136`, `b=2->9, h=0->2`), `p=25 @0.15` (`132431`, `b=7->8`), `p=26 @0.15` (`132431`, `b=15->17`), `p=36 @0.15` (`996813`, `b=1->4, h=0->1`), `p=38 @0.15` (`972829`, `b=2->5`).
- **Procedural red test:** `BentTJunctionLoops_DefaultPipelineAcceptsSpuriousCavityUnmarked` in `tests/geometry3Sharp.Tests/BugHuntG5/BooleanDamage/Confirmed/SolidBooleanPipelineDamageTests.cs` (`comps=2, negVol=-0.22085, kind=Solid, repErr=0, closedOpen=0.005843`).
- **Open issues:** Overlaps `#1786`, `#3733`, `#4098`; no dedicated open issue yet for bent T-junction loops / `KeepIntersectingFills = true`.

## 4. Disproved Candidates, Policy Observations & Non-Bug Artifacts

- **Disproved test (deleted after blind second-reader review): `MissingLobeAcrossNarrowNeck_DefaultPipelineReturnsTruncatedSolidUnmarked`.**
  - Removing all triangles with `centroid.x > 11.9` deletes 100% of the outer lobe behind a `1×1` neck, leaving geometry indistinguishable from a stub missing its flat `1×1` end cap.
  - All three metrics matched their exact documented formulas (`OpenShare = 0.0016 < 0.25`, `ClosedOpeningVolumeShare = 0.00031 < 0.01`, `RepairResultError = 0.00000`).
  - **Related sweep observations (documented hemisphere-bound limit):** `p=14` (`363825`, `patch_hole@0.05`: `volErr=7.04%, closedOpen=0.00000`; `mix_patch_flip@0.15`: `volErr=3.84%, closedOpen=0.00000`), `p=24` (`636819`, `patch_hole@0.15`: `volErr=10.58%, closedOpen=0.00667`), `p=36` (`996813`, `patch_hole@0.35`: `volErr=2.45%, input lost 34.71%, closedOpen=0.00187`), `p=3` (`472030`, `cutout_wall@0.35`: `volErr=4.78%, closedOpen=0.00636`), and `p=35` (`996813`, `mix_patch_flip@0.05`: `volErr=11.86%, closedOpen=0.00482`) all had `closedOpen < 0.01` and no mark.
- **Safe-refusal cliff on `doubled_tris` (policy, zero silent wrong results):** `19/40` refused even at `0.1%`, `35/40` at `1%`, and `40/40` at `5%–50%` (plus `39/40` and `40/40` on `mix_move_double`). Root mechanism: `SolidBooleanPipeline.RepairOnRefusal.cs:124` (`neverConfirmed`) skips `MeshRobustRepair` whenever `DoubledPartsMode == ReadOneSide` sets `UnclearSides = true` on even a tiny duplicate patch (whereas `MeshRobustRepair` returns `PassThrough` with `IoU = 1.0` on `0.1%–5%` in the cases sampled: `p=0 @0.001/@0.01`, `p=1 @0.01`, `p=2 @0.01`, `p=3 @0.001`, `p=4 @0.001`).
- **Cross-reference to Repair Study Cause 4 (`KeepIntersectingFills = true` on open holes):** In this sweep, `p=36` (`996813`, `patch_hole@0.05` & `@0.35`) and `p=39` (`229599`, `cutout_wall@0.05`) gave `comps=2` under `MeshRobustRepair` (`KeepIntersectingFills = true`) versus a clean `comps=1, NotCleanReason == ""` under standalone `MeshAutoRepair` (`KeepIntersectingFills = false`).
- **Single-pair `SheetRole` observation (`p=19`):** `24` `Difference` cases took `SheetRole` without fallback; `23/24` were `Right`. The 1 failure (`p=19`, `188499 Diff 130015`, `patch_hole@0.35`) had `openShare = 0.3440`, whose hole stayed outside the workpiece, and returned `Solid` with `volErr = 4.80%, repFar = 2.12%, b=3->2` unmarked.
- **`moved_verts` (`49` unmarked, `46` with empty route; `4` marked) & `mix_move_double` (`1` unmarked):** Winding-closed self-folded inputs pass straight through the boolean resolving their own `{w > 0}` solid (same conclusion as `bughunt-g5-damage`). One `Intersection` (`p=38`, `moved_verts@0.05`) amplified a `2.5%` moved input volume into `volErr = 11.02%`.
- **Generator artifacts (`4` rows):** `patch_hole@0.35` on `70058` (`p=9, p=10`) and `1489599` (`p=29, p=30`) deleted 100% of a smaller closed body (`openShare = 0.0000`, `route = ""`).
- **Judge QMC false alarms (`2` rows):** `p=8` `overlapping_body@0.15` (`pipeV = 0.0576992837`, exact `0.0576992837`, `diff = 1.924e-15`) and `p=8` `mix_overlap_flip@0.15` (tiny intersection volume `0.0598`).
- **Independent judge contact-ray note:** In `t_junctions` (`p=3, 4, 24, 30`), `IndependentJudge.AnalyzeTopology` flagged `inverted_orientation` due to contact-vertex rays, while a direct `WindingNumber` nesting check reported `wrongOrient = 0`; the spurious cavities and extra components themselves (`comps = 6–26`, `negComps = 2–16`) are real.

## 5. Build, Test & Cleanup Verification

- `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 -m:2` — `0 Error(s)`
- `DOTNET_PROCESSOR_COUNT=2 taskset -c 0,1 dotnet test tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 --no-build --filter "FullyQualifiedName~BugHuntG5.BooleanDamage" --verbosity normal` — **`1 / 1 Failed` RED** (`BentTJunctionLoops_DefaultPipelineAcceptsSpuriousCavityUnmarked`)
- `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net48 -p:TestNet48=true -m:2` — `0 Error(s)`
- Temporary real-model directory and scratch diagnostics deleted; no mesh files exist in the repository.
