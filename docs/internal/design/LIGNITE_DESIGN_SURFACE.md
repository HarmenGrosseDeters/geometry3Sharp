# Lignite demo: design surfaces and cut-to-design

Status: PR 1 implemented (2026-12-20). Code: `demos/LigniteDesktop/DesignSurface.cs`, `demos/LigniteDesktop/CutToDesignPlanner.cs`, opt-in hook in `MiningPlan.cs` and `AutoMineCoordinator.cs`; tests: `DesignSurfaceTests`. All outputs are **NON-CERTIFIED**, and the **planner comparison uses synthetic geology** (the subsurface coal seam, partings, dip, and fault are assumed/modelled rather than measured; only surface rasters come from real NRW `DGM1` / `bDOM50` data).

## 1. Motivation and prior art

Previously, `AutoMineCoordinator.BuildAndStart` placed benches by slope/elevation heuristics and excavators cut local slices without a target elevation, so machines could dig air or leave uncoordinated terrain. Existing geometry (`PitDesign`, `PitBlockModel`, `CutBlockPlan`, `SurveyReconciliation`) was not wired into the live cut loop.

Prior art: civil earthworks tools (Civil 3D, 12d, Trimble Business Center) compute cut/fill against an explicit rule-based design surface separately from existing ground (`EG`). Open-pit planners separate ultimate pit shell optimization (Lerchs & Grossmann 1965; Hochbaum pseudoflow) from bench/berm design and sequencing (Hustrulid, Kuchta & Martin 2013).

## 2. What is built (PR 1)

- **`DesignSurface`** (`demos/LigniteDesktop/DesignSurface.cs`): wraps a raw target height function with `DesignSurfaceKind` (`CutOnly`, `FillOnly`, `Mixed`), `DesignSurfaceProvenance` (recording rule inputs and `UsesFutureEpoch = false`), and adapters to `CutFillGrid` and `SurveyReconciliation.Reconcile`.
- **Symmetric adapter**: `DesignSurface.FromPitDesign` matches `PitDesign.DesignZ` bit for bit.
- **Directional rule factory**: `DesignSurface.FromDirectionalRules` builds eccentric strictly-nested convex benches shifted by `0.5 * (WorkingBerm - FinalWallBerm)` per bench along `MiningDirectionRad`, giving `WorkingBermM` on the advancing face and `FinalWallBermM` on the final wall. Every wall face keeps slope `tan(BatterDeg)` (never steeper) and every berm stays flat.
- **Terrain rule factory**: `DesignSurface.FromTerrainRules` fits the floor/rim contour from epoch E0 only via `PitFit.FromTerrain` and optional seam base callback.
- **`CutFillGrid`** (kept in `demos/LigniteDesktop/`): gridded `delta = current - target` with `CutM3`, `FillM3`, `NetM3`, extrema, invalid-cell count, `ProgressFrom`, and `CutVolumeIoU`.
- **`CutToDesignSchedule`** (`demos/LigniteDesktop/CutToDesignPlanner.cs`): splits `max(0, current - target)` into bench x sector x band blocks with top-down precedence, skips blocks with volume <= `minBlockCutM3` as `SkippedEmpty`, and provides `ClipFloorToDesign` / `TargetFloorForFootprint`.
- **Live execution (opt-in)**: `MiningOptions.TargetSurfaceZ` (default `null`) clips every strip cutter floor to `max(sliceFloor, max targetZ in footprint)` and skips air strips (`SkippedAirStrips`) without carving. `AutoMineCoordinator.StartDesignSurface` dispatches only non-empty ready blocks and advances through the schedule as blocks finish.

## 3. Pre-registered checks (PR 1)

- **D1 (no air / no overcut)**: `AutoExcavatorUnit` with `TargetSurfaceZ` never cuts below the target in `HeightGrid` or `ExactBoolean` (`SurveyReconciliation` over-excavation ~0, `WorldOverhangColumns() == 0`, 0 fall-backs). On already-reached ground, `SkippedAirStrips > 0` and 0 m3 removed.
- **D2 (conservation & IoU)**: `CutFillGrid` matches analytic lowered-box / fill-box volumes, exact IoU values (1, 0, 0.5), and `SurveyReconciliation`'s `PrismReference` on a procedural tilted plane.
- **D3 (invariance & determinism)**: whole-cell + 500 m datum shift preserves `CutFillGrid` volumes and schedule block counts; repeated runs match exactly.
- **Non-circularity canary**: changing mock held-out E2 (2025) surfaces leaves `DesignSurface.TargetZ` bit-identical while changing `CutVolumeIoU`.

## 4. Phase 2 validation rule (non-circular 2025 comparison — synthetic geology)

The design surface `D` must never read the 2025 epoch (`E2`). Validation decomposes error across three pairs: `D` vs `E2` (design/rule gap), `S` vs `D` (execution gap via `SurveyReconciliation`), and `S` vs `E2` against `E0` vs `E2` (net gain, reporting the +-0.7 m E2 noise band of [`LIGNITE_STRESS_TEST.md`](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/LIGNITE_STRESS_TEST.md)).

**Synthetic geology label (2026-12-20)**: the planner comparison is explicitly labelled **synthetic geology**. Real terrain rasters (`DGM1 2022`, `bDOM50 2025`) validate surface earthwork volumes, drift radar, and slope/grade checks, whereas the coal seam, partings, dip, and fault in `DgmTileStore.cs` are synthetic/assumed — so spatial `IoU` against `E2` (2025) is **not** a real-world mine-plan benchmark. On `#3000`, the `Pushback_P0_272M` `IoU = 0.098` diagnosis was closed as `stopped, cause not understood` (blind review: `#3000#issuecomment-7887917411`, GD NRW survey: `#3000#issuecomment-7888199198`), with no block-value fix pre-registered. Before writing any borehole/seam-loading code, a 20-borehole sample of released (`status = 1`) Hambach logs from `bohrungen.nrw.de` / `https://www.bml3.nrw.de/service/bml?` (licence `dl-de/by-2-0`, approved by owner 2026-12-20) must confirm whether lignite seam roof/base depths can be read reliably.

**Pivot threshold (owner decision, 2026-12-20)**: if `D` vs `E2` yields cut-volume IoU < 0.3 or no improvement over `E0` vs `E2`, stop tuning excavation heuristics and build an economic pit-shell step (Lerchs-Grossmann / pseudoflow) from papers and geology (never `E2`).

## 5. Follow-up phases

- Phase 3: paired dump design surface (repose cap + crawler keep-clear band) and cut-to-dump mass haul routing.
- Phase 4: unified road/ramp/belt corridors solved with `NetworkHeights.Solve`.
- Optional: Lerchs-Grossmann / pseudoflow pit shell if Phase 2 triggers the pivot threshold.
