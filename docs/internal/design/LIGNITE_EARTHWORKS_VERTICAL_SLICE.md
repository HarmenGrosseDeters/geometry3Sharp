# Lignite Earthworks Vertical Slice (Design Note)

Status: **Demo-only vertical slice (generic, `NON-CERTIFIED`, synthetic geology).** Zero changes to `math/` or `mesh_ops/`. Stacked on PR `#3185` (`#3145`).

## Purpose

Connect three existing demo modules into one end-to-end interactive view in `LigniteDesktop` (3D viewport overlays + MCP tools) without adding any new solver or standalone module:

1. **`DesignSurface`** ([LIGNITE_DESIGN_SURFACE.md](LIGNITE_DESIGN_SURFACE.md)) — builds a rule-based target surface from `E0` alone (never from `E2`, avoiding circular validation).
2. **`PushbackScheduler`** — schedules precedence-feasible, volume-capped pushback phases from a coarse `BlockModel3D` derived from `E0` and a synthetic seam floor (explicitly labelled synthetic geology per `#3000`).
3. **`SurfaceChangeRadar`** ([LIGNITE_DRIFT_RADAR.md](LIGNITE_DRIFT_RADAR.md)) — compares `E0 -> E2` with robust quantiles (`p5`, `p95`, `p95|dz|`), cut/fill/stable classification, and optional `bDOM - DGM` vegetation/building masking.

## Data Flow & Overlays

`EarthworksSliceRunner.Evaluate(...)` (pure C#, cross-platform, linked into `geometry3Sharp.Tests.csproj`) computes:

- **Planned cut/fill (`E0 -> Design`):** `CutFillGrid.Compute(epochE0, design.TargetZ, ...)` returning `CutM3`, `FillM3`, `NetM3`, and per-cell `DeltaZ`.
- **Pushback phases:** `PushbackScheduler.Schedule(...)` on a `BlockModel3D` built from `epochE0` and synthetic seam callbacks (`coalThicknessBetween` + `seamBaseZ`), producing phase cut/coal/waste volumes and a per-column earliest-phase index grid.
- **Actual `E0 -> E2` radar (optional):** when an `epochE2` sampler is provided, runs `SurfaceChangeRadar.Compare(epochE0, epochE2, ...)` (with optional `aboveGroundMask` and `excludeFromStableMask`; defaults `excludeFromStableMask` to the rule-based `E0` design cut footprint so a deep pit cut does not inflate `tau`), computes `actualCutFill = CutFillGrid.Compute(epochE0, epochE2, ...)`, and reports `PlannedVsActualCutIoU = CutFillGrid.CutVolumeIoU(plannedCutFill, actualCutFill)`.
- **Epoch order:** `E0` is always the older surface. With `useCopernicusComparison` the Copernicus surface is `E0` and the loaded terrain is `E2` (`EvaluateSinceOlderSurvey`), so ground dug since the older survey is cut, and the design and pushbacks start from the older surface. The pushback and radar drapes then lie on the loaded terrain, not on `E0`.
- **Change threshold:** without `FixedChangeThresholdM` it is derived from the ground outside the planned cut. Over an active mine much of that ground was dug or filled too: on the 10 x 10 km block at 50 m cells it came out at 132 m and hid half of the change. The Copernicus comparison therefore uses the fixed 8 m of `EpochDifference` (`EvaluateSinceCopernicus`), for the volumes and for `PlannedVsActualCutIoU`.
- **Three translucent `SubsurfaceMesh` viewport drapes** (double-sided, finite coordinates and colors, lifted by `OverlayLiftM >= 0`):
  - `ShowDesignSurface` / `SetDesignSurface`: target surface elevation surface lifted above `TargetZ` (cyan = cut below `E0`, amber = fill above `E0`).
  - `ShowPushbackPhases` / `SetPushbackPhases`: discrete 8-color phase drape lifted above `E0`.
  - `ShowRadarOverlay` / `SetRadarOverlay`: selectable `EarthworksOverlayMode` lifted above `E0`:
    - `ChangeClass` (red = cut, green = fill, grey = stable, purple = masked),
    - `SignedDelta` (diverging red/white/blue scaled to `max(|p5|, |p95|, threshold)`),
    - `PlannedVsActual` (green = both cut, red = actual cut only, blue = planned cut only, amber = actual fill, grey = neither/stable, purple = masked).

## MCP Tools & Validation

Both new tools are registered in `McpBridgeServer.cs`, explicitly marked **`NON-CERTIFIED`**, and validated atomically by `McpHandlerArgs.TryValidateToolArgs` (rejecting wrong JSON types, `NaN`, `±Infinity`, and out-of-range schema bounds before mutating viewport state):

- **`evaluate_earthworks_slice`** — evaluates `DesignSurface` + `PushbackScheduler` + optional `E0 -> E2` `SurfaceChangeRadar` on the loaded terrain window (using `CopernicusDem` or caller-provided real `E0`/`E2` data when available, keeping raw data outside the repository), uploads selected overlays to `Dx11Viewport`, and returns the generic JSON summary with `certified: false`, `nonCertified: true`, `syntheticGeology: true`, and `disclaimer`.
- **`set_earthworks_overlay`** — toggles `showDesignSurface`, `showPushbackPhases`, `showRadarOverlay`, and `overlayMode` without re-running the computation.

## Non-Goals & Caveats

- **Generic & non-certified:** Outputs are labelled `NON-CERTIFIED` and `syntheticGeology: true`; seam elevations are synthetic placeholders (`#3000`), not surveyed Hambach geology.
- **No parameter tuning to `E2`:** Pushback and design parameters are never fitted to match `E2`.
- **No committed rasters or local paths:** Real Hambach `E0`/`E2` checks run from local cache outside the repository; only aggregate numbers are reported.
- **No `math/` or `mesh_ops/` changes.**
