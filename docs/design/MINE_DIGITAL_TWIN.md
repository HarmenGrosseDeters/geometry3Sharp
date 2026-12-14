# Lignite mine demo: contracts toward a digital twin

Status: package 1 (workable ground) implemented 2026-12-14; packages 2 to 5 follow in this file. Source: the realism review of 2026-12-14 (defects D1 to D12, invariants T1 to T8). The demo is a model, not a twin: its only real data is a static DEM. **All outputs are non-certified.**

## 1. Verification contracts (checked on every run)

Each realism claim is an invariant that tests check on procedural terrain, measured independently of the counters the code keeps about itself (`LigniteInvariantTests` in `ConveyorSpreaderTests.cs`).

| Id | Contract | Since |
|---|---|---|
| T1 | A crawler never drives steeper than `ExcavatorSpec.MaxTravelGradeDeg` (assumed 5 degrees) plus `TerrainPlanner.GradeToleranceDeg`, measured over a 6 m baseline | package 1 |
| T2 | A planned route keeps the grade in its status or there is no route (`null`); no fallback ignores the terrain | package 1 |
| T3a | The change of the terrain volume equals excavation, spoil and earthworks books | package 1 |
| T7 | When a station starts to cut, the ground under the machine footprint is a planum (height range at most 1.5 m) | package 1 |

## 2. Package 1: workable ground

- **Planner contract.** `TerrainPlanner.Plan` searches an 8 m grid with a safety factor below the limit, checks every move at 1.5 m sampling, then measures the finished route with `MaxGradeDeg` (steepest gradient over 6 m of travel). Smoothing is dropped step by step if it breaks the limit. `PlanWithRamp` no longer synthesises a zigzag: it is `Plan` with the old signature.
- **Stand planum and access road.** Before a station is used the unit grades its stand (a disc of `ExcavatorSpec.StandRadiusM`) and, when the planner finds no route on the ground as it is, a straight access road with a constant grade at 80 % of the limit (`TerrainPlanner.DesignAccessRoad`). The earthworks are cut and fill with 1:2 batters (assumed), booked in `DgmTileStore.EarthworkCutM3` and `EarthworkFillM3`; they are not part of `ExcavatedM3` and not on the belts.
- **Refusal.** When neither a route nor a road exists (road too close to the terrain edge) the station is skipped and counted (`BlockedStations`, `BlockedReason`); when no station is reachable the unit is `Blocked`.
- **Weakest points.** The grade limit and the 1:2 batters are assumptions. Earthworks do not feed the material classes (a road through coal books no coal). A straight road can be long on very steep ground; there are no switchbacks yet.
