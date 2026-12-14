# Lignite mine demo: contracts toward a digital twin

Status: packages 1 (workable ground) and 2 (material flow) implemented 2026-12-14; packages 3 to 5 follow in this file. Source: the realism review of 2026-12-14 (defects D1 to D12, invariants T1 to T8). The demo is a model, not a twin: its only real data is a static DEM. **All outputs are non-certified.**

## 1. Verification contracts (checked on every run)

Each realism claim is an invariant that tests check on procedural terrain, measured independently of the counters the code keeps about itself (`LigniteInvariantTests` in `ConveyorSpreaderTests.cs`).

| Id | Contract | Since |
|---|---|---|
| T1 | A crawler never drives steeper than `ExcavatorSpec.MaxTravelGradeDeg` (assumed 5 degrees) plus `TerrainPlanner.GradeToleranceDeg`, measured over a 6 m baseline | package 1 |
| T2 | A planned route keeps the grade in its status or there is no route (`null`); no fallback ignores the terrain | package 1 |
| T3a | The change of the terrain volume equals excavation, spoil and earthworks books | package 1 |
| T3 | What a spreader dumps is what the terrain receives (height quantisation only): spoil without room stays in the spreader buffer, nothing is booked as deviation | package 2 |
| T4 | A belt queue never exceeds its buffer plus one step of digging; a full belt stops the belt behind it and the excavator in front of it | package 2 |
| T6 | Belt lines have a gradient of at most 16 degrees (assumed belt limit) and their ends meet their nodes | package 2 |
| T8 | The coal assay is sampled at the bucket wheel (reach distance from the machine), not at the stand | package 2 |
| T9 | An excavator's output equals nameplate x performance x uptime of its schedule; it digs nothing while it is down | package 3 |
| T7 | When a station starts to cut, the ground under the machine footprint is a planum (height range at most 1.5 m) | package 1 |

## 2. Package 1: workable ground

- **Planner contract.** `TerrainPlanner.Plan` searches an 8 m grid with a safety factor below the limit, checks every move at 1.5 m sampling, then measures the finished route with `MaxGradeDeg` (steepest gradient over 6 m of travel). Smoothing is dropped step by step if it breaks the limit. `PlanWithRamp` no longer synthesises a zigzag: it is `Plan` with the old signature.
- **Stand planum and access road.** Before a station is used the unit grades its stand (a disc of `ExcavatorSpec.StandRadiusM`) and, when the planner finds no route on the ground as it is, a straight access road with a constant grade at 80 % of the limit (`TerrainPlanner.DesignAccessRoad`). The earthworks are cut and fill with 1:2 batters (assumed), booked in `DgmTileStore.EarthworkCutM3` and `EarthworkFillM3`; they are not part of `ExcavatedM3` and not on the belts.
- **Refusal.** When neither a route nor a road exists (road too close to the terrain edge) the station is skipped and counted (`BlockedStations`, `BlockedReason`); when no station is reachable the unit is `Blocked`.
- **Weakest points.** The grade limit and the 1:2 batters are assumptions. Earthworks do not feed the material classes (a road through coal books no coal). A straight road can be long on very steep ground; there are no switchbacks yet.

## 3. Package 2: material flow with back-pressure

- **Interlock.** Every belt has a waiting buffer (`ConveyorSegment.BufferBankM3`, 1,500 bank m3, assumed: a hopper or transfer chute) and a spreader holds `SpreaderAgent.BufferBankM3` (2,000, assumed). A packet at the head end of a belt is handed on only if the next element takes it (`CanAccept`: empty, or the packet fits). Otherwise the packet waits at the head end and the whole belt stands still (`IsBlocked`, `BlockedSeconds`). Nothing is dropped.
- **Excavator throttle.** The dig budget grows only into the free room of the belt at the loading point (`ConveyorNetwork.FaceRoomBankM3`); the lost time is `AutoExcavatorUnit.BeltBlockedSeconds`.
- **Spoil reaches the terrain.** When `DgmTileStore.DumpTerrace` places less than asked, the rest stays in the spreader buffer (`PendingBankM3`, `NoRoomSeconds`), the spreader keeps slewing and advancing, and when it stays full the chain stops. The request counter of the store is corrected (`UnbookDumpRequest`), so requested minus received is a true deviation.
- **Real-data finding.** On the Hambach block (UI defaults, 3 excavators, 2 spreaders, 24 h) the chain is now limited by the spreaders (about 16,000 loose m3/h), not by the excavators' nameplate: the excavators report their blocked time and the phantom queue (28 % of the mined volume) is gone; the dump deviation is 0.06 % of the requested volume.
- **Weakest points.** Buffer sizes and belt capacities are assumed; belts of one type all carry 8,000 bank m3/h. The coal bunker still rejects when full (books `RejectedTonnes`) instead of blocking. Packets are not mixed in a belt; head-of-line blocking is approximate (admission order).

## 4. Package 3: operating time

- **Model.** `OperatingTimeModel` gives each excavator a deterministic schedule (`AutoExcavatorUnit.Operating`): exponential up times (MTBF 60 h) and repairs (MTTR 8.6 h) drawn from a generator seeded by the machine id, so the schedule does not depend on the time step; a 15 minute shift handover at the end of every 8 h shift; a performance factor of 0.86 on the cutting rate. While the machine is down it stands and digs nothing. `AutoMineCoordinator.OperatingModel` defaults to `OperatingTimeModel.Calibrated`; `null` restores nameplate behaviour (used by the older tests and benchmarks).
- **Calibration, not validation.** The public annual figures of the Hambach surface mine (about 250-300 Mm3 of overburden and about 40 Mt of coal a year, Wikipedia) correspond to roughly 0.73 of the summed nameplate capacity of six assumed bucket-wheel excavators. The defaults give 0.875 x 0.969 x 0.86 = 0.73. This is a default output change: a run now delivers about 73 % of nameplate in the long run.
- **Weakest points.** An annual total constrains only the product, not the three factors; the machine count, the bank/loose basis and the failure statistics are assumed. In a short run (hours) the result depends on whether a breakdown falls inside it; only long runs average to 0.73. Waiting for belts and relocation are produced by the simulation, not by this model, so the 0.86 factor must not hide them.
