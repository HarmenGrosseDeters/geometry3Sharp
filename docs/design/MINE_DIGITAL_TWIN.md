# Lignite mine demo: contracts toward a digital twin

Status: packages 1 (workable ground) and 2 (material flow) implemented 2026-12-14; packages 3 to 5 follow in this file. Source: the realism review of 2026-12-14 (defects D1 to D12, invariants T1 to T8). The demo is a model, not a twin: its only real data is a static DEM. **All outputs are non-certified.**

## 1. Verification contracts (checked on every run)

Each realism claim is an invariant that tests check on procedural terrain, measured independently of the counters the code keeps about itself (`LigniteInvariantTests` in `ConveyorSpreaderTests.cs`).

| Id | Contract | Since |
|---|---|---|
| T1 | A crawler never drives steeper than `ExcavatorSpec.MaxTravelGradeDeg` (1:18, sourced, section 5) plus `TerrainPlanner.GradeToleranceDeg`, measured over a 6 m baseline, and never across a steeper cross slope than `MaxTravelCrossSlopeDeg`. Checked at every travel step on the ground as it is (`GradeViolations` must stay 0; a violation stops the machine) | package 1, per step since the sourced-limits revision |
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

## 5. Sourced limits (revision on the owner's request: no operation on guesses)

Every value below is a named parameter, not a hidden constant. "Public" means found on the open web on 2026-12-14; nothing from a vendor data sheet or an operator's internal document was available.

| Parameter | Default | Sources and range | Status |
|---|---|---|---|
| `ExcavatorSpec.MaxTravelGradeDeg` (crawler travel, longitudinal) | 3.18 degrees (1:18) | en.wikipedia.org/wiki/Bagger_288: "maximum gradient 1:18", the same entry calls it a "5 degree incline" (1:18 is 3.18 degrees; 5 degrees would be 1:11.4): the two figures disagree. Bulk Solids Handling 4/1982, p. 14 (bulk-online.com, a 1955 machine for an Italian lignite mine): a bucket-wheel excavator must be "capable of standing or being moved even on inclinations of 1:6" (9.46 degrees). Range 3.18 to 9.46 degrees | sourced, sources disagree; the lower, stated ratio is the default |
| `ExcavatorSpec.MaxTravelCrossSlopeDeg` | 3.18 degrees | none found for excavators or spreaders | ASSUMED equal to the longitudinal limit; measured over the machine width (46 m for the Bagger 288) |
| Spreader travel limit | same as the excavator | none found | ASSUMED |
| `TerrainPlanner.EarthworkBatterHperV` (roads, stand planums) | 1:3 | Hambach "Vorhabenbeschreibung" (rwe.com, Kap. 3.1, 3.4): general inclination of the existing operating edge slopes 1:3, filling to 1:5 (Sophienhoehe section 1:7.5, wave zone 1:20 to 1:30); the 1:3 north slope and the 1:5 target are also stated at peter-zenker.de ("Standsicher bis in alle Ewigkeit"). Single slope height up to 40 m (Bergbehoerde NRW, Fachartikel Tagebauboeschungen, Kap. 1). Range 1:3 to 1:5 | these are GENERAL inclinations of whole pit slopes; no public figure for the local batter of a road or planum: the steepest published one is used |
| `TerrainPlanner.BeltBatterHperV` (belt trench or embankment) | 1:2 | none | ASSUMED; kept steeper than the above because overlapping corridors of one network damage each other with flat batters (measured: 1:3 left a belt at 21 degrees instead of 16) |
| `TerrainPlanner.BeltMaxGradeDeg` | 16 degrees | Bulk Solids Handling 4/1982: elevating belt conveyors "should not be steeper than 18 degrees" (cover belt up to 30 degrees) | sourced; 16 is the design value with margin below the published 18 |
| Bench (single slope) height, working slope angle, berm width | not used as fixed values | the Bergbehoerde paper names only 40 m as the usual maximum single slope height; the operator documents give the terrace height of the inner dump (about 10 m) but no working-slope angle or berm width | no public figure: the cut geometry stays a plan option (`BatterDeg`, windows), not a claim about Rhenish practice |

**Weakest points.** (1) The crawler limit comes from one web encyclopedia entry with an internal contradiction and one 1982 trade paper about another machine; the real approval limit of a given machine is a vendor figure. (2) Cross slope and spreader limits are assumptions. (3) The 1:3 is a pit-rim general inclination used for local earthworks. (4) A 46 m wide machine needs a 48 m wide road (earthwork grows with the machine width, so the earthwork volumes are large and are not validated). (5) The per-step check measures the cross slope over the full machine width at one point, not a plane fit through the track groups.

## 6. Travel coverage (owner request: the check must see kilometres, not 100 m)

- **Instrument.** Every travel step records the gradient and the cross slope into per-machine distributions (metres per 0.5 degree class, `TravelGradeHistM`, `TravelCrossHistM`). `TravelCoverage.Summarize` gives km, maximum, 95th percentile, violations, blocked stations and roads per machine; `TravelCoverage.Invalid(units, minKm)` reports a run as INVALID (not passed) when a machine drove less than the stated minimum. `AutoExcavatorUnit.SkipToStation` sends a machine to a distant station as a relocation.
- **Is 71 to 353 m in 72 h a bug?** No. The face advance is paced by the volume (a station is about 14,500 bank m3, the stations are about 13.5 m apart, a machine digs 2,000 to 8,000 loose m3 an hour), and the machines work back and forth along one bench of 24 stations (about 330 m, Pendelbetrieb with a 6 m slice per pass). Over days the travel grows, but only slowly: that is what the demo's cut geometry implies. Whether a real face advances faster per volume is not verified here.
- **What the long runs found instead (real Hambach block, 3 excavators, 2 spreaders):**
  1. After about 4 days of simulated time the whole chain stood still: both spreaders were full, because the dump bench was only moved at the end of a pass, which a full spreader never completes, and the move needed a level track that the real terrain does not give. Before the material-flow revision the unplaced spoil was booked as a phantom deviation and hid this. Now a stuck spreader (no complete dump for one hour) triggers the move, and the shifted track is levelled by dozers (`SpreaderAgent.TryPrepareShiftPlanum`, `MaxPlanumDeviationM`, assumed 8 m). The earthwork this causes is large (with 20 m it was 7 Mm3 of fill in 10 days, more than the mined volume); with 8 m the first spreader still deadlocks after about 5 days. **Open.**
  2. Relocation between the three benches (levels 37, 85 and 172 m, up to 3.6 km apart): with the sourced 1:18 limit there is no route, and before the road cap a straight access road moved 135 Mm3 of fill in 8 legs (60 km of road). Roads are now refused above `TerrainPlanner.MaxRoadEarthworkM3` (250,000 m3, assumed), so such legs end as "No route". **Level changes need a ramp designer** (a graded haul road that follows the terrain, with switchbacks); that is not built.
  3. During the relocation runs the per-step check stopped two machines with real violations (4.7 degrees, found in places where other machines' enormous earthworks had changed the ground after the plan): the continuous check does what the plan-time check could not.
- **Validity.** Runs of 72 h, 10 days and the relocation tours are all INVALID against a minimum of 1 km per machine for at least one machine (Bagger_3 is throttled by its belts and drove 0.2 to 0.4 km). The committed tests cover the instrument on procedural terrain: a 5 km tour on gentle ground (0 violations, distributions add up to the distance), a short run reported INVALID, and a relocation over a 60 m wall refused by the cap.
- **Weakest points.** Cap, planum deviation and stuck time are assumptions. The long-run numbers are from one terrain window and one parameter set and are not in the tests (too slow); the committed tests are procedural. The deadlock of the first spreader is understood only as far as "the shifted track cannot be levelled within the cap"; the proper fix (a spreader that relocates its bench) is not built.

## 7. Face-advance model, ramps and planned dump-bench moves

**Named model.** `FaceAdvanceModel` (`MiningPlan.cs`) holds the owner's parameterised calculation model: bench length 330 m, advance 6 m per pass, slice height 15-30 m (reference 20), nominal 100k/200k/240k bank m3/day, utilisation 0.70-0.85 (reference 0.80), swell 1.25-1.35 (reference 1.30), dump strip 330 m x 25 m x 60 m. It is a parameter set, not a public source. `FaceAdvanceModelTests` reproduce the six table rows (volume per pass, passes per day, m/day, m/week) and the reference dump numbers (51,480 m3 loose per pass, 495,000 m3 strip, about 2.4 days).

**Planned dump-bench moves.** A spreader now shifts its dump bench when 90 % of the strip capacity (`FaceAdvanceModel.DumpStripCapacityLooseM3`) has been dumped since the last move, not only when it is stuck. The stuck trigger (15 min without room) remains as a fallback. Each move grades the shifted belt and crawler line, refused above 20 m deviation or 40,000 m3 of earthwork.

**Ramps and dozer time.** `TerrainPlanner.DesignRamp` builds graded haul ramps (A* over 40 m cells, design levels of 0.75 m, grade limit of the machine). Road and ramp earthwork is priced in dozer hours (`EarthworkRateM3PerHour`, assumed 2,000 m3/h); the machine waits for them. `MaxRoadEarthworkM3` and `MaxRampEarthworkM3` are named assumed limits; no public source for either was found.

**Model against demo (real Hambach terrain, 240 h, 3 excavators).** The demo digs about 247 bank m3 per metre of bench travelled (window 30 + 8 m x 6 m); the model has 120 (20 m x 6 m): a 2x geometry difference. The earlier "9x" came from counting overlapping stations. Travel in 240 h was 0.28 / 2.05 / 0.38 km; the model predicts about 1.3-1.6 km per day for the 240k class. The run is INVALID under the coverage rule (Bagger_1 under 1 km). Mined volume was about 1.76 Mm3; earthworks 3.1 Mm3 cut and 1.1 Mm3 fill (about 2x mined volume).

**Weakest points.** (a) The demo's throughput is limited by the belt and spreader chain, not by the excavators, so travel stays far below the model. (b) Dump-bench earthwork is about twice the mined volume. (c) On relocation tours with ramps two of three machines stopped on the per-step grade check (6.3 and 4.05 deg) near ramps; cause not understood. (d) Dozer rate, road/ramp caps, cross slope and spreader limit are assumed.

## 8. Ramp violations, dump-bench earthwork (follow-up measurements)

**Ramp grade violations.** On the relocation tours two machines stopped on the per-step check (6.3 and 4.05 deg). The route points showed a 0.9 m step in the ground 5.6 m after a route vertex that was level when planned. The ground had been changed after planning: other machines build ramps and roads in the same area while this machine waits for the dozers. The machine now looks 40 m ahead on its route at every step and replans when the ground ahead is above the limit (`LookAheadReplans`, at most 40; the per-step check stays as the invariant and is tested with the look-ahead off). After this, the same 3000 h tour had 0 violations on all three machines. Evidence is indirect: the violations disappeared; the intermediate ground changes were not logged cell by cell.

**Dump-bench earthwork.** Earthwork is now booked by source (`DgmTileStore.EarthworkBySource`). In a 240 h real-terrain run the dump-bench moves were 83 % of all earthwork (2.55 Mm3 cut, 0.89 Mm3 fill) against about 1.76 Mm3 mined. The profile estimate that priced a move was 2 to 3 times too low (it misses batters that climb spoil ridges); a move is now priced by a dry run on a copy of the ground. With the true price, a 40,000 m3 cap per move left the spreaders unable to move and the run mined only 0.84 Mm3. Pricing the move in dozer hours instead (the spreader waits; `DumpBenchEarthworkRateM3PerHour`, assumed 8,000 m3/h, cap 400,000 m3) mined about 0.89 Mm3 in the same time and still booked 1.17 Mm3 fill in dump shifts. The cause is understood (the shifted track is graded to a planum across spoil heaps, which a real spreader builds level by its own dumping), the model change that would remove it (build the next bench level while dumping, so a move needs no regrading) is not done.

**Weakest points.** All dozer rates and caps are assumed. The earlier run that mined 2.5 Mm3 did so because its move price was wrong, so it is not a valid reference. The three 240 h runs are single seeds on one terrain block.

## 9. Self-built dump bench track, ground-change log, seeds (240 h on real terrain)

**What changed.** A dump bench move no longer regrades the shifted track with dozers. For the low dump (Tiefschuettung) `SpreaderAgent.IsSelfBuiltTrackReady` asks whether the shifted belt line and crawler path lie on ground the spreader has built: a usable stretch that holds the spreader's present position (at least `MinUsableStretchM` = 80 m, assumed, or half of a short bench), slope within the crawler limit, roughness against the chord of that stretch within `SelfBuiltFlatnessM` = 2 m (crawler path 1.5x, assumed). No earthwork is done; if the strip is not built yet the spreader keeps dumping. The old dozer regrading stays behind `DozerLevelledMoves` (off) and is used for the high dump (Hochschuettung), whose track has to be laid again on older ground behind the dump and cannot be built by dumping. Diagnostics that led here: with one flatness band over belt and crawler no move happened (the pit-edge flanks failed the slope gate); an absolute height spread rejected long tracks on a gentle natural slope.

**Ground-change log.** `AutoExcavatorUnit.GroundChangesAhead` records, for every route point that enters the 40 m look-ahead window, ground height at planning against now (more than 0.25 m). The unit test shows the entry and the replan for a hump piled after planning.

**Results (Hambach, 240 h, 3 excavators, breakdown seeds 17 / 101 / 202).** Mined 1.17 / 1.28 / 1.25 Mm3; 0 grade violations; travel of Bagger_1 0.16-0.24 km, Bagger_2 0.78-1.07 km, Bagger_3 0.14-0.33 km, so every run is INVALID under the 1 km coverage rule. Low dump: 3-5 self-built moves, no earthwork. High dump: 20 dozer moves, 1.2-1.3 Mm3 cut, and its buffer stays full (about 2,000 m3 pending), which limits the whole chain. No look-ahead replans fired in these runs (the earlier relocation tours are where the ground changed).

**Second terrain block.** `DownloadHambach1mAsync` takes an optional block centre. A block around Garzweiler (E 326 km, N 5654 km) loads (z -26..183 m) but the demo's layout is tuned to Hambach: the machines did not move (0 km, 50,000 m3 mined). The result is invalid and says nothing about the travel limits; the layout generator would have to be made terrain-agnostic first.

**Weakest points.** The seeds change only the breakdown schedules, not terrain or layout, and the high-dump bottleneck is the same in all three (identical dump-shift earthwork in seeds 101 and 202), so they are not independent samples. Usable stretch, flatness and dozer rates are assumptions. The high dump's track re-laying is still priced by regrading, not designed as a real retreat sequence.

## 10. High dump: profile-graded moves

**Cause of the high-dump bottleneck.** Test dumps at the tip of the full high-dump spreader placed their volume, so placement was not the problem. The spreader waited for the dozers: 20 moves per 240 h, each regrading about 64,000 m3 to one planum height (8 h of hold each at the assumed 8,000 m3/h). Retreating 48 or 72 m instead of 24 m changed nothing (no candidate was ever usable without regrading).

**Change.** Dozer moves (`UsesDozersForMoves`: the high dump, or `DozerLevelledMoves`) now grade the shifted belt line and crawler path to a profile that follows the ground within 80 % of the crawler grade limit (`TerrainPlanner.GradeProfileLine`), priced by a dry run on a copy of the ground, and the move needs the same usable-stretch check as a self-built track afterwards. The old levelling to the planum stays behind `ProfileGradedMoves = false`. A graded-but-refused move is not repeated every step (paused for an hour of simulated time); before that fix the 240 h run took more than 20 minutes.

**Results (Hambach, 240 h, breakdown seeds 17 / 101 / 202).** Mined 2.14 / 2.12 / 2.04 Mm3 (before the change 1.17 / 1.28 / 1.25); dump-shift earthwork 0.46 / 0.55 / not logged Mm3 (before 1.3); 0 grade violations; total travel 4.6 km in seed 17 (Bagger_2 3.0 km, Bagger_3 1.2 km, Bagger_1 0.3 km), so the runs stay INVALID under the rule that every machine must drive at least 1 km. In seed 17 the largest earthwork is now the stands (0.54 Mm3 cut), then dump shifts (0.43), roads (0.17) and belts.

**Weakest points.** The three seeds change only the breakdown schedules (same terrain and layout). Bagger_1 is held back by something not yet diagnosed (0.28-0.31 km in all runs). The dozer rate (8,000 m3/h), usable stretch (80 m) and roughness (2 m) are assumptions. Profile grading keeps the crawler grade limit but nothing checks the spoil stability of the regraded track.

## 11. Slice height, travel per Mm3, stands

`FaceAdvanceModel.ApplyTo(MiningOptions)` sets the window (High: `HighWindow`, Deep: `DeepWindow`, both: High = slice minus Deep) and the cut depth (advance per pass) from the model. `ModelTravelKmPerMm3` is the machine travel the model implies per Mm3 of bank volume: one pass of the whole 330 m bench per 39,600 m3 at 20 m, that is 8.3 km per Mm3.

**Run (Hambach, 240 h, seed 17, slice 20 m).** Mined 2.07 Mm3 (slice 30 m: 2.14). Travel per Mm3: 2.15 km overall (Bagger_1 0.45, Bagger_2 3.44, Bagger_3 2.20) against 8.3 in the model. Bagger_1 reached the same station (20 of 24) and drove the same 0.31 km with a one third thinner slice, and dug 686k m3 instead of 722k m3: its volume per station is not proportional to the window, so the slice height is not the lever. The demo's stations are cut by a stationary sweep, while the model has the machine drive the whole bench length on every pass; this difference in the face layout, not the slice, explains the travel gap (a factor of 4 overall, 20 for Bagger_1). Every machine reaching 1 km is therefore still not met (Bagger_1 0.31 km).

**Stands.** The stand planum (a disc of the machine's stand radius, 26 m, at the machine's height) is the largest earthwork, 0.54 Mm3 cut for about 140 stands in this run, about 3.9k m3 per stand. It is booked under `stand`.

**Weakest points.** One seed and one terrain block. The slice effect on volume per station was measured on Bagger_1 only. The model comparison assumes one bench pass per 39,600 m3, taken from the owner's calculation model, not from a source.

## 12. Pre-registration: full-bench pass layout (2026-12-15, before the runs)

**Reading of the code before any change.** The demo already works in Pendelbetrieb: at every station the machine sweeps its sector, then moves to the next station along the bench; at the end of the bench it steps one `CutDepth` (6 m) into the face and reverses (`AdvanceSliceIntoFace`). The first pass over untouched ground digs the whole sector (reach and window), later passes dig the 6 m slice. Hypothesis H1: the short travel of Bagger_1 in 240 h is the initial block (about 36k m3 per station, 24 stations), not a wrong layout; in steady state (passes after the first) the demo's travel per Mm3 is near the model's 8.3 km per Mm3.

**Check (fixed now, per machine, steady-state passes only, `PassLog`).** (1) travel per Mm3 of bank volume of the passes after the first lies within 4.2 to 16.6 km per Mm3 (a factor 2 around 8.3); (2) every machine drives at least 1 km in 240 h; (3) 0 grade violations; (4) mined volume reported. Three breakdown seeds (17, 101, 202) on Hambach, plus the full lignite test set. If (1) fails the layout is changed to a full-bench pass layout (the stationary sweep stays behind an option); if (1) holds and (2) fails, the first pass is the cause and the 240 h horizon is too short for it, which is reported as such, not as a pass.

**Canary.** `PassLog` of a known synthetic bench is checked against a hand count (stations, volume, metres) in a unit test.

### Results of the pre-registered check (Hambach, slice 20 m, breakdown seeds 17 / 101 / 202, then 480 h)

**240 h.** Steady-state travel per Mm3 (passes after the first): Bagger_2 5.0 km/Mm3 in all three seeds (7 passes); Bagger_3 6.7 (seed 101, 3 passes) and 17.9 (seeds 17 and 202, 1 pass); Bagger_1 none (its first pass takes about 280 h: 24 stations, 777k m3). Check (2), 1 km per machine in 240 h, fails for Bagger_1 (0.28-0.31 km) in all seeds.

**480 h (seed 17).** Every machine drives more than 1 km: Bagger_1 5.3 km, Bagger_2 6.6 km, Bagger_3 3.5 km; steady-state travel per Mm3: Bagger_1 5.2 (12 passes), Bagger_2 4.6 (17 passes), Bagger_3 5.3 (8 passes), all inside the pre-registered band of 4.2 to 16.6 km/Mm3 (model: 8.3); 0 grade violations; mined 4.44 Mm3; the validity check says OK. Passes after the first dig 20k-136k m3 (average about 75k) against the model's 39.6k, and take 8-50 h against the model's 6 h.

**Verdict.** H1 holds: the short travel at 240 h comes from the first pass over untouched ground; no layout change was needed, so the full-bench layout was not built. Checks (1), (3), (4) pass; check (2) passes at 480 h and fails at 240 h, which is the horizon problem predicted in the pre-registration (the 1 km rule needs a horizon longer than the first pass).

**Weakest points.** Seeds change only the breakdown timing (per-pass volumes are identical across seeds), so the three seeds are not independent; the 480 h run is one seed. Per-pass volume is 1.9 times the model's and the pass time 1.3 to 8 times longer, so the demo's throughput per metre of bench is not model-conform even though the travel per Mm3 is within the band. The model figure comes from the owner's calculation model, not from a public source. The first pass dominates early in every run, so "mined volume in 240 h" is not a steady-state rate.

## 13. Pre-registration: why passes take 8-50 h, and the first pass as development (2026-12-15, before the runs)

**Decisions.** `TravelCoverage.StandardHorizonHours` = 480 h is the standard horizon of the validity check; the 1 km rule is unchanged. The first pass over untouched ground is reported separately as development (box cut): its share of mined volume and of hours. A real pre-benched initial state is not built (the first pass is the development phase, labelled); only the labelling is added.

**Hypothesis H2.** The pass time of the later passes is the volume divided by the machine's delivered rate, plus waiting. The delivered rate is the nameplate (240,000 loose m3 per day, 8,000 bank m3 per hour at swell 1.25) times the calibrated operating factor 0.729. The excess over that is mostly belt back-pressure (the belt in front of the machine is full because the spreaders move or wait), not breakdowns, positioning or driving.

**Check, fixed now.** From the per-pass time accounting (`PassRecord`: down, belt-blocked, cutting, positioning, driving, belt-shift wait): (a) the accounted hours of every pass equal its duration within 2 % (accounting canary); (b) for passes after the first, cutting hours minus belt-blocked hours are within 25 % of volume / (8,000 bank m3 per hour x 0.86 performance factor) (digging rate sanity); (c) H2 holds if belt-blocked hours are more than 50 % of the excess of the median pass time over volume / (8,000 x 0.729); if down, positioning, driving or belt-shift wait dominate the excess instead, H2 is rejected and reported as such. One run, 480 h, seed 17, slice 20 m on Hambach, then the same on seed 101 to see that the shares do not flip.

### Results of the pass-time check (Hambach, 480 h, slice 20 m, seeds 17 and 101)

**Digging rate (check b).** For the passes after the first, cutting hours minus belt-blocked hours equal volume / (8,000 bank m3 per hour x 0.86) with a median ratio of 1.01 to 1.02 for every machine in both seeds: when the belt takes the material, the machine digs at nameplate times the performance factor, as built. Passes the model puts at about 6 h (39.6k m3 / (8,000 x 0.729) = 6.8 h) take 11-14 h at the demo's 75k m3 average: the first reason is volume, not waiting.

**Where the excess goes (check c).** Excess of pass time over volume / (8,000 x 0.729), summed over the passes after the first:

| Seed 17 | passes | median duration / predicted | excess | belt blocked | machine down |
|---|---|---|---|---|---|
| Bagger_1 | 12 | 14.5 h / 12.9 h | 24 h | 0 h (0 %) | 19 h |
| Bagger_2 | 17 | 19.0 h / 11.1 h | 137 h | 77 h (56 %) | 59 h |
| Bagger_3 | 8 | 36.0 h / 14.1 h | 181 h | 110 h (61 %) | 70 h |

Seed 101: Bagger_1 excess 11 h, belt blocked 3 %; Bagger_2 63 %; Bagger_3 82 %. The shares did not flip between seeds. H2 holds for Bagger_2 and Bagger_3 (belt back-pressure is the largest part of the excess, 56-82 %) and is rejected for Bagger_1 (no belt waiting; its small excess is breakdowns, belt shifts and driving). Pooled over the three machines the belt share is about 55-70 %. Check (a), accounted hours against duration within 2 %, could not be judged from the printed log (hours were printed rounded); it is checked on exact values by a unit test on a synthetic bench.

**First pass as development.** First pass volume in seed 17: Bagger_1 777k m3, Bagger_2 320k m3, Bagger_3 444k m3 (of 4.44 Mm3 mined in total by the three machines: 1.54 Mm3 or 35 %); first pass ends at 281 / 85 / 178 h. They are reported as development (box cut); a real pre-benched start state is not built.

**What is left.** Pass volume is 1.9 times the model's (75k against 39.6k m3), which sets the pass time: the model slice is 20 m x 6 m = 120 m3 per metre of bench, the demo digs about 208 m3 per metre, because its sector terraces step outward along the batter plane. Belt back-pressure on two of three machines is the chain limit found earlier (spreaders and dump bench moves), and the breakdown share is the calibrated operating model.

**Weakest points.** Two seeds that differ only in breakdown timing; the 8,000 bank m3 per hour comes from the Bagger 288 nameplate in the demo, not from a measurement; the predicted time assumes the nameplate and the 0.729 factor are independent of material.

### Where the extra pass volume comes from (synthetic plateau, measured 2026-12-15)

A 30 m high plateau, one bench of three stations (80 m between the outer stations), one excavator, slice 20 m, 6 m cut per pass. Ideal pass volume 80 m x 6 m x 20 m = 9,600 m3. Measured passes after the first: 20,908 / 9,580 / 35,994 m3 (window 20 m); 8,343 / 10,731 / 27,516 m3 (window 30 m). The volume per pass is erratic: from 1.0 to 3.7 times the plane-face figure, on average about 2.3 times, which matches the factor 1.9 on the Hambach block. The cause is the sweep geometry: each station cuts a sector out to a radius, so the face is scalloped, and a pass digs the scallops between the stations as well as the 6 m step. It is not the window or the cut depth. A plane-face cut (the model's 6 m x slice height per metre of bench) would need the sector to be clipped at the advanced face line; this is not built. First-pass volumes in the same scene: 155k and 178k m3 (the initial block, about 19 and 22 times a pass).

**Weakest points.** Three passes per window on one synthetic scene; the pass volumes alternate, and the average of three is not a stable figure. Whether clipping the sector at the face line changes travel per Mm3 and throughput as intended is untested.

## 14. Pre-registration: clip of the sector at the advanced face plane (2026-12-15, before the measurement)

**Why a test comes before the clip.** Volume is conserved: if the face keeps its profile, the mean volume per pass must equal cut depth x face height x bench length, whatever the scallops do to single passes. The synthetic plateau of section 11 has only 3 stations (the sector overhang at both ends is a large part of its pass volume) and a 30 m plateau under a 20 m window, so its factor 2.3 does not show a face problem. The clean known-gain case: a plateau exactly as high as the window (floor 60 m, top 80 m, window 20 m), 24 stations 15 m apart (a 345 m bench, the demo's layout), 6 m cut, six passes.

**Expected (fixed now).** Plane figure 6 m x 20 m x 345 m = 41,400 m3 per pass. End effects of the sectors add at most the sector overhang of both ends, up to about +25 %. Band for the mean of passes 2-6: 0.9 to 1.3 times the plane figure (37k to 54k m3). Inside the band: the sector sweep is not the cause of the 1.9 times on Hambach, no clip is built, and the cause is looked for in the terrain (face height above the window, ground rising towards the face). Outside the band, above: the clip is built, validated on this case (mean within the band afterwards) and measured on the Hambach tiles: pass volume per pass (model 39.6k m3 at 20 m, 330 m), travel per Mm3 within 4.2 to 16.6 km per Mm3, 1 km per machine in 480 h, 0 grade violations, mined volume; before and after for every demo output goes into the PR.

### Result of the face-clip check (synthetic, 24 stations x 15 m, window 20 m, cut 6 m, six passes)

**Plateau exactly as high as the window (the pre-registered case).** Passes: 245,492 (first), 17,959, 27,548, 51,500, 68,395, 31,922, 78,677 m3. The mean of passes 2-6 is 39,465 m3, 0.95 times the plane figure of 41,400 m3, inside the band of 0.9 to 1.3. Single passes scatter between 0.4 and 1.7 times the figure (the scallops), the mean is conserved. **Verdict (as registered): no clip is built; the sector sweep is not the cause of the factor 1.9 on Hambach.**

**Exploratory (not registered), ground rising towards the face.** At 6 deg the passes rise steadily from 16k to 26k m3 (mean 20.6k, 0.5 times the plane figure of a 20 m face); at 12 deg the mean of passes 2-6 is 42.2k m3 (1.0 times). A rising slope does not produce a factor 1.9 either.

**What is left.** On Hambach a later pass digs about 75k m3 over a 358 m bench, equal to a face of about 35 m height for a 6 m step, while the window is 20 m. No synthetic case reproduces this. Candidates not yet tested: ground higher than the window above the stand level that the batter plane still cuts, terraces below the stand, and benches where the stations are not on one line. The next measurement is the cut height per pass on the Hambach tiles (volume / (cut depth x bench length)) against the ground height above the stand along the face.

**Weakest points.** One synthetic geometry (a straight bench, a flat floor); single passes scatter by a factor 4, so the mean of five passes carries a wide error; the pre-registered band was chosen before the run and not tuned afterwards.

## 15. Where the Hambach pass volume comes from (terrace split)

Probe: 150 h, seed 17, slice 20 m, Hambach block, volume of each pass split by terrace index (`PassTerraceLog`).
Bagger_2 passes (k m3, terrace 0 / 1): 226/94 (first pass), 20/0, 61/4, 84/13. Terraces 2-4 stay at 0.
Reading: the volume beyond the model figure (39.6k) sits on terrace 0, the top cut; it varies 20-226k per pass with the ground above the stand, not with a fixed face height. Terrace 1 adds at most 13k.
Weak point: one machine, 4 passes, 150 h (Bagger_1 and Bagger_3 logged no complete pass, run invalid by the 1 km rule); this shows where the excess is, not why the top terrace is that thick. Not yet tested: whether the batter plane lets terrace 0 cut ground well above the window. No clip is built on this evidence.

## 16. General rule: the demo never allows a physically impossible state (owner 2026-12-15)

Rule: an action that would break a physical invariant is refused or clipped before it changes state. It is never applied and flagged afterwards. A runtime check (`MineInvariants`) and a long-run test only back this up; they are not the enforcement.

| Id | Invariant | Enforced where (target) | State today |
|---|---|---|---|
| I1 | Crawler grade and cross slope stay within the spec limit on every step | before each travel step: the step is not taken if the ground ahead is too steep (replan or stop) | done 2026-12-15: `TravelStepAllowed` refuses the step before it is taken (replan or Blocked, `RefusedTravelSteps`); the old post-step check stays as a backstop |
| I2 | Belt incline at most the belt limit, no gap between node and belt end | at topology build and at every belt move: a segment that would break it is not built | done 2026-12-15: belt lines are registered with the store (`ProtectLine`); every terrain edit (carve, dump, platform, TIN, undo) that touches a tile under a belt regrades it inside the same call; bench moves lay the link belt again. Machine-borne bridges (BSW, loader) are not ground belts and still open |
| I3 | No undercut or overhang in the terrain | in the dig operation itself, reusing the rule from the exact-dig thread (branch claude/project-thread-6cjyi3), not a second implementation | not enforced in the height-field dig; waits for the exact-dig rule |
| I4 | Mass conservation: dug = belt + buffers + dumped + returned; nothing appears or vanishes, nothing is booked as unplaced | at every enqueue, dequeue, dump and retract; the books are only changed together | T3, T3a, T4 from package 2 (master); closes by report, not asserted per step |
| I5 | Output of a machine at most nameplate x performance factor x uptime | in the dig step: the cut volume per step is clipped to the capacity of the step | T9 by the operating model; the single availability layer of PR 2839/2833 replaces my duplicate |
| I6 | No machine stands or drives inside solid ground (footprint above the terrain) | stand planum and route checks before the machine moves (T7 plus footprint clearance) | T7 only for the stand; travel footprint not checked |
| I7 | Volumes and heights are finite and non-negative: no negative removed volume, no terrain height below the base | at each store write (`CarveSector`, `DumpTerrace`, `GradeCorridor`): clip or refuse | partly by construction; not asserted |
| I8 | Spoil is placed only where the terrain can take it (angle of repose, no floating dump) | `DumpTerrace` returns what it could place; the rest stays in the spreader | T3 |
| I9 | A haul ramp, access road or dozer move never exceeds the earthwork cap or the travel grade after planning | planner returns null; look-ahead replan on changed ground | partly (T2, look-ahead replans) |

Order of work: (a) fold I1 into a pre-step refusal and add `MineInvariants.Check(...)` with one method per invariant, returning the first violation; (b) a long real-terrain test (Hambach, 480 h) asserting all of them after the run, each with one hand mutant that must fail it; (c) I3 after the exact-dig thread lands its rule; (d) I5 after PR 2833.
Weak point: this list comes from the 2026-12-14 review and my own run logs, not from a systematic hazard analysis; invariants I6 and I7 are my additions and I have not yet measured whether they are violated today.

Result at 480 h (seed 17, slice 20 m, all three machines, 13 / 18 / 9 passes): terrace 0 carries 85-95 % of every pass after the first (Bagger_2 steady passes 43-115 k m3, terrace 1 at most 23 k, terraces 2-4 zero). Consecutive passes alternate (about 100 k, then about 50 k m3 on Bagger_2), so the excess depends on the pass direction: the sector sweep of one direction meets more untouched ground than the return pass. The mean of about 75 k m3 against the model's 39.6 k is therefore a top-terrace and direction effect, not a multi-terrace face. Weak point: one seed and one block; the alternation is read from the numbers, not yet tied to the station layout (stations off one line is still untested).

Results 2026-12-15: all of I1, I2, I4, I5, I6 and I8 have a hand mutant that the tests kill (I1: refusal removed; I2: in-edit repair removed; I4: returned spoil not put back in the buffer; I5: dig rate x1.5; I6: stand grading off; I8: request not retracted). I7 has a detector but no enforcement mutant (no hook to inject a non-finite height). The first run of the check found a real I2 violation: link belts left at 25 degrees after spoil and digging changed the ground under them (fixed as above).
Update 2026-12-15 (later): Hambach 240 h (seed 17, slice 20 m): all checked invariants hold; the run found and the fixes closed three real violations: link belts left at 25 degrees (I2), face-belt nodes 36 m behind a shifted belt (I2), a NaN dump volume passing `volume < 1.0` in the store (I7). I7 mutant: restoring the old guard in `DumpHeap` is killed; the matching `DumpTerrace` guard has a surviving mutant because later code rejects NaN too (redundant guard, kept). The end-of-step belt backstop still found work twice in 240 h: some belt change without a terrain edit is not yet covered.
Update 2026-12-15 (evening): the belt backstop found work twice in 240 h because stand, road and ramp grading (`GradeCorridor`) was not in the in-edit repair; it is now (backstop 0, all invariants hold on Hambach 240 h seed 17). Bridges that machines carry now have a detector (I2b `BridgeIncline`, height difference between the ground under both ends); it holds at the end of that run, but it is checked only at the end and has no enforcement yet: the move of the spreader or loader is the place for it. Open: I9, I10, I3.
Update 2026-12-15 (night): I9 is a check (`RoadAndRampEarthwork`: road and ramp earthwork against the planner caps, factor 1.5 for estimate against graded volume; their grade is I1). I10 is enforced at the cut: `CarveSector` and its estimate clamp the face to `DgmTileStore.MaxCutSlopeDeg` (65 degrees, ASSUMED until the geotech parameters are wired in; the mutant that removes the clamp is killed). I2b is enforced in the spreader move (`IsBeltPointTraversable`), but no test isolates that rule: the spreader's own path checks also stop it on every terrain I built in four tries, so its mutant is not proven killed. Open: I3 (waits for the exact-dig rule), I2b mutant, the unexplained count of in-edit belt repairs (1,201 in 240 h, identical before and after the GradeCorridor hook).
I10 follow-up (coordinator, from the pit design thread): a constant 65 degrees is not a stable face for the demo's own wet sand (a 30 m face at 38 degrees has Fs about 0.82, about 27 degrees holds). `DgmTileStore.StableFaceDegFunc` (height, toe, position) now takes the real limit; the cut uses the smaller of it and `MaxCutSlopeDeg`. It is to be wired to the bench-face stability of PR 2865 (`PitSlopeSizing.MaxStableBatter`) once that PR is merged: until then a cut is limited only by the 65 degree upper bound, so I10 is NOT yet enforced at a stable angle.
