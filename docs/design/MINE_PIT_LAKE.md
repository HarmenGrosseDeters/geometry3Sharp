# Residual pit lake of the lignite demo

Status: first build (2026-12-16). **NOT CERTIFIED.** Every number is a demo estimate and not for design, permitting or any real decision.
Code: `demos/LigniteDesktop/PitLake.cs` (shore design, basin, filling, stability), called by `MineLifecycleEvaluator.Evaluate` (`MinePlan.cs`). Tests: `tests/geometry3Sharp.Tests/PitLakeTests.cs`.

## 1. Why this exists

The first version filled the lake by a linear curve with a river feed and a groundwater term that were larger than the pit it was applied to, so a demo cut-out was almost full after about a year.
A real lake is planned as a landscape: the shore is designed, dumped by spreaders over years against the pit wall, and has to carry the water that then rises over decades.

## 2. Published figures used

| Quantity | Value | Source (public) |
|---|---|---|
| Lake volume of the large Rhenish lake | 3.6 to 4.3 bn m3 (depends on the neighbouring pit), area 35.5 km2 (4,200 ha in another source) | Wikipedia (de) *Tagebau Hambach*; zfk.de |
| Filling | about 40 years, start about 2030, target about 2070 | zfk.de; Wikipedia (de) *Rheinwassertransportleitung* |
| Rhine transfer | at most 18 m3/s in total; line capacity 13.8 m3/s for the large lake | Wikipedia (de) *Rheinwassertransportleitung* |
| Final level | +65 m NHN; outflow to the Erft once reached | Bezirksregierung Koeln, Braunkohlenplan amendment |
| General slope | 1:5 (single underwater slopes 1:2.5); above water not steeper than 1:3 | same; Bezirksregierung Arnsberg (Inden documents) |
| Wave zone | 1:25 to 1:30 over 100 to 120 m, +63 to +67 m NHN (Inden: 1:20, 100 m) | same |
| Load cases | rising water at 1/3, 1/2, 2/3 of the slope height, water table in the slope at the lake level (conservative); final state; earthquake 500 and 2500 years | Bezirksregierung Arnsberg, Inden documents |
| Not addressed in the sources read | rapid drawdown, compaction targets, liquefaction numbers (a method is still being validated) | Mittmann, Glueckauf 160 (2024) |

## 3. Model

- **Shore design** (`ShoreDesign`): run 3 above the wave zone, 25 in a wave zone of 100 m (so plus and minus 2 m around the final level), 5 below. The dump wedge is the part between this design and the pit wall (assumed run 4, both anchored at the crest), times the lake perimeter at each height.
- **Dump** : the wedge volume in bank m3 is placed at most at the spreader capacity per year (`SpreaderCount` x 15,400 loose m3/h x 8,760 h x utilisation 0.35, divided by a swell of 1.2). Utilisation and swell are assumptions. The face of a lift must not be steeper than `PitSlopeSizing.DumpFaceDeg`.
- **Basin**: stage-volume of the pit hypsometry minus the wedge below each level.
- **Filling**, monthly: transfer (capacity x mean availability 0.40 x a seasonal swing, scaled by the lake volume over 4.3 bn m3 because the demo pit is a cut-out), exchange with the aquifer, rain and evaporation on the lake. At the final level the transfer stops and only offsets losses; surplus leaves as outflow. The level never exceeds the final level or the rim (1 m freeboard).
- **Dump timing**: the shore is placed bottom-up at the rate min(spreader capacity, overburden supply of the extraction schedule, `DumpSupplyM3PerYear`). The water may not stand higher than the part of the shore already dumped: the transfer is held back until the dump has caught up (`FillHeldMonths`, `HeldTransferM3`).
- **Groundwater** (`ShoreSection`): a vertical slab of tets, body fitted to the designed ground line, solved with the validated 3D Darcy solver of `MineWater.cs` (`DarcyGroundwater`, docs `GEOTECH_ORACLES.md` sections 20 to 24): aquifer head on the landward face, lake head on the submerged ground, seepage face above the lake, impermeable base. A table of 63 steady solves over lake level and aquifer head gives the exchange (bilinear). The aquifer behind the shore stores it (shore length x 5 km x specific yield 0.15), so the lake feeds the rebound it later draws on, and regional recharge pulls the head toward the final level (time constant 30 years).
- **Stability** (`ShoreStability`): simplified Bishop on the designed profile with the dump class of the demo (c 6 kPa, phi 27 degrees, saturated weight plus 2 kN/m3), pore pressure from the Darcy head field. Lake and pore water by Archimedes: buoyancy below the lake level, only the excess pore pressure acts on the base (seepage from the lake into the dump is not credited). Filling: water table at the lake level (the published conservative extension). Final: regional head behind the dump. Rapid drawdown: the lake falls `DrawdownM`; the instant bound keeps the old field (no dissipation), and the transient Darcy field after 24 h is reported beside it.

## 4. Pre-registered checks (written before the build)

1. Fill time of a published-size lake in 30 to 50 years; a cut-out gets decades too (transfer scaled with volume), not about one year. Availability 0.25 is calibrated to the published 40 years, so this check shows consistency, not prediction.
2. Water balance closes: volume change = inflows - outflows to 1e-9 of the lake volume; level never above the final level or the rim.
3. Slope factor of safety at every level at least 1.15 while filling, 1.25 final, 1.10 for the drawdown case (GEO-3 values of `SLOPE_STABILITY_NRW.md`).
4. Dumped volume sums to the wedge; no year above the spreader capacity.
5. Canaries: constant inflow into a prism fills in volume / rate exactly; infinite slope dry and under a static lake gives tan(phi)/tan(beta); excess pore pressure and buoyancy change the factor in the known direction.
6. A steeper design is flagged.
7. (Added with the Darcy step, before its runs) the exchange is zero without a head difference and has the sign of the head difference; the water never stands higher than the dumped shore; the pore field from the Darcy solution lowers the deep-seated factor when the aquifer stands above the lake; the transient drawdown factor is not below the instant bound.
8. (Added with the drawdown validation) full drawdown of a static lake with B = 1 is within 7 % below to 2 % above the closed-form infinite-slope value; B = 0 is far lower; no response change gives no change of head; B > 1 cannot push the head below the ground.

## 5. Results

Tests: 20 pass and one real-data test (skipped unless `G3_REAL_TERRAIN=1`), each under 5 s. Hand mutants (16 in two rounds): excess pore pressure dropped, spill counted twice, transfer never stops, dump capacity ignored, wedge sign, buoyancy dropped, level cap relaxed, availability doubled, and for the Darcy step: dump hold removed, exchange sign flipped, no aquifer storage, Darcy head not used in the deep final state, overburden supply ignored, wedge level always the rim, seepage face dropped, drawdown field forgotten. All 16 are killed (five more for the drawdown response and the rain term: B ignored, column sign, no clamp at the ground, lake level after the drop ignored, rain removed; all killed); four survived the first test set (cohesive soil and excess head, a transfer-hold assertion that used the mutated function, a seepage-face check, a final-state deep factor) and got tests.

Reference run (paraboloid pit of 6 bn m3, net lake 3.9 bn m3, final +65 m, K 1e-5 m/s, availability 0.40): filled after 40 years; the dump of 783 Mm3 takes 10 years and held the transfer back in 94 months; exchange losses of 2e6 m3 in year 1 and 4.5e7 m3 in year 30, then nearly zero as the aquifer fills. Factors: 1.78 over all circles (the 1:3 slope above water, independent of the level), deep circles 2.30 to 2.62, regional head 105 m instead of 65 m: deep 2.34, all 1.50. Drawdown: see the next paragraph.

Rapid drawdown (corrected). An earlier figure of 0.14 for a 20 m drop came from assuming the pore pressure does not respond at all to the removal of the water load (B = 0). That is an extreme bound, not an estimate: the whole old head then stays as excess pressure and the submerged face has no effective stress. The model now lowers the head by B times the change of the water column above each node (Morgenstern 1963, B = 1 by default), and keeps the B = 0 value as a labelled bound.

Benchmark of the method: for full drawdown of a static lake (infinite slope, water table at the ground, phi only) the closed form is F = (1 - gw/gsat) tan(phi) / tan(beta) = 1.328 for 1:5, phi 27 deg, gsat 20.5; the model gives 1.280 (-3.6 %, finite circles), and 0.05 to 0.07 with B = 0. A published case (Duncan, Wright and Wong 1990, Walter Bouldin Dam) was NOT reproduced: it needs undrained strengths and the three-stage method, which the model does not have.

Reference pit, instant factor with B = 1 / deep circles / 24 h of Darcy dissipation / B = 0 bound: drop 2 m 1.76 / 2.55 / 1.78 / 1.78; 5 m 1.76 / 2.47 / 1.78 / 0.81; 20 m 1.60 / 2.17 / 1.78 / 0.14; 40 m 1.53 / 1.88 / 1.60 / 0.06. The B = 0 minimum is not a shallow-circle artefact: a minimum circle depth of up to 10 m left it unchanged. The default drop of 2 m says little about drawdown safety; the 20 and 40 m rows are the ones to read.

Real data (manual measurement, not run in CI; `G3_REAL_TERRAIN=1`, DGM1 Hambach 6 km window, the lifecycle defaults): floor -242.1 m, rim 204.9 m, final level 194.9 m, final volume 4.11e9 m3, dump wedge 1.07e9 m3, fill time 41 years, dump 14 years (not supply limited), factors 2.30 filling, 2.69 final, 2.69 drawdown, no violations. CI asserts the cheap invariants on the procedural pits only.

Sensitivity of the fill time (years), reference pit: availability 0.25 / 0.30 / 0.35 / 0.40 with K 1e-5 m/s give 56 / 49 / 44 / 40; K 1e-6 / 1e-5 / 1e-4 at 0.40 give 30 / 40 / 42; influence distance 2 / 5 / 10 km at 0.35 give 37 / 44 / 51.

## 6. Weak points and limits

- The Rhine availability (0.40) is a fit to the published 40 years with the Darcy exchange in the model: the fill time is a consistency check, not a prediction. Permeability of the dump (1e-5 m/s), influence distance (5 km), specific yield (0.15), rebound time constant, pit wall run (4), spreader utilisation and swell are assumptions; the fill time moves by about a third over their plausible range (table above).
- The Darcy section is a 2D slab with one homogeneous dump and one aquifer head behind it; the real aquifer system (layers, faults, the neighbouring lakes) is not in it. The exchange table uses steady solves at each step (quasi-steady); the transient solver is used for the drawdown only. The flow solver is validated against Thiem and Theis (GEOTECH_ORACLES sections 2 and 5), not for this slab geometry.
- The stability section is two-dimensional with simplified Bishop on circles; the FE strength reduction of the geotech package is not used here. It does not model compaction, liquefaction (Setzungsfliessen), waves or earthquakes. Deep-seated results are higher than the shallow ones because shallow circles on the 1:3 slope govern; neither is a design value.
- Rapid drawdown: B = 1 is Skempton's saturated limit and a choice, the 24 h value a Darcy value for one K, the Duncan-Wright-Wong case is not reproduced, and the public sources give no drawdown rate or limit. The default 2 m drop is small.
- Demo exemption: no Similarity (2^k) or parallel-path tests, since the code uses no exact arithmetic and no parallel loops.
- Dump timing uses the mean overburden rate of the schedule (or the spreader capacity), not the placement geometry of single spreaders; the demo's schedule is a cut-out.
- `MainWindow.Lifecycle.cs` (WPF) could not be built on the Linux container; the added lines are plain string formatting on the report.

## 7. Open

Placement geometry per spreader against the extraction schedule in time; the FE strength reduction (P2) for the shore profile; a MODFLOW comparison of the exchange (PR 2835); shader overlay of the shore design; rapid-drawdown rate from a source.
