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
- **Filling**, monthly: transfer (capacity x mean availability 0.25 x a seasonal swing, scaled by the lake volume over 4.3 bn m3 because the demo pit is a cut-out), groundwater exchange T L / d times the head difference (rebound with a time constant of 30 years), rain and evaporation on the lake. At the final level the transfer stops and only offsets losses; surplus leaves as outflow. The level never exceeds the final level or the rim (1 m freeboard).
- **Stability** (`ShoreStability`): simplified Bishop on the designed profile with the dump class of the demo (c 6 kPa, phi 27 degrees, saturated weight plus 2 kN/m3). Lake and pore water by Archimedes: buoyancy below the lake level, only the excess pore pressure of a water table above the lake acts on the base. Levels from the floor to the final level, at the three published fractions of the slope height, and a rapid drawdown (water table stays, lake falls `DrawdownM`, no dissipation).

## 4. Pre-registered checks (written before the build)

1. Fill time of a published-size lake in 30 to 50 years; a cut-out gets decades too (transfer scaled with volume), not about one year. Availability 0.25 is calibrated to the published 40 years, so this check shows consistency, not prediction.
2. Water balance closes: volume change = inflows - outflows to 1e-9 of the lake volume; level never above the final level or the rim.
3. Slope factor of safety at every level at least 1.15 while filling, 1.25 final, 1.10 for the drawdown case (GEO-3 values of `SLOPE_STABILITY_NRW.md`).
4. Dumped volume sums to the wedge; no year above the spreader capacity.
5. Canaries: constant inflow into a prism fills in volume / rate exactly; infinite slope dry and under a static lake gives tan(phi)/tan(beta); excess pore pressure and buoyancy change the factor in the known direction.
6. A steeper design is flagged.

## 5. Results

Tests: 9 pass. Hand mutants (8: excess pore pressure dropped, spill counted twice, transfer never stops, dump capacity ignored, wedge sign, buoyancy dropped, level cap relaxed, availability doubled): all 8 are killed. Two survived the first test set and led to the cohesive-soil and excess-head tests.

Reference run (paraboloid pit of 6 bn m3, net lake 3.9 bn m3, final level +65): filled after 45 years, dump 10 years of spreader work (783 Mm3), minimum factor 1.78 over all circles (the 1:3 slope above water, independent of the level), deep circles 2.30 to 2.62, drawdown of 2 m 1.78 (all) and 2.49 (deep). Fill time against transmissivity T and availability a (years): T 0 / 100 / 400 m2/day give 39 / 45 / 56 at a = 0.25, and 65 / 70 / 77 at a = 0.15, 28 / 32 / 43 at a = 0.35.

## 6. Weak points and limits

- The Rhine availability is a fit to the published 40 years. The seasonal swing, transmissivity (100 m2/day), influence distance (5 km), rebound time constant, pit wall run (4), spreader utilisation and swell are assumptions. Fill time moves by a factor of two over the plausible range (table above).
- The groundwater exchange is a lumped formula, not the Darcy or MODFLOW model of `MineWater.cs`; a hook (`GroundwaterExchange`) takes a replacement. Wiring the validated model is open.
- The stability section is two-dimensional, homogeneous dump on a flat floor, one dump material. It does not model compaction, liquefaction (Setzungsfliessen), seepage forces, waves or earthquakes. Deep-seated results are higher than the shallow ones because shallow circles on the 1:3 slope govern; neither is a design value.
- Rapid drawdown with no dissipation is a conservative bound; 5 m gives 0.81 on the reference run.
- The demo's pit window is a cut-out: scaling the transfer by volume keeps the fill time in decades but is not a statement about that pit.
- `MainWindow.Lifecycle.cs` (WPF) could not be built on the Linux container; the added lines are plain string formatting on the report.

## 7. Open

Wire the Darcy model for the exchange; dump sequencing in time against the extraction schedule (today only the total wedge and years); spreader capacity from the machine model; shader overlay of the shore design.
