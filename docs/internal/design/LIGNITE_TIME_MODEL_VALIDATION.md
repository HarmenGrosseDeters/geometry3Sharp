# Time model and validation of the lignite demo

Status: pre-registration written 2026-12-15, before any comparison code ran. The results go into section 6 after the runs; sections 1 to 5 do not change afterwards (corrections are added as dated notes, not edits).

Package P3 of the realism review (`/reports/lignite-review-2026-12-14`, defect D6, lever L4, section 5.2). The output of the demo is a simulation for illustration, **not certified**.

## 1. Question

Does the demo's output rate look like a real mine's? Today every excavator digs at nameplate, 24 h a day (review D6: three machines would move about 230 Mm3 a year). A time model adds shifts, planned maintenance, failures, weather stops and ramp-up. Two checks follow: published annual totals (V1) and the terrain change between two surveys (V2).

## 2. Published facts used

| Fact | Source | Weight |
|---|---|---|
| Hambach 2022: about 80 Mio m3 overburden and about 25 Mio t lignite. 2023: about 65 Mio m3 and about 17 Mio t. "Over many decades about 40 Mio t a year", recently below 20 Mio t | Bezirksregierung Arnsberg/Koeln, Monitoring Hambach, Jahresbericht 2022/2023, section 3, <https://www.bra.nrw.de/system/files/media/document/file/monitoring_hambach_jahresbericht_2023.pdf> | official, primary |
| Bucket-wheel excavators move up to 240,000 solid (bank) m3 a day | operator page for the Hambach mine, <https://www.rwe.com/der-konzern/laender-und-standorte/tagebau-hambach/> (retrieved 2026-12-15) | primary, a peak value |
| Earlier years: about 40 Mt lignite, 250 to 300 Mio m3 spoil, ratio 6.2 | Wikipedia "Hambach surface mine" | weak: no inline source for these numbers; only a plausibility bracket |

The demo's `CapacityLooseM3PerHour` is 10,000 (240,000 / 24) and is treated as loose volume. The published 240,000 is solid (bank) volume. This is a unit question for the spec (note D13 of this package); V1 is computed with both readings and does not change the spec.

## 3. Time model (assumed values, none calibrated)

Per machine, a seeded alternating schedule over the simulated clock: continuous three-shift operation (8 h shifts, a handover loss per shift change), a weekly service window, a yearly overhaul, failures as an alternating renewal process (exponential time to failure and repair), weather stops (heavy rain, frost, storm, Poisson with season weights) and a linear ramp-up after every stop. A constant performance factor stands for cutting resistance. Every value carries a `Source` text ("assumed" unless published). The same seed and the same machines requested in the same order give the same schedule, bit for bit (weather and failures do not depend on the order; the stagger of service and overhaul follows the order of the first request, and machine 11 and above wrap around the overhaul interval). A handover pauses a run-up, it does not restart it; the cold start at time zero is a run-up like any other.

## 4. V1: annual totals (pre-registered)

Setup: the demo default fleet of that time (3 excavators, 4 since 2026-12-22, of the 240,000 m3/day class), 365 days, 20 seeds, the default option values fixed in the code before the comparison and not tuned afterwards.

- **H1.** The mean simulated annual volume (bank m3) lies within a factor 2 of the 2022 figure (80 Mio m3): `0.5 <= V_sim / 80e6 <= 2.0`. The ratio to 2023 (65 Mio m3) is reported, not tested.
- **Kill rule.** If H1 fails, the default option set is declared implausible; the parameters are then changed only with a written physical reason (not to hit the number), and the failed result stays in section 6.
- **Canary.** With the time model off the result is exactly `3 x nameplate x 8760 h`; with one constant performance factor 0.5 it is exactly half. A wrong canary invalidates the run.
- **What V1 cannot say.** Annual totals constrain the product fleet size x availability x utilisation x nameplate. The fleet size of Hambach in 2022 is not known to me, so V1 does not validate any single factor. The implied fleet-equivalent (V / (nameplate x 8760 h x OEE)) is reported as a number, no test.

## 5. V2: terrain change between two epochs (pre-registered)

The NRW OpenGeodata service (dl-de/zero-2-0) serves **one** epoch of DGM1 and DOM1 for the Hambach block: all 49 tiles of the 7 x 7 km block carry the year 2022 (index checked 2026-12-15). A second Geobasis epoch is therefore not available. Substitute: Copernicus DEM GLO-30 (30 m, free, attribution required; acquisition 2011 to 2015 per the product description; downloaded at run time, never committed) against DGM1 2022 resampled to 30 m.

- **Method.** Difference `d = DGM1_2022 - GLO30` per 30 m cell on a common grid in UTM 32N. Cut cells `d < -T`, fill cells `d > +T`, with `T = 8 m` (about twice the product's stated absolute height error, so noise does not count as change). Volumes are summed over the 6 x 6 km window the demo loads. Interval length: 2012.5 to 2022.9, 10.4 years (midpoint of the acquisition window to the survey flight; a stated assumption).
- **H2a.** The cut rate `V_cut / 10.4 a` lies in `[30, 330] Mio m3/a`: the span from half the 2022/2023 overburden to the highest published historical figure. This is a plausibility bracket only.
- **H2b.** The new excavation footprint `A_cut / 10.4 a` lies within a factor 2 of the footprint rate implied by the model: the annual excavated volume of H1 divided by the mean cut depth of the cut cells.
- **Kill rule.** Outside the brackets: report "not understood" first; the checks are (a) a canary tile pair with no mining (a fixed window of farmland: |d| must be below T on 99 % of cells), (b) the same difference code on a procedural pair with a known cut volume must return it within 1 %, (c) the grid alignment (the median of `d` on the canary window must be below 2 m). Only when the canaries pass does a miss count against the model.
- **Weakest points.** GLO-30 is a surface model from radar: a deep pit gives layover and shadow, so floor heights in the pit may be wrong by tens of metres; forests on the rim are in the surface model but not in the terrain model (a bias of 15 to 25 m, which the canary window must also include); the window is 6 km and cuts the pit; published totals cover the whole mine. The test cannot validate availability or maintenance, only the order of magnitude of the real removal.

## 5a. V1b and V1c with the real fleet (pre-registered 2026-12-15, before they were computed)

New information (Harmen, 2026-12-15, owner-supplied, not independently verified by me): over decades 8 bucket-wheel excavators worked in Hambach (6 of the 240,000 m3/day class, 1 of 200,000, 1 of 100,000), now 7 since the 100,000 class machine was retired in May 2026; 6 spreaders of the 240,000 class. This removes the "fleet size unknown" weak point of V1. Correction: the published 2022 and 2023 volumes are overburden only, and the machines move overburden and coal; the coal volume is added at 1.3 t/m3 (assumed): 2022 about 80 + 19 = 99 Mio m3, 2023 about 65 + 13 = 78 Mio m3.

- **Setup.** Fleet of 8 (historic) with nameplates 6 x 240,000, 200,000, 100,000 bank m3 a day; 20 seeds; defaults of the time model as in section 3 after the fixes of the review of this PR (those fixes are not tuned to any number here); DemandFactor 1.
- **H1b.** The full-demand capability of the historic fleet lies within a factor 2 of the 2022 total moved (about 99 Mio m3). **Prediction: fails** (the model's capability will be several times the 2022 output, because 2022 was a wind-down year with low demand). The implied demand factor `V_2022 / V_capability` and the per-machine annual figure are reported as numbers, not tested.
- **H1c.** The same capability lies within a factor 2 of a full-demand year: about 40 Mt coal (about 31 Mio m3) plus 250 to 300 Mio m3 overburden, so about 280 to 330 Mio m3 (weak source, see section 2). Pass if the ratio to 300 Mio m3 is in `[0.5, 2.0]`.
- **Kill rule and weak points.** A failure of H1b is not a model failure on its own: it is the demand factor. H1c is the check that can fail the model. Both rest on assumed OEE factors; the density, the class nameplates for 100,000 and 200,000 (published as m3 or t a day, bank vs loose open) and the machine count of a given year are unverified.

## 5b. Demand as an annual production plan (pre-registered 2026-12-15, before the code exists)

Real mines run to a production plan, not to nameplate. Direction from the coordinator: model demand as an input, an annual coal target with the overburden following from a stripping ratio (P4 will provide a pit-specific one), and ask "can the fleet meet the plan, and at what utilisation?" instead of leaving demand as a residual.

- **Model.** `ProductionPlan`: coal in Mt a year, coal density (1.3 t/m3, assumed), overburden in m3 per tonne of coal (a stripping ratio in bank m3 per tonne). Required volume `V = coal / density + coal x ratio`. With the capability `C` of the fleet at full demand (the time model, nameplates in bank m3), the **utilisation** is `U = V / C`; the plan is feasible when `U <= 1`; the `DemandFactor` of the time model is `min(1, U)`.
- **Cases (public inputs).** 2018: coal 38.8 Mt (Bergbehoerden Jahresbericht 2018, p. 13); 2022: 25 Mt and about 80 Mio m3 overburden; 2023: 17 Mt and about 65 Mio m3. Stripping ratio 3.2 m3/t (80 / 25, 2022). The 2018 overburden is not published in anything I could read, so 2018 uses the 2022 ratio: an assumption. The fleet is the historic 8 machines (section 5a).
- **H3.** All three plans are feasible, and `U` lies in `[0.2, 0.8]` and falls from 2018 to 2022 to 2023.
- **Honest status of H3.** I had already computed the implied demand factors (about 0.40, 0.26 and 0.20) before writing this, so H3 is a regression lock, not a blind test; and 2022 and 2023 use the ratio of their own data, so their overburden is circular by construction. The only non-circular content is: the fleet can meet each plan at a plausible utilisation, and the 2018 plan, whose overburden is estimated, lands between 0.2 and 0.8. Independent evidence needs the operator's machine hours, which are not public.
- **Kill rule.** `U > 1` for any case means the model's capability is too low for a year the mine actually ran, and the default factors are wrong. `U < 0.2` means the model has far more capacity than the mine uses and the fleet or the factors are wrong.
- **Weakest points.** The stripping ratio drifts with the pit (the 2022 value is a wind-down year); coal density is assumed; the fleet of a given year is not known to me; and `U` is again a residual of everything the model assumes, now named and an input.

## 5c. Explaining the failed footprint check (pre-registered 2026-12-15, before the larger windows were computed)

H2b failed by a factor 2.85 in the 6 x 6 km window with no explanation. Candidate causes and the test of each; the first is the one I think is likely and is the first to run.

- **E1, window clipping.** The window cuts the pit, while the model volume is a whole-mine figure. Test: the same epoch difference on the 10 x 10 km and 20 x 20 km DGM1 blocks around the same centre (the demo loader supports both), same `T = 8 m`, 30 m cells, 10.4 years. Reference volume of the model side: the 2018 plan volume (154 Mio m3 a year, section 5b) and, as a second reading, the 2022 one (99). **Prediction:** the gross cut rate grows by at least a factor 1.5 from the 6 km to the 20 km window, and the implied footprint (reference volume over the mean cut depth of the cut cells of that window) is within a factor 2 of the measured footprint of the 20 km window for the 2018 reference. **Kill rule:** a ratio above 2 at 20 km rejects E1 (the pit may still reach beyond 20 km on a side; the nested 6 km window of the same run must then equal the earlier 6 km numbers, otherwise the harness is wrong).
- **E2, the surface model: vegetation, pit radar shadow, resolution.** Not explanatory for the footprint by itself if the cut rate does not move with `T` (measured: 43.4 to 45.7 Mio m3 a year for `T` of 4 to 16 m). A shadowed pit floor would make the older surface too high and the cut too small, but that cannot be separated here without a second old surface; stated, not tested.
- **E3, the dates.** The interval is 10.4 years by assumption; 8 to 13 years changes the ratio by at most 1.3 and cannot explain a factor above 2. Not run.
- **Weak points.** E1 passing does not validate availability or the fleet; it only removes the clipped window from the suspects. If the cut rate of the 20 km window exceeds the 2018 total moved by more than a factor 1.5, the DSM bias (E2) or a larger real production in 2012 to 2017 is the remaining reading.

## 5d. In-pit cut and fill against an independent outline (pre-registered 2026-12-15, before any outline was fetched)

Why: the window runs of 6.5 (44.7, 144.0, 260.1 Mio m3 a for 6, 10, 20 km) do not converge, and a blind review of those rows says the window is a free parameter. The cut has to be counted only inside the pit and dump, with an outline that does not come from the two rasters.

- **Outline source.** OpenStreetMap polygons (`landuse=quarry`, `industrial=mine`, `landuse=landfill`/`brownfield` named as dump or mine where present) in the box 50.80 to 51.00 N, 6.25 to 6.65 E, from the public Overpass API at run time. Licence ODbL, attribution "© OpenStreetMap contributors" (approved by Harmen 2026-12-15); nothing is committed. The query is pinned with `[date:"2026-12-15T00:00:00Z"]` so a rerun sees the same data, and the run logs the `osm3s` timestamp of the reply, the element ids and the polygon areas.
- **Method.** Same epoch difference as 6.3 (30 m cells, `T = 8 m`, 10.4 years, 20 km DGM1 block). Cut and fill cells are summed only when the cell centre lies inside the union of the outline polygons (even-odd rule on the projected UTM 32N ring). The outline is also buffered outward by 250, 500 and 1000 m to test convergence.
- **H4a (cut level).** The in-outline gross cut rate lies in `[0.5, 1.5]` times the 2018 total moved (154 Mio m3 a, that is 38.8 Mt coal at 1.3 t/m3 plus 124 Mio m3 overburden at the 2022 ratio, section 5b), so in `[77, 231]` Mio m3 a. Rationale: 2012 to 2022 production fell from about the 2018 level to the 2022 level (99), so the mean sits between the two; the bracket is a factor 3 wide and is stated as plausibility only.
- **H4b (convergence).** The in-outline cut rate changes by less than 15 % between the 500 m and the 1000 m buffer. This is the check the window runs failed.
- **H4c (balance).** Fill over cut inside the union of the pit and dump outlines lies in `[0.7, 1.4]` (swell about 1.2, the coal about 20 % of the volume leaves the system).
- **Canaries (the run is invalid if one fails).** (1) A procedural pair with a rectangular cut of known volume inside a synthetic polygon returns the volume within 1 % and excludes an equal cut outside the polygon. (2) The polygon code on a known square and on a polygon with a hole gives the exact area and the right point membership. (3) The farmland corner window of 6.3 (SW) outside every outline has `|d| <= 8 m` on at least 99 % of cells. (4) The nested whole-window numbers reproduce 144.0 and 260.1 Mio m3 a. The run logs the checked-out commit.
- **Kill rule.** A miss of H4a, H4b or H4c counts against the model only when the canaries pass and the cause is looked at first: a map of the cut cells outside the outline (is a second pit missing?), the outline timestamp, and cut inside the outline split by terrain model class. Otherwise the result is reported as "not understood".
- **Weakest points (named before the run).** (a) The OSM outline is the 2026 state and was drawn by volunteers; it may include areas not mined between 2012 and 2022 (no cut there, harmless) and may miss recently opened areas (cut missed). (b) GLO-30 is a surface model with radar shadow in the pit, so the cut is biased low, and canopy on the rim is a bias in the other direction. (c) The bracket references the 2018 estimate, whose overburden is not published; the brackets were set while I knew the window numbers. (d) Cut inside a pit also counts the coal, which the demo moves too, so no density correction is applied. (e) Passing says the order of magnitude of the demo's rate is real inside the pit; it does not validate availability or the machine mix.

## 6. Results

### 6.1 V1: annual totals (run 2026-12-15, `MineTimeModelValidationTests`)

Defaults as committed before the comparison: performance 0.80, 20 min handover per 8 h shift, weekly 8 h service, 21 days overhaul a year, MTBF 60 h and MTTR 6 h, 30 weather events a year of 5 h mean, 90 min run-up.

| Reading of the nameplate | Mean of 20 seeds, 3 machines, 365 d | sd | OEE | Ratio to 2022 (80 Mio m3) | Ratio to 2023 (65 Mio m3) |
|---|---|---|---|---|---|
| demo spec (10,000 loose m3/h, swell 1.25, so 8,000 bank) | 127.4 Mio m3 | 1.08 | 0.606 | 1.59 | 1.96 |
| published (240,000 bank m3 a day) | 159.3 Mio m3 | 1.35 | 0.606 | 1.99 | 2.45 |

**H1 passes on both readings, the published one by 0.01.** The canary is exact: without any stop and at full rate, 3 machines give 262.8 Mio m3 (review defect D6); with the model on, the output drops to 0.49 to 0.61 of that. Weakest points: (1) the fleet is a free choice (3), the real fleet in 2022 is not known to me; (2) 2022 and 2023 were wind-down years with lower demand, so a model that matches them would be wrong for a full-demand year, and one that overshoots them by a factor of 2 may be right for the 40 Mt years; (3) every factor is assumed, so V1 supports the order of magnitude only. The model's `DemandFactor` is the knob for a wind-down year; it stays 1.0 by default. Open unit question (D13): the published 240,000 m3 a day is a solid (bank) volume, the demo spec treats it as loose.

### 6.2 Long run on the real Hambach tiles with boolean health (480 h, commit `5c91de3e7`)

Setup: the demo's own loader (DGM1 2022, 6 x 6 km, cached outside the repo), UI default options, 3 excavators, 2 spreaders, time model with the default values and seed 1, 6 s steps, 288,000 steps (9 min 15 s on 4 cores). Every 24 simulated hours the seam block model was rebuilt on the current terrain (21 builds, 2 booleans each) with a `BooleanHealthLog` attached. The canaries with a known result are the unit tests (`Canary_*`: exact nameplate without the model, exactly half at half rate); the run logs its commit. The harness is kept in the project files, not committed (it downloads tiles).

| Excavator | Mined (bank) | Loose m3/h vs 10,000 nominal | OEE | Availability | Stops (h): shift / service / weather / failure |
|---|---|---|---|---|---|
| 1 | 2.24 Mio m3 | 5,846 | 0.622 | 0.793 | 16 / 24 / 1 / 59 |
| 2 | 2.26 Mio m3 | 5,897 | 0.639 | 0.817 | 17 / 23 / 1 / 47 |
| 3 | 2.29 Mio m3 | 5,958 | 0.672 | 0.855 | 18 / 24 / 1 / 28 |

The mined rate stays below `OEE x nominal` (5.8 to 6.0 against 6.2 to 6.7 thousand loose m3/h) because the machines also lose time to belt shifting and to geometry (this part is not in the time model). The pre-time-model rate was 8.5 to 9.9 thousand (review D6). Total 6.80 Mio bank m3 in 480 h.

**Boolean health (`BooleanHealthLog`): 42 calls, 42 clean, 0 refused, 0 not clean.** Time per call: median 5.1 ms, p95 47.4 ms, max 344.8 ms (the first call, JIT). Triangles: inputs 320 and 3,360, result median 320, max 344. Cut types seen: **only `pit-void`** (the seam block model minus the pit void). The two seams (380 to 405 m and 409 to 445 m below the plateau level) give 215,762 m3 removed (upper seam) and 0 m3 (lower seam) in all 21 builds, bit for bit the same each time.

What this does **not** show, and the weakest point of the whole boolean claim: (1) the terrain cuts of the excavators are height-field edits, not booleans, so no sector, batter or ramp cut was exercised; (2) the removed volume never changed over 480 h because the 6.8 Mio m3 mined lie above the seams, so the boolean is run on the same two geometries 21 times; (3) no independent expected volume exists for a pit void defined by the real terrain, so "removed against expected" is not checked, only that it repeats and that the result is clean (`MeshRobustRepair.NotCleanReason` empty); (4) the meshes are small (a grid of 4 to 12 cells per side). The result says that the booleans are clean on this input, not that exact booleans carry the dig. The thread "Dig with exact booleans in lignite demo" feeds the same `BooleanHealthLog.Record` path once its cuts land; the recorder takes a cut type and an expected volume per call.

### 6.3 V2: terrain change, Copernicus GLO-30 (flights 2011 to 2015) against DGM1 2022 (run 2026-12-15)

**Decision (Harmen, 2026-12-15 04:44 UTC, decision card, confirmed in words 04:47 UTC):** Copernicus GLO-30 may be used with attribution. It is downloaded at run time into the app-data cache (`CopernicusDem.DownloadAsync`, public open-data bucket), nothing is committed. The demo shows the notice, the "produced using" line, the liability disclaimer and a no-endorsement line (`CopernicusDem.Credit`, header panel of the desktop app and in every `compare_terrain_epoch` result). Open point: I could not read Art. 6(a) of the licence PDF directly (the host is blocked in this environment; a summarizer gave the opening words and the structure only), so the notice and disclaimer wording in the code is the published product wording and must be checked once against the PDF.

Method as pre-registered: the 6 x 6 km window, 30 m cells, `T = 8 m`, 10.4 years. The decoder equals a reference reader (tifffile) sample for sample on the real tile (checked once by hand in a scratch run, not part of the test suite, which cannot download); the UTM inverse equals PROJ to a millimetre (unit test with PROJ reference values).

| Check | Result |
|---|---|
| Canary windows (the four 1 km corners of the block; fixed only after the first look at the corners, not in section 5) | SW: 99.7 % of cells within 8 m, median -0.4 m. NW: 98.7 %, median -1.9 m. SE and NE are not farmland: SE lies in the pit (median -77 m), NE on the inner dump (median +141 m). Alignment looks right: the difference map has coherent pit and dump shapes and no shift at the farmland corners. |
| H2a: gross cut rate in `[30, 330] Mio m3/a` | **44.7 Mio m3/a** (465 Mio m3 over 10.4 a, 6.4 km2): passes, near the lower end. Sensitivity of the rate to `T` = 4, 12, 16 m: 45.7, 44.0, 43.4. |
| H2b: new excavation footprint within a factor 2 of the model's | **fails:** 0.62 km2/a measured against 1.76 km2/a implied by the H1 volume (127 Mio m3 a year over the mean cut depth of the cut cells, 72 m): factor 2.85. Against the real 2022 volume (80 Mio m3) the factor would be 1.8. |
| Fill | 119.5 Mio m3/a over 15 km2, 2.7 times the cut. Not a check of the model: the window clips the pit, the dump grows loose, and a radar surface model of a deep pit can be wrong by tens of metres. |

**Reading.** H2a passes only because its bracket is wide. H2b fails by the pre-registered rule, and I do not claim to understand it: the candidates are (1) the demo fleet of 3 machines is larger than the real production of the window (H1 already shows 1.6 times the 2022 volume), (2) the window cuts the pit, so the real footprint inside it is partial, (3) GLO-30 over the pit is a weak reference. None of these was separated. The check says that three machines at this time model move clearly more than the mine did in this window; it does not say which factor is wrong. A blind counter-review of this section has not been done.

### 6.4 After the review of this PR: fixes and the real-fleet results (2026-12-15)

An independent review of the diff (a separate session that saw the code, not the reasoning) found two defects of the time model and several of the decoder and tests; all are fixed in this PR. (1) With the default options a shift change starts at time zero, so the cold-start run-up never took effect. (2) Any shift change cancelled a running run-up, and a restart that ended inside a handover got no run-up. Now a handover pauses a run-up and the run-up counts from the last stop that is not a handover, or from time zero. Effect on section 6.1: the OEE changes in the third decimal (0.606 to 0.605), the means to 127.3 and 159.1 Mio m3, the ratios stay 1.59 and 1.99. The decoder now refuses hostile headers (tile size 0, huge declared rasters) with a message and never throws; a damaged cache file is deleted; the tests that passed for the wrong reason were rewritten, and an independent per-second oracle checks the merge of overlapping stops across the 30-day block edges.

**V1b (pre-registered 5a): fails, as predicted.** Historic fleet of 8 machines, nameplate 635 Mio m3 a year, time-model capability at full demand **383.7 Mio m3 a year** (sd 2.6, OEE 0.604), 3.87 times the 2022 total moved (about 99 Mio m3 incl. coal). Per machine the mine moved 12.4 Mio m3 in 2022, 15.6 % of the mean nameplate. **V1c passes**: 1.28 times the weak 300 Mio m3 full-demand figure.

**H3 (pre-registered 5b): holds.** Utilisation `U` (required over capability): **2018 0.401** (154 Mio m3 asked: coal 30, overburden 124 estimated), **2022 0.259** (99), **2023 0.203** (78); all feasible, all inside `[0.2, 0.8]` (2023 only just above 0.2), falling over the years. As stated in 5b this is a regression lock for the numbers I had seen, and 2022 and 2023 are circular in their overburden. What it supports: the real fleet at the assumed OEE can meet every published plan with room to spare, and the mine ran far below capability in these years. It does not separate availability from demand. P2's flow model (its own availability, 0.72, plus belt limits) gives 200 Mio m3 a year for 7 machines; stacking it on this model would count availability twice, so a machine with a `Timeline` bypasses the flow model's availability and performance factor (agreed with the P2 thread).

Plan JSON: `timeModel` (the options) and `production` (`coalMtPerYear`, `coalDensityTPerM3`, `overburdenM3PerTonne`) are optional sections of a plan; with both, the plan's demand factor is the fit of the fleet to the plan (1 when out of reach) and the metrics carry `fleetOee`, `productionUtilisation`, `productionFeasible`. The 480 h run was repeated after the fixes at commit `98229474e` (project files, `longrun-480h-summary-after-fixes.txt`): 42 of 42 calls clean, median 5.1 ms, p95 47.7 ms, max 333.5 ms, same cut type, same weaknesses as 6.2.


### 6.5 E1 result: window clipping explains the failed footprint check (run 2026-12-15, commit `51f1f969f`)

Same method as 6.3 (GLO-30 against DGM1 2022, 30 m cells, `T = 8 m`, 10.4 years), on the 10 x 10 km DGM1 block (origin E 319000, N 5637000) with the 6 km window nested in it as the harness check.

| Window | Valid cells | Gross cut (Mio m3 a) | Cut footprint (km2 a) | Mean cut depth (m) | Fill (Mio m3 a) | Implied/measured footprint, 154 | Same, 99 |
|---|---|---|---|---|---|---|---|
| nested 6 km | 40000/40000 | 44.7 | 0.619 | 72.2 | 119.5 | 3.44 | 2.21 |
| 10 km | 110889/110889 | 144.0 | 2.032 | 70.9 | 148.4 | 1.07 | 0.69 |

- The nested 6 km window reproduces the numbers of 6.3, so the harness is consistent.
- The cut rate grows 3.2 times from 6 to 10 km (prediction: at least 1.5 times), and the ratio is below 2 for the 2018 reference (1.07) and for the 2022 one (0.69). **H2b holds in the 10 km window; E1 explains the 2.85 times failure of the 6 km window.** The 144 Mio m3 a gross cut is close to the 2018 total of 154.
- **Deviation from 5c:** the 20 km window was not run, because the 10 km window already satisfies both the prediction and the kill rule (ratio at most 2). It would only tighten the statement.
- **Weakest points:** (1) The 10 km window may still clip the pit; the cut rate was still rising at the largest window run, so 144 is a lower bound for the window, not a converged value. (2) The interval (10.4 years) is assumed, 8 to 13 years moves the ratio by at most 1.3. (3) The radar shadow of the pit in the DSM (E2) is not separated; it would make the cut too small, so it works against the agreement. (4) Footprint "implied" uses the mean cut depth of the same window, so the check is a consistency check of volume, depth and area, not an independent validation of the time model. (5) No blind counter-review of this section yet.

**20 km window (run later the same day, commit `c8f5c99d7`; the nested 6 and 10 km rows reproduce the table above):** valid 444889/444889; gross cut **260.1 Mio m3 a**, footprint 4.331 km2 a, mean cut depth 60.1 m, fill 167.8 Mio m3 a (fill area 2.192 km2 a); implied/measured footprint **0.59** (154) and 0.38 (99).
- The pre-registered E1 prediction and kill rule pass (ratio far below 2, cut rate grew 5.8 times from 6 km). But the weak-point clause of 5c **fires**: the 20 km cut is 1.69 times the 2018 total moved (154), above the 1.5 threshold. The cut rate did not converge (44.7, 144, 260).
- So the remaining readings named in 5c are open and not separated: the DSM bias against the DGM (vegetation, buildings; GLO-30 is a surface model, and the 20 km block includes forests, other pits and dump regrading), real production above the 2018 figure in 2011 to 2022, and other earthworks in the 20 km block that are not Hambach. The footprint check therefore passes only as a consistency check; the 20 km cut rate is **not** a validation of the demo's volume. Verdict for H2b: window clipping explains the 6 km failure; the absolute cut rate at 20 km stays unexplained by a factor of up to 1.7.

**Blind counter-review of the epoch rows (separate session, saw only the rows, the thresholds and the pre-registration, not the explanation).** Verdict: the rows do not support "the demo's volumes agree with reality". Points kept: the cut rate does not converge (44.7, 144.0, 260.1 and still rising), so "within factor 2" passes or fails with the free choice of window; the H2a band [30, 330] spans a factor 11 and carries almost no information; the 2018 and 2022 references differ by 1.5 and the verdict at 20 km (0.59 against 0.38) depends on that choice; the ratio falling below 1 is a different failure from clipping; DSM minus DGM contains canopy, buildings and heap vegetation; the 20 km block holds non-Hambach earthworks and the dump areas; window, threshold and reference were all chosen while looking at the same two rasters (no held-out region). The reviewer finds the progression (footprint 7 times, mean depth falling from 72 to 60 m, no saturation) more consistent with unrelated shallower area being added than with pure clipping beyond about 10 km. **Adopted reading:** E1 explains the 6 km failure only; the 20 km number is not a validation. The measurement that would discriminate: cut and fill inside an independent pit-and-dump outline, checked for convergence, with the reference year named before looking. That needs a boundary source that is not derived from these rasters; none is wired in yet.

### 6.6 Integration with the material-flow model (PR 2839, merged 2026-12-15)

One availability layer per machine: an excavator with a `Timeline` takes stops and rate from the Timeline only; the flow model's MTBF/MTTR process and its performance factor are bypassed for it (`TimelineWins_FlowModelAvailabilityAndPerformanceAreNotStacked`, killed by removing the guard). Spreaders have no Timeline in this PR and keep the flow model's own process, so no machine is counted twice. The interlocks of the flow model stay active.

### 6.7 In-pit cut and fill against the OpenStreetMap outline (run 2026-12-15, commit `4343a276a`, pre-registration 5d)

Outline: OSM relation 2606647 (the Hambach pit, one outer ring of 459 points, 47.2 km2, five tiny inner rings ignored), Overpass reply of 2026-12-15 (`timestamp_osm_base` 06:30:21Z, query pinned to `[date:"2026-12-15T00:00:00Z"]`), exported by hand because the container could not reach Overpass or Geofabrik. Contains information from OpenStreetMap, © OpenStreetMap contributors, ODbL; not committed (project files). The query returned no dump polygon for Hambach (only gravel pits, two landfills, and the Inden pit, all excluded as not part of it). Method as in 5d: 20 km DGM1 block, 30 m cells, `T = 8 m`, 10.4 years; mask = cell centre inside the outer ring, or within the buffer distance of it (local equirectangular metres).

| Buffer | Cut (Mio m3 a) | Cut area (km2) | Mean cut depth (m) | Fill (Mio m3 a) | Fill/cut |
|---|---|---|---|---|---|
| 0 m | 181.5 | 19.20 | 98.3 | 142.7 | 0.79 |
| 250 m | 183.5 | 20.70 | 92.2 | 147.9 | 0.81 |
| 500 m | 185.2 | 22.03 | 87.4 | 148.3 | 0.80 |
| 1000 m | 187.6 | 23.97 | 81.4 | 148.4 | 0.79 |

Canaries (all pass): procedural cut of 10.8 Mio m3 inside a polygon returned exactly, an equal cut outside the polygon excluded; polygon area and membership exact on a square; the whole 20 km window reproduces 260.1 Mio m3 a cut and 167.8 fill; the SW farmland corner lies outside the outline and 99.7 % of its cells are within 8 m.

- **H4a passes:** 181.5 Mio m3 a lies in `[77, 231]`; it is 1.18 times the 2018 total moved (154).
- **H4b passes:** the rate changes by 1.3 % between 500 and 1000 m (the window rates changed by factors 3.2 and 1.8). The in-pit rate converges where the window rate did not.
- **H4c cannot be tested as registered:** the query found no dump outline, so the pit-and-dump union does not exist. Inside the pit alone fill/cut is 0.79 (inside `[0.7, 1.4]`, but this counts only fill within the pit, so it is exploratory, not the registered check).
- **What the outline explains.** The 20 km cut of 260.1 splits into 181.5 inside the pit and 72.5 Mio m3 a over 21.1 km2 outside the outline by more than 1000 m (the rest is the band between). That outside cut was not looked at (other pits in the block, the Inden pit at the west edge, regrading of dumps, forest and building height in the surface model are candidates); it is the part the window numbers wrongly credited to Hambach.
- **Weakest points:** (1) The bracket 5d was set after I knew the window numbers, and its upper edge (231) is wide; 181.5 is 18 % above the 2018 anchor, so the rate inside the pit is still higher than the production figures in the plan, cause not understood (radar shadow would bias it low, so it is not that; DSM canopy on the pit rim and pre-2012 differences in the old surface are untested). (2) The outline is the 2026 state, drawn by volunteers. (3) The cut counts coal and overburden in bank volume at the surface-model level, with no density correction. (4) No blind counter-review of this section yet. (5) Cut and fill inside one pit say nothing about availability or machine mix.
- **Verdict:** pass for H4a and H4b with canaries valid; H4c not testable (no dump outline). Cause of the 20 km excess: partly understood (about 28 % of it lies outside the pit outline); the in-pit rate 1.18 times the 2018 total remains within the registered bracket but its excess over the production figure is not understood.

**Blind counter-review of 6.7 (separate session, saw the method, the brackets and the numbers, not the verdict).** Objections kept, ranked: (1) the band `[77, 231]` is a factor 3 wide and was set after the window runs, so every in-polygon value passes; the 2018 anchor is one year with an estimated overburden, against a 10.4-year mean; a random 47 km2 polygon was not tried as a null. (2) The two models are not one date and not one surface (canopy, X-band penetration, acquisition 2011 to 2015); excavation before the acquisition is not measured at all. (3) The interval is assumed and the rate is a total divided by it. (4) H4b passes trivially because the cut area barely grows between 500 and 1000 m, and 72.5 Mio m3 a lies outside the polygon plus 1000 m (28 % of the window cut), which questions the polygon or the attribution. (5) The canaries are easy: no test of the 8 m threshold, nor of 30 m resampling on steep walls; fill/cut is not a mass balance.

**Cheap step on the 18 % excess (from the numbers of 6.7, no new run).** Interval: the total inside the outline is 1887.6 Mio m3, so the rate is 236 Mio m3 a for 8 years, 181.5 for 10.4 and 159 for 11.9 years (GLO-30 acquisition 2011 to 2015 against the 2022 flight): the interval alone moves the rate by about -12 % to +30 %, more than the 18 % excess, so the excess is not a finding. Canopy at the rim: the band from the outline to 1000 m adds 63.5 Mio m3 (6.1 Mio m3 a), an upper bound for the rim, since part of it is real mining; it explains at most 6 of the 27.5 Mio m3 a above the anchor. Not done: the threshold sensitivity (0, 4, 8 m), the 1 m native comparison on the walls, a random-polygon null, and the classification of the 72.5 Mio m3 a outside the outline (note 2026-12-21: the threshold sweep and a shifted-outline null, not the random polygon named above, are in 6.9). **Adopted reading:** 6.7 shows that the in-pit rate is of the order of the production figures and converges with the outline; it does not validate the demo's rate to better than the interval uncertainty (about a factor 1.5).

### 6.8 Licence wording check and fill check (2026-12-15, after the merge)

**Art. 6 wording.** Read from the licence text published by Copernicus Data Space (`License-COPDEM-30.pdf`, through a fetch tool that returns a summary with quoted passages, not the PDF bytes; the page carries no version or date). 6(a) and 6(b) notices, the 6(c) disclaimer sentence and 6(d) no-endorsement agree with `CopernicusDem.AttributionNotice`, `ModifiedNotice`, `Disclaimer` and `NoEndorsement`; no change of the strings was indicated by the summary. **Open items (owner or a person with the PDF):** (1) verify the strings against the PDF itself, since only a summary with quoted passages was read; (2) decide how 6(e) flow-down and the Art. 2 "Subsequent User" status apply to a demo that fetches the data from a public mirror; (3) commercial use is not addressed by the page. Two points the licence adds, not yet in the demo: 6(e) flow-down (anyone who receives the demo and passes it on or communicates it must keep the notices; the demo shows them in its header, and the data itself is fetched by each user from the public bucket, nothing is redistributed from the repository), and Art. 2, where a user who did not get the data from the licensor directly is a "Subsequent User" (the AWS open-data bucket is such a mirror; the licence does not say how this works in practice). The page does not address commercial use. Not a licence change: no owner decision is raised, but a reading of the original PDF by a person remains the authority.

**Fill check.** The OSM file (`landuse=quarry` and `landuse=landfill` in the Hambach area, osm_base 2026-12-15T06:30:21Z) holds three landfills (Deponie Bergheim Ahe, a power-station residue landfill, one unnamed small way); none is the Sophienhöhe or an internal dump of Hambach. So the registered pit-and-dump fill check cannot be run from this file, and Overpass is not reachable from this container to ask for the dump by name or tag. Open: a query for the Sophienhöhe and the internal dump areas (name and `natural`/`landuse=forest` tags, not only landfill), run where Overpass answers, then the in-pit-plus-dump fill/cut check of 5d.

### 6.9 Threshold sweep and shifted-polygon null for 6.7 (run 2026-12-15, commit `4343a276a`; not pre-registered)

Two of the checks that the counter-review of 6.7 left open. Same rasters, cell size, interval and outline as 6.7 (© OpenStreetMap contributors, ODbL). The harness is kept in the project files, not committed.

**Threshold.** Cut inside the pit outline, fill in brackets, in Mio m3 a: 182.7 (143.5) for `T = 0 m`, 182.1 (143.0) for 4 m, 181.5 (142.7) for 8 m, 180.5 (141.7) for 16 m. The threshold moves the cut by less than 1.5 %.

**Null.** The outer ring of the pit, shifted by a hand-chosen offset, `T = 8 m`. Cells outside the 20 km window are not counted, so most shifted polygons are partly cut off. The pit itself gives 3.81 Mio m3 a per km2.

| Shift east, north (m) | Area in window (km2) | Cut (Mio m3 a) | Cut per km2 |
|---|---|---|---|
| -12000, 0 | 25.7 | 6.4 | 0.25 |
| 0, -9000 | 35.3 | 0.7 | 0.02 |
| 0, 9000 | 31.5 | 0.1 | 0.00 |
| -8000, -8000 | 43.6 | 31.0 | 0.71 |
| 8000, 8000 | 16.8 | 0.3 | 0.02 |

A sixth shift (12000, 0) keeps only 0.5 km2 in the window and is not usable. All five usable shifts give a cut below the lower edge of the H4a band (77 Mio m3 a). The largest, to the south-west, reaches 31.0, a factor 2.5 below it. That polygon overlaps the OSM outline of the Inden pit by about 5.8 km2; how much of the 31.0 comes from there was not measured. None of the five usable shifts meets the H4a band. Per km2 the largest (0.71) would give about 34 Mio m3 a on the pit's full 47 km2, still below 77 (an extrapolation). The null shows only that passing H4a depends on where the outline lies, not that the in-pit rate is accurate.

**Verdict for 6.7: order of magnitude, not validated; the interval dominates.** The threshold does not matter, but the interval alone moves the rate by a factor of about 1.5 (6.7), and neither check narrows that.

**Weakest points:** the shifts are few and chosen by hand after the result of 6.7 was known, their areas differ, and the 1 m comparison on the pit walls and the classification of the cut outside the outline are still not done.
