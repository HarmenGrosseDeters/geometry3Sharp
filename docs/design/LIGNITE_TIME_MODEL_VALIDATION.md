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

Per machine, a seeded alternating schedule over the simulated clock: continuous three-shift operation (8 h shifts, a handover loss per shift change), a weekly service window, a yearly overhaul, failures as an alternating renewal process (exponential time to failure and repair), weather stops (heavy rain, frost, storm, Poisson with season weights) and a linear ramp-up after every stop. A constant performance factor stands for cutting resistance. Every value carries a `Source` text ("assumed" unless published). The same seed gives the same schedule, bit for bit, on any machine count.

## 4. V1: annual totals (pre-registered)

Setup: the demo default fleet (3 excavators of the 240,000 m3/day class), 365 days, 20 seeds, the default option values fixed in the code before the comparison and not tuned afterwards.

- **H1.** The mean simulated annual volume (bank m3) lies within a factor 2 of the 2022 figure (80 Mio m3): `0.5 <= V_sim / 80e6 <= 2.0`. The ratio to 2023 (65 Mio m3) is reported, not tested.
- **Kill rule.** If H1 fails, the default option set is declared implausible; the parameters are then changed only with a written physical reason (not to hit the number), and the failed result stays in section 6.
- **Canary.** With the time model off the result is exactly `3 x nameplate x 8760 h`; with one constant availability 0.5 it is exactly half. A wrong canary invalidates the run.
- **What V1 cannot say.** Annual totals constrain the product fleet size x availability x utilisation x nameplate. The fleet size of Hambach in 2022 is not known to me, so V1 does not validate any single factor. The implied fleet-equivalent (V / (nameplate x 8760 h x OEE)) is reported as a number, no test.

## 5. V2: terrain change between two epochs (pre-registered)

The NRW OpenGeodata service (dl-de/zero-2-0) serves **one** epoch of DGM1 and DOM1 for the Hambach block: all 49 tiles of the 7 x 7 km block carry the year 2022 (index checked 2026-12-15). A second Geobasis epoch is therefore not available. Substitute: Copernicus DEM GLO-30 (30 m, free, attribution required; acquisition 2011 to 2015 per the product description; downloaded at run time, never committed) against DGM1 2022 resampled to 30 m.

- **Method.** Difference `d = DGM1_2022 - GLO30` per 30 m cell on a common grid in UTM 32N. Cut cells `d < -T`, fill cells `d > +T`, with `T = 8 m` (about twice the product's stated absolute height error, so noise does not count as change). Volumes are summed over the 6 x 6 km window the demo loads. Interval length: 2012.5 to 2022.9, 10.4 years (midpoint of the acquisition window to the survey flight; a stated assumption).
- **H2a.** The cut rate `V_cut / 10.4 a` lies in `[30, 330] Mio m3/a`: the span from half the 2022/2023 overburden to the highest published historical figure. This is a plausibility bracket only.
- **H2b.** The new excavation footprint `A_cut / 10.4 a` lies within a factor 2 of the footprint rate implied by the model: the annual excavated volume of H1 divided by the mean cut depth of the cut cells.
- **Kill rule.** Outside the brackets: report "not understood" first; the checks are (a) a canary tile pair with no mining (a fixed window of farmland: |d| must be below T on 99 % of cells), (b) the same difference code on a procedural pair with a known cut volume must return it within 1 %, (c) the grid alignment (the median of `d` on the canary window must be below 2 m). Only when the canaries pass does a miss count against the model.
- **Weakest points.** GLO-30 is a surface model from radar: a deep pit gives layover and shadow, so floor heights in the pit may be wrong by tens of metres; forests on the rim are in the surface model but not in the terrain model (a bias of 15 to 25 m, which the canary window must also include); the window is 6 km and cuts the pit; published totals cover the whole mine. The test cannot validate availability or maintenance, only the order of magnitude of the real removal.

## 6. Results

(written after the runs)
