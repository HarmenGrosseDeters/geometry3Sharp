# Lignite mine demo: pit design and extraction sequence

Status: package 4 of the realism review (2026-12-14), implemented 2026-12-15. Code: `demos/LigniteDesktop/PitDesign.cs` and `ExtractionSequence.cs`; tests: `PitDesignTests`. A generic model, not a Rhenish mine plan. **All outputs are non-certified.**

Package 1 (workable ground, planner contract) and package 2 (material flow) live in their own PR and file; this package adds new files only and does not edit the coordinator. The hand-off is `PitBlockModel.ToBenchCandidate`, which returns the demo's own `BenchCandidatePlan` for `AutoMineCoordinator.StartOptimized`.

## 1. What is built

- **Design.** `PitDesign.Create(floor, parameters)`: a convex floor outline, `BenchCount` benches of equal height, a wall at the working batter and a flat berm of working width per bench. The design surface is a function of the signed distance to the floor outline, so the wall slope is the batter by construction (the distance field has gradient 1).
- **Berm width** is derived from the machine: stand-off from the face (`MiningPlan.StandOff`) + half the machine width + belt clearance + half the belt width + edge clearance, and never below `ExcavatorSpec.MinBerm`. A smaller berm, a bench above `ExcavatorSpec.MaxBench`, a floor too small for the stand-off and belt, or a slope belt steeper than the belt limit is refused (`Issues`).
- **Ramps.** One crawler ramp per bench climbs along the wall line at 90 % of the crawler limit (1:18 = 3.18 deg is the sourced limit of `MINE_DIGITAL_TWIN.md` section 5), as a spiral; the next ramp starts where the previous one ends, joined by a level hop over the berm (`HaulRoute`). Cut and fill of each ramp against the final stair are measured and reported (the fill is temporary).
- **Belts.** One level ring per berm (plus a collector ring on the top berm), at the belt offset from the wall toe, and one straight radial slope belt between neighbouring rings. Slope belts share their end nodes with the rings (node continuity), the grade is limited to 16 deg (design value below the published 18 deg).
- **Blocks and sequence.** `PitBlockModel.Build` splits the volume between a terrain and the design into slabs (bench), sectors and advance bands, with overburden and coal classes (the store's layer table or any callback) and coal quality (callback; `PitGeology.CoalFromBlockModel` adapts the synthetic seam block model). Precedence: the bench above leads by one cycle, a band follows its inner band, a sector follows its neighbour; blocks in the footprint of their bench's ramp wait for the lower bands of the bench.
- **Schedule.** `ExtractionScheduler.Run` dispatches blocks greedily on machines with a given rate (the operating-time model supplies the factor), and reports per period the overburden, coal, tonnes, stripping ratio (overburden bank m3 per tonne of coal; the public Hambach figure is about 6.2) and the tonnage-weighted quality.

## 2. Pre-registered checks (fixed before the code was run)

Each check is a test in `PitDesignTests` and is measured from points or cells, not from the counters of the class under test.

| Id | Check | Tolerance |
|---|---|---|
| C1 | Wall slope of the design surface sampled by finite differences along 12 rays | every wall sample within 0.1 deg of the batter; every berm sample flat |
| C2 | Berm width and bench height on a polar scan; berm at least the machine's working minimum | width within 1 m, height exact to 1e-6 m |
| C3 | Refusals: narrow berm, bench above the machine's maximum, small floor, steep slope belt | all four refused |
| C4 | Ramp: every chord at most 90 % of the crawler limit; ramp ends at the berm heights; route to the top berm has at most the limit over a 6 m baseline; no gap above the vertex spacing | 1e-6 deg |
| C5 | Ramp cut and fill against an independent 2 m raster of the footprint | 7 % |
| C6 | Belts: slope belts at most 16 deg, rings level, ring nodes at the belt offset from the wall toe (measured with the floor's signed distance), connectors radial and on ring nodes, network connected to the outlet | 1e-6 m |
| C7 | Stand: stations of `MiningPlan.Build` on a berm face line stand at the design stand-off on a planum | footprint height range 1e-6 m |
| C8 | Volume: block volumes add up to the terrain-minus-design reference; analytic Steiner formula (area + perimeter x d + pi d^2) for a flat terrain | 1e-9 relative; 1 % |
| C9 | Precedence on the cell grid: for every column the upper slab ends before the lower slab starts, independent of the predecessor lists; no machine overlap; deterministic | exact |
| C10 | One machine: makespan = volume / rate; several: at least the lower bound, never worse | 1e-6 |
| C11 | Stripping ratio, coal volume and tonnage-weighted quality against an oracle on a flat seam; period sums equal the totals | 1 %; 1e-3 |
| C12 | Invariance: translation by whole cells and bands with a datum shift of 500 m; rotation by 90 deg | 1e-4 / 2e-6 relative |

Hand mutants applied (each must make at least one test fail; design and sequence): wall 10 % steeper, berm 20 m narrower, ramp above the limit, belt ring at the wrong height, no bench-above predecessor, top bench clipped at the crest, connector not radial, scheduler ignoring predecessor ends, ramp conflict ignored, ramp cut counted as fill, belt offset without half the machine width, wrong coal density, no lead of the bench above. For `PitFit`: no bench cap, no fit-share requirement, no machine-room requirement, no pole search. All 17 are killed (four survived first and got new assertions or a new test).

## 3. Run on real Hambach terrain (2026-12-15)

The demo's own loader (`DgmTileStore.DownloadHambach1mAsync(6)`, 6 x 6 km DGM1, nothing committed) with a 350 m floor, 30 m benches (19 benches down to the pit's lowest point), 25 m cells, 120 m bands, 3 machines at 5,000 bank m3/h. Probe: `spikes/pit-design/ZzPitRealProbe.cs.txt` in the project files.

| Check | Result on real terrain |
|---|---|
| C1-C7 (design only, terrain independent) | hold; belt maximum 10.3 deg, haul route maximum 2.86 deg |
| C8 conservation | holds (block volumes = terrain minus design, 3e-16); the Steiner oracle needs a flat terrain, so it does not apply |
| C9 column precedence | 0 violations in 3,405 columns (design at the pit floor) and 0 in 81,742 (window centre) |
| C11 class partition | holds (8e-16); stripping ratio 7.6 m3/t at the pit floor (public figure about 6.2) |
| C12 invariance | not run on real terrain |
| Fit to the real pit | **fails**: the design is not fitted to the existing pit. The real pit is about 2.9 km in radius, so a 350 m floor with 165 m cycles mostly cuts surface the pit has already removed, and at the pit centre the design reaches outside the 6 km window |

The 7.6 m3/t is therefore not a validation: it comes from a pit shape that is not the real one. A realistic run needs a floor outline and bench levels fitted to the existing pit (next step).

## 4. Fit to the existing pit (pre-registered 2026-12-15, before the fitted runs)

**Method.** `PitFit` derives the design from the DGM: the floor outline is the convex hull of the existing pit's contour at the lowest level where the contour's inscribed circle is at least the belt offset + 60 m (the machine needs room) and the hull fits (at least 90 % of it at or below the level; the hull of a non-convex contour overshoots); the floor height is that level; benches run up to the highest terrain. The design then widens the pit outward from that contour, so the mined volume is the advance from the present face (everything the real pit has not yet removed above the stair).

**Checks, fixed now.**

| Id | Check | Pass rule |
|---|---|---|
| F1 | Floor fit: share of the floor polygon's area where the terrain is at most 1 m above the floor level | at least 90 % |
| F2 | Window: share of the design's plan area (to the top crest) that lies inside the DGM window | at least 90 %, otherwise the run is reported as clipped and not accepted |
| F3 | Stripping ratio (overburden bank m3 per tonne of coal, with the demo's assumed layer table) against the public Hambach figure of about 6.2 (Wikipedia, "Hambach surface mine": 6.2 m3 of overburden per tonne of coal) | within 50 % (3.1 to 9.3). A pass is not a validation: the layer table is assumed, not Rhenish data |
| F4 | C8, C9, C11 as before on the fitted design | exact as in section 3 |
| F5 | C12 on real terrain: terrain and design shifted by whole cells and 500 m in height; terrain and design rotated by 90 deg about the window centre | volume within 1e-6 relative; block count equal for the shift |

A failed check is reported as failed with its cause, not redefined. `PitFitResult.Ok` is false, with the reason in `Note`, when no floor fits, the hull is poor, the window cuts the pit or the design leaves the window.

### Results of the fitted runs (Hambach DGM1, demo loader)

The 6 km window cannot hold the pit (its deepest point lies 50 m from the east edge): F1 passes (95 %), F2 fails (54 %), the run is not accepted. A 12 km block (same loader, cached in four minutes) holds it. Fit with 25 m cells: floor level -280 m (pit minimum -325 m), inscribed radius 279 m, 13 hull vertices, 20 benches capped to 13 so that the design stays in the window, 3 machines at 5,000 bank m3/h.

| Check | Result |
|---|---|
| F1 floor fit | 90.0 % (pass, marginal; the hull of a non-convex contour overshoots, the fit raised the level from -295 to -280 m to get there) |
| F2 window | 90.3 % (pass only after capping the benches; uncapped 78.6 %: fail). F1 and F2 sit at 90 % because the fit picks the first level or bench count that reaches it, so they are selection-biased and not independent checks |
| F3 stripping ratio | **fails**: no coal is mined (overburden 236 Mm3, coal 0.0), so there is no ratio |
| F4 | pass: conservation 2.5e-16, class partition 3.8e-16, 0 precedence violations in 9,397 columns |
| F5 | pass: shift by whole cells plus 500 m, volume equal to 1e-15 and the same 371 blocks; rotation by 90 deg, 8e-16 |

**Cause of the F3 failure (understood).** The demo's layer table puts the coal 380-445 m below the tilted horizon, which is at z -353 to -288 m at the pit. The fitted floor is at -280 m, so the advance never reaches the assumed seam: 0 of 3,862 samples along rays have terrain above and design below any coal level. The real pit bottom (-325 m) is already inside that seam. A ratio against the public 6.2 needs a seam that the demo ties to real data, or a floor below the seam, which the machine-room rule of the fit does not allow on this contour. The advance volume itself (236 Mm3) is an overburden-only wedge and says nothing about the life-of-mine ratio.

## 5. Follow-up: the floor reaches the seam base (pre-registered 2026-12-15, before the run)

**Defect.** The fit placed the floor at the lowest contour level that holds a machine (-280 m on the Hambach block). The assumed seam lies at z -325 to -255 m at the pit centre, so the floor sat inside the seam and the advance wedge exposed almost no coal (F3: 0.8 Mt against 235 Mm3 of overburden). A design whose floor stays above the seam base does not mine the seam, so this is a design defect, not only a failed check.

**Change.** The floor outline stays the contour hull; the design floor height becomes the seam base at the floor centre (`PitFit.FromTerrain` takes the seam base height; `DesignFloorZ`), so the design deepens the floor to the seam base and mines the coal above it. F1 still measures the contour level. The seam base comes from the store's layer table (`PitGeology.SeamBaseZ`), the single source of the demo.

**Pre-registered check.** F3': with this design, the stripping ratio (overburden bank m3 per tonne of coal) of the whole design volume, on the 12 km Hambach block with 25 m cells, against the public figure of about 6.2 (Wikipedia, Hambach surface mine): pass if within 3.1 to 9.3. F1, F2, F4 and F5 must keep passing. Expected before the run, from the geometry alone: floor area 1 to 2 km2 x about 45 m seam x 1.3 t/m3 gives tens of Mt of coal against about 240 Mm3, a ratio of a few m3/t, so a pass is plausible. A pass is only a plausibility check: the seam roof of the demo's table is anchored so that the real pit floor lies in coal, and a ratio of a wedge plus a deepening is not the life-of-mine ratio.

**Result (12 km block, 25 m cells, 3 machines, demo loader, original layer table).** The floor outline is unchanged (contour -279.9 m); the design floor goes to the seam base at -352.6 m, 22 benches uncapped, 13 after the window cap (window share 90.3 %). F1 90.0 %, F2 90.3 %, F4 conservation 2e-14 and 0 precedence violations in 35,142 columns, F5 shift 1e-16 and rotation 7e-15: all pass. Coal is now reached: 72.7 Mt in a design volume of 973 Mm3, overburden 917 Mm3. **F3' fails: ratio 12.6 m3/t, outside 3.1 to 9.3.** The earlier defect (0 Mt coal because the floor sat above the seam base) is fixed; the remaining miss is a factor of two. Cause not confirmed, candidates in the order the independent review ranked them: (1) the design keeps the contour outline and moves its floor 73 m lower, so every crest sits about 2.4 cycles further out and the pit widens instead of continuing down inside its footprint (overburden 236 Mm3 before, 917 Mm3 after); an existing pit cannot go that deep inside its own outline at a 38 degree batter, so this is part geometry, part this PR's choice; (2) the seam base is read at the floor centre only while the demo horizon dips about 0.025 m/m and has a fault step of up to 25 m, so up to about 8 to 18 m of coal stay below the floor on the down-dip side and the up-dip side digs into class 1; (3) the demo has one assumed seam (65 m span, 61 m coal after the clay parting) where the real pit mines several. The window cap is not a cause (it removes overburden benches, which lowers the ratio). Figures in sections 4 and 5 that differ (coal 0.0 vs 0.8 Mt) belong to different seam tables (original vs the unmerged PR 2832 table). None was tuned away, since changing the batter or the seam to reach 6.2 would redefine the check.

### 5.1 Narrowing design (pre-registered 2026-12-15, before the run)

The coordinator asked for a design that narrows downward and samples the seam base across the floor. `PitFit.FromTerrain(..., narrowDown: true)` takes the flooded hull at a level L as the **rim** (the existing pit at that level), then derives the floor by moving every rim edge inward by the stair's horizontal run from the crest to the floor: (n-1) cycles + wall run, with n = ceil((L - seam base) / bench height). The seam base is the **minimum** over the floor's vertices, pole and centre (so the whole seam is exposed; on the up-dip side this digs into the class below the seam), iterated (at most 6 rounds; a deeper base over the smaller floor adds benches, a shallower one keeps the bench count, whose crest then lies at or above the rim and costs nothing since the design is min(terrain, stair)); non-finite samples are ignored. The first level L (from the bottom) whose floor holds the machine (inscribed >= belt offset + 60 m) and whose rim fits the terrain (>= 90 %) is taken. The overall slope is whatever batter + berm give (about 30 m per 165 m cycle, 10 degrees); it is checked against the geotech limit once PR 2832 is merged, not tuned to it.

**Check:** same as F3', unchanged: stripping ratio of the whole design volume on the 12 km Hambach block, 25 m cells, 3 machines, within 3.1 to 9.3 against the public ~6.2; F1 (rim fit), F2 (window, no cap needed if the rim stays inside), F4, F5 must pass. Expected from geometry: the pit now narrows from the rim down, so the volume shrinks strongly against 973 Mm3, the ratio should fall; whether to 3.1 to 9.3 is open. Reported as is.

**Result of 5.1 (12 km block, as pre-registered).** First run, rim at +30 m: stripping ratio **6.43 m3/t, inside 3.1 to 9.3**, coal 223 Mt, overburden 1,435 Mm3, F1 90.3 %, F4 and F5 pass, but the fit's own note says the rim contour reaches the window edge (the flood at +30 m leaves the pit and leaks into the surrounding lowlands, and the hull overshoots), so this is **not a valid pass**: the rim is not the pit's rim. With the check added that a rim reaching the window edge is not accepted (levels above it are worse), **no level gives a floor that holds the machine**: the existing pit's own rim is too small for a stair of 12 benches at 165 m per cycle. Cause (understood): the stair's berm is the working berm derived from the machine (about 130 m), so the overall slope is about 10 degrees on every side; a final pit has working berms only on the working side and narrow berms elsewhere, and the real overall slope is steeper. Next step, not done: a non-working-side berm (minimum geotech berm) for the narrowing design, checked against the geotech overall slope limit once PR 2832 is merged. The number 6.43 must not be quoted as a pass.

### 5.2 Final-wall berm from the stability solver (pre-registered 2026-12-15, before the run)

The working berm (about 130 m) is a machine need on the working side; a final wall needs only what holds the overall slope. `PitDesignParameters.FinalWall` skips the working-berm minimum (the ramp width stays the lower bound). `PitSlopeSizing.MinBerm` bisects the berm between the ramp width (48 m) and the working berm and returns the smallest value whose critical **Simplified Bishop 3D** factor of safety (`SlopeStability3D.EvaluateColumns3D`, the demo's solver, layer strengths of the demo's layer table, 24 x 24 columns) is at least the target.

- **Target Fs = 1.25.** Source: the demo's own `SlopeStability3D.PartialSafetyFactor(Permanent_BS_P)`, the DIN 1054 / EC7 GEO-3 factor for the permanent situation, which the demo uses for its utilization mu = 1.25 / Fs. Why not 1.3 or 1.5: 1.5 is a long-term civil-works value for high consequence; open-pit overall slopes are commonly designed at 1.2 to 1.3. The value is a demo convention, not a regulatory statement; output stays non-certified.
- **Slip family:** nine ellipsoids per berm candidate, the lowest point 10 % of the wall height below the toe, horizontal half-axes 0.75, 1.0, 1.5 times the wall height and vertical half-axis 0.6, 0.8, 1.0 times the wall height, centred over the middle of the wall run; the minimum over the family counts. One azimuth, one wall point (the wall is the straight wall of a large circular floor; the strengths are those of the layer table at the pit centre).
- **Pore pressure:** ratio ru = 0.25 of the overburden stress (dewatered pit; assumption, not a groundwater solution). Reported sensitivity only, not used for the pass: ru 0 and 0.4.
- **Then:** the narrowing design of 5.1 with that berm on the 12 km Hambach block, and the same check as before: stripping ratio within 3.1 to 9.3 (public ~6.2), F1 (rim fit), F2 (rim inside the window), F4, F5 pass. Nothing is tuned after the run.
- **Possible outcomes named in advance:** (a) the berm at the working width already fails Fs 1.25: then no narrowing exists, the walls need a flatter batter, reported as the result; (b) the berm comes out near the ramp width and the narrowing design is feasible; (c) feasible but ratio outside the band: reported as failed with the cause.

**Result of 5.2 (12 km Hambach block, layer table of the demo, pit centre, floor at the seam base -324.6 m).**
- **Stability does not bind.** Critical Bishop Fs (ru 0.25, wall 390 m): 2.67 at a 90 m berm and 3.38 at 130 m; at ru 0.4 still 2.12 and 2.70; against the target 1.25. At a 48 m or 60 m berm there is no Fs, because the design itself is refused: the radial slope belts would be steeper than the 16 degree belt limit (30 m per 38 m wall run + berm needs a berm of at least 66.2 m). So `MinBerm` returns **66.2 m (the belt grade limit, Fs 2.26)**, not a geotech value. The solver says the wall would stand much steeper than the belts allow; the belt rule, not the geotech, sets the final-wall berm in this design (slope belts on final berms are not needed in reality; not changed here).
- **Narrowing design with the 66 m berm:** the first level with a feasible floor is the rim at -234.9 m (inside the existing pit), floor at -330.0 m, 4 benches, inscribed radius 193 m, cycle 105 m. Volume 27.5 Mm3, coal 27.7 Mt, overburden 6.2 Mm3: **stripping ratio 0.22 m3/t, outside 3.1 to 9.3: F3 fails.** F4 passes (4e-15).
- **Cause (understood):** this is a deepening of the existing pit inside its own rim; the overburden above is already removed by the real mine, so the ratio of what remains is far below the life-of-mine ~6.2. The public figure is the wrong yardstick for a deepening design; the pre-registered check stays failed, not redefined. A life-of-mine ratio needs the pre-mining surface (not in the DGM) or a different reference. No valid F3 for any design so far.
- **Review corrections (independent review of PR 2865):** (1) the Fs values above are **upper bounds**: the nine ellipsoids are deep and sit at mid-run, with no toe, inter-ramp or single-bench surfaces; an infinite-slope estimate at the 16 degree overall slope gives about 1.65 (sand, ru 0.25), a single 38 degree bench face about 0.82 in wet sand (ru 0.25; the review's infinite-slope estimate of 0.55 was cruder; dry 1.17), so bench-scale stability (a function of the batter, not the berm) is **not checked**; "stands much steeper than the belts allow" was not computed (below 66 m there is no Fs, only the refusal). What holds: at the belt-limited berm the overall slope is stable by the estimate (>1.25), so the berm is set by the belt rule. (2) A `FinalWall` design keeps the belt offset (120.8 m) and stand-off (89.8 m) of the working berm, so on a 66 m berm its belt rings and stand lines lie on the wrong benches although `Valid` is true: **belts and stand lines of a final-wall design are not meaningful**; the volumes and F3 do not use them. (3) The numbers cannot be reproduced from the PR (scratch probe in the project spikes folder). (4) No test pins the minimum over the nine surfaces (hand mutant maximum survives).
- **Weakest points:** ru 0.25 is an assumption, not a groundwater solution; one wall point on a circular floor; the family of nine ellipsoids may miss a critical weak seam surface (clay parting); layer table strengths of the demo, not Hambach data; the 66 m rests on the 16 degree belt rule.

### 5.3 Life-of-mine reference for F3 (pre-registered 2026-12-15, before any code or run)

F3 compares a stripping ratio with the public ~6.2, which is a life-of-mine figure (overburden from the original surface per tonne of coal). Every design so far was cut from the present DGM, in which the real mine has already removed most of the overburden. This section defines the reference that the check needs.

**Scope.** Original surface = a plane fitted to the terrain of an annulus around the pit (outside the pit and the dumps), the pit region = the cells connected to the deepest cell that lie more than 30 m below that plane (iterated three times), its convex hull = the rim at the original surface. The design = the narrowing design of 5.1 from that rim (floor inset by the stair's run, floor at the seam base, final-wall berm of 5.2), cut from the **plane**, not from the DGM. The block model, classes and schedule are the same; the ratio = overburden bank m3 per tonne of coal of the whole design volume.

**Check.** Ratio within 3.1 to 9.3 (public ~6.2 within a factor of 2). F4, F5 as before; F1 = share of hull cells that are below the plane by more than 30 m (>= 70 %, else the hull overshoots the pit). Nothing is tuned after the run.

**Kill rules (stopped means not a verdict on the design).** K1: rms of the plane fit over the annulus > 25 m, or the plane tilts by more than 5 degrees: the original surface is not reconstructible; report "stopped, cause not understood". K2: the floor does not hold the machine (inscribed < belt offset + 60 m) at the 66 m berm: report that the existing pit's outline cannot carry this stair, with the numbers. **Canary:** a synthetic bowl cut into a tilted plane must give the plane back within 1 m and the pit hull within one cell (unit test); the run logs the commit.

**What a pass would and would not mean.** The seam table is the demo's single assumed seam (about 61 m of coal) where the real pit mines several; the ratio depends directly on that thickness. A pass is a plausibility check of the geometry, not a validation of the seam model; a fail would be as likely caused by the seam table as by the design. Spoil dumps (Sophienhoehe) on the rim bias the plane; the fit is trimmed (the highest and lowest 20 % of the annulus samples are dropped).

**Result of 5.3 (22 km Hambach block, 484 tiles, demo loader; the 12 km run was stopped by K1: the pit lies 4.6 km east of its centre, so the fit ring was cut by the window edge, tilt 9.7 degrees, cause understood, not a verdict).**
- **Reconstruction:** plane rms 2.9 m, tilt 0.26 degrees, 125,426 ring samples (K1 passes); pit region 54,998 cells (34 km2), hull fit 89.1 % (>= 70 %); rim level +93.4 m. Canary (synthetic bowl in a tilted plane, unit test) passes.
- **Design:** the floor holds the machine at the 66.3 m final-wall berm (K2 passes): 17 benches, seam base over the floor -392.1 m, floor inscribed radius 1,085 m, cycle 105 m. Volume 9,918 Mm3, coal 928 Mt, overburden 9,204 Mm3. F4 5e-15, F5 shift 0.
- **F3 life-of-mine stripping ratio: 9.92 m3/t against the pre-registered 3.1 to 9.3: outside by 7 %, so F3 fails.** Not tuned. The miss is small against a factor-of-two band and is of the size the demo's seam table alone could explain (one assumed 61 m coal seam, where the real pit mines several; coal 928 Mt vs several Gt of real reserve is the same message), so this is a plausibility result, not evidence for or against the design. The cause is not isolated (no run with a different seam thickness was made, which would redefine the check).
- **Review corrections (independent review of the 5.3 delta):** the reconstruction now refuses a pit whose fit ring is cut by the window edge (not all 12 sectors sampled), a region that reaches the window edge, and a window without a pit (deepest cell not more than 30 m below the plane); `Rms` is over the kept 60 % of the ring, so it cannot show dump bias (trimming removes the dump samples); `HullFitShare` is the pit-region cells over the hull's area in cells (not hull cells below the plane); the plane iteration runs up to 4 rounds (pre-registered as three); the 22 km window was chosen after the 12 km stop (the window was not pre-registered); the run used commit 347718fb9 and the probe (scratch, project spikes folder) is not in the PR. The bench check is off in `CriticalFs` (overall stability only).
- **Weakest points:** original surface = one plane (the real Ville plateau has relief of tens of metres); the pit region is the convex hull, which overshoots a non-convex pit (F1 89 %); the dumps on the rim bias the ring (trimmed fit, rms 2.9 m suggests small); one seam model; whole-pit uniform stair at the final-wall berm (no working benches, no ramps on the narrow berm checked); bench-scale stability is available as an option but was not switched on in this run (the 38 degree face fails it in wet sand).

**Bench-face check on by default (2026-12-15, on the coordinator's request after Harmen's standing rule that physically impossible states are never allowed).** `PitDesign` now always checks every bench face (planar Culmann failure through the toe, pore ratio 0.25, Fs >= 1.25) and refuses an unstable face as an Issue. Without site layers the check uses the least favourable in-situ class of the demo's table (0 to 3), and the default batter is 26 degrees (sand, wet: Fs 1.36); the former 38 degrees (Fs 0.82) is refused by default. For a site the batter is derived per material with `PitSlopeSizing.MaxStableBatter` from its layers. The demo's excavator batter (`MiningOptions.BatterDeg`, 38 to 55 degrees) is a separate code path and not changed here. Faces on dump or fill (class 4: c 6 kPa, phi 27) are not covered by the in-situ default (Fs 1.249 at 26 degrees): `PitSlopeSizing.DumpBenchFs` and `DumpFaceDeg` give their own check and stable angle (25.5 degrees for 30 m, wet, Fs 1.25). `CriticalFs` uses the same check, so a berm with an unstable face has no Fs.

**Rerun of 5.3 with the check on (22 km block, layers at the pit centre).** Max stable batter over all 16 benches: 36 degrees dry, **27 degrees at ru 0.25** (derived and used). `MinBerm` at 27 degrees: 48.0 m (the ramp width; belts do not bind any more, stability Fs 2.30). Design: 17 benches, floor -390.5 m, cycle 107 m, floor inscribed 1,030 m, 9,599 Mm3 volume, coal 875 Mt, overburden 8,926 Mm3. F4 1e-15, F5 shift 0. **F3 life-of-mine stripping ratio 10.20 m3/t against 3.1 to 9.3: outside by 10 %, so F3 stays a recorded fail** (before the check 9.92). The flatter batter widens the pit and adds overburden; nothing was tuned to reach the band.

## 6. Hand-off to the machines

`PitPlanAdapter.ToOptimizationResult` turns the schedule's first block per machine into an `OptimizationResult` that `AutoMineCoordinator.StartOptimized` takes unchanged (no edit of the coordinator, which package 1 still changes). The design refuses a bench height above the wheel's reach and above `ExcavatorSpec.MaxBench`; the wall batter is below 80 deg, so the design surface has no overhang (the no-undercut invariant I3 of `MINE_DIGITAL_TWIN.md` is enforced in the dig operation by package 1, not here).

## 7. Weakest points

1. **Generic, not Rhenish.** Equal benches, one batter and one berm width all around, a convex floor, no non-working end slopes (real pits are steeper where nothing is mined), no sources for berm width or working slope (see `MINE_DIGITAL_TWIN.md` section 5). The pit is plausible, not true.
2. **Ramps are final-design haul routes.** Their construction time is not sequenced; blocks in the ramp footprint are only ordered last of their lower bands. Ramp batters are not booked.
3. **Slope belts** run straight across the wall: the trench or embankment under them is not an earthwork item, and belt shifting is not modelled.
4. **Greedy dispatch** is a plausible order, not an optimum (no MILP, no blending target, no swing between benches), and relocation time between benches is zero.
5. **Raster.** Volumes come from a cell grid (10 to 40 m) sampled at cell centres; the oracle agrees to 1 %, the Hambach-scale case was only run on a flat store.
6. **Quality** is the synthetic seam model (borehole interpolation), sampled at the middle of each coal interval; not a resource estimate. The adapter `PitGeology.CoalFromBlockModel` is not covered by a test that builds the tet block model.
7. (Stale since PR 2872: `StartOptimized` takes `ToBenchCandidate` output; see section 8.) The block model was not wired into `AutoMineCoordinator` before PR 2856: the design is used through the API only.

## 8. Auto mode from the bench stack on real Hambach terrain (2026-12-15)

**Pre-registered (before the runs).** H1: in `ExactBoolean` mode `WorldOverhangColumns()` is 0, fallback cuts 0 and every applied cut clean. H2: a `HeightGrid` control run of the same plan shows 0 exact cuts, so the probe can tell the modes apart (canary). H3: report the spreaders' heaps (rise, steepest slope) against `PitSlopeSizing.DumpFaceDeg`. Probe: `/mnt/project-files/spikes/pit-design/ZzPitAutoRealProbe.cs.txt`, log next to it.

**Set-up.** 12 km Hambach block (demo loader), `PitFit.FromTerrain` design (floor -279.9 m, 11 benches, valid), 25 m cells, 3 machines, first scheduled block per machine through `PitPlanAdapter`, 2 spreaders, 130,000 steps of 2 s (72 h). Two set-ups failed first and were not counted: a 6 km window cuts the pit (fit refused), and a plain ellipse stack on the real pit (19 benches from -270 m) puts the face lines 45 to 50 m below their bench toe, in air.

| | exact | height grid (control) |
|---|---|---|
| applied cuts | 152 exact, 0 fallback | 153 grid, 0 exact |
| refused | 1 (bench higher than the reach) | 0 |
| unreachable strips skipped | 164 | 164 |
| overhang columns | **0** | not measured (grid cannot overhang) |
| removed | 0.052 Mm3 | 0.052 Mm3 |
| spreader dumped (bank) | 38.4 thousand m3 | 38.6 thousand m3 |

H1 and H2 hold. The coordinator stops once its three blocks are done, so the run removes only 0.052 Mm3.

**Spreader heaps (H3).** Cells that rose: 305 (exact) / 315 (grid); maximum rise 3.7 m, 99th percentile 3.3 m; steepest slope among risen cells 16.6 deg (10 m sampling), below the 24 deg repose and far below the stable dump face at this height (`DumpFaceDeg`, 46 deg at 5 m). **No test of tall heaps:** the heaps are 4 m, not the 30 m and more where 24 deg stops being stable (about 40 m face).

**Weakest points.** Three blocks, one per machine, over 22 h of work; slope from 10 m samples is smoother than the real heap face; the grid control matches the exact run in volume to the third digit, which shows the probe sees the plan, not that exact and grid dig the same ground.

**F3 (stripping ratio 10.2 against 3.1 to 9.3): cause.** The ratio is dominated by one assumed input, the seam thickness (66 m coal in the demo's layer table, anchored on the real pit floor). Estimate, not run (the layer table is constant): a thicker seam swaps overburden for coal at about 10 km2 of coal area; V Mm3 more coal gives ratio (8,926 - V) / (875 + 1.3 V). The band's upper edge (9.3) is reached at +6 m of seam, 6.2 at +about 38 m (published: about 70 m, up to 100 m). So the miss is inside the uncertainty of an assumed input; F3 stays a recorded fail, and it cannot tell a model defect from the input. Batter and berm do not explain it (38 deg: 9.92, 27 deg: 10.20). The reference 6.2 m3/t is, per the review report, the public figure; whether it is a current annual or a life-of-mine value is not verified (search found no figure), and a life-of-mine mean would be expected below the current annual value. Next step if wanted: a seam-thickness sweep once the seam table of PR 2832 is a parameter.
