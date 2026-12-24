# Lignite demo stress test: epochs, adversarial cuts, frame invariance

Pre-registration, hypotheses, kill rules and canaries: issue #3000 (and its dated comments). Code: `tests/geometry3Sharp.Tests/LigniteStress/`, `demos/LigniteDesktop/tools/epoch_rasters.py`. The demo's numbers are `NON-CERTIFIED`.

## 1. Epochs of the Hambach block (checked 2026-12-17)

Source: opengeodata.nrw.de (Geobasis NRW, dl-de/zero-2-0), tile metadata and a downloaded pit-rim tile.

| epoch | product | stand | resolution |
|---|---|---|---|
| E0 | DGM1 / DOM1, airborne laser | 2022-01-14 to 2022-03-02 | 1 m |
| E1 | nDOM50 + DGM1 (image matching) | image year 2023 | 0.5 m |
| E2 | bDOM50 (image matching, LAZ point grid) | 2025-03-05 to 2025-04-06 | 0.5 m |
| E-1 | Copernicus GLO-30 (radar) | 2011 to 2015 | 30 m |

E2 is 3.1 years after E0 in the same height datum (DHHN2016). E1 and E2 are surface models (machines, water, vegetation inside); E0 DOM equals DGM on 98.5 % of the rim tile. `epoch_rasters.py` writes them as 1 m rasters in the demo's tile layout; nothing is committed.

## 2. What the harness checks

- **Epoch dig** (`LigniteEpochDig`): cut = E0 minus target and fill = target minus E0 by `SurveyReconciliation` (two exact Booleans per chunk) against the prism reference (no Boolean) and an analytic canary; the dug state (exact intersection) is compared at random points with the piecewise linear minimum of both surfaces. It tests the Boolean and survey path on real near-coplanar geometry, not the machine model.
- **Cut fuzz** (`LigniteCutFuzz`, `LigniteCutOracle`): six classes of cuts through `DgmTileStore.Carve` (random, coplanar floors, grazing within 1e-9..1e-3 m, faces on chunk seams, degenerate sizes, huge). Oracles: region volume change equals the claimed exact volume, every chunk clean, seams equal bit for bit, no overhang column, refused cuts change nothing, booked vs exact volume, plus the independent difference of the reconciliation on a fresh world. Metamorphic: a repeated cut removes nothing; disjoint cuts commute bit for bit.
- **Frame invariance** (`WorldFrame`, `LignitePatchWorld`): the same procedural ground is stamped twice into one world (patch A, patch B = its image under a grid symmetry) and both are cut by the same list mapped through the frame.

## 3. Which frames exist

The demo's rules are in absolute metres (1 m grid, snaps of 1e-6 m, chunk seams at `16k + 0.5`, heights quantised to 15 bit), so only maps that send samples to samples and seams to seams are frames: translations by multiples of 16 m, transposition, rotation by 180 degrees, mirror and 90 degree rotation (these two flip the diagonal of every cell split). Scales by 2^k and vertical shifts that are no multiple of the height quantum are not symmetries of the demo. Non-multiples of 16 m move the seams (T4).

| frame | result (procedural patch, 9 cuts per patch pair) |
|---|---|
| translation in one binade (T1b) | all chunk vertices and triangles bit-identical |
| translation across a binade | triangles equal, vertices within 1e-9 m (not bit-identical: nearest doubles of the same exact points) |
| transposition, rotation by 180 degrees | same solid: top surface within 3e-13 m, volumes within 1e-8 m3 (6e-7 worst case); not the same mesh: 2 triangles differ in 3 of 12 cuts, and the vertices along a straight coplanar edge sit elsewhere |
| mirror, rotation by 90 degrees | removed volume differs by at most the volume between the two cell splits of the base data (0.09 m3 per cut here, bound holds) |
| non-multiple translation (T4) | removed volumes equal to 1e-7 m3, decisions equal |

The whole simulation is not covariant under any of these: machine start places are fractions of the canvas (`0.28 * W`), the geology reference horizon is the canvas centre (`DgmTileStore.LocalHorizonZRef`), and clamps use `WidthMetres`. A whole-simulation invariance test needs a frame-covariant setup first; it is not built here.

## 4. Findings so far (procedural harness validation)

- A cutter face on or within about 1e-6 m of a chunk seam plane makes the exact path fall back to the grid (seam mismatch on up to six planes, or crossings the rounding repair cannot remove) in about a quarter to a third of seam-class cuts; with the face exactly on the plane every such cut falls back. Issue filed (see #3000). `Finding_CutterFaceOnSeamPlane_FallsBackToTheGrid` characterises it.
- Survey noise band (fixed 2026-12-17 from published specs, before the verdict run): 95 % half-width 0.7 m for E2 - E0. Sources: AdV product standard for DOM (ALS: up to 10 cm + 5 % (flat) / 20 % (steep) of the raster width, 95 % level; image matching: 2 to 3 times the ground sampling distance) and the Bildflug NRW 2025 GSD of 10 or 20 cm. Steep ALS 0.30 m and image matching 3 x 0.20 m = 0.60 m combine in quadrature to 0.67 m, rounded up to 0.7 m. Which GSD feeds bDOM50 is not stated on the product page (weak point; 0.7 m is the conservative end). The run reports the share within the band; it is not asserted.
- Noise floor of exact volumes, measured: 1e-8 to 1.1e-6 m3 per cut (vertex rounding times the area of a chunk set); the harness tolerance is 1e-5 m3.

## 5. Running

```
dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --filter "FullyQualifiedName~Lignite" 
G3_FUZZ_CUTS=200 G3_FUZZ_SEED=1 dotnet test ... --filter "FullyQualifiedName~LigniteCutFuzzTests"
python3 demos/LigniteDesktop/tools/epoch_rasters.py --out DIR --east0 321 --north0 5639 --km 6
G3_REAL_TERRAIN=1 G3_EPOCH_DIR=DIR dotnet test ... --filter "FullyQualifiedName~Real_Hambach_EpochDig"
```

## Whole-simulation frame test (part 3), 2026-12-17

The demo is made frame-covariant for geology by `DgmTileStore.GeologyAnchorX/Y` (the world point of the tilted, faulted reference horizon; NaN = the canvas centre as before). `LigniteWholeSimTests` runs the coordinator on the same procedural pit laid out at two places of equal 3 km canvases, shifted by multiples of the 80 m planning lattice, with the geology anchored to the pit.

What must hold, and what is only claimed approximately:
- Geology (reference horizon, seam roof and base) at corresponding world points: equal to 1e-9 m (probe, runs in the normal tier).
- Cut count, delivered coal and overburden, total excavated volume: equal. The cut list agrees with the shift removed to 2.7 mm in position and 3e-5 in angle and level (the coordinator plans in float32 `Vector2`, so bit identity is not claimed and not expected; 1500 steps = 50 min simulated, 840 cuts, no cut beyond 1 cm).
- Not claimed: mirror, rotation, 2^k scaling and shifts that are not a lattice multiple (the pit mask resolution depends on the canvas size, the planner lattices on the canvas origin, heights are quantised).
- Canaries: an unanchored geology is seen by the probe (differences of tens of metres); an 80 m error in the shift is seen by the cut comparison.
- Not covered: 24 h (the run is the check and costs about 12 s per 150 steps; the Nightly tier takes `G3_WHOLESIM_STEPS`), real terrain, the pit design on real data. Delivered coal and overburden are still 0 at 150 steps, so material equality is only meaningful with a longer horizon.

### Correction and real-terrain test (2026-12-17, evening)

The procedural shifted-pit test above compares **air cuts**: on a synthetic pit the planner digs almost nothing (4,872 cuts remove 0.014 m3 in total; only a 1 km canvas with the pit at its centre digs, and a shift there changes whether it digs because the scan margin truncates the pit). Its "equal cuts" result stays as a check of the cut and geology plumbing, not of the planner. The claim "the whole simulation is frame-covariant" is withdrawn for procedural pits.

`LigniteWholeSimRealTests` (Nightly, real Hambach DGM1, `G3_REAL_TERRAIN=1`) lays the same 10 km data out on a 10 km canvas (A) and on a 13 km canvas shifted by (ox, oy) (B), with the same reference level (`DgmTileStore.SetZRef`), the geology anchored (`GeologyAnchorX/Y`) and the planner lattices started at the same world point (`PlanningOriginX/Y`), then runs the coordinator for one hour (UI setup of the record benchmark: 3 excavators, 2 spreaders). Real material flows: 241 cuts and 18,573 m3 in the hour on A.
- Cause found for shifts that are not a multiple of 80 m (B mined **nothing** at (1000, 2000)): the pit mask cells and the 80 m / 120 m candidate scan lattices start at the canvas corner, so the planner sees different stands. Fix: `PlanningOriginX/Y` (NaN = the old behaviour; the Hambach record is unchanged: 241 cuts in 1 h, 639 cuts and 34,632 m3 in 2 h, as on master).
- Judgement (`Judge`): cuts are matched as a multiset with the shift removed (10 cm, 2e-3 rad, 1 cm in z). A cut without partner is allowed only if it is the last cut at its stand (one machine is a slewing step further when the hour ends; float32 travel time differs at larger coordinates), at most two per side, and the volume difference of the totals must be explained by them to 1e-3 of the total. The measured residual is 2.1e-4; the bound is calibrated on that run (post hoc, not derived), position matching is the sharper check. At (1040, 2080) and (1000, 2000): 240 of 241 cuts match, the unpartnered cut is one stand's last cut (478 m3), verdict equal.
- Canary: the same run with the geology anchor left behind is judged different (10/8 cuts without partner at the lattice shift; 241/0 at the off-lattice shift). Hand mutants: the shift run without `PlanningOrigin` (observed before the fix: 0 cuts), `LatticeStart` ignoring the origin (killed by `PlanningLattice_...`).
- Limits: shifts are tested for two offsets, equal data, 1 h; mirror and rotation are not covered (cell diagonals, the planner prefers directions); a 1 h run does not reach coal; the whole sim is float32, so only the cut multiset up to 1 cm is compared.

## Whole-sim frame invariance: what is still not invariant (2026-12-18, #3000)

Two frame-relative parts of the planner were found with the real-terrain shift test and fixed (both only when a planning origin / extent is set; defaults unchanged, Hambach 2 h record hashes equal master): the candidate scan and rim-pivot search reached into the padding of a larger canvas (`DgmTileStore.PlanningExtent*`), and the bench seed jitter of 1 mm (float32 canvas coordinates at 1e4 m) that `TraceContourLine` amplifies up to 1800x on a flat bench (a 1 mm seed move gave a 1.8 m move of the line end in the same frame). The seed is now snapped to a 0.25 m lattice in world coordinates in canvas-free mode (`AutoMineCoordinator.SnapToWorldLattice`). That removes the frame from the tracer's input; it does not make the tracer well-conditioned, and it fails when the jitter crosses a lattice boundary (about 0.4 % per coordinate).
Result on real Hambach terrain, 1 h, 79 cuts, unchanged judge: shifts (1040,2080), (1000,2000) and the registered unseen (2711,1873) are equal (residual 1.9e-4..4.6e-4); (2123,457) matches all 79 cuts but its volume residual is 1.28e-3 against the registered 1e-3, so it stays failed. The earlier runs at (3377,1291) and (4411,2975) were invalid set-ups (data shifted off the 13 km canvas) and count for nothing; the test now asserts that the shifted data fits. A ground-noise control on the same canvas shows the planner reacts to 1 mm of ground with up to 1 % overburden and to 1 cm with 10 unmatched cuts, so bit or centimetre equality of the whole simulation is not available with float32 coordinates.

## Seam cuts: the one-sided wall (#3003, 2026-12-17)

A cutter face exactly in a chunk seam plane leaves a one-sided wall: the chunk that is not cut keeps its wall, which now faces the void; the other chunk has none. The old seam comparison (equal vertex sets and area) called that a crack and the dig fell back to the grid. `ExactDigWorld.SeamsAgreeWorld` now accepts a non-equal pair iff (1) the smaller face's vertices all lie on the larger face and the larger has more area, and either (2a) neither side's wall changed in this cut (areas equal to those before the cut: the one-sided wall is inherited from an earlier cut that was judged then), or (2b) the larger side's wall has the area it had before the cut and (3) the cutter has a radial face in that plane, or (2c) the cut opened no new piece of a wall that was open before (below). "Equal area" is a relative 1e-9; (3) means the face lies in the plane to 1e-9 m and 1e-9 in the direction cosine, with the ground sampled every 2 mm. So the rule is exact up to these tolerances, not in the arithmetic sense. A cutter face up to 1e-6 m beside the plane is moved into it before the cut (next section), so it is judged by the same rule. The decision reads only the cut's own meshes and record, no state of earlier cuts. Accepted pairs are entered in the world only when the cut commits, and only the after-the-fact check of the oracle reads them (`SeamsAgreePostHoc`). `ExactDigWorld.AcceptOneSidedSeamWall` (an instance field, default on) switches it off.

Measured on the 144 seam-class cuts (exact / refused / seam mismatch / crossing pairs): 80 / 42 / 7 / 15 before, 93 / 42 / 9 / 0 after. In the replayed sequence 20 cuts become exact and 7 exact ones fall back; each of the 7 is exact when only that cut gets the fix. The 9 that were left have one cause: an earlier cut laid a wall open in the seam plane, and a later cut takes a part of that seam away from both chunks. If it takes the same area from both (7 cuts), or a part of the open wall itself (2 cuts), neither (2a) nor (2b) holds, although both walls lie correctly in each other.

Rule (2c) judges these: the two walls are compared as regions of the plane, before and after the cut. A pair with an open wall before the cut agrees if no wall grew, no wall is folded, the smaller wall lies in the larger one, and it is all that the larger one has of the smaller wall before the cut. So the only wall that is open after the cut was open before it. The tolerance is the rounding of the vertices (2 x 2^-52 x largest coordinate x length of the wall's border, 6e-10 m2 for the wall of 7,000 m2 below); the residuals measured are below 2e-12 m2. Result on the 144 cuts (these six seeds only): 102 / 42 / 0 / 0, and the surface of all 102 exact cuts is closed but for the walls that the cuts so far laid open (`LigniteSurfaceClosure` with the cutters of all cuts of the sequence). On 40 new seeds (960 cuts, review of PR 3408) 677 are exact instead of 561, and 19 (2 %) still go to the grid instead of 135: mostly the cut lays a new piece of wall open beside one that was open already, so (2b) and (2c) would have to hold for one part each. Refusing these is safe.

The 78 h Hambach record has such a cut too (seed 2, hour 47): one chunk's wall had a sliver of 12 micrometres x 1 mm that the neighbour's lacked, the cut hit the two borders 6.8 micrometres apart, and it fell back with "seam mismatch" (#2904).

In the 78 h Hambach record (17,327 cuts) no planned pivot is within 1 cm of a seam and all hashes are unchanged, so a cutter face beside a seam occurs only in the fuzz test so far. If the cut falls back, the grid is cut with the same moved pivot, which the record states.

`LigniteSurfaceClosure` cancels whole triangles of the larger wall. With a face in the plane a triangle of the larger wall can lie partly inside the smaller one, which gave false open edges (also before this fix, for the same cuts placed exactly in the plane). The check now takes the cutter of the cut that was just made. For a pair with such a triangle, both walls are taken away, and an edge that is left open is accepted only if it lies on that pair's part of the plane and in or on the cutter; the smaller wall must lie in the larger one by area, no wall may be folded, and both chunks must be closed. Outside the cutter, in every other pair and without a cutter, the two sides must still match edge for edge, so a displaced ground line and a T-junction are found as before.

## Seam closure checker fix (#3041, 2026-12-20)

The `56` unpaired edges on `CutClass.Seam` seed `20261001` `#0` (and `5..10` non-manifold edges on `#1, #5, #12, #18`) were false positives in `LigniteSurfaceClosure`, not T-junctions in `ExactDigWorld`:
- `ExactDigWorld.SeamsAgreeStrict` matched the exact plane `y == 576.5` (`20` triangles, `830.6458 m2` on both `(27,35)` and `(27,36)`).
- `LigniteSurfaceClosure.Wall` filtered with `Math.Abs(c - v) < 1e-6`, falsely deleting exposed cut-wall triangles sitting `9.31e-10 m` (`2^-30 m`) inside the neighbour chunk (`14` triangles / `35.4094 m2` on `(27,36)`, `18` / `110.8469 m2` on `(28,36)`), producing all `33..64` spurious open edges across the `6` affected `Seam 20261001` cuts (`#0, #5, #8, #10, #13, #18`).
- `LigniteSurfaceClosure.Check` welded vertices within `1e-6 m`, collapsing distinct seam-plane and `9.31e-10 m`-offset cut-wall vertices and producing all `5..10` spurious non-manifold edges.
- After matching exact plane equality and exact `Vector3d` welding, `8 / 8` non-skipped `Seam 20261001` cuts (`#0, #1, #5, #8, #10, #12, #13, #18`), both `Random` controls, and the pristine world close as a 2-manifold (`0` open, `0` non-manifold), while `Canary_MissingTriangle_IsDetectedAsOpen` verifies a removed triangle is still caught.

## Spreader Step 0 check (#3042, 2026-12-20)

- Fixed missing `DesignSurface.cs` and `CutToDesignPlanner.cs` links in `benchmarks/TerrainDigBenchmark/TerrainDigBenchmark.csproj` (required for `AutoMineCoordinator.cs` to build on this stack).
- Ran `TerrainDigBenchmark record --hours 24 --ui --trace --hourly --machines` (stopped at simulated hour `16` by a `600 s` wall timeout): `2,668` cuts, `143` refused, `0` fall-backs, `0` skipped strips; all three spreaders reported `0` `advances`, `0` `advance blocked`, `0` `refused (tip low 0)`, and `0` `shifts` (still at `40 m` of their `330–420 m` benches). `Absetzer_2`'s `9,414 s` stall (`dumps 798`, `buffer 401/400 m3`, hours `3–5`) resumed at `40.0 m` and placed `190,088 m3` loose by hour `16`, consistent with `MachineAvailability` downtime. Full `24 h` / `240 h` runs reaching bench-end advances are still needed before porting `#2898` items 1–6; `#2947` batched atlas draw stays parked.

