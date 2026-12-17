# Lignite mine demo: pit and bench design from offsets

Status: first step (2026-12-16), issue 2962 (pre-registration). Code: `demos/LigniteDesktop/PitOffsetDesign.cs`; tests: `PitOffsetDesignTests` (procedural, in CI) and `PitOffsetRealDataTests` (real Hambach DGM1, only with `G3_REAL_TERRAIN=1`; stress cases only with `G3_PIT_STRESS=1`). The demo is a real-use test of `MeshMiteredOffset` and `MeshOffset`. **All outputs are non-certified design aids.**

## 1. What is built

- **Pit solid.** `PitSolids.VoidSolid(design)` turns a `PitDesign` into the closed air volume above the stair: floor, one ring of the floor outline per corner of the bench profile, the rim wall and a flat roof. The rings are exact mitered offsets of the floor polygon, so every wall and berm facet is a planar trapezoid and every bench edge is sharp.
- **Crest envelope.** `PitSafetyZones.Envelope(solid, s)` is `MeshMiteredOffset` Outward by the set-back `s`: every face moves out by `s`, edges and corners stay sharp. The result is checked with `MeshRobustRepair.NotCleanReason`, never trusted by status alone.
- **Buffer zones.** `PitSafetyZones.Buffer(zone, b)` is `MeshOffset` Outward of a protected area (a prism over a real OSM footprint, `PitSolids.ExtrudeFootprint`), accepted only if the distance band is certified and the result is free of self-intersections.
- **Separation.** `OverlapVolume` is an exact boolean intersection (0 = clear). `SampledMinDistance` is an independent cross-check from vertices and edge midpoints to the other surface.
- **Real frame.** Every builder takes an origin, so the offsets run in UTM 32N coordinates (easting 3xx km, northing 56xx km), where the frame problems of the library show up. `OsmFootprints` reads Overpass JSON into the store's local metres.
- **Terrain block.** `PitSolids.TerrainBlock` closes a DGM window into a solid, for the offsets of nearly flat real terrain.

## 2. Pre-registered checks (issue 2962, fixed before the first measurement)

| Id | Check | Tolerance |
|---|---|---|
| H1 | every envelope is Success, clean, passes `MiteredOffsetOracle.CheckSampledContainment` and keeps every sampled point at least `s` from the input | 1e-4 `s` |
| H2 | status and volume agree over `Similarity.All()` and between the local frame and the real UTM frame | 1e-9 relative, 2^k exact |
| H3 | every buffer is Success, band certified, self-intersection free, within 20 s | 20 s |
| H4 | exact boolean and sampled distance agree, also 1 mm either side of the limit | exact |
| Canary | a box with the known mitered volume (a+2d)(b+2d)(c+2d), at UTM coordinates; the run is invalid if it is wrong | 1e-9 |

A failure (refusal, frame flip, uncertified band, more than 20 s) is a library defect with its own issue and a procedural repro; the demo then falls back to the analytic signed distance of `PitFloor`.

## 3. Results

Everything below the procedural paragraph is a **manual measurement** (the tests are reported as skipped in CI without `G3_REAL_TERRAIN=1` / `G3_PIT_STRESS=1`; the OSM export stays out of the repository, (c) OpenStreetMap contributors, ODbL).

**Procedural (CI).** All of H1 to H4 and the canaries pass, the refusal paths (open mesh, piece budget, grid limit, too tight band, no safe rounding) report `Ok = false` with their status, the pit solid matches an independent integral of the stair to 1e-6, the mitered box canary is exact to 1e-9 at UTM coordinates, the zone 1 mm inside the envelope overlaps (volume 3.2e-4 m3) and 1 mm outside does not.

**Real Hambach, fitted pit** (12 km DGM1 through the demo loader, `PitFit` with the seam base: floor -279.9 m, 11 benches, 13 floor vertices, 620 input triangles). Envelopes of 5, 20 and 50 m are Success and clean in the local and in the UTM frame, with the same volume to 1e-9 and no frame flip (the triangle count differs by up to 12, for example 722 against 710, the known frame-dependent triangulation). Time 0.4 to 1.5 s.

**Stress on the procedural pit.** 48, 96 and 192 floor vertices with 11 benches (4600 to 9200 input triangles): all Success, 1.6, 3.2 and 7.5 s for a 20 m envelope, no frame flip. Triangle order (6 permutations), rotation (3), Outward 1, 5, 20, 50 m and Inward 1, 5, 20 m: 252 of 252 calls Success and clean, volume identical to the bit across the orders. The rings of a design are too regular to expose the order dependence of #2363.

**Settlements and motorway** (OSM export of the surroundings, 1242 ways read; the 12 residential areas and 12 motorway ways nearest to the pit, buffers 100, 300, 500 m and 50, 100 m: 62 offsets). 61 are Success and certified; the exact boolean and the sampled distance agree on every pair. Seven residential areas lie 3 to 142 m from the fitted pit (the design reaches the real rim next to them), so every buffer of them violates the 50 m envelope; the other five (925 to 1535 m) and all motorway ways (2.6 km and more) are clear. **One uncertified band:** residential way 285958948 (207 vertices, about 1.9 x 1.7 km) at 100 m: 2 triangles, deviation 12.71 against the tolerance 12.5 (half a cell); the same in the local frame and for any height of the zone, certified at 50 and 150 m and with a finer cell (`RelativeCellSize` 0.2). Four procedural stars of the same size did not reproduce it. Posted on #2623, a test case for its `RefineUncertified` option. Motorway buffers are dense: 172,436 triangles in 3.8 s at 50 m for an 80-vertex way.

**Buffers (first run).** Ten real OSM footprints of the window (quarries, landfills; all 1 to 6 km from the pit) at 100 and 300 m: 20 of 20 Success, band certified (deviation 12.5 and 37.5 m, an eighth of the buffer), 0.02 to 0.8 s, all clear of the 50 m envelope, which the sampled distance confirms. The Euclidean buffer of the whole real pit is Success and certified but dense: 723,380 triangles in 11 to 13 s at 50 m, 195,388 in 2.5 s at 100 m, 28,828 in 0.3 s at 300 m.

## 4. Library findings

**F1 (issue #2979): nearly flat terrain blocks.** An Outward mitered offset by 2 m of a closed terrain block (25 m cells) takes 1.1 s at 432 input triangles, 8 s at 1440, 8 to 13 s at 3024, 15 to 17 s at 5184 and is **refused after 26 s at 7920 and 44 s at 11,232** (`RoundingNotClean`, 1 to 6 degenerate triangles). A smooth swell without noise fails the same way, in the local and in the UTM frame; at 20 m it succeeds (23 s). Real Hambach rim and plateau blocks of 5184 triangles take 15 to 19 s. Stage census at 3024 triangles: exact boolean about 6 s, repair and simplification the rest, output 4 to 6 times the input before simplification.

**F2: not a defect, a cost.** The Euclidean buffer of a 5 km pit at a quarter-distance cell is dense (section 3); `MaxStoredNodes` was not reached.

## 5. Weakest points and untested assumptions

1. **The faceted design is not the analytic design.** Mitered rings have sharp plan corners where `PitFloor.SignedDistance` rounds them, so volumes are compared with the faceted solid only.
2. **The decision boundary is only tested on synthetic zones.** The real settlements are either far inside the envelope or 900 m and more away, none within a band of the limit, and the band is an eighth of the buffer, so the real data cannot tell metres apart (4 synthetic cases do). The settlement and motorway areas are an OSM export of 2026-12-16 (c) OpenStreetMap contributors, ODbL, never committed; the first run used quarries and landfills only (Overpass was not reachable from the container).
3. **Regular rings hide the hard case.** The fitted pit and the stress pits passed every call; the failures came only from the terrain block, which is survey reconciliation more than pit design.
4. **Timings** are from a container with a few cores, single runs for most rows (the 3024-triangle block gave 8.4 and 13.2 s in two runs).
5. **F1's cause is understood only in part:** the signature (rounding leaves degenerate triangles) is that of #2363; why the repair fails on a smooth surface at this size is not known.
