# Terrain basins: connected depressions, spill levels and volumes (design note, #2704)

Status: implemented 2026-12-14 as `gs.TerrainBasins` (`mesh_ops/TerrainBasins.cs`). The public class was approved (coordinator, under the owner's standing OK for new APIs, 2026-12-14). The pre-registered check of section 6 is `benchmarks/TerrainBasinsBench`; its real-data run on NRW tiles needs a runner workflow (separate PR).

## 1. Problem

`TerrainVolumeDifference` and `TerrainCellVolumes` give the volume between a terrain and another surface, for example a plane at level h. A plane cuts every depression below h, also those that a rim separates from the water. No query answers which depressions exist, at what level a depression overflows and into which neighbour, or what volume lies below a level in one connected basin. A concrete symptom: the mine demo's lifecycle evaluation (`MineLifecycleEvaluator`) counts every sampled cell below a threshold as pit, connected or not.

## 2. Prior art

- **Priority-flood depression filling** (Barnes, Lehman, Mulla 2014): one sweep from the boundary with a priority queue gives the filled surface and so every spill level. Fill-Spill-Merge (Barnes, Callaghan, Wickert 2021) adds the basin hierarchy and distributes inflow over it.
- **Join tree / merge tree of the sublevel sets** (Carr, Snoeyink, Axen 2003; persistence view: Edelsbrunner, Letscher, Zomorodian 2002): the same hierarchy from a union-find sweep over vertices sorted by height, O(n log n). The merge tree is the basin tree.
- **GIS pit filling** (Wang and Liu 2006, Planchon and Darboux 2002) are the same idea on a D8 raster; its diagonal-connectivity choice is an input artefact, which a TIN avoids.

## 3. Key fact: levels are input heights

On a piecewise-linear surface the critical points (minima, saddles) are at vertices. Hence every spill level and every merge level is the height of an input vertex, and which vertices are connected below a level h is decided by vertex heights alone. The tree needs comparisons only, no rounding, so it is bit-identical under translation and 2^k scaling. Ties are broken by vertex index (a symbolic perturbation) so that flats have one deterministic result.

## 4. Proposed query (sketch, not decided)

- Input: a `DMesh3` TIN with an up axis like the other terrain operations (`TerrainVolumeUpAxisTests`), or a `HeightGrid` triangulated with a stated diagonal rule. The TIN is the primary case; `TerrainGridTin` produces one from a DGM.
- Result `TerrainBasins`: a tree of basins. A leaf is a local minimum. A node has its spill vertex, spill level, the neighbour basin that the water enters, and the parent it merges into when both are full at the same level.
- Queries: `VolumeBelow(basin, level)` and `AreaBelow(basin, level)` for the connected region of the basin, `LevelForVolume(basin, volume)`, and for a level which basins are separate. A basin that reaches the TIN boundary is open and its spill level is its lowest boundary height.
- Not in scope: distributing a time-varying inflow over the tree (Fill-Spill-Merge's second half). The caller owns that; the tree gives it the numbers.

## 5. Arithmetic

- Connectivity, spill levels and merge order: exact (comparisons of input heights).
- Volume and area per level: the clipped-triangle sum in double, summed in a fixed order, so repeated runs are equal; the error is a relative bound that the tests measure against rational arithmetic, not a certificate. `LevelForVolume` inverts a monotone piecewise-cubic by bisection to a stated tolerance.
- Clipped volume of a triangle with plan area a and sorted corner heights z1 <= z2 <= z3 at level h, d1 = h-z1, d2 = h-z2: 0 for h <= z1; a*s*u*d1/3 with s = d1/(z2-z1), u = d1/(z3-z1) for h <= z2 (a small tetrahedron-like cap); for z2 < h < z3 the part below the plane is a quadrilateral, split into two triangles, giving a*(s*(d1+d2) + q*u*d1)/3 with s = d2/(z3-z2), q = (z3-h)/(z3-z2), u = d1/(z3-z1) (every term non-negative, so nothing cancels when z3 is far above h); for h >= z3 it is a*(d1+d2+(h-z3))/3.
- Cost: sort O(n log n), union-find near linear, memory one record per vertex plus the tree. Memory budget (owner 2026-12-15, #2704): `Compute` allocates at most 300 bytes per vertex on top of its input (plus a fixed 16 MB for small meshes); measured 250 to 274 bytes per vertex on 1M-vertex NRW tiles, `TerrainGridTin` meshes and a 4M-vertex grid. A test and the bench check it.

## 6. Pre-registered check (before any code is trusted)

- **Hypotheses:** (H1) the vertex set of each basin at 50 levels per basin equals a brute-force flood fill from its minimum; (H2) each spill level equals the level of the first merge with any other lake or outlet, computed by an independent flood over every prefix of the height order; (H3) volumes agree with rational arithmetic to 1e-9 relative; (H4) on the demo terrain the connected volume at the demo's lake level is smaller than the plane volume, and the difference is the unreachable depressions.
- **Flats (found by the first NRW run, 2026-12-14):** a connected set of equal-height vertices is one unit. Taken vertex by vertex (ties by vertex id), the lowest-id vertex of a rim shelf became a depth-0 leaf that the lake merged with at the shelf height, so `SpillLevel` was too low (0.01 m and 0.91 m on two real basins; repro: heights 10, 9, 5, 5, 0, 8, 10 between rims of 10 gave spill 5, the true spill is 10). Fixed by processing flats as units; a flat floor is now one leaf (`LeafCount` is lower than before on terrain with plateaus).
- **Kill rule:** any vertex-set or spill-level mismatch (a probe bug is excluded first: probe against the brute force on a bowl with a known volume curve, the canary, and a terraced case with known spill order); more than 2 s per 10^6 vertices on one core or more than the memory budget of section 5 (section 5); the effort stops as "stopped, cause not understood" until a profile explains it.
- **Memory rule history:** the first version said an absolute 500 MB; the owner changed it to 300 bytes per vertex on 2026-12-15 after the memory profile showed the library at 250 to 274 bytes per vertex, so an absolute cap was crossed only at about 2M vertices. The benchmark process peak (1.2 to 1.8 GB) is the oracle and GC slack, not the library.
- **Data:** procedural terraces and bowls for validation and the known-gain check; the verdict rests on real NRW DGM1 tiles (dl-de/zero-2-0) around the Hambach pit at 1 m, at least 9 tiles, plain and simplified with `TerrainGridTin` at epsilon 0.1 and 0.5 as the demo uses it, run on a GitHub runner that downloads the tiles (no terrain file is committed; the workflow itself needs the owner's OK). The log names the checked-out commit.
- **Blind counter-review:** a separate session gets only the data and the kill rule.

## 7. Open decisions and weakest points

- Owner: is a new public `TerrainBasins` class wanted, and is the TIN input first the right scope?
- Weakest point: the brute force and the minimax Dijkstra are my own references; a mistake shared by both would not show, which the blind counter-review and the known-volume bowl are meant to catch.
- Untested: behaviour at nodata holes (proposal: a hole is open boundary), and DGM tiles whose edge cuts a basin (the basin is open there; true water level depends on the neighbour tile).
