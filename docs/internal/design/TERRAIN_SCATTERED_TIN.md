# Scattered-point terrain TIN with guaranteed height error (`TerrainScatteredTIN`)

Status: **implemented as `gs.TerrainScatteredTIN`** (`mesh_ops/TerrainScatteredTIN.cs`, issues #2973 and #3844). Additive API only; existing terrain classes (`TerrainGreedyTIN`, `TerrainGridTin`, `TerrainDualContouring`) are unchanged.

## 1. Problem

In #2969 (`docs/internal/design/LIGNITE_POINT_CLOUD_SURFACE.md`), `TerrainGreedyTIN` and `TerrainGridTin` required a regular `HeightGrid` built by snapping scattered scan points to cell centres. On a 65° bench face, half a cell is ~1–2 m vertically, so those paths guaranteed `0.2 m` against the **snapped grid**, not the raw points — roughly twice the raw-point error of `TerrainDualContouring`.

## 2. Cheap check first: local-plane height fit at grid nodes

Before writing a new triangulator, we tested fitting each grid node height with a weighted least-squares local plane (`z = a + b dx + c dy`, weight `w = (1 - d^2 / R^2)^2`, `R = 1.5 * cell` and `2.0 * cell`) over nearby raw points, using the existing grid TIN classes:

- **Smooth rolling terrain (256 m / 2 m, 16,384 pts, noise 0.06 m):** local-plane fitting eliminated the slope bias (`mean+greedy(0.2)`: `10,655` tris, `p99 = 0.365 m` → `plane(1.5)+greedy(0.2)`: `1,583` tris, `p99 = 0.204 m`; `plane(1.5)+gridtin(0.2)`: `2,569` tris, `p99 = 0.186 m` vs `dualcontour(0.15)`: `3,806` tris, `p99 = 0.198 m`).
- **Benched pit (sharp 65° faces, crests and toes, noise 0.06 m):** the stopping rule fired against local-plane resampling — fitting a plane across a crest/toe rounds the crease regardless of `eps`:
  - 256 m / 4 m: `plane(1.5)+greedy(0.05)` `p99 = 2.136 m` vs `dualcontour(0.15)` `p99 = 1.520 m` (+40.5 % worse).
  - 500 m / 2 m: `plane(1.5)+gridtin(0.2)` `p99 = 1.017 m` (`max = 1.693 m`) vs `dualcontour(0.15)` `p99 = 0.694 m` (`max = 1.390 m`) (+46.5 % worse).
  - 1000 m / 1 m (1M pts): `plane(1.5)+greedy(0.05)` `p99 = 0.384 m` (`max = 1.167 m`) vs `dualcontour(0.15)` `p99 = 0.265 m` (`max = 0.812 m`) (+44.9 % worse).

Therefore the cheap check did **not** reach dual contouring's accuracy on sharp-featured terrain, and we proceeded with the direct scattered-point TIN.

## 3. Algorithm and guarantees

`gs.TerrainScatteredTIN` operates directly on the raw `(x, y, z)` input points with no grid snapping:

1. **Filtering and deterministic deduplication.** Non-finite points and coordinates exceeding `DelaunayMesh2.CoordinateLimit` are skipped and counted (`SkippedNonFiniteCount`). Signed zeros `-0.0` in `x, y` are normalized to `+0.0`. Finite points are sorted lexicographically by `(x, y, inputIndex)` and grouped on exact `(x, y)` equality. Exact `(x, y)` duplicates are collapsed deterministically according to `DuplicateHeightMode` (`Mean` default, `First`, `Min`, `Max`); `DuplicateCount` and `MaxDuplicateSpread` are always reported.
2. **Exact convex-hull seed.** Andrew's monotone chain using `ExactPredicates.Orient2d` computes the strict CCW convex-hull corners (dropping collinear hull points; they remain assignable to hull edges and split them via `DelaunayKernel2.SplitEdge` if their vertical error exceeds `MaxError`).
3. **Exact 2D Delaunay refinement with Hilbert locality.** After computing the convex hull, unique points (`un >= 256`) are renumbered along a `2^k`-scale-invariant 16-bit-per-axis Hilbert curve derived from their bounding box (ties broken by pre-Hilbert lexicographic rank `uOrigRank` so results match the pre-Hilbert order; the output is always deterministic for the same input and matches the earlier lazy-heap implementation except at ties in large fans with `> 64` dirty triangles). The hull corners seed `DelaunayKernel2`. Unassigned points are stored in per-triangle singly linked lists inside packed `TriSlot` records. An indexed binary max-heap tracks the worst vertical error per triangle (zero stale entries). Large dirty cavities (`nd > 64`) use an exact `O(log deg)` CCW star-fan locator around the newly inserted vertex.
4. **Guaranteed error check.** Double-precision plane evaluation is guarded by a conservative Higham rounding margin, a subnormal-safe floor (`1e-290`), and `ProdUnderflow` guards on both numerator products (`zb * cay`, ...) and gradient products (`gx = (n1 - n2) * invDet`, `gy = (n3 - n4) * invDet`, catching extreme large-XY/tiny-Z scaling such as `xy = 2^215, z = 2^-900`). Whenever a point's error interval straddles `MaxError`, a product underflows, or a triangle determinant is ill-conditioned or subnormal, `|z_TIN(x, y) - z| > MaxError` is decided **exactly** using arbitrary-precision `BigInteger` arithmetic. `AchievedError` is a conservative upper bound over all unique representative points (including `RoundingMargin`); `RawAchievedError` adds the duplicate half-spread per point (with rounding slack). `RawMaxErrorMet` is `true` on duplicate-free clouds whenever `MaxErrorMet` is `true`, and checks exact `zMin`/`zMax` bounds only on points that have exact `(x, y)` duplicates with different heights.
5. **Invariances and determinism.** Lexicographic sorting, sorted `Mean` summation anchored at `zMin`, exact predicates, bounding-box Hilbert renumbering with `uOrigRank` tie-breaking, zero hash-order dependence, and exponent-only scaling of the error bounds make the result deterministic, independent of input ordering (except `DuplicateHeightMode.First`, which selects the first input height by definition), and **bit-identical** under exact `2^k` scaling of `(x, y, z, MaxError)`.
6. **Vertex cap, cancellation, and bulk mesh output.** `MaxVertices` stops refinement cleanly with `TerrainScatteredTINStatus.VertexLimitReached` and `MaxErrorMet = RawMaxErrorMet = false` (strict convex-hull corners are always retained to preserve coverage; if the hull alone already meets `MaxError`, `Status` is `Ok`). `CancelF` stops cleanly (polled by work done in inner loops, including hull construction, Hilbert renumbering, phases 5–7, and redistribution) with `TerrainScatteredTINStatus.Cancelled` and `Result = null`. The final `DMesh3` is built via `DMesh3.FromEdgeStructure` (exact same vertex/triangle/edge numbering as `AppendVertex`/`AppendTriangle`, normals discarded). `Message` reports duplicate-height raw-bound failures (never on duplicate-free clouds) and non-zero `SkippedNonFiniteCount`.

## 4. API summary (additive)

```csharp
var tin = new TerrainScatteredTIN(points) {
    MaxError = 0.2,
    MaxVertices = int.MaxValue,
    DuplicateMode = DuplicateHeightMode.Mean,
    CancelF = () => false
};
bool ok = tin.Compute();
// Outputs: Status, Message, Result (DMesh3), AchievedError, RawAchievedError,
//          RoundingMargin, MaxErrorMet, RawMaxErrorMet, SkippedNonFiniteCount,
//          DuplicateCount, MaxDuplicateSpread, HullVertexCount, InsertedInteriorCount
```

Compiled example: [TerrainScatteredTINExample.cs](../../examples/TerrainScatteredTINExample.cs).

## 5. Breaklines, outline and holes (#3844)

`mesh_ops/TerrainScatteredTIN.Breaklines.cs` adds surveyed lines that become edges, a closed outline and closed holes. Without them the output is bit-identical to a run of the engine without this part. No step moves a line, a ring or a point: what does not fit is reported.

**Construction**

1. *Plan.* All line and ring segments (and the hull, when there are rings) go through `ConstrainedDelaunayMesh2` in a sorted order. It cuts crossings, T-junctions and overlaps. Its pieces are edges of one valid triangulation, so two of them share at most an end point. Four extra corners outside give a single straight line a triangulation too.
2. *Heights.* A surveyed vertex keeps its height; several at one place give the middle. A crossing without a surveyed vertex gets the middle of the lowest and highest interpolated height. More than `MaxError` between any two of them ends the run with `ContradictingLines` and all such places. The comparison allows for the mesher's tolerance (2^-41 of the largest coordinate) on a sloping line.
3. *Lines, then points.* The hull corners of points and lines and the line vertices seed the kernel. All pieces are recovered as fixed edges (`Refinement.FixSegment`) before any other point is inserted, then the refinement runs as without lines. A point exactly on a piece or at a line vertex is not inserted; if it is over the bound it is a conflict.
4. *Rings last.* A ring vertex takes the height of the line or scan point it is on, else that of the surface of step 3. A border piece between two of them would be straight in space and leave the terrain, so it also gets vertices where it crosses edges of that surface: as few as keep it within `MaxError` of it (Douglas and Peucker by height, `BorderPoints`). Then the border of the domain becomes fixed edges, the triangles outside it get a tag (flips and splits hand it on), their points leave the lists, and the refinement continues inside.

**Why no piece can cross another one.** Step 1 gives disjoint pieces, and later steps only add vertices and flip edges that are not fixed. A vertex exactly on a ring piece splits it without moving it. `FixSegment` walks with exact `Orient2d`, splits at a vertex exactly on the segment, and stops with a status at a fixed edge.

Only the places where a border piece crosses an edge of the surface are rounded: they lie up to 4 units in the last place (2^-52 of the largest coordinate) off the piece. For pieces with a common end, places closer than 16 units to the other piece are left out (`Apart`), so two bent pieces can't meet. Pieces without a common end need 8 units between them. That is not guaranteed: the mesher keeps vertices 2048 units off segments, but a rounded crossing can come closer to a third piece (18 units were the closest in 100 million pairs of random plans, found by the exact review of PR 4036). If two pieces ever crossed, `FixSegment` would see it exactly and the run would end with a status, not with a wrong result.

**The border of the points** (next section) is the hull with some sides replaced by chains. The rings must cut that border, not the hull, so with rings step 4 begins with a second plan: the same line pieces and rings with the bent border in place of the hull (`LinePlan.Within`). A ring vertex on the border takes the height of the border edge there.

- Points within the mesher's tolerance of a breakline stay out of the second plan (`NearLines`), because it would move the line onto them. The line is the border there. If such a point ends outside, it is judged by the height of the line.
- A crossing of a ring with a side can come out a rounding behind the side and cut points on it off. `InFront` moves it a few units outward.
- A line vertex that close to a side bends it too. The points next to it become corners of the border (`HullChain`), so none is cut off.
- A line that ends that close to a corner of the hull takes its place, and points on the two sides that would then be a rounding in front of the border go on it (`AddPointsInFront`).
- If the second plan would still split or move a breakline, the run keeps the straight hull. Seen only with line pieces of micrometres between nearly concurrent lines (about 0.5 % of random scenes built for this, none in the realistic ones).

**The domain** is inside the hull, inside the outline and in no hole, each ring read by the even-odd rule. The parity comes from `SubsegmentSources`, the segments that were cut into a piece. The wider `Markers`, which also name segments within twice the tolerance, serve only for the heights.

**Guaranteed:** every point in the domain is within `MaxError` or listed in `Conflicts` (decided exactly); every line is a chain of edges inside the domain; the border is within `MaxError` of the surface without rings wherever that surface bends (as far as `MaxVertices` let that one be refined). **Only reported:** whether the lines fit the points. `LineHeightGap` compares every line with the surface that the points give without lines (a second run), at its vertices and where it crosses an edge of that surface; both are linear between these places.

**Checked by** `TerrainLineChecker` (tests), which decides in whole numbers without library code: no crossing or flipped triangle, the area of the domain, every line covered by listed pieces, every point within the bound or listed, and the reports. It finds each kind of planted error.

**Limits**

- A scan point exactly on a ring that has to become a vertex keeps its own height. The border can then be up to 3 `MaxError` off the surface without rings beside it.
- Where a place next to a common end of two pieces is left out, the border can leave the surface on that stretch. At a tiny angle between the pieces this can be up to 1/128 of the shorter one.
- Two points at the same place along a side, one behind the other: the border goes through the outer one only.
- If `MaxVertices` stops the surface before the rings are cut, the border follows that coarser surface.
- Lines that contradict each other by more than `MaxError` at one place end the run. Lines derived from a scan often do so where they meet, so expect to clean them.
- A line that contradicts the points beside it gives near-vertical triangles (`StepTriangles`); the bound still holds.
- A line on a sharp crest differs from the surface without lines where no point lies near the crest. `LinesAgree` is then false although the line is right.
- A point whose line was bent by a rounded crossing can lie beside the line by less than the tolerance; it is then inserted, not listed as a conflict.

## 6. The border of the points (#4108)

`mesh_ops/TerrainScatteredTIN.HullSides.cs`. The outer row of a grid that is not parallel to the axes is straight only up to the rounding of its coordinates: a few units in the last place, or up to millimetres if the file is rounded to these. The hull passes most of the row by, and between hull and row stands a wall as thin as that rounding. The bound holds at every point, but the border edge was up to 130 m off the row on steep real ground.

**Rule.** No border edge is more than `MaxError` off a point that lies less than its *depth* behind the edge. The depth is 1/100 of the distance from that point to its 8th nearest neighbour. On the outer row of a grid this distance is twice the spacing, so the depth is 2 % of the spacing around that very point. It is at least 8 units in the last place and at most 1/50 of the hull's width (twice the area divided by the perimeter).

**Why at each point.** The first draft used the mean spacing of the cloud. In clouds whose spacing varies by 100 times it left border edges up to 42 m off in 137 of 600 cases, because a depth that fits the dense part misses the sparse one. The neighbours are found with a tree of boxes over the Hilbert order. (A search among the 64 points next to the point in that order was not enough: where the curve leaves a turned square and comes back far away, the distance was 100 times too large, and 2 of 60 grids of 160,000 points lost up to 1.5 cells.) A breakline vertex takes the depth of the scan point beside it. Which points matter depends on their own depth, not on that of the corners of the side, so the search first goes as deep as any point can matter (`reach`). The same tree finds the points behind a side, so a big triangle behind many sides is not read again for each of them.

**Construction,** after the refinement and per hull side: if a point within its depth is more than `MaxError` off the straight side, the side becomes a chain. The chain is quickhull and Douglas-Peucker in one: first the point farthest outside of an edge, else the worst point within its depth. Vertices within their depth go on the chain too, else they leave triangles as thin as the wall. Of points at the same place along the side the outermost is taken. The chain becomes fixed edges, the strip in front gets a tag, and the refinement goes on.

**Why chains can't cross.** Each side takes only points nearer to it than to any other side. In a convex hull these fill one convex part per side, which holds the whole chain. Points behind a breakline are left out. At the end every point is checked to be behind the chain (exact `Orient2d`). Points stacked at a corner of the hull belong to the next side and can be in front of the chain by a rounding. There the chain gives up a corner, the deeper of the two beside the point.

**What changes.** A cloud without such a side keeps its output bit for bit. Otherwise the area shrinks by the strip, which holds no point. A notch deeper than the depth stays closed, as in every convex hull.

**Prior art.** ArcGIS *Delineate TIN Data Area* and Matplotlib's `TriAnalyzer` remove thin or long border triangles on request, by edge length or by the ratio of the circles. Neither looks at the heights, so both also remove right triangles of a sparse border.

**Checked by** a separate program without library code for the border:

- 3,800 clouds with spacing that varies 100 to 10,000 times, notches of 0.3 to 30 %, scan lines, dense corners with sparse sides and thin real triangles, stored as doubles, in millimetres and in centimetres: no border edge off, no point lost. Before, 891 of the first 900 had an edge off.
- Real scans (USGS: city, farmland, forest, canyon) as turned grids and raw, with five kinds of breaklines along the side, a hole across it and an outline at it: 4,632 runs, no refusal, no border edge off, no point lost.
- 33,000 random scenes with lines and rings, judged in whole numbers: no refusal, no point lost.

**Cost** against the version before, 1 million points: 0 to 10 % more time. Round clouds with 30,000 to 100,000 hull corners take 1.15 to 1.4 times as long (1.4 s with 1 million points inside). The worst case seen has 95 % of its points in a thin band along one side: 1.2 s before, 2.2 s now. Near sides are found in the order of the hull, so 40,000 sides with a wall each take 1.7 s.

**Limits**

- A notch just deeper than the depth stays closed, also where it is steep: in one raw canyon scan a point 9 mm behind the border, with a depth of 6 mm, is 5.8 m off the edge.
- In a sharp corner or a very narrow cloud a point belongs to the side it is nearest to. Where the cloud is about as narrow as the depth, the chain of the other side can come closer to that point and be off there: a point or two in 1 to 4 of 100 wedges with an angle of 1e-5 to 1e-1 and random heights.
- Where the chain gives up a corner (points stacked across the side at a corner of the hull, 1/100 of the spacing apart or less), a point or two there can stay off.
- With ring corners micrometres apart, or rings that meet at a tiny angle, a border piece can be over the bound: 11 of 21,000 random scenes built for that, the worst by 17 cm (heights over 40 m).
- A thin triangle at the border has a wide rounding margin, so `AchievedError` can be far above the true error there. `MaxErrorMet` is decided exactly. (This was so before, and more often.)

## 7. Measured results

See [benchmarks/TerrainScatteredTinBench/README.md](../../../benchmarks/TerrainScatteredTinBench/README.md) for the full tables generated by `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`.

- **1M-point benched pit (`1000 m / 1 m`, UTM 32N, noise `0.06 m`, `eps = 0.2 m`, .NET 10.0.15, 2 cores):**
  - `TerrainScatteredTIN(0.2)`: `24,454` tris, `3.01 s`, `p99 = 0.131 m`, `max = 0.200 m`, `miss = 0`, `flip = 0`, `viol = 0`.
  - `TerrainDualContouring(rms=0.15)`: `148,082` tris, `6.42 s`, `p99 = 0.265 m`, `max = 0.812 m`, `miss = 1,122`, `flip = 0`, `viol = 17,701`.
  - `TerrainScatteredTIN(0.4)`: `11,588` tris, `2.72 s`, `p99 = 0.262 m`, `max = 0.400 m`, `miss = 0`, `flip = 0`, `viol = 0` (**12.8× fewer tris** and **2.4× faster** than DC at matched input-point `p99`).
- **True-surface off-input evaluation (`500 m / 2 m` pit, `60,000` independent samples):**
  - `TerrainScatteredTIN(0.2)`: `8,678` tris, `true p50 = 0.011 m`, **`true p99 = 0.525 m`**, `max = 1.853 m`.
  - `TerrainScatteredTIN(0.4)`: `5,582` tris, `true p50 = 0.014 m`, **`true p99 = 0.476 m`**, `max = 1.853 m`.
  - `TerrainDualContouring(rms=0.15)`: `30,527` tris, **`true p50 = 0.006 m`**, `true p99 = 1.015 m`, `max = 1.824 m`.
  - `TerrainDualContouring(rms=0.4)`: `13,847` tris, `true p50 = 0.008 m`, `true p99 = 0.941 m`, `max = 1.996 m`.
  - Against the true surface, `TerrainScatteredTIN` is roughly **2× better at `p99`** with **2.5–5.5× fewer triangles**, while `TerrainDualContouring` is better at `p50` because it averages noise. `TerrainDualContouring.Tolerance` is an RMS plane distance, not an `L_inf` vertical bound.
- **Real laser-scan tiles (USGS 3DEP `LPC`, `UT_Central_QL2_2018_LAS_2019`, Bingham Canyon open-pit mine, US Public Domain, never committed, with Hilbert order):**
  - `12TVK0085` (ground `cls=2`, `1.84M` pts): `scattered(0.2)` `426,541` tris, `9.48 s`, `p99 = 0.182 m`, `max = 0.667 m`, `viol = 9` (`627` exact duplicates, `spread = 1.13 m`, **`rawOk = false`**) vs DC `388,806` tris, `18.99 s`, `p99 = 0.336 m`, `max = 8.606 m`, `viol = 83,349`.
  - `12TVK0086` (ground `cls=2`, `2.06M` pts): `scattered(0.2)` `380,979` tris, `9.45 s`, `p99 = 0.181 m`, `max = 0.200 m`, `viol = 0` (`166` dups, `spread = 0.05 m`, **`rawOk = true`**) vs DC `383,817` tris, `15.14 s`, `p99 = 0.305 m`, `max = 2.715 m`, `viol = 71,768`.
  - `12TVK0088` (ground `cls=2`, `1.83M` pts): `scattered(0.2)` `351,907` tris, `7.76 s`, `p99 = 0.183 m`, `max = 0.200 m`, `viol = 0` (`271` dups, `spread = 0.32 m`, `rawOk = true`) vs DC `325,681` tris, `14.72 s`, `p99 = 0.250 m`, `max = 1.239 m`, `viol = 50,133`.
  - `12TVK0085` (unfiltered `1M` sample): `scattered(0.2)` `1,248,528` tris, `9.68 s`, `p99 = 0.185 m`, `max = 4.650 m`, `viol = 217` (`1,107` dups, `spread = 9.30 m`, `rawOk = false`) vs DC `853,829` tris, `26.84 s`, `p99 = 4.599 m`, `max = 64.102 m`, `viol = 534,654`.
- **Noisy / adversarial speed (Round 1 → Indexed heap + bulk → + Hilbert order):**
  - `1M smooth, noise=0.06`: `10.67 s → 8.24 s → 4.89 s`.
  - `250k noise=2.0 m`: `6.42 s → 3.34 s → 2.15 s` (`8.95 µs/ins`).
  - `1M noise=2.0 m` (`960,014` ins): `22.77 s → 17.25 s → 14.25 s` (`14.84 µs/ins`).
  - `2M noise=2.0 m` (`1,919,447` ins): **`28.02 s`** (`14.60 µs/ins`, `0.98×` linear vs `1M`).
  - `100k circle + inner`: `22.43 s` (gap ~`21.3 s`) `→ 0.92 s →` **`0.88 s`** (gap `192 ms`).
  - All counts match across rounds; per the independent review, output meshes are the same except for ties in large fans (`> 64` dirty triangles).

All results are verified by an independent exact `Orient2d` point-in-triangle + `BigInteger` plane-normal height-error oracle (zero shared code with `TerrainScatteredTIN`). Note that `miss` counts points outside the mesh footprint and excludes them from `p99`/`max`/`rmse`.

## 8. Known limitations and weakest points

- **Duplicate `(x, y)` heights:** exact duplicates with different heights cannot both be interpolated by a single-valued height field. They occur even in mm-precision classified ground returns (`627` dups, up to `1.13 m` on `12TVK0085`). Always check `RawMaxErrorMet` and `RawAchievedError` if the raw-point bound matters.
- **Point-wise noise sensitivity:** an exact `L_inf` guarantee inserts every outlier/spike whose error exceeds `MaxError`. On unfiltered scans or when `MaxError` is below noise, vertex counts approach `n` and accuracy against the true surface gets worse (`0.2 → true p99 0.525 m` vs `0.4 → 0.476 m` on the 500 m pit). Set `MaxVertices` or filter ground returns first.
- **Real-data diversity:** all three real tiles measured locally come from one USGS 3DEP project (`UT_Central_QL2_2018_LAS_2019`); NRW `3dm_l_las` tiles remain unmeasured here because `opengeodata.nrw.de` is unreachable from this VM. Broader city/farmland/forest USGS tiles were measured in the PR #3800 re-review.
- **Convex-hull coverage:** concave tile outlines and interior data gaps (buildings, water) are spanned by triangles rather than left open and reported (unlike `TerrainDualContouring`'s `GapCells` / `GapArea`).
- **No vertex-removal decimation.**
