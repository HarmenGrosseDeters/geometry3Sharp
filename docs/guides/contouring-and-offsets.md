# Contouring, Offset Surfaces, Lofting & TPMS Lattices

This guide covers implicit iso-surface extraction (`MarchingCubes`, `DualContouring`, `MarchingCubesPro`), certified Euclidean mesh offsetting (`MeshOffset`), feature-preserving mitered offsetting and open-sheet thickening (`MeshMiteredOffset`), contour lofting (`ContourLoft`, `ContourLoftStack`), and triply periodic minimal surface lattices (`TpmsLattice`).

---

## Common tasks

The samples assume `using g3; using gs;` and a closed `DMesh3 mesh` of your own.

| I want to | Go to |
|---|---|
| Make a shell or inset at a fixed distance | [Offset a solid](#offset-a-solid) |
| Offset and keep flat faces and sharp corners, or thicken a sheet | [Mitered offset](#mitered-offset-and-thickening) |
| Turn a distance function into a mesh | [Iso-surface](#mesh-a-distance-function) |
| Fill a part with a gyroid or another lattice | [Lattice](#lattice) |
| Make a surface from stacked outlines | [Loft](#loft-between-two-outlines) |
| Cut a part into layers, or find overhangs | [Slice](#slice-and-find-overhangs) |

### Offset a solid

A positive distance grows the solid, a negative one shrinks it.

```csharp
var offset = new MeshOffset(mesh, 0.1) { RelativeCellSize = 0.35 };
if (offset.Compute())
    Console.WriteLine($"{offset.Result.TriangleCount} triangles");
```

More: [certified mesh offset](#certified-mesh-offset-meshoffset).

### Mitered offset and thickening

Experimental: it needs `#pragma warning disable G3EXP005`. For an open sheet use `Mode = ...DoubleSided`.

```csharp
#pragma warning disable G3EXP005
var mitered = new MeshMiteredOffset {
    Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1
};
mitered.Compute();
```

More: [mitered offset](#feature-preserving-mitered-offset-meshmiteredoffset).

### Mesh a distance function

`DualContouring` keeps sharp edges. `MarchingCubes` is the plain choice.

```csharp
var dc = new DualContouring {
    Implicit = shape,                 // your BoundedImplicitFunction3d, negative inside
    Bounds = shape.Bounds(),
    CellSize = 0.25,
    InsideIsLess = true
};
dc.Generate();
DMesh3 surface = dc.Mesh;
```

More: [`DualContouring`](#dualcontouring), [`MarchingCubes`](#marchingcubes--marchingcubespro).

### Lattice

```csharp
var lattice = new TpmsLattice {
    Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, VolumeFraction = 0.3,
    Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
};
lattice.Compute();
```

More: [TPMS lattices](#tpms-lattices-tpmslattice).

### Loft between two outlines

`lower` and `upper` are closed outlines as lists of points, in parallel planes.

```csharp
var loft = new ContourLoft { Caps = true };
var lofted = loft.Compute(lower, upper);
```

More: [contour lofting](#contour-lofting-contourloft-contourloftstack).

### Slice and find overhangs

```csharp
var slicer = new MeshSlicer(mesh) { SliceDirection = Vector3d.AxisZ, SliceCount = 8 };
slicer.Compute();

var overhangs = new OverhangAnalysis(mesh) { BuildDirection = Vector3d.AxisZ, MaxOverhangDegrees = 45 };
overhangs.Compute();
```

More: [slicing and overhangs](#multi-plane-slicing-and-overhang-analysis-meshslicer-overhanganalysis).

---

## Choosing a Contouring or Offset Class

| Goal | Recommended class | Key characteristics |
|---|---|---|
| Closed iso-surface with vertices on grid edges, deterministic in parallel | `g3.MarchingCubes` | Ordered slab batching (parallel matches serial bit-for-bit); no dense-array limit |
| Iso-surface preserving sharp edges and corners (QEF vertices), sparse or adaptive | `g3.DualContouring` | Exact Hermite bisection by default, intersection-free face fans, exact self-intersection resolution |
| Surface-following iso-surface from seed points only | `gs.MarchingCubesPro` | `GenerateContinuation` visits only cells near the surface (maintained for bug fixes only) |
| Certified Euclidean offset or inset of a closed, clean mesh | `gs.MeshOffset` | Dual contouring of exact distance field, proven band (`BandCertified`), sharp creases, exact self-intersection check |
| Sharp-feature mitered offset / inset or double-sided open CAD sheet thickening | `gs.MeshMiteredOffset` | Exact arrangement/winding union of per-face prisms, miter/bevel wedges and clipped corner polyhedra; keeps planar faces planar with low triangle count |
| Simple voxelized SDF offset of a mesh | `g3.MeshSignedDistanceGrid` + `g3.MarchingCubes` | Regular-grid offset ([OffsetSurfaceExample.cs](../examples/OffsetSurfaceExample.cs)); no certified enclosure |
| Triangulated loft between two or more planar slice contours | `g3.ContourLoft`, `g3.ContourLoftStack` | Optimal triangulated bands, optional slope admissibility, branching/merging stacks, exact self-intersection check |
| Wall around a level set, thinner than a grid cell (shell, sheet) | `g3.TwoLevelMarchingTetrahedra` | Both sides kept at any thickness, no self-intersections by construction, node values only; about 2.5x the triangles of marching cubes |
| TPMS lattice (gyroid, Schwarz P/D, Neovius, I-WP, Lidinoid) | `g3.TpmsLattice` | Sheet or skeletal solid in a box or closed mesh domain, graded/hybrid cells, certified clean |

---

## `MarchingCubes` & `MarchingCubesPro`

- **Namespace & classes:** `g3.MarchingCubes`, `gs.MarchingCubesPro`, `g3.MeshSignedDistanceGrid`, `g3.DenseGridTrilinearImplicit`
- **Input / mutability:** Evaluates a `BoundedImplicitFunction3d`; outputs a new `DMesh3` in `Mesh`.
- **Cost:** `MarchingCubes` evaluates the field once per grid point and keeps the values of a few layers of the grid (at most 256 MB). `LerpSteps` and `Bisection` add `RootModeSteps` evaluations per vertex, at most twice that. Layers above about 4,000 x 4,000 cells are not kept: there both counts are up to four times.
- **Guarantees & limits:** `MarchingCubes.Generate` evaluates slabs in parallel and publishes vertices/triangles in deterministic serial `z/y/x` order, matching serial output bit-for-bit for deterministic thread-safe fields. Validates finite positive `CubeSize` and `int`-representable axis counts (`ArgumentException` before evaluation).
- **Far from the origin:** `MarchingCubes` keeps a crossing off the ends of its grid edge also where `1e-6 * CubeSize` is below the rounding of the coordinates, so the mesh stays closed as long as a cell has numbers between its corners.
- **Size of `MarchingCubesPro`:** no limit per axis (except in the mode `LinearEdges`), but the grid nodes must fit in one array (about 2^31), else `ArgumentException` before any evaluation; a node takes 4 bytes, with `GenerateContinuation` 8. The grid keeps each value as a `float` of the distance to `IsoValue`, so a large level (a pressure of 101325) costs no accuracy near the surface.
- **Example:** [OffsetSurfaceExample.cs](../examples/OffsetSurfaceExample.cs)
- **Further reading:** [CONSERVATIVE_MC_AUDIT.md][o1]

### Slivers at grid corners (`SingleLerp`, `LerpSteps`, `Bisection`)

A crossing within `1e-5` of the field change along an edge of a grid corner is pulled to `1e-6 * CubeSize` from that corner, so the vertices around a corner stay distinct and the mesh manifold (`find_iso`). Where the surface passes through or next to a grid corner (a sphere or a box on the grid) the triangles around it are slivers: edges of about `1e-6 * CubeSize`, area about `1e-12 * CubeSize^2`.

That is below the degenerate area of `MeshRobustRepair.NotCleanReason` (`1e-12` of the squared bounds diagonal) when `CubeSize` is small against the bounds, so a plain sphere can report `degenerate triangles` although the mesh is closed and manifold (issue #1599).

- The slivers are not welded: their vertices differ, so a weld would move the surface by up to `1e-6 * CubeSize`.
- Check the result with `NotCleanReason` and repair it (`MeshRobustRepair`) if a clean mesh is required, or use `RootMode = LinearEdges` (below), which refuses such inputs instead of creating slivers.

### `RootMode = LinearEdges`

The full recipe is in the section [Conservative Marching Cubes](../../tools/Z3Pilot/README.md#conservative-marching-cubes-source-coupled-adapter).

Standard root modes (`SingleLerp`, `LerpSteps`, `Bisection`) pull a crossing within `1e-5` of the field change of a grid corner to `1e-6 * CubeSize` off that corner (see the slivers above). `RootMode = LinearEdges` performs a single unmodified linear interpolation per edge without nudges or skipped triangles:

- Requires finite samples, no sample exactly on the iso-level, and crossings strictly inside grid edges.
- Throws `InvalidOperationException` (or `ArgumentException` for non-finite values, an invalid `CubeSize`, or `MarchingCubesPro` grids above `65535` cells per axis, `65534` for `GenerateContinuation`, or seeds outside its grid) rather than silently repairing a violation.
- Serves as the building block for conditional conservative enclosures (see [CONSERVATIVE_MC_AUDIT.md][o1]).

---

## `DualContouring`

- **Namespace & class:** `g3.DualContouring`
- **Input / mutability:** Evaluates an `Implicit` field (sparse mode reads grid values from `NodeValueF`, and still needs `Implicit` or `HermiteF` for the normals); outputs a new `DMesh3`.
- **Guarantees & limits:** Places QEF vertices inside cells to reproduce sharp creases and corners at coarser grids than `MarchingCubes`.
  - **`ExactHermite` (default `true`):** Bisects edge crossings (60 steps on `Implicit`, where `Implicit` has the signs of the stored node values at the edge's ends and no `HermiteF` is set), takes the normal at the crossing from a central difference of `Implicit` (step a 32nd of the grid edge, `CellSize / 32` without local refinement; an edge that is not bisected keeps the interpolated crossing and a central difference of step `CellSize / 4`), and uses `QEFEigenTolerance = 0.02`. Set `ExactHermite = false` with `QEFEigenTolerance = 0.1` for faster linear-interpolated Hermite data.
  - **`QEFCellMargin` with `Simplify` (default):** The margin of a merged block is `QEFCellMargin` times one cell, not times the block size, so a feature on a block boundary (a box edge on a grid plane) stays on it. A dense grid, or sparse cells, that reaches a non-finite node throws `ArgumentException`.
  - **Direction of the triangles:** They face away from the inside of the field: greater than `IsoValue`, or less with `InsideIsLess` (set it for a distance field, else a solid comes out inside out). So a cavity in solid ground comes out with a negative volume, like from `MarchingCubes`, and an open surface has the outside in front of it. Call `Mesh.ReverseOrientation()` where the body of the cavity itself is wanted as a solid.
  - **Several runs on one instance:** Each `Generate()` samples the field again and gives what a new instance with the same settings gives. Only the crossings of a `FindCrossings()` just before it are used, if the settings are still the same. `SetRefinement` stays for later sparse runs, a dense run drops it. Another `SetRefinement` with the same functions keeps the values already asked, and `HiddenGapF` / `HiddenWallF` are asked once per edge: pass new function objects when the field behind them has changed.
  - **What `Simplify` keeps:** Every separate part of the uniform contour stays, with its holes, tunnels and open borders, also where it is thinner than the tolerance (a wire, a thin wall, a small cavity) or flat and open. At the ends of parts thinner than a cell the surface can move by more than the tolerance, seldom by more than 2 cells (in tests at most 2.9, at a tolerance of half a cell). A merged vertex lies within about a cell of the uniform contour. A part that falls between the grid nodes is not in the uniform contour and is missing in both.
  - **Size of the grid:** at most 2^21 nodes along an axis (with `SetRefinement` of the fine grid), and sparse cells may lie anywhere in the range of `int`; more throws `ArgumentException` before any evaluation. A `MeshOffset` that would need more ends with `GridTooLarge`.
  - **Ambiguous faces & adaptive cells:** Inserts face vertices to fan polygons so every triangle stays inside a single cell; avoids degenerate quad splits along crease lines (`DegenerateSplitsAvoided`).
  - **`ResolveSelfIntersections` (default `true`):** Checks the output exactly for self-intersections and repairs if needed (`SelfIntersectionFree`). Every fallback and last-resort vertex target stays strictly inside its cell (`QEFCellMargin`), using cell centers for single-patch finest-level cells, clamped crossing centroids for single-patch coarse cells, and the midpoint between each patch's in-cell grid-edge crossing centroid and the cell center when a cell holds several surface patches, keeping opposing patches separated even when `HermiteF` projects them onto the same input triangle (#2135).
  - **Scale of the field (#1376):** With `ExactHermite` (dense mode), the size of the values and of the geometry is not part of the result: `c * f` has the contour of `f` (the same bits for `c = 2^k`, otherwise up to rounding), and a level set whose gradient is far below 2.2e-16 (eg `exp(-40 r^2)` at the level 1e-30) is contoured.

    A dense grid whose values are not normal floats (nonzero below 2^-126 or above about 2^127, eg `c * f` for `c = 2^-200`, an iso value of 1e-100, +inf outside the domain or a Gaussian's tail) is stored times a power of two taken from the values at the sign-changing edges, so the bits stay the same under a value scale.

    A grid of normal floats is not touched, and a field whose values at the surface are normal floats keeps its output; it can differ from before only where those values were subnormal or clamped. The extra cost is one more double per node in the slabs that hold such a value.

    Limits: values of one surface that differ by more than 2^126 lose the smaller ones, and in sparse mode (and local refinement) a node value keeps a float's 24-bit mantissa at its own exponent (a value below 2^-126 or above 2^127 is neither lost nor clamped; infinite values are clamped, NaN stays NaN); `ExactHermite = false` keeps its absolute tests and its output, and is for fields and geometry of ordinary size.
- **Further reading:** [DC_INTERSECTION_FREE.md](../internal/design/DC_INTERSECTION_FREE.md), [DualContouringHermite README](../../benchmarks/DualContouringHermite/README.md), [DualContouringIntersections README](../../benchmarks/DualContouringIntersections/README.md)
- **Example:** [DualContouringAndOffsetExample.cs](../examples/DualContouringAndOffsetExample.cs); step-by-step walkthrough: [Tutorial 4](tutorials/04-booleans-and-offsets.md)

---

## Certified Mesh Offset (`MeshOffset`)

- **Namespace & class:** `gs.MeshOffset`
- **Input / mutability:** Takes a closed, clean `DMesh3`; outputs a new offset (`Distance > 0`) or inset (`Distance < 0`) `DMesh3`.
- **Guarantees & limits:** Dual-contours the exact signed distance field on a grid of `RelativeCellSize * |Distance|` (default `1/4`, maximum `1/2`), keeping inner voids and sharp creases where offset sheets meet.
  - Closed, manifold, and scale-free (bit-identical under power-of-two scaling).
  - **Far from the origin (#1802):** a part whose box centre is more than 16 of its extents (the larger of its box's largest side and `|Distance|`) from the origin in a coordinate is offset on a copy translated near the origin (exactly) and translated back, so at UTM coordinates the result is the near-origin result translated, with one rounding per coordinate.

    `BandDeviation` includes that rounding, and `SelfIntersectionFree` is decided again on the returned coordinates. Parts nearer the origin are computed directly. Before, the rounding of the position left needle triangles on creases from about 1e3 part sizes away.

    If the rounding of the way back turns a fold that the exact check allowed into an intersection (#1977: 4 of 141 offsets in the UTM frames, none at the origin), the contouring is repeated with another grid shift, up to four attempts in all, and the first free result is returned (else the first attempt's, with `SelfIntersectionFree` false). Such an input costs up to four contourings; every other input runs one.
  - Exact self-intersection decision reported in `SelfIntersectionFree`.
  - **Degenerate triangles (#2211):** `SelfIntersectionFree` is also false if a triangle that `MeshRobustRepair.NotCleanReason` calls degenerate is left (area below 1e-12 of the squared diagonal of the result's box), so true means a clean solid. The quad splitting avoids such triangles (a split with one loses against one without; the floor is that threshold taken for the grid's box, which is at least as strict), and the other grid shifts of the way-back retry are tried before the flag is given up.
  - Certified band: every output point is proven within `BandDeviation` of signed distance `Distance`, and every point of the offset surface within `MissingBound` of the output. `BandCertified` says that both are within `BandTolerance` (default half a cell) and that the output does not cross itself (`SelfIntersectionFree`).

    Where the first fails, `BandDeviation` is still a proven bound that is tight where few triangles fail (a failing triangle is split up to three more levels for the number, lazily, for at most 64 + 1/50 of the triangles; where more fail it lies between the tight number and the plain first-pass bound), so it says how far off the surface is.
  - **Thin parts (#1597):** the field is sampled at the grid nodes only, so an inset that leaves a part thinner than about a cell (`RelativeCellSize * |Distance|`) can have no node inside it. `Status.Empty` now means that nothing is left, proven from the distances at the nodes (no node of the input is as far from its surface as `|Distance|` less 0.866 cells).

    Where the nodes cannot exclude a part, `Compute()` halves the cell (8 times the nodes) up to 2 times within `MaxGridNodes` and `MaxRefinementNodes` (default 4 million nodes: a dense refinement runs only when 8 times the nodes of the grid before it fit; a larger one runs on the narrow band, see below) and only then; only the all-empty case is refined (a thin part lost next to a thick one that is found stays `Success`); every other input runs the first grid only.

    Where that grid would run instead of a narrow-band halving, the halving is first tried to prove that nothing is left (no mesh is taken from it).

    If the part is still not found, one more grid at a quarter of the last cell runs if it fits `MaxGridNodes` (next bullet); if that cannot decide either, or does not fit, the status is `Status.NotResolved` with `SuggestedCellSize` (a quarter of the last cell): that does not prove that the part is gone.

    `RefinementLimited` tells that a grid limit stopped it (then raise `MaxGridNodes`/`MaxRefinementNodes`; the suggested cell may need them).

    **Worst-case cost:** the first grid plus refinements of 8x and 64x its nodes, bounded by `MaxRefinementNodes`: with the default a first grid of up to 500000 nodes is refined once (about 1 s for the near-limit empty case of 0.4 million nodes, 12.9 s without the budget); the repro needs about 130k nodes.

    **A former `Empty` can therefore be `Success` (the box 1 × 0.7 × 0.5 inset by 0.235 to 0.245: found at the default cell, the volume of the inset box within 1 %, 24-310 ms instead of 6 ms and about 130k nodes instead of 5k for the 0.01 thick case) or `NotResolved`; near the limit (an inset within 0.866 cells of the largest inscribed radius of a part that is really gone) the bound cannot tell, the refinements are spent and the status is `NotResolved`, `Empty` after enough of them.** 
  - **Narrow band (#2624):** where the dense grid would have more than `MaxGridNodes` nodes (or 2^28), `Compute()` stores only the nodes at the corners of the cells that can hold the surface (pruned by the 1-Lipschitz distance bound), with the node values and candidate cells of the dense grid: the result is the one the dense grid would give, bit for bit.
  - **Limits of the narrow band:** `MaxStoredNodes` (default 10 million; about 60 bytes per node, 430 with the contouring: about 4 GB at most) bounds it, and above it, with an axis of more than 2^21 cells, or with a pruning level of more than 2^24 kept cells, the status is `GridTooLarge`.
  - **Not certified?** Where `SurfaceComplete` is false, the repair of missing surface did not reach all of it: use a smaller cell. Where `UncertifiedTriangles` is above 0, turn on `RefineUncertified` and `FallbackToFinerCell` (next bullets). On 300 Thingi10K models the last two bring the share of results within the band from 79 % to 98 % (99 % on 100 held-out models), at extra time for the results that fail; these shares do not count missing surface.
  - **Running time:** the result has about 2 to 3 × area / cell² triangles, so half the cell costs up to about 4 times the time. On Thingi10K (4-core CI runner) results above 100 000 triangles take a median of about 20 µs per output triangle, 15 to 42 for 8 of 10 (an older measurement; it is faster since). A million triangles, common at a distance of 0.5 % of the diagonal, therefore take about 20 s.
  - **Larger cells where the surface is flat (#3201):** `LargerCells` (default off) uses cells of up to four times the size where the offset is proven to be nearly flat. The tolerance, the certificate, the check for missing surface and its repair stay the same. On 60 real models at 0.5 % of the diagonal, ordinary ones took 0.67 of the time and thin ones 0.81. Where larger cells were used (`UsedLargerCells`, 70 of 120 offsets) it was 0.44.
    - The grid of one size is used as without the option where the offset leaves parts thinner than about two cells, where too few cells could be larger, or where the result would be incomplete. An attempt that is dropped is lost time: up to 60 % in those runs, in 3 of the 120 offsets.
    - It pays for a distance that is small against the model. From about 1 % of the diagonal on, thin models gain nothing.
  - **Refining uncertified creases (#2623):** `RefineUncertified` (default off) contours the cells around the uncertified triangles again at half the cell, then at a quarter and an eighth around those still uncertified (`RefineRounds`, `RefinedCells`, `RefineFlaggedCells`, `RefineRejectReason`; three rounds at most, transition as `DualContouring.SetRefinement`).

    `BandTolerance` stays that of the requested cell, a refined result is kept only if closed, manifold, intersection free and with a lower `BandDeviation`. Real data (Thingi10K, 300 models, 1523 offsets): 246 of 279 uncertified cases certify, the share of certified offsets goes from 81.7 % to 97.8 %.
  - **Limit of the refining (#3147):** a round has at most `MaxStoredNodes / 4` finer cells (memory); above that the result of the round before stays, with the reason `node limit`.
  - **Finer-cell fallback (#2623):** `FallbackToFinerCell` (default off) computes a result that is still not band certified once more on a grid of half the cell (up to 8 times the nodes, within `MaxGridNodes` and `MaxStoredNodes`) with the tolerance of the requested cell, and keeps it only if it is `Success`, within the band, closed, manifold, not worse in `SelfIntersectionFree` and not less complete (`SurfaceComplete`, or `MissingBound` no larger than an incomplete first result). `FinerCellUsed` says so. Use it with `RefineUncertified`, which runs first.
    - It also runs where the result is within the band and only lacks surface, and then replaces it only if the finer result is certified. On 10 such Thingi10K offsets (inwards, 0.5 and 1 % of the diagonal) 4 became certified, at 1.3 to 2.2 times the time; the other 6 kept their result, at 1.2 to 3 times.
  - **Missing surface (#2623):** a part of the offset, or a gap in it, thinner than about a cell can be left out next to parts that are found, and the status is still `Success`.

    `CheckMissingSurface` (default on) finds it, and what cannot be repaired is reported: `SurfaceComplete` is false, `MissingPoints` points of the offset surface are known to be missing, up to `MissingDistance` away, and `MissingBound` is proven to hold for all of it (for parts thinner than 0.02 cells see the next bullet). Off, nothing is repaired and `BandCertified` stays false.

    The check covers the offset surface by patches ([algorithm](../algorithms/MESH_OFFSET_ALGORITHM.md)) and takes about a sixth of the time, more where surface is missing. Its work is limited: at a very small `BandTolerance` (below about 0.003 of the distance) what the limit leaves unproven enters `MissingBound`.
  - **Parts much thinner than a cell (#2623):** a part of the offset, or a gap, thinner than about 0.02 cells is found by no refinement. `MissingThinPoints` counts the points of such parts that are not in the result, and `MissingThinDistance` says how far they are. Where they are at most a cell away, `SurfaceComplete` stays true: mostly the end of a wedge's tip, but also a long strip less than a cell wide beside the result. A part farther than a cell, such as the thin sheet that a wall slightly thicker than twice the distance leaves, makes `SurfaceComplete` and `BandCertified` false.
    - The same holds for one very small piece, such as what is left in the middle of a cube slightly wider than twice the distance.
    - A certified result can lack the end of such a tip: check `MissingThinPoints == 0` where that matters. A wall of exactly twice the distance leaves nothing, and what is thinner than 0.0001 cells counts as nothing.
  - **Bringing missing surface back (#2623):** `RefineMissingSurface` (default on, needs the check) contours the cells around the missing surface at half, a quarter and an eighth of the cell, and the thin edges of wedges that are left at down to a sixty-fourth.

    It keeps a result that is as clean as before, within the band tolerance (or no farther off than before) and closer to complete (`MissingRefineFactor`; `RefineRejectReason` says why a round was not kept). A part that needs more finer cells than a quarter of `MaxStoredNodes` (below an eighth: than four times the cells of the whole surface, or a twentieth of it) stays missing and reported.
    - **Its work is limited** by `MaxMissingRefineCells` (default 300,000 contoured cells, about 10 s on 4 cores at the default tolerance). At a tight tolerance the band certificate and the check cost more than the cells; they have a limit of their own: up to about five times as long.

      A round over the limit is given up: the result of the rounds before is returned, what is missing stays reported, and `RefineRejectReason` is `work limit`. The limit counts work, not time, so a result does not depend on the machine. It starts anew for each grid that one `Compute()` tries (eg `FallbackToFinerCell`). `0` lifts it: more results become complete, single ones after minutes.
    - Time: 2 to 3 times in total where surface is missing, and far more for a small shape with a wide thin part, which can need a million triangles. `MaxStoredNodes` limits the repair, `MaxGridNodes` does not. If `CancelF` fires during the repair, the result reached so far is returned as `Success` if it is free of self-intersections (else `Cancelled`), and what is missing is reported (`RefineRejectReason` is `cancelled`).
    - With `FallbackToFinerCell`, a result can be another mesh than without the repair: the repair runs first, and what it certifies needs no finer cell. Both are certified.
  - **Coarser-cell retry (#2623, #2624):** `AllowCoarserCell` (default off) computes the offset once more with the coarsest cell the algorithm allows, half of `|Distance|`, when the first run ends in `GridTooLarge` and the requested cell is finer. A `Success` replaces the failure (`CoarserCellUsed`; `UsedCellSize` is the coarse cell; `CoarserCellTried`, `CoarserCellStatus`).

    `BandTolerance` stays as requested, else half the coarse cell, so `BandCertified` and `BandDeviation` are honest for the coarse grid; a coarse result can miss features narrower than a cell, so check `BandCertified`, not only the status.
  - **Coarser-cell retry, real data:** (11 cases at 0.5 % of the diagonal) all 11 became closed, self-intersection free `Success` results (0.6 to 3.1M triangles, 35 to 128 s), 5 of them certified (outward); the 5 inward cases and one outward case were not (bound 0.26 to 0.55 d). `FallbackToFinerCell` does not run on it. `RefineUncertified`, if on, runs at the coarse cell.
  - **Finer-cell fallback outcome:** `FinerCellTried` says the finer run was attempted and `FinerCellStatus` its status (`GridTooLarge` over the node limits, `Cancelled` if `CancelF` fired during it: the first result is then still returned as a `Success`). The grid fields (`UsedSparseGrid`, `SparseStoredNodes`) of a kept fallback are those of the finer grid. On 300 Thingi10K models (Outward and Inward, 0.5, 2 and 5 % of the diagonal) it lifts the certified share of the Successes from 78.8 % to 98.4 % together with `RefineUncertified`, 99.2 % on 100 further models.
  - **Proof that nothing is left (#3201):** before any finer grid, `Compute()` looks for the largest ball inside the input with a search on cubes. Where that ball is smaller than `|Distance|`, by at least 0.1 % for simple parts and by 1 or 2 % for some others, the status is `Empty` at once, usually after less than 0.3 s. `UsedCellSize` is then the first cell and `RetriedAtSuggestedCell` is false. Where a part is left, or the search cannot decide, the finer grids run as described here and give the same mesh as without it.
  - **Refinement on the narrow band:** an inset that leaves nothing is `Empty` where the nodes prove it (or every cell is pruned).

    A halving whose dense grid would not fit `MaxRefinementNodes` or `MaxGridNodes` runs on the narrow band (within `MaxStoredNodes` and `MaxRefinementNodes`) only where the dense retry at the suggested cell does not run; the retry runs on the narrow band where its dense grid would not fit `MaxGridNodes` (within `MaxStoredNodes`). One that does not fit ends as `NotResolved` at the cell before it.

    Worst case: about 4 GB at the default `MaxStoredNodes`, and tens of seconds (a thin plate with the retry on 4.25M stored nodes: 36 s, 4.2M triangles; #2724).
  - **Retry at the suggested cell (#2625):** when the halvings end in `NotResolved` (also when `MaxRefinementNodes` stopped them), `Compute()` builds one more grid at `SuggestedCellSize` if it fits `MaxGridNodes` (`MaxRefinementNodes` does not apply to this one grid; 64 times the nodes of the last one), else on the narrow band within `MaxStoredNodes`.

    The result is `Empty`, a mesh of that grid (same as `CellSize = SuggestedCellSize`), or `NotResolved` with a new suggestion. `RetriedAtSuggestedCell` reports it; `RetryAtSuggestedCell = false` restores the earlier `NotResolved`. Worst case: one grid of up to `MaxGridNodes` nodes (about 1.1 GB, seconds to tens of seconds).
  - **Opt-in acute-tip extra certificate depth (#3134):** `ExtraCertifyDepth` (default `0` = off; negative is `InvalidParameters`).
    - When `> 0`, `Compute()` continues qualifying depth-0 failing leaves (all `centre <= tol`, depth cap `12`, `64 + tris/50` triangles, single reused collector, per-call budget `524288` evaluations — up to 4× per `Compute()` with `RefineUncertified`, more with `FallbackToFinerCell` — and `CancelF`).
    - Default `0` matches master bit for bit and agrees with `CertifyBand`. When `> 0`, `BandCertified` / `BandDeviation` / `UncertifiedTriangles` can tighten, `RefineUncertified` / `FallbackToFinerCell` may produce a different mesh (unchanged only when both are off), and `CertifyBand` keeps `extraCertDepth = 0` (`CertifyBand` at `maxDepth = min(12, 6 + ExtraCertifyDepth)` certifies at least what `Compute()` did).
  - `MeshOffset.CertifyBand` can certify the distance band of *any* offset mesh (such as a `MarchingCubes` or `MeshAlphaWrap` result) of a closed input. An open input, or one with a triangle whose vertex is not finite, has no signed distance to bound: it is refused (`false`, `deviation` infinite, all triangles uncertified).
  - For open or broken inputs, repair first (`MeshRobustRepair`) or use `MeshAlphaWrap` (outward only).
  - **Mixed winding (#3930):** a closed input with some triangles wound the other way is offset as a copy wound outward; the input is not changed. Each edge-connected piece is made consistent, then turned so that most of its largest triangles face out of the whole mesh. `Status.InsideOut` stays for a consistently wound input of negative volume, and for a mixed one of negative volume with most of its area turned. The self-overlap check also reads the mesh as given (each piece the way most of its area runs), so a solid nested in another is still refused.
  - **Self-overlapping input (#1832):** an input whose winding number is outside {0, 1} somewhere is refused with `Status.InvalidInput`: two overlapping solids appended into one mesh, a shell nested in another of the same orientation, or a component inside out next to a larger one (winding -1). Before, the ray-parity sign turned the overlap into a cavity, with `Status.Success`.

    Resolve such an input first (`ExactMeshBoolean.Resolve`). Touching parts, cavities (an inner shell facing inward) and separate parts are accepted. A closed input that is not orientable is refused too (`InvalidInput`, or `InsideOut` where its signed volume is negative).

    The check is exact: a self-intersection test, then, only if the mesh has self-intersections or more than one component, the one-mesh arrangement of `ExactMeshBoolean` (orientation by area majority, no rounding; skipped for separate positive parts whose boxes do not contain each other). Measured at 1-150 ms for the test and 0.2-0.4 s for the arrangement on 50k triangles, against 5-19 s for the offset itself.

    If the arrangement throws `InvalidOperationException`, the input is offset without the check.
- **Example:** [DualContouringAndOffsetExample.cs](../examples/DualContouringAndOffsetExample.cs); on a MarchingCubes contour, with curvature and geodesics: [PipelineGeodesicsExample.cs](../examples/PipelineGeodesicsExample.cs)
- **Further reading:** [MESH_OFFSET.md][o2], [MeshOffsetBenchmark README](../../benchmarks/MeshOffsetBenchmark/README.md), [Tutorial 4](tutorials/04-booleans-and-offsets.md)

### Closing at acute convex edges (`MeshOffset`, #2127)

A closing, `MeshOffset(MeshOffset(A, +d), -d)`, contains `A` in exact arithmetic. On a grid it does not at an **acute convex edge**: the dilation rounds the edge, and the erosion has to restore a spike of half-angle θ there. The spike is `2 s tan θ` wide at the distance `s` from its tip, so it is narrower than one cell `h = RelativeCellSize * d` for `s < h / (2 tan θ)` and the contouring drops it (the limit stated in the class remarks: features narrower than about a cell can be lost). With φ = π − 2θ the angle between the outward normals of the two faces:

- **Loss at most about `h / (2 tan θ) = (h / 2) tan(φ / 2)`.** It depends on the cell of the **erosion** (the second `MeshOffset`) and on the angle, not on the cell of the dilation and not on `d`. A right-angled edge loses at most `h / 2`, a smooth surface almost nothing. The loss shrinks with the cell (a 4.5 times smaller erosion cell gave 7.7 times less: 0.139 against 0.018) but only a refinement that follows the edges removes it (issue #2191).
- **`BandCertified` is false where a tip is lost** by more than the tolerance: `SurfaceComplete` is false and `MissingBound` says how far the tip reaches. `RefineMissingSurface` (on by default) brings the tip of the erosion back down to about an eighth of the cell (the inset of a 5-point star with a half-angle of 7°: 0.70 d lost with it off, less than 0.125 d with it).
- **What the numbers are:** procedural 7-point star prisms, outer radius 0.9, height 0.6, `d` = 0.0309 of the bounding diagonal (0.078); "cut" is the largest distance of an input vertex outside the closing. Over 14 combinations (2 inner radii, 0.2 and 0.4, times 7 dilation / erosion cell pairs: 0.45/0.45, 0.10/0.45, 0.45/0.10, 0.10/0.10, 0.25/0.25, 0.10/0.25, 0.25/0.10) the cut was between 0.47 and 1.13 times the formula (0.31 at inner radius 0.6).

| | Inner radius (θ) | Dilation / erosion `RelativeCellSize` | Cut | `h / (2 tan θ)` | Closing within the band (`UncertifiedTriangles == 0`) |
|---|---|---|---|---|---|
| 1 | 0.2 (6.9°) | 0.45 / 0.45 | 0.139 (1.78 d) | 0.146 | false |
| 2 | 0.2 | 0.10 / 0.45 | 0.144 (1.85 d) | 0.146 | false |
| 3 | 0.2 | 0.45 / 0.10 | 0.018 (0.23 d) | 0.032 | false |
| 4 | 0.4 (17.8°) | 0.45 / 0.45 | 0.062 (0.79 d) | 0.055 | false |
| 5 | 0.4 | 0.10 / 0.45 | 0.056 (0.72 d) | 0.055 | true |
| 6 | 0.4 | 0.25 / 0.25 (the default) | 0.019 (0.24 d) | 0.030 | false |
| 7 | 0.6 (35.9°) | 0.45 / 0.45 | 0.008 (0.10 d) | 0.024 | true |

- **In the test suite:** `MetamorphicGapOffsetRepairTests` allows exactly this loss. `MetamorphicGapHelpers.ClosingTipLoss` computes the formula from the input's convex edges, and `CheckClosing` lets the input poke out of the closing by 1.25 times it, per vertex: the allowance at a vertex is the largest loss of the convex edges at it or within that distance, so an acute edge does not loosen the check for vertices elsewhere (a star beside a box). Only the containment clause is loosened by it; the closing's band limit is loosened by the next bullet.
- **Closing vertices at distance `d`:** `CheckClosing` also requires every vertex of the closing to lie at distance `d` from the dilated surface within the closing's `BandDeviation`, so a closing that skipped or shortened the erosion is caught.
- **Band limit:** the proven band of a closing is 0.5 cell where certified and 0.93 to 0.98 cell otherwise at the coarsest cell 0.45 (10 nightly bases), so the suite bounds it by `max(0.40 d, 1.25 cell)` (`ClosingBandLimit`; the 1.25 keeps a margin above the measured 0.98 cell, so that new nightly seeds do not fail on it); the dilation stays at `0.40 d`.


---

## Feature-Preserving Mitered Offset (`MeshMiteredOffset`)

- **Experimental:** needs `#pragma warning disable G3EXP005` (see the README).
- **Namespace & class:** `gs.MeshMiteredOffset`
- **Paper:** Cao et al., *"Feature-Preserving Offset Meshing"* (arXiv:2412.15564 / ACM TOG, SIGGRAPH 2026).
- **Modes (`OffsetModes`):**
  - `Outward` / `Inward`: mitered offset or inset of a closed, positively oriented solid (including hollow solids with cavities; open, inconsistently oriented, or inside-out inputs fail with `NotClosed` / `InsideOut`). Deep insets that consume the solid cleanly return `OffsetStatus.Empty`.
  - `DoubleSided`: symmetric thickening of an open CAD sheet, shell, or unwelded triangle soup by `±Distance` (total thickness `2 * Distance`) into a closed solid. Open boundary rims are closed with **flat caps** perpendicular to the sheet, so rim wall vertices sit at distance `[0, Distance]` from the input sheet along open boundary edges.

    For closed solids that neither overlap nor touch along an edge the result is the `Outward` offset minus the `Inward` one, also beside open sheets in the same mesh; only where the rounding refuses that (seen at a distance of about 1/1000 of the diagonal) can a corner tip of up to `MiterLimit * Distance` remain.
- **Guarantees & limits:**
  - Keeps planar faces strictly planar and extends convex creases/corners to the intersection of the shifted planes (clamped by `MiterLimit` in `[1, 1e4]`, default `4.0`, via exact bevel half-spaces on acute edges and corners of arbitrary valence).
  - Welds vertices by exact position (unwelded STL soups work identically), orients open manifold sheet components consistently in `DoubleSided` mode, and runs in a power-of-two working frame centered per-axis only where subtracting the box midpoint is IEEE-exact for every used vertex (#2214; `2^k` scalings are bit-for-bit identical in the IEEE-754 normal range, while coordinates with `|v - origin| < 2^(scaleExp - 1022)` underflow in `ScaleB`).
  - **Slit on a one-sided sheet (#3930):** on a sheet that no orientation suits, eg a Moebius strip, a result can keep a thin slit from its surface down to the sheet and still be a `Success`. `SlitToSheet` is then true: the middle of some inner edge is closer to the result than 0.95 `Distance` (near the open rim: than half its distance to the rim). It is false for every other sheet and mode.
  - **Solids touching along an edge (#1956):** Outward offsets the input as the union of its solids: where parts touch along an edge shared by more than two faces, each solid keeps the miter wedge of its own convex edge there, also when an exterior gap at the edge is wider than 180 degrees. Parts touching at an edge with all gaps below 180 degrees are not affected. Inward and DoubleSided are unchanged.
  - **Rounding bound & distance verification:** With `SafeRounding = true` (default), `RoundingMaxDisplacement` is tied to `Distance` (`min(1e-5, 0.05 * Distance / diag)`), and every result vertex's distance to the input is verified after the boolean (and after any world-coordinate repair) to lie within `[0.95 * Distance, MiterLimit * sqrt(3) * 1.05 * Distance]` (with boundary-rim vertices in `DoubleSided` exempted up to `1.10 * Distance` from open boundary edges); violations fail closed with `OffsetStatus.Failed`. Where the mitered offset refuses, `gs.MeshOffset` is an alternative that rounds the edges instead (the refusal message of `Outward` and `Inward` says so; nothing switches automatically). At small relative offsets see the next bullet. The world-coordinate result is verified closed, 2-manifold, positively oriented, and free of degenerate triangles and crossing self-intersections (exact touching contacts where offset walls meet are split into manifold pairs and counted in `Contacts`; crossing checks respect `SolidBooleanPipeline.FinalCheckPairCap`).
  - **Self-overlapping & nested inputs:** In `Outward` and `Inward` modes, closed inputs with overlapping components or nested same-orientation shells (winding number `>= 2`) are resolved once via exact `ExactMeshBoolean` self-union (cells with winding `>= 1` become the solid) before offsetting, or refused with `InvalidInput` if unresolvable; legitimate inward-oriented cavities (winding `0`) are preserved.
  - **Repair retry (#2641, `RepairRetryOrders`, 0 to 3, default 0):** the rounding repair of the exact boolean is chaotic in its edit order: where it ends with 1 to 5 degenerate triangles (no intersection, no contact, no effort-limit stop), another order (largest triangles first; the other collapse direction first; both) is often clean. With `RepairRetryOrders > 0` the repair is run again from the saved exact result with those orders and the first clean result is taken; off, the output is bit for bit as before, and a retry never changes an input that succeeds. It hides the dependence on input order and frame, it does not remove it.
  - **Orders of the last run (#2764):** after a refusal the offset runs once more with every stage of the rounding repair. Where 1 to 20 degenerate triangles are left there and nothing else, that run also tries the three other orders, each from the saved exact result, and takes the first clean one. They run side by side, each on a copy of the mesh, and the result does not depend on which ends first. Its search for joint moves also goes on for longer. An offset that succeeds before the last run is not affected; a refusal can take up to three more repairs.
  - **Repair retry, cost and bound (#2641):** with the option on, each boolean keeps a copy of its exact result before the repair (memory and copy time, also where it succeeds), and the retries cost up to three more repairs on a refusal only. An accepted retry is a clean repair of the same exact result, so it moves vertices by at most the repair's drift bound (`MeshRoundingRepair.MaxLength`) and the volume differs from the unrepaired result's by at most that bound times its area (pinned by a test).
  - **Needle edges (#2363):** with `SafeRounding`, an input with edges of length at most `min(1e-7 * diag, 1e-3 * Distance)` whose offset ends in `Failed` runs once more with those edges collapsed, because slivers that fold back over such an edge leave a notch in the offset.

    The run is skipped where a spike, strut or speck, or a sheet whose two sides have the same triangles, would vanish; otherwise it doubles the time to a refusal. Its distances are verified against the collapsed input, at most `1e-3 * Distance` from the original. An input that succeeds without this run keeps its result; if the run refuses too, the refusal before it stands.
  - **Small offsets (#2145):** the offset first runs without it. Only when one of its exact booleans refuses with `RoundingNotClean` and `Distance < 1e-4 * diag`, it runs once more with a rounding that treats a triangle as degenerate below at least about `1e-4 * Distance^2` (the repair scales by the diagonal of the component or result, at least the input's), not `1e-12 * diag^2`. This keeps the `Distance`-wide strips and `Distance x Distance` corners that the coplanar cleanup (`SimplifyFlatRegions`) merges afterwards.
    - The repair's tiny-component removal scales with it in that run, so a small closed component of the exact result is kept and judged by the final check, which keeps `NotCleanReason`'s `1e-12 * diag^2`.
    - Every result the first run gives is unchanged, bit for bit; only its refusals change.
    - Last run (#2642): only where a run before refused with `RoundingNotClean` because of removed solids alone (nothing else left), one more run accepts them if each is at most `1e-5 * Distance` thick (`AcceptThinRemovedThickness` of its booleans); the result is still verified, and an empty `Inward` result of this run is refused as before.

      The offset is then a `Success` whose solid lacks those slivers: `AcceptedRemovedVolume` (in the units of the input) and `AcceptedRemovedComponents` report them (output fields, both 0 unless the result is a `Success` that accepted something). Results of the earlier runs are unchanged. Known limit: slivers a few percent thicker than the bound stay refused.
    - Known refusal (#2641): an `Inward` offset can leave a crumb where the solid is just thicker than `2 * Distance`. If it is thicker than `1e-5 * Distance` but thinner than `RoundingMaxDisplacement`, the rounding cannot guarantee its shape, and the offset is refused with `RoundingNotClean` ("kept that the bound took as thin", or "resolvable component removed"). A slightly larger or smaller `Distance` removes the crumb or makes it thick enough.
    - The status is the same in every frame, and a scaling by `2^k` gives the same result bit for bit. The triangle count after the cleanup can differ between frames (the star prism at `1e-5 * diag`: 430, 136 or 142 triangles).
    - The second run repeats the whole offset, so an input refused by the first run costs more: the star prism at `1e-6 * diag` takes 1.65 s, was 0.38 s; up to about 8 times as long in the measured cases.
  - **Limits of small offsets,** in `Distance / diag`, with `SimplifyFlatRegions = true` (the default), the same at any scale and at UTM coordinates (above the floor of 1024 ulp of the world coordinates). Measured in steps of a quarter decade; the box rows are tested:

    | Part | Smallest `Distance / diag` |
    |---|---|
    | Box, axis-aligned or rotated about one axis | 1e-9 |
    | Box in a general rotation | 3.2e-6 |
    | Needle tet / star prism / thin star prism | 3.2e-6 / 5.6e-6 / 1.8e-5 |

    Below its limit, the offset of an acute part (or of faces planar only up to rounding) keeps slivers under `1e-12 * diag^2`. It is refused with `OffsetStatus.Failed`, and `Error` names this cause (or a small closed component of the result). `SafeRounding = false` returns the exact unrounded boolean, still checked against the distance bound.
  - **Sliver policy:** Uncancelled degenerate or sliver triangles (aspect ratio below `1e-12` or zero exact prism volume) are refused with `InvalidInput` across all modes (`Outward`, `Inward`, and `DoubleSided`), preventing silent cracks or dropped sliver components; isolated coincident-vertex triangles are ignored.
  - **Thin blades (#2062):** the tip of a thin wedge, the rim of a thin sheet and a knife edge are offset like every other edge, down to a tip of about 1e-11 of its length: an edge whose miter is longer than `MiterLimit` ends in a bevel at `MiterLimit * Distance`, and so do the corners at its ends (thinner tips are refused as `InvalidInput`, sliver triangles).

    The same holds for a thin slit or cavity of that shape with `Inward` and `DoubleSided`. If the offset is refused with these joins, it is computed once more without them, so such a refusal takes about twice as long. Derivation: [MITERED_BLADE_JOINS.md](../internal/design/MITERED_BLADE_JOINS.md).
  - **Input order (#2764):** the work mesh is renumbered by coordinates before anything is built, so the result does not depend on the order of the input vertices and triangles or on the rotation of a triangle's vertex list; one solid then succeeds or is refused the same way in every order. Face provenance keeps the caller's order instead. Known limit: the convex-inset fast path of an `Inward` needle cone with 128 slices falls back in the canonical order (#2842).
  - **Coplanar cleanup (`SimplifyFlatRegions`, #2080):** enabled by default (`true`). After the exact boolean and distance verification, removes redundant vertices inside flat offset faces and along straight creases between two flat faces (then applies exact intra-patch Lawson flips), under a deterministic linear work budget (`max(65536, 64 * tris)`). Setting `SimplifyFlatRegions = false` skips the pass and returns the raw boolean triangulation.
    - *Guards & rollback:* boundary, non-manifold, touching-contact (#1956), and non-sliver sharp foldback (`n0·n1 < -0.5`) vertices/edges stay locked, surviving vertices never move, flat patches keep a fixed seed plane within `planTol = min(1e-6 * d, 1e-8 * max(1, diag))`, and straight creases use `lineTol = min(1e-5 * d, max(4 * planTol, 1e-8 * max(1, diag)))` in the working frame.

      Candidates are verified closed, volume-consistent, within the distance contract, and clean including self-intersections when `SafeRounding = true` (`SafeRounding = false` skips the candidate self-intersection check, leaving only the foldback lock).
    - *Targeted lock-and-retry (#2345):* when `SafeRounding = true` and a simplified candidate fails only with localized self-intersections (up to `SolidBooleanPipeline.FinalCheckPairCap` pairs), the offending triangles' 1-rings are locked and the pass retries up to 2 times within the same work budget before rolling back to the unsimplified boolean result.
  - **Scale & cost limits:** `Distance` must lie within `[1e-12, 1e6 / MiterLimit]` of the mesh extent (extent in `[2^-900, 2^900]`) and above world floating-point resolution (`>= 1024 * ulp(maxCoord)`).

    All offset polyhedra enter one exact boolean arrangement: when `Distance` exceeds local feature radius on a finely tessellated sharp feature (for example, `Inward` on a sharp cone tip), $O(n)$ prisms mutually intersect around the tip and runtime grows roughly cubically with slice count (#1806: a cone of radius 1, height 3 and tip radius 0.01 inset by 0.05 takes about 0.75 s at 8 slices, 6 s at 16, 21 s at 24 and 50 s at 32, with 25 thousand to 1.5 million arrangement pieces).

    `MaxPieces` (default 0, no limit) caps the pieces of that boolean: above it `Compute` refuses before the triangulation with `OffsetStatus.BudgetExceeded` and no result (the 32-slice cone with `MaxPieces = 300000` within about 1.5 s); at 0 nothing changes.

    An `Inward` inset of a convex solid skips that arrangement (#1806): it is the intersection of the face planes moved inward by `Distance`, computed directly, so the needle cone above takes about 1 ms at 8 slices, 7 ms at 32 and 0.3 s at 512 instead of 50 s at 32; the solid is the same within a thousandth of `Distance` (the weld) and the tolerance, not bit for bit, the triangulation is one face per plane as a fan (the cone at 16 slices: 30 triangles, was 40), and the `MaxPieces` budget does not apply to it.

    Convex means every vertex on the inner side of every face (exact `Orient3d`) or, for the outer-side hits, outside it by at most a tolerance of the larger of 1e-6 `Distance` and 64 ulp of the largest world coordinate (a generator's cone, a rotated or UTM-shifted box: `Distance` may be as small as 1024 ulp of the world coordinates, so the input's own rounding can be many ulp), capped at 1e-2 `Distance`.

    Faces of one coplanar patch share one plane when the patch is flat within that tolerance; a bulging patch gets one plane per face, so the inset is never deeper than the general path's by more than tau plus the weld of a thousandth of `Distance` (every result vertex must be at the distance `Distance` from the input within that, and every input vertex of a plane's faces within `Distance` of its shifted plane; a result that is deeper or shallower than that falls back to the general path).

    The soundness argument: the general path's shell for such an input is the fast path's plus wedges at the reflex edges of at most that depth, so the two insets differ by that much, and the polytope's vertices within a thousandth of `Distance` are welded (they scatter by the input's noise where many nearly concurrent planes meet at an apex); both are far below the 5 % of `Distance` that the rounding repair may move a vertex and the 5 % window of the distance check every fast result passes, and a nearly convex input can get another triangulation than the general path would give (one fan per plane) for the same solid within those bounds; an input with a deeper reflex edge, an open or inside-out one, one with more than about 4 million face-by-vertex tests, or a result that fails the closed / manifold / distance checks takes the general path as before, and where many polyhedra overlap in one place (a non-convex needle tip, a bore or gap narrower than `Distance`) the cut lines inside them are left out before their crossings are made, so the pieces grow about with the result and not cubically.

    The exact boolean classifies its patches with the patch-level cell graph (#2040: one anchor ray per connected component instead of one winding ray per patch, the same result bit for bit), about 1.3 to 1.4 times faster on a smooth non-convex solid (the cube sphere of 16 edge vertices inset by 0.1: 25 s to 17 s); the arrangement of the overlapping prisms, about 800 pieces per input vertex, remains the cost of such inputs in `Outward` and `Inward`.

    In `DoubleSided` mode on closed meshes where smooth interior regions qualify (manifold vertices with normal cone `n_i · n_avg > 0.70`, no bevel clamp or endpoint-plane clip, distributive union-group product `<= 8`, and net-positive strictly-interior face yield so border rings cannot inflate prism count), `MeshMiteredOffset` builds shared-wall bisector-cap cells (#2299, #2464) with bit-exact wall cancellation before `ExactMeshBoolean`, cutting smooth closed `DoubleSided` solids (spheres, icospheres, tori) from hundreds of thousands of pieces often down to 2 patches and speeding them up roughly 8x–60x.

    Open sheets (the main `DoubleSided` use case) and sharp/low-yield meshes do not engage bisector caps and stay bit-identical to the standard prism/wedge/corner path with no speedup.

    Where bisector caps engage, the output changes relative to the overlapping-prism path: off-plane notch facets (3.3e-6 to 2.7e-4 of area on spheres in the legacy path) disappear, volume changes by 1.5e-7 to 1.5e-5 relative, and Hausdorff distance changes by up to 0.016 `Distance` while every result passes the sampled containment oracle.

    Not a hole-filler for broken solids with missing faces: use `MeshRobustRepair` or `MeshAlphaWrap` when gaps must be sealed instead of thickened.
  - **Certified octree drop (#2363):** `Inward` proves `OffsetStatus.Empty` for a solid that the inset consumes entirely and drops primitives that the octree covers with certified cells (cells within `0.992 * Distance` of the input surface, and cells wholly inside the solid or wholly outside it that do not touch the surface), replacing them with disjoint axis-aligned cuboid fillers.

    Every certificate is exact (`ExactInterval` bounds, exact winding classes), so the result is the same solid, but its triangulation and the last-bit rounding of its vertices may differ from the path without drops (15 of 1354 test cases).
  - **Octree safety (#2363):** the inward proof runs after the winding pre-check, so inside-out and self-overlapping inputs keep their refusal and resolution; a thin-blade rim corner lost after a drop retries without drops, so a filler never hides the gap. The outward timeout cliff is not solved by it.
  - **Saddle contract (Contract A):** At saddle and mixed vertices, `MeshMiteredOffset` targets **Contract A** — *"the smallest valid miter fill that contains all prisms and wedges"* (in the Aurenhammer & Walzl 2016, *DCG* 56(3), Def. 3.1 / Thm. 3.3 lattice $[\Sigma^-, \Sigma^+]$: equal to $\Sigma^-$ wherever $\Sigma^-$ covers all prisms and clipped wedges, and the smallest valid fill containing them at alternating 3-ridge/3-valley saddles where $\Sigma^-$ trims prism corners).
    - *Conformance:* Closed `DoubleSided` interior vertices via `#2424` bisector caps already satisfy Contract A on all measured saddles.
    - *Where today's output deviates:* Open-mesh saddles (e.g., `DoubleSided` open sheets) and non-`#2424` vertices on the legacy construction (`emit_vertex_corner_clipped`, intersecting $\bigcap_p H_p$) still deviate: on positive-Voronoi-ray saddles (`1.39e-8` to `1.17e-12` $q^3$ on `WaveSheet24`) and mixed convex/reflex vertices (`3.4e-7` to `1.1e-6` work volume on `CubeSphere16_Out` / `SeededSolid`), $\bigcap_p H_p$ omits the reflex-crease miter pockets above `Distance` belonging to $\Sigma^-$ (while still covering the $d$-band).

      Adding those pockets and aligning open-mesh saddles follow later ([MITERED_OFFSET_STRATEGY.md][o4] §8.8.9).
- **Strictly-convex Voronoi-cone corners (C1):** Applies at Tier-1 vertices (strictly convex interior manifold vertices with multi-face patches planar within `64 * ulp(M)`, no reflex/intra-patch-reflex or non-manifold edges, and no bisector caps). Builds a Voronoi-cone cell (`P_v`) snapped to `ExactPosKey` with exact cap guard (`unsnapSlab == 0`), failing closed to legacy.

  Clip/snap accuracy is `clipEps * d`; unrounded `SymDiff <= 8 * ulp(M) * area` (default `SafeRounding <= 2.41e-11 * area`), oracle PASS, non-C1 paths bit-identical, and `CubeSphere8-16` / `N2114` pieces drop 25.7–37.1 % (1.43–1.77x faster).
- **Empty result:** an `Inward` inset that consumes the whole solid gives `Status == Empty` with an empty `Result`, and `Compute()` returns **true** for it (a valid outcome of an inset). `MeshOffset` reports the same situation as `Empty` with `Compute()` **false**: test the status, not only the return value, when both are used (#1786).
- **Example:** [MiteredOffsetExample.cs](../examples/MiteredOffsetExample.cs); comparison with SDF/certified offsets: [Tutorial 4](tutorials/04-booleans-and-offsets.md)

---

## Contour Lofting (`ContourLoft`, `ContourLoftStack`)

### Single-Pair Band Lofting (`ContourLoft`)

- **Namespace & classes:** `g3.ContourLoft`, `ContourLoftResult`, `ContourLoftTriangle`
- **Input / mutability:** Two closed contours in parallel planes; outputs a triangulated band (optionally capped via `QualityMesh2` into a closed solid).
- **Guarantees & limits:** Finds the globally optimal band over all start correspondences (minimum area, maximum volume, or custom cost), with optional per-triangle admissibility checks (such as `ContourLoft.NotSteeperThan(spec)` for exact slope certification). Returns `NoAdmissibleBand` with the exact minimum violation count when no admissible band exists, and verifies freedom from self-intersections (`SelfIntersecting`).
- **Limits:** `m * n <= MaxCells` (`2^22` default); scale-invariant under power-of-two scaling; `NormalizeForCost` helps for horizontally offset similar contours; planar caps require coordinates below `1e70` and height-to-width ratio below `~1e5` (otherwise `CapFailed`).

### Multi-Slice, Multi-Contour Stacks (`ContourLoftStack`)

- **Namespace & classes:** `g3.ContourLoftStack`, `ContourLoftStackResult`, `ContourLoftStackStatus`, `ContourLoftGroupInfo`, `ContourLoftGroupKind`
- **Input / mutability:** Stack of parallel slices with arbitrary outer contours and holes; outputs one closed, manifold, outward-oriented mesh with `CapEnds = true` (default `false`: the ends stay open), verified exact-self-intersection-free (never returns a self-intersecting mesh).
- **How branching & merging work:** Overlapping contours across consecutive slices are matched via exact constrained Delaunay overlay. One-to-one pairs form stage-1 bands; one-to-many branches and many-to-one merges are tiled through composite contours joined by zero-width bridges at an intermediate plane (`BranchFraction`, default `0.5`). Unmatched contours cap off (appear/vanish), and holes loft into tunnels.
- **Saddle geometry:** By default, bridged branches produce a ridge/crease at the bridge plane height (Meyers, Skinner & Sloan 1992). Enable opt-in `LoweredSaddle` (for contained groups without holes) to build a lowered roof over the crotch region instead.
- **Statuses:** `InvalidInput`, `CrossingContours`, `Unsupported` (island inside a hole in a branching/merging group, or a contour ending while its hole continues), `BridgeNotFound`, `NoAdmissibleBand`, `BandFailed`, `SelfIntersecting`, `CapFailed`, `InvalidCost`, `TooLarge`. Serial and deterministic.
- **Example:** [ContourLoftExample.cs](../examples/ContourLoftExample.cs)
- **Further reading:** [CONTOUR_LOFT.md](../internal/design/CONTOUR_LOFT.md), [ContourLoftBenchmark README](../../benchmarks/ContourLoftBenchmark/README.md)

---

## TPMS Lattices (`TpmsLattice`)

- **Namespace & class:** `g3.TpmsLattice`
- **Input / mutability:** Generates a new closed, manifold `DMesh3` inside an axis-aligned box or closed mesh domain.
- **Capabilities:** Supports gyroid, Schwarz P, Schwarz D, Neovius, I-WP, and Lidinoid surfaces as sheet or skeletal solids, sized by volume fraction or sheet wall thickness. Supports linear period grading, hybrid blending of two lattice types across a plane with a sigmoid transition, and dyadic enclosure grids.
- **Guarantees:** Returns `Ok` only when the generated mesh is closed, manifold, and passes the exact self-intersection check (unless self-intersection verification is explicitly disabled).
- **Certificate on the returned coordinates:** the check runs after the transform to world coordinates (`Origin + Rotation * v`), on the mesh that is returned. Its rounding moves a vertex by up to about an ulp of its world coordinates; far from the origin, where that ulp approaches the cube (`CellSize / Divisions`), triangles collapse or cross and the result is `NotClean` or `SelfIntersecting` instead of `Ok` (#1569: `Origin` near `1e13` with 32 cubes per unit period). No a-priori bound replaces the check: it would need the smallest separation of non-adjacent triangles, which the exact check does not compute. The certificate runs once per grid attempt, as before, with no extra pass, so a run whose first grid is clean costs nothing extra. Because the returned mesh is what is certified, the grid-shift retry on degenerate triangles can now also fire on degeneracy that the rounding causes (a far origin then tries every shift before `NotClean`), and a lattice-frame sliver that the rounding makes non-degenerate is accepted without a retry; volume and wall thickness are measured in the lattice frame, before the transform.
- **Thin sheet walls:** marching cubes needs a wall of about two cubes. For plain constant-fraction `Sheet` lattices (without `Enclosure`, a hybrid `SecondType`, or `VolumeFractionAt`) whose estimated wall thickness is below 2 grid cubes, marching cubes runs first even when `TwoLevelSheet` is `false`. Its result is kept bit for bit when it is accepted (`Ok`), has no more solid bodies than the domain has bodies, and realizes a volume fraction within 5 % of the requested one; otherwise `TwoLevelMarchingTetrahedra` also runs (at the cost of one extra pass). When marching cubes returned `Ok`, the better result is kept (first fewer loose parts, then closer volume fraction). When marching cubes returned `NotResolved`, the `TwoLevelMarchingTetrahedra` result is returned only if it passes the same acceptance rule (within 5 % of the requested volume fraction and no more solid bodies than the domain has bodies); otherwise `Status` stays `NotResolved` with no mesh, and `Message` reports the better attempt's volume fraction and loose parts plus the `Divisions` for a wall of at least 2 cells. `TwoLevelSheetUsed` reports which path produced the returned mesh; `TwoLevelSheet = true` forces `TwoLevelMarchingTetrahedra` directly (including for thicker walls or `VolumeFractionAt`) and keeps `Status = Ok` even outside the acceptance rule, but populates `Message` with the volume fraction, loose parts, and suggested `Divisions` when a plain constant-fraction sheet falls outside that rule. `ComponentCount` reports edge-connected closed shells (including interior cavities), and `LoosePartCount` reports separate solid bodies beyond the main one (positive-volume shells minus one; interior cavities are not counted, while separate bodies of a disconnected `DomainMesh` are counted). On marching cubes, a plain Sheet that realizes less than `TpmsLattice.SheetRefusalRatio` (0.5) of the requested fraction returns `Status = NotResolved` and no mesh (`RealizedVolumeFraction` and `Message` stay set).
- **What `TwoLevelSheet` gives on a refused domain (#2658):** on 8 Thingi10K domains that a plain gyroid Sheet refused as `NotResolved` (request 0.3, 12 divisions), `TwoLevelSheet = true` returned `Ok` with a clean mesh in under 1 s in all 8. It has no refusal ratio: the realized fraction was 0.07 to 0.9 of the request (at least 0.5 in 5 of 8), so check `RealizedVolumeFraction`.
- **Domain without a lattice (#2658):** a `DomainMesh` so thin relative to the cube that the grid evaluates no cube in it (`CellsEvaluated` 0) gives no triangle: `Status = ContouringFailed`, `Message = "the lattice is empty in this domain"`, no mesh; a plain Sheet, which lost all of its wall there, is `NotResolved`. Use a smaller `CellSize` (or more `Divisions`). Real-data run on Thingi10K: all five ids checked (domain volume below 0.003 of the cube of its diagonal, cell = diagonal / 12) were this.
- **Realized volume fraction (#2658):** the marching-cubes surface loses material where the lattice is thinner than about two cubes (see Thin sheet walls above), so `RealizedVolumeFraction` stays under the request. Sheet gyroid, request 0.3, a sphere domain four periods across (procedural): 0.16 at 8 divisions, 0.29 at 12, 0.30 at 16 or more; the skeletal gyroid 0.26, 0.29 and 0.29 to 0.30. On Thingi10K domains at 12 divisions (period = diagonal / 6) the median is 0.79 of the request, of the 420 sheets that return `Ok` (87 of 509 are refused as `NotResolved` and 2 as `ContouringFailed`, so the median is over the survivors); thin parts of real domains are the likely cause, not tested.
- **Outside the domain (#2658):** for marching cubes with a constant level (no `TwoLevelSheet`, graded level, `PhaseMap` or hybrid) the clip is `max(lattice, domain distance)` with both terms 1-Lipschitz, so a vertex on a grid edge lies outside the domain by at most half a cube (`F(x) <= (h^2 - D^2) / (2h) <= h/2` for node values differing by `D <= h`).
- **Outside the domain, other modes and measured worst (#2658):** `TwoLevelSheet` (tetrahedra: a vertex can lie on a face diagonal, about 0.71 cube) and a position-dependent level (breaks 1-Lipschitz) have no stated bound. The two Snap of the sliver guard (below 1/128 cube) come on top. Measured worst: 0.21 cube on a tilted L-shaped prism (reflex edge; smooth domains below 0.01 cube, `TpmsLatticeDomainCutTests`) and 0.48 cube for skeletal Schwarz-D on sampled vertices of Thingi10K domains.
- **Enclosure margin:** the enclosure level is half a cube diagonal plus the proven pad (about 0.87 h in the normalised field), so the solid grows by a margin that falls with h, and the result fills the box grown by `IsoValueUsed` on every side.

  When it fills at least `TpmsLattice.EnclosureRefusalFraction` (0.99) of that grown box (volume / grown-box volume, independent of the box size; `RealizedVolumeFraction` is relative to the box itself and can be above 1 for a lattice that is still fine), the margin has swallowed the voids and the result is the solid box, not a lattice: `Status = NotResolved`, no mesh, `Message` names `MinDivisionsForEnclosure`.

  `EnclosureFractionEstimate(divisions)` gives that filled part without contouring and `MinDivisionsForEnclosure()` the smallest power-of-two `Divisions` whose estimate is at most `EnclosureEstimateTarget` (0.9): an estimate (the periodic average of the lattice, within about 0.02 below to 0.08 above the contoured value on the cases tested; a Gyroid sheet of 30 % at 16 / 32 / 64 divisions fills 1.00 / 0.70 / 0.49), NaN or 0 for a hybrid, a graded cell size, `VolumeFractionAt`, a `DomainMesh` or a cube that is not dyadic.

  A refusal turns a previous `Ok` into `NotResolved` for these inputs; raise `Divisions` (or use `TwoLevelSheet` for a sheet).
- **Example:** [TpmsLatticeExample.cs](../examples/TpmsLatticeExample.cs)
- **Same bits on every runtime (field):** the field `TpmsLattice.Evaluate` uses the correctly rounded `CoreMath` sine and cosine, not the platform libm (#1577, #1590), so a lattice with the built-in field has the same vertex bits in the browser (WebAssembly), on Windows and on Linux.

  The grade of `LinearGrade` (`CoreMath.Log` in its phase) and the weight of `SigmoidBlend` (`CoreMath.Exp`) are covered too, and the field is in the determinism proof scope ([DETERMINISM_PROOF.md](../internal/design/DETERMINISM_PROOF.md) section 5.6; pinned hashes in `TpmsDeterminismTests`).

  Not covered: every delegate you pass (`PhaseMap`, `VolumeFractionAt`, a `TpmsBlendWeight` of your own) and the distance to a `DomainMesh` (outside the proof scope; it uses the correctly rounded `CoreMath.Atan2` but is not proved). The grid nodes read their sines and cosines from per-axis tables; that is only a speed-up (`TpmsAxisTableTests` compare it with the direct path bit for bit).

  A graded lattice keeps the value of each node once (8 bytes a node, 32 MB at most, only up to 2^22 nodes per grid attempt; a larger grid evaluates directly: the same bits, slower).
- **Further reading:** [TPMS_LATTICE.md](../internal/design/TPMS_LATTICE.md), [TPMS_GRADED_CELL.md](../internal/design/TPMS_GRADED_CELL.md)

---

## Walls Thinner Than a Cell (`TwoLevelMarchingTetrahedra`)

- **Namespace & class:** `g3.TwoLevelMarchingTetrahedra`
- **Input / mutability:** A field `Field` (g), a half width `HalfWidth` (w, or `HalfWidthF` per position), an optional `Domain` field (d, negative inside), `Bounds` and `CellSize`. Generates a new `DMesh3` of the solid `{|g| <= w}` cut to `{d <= 0}`.
- **When to use:** The wall is thinner than about two grid cells (sheet lattices, shells, the band between two offsets of a smooth surface). `MarchingCubes` or `DualContouring` on the single field `|g| - w` see a wall only where a grid node falls inside it and return fragments.
- **How it works:** The two sides are contoured as the two levels `g = +w` and `g = -w` on a grid of five tetrahedra per cube, with g, w and d interpolated linearly in each tetrahedron. The result is the exact boundary of the solid of those piecewise linear functions.
- **Guarantees:** In a tetrahedron the two sides are planes that cannot meet, so both are kept at any thickness above zero that the field's values can carry (a half width below their rounding throws); pieces of different tetrahedra have disjoint interiors, so the mesh has no self-intersections by construction; it is closed where the solid stays inside `Bounds` (with `SliverGuard` on).

  These are arguments about the construction; `MeshRobustRepair.NotCleanReason` is the certificate of a result. One field evaluation per grid node. Parallel field evaluation equals serial bit for bit; power-of-two scales give the same mesh bit for bit.
- **Limits:** No topology guarantee against the true level sets (it sees what the grid resolves of g, not of the wall). Triangles can be slivers where the wall is thinner than about 1/500 of a cell at a rim; `SliverGuard` (planes kept off grid nodes) and `RimGuard` (the domain's cut kept off the wall's crossings on grid edges) remove the other cases by moving node values slightly, so check `MeshRobustRepair.NotCleanReason` where a clean mesh is required. About 2.5 times the triangles of marching cubes on the same grid.
- **Example:** [TwoLevelMarchingTetrahedraExample.cs](../examples/TwoLevelMarchingTetrahedraExample.cs)
- **Further reading:** [CONTOURING_SDF_SUBGRID_2026-11.md][o3] (measurements), [TPMS_LATTICE.md](../internal/design/TPMS_LATTICE.md) section 10, [benchmarks/TpmsLattice](../../benchmarks/TpmsLattice/README.md)

---

## Multi-Plane Slicing and Overhang Analysis (`MeshSlicer`, `OverhangAnalysis`)

- **Example:** [MeshSlicerAndOverhangExample.cs](../examples/MeshSlicerAndOverhangExample.cs)
- **Multi-plane slicing (`g3.MeshSlicer`):** Slices a `DMesh3` along an arbitrary `SliceDirection` (default `+Z`) at explicit `SliceHeights`, uniform `SliceCount`, or midpoint `SliceStep`. Uses an `O(N log N + N log L + K + sum(R_l^2 * V_l))` interval sweep and ring nesting with parallel chunk processing (`Parallel = true`) that is bit-identical to serial.
- **Symbolic perturbation & edge-ID stitching:** Vertices are normalized by an exact power of two (`2^k` bit-identical across extreme scales) and classified with `h >= h_k` above / `h < h_k` below, eliminating double edges and open loops on horizontal faces and on-plane vertices. Segments stitch by mesh edge ID and nest via exact `ExactPredicates.Orient2d` winding into `GeneralPolygon2d` slices (CCW outer rings, CW holes, islands in holes separate).
- **Statuses & caps:** Open boundaries, unwelded soups, and non-manifold edges emit `OpenChains` and return `MeshSlicerStatus.OpenOrNonManifoldSlice`. Separate bodies that lie inside, overlap, or duplicate each other are returned without boolean union (unite the bodies first if you need merged outlines). Exceeding `MaxSlices` (100,000) or `MaxSegmentsPerSlice` (2,000,000) returns `InvalidInput`. Supports cooperative `Cancel` and instance reuse. Zero platform `libm` calls.
- **Overhang & unsupported minima (`g3.OverhangAnalysis`):** Flags triangles with `dot(n_t, -buildDir) > cos(90° - MaxOverhangDegrees)` using correctly rounded `CoreMath.Cos` (zero platform `libm` calls), optionally excluding flat triangles on `BuildPlateHeight` (`NaN` = auto min height) within `BuildPlateTolerance` (negative = `1e-5` of height span).
- **Islands & local minima:** Groups overhang triangles into edge-connected `OverhangIslands` sorted by descending area and detects `UnsupportedMinima` (isolated vertices and connected flat plateaus strictly above the build plate with no strictly lower edge-adjacent neighbour). Models stored in single precision after rotation can show extra flat-underside minima due to `float` rounding. Reports `OverhangFraction` in `[0, 1]` from normalized-frame areas, supports `Cancel`, and is bit-identical under `2^k` scaling.
- **2D nesting add-on (`g3.Clipper2.Nesting2d`):** Optional `geometry3Sharp.Clipper2` package packs irregular `GeneralPolygon2d` parts (with holes) onto rectangular sheets (`Margin`, `PartSpacing`, `RotationStepDegrees`, `MaxSheets`). Stage A tries free placed-box corners (no Clipper calls) using per-sheet corner lists and a box grid; Stage B refines with vertex candidates (`MaxCandidatesPerOrientation` and `MaxPlacementAttempts` bound Stage B only). `Bevel` is refused; `Round` adds arc-chord padding. See [Clipper2 README](../../addons/geometry3Sharp.Clipper2/README.md).
- **Nesting time:** `MaxPlacementAttempts` does not bound Stage A runtime, though `Cancel` stops the search promptly. Large 90° jobs scale roughly quadratically; small rotation steps (e.g. 5°) on distinct parts remain slower.

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/CONSERVATIVE_MC_AUDIT.md

[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md

[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CONTOURING_SDF_SUBGRID_2026-11.md

[o4]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MITERED_OFFSET_STRATEGY.md
