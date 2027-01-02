# Contouring, lofting and lattices reference

Settings, statuses and measured limits. Back to the [task page](contouring-and-offsets.md).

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
- **Statuses:** `InvalidInput`, `CrossingContours`, `Unsupported` (island inside a hole in a branching/merging group, or a contour ending while its hole continues), `BridgeNotFound`, `NoAdmissibleBand`, `BandFailed`, `SelfIntersecting`, `CapFailed`, `InvalidCost`, `TooLarge`. `PointLimitReached` on a `Success` result: a cap or saddle mesher stopped at its Steiner limit (also on `ContourLoftResult` for its caps). Serial and deterministic.
- **Example:** [ContourLoftExample.cs](../examples/ContourLoftExample.cs)
- **Further reading:** [CONTOUR_LOFT.md](../internal/design/CONTOUR_LOFT.md), [ContourLoftBenchmark README](../../benchmarks/ContourLoftBenchmark/README.md)


---

## TPMS Lattices (`TpmsLattice`)

- **Namespace & class:** `g3.TpmsLattice`
- **Input / mutability:** Generates a new closed, manifold `DMesh3` inside an axis-aligned box or closed mesh domain.
- **Capabilities:** Supports gyroid, Schwarz P, Schwarz D, Neovius, I-WP, and Lidinoid surfaces as sheet or skeletal solids, sized by volume fraction or sheet wall thickness. Supports linear period grading, hybrid blending of two lattice types across a plane with a sigmoid transition, and dyadic enclosure grids.
- **Guarantees:** Returns `Ok` only when the generated mesh is closed, manifold, and passes the exact self-intersection check (unless self-intersection verification is explicitly disabled).
- **Certificate on the returned coordinates:** the check runs after the transform to world coordinates (`Origin + Rotation * v`), on the mesh that is returned. Its rounding moves a vertex by up to about an ulp of its world coordinates; far from the origin, where that ulp approaches the cube (`CellSize / Divisions`), triangles collapse or cross and the result is `NotClean` or `SelfIntersecting` instead of `Ok` (#1569: `Origin` near `1e13` with 32 cubes per unit period). No a-priori bound replaces the check: it would need the smallest separation of non-adjacent triangles, which the exact check does not compute.

  The certificate runs once per grid attempt, as before, with no extra pass, so a run whose first grid is clean costs nothing extra. Because the returned mesh is what is certified, the grid-shift retry on degenerate triangles can now also fire on degeneracy that the rounding causes (a far origin then tries every shift before `NotClean`), and a lattice-frame sliver that the rounding makes non-degenerate is accepted without a retry; volume and wall thickness are measured in the lattice frame, before the transform.
- **Thin sheet walls:** marching cubes needs a wall of about two cubes. `TwoLevelSheet = true` (Sheet style, forces `TwoLevelMarchingTetrahedra` directly) contours the two sides of the wall as two levels of the surface function with `TwoLevelMarchingTetrahedra` (below): walls down to a small fraction of a cube stay connected. Not with `Enclosure` or a hybrid.
  - **Automatic fallback (#4513):** for plain constant-fraction `Sheet` lattices (no `Enclosure`, `SecondType`, or `VolumeFractionAt`) with an estimated wall under 2 grid cubes, marching cubes still runs first even when `TwoLevelSheet` is `false`. Its mesh is kept bit for bit when it is `Ok`, has no more solid bodies than domain bodies, and realizes a volume fraction within 5 % of the request.
  - **When marching cubes fails acceptance:** `TwoLevelMarchingTetrahedra` also runs (one extra pass). If marching cubes returned `Ok`, the better result is kept (fewer loose parts, then closer volume fraction).
  - **When marching cubes returned `NotResolved`:** the two-level mesh is returned only if it passes the same 5 % volume and loose-part rule. Otherwise `Status` stays `NotResolved` with no mesh, and `Message` reports the better attempt's volume fraction, loose parts, domain bodies, and either `Divisions` (only when at most `512`) or advice to use a larger `VolumeFraction` (or a thicker wall / smaller `CellSize` when using `WallThickness`).
  - **Explicit `TwoLevelSheet = true` and outputs:** forcing `TwoLevelSheet = true` keeps `Status = Ok` even outside acceptance, but `Message` can be non-empty on `Ok` with the same volume/loose-part diagnostic. `TwoLevelSheetUsed` reports whether the returned mesh came from the two-level pass (`false` unless `Status == Ok`), `ComponentCount` counts closed shells (including interior cavities), and `LoosePartCount` counts extra positive-volume solid bodies.
  - **Loose-part message (#4640):** whenever `Status` is `Ok` and at least one domain piece has a loose part, `Message` reports the loose part count and share of positive-shell volume (`largest` loose part; cavities are not subtracted), including when `TwoLevelSheet = true` reports an outside-acceptance diagnostic. Loose parts are kept as generated.
  - **Multi-body loose-part grouping:** on domains with several positive-volume bodies, loose parts are counted and weighed per domain piece—merging intersecting, touching within `1e-6` of the domain diagonal, or solid-nested bodies—alongside the overall count beyond the largest shell. When no domain piece has a loose part, `Message` stays empty while `LoosePartCount` keeps the overall count. Bodies closer than a grid cell but farther apart than `1e-6` of the diagonal can be joined by the lattice while still counted apart, which can hide a loose part from `Message` (`LoosePartCount` still keeps the overall count).
  - **Refusal ratio:** on marching cubes, a plain `Sheet` that realizes less than `TpmsLattice.SheetRefusalRatio` (0.5) of the requested fraction returns `Status = NotResolved` and no mesh (`RealizedVolumeFraction` and `Message` stay set).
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
- **Statuses & caps:** Open boundaries, unwelded cracks, and non-manifold junctions emit `OpenChains` and return `MeshSlicerStatus.OpenOrNonManifoldSlice`. Unclear closed-part orientation, a dropped negative-winding region, or a ring crossing introduced by final `double` rounding returns `MeshSlicerStatus.CompletedWithWarnings` with details in `Error`; `TurnedPartCount` reports how many closed parts were reversed. Exceeding `MaxSlices` (100,000) or `MaxSegmentsPerSlice` (2,000,000, including resolved arrangement segments) returns `InvalidInput`. Supports cooperative `Cancel` (including planar graph build/walk) and instance reuse. Zero platform `libm` calls.
- **Seams & turned parts:** Clean single bodies, clean hollow bodies, and bodies whose walls only touch within the ring coincidence tolerance keep the direct fast path unchanged bit for bit. For other meshes, Stage 1 pairs unambiguous bit-equal 3D boundary seams (`-0.0 == +0.0`, zero tolerance, e.g. glTF/OBJ UV seams). Stage 2 turns closed negative-volume parts clearly outside other solids (>= 93.75 % surface outside, counted in `TurnedPartCount`), keeps clear cavities (<= 6.25 % outside) inward, and warns (`CompletedWithWarnings`) on unclear cases; positive parts overlapping a turned host use the same three symmetric answers.
- **Overlaps & flush walls:** Stage 3 resolves crossing, overlapping (including ancestor partial overlaps), same-sign nested, top-level negative, and opposite-sign flush walls (including islands flush with cavity walls) in exact 2D (`w > 0`), carrying merged-ring multiplicities per direction so shared bores stay open. It rounds once to `double` and warns via `CompletedWithWarnings` if a negative-winding region is dropped or if rounding introduces a non-touching crossing.
- **Coincident walls & limits:** Coincident walls (equal up to coordinate rounding) merge into one ring carrying per-direction counts, opposite ones on a cavity wall cancel pair-by-pair, and double-sided shells count once while keeping double-sided cavities. Limits: a turned part lying fully inside another solid counts as a cavity; genuinely open meshes keep their open chains and only get an `OpenOrNonManifoldSlice` warning.
- **Overhang & unsupported minima (`g3.OverhangAnalysis`):** Flags triangles with `dot(n_t, -buildDir) > cos(90° - MaxOverhangDegrees)` using correctly rounded `CoreMath.Cos` (zero platform `libm` calls), optionally excluding flat triangles on `BuildPlateHeight` (`NaN` = auto min height) within `BuildPlateTolerance` (negative = `1e-5` of height span).
- **Islands & local minima:** Groups overhang triangles into edge-connected `OverhangIslands` sorted by descending area and detects `UnsupportedMinima` (isolated vertices and connected flat plateaus strictly above the build plate with no strictly lower edge-adjacent neighbour). Requires outward orientation (an inside-out solid loses its tips); upward-facing floors and vertical walls of closed solids are not reported, while open borders are. Models stored in single precision after rotation can show extra flat-underside minima due to `float` rounding. Reports `OverhangFraction` in `[0, 1]` from normalized-frame areas, supports `Cancel`, and is bit-identical under `2^k` scaling.
- **2D nesting add-on (`g3.Clipper2.Nesting2d`):** Optional `geometry3Sharp.Clipper2` package packs irregular `GeneralPolygon2d` parts (with holes) onto rectangular sheets (`Margin`, `PartSpacing`, `RotationStepDegrees`, `MaxSheets`). Stage A tries free placed-box corners (no Clipper calls) using per-sheet corner lists and a box grid; Stage B refines with vertex candidates (`MaxCandidatesPerOrientation` and `MaxPlacementAttempts` bound Stage B only). `Bevel` is refused; `Round` adds arc-chord padding. See [Clipper2 README](../../addons/geometry3Sharp.Clipper2/README.md).
- **Nesting time:** `MaxPlacementAttempts` does not bound Stage A runtime, though `Cancel` stops the search promptly. Large 90° jobs scale roughly quadratically; small rotation steps (e.g. 5°) on distinct parts remain slower.

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/CONSERVATIVE_MC_AUDIT.md
[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CONTOURING_SDF_SUBGRID_2026-11.md
