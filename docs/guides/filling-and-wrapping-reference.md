# Hole filling and wrapping reference

Settings and measured limits. Back to the [task page](repair-and-wrapping.md).

---

## Hole Filling

- **Namespace & classes:** `gs.MinimalHoleFill`, `gs.SmoothedHoleFill`, `gs.LiepaHoleFill`, `gs.BiharmonicHoleFill`, `gs.AutoHoleFill`, `g3.PlanarHoleFiller`, `g3.SimpleHoleFiller`, `g3.MeshBoundaryLoops`
- **Input / mutability:** In-place modification of `DMesh3`.
- **Example:** [HoleFillExample.cs](../examples/HoleFillExample.cs)

| Class | Best for |
|---|---|
| `gs.MinimalHoleFill` | Sharp/creased or developable holes; flips diagonals that would collide with existing outer edges. Checked exactly (`CheckFill`): a fill that cuts the mesh is removed and `Apply()` returns false |
| `gs.SmoothedHoleFill` | Smooth organic surfaces with approximate boundary tangent continuity (solved relative to bounds center). The fill inside the hole (default, below) is checked for folds over the seam and intersections and retried with other edge lengths, then from the `LiepaHoleFill` triangulation (kept if nothing smoother is sound; `FillVertices` is empty then); with `ConstrainToHoleInterior`, `Apply()` else returns false and the mesh is unchanged |
| `gs.LiepaHoleFill` | No new vertices: Liepa 2003 O(n^3) dihedral-and-area dynamic programme (exact for planar/area, per-chord heuristic for 3D minimax dihedral). Loops up to `MaxLoopVertices` (500). Checked exactly (`CheckFill`, O(M) mesh scan per hole): intersecting or folded fills are removed and `Apply()` returns false |
| `gs.BiharmonicHoleFill` | Curved holes needing C^1 tangent continuity (sphere caps, fillets, paraboloids, saddles): `2^k`-normalized isotropic interior remeshing plus re-weighted cotangent bilaplacian fairing (`SparseCholesky`, boundary loop and 1-ring fixed), capped by `MaxFillTriangles` (4096) and exact `CheckFill` rollback |
| `gs.AutoHoleFill` | General-purpose: `MinimalHoleFill`, then `LiepaHoleFill`, then `SmoothedHoleFill` where one declines; `UsedFill` names the filler. A true result does not intersect the mesh |
| `g3.PlanarHoleFiller` | Planar holes (including nested holes, e.g., from a plane cut through a torus) |
| `g3.SimpleHoleFiller` | Fast topological triangulation of a single `EdgeLoop` without shape smoothing |

**Vertex normals:** if the input mesh has vertex normals (`HasVertexNormals`), all hole fillers assign the filled surface's normal to newly added vertices (never zero or an unrelated fixed direction) and leave existing vertex normals unchanged. Meshes without vertex normals stay without them.

A filler that checks its result (`CheckFill`, `SmoothedHoleFill` inside the hole) does not bring the first triangle below the degenerate area of `MeshRobustRepair.NotCleanReason` (1e-12 of the squared diagonal of the mesh bounds) into a mesh; where every triangulation of the loop has one, `Apply()` returns false. A mesh that has such triangles already is filled without this rule. With a `TargetEdgeLength` below the loop's mean edge, `BiharmonicHoleFill` allows them among its refined triangles.

With the default `Minimal`, `MeshAutoRepair` closes every hole it can, also where the minimal fill cuts through the surface. All minimal fills of a pass are then checked in one pass over the mesh, and one that meets another triangle is replaced by the `LiepaHoleFill` fill where there is one.

`MeshRobustRepair` keeps the minimal fills first. Where the repaired mesh crosses itself and the input does not, it repairs once more with the replaced fills and takes that result if it is clean and has the volume of the input. Otherwise the exact step resolves the crossing, as before. The surface around the hole then stays as it was, without the step or dent that an exact cut or the grid leaves there.


`MeshAutoRepair.HoleFillMode = HoleFillModes.Liepa` (opt-in; the default stays `Minimal`) fills loops of 4 or more vertices with `LiepaHoleFill` and falls back to `MinimalHoleFill` where it refuses. Note: `CheckFill` scans all mesh triangles per hole (`O(H * M)` across `H` holes on an `M`-triangle mesh). On the 35 procedural holes of [HoleFillBenchmark](../../benchmarks/HoleFillBenchmark/README.md) the worst seam dihedral of `LiepaHoleFill` is 90 degrees against 173 for `MinimalHoleFill`, at 1.3 against 3.3 ms median; it refuses 2 holes that run over a cylinder rim.

`LiepaHoleFill` never picks a triangle that meets the mesh (`AvoidMeshIntersections`; a bound on its work, `MaxAvoidanceWork` (150M units), ends it for large loops, then only the check of the finished fill decides; on 3,855 holes cut into 320 Thingi10K models, with loops of up to about 500 vertices, that happened twice). `CheckFill` of `MinimalHoleFill` and `LiepaHoleFill` scans the mesh once per hole; `MeshAutoRepair`, `BiharmonicHoleFill`, `MeshRobustRepair`'s wrap step and `WindingContouring` call `MinimalHoleFill` with `CheckFill` off (they check or resolve the result themselves).

Bulk use: the check of `MinimalHoleFill` scans the mesh once per hole, `O(M)` per hole (387 holes of 10 triangles in a 356k-triangle mesh took 0.56 s without the check and 1.77 s with it, on 4 cores); to fill many holes set `CheckFill = false` and test the mesh once at the end (`MeshRepairMetrics.HasSelfIntersections`).

`MeshAutoRepair` with `HoleFillMode.Liepa` does change: `LiepaHoleFill` there now avoids the surround and checks its fill.

`SmoothedHoleFill` (it adds vertices) stays the closest to a removed curved surface: median deviation 0.39 % of the diagonal against 0.68 % for `LiepaHoleFill` and 0.66 % for `MinimalHoleFill`. Choose `LiepaHoleFill` when the loop vertices must stay the only vertices.

The `TargetEdgeLength` of `SmoothedHoleFill` and `AutoHoleFill` is 0 by default: the fill gets the mean edge length of the hole's boundary, so it is the same at every size of the model. Set a length for a finer or coarser fill. Where the edges of a rim differ widely, that mean can be too long or too short for a smooth fill; look at `FillVertices` and `FillEdgeLength`. A finely meshed rim gets a fine fill: the triangle count grows with the square of the number of rim edges (about 150,000 triangles for a square hole with 1,000 rim edges). Set a longer length where that is too much.

At the default settings, a smooth fill that sticks out as a horn is replaced by the faired one of `RefineAndFair` if that stays within 0.25 of the hole's size beyond the rim (`RefinedAndFaired` is then true). A horn is a fill rising more than 0.25 where the surface beside the rim runs nearly flat into the hole, or more than 1 where it does not lean into the hole (the open end of a tube). Otherwise the smooth fill stays. With a `TargetEdgeLength` of your own nothing is replaced.

The open end of a tube is therefore filled with a dome, as a smooth continuation of its walls; for a flat lid set `EnableLaplacianSmooth = false` or use `PlanarHoleFiller`.

With `OffsetDistance`, a fill whose remeshing grows beyond 200,000 triangles, and beyond ten times what a flat fill of the hole and a wall of `OffsetDistance` on its rim need, is ended: the next attempt follows where there is one, else `Apply()` returns false and `FailureReason` says so. A longer `TargetEdgeLength` gives fewer triangles.

Two kinds of fill can take minutes: a fine fill with `OffsetDistance` of a hole with about 1,000 rim edges or more, and a flat hole with another part of the mesh inside its opening.

A hole of 400 or more rim edges inside a flat face is meshed in the plane of its rim at once (`FilledInPlane`): under a second for 1,000 rim edges, where remeshing takes half a minute. This needs the default settings, a rim flat to a tenth of its mean edge, no vertex colours or texture coordinates and at most 2 million triangles (about 3,000 rim edges around a round hole).

For a hole in a flat face, or a missing flat lid, set `SmoothedHoleFill.EnableLaplacianSmooth = false`: the fill then stays in the plane of the rim and still gets triangles of `TargetEdgeLength`. The smoothing can bend a fill out of a flat face. On 929 holes cut into flat faces of 118 real models, 199 fills were more than 5 % of the hole's diameter off, and 2 without smoothing.

- The setting is for holes that you know to be flat. Where the rim is flat but the missing part was not (a cut-off cap or dome), the smooth fill came closer more often: without smoothing 46 of 227 such fills got worse and 19 better.
- `MinimalHoleFill` is the choice for a flat hole that needs no new vertices.

`SmoothedHoleFill.KeepSurroundings` (on by default) keeps every triangle and vertex around the hole.

- Where no sound fill inside the hole is possible (without folds, intersections and triangles of area 0), two rings of triangles around the hole are remeshed. `SurroundingsRemeshed` is then true, and corners and edges next to the hole can be cut off. The rim of another opening near the hole does not change: its vertices keep their places and ids, its edges get new ids.
- With `ConstrainToHoleInterior` such a hole is refused.
- Where no fill inside the hole is possible (eg the hole touches another body) and the one that remeshes the surroundings loses more than a quarter of the part's volume (or 3 % of the cube of the hole's diameter), `Apply()` is false and the mesh is as before; `VolumeChange` tells the loss.
- The same where the fill would pull the mesh around the hole through itself and no other one is possible, as at the sharp edge of a thin wedge: `Apply()` is false, the mesh is as before and `FillCrossedMesh` is true. A crossing from before the fill is no reason to refuse: where the mesh crossed itself there already and it is not sure that the fill added one, `Apply()` is true and `FillCrossedMesh` too, so look at that result.
- `KeepSurroundings = false` always remeshes the surroundings, limited by the same volume guard. On 17 holes of 10 real models this moved the old surface by up to 13 % of the hole's diameter, and the fill was farther from the removed surface on all 17. Neither way was smoother in general (the old one on 8 of 17).
- With `KeepSurroundings = false`, a short `TargetEdgeLength` and large triangles around the hole (more than 10,000 triangles needed with the surroundings, and an edge more than 8 times as long as asked), the fill is made as in the default setting: inside the hole (`ConstrainedFallbackUsed`), and with the surroundings only where that is not possible. Smoothing such large triangles widens the gap, so the fill would lie farther from the lost surface, and it took minutes. Not with `FallBackToConstrained = false`.
- With `OffsetDistance` the surroundings are remeshed, and only where that gives no sound fill is the fill made inside the hole (`FallBackToConstrained`).
- The smoothing undoes most of an offset: with the default settings the fill of a flat hole ends at about the same height for every `OffsetDistance`. To keep the offset, set `EnableLaplacianSmooth = false` and `SmoothAlpha = 0`, and a `TargetEdgeLength` of at most about a quarter of the hole's width. With longer edges the offset can still be lost partly or completely, and `Apply()` returns true.
- `AutoHoleFill.FillTriangles` holds the new triangles, `FlatTriangleCount` how many of them are flat (altitude below a millionth of the longest edge). The hole is closed either way. A very narrow slit can get such a needle on a clean mesh too, and the result can still pass `MeshRobustRepair.NotCleanReason`, which judges a triangle's area against the model's size. A mesh with degenerate triangles can get a slit closed by zero-area ones (without them that fill is refused): where `NotCleanReason` reports degenerate triangles, run `MeshRobustRepair`.
- `SmoothingFailed` is true if the fill was made without its smoothing, because the solve failed (a vertex near the hole that is not finite, for example). `AutoHoleFill` passes it on.
- A hole of three vertices gets its one triangle, also with `OffsetDistance`. In every mode, `Apply()` returns false and leaves the hole open where that triangle cuts the mesh or has no area.
- Where the slopes around the hole would make the smooth surface swell far beyond the hole (more than 10 times its area and into the mesh, or more than 50 times, and more than 10,000 triangles; a coarse trial fill tells it early for large ones), the fill is the bare `LiepaHoleFill` triangulation where that one is sound.
- With a `TargetEdgeLength` clearly shorter than the edges of the rim, a fill of more than about 1,000 triangles is made with edges about as long as those of the rim and then remeshed to `TargetEdgeLength`, on its own surface: the short edges make the triangles finer, not the shape. A smaller fill is made so only if the short edges fail directly. Beside a rim edge far longer than `TargetEdgeLength` the edges stay longer, because short ones would only give flat triangles there; a narrow slot beside such an edge gets the short edges all the same.
- `FillEdgeLength` is the mean length of the edges inside the fill. If it is well above `TargetEdgeLength` (at the default 0: above the mean edge of the rim), no sound fill with edges that short was found and you got a coarser one. It says nothing about the shape of the triangles: in a narrow hole the asked length can be reached with mostly thin ones. `AutoHoleFill` passes it on.
- `FillRise` tells how far the fill rises beyond its rim, relative to the hole's size: 0 between the lowest and the highest point of the rim, 0.5 half a hole size beyond them. The fill continues the slopes around the hole, so it can bulge where the missing part was flat, and it cannot know. `AutoHoleFill` passes it on; it is NaN with `SurroundingsRemeshed`.
- Look at fills with a `FillRise` above about 0.25: on 1,900 holes of 160 real models 3 % had one, and nine of ten of these were off by more than a fifth of the hole's size. Of the fills that were off by less than a tenth, 1 in 1,000 did. A dome that really stood there gets a high value too.
- A low `FillRise` does not mean that the fill is right: it says nothing about a missing part that stuck out and is now filled flat, or about a bulge to the side, or one between the lowest and the highest point of a strongly curved rim. More than eight of ten fills that were off by more than a fifth of the hole's size had a value of at most 0.25.
- After a smooth fill of 5,000 triangles or more that is not sound, only clearly longer edges are tried, then the bare triangulation; after a smaller one all other edge lengths. Above 500 vertices the bare triangulation is one in the plane of the loop, for a loop that is flat to 1 % of its extent.

`SmoothedHoleFill.RefineAndFair` (opt-in, for a fill inside the hole) replaces a remeshed inner fill by the `LiepaHoleFill` triangulation, refined to the edge length of the loop and faired to continue the mesh tangentially. If that is not possible, or the inner fill has no new vertices, the fill is the same as without it, bit for bit (the next hole filled in the same mesh can then differ, because free ids are reused in another order); `RefinedAndFaired` tells which one was made. `TargetEdgeLength` does not act on it.

- What it gains: on 57 holes of 160 random 3D-print models (52 of 200 triangles, 5 of 2,000) it was closer to the removed surface than the remeshed fill on 39 and farther on 9; the median distance fell from 1.4 % to 0.6 % of the hole's diameter.
- What it does not: about one hole in six gets worse, and nothing measured on the real models tells beforehand which. On generated shapes the gain is on curved surfaces, while across sharp edges it is about even; on plain ellipsoids the remeshed fill can be closer. For holes of about 2,000 triangles 5 cases are too few for a claim.

`gs.BiharmonicHoleFill` preserves existing vertex normals and attributes (setting unit normals on new interior vertices when `HasVertexNormals` is enabled) and falls back to C^0 continuity at loop vertices that also lie on another open boundary. On failure, all added triangles and vertices are removed cleanly (allocation counters such as `MaxVertexID`/`MaxTriangleID`/`Timestamp` may still advance).

```csharp
using g3;
using gs;

foreach (EdgeLoop loop in new MeshBoundaryLoops(mesh).Loops.ToList()) {
    var fill = new BiharmonicHoleFill(mesh, loop);
    if (!fill.Apply())
        Console.WriteLine(fill.FailureReason);
}
```

- **Limits (`BiharmonicHoleFill`):** The initial triangulation uses `MinimalHoleFill` (not `LiepaHoleFill`, so there is no `MaxLoopVertices = 500` cap; loops are bounded by `n - 2 <= MaxFillTriangles` and `DMesh3`'s vertex valence limit of 32,766). With the default `TargetEdgeLength = 0` (mean loop edge length), a roughly circular loop of more than ~150 vertices exceeds `MaxFillTriangles = 4096` (`area / (sqrt(3)/4 * L^2) ≈ n^2 / 5.44`); set a larger explicit `TargetEdgeLength`, raise `MaxFillTriangles`, or set `RemeshRounds = 0` to keep the initial `n - 2`-triangle triangulation.

---

## `MeshWindingNumberSolidify`

- **Namespace & class:** `gs.MeshWindingNumberSolidify`
- **Input / mutability:** Read-only input; writes a new closed `DMesh3` to `Result`.
- **Guarantees & limits:** Reconstructs a closed solid from soups, overlapping parts, or large holes by contouring the generalized winding number. Features smaller than the grid cell size are lost. Contour post-processing simplifies with localized self-intersection replay (falling back to a full checked pass if needed) so outputs remain closed, manifold, and self-intersection-free.
- **Self-intersecting contours:** A contour that still self-intersects after that (walls thinner than about a cell) is computed once more at half the cell; if that one self-intersects too, `Compute()` returns `false` with `ResultReason = SelfIntersectingResult`. With coordinates beyond a million cells, crossing corners are first moved by at most 1/1000 of the cell; without a crossing left, the result is returned. `RetryOnSelfIntersections = false` skips the check.
- **Local-refinement grow-round retention (default on, `#2546`):** In `WindingContouring.ContourRefined`, when the initial local region fits within `MaxLocalFraction` and a neighbor-grow round pushes it past the cap, the local refinement (and following non-manifold rounds) is kept instead of rebuilding globally; a later new refinement level above `MaxLocalFraction` still falls back globally.

  Survey across 23 grow-triggering models (4 Thingi10K + 19 procedural): median time `0.614×` (`22/23` faster, `0` regressions, `23/23` clean), median Hausdorff `0.565%` of diagonal (max `4.1%` on Thingi10K `147736`).
- **Nested closed shells (`NestingAmbiguous`):** Reads the input via `WindingContouring.OrientedCopy` by the nonzero rule: nested shells of equal orientation merge. `ComponentsFlippedByNesting` counts the shells that the parity reading would treat differently (`WindingContouring.OrientedCopy(mesh, out int)`, `MeshRepairMetrics.ComponentsFlippedByNesting` / `NestingReadingsIoU`).

  If an outward shell lies inside an outward one, `MinVolumeIoU > 0` and the readings differ by more than half, `Compute()` returns `false` with `ResultReason = NestingAmbiguous` and `Result = null`. An inward shell inside an inward one is never refused.
- **Example:** [WindingNumberSolidifyExample.cs](../examples/WindingNumberSolidifyExample.cs)

---

## `MeshAlphaWrap`

- **Namespace & class:** `gs.MeshAlphaWrap`
- **Input / mutability:** Accepts a `DMesh3` (triangles and/or vertices) or `IEnumerable<Vector3d>` (point cloud); writes a new `DMesh3` to `Result`.
- **Guarantees & limits:** Produces a closed, oriented, 2-manifold, self-intersection-free surface strictly enclosing the input at approximately `Offset`, capturing concavities down to `Alpha` (Portaneri et al. 2022, built on exact `Delaunay3`). Supports custom spatially varying `AlphaField` (clamped to `[3 * offset, alpha]`).
- **How far the result lies from the input (`ResultDistanceBound`):** usually at most about `UsedOffset + UsedAlpha`. The step that makes the wrap manifold can leave triangles larger than alpha, so this is not guaranteed: a soup of random triangles reached 1.45 times that, and `Compute()` still returned `true`.
  - The property is an upper bound, up to rounding: the largest distance of a result vertex to the input plus the largest radius of a triangle's smallest enclosing circle.
  - Above 1.1 times `UsedOffset + UsedAlpha` (with `PullPinchPoints`, 1.1 times `2 UsedOffset + UsedAlpha`), set `PullPinchPoints` or a smaller alpha and read it again. A smaller alpha lowers the distance in absolute terms, not always relative to that sum.
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs), [Tutorial03RemeshingAndRepairExample.cs](../examples/Tutorial03RemeshingAndRepairExample.cs) ([Tutorial 3 — Then and Now](tutorials/03-remeshing-and-repair.md))
- **Further reading:** [OpenSoupWrapBenchmark README](../../benchmarks/OpenSoupWrapBenchmark/README.md)

```csharp
using g3;
using gs;

var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = 50, RelativeOffset = 1000 };
if (wrap.Compute()) {
    DMesh3 result = wrap.Result;
} else
    Console.WriteLine($"{wrap.Status}: {wrap.Error}");
```

### Choosing alpha

There is no alpha that is right for everyone: it depends on the input and on what the wrap is for. The wrap closes gaps narrower than about `2 * Alpha`; that can be the aim or a loss. For straight slots the limit is lower, see below the table. The default, a hundredth of the diagonal, follows the overall shape.

| Purpose | `Alpha` | What real files showed (Thingi10K and web models) |
|---|---|---|
| Rough hull, closed gaps are wanted | diagonal / 20 or larger | Closes gaps below about a tenth of the diagonal: 21 % and 29 % of the visible surface on the median file. |
| Close gaps up to a known width | at least two thirds of that width | Half is not enough for straight slots, see below |
| Keep the overall shape, close small gaps | diagonal / 100 (default) | Closes gaps below about a fiftieth of the diagonal: 1.0 % and 4.0 % on the median file |
| Keep the shape for 3D printing | at most 0.25 mm | Closes gaps below about 0.5 mm: 0 and 0.6 % on the median file |

On built blocks with a slot or hole through them, at the default ratio of offset to alpha: slots up to `1.5 * Alpha` wide stayed closed, from about `1.6 * Alpha` on the wrap went in, and from about `1.8 * Alpha` on it went through most of the depth. Round and square holes stayed closed up to nearly `2 * Alpha`. Above about `2 * (Alpha + Offset)` both stay open.

A smaller alpha costs time and triangles, at most with `1 / Alpha²` and less on flat parts: where the wrap follows the input within two offsets its triangles stay large. The shares are `LostSurfaceShare`, on the files of the table below.

### A solid block or a shell

A fine alpha also goes through openings into the inside. A body that is open in the file, eg a statue scanned without its base, then comes out as a thin shell with a hollow inside.

- **How often:** on 300 random web models the default leaves 12 % hollow that a twentieth of the diagonal fills. Most of them have real rooms or openings; about 3 % of all are bodies one may want solid.
- **For a solid block** take a larger alpha, and the offset with it:

```csharp
var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = 20, RelativeOffset = 600 };
```

- **The price:** a twentieth closes over 31 % of the visible surface on the median of these models, the default 4 %. In between, `RelativeAlpha = 50` with `RelativeOffset = 3000` leaves 5 % hollow and closes over 12.5 %.
- **Not the old wraps:** these are the sizes of the earlier default, but no setting gives its triangles again: facets close to the input are no longer refined at any size, so flat parts have fewer and larger triangles.
- **Fine detail and a solid inside together:** close the openings first, eg with `MeshRobustRepair`, then wrap.

### Thin triangles

On flat parts the wrap has few, large and sometimes thin triangles. Remesh the result where their shape matters, see [`Remesher`](remeshing-reference.md).

### How much shape the wrap closed over (`MeasureLostSurface`)

A wrap closes what is narrower than about `2 * Alpha` and rounds inner corners. That is its purpose, so `Compute()` still returns `true`. With `MeasureLostSurface = true` (default `false`), `LostSurfaceShare` says how much was closed over; whether that matters only you can tell. It is meant for tuning `Alpha`, and for code that uses a wrap as a step and has to know what it closed.

- **The value:** the share of the input's surface, of what one can see from outside, that `Result` does not follow: it is farther away than the offset plus 0.5 % of the diagonal (`LostSurfaceDepth`), or near only on the far side of a wall, as in a thin box that was filled. `0`: no such place. `0.08`: 8 % of the visible surface is closed over, eg the walls of a slot. `NaN`: not measured (not asked for, a point cloud, or cancelled after the wrap was finished).
- **The mark:** `LostSurface` is `true` above 0.15 % (`LostSurfaceMarkShare`).
- **A hint to look, no verdict:** closed gaps can be what you want. The mark also names seams between parts that touch or overlap, which the wrap closes and nobody misses. Files put together from many parts often have it for that reason.
- **Off (default)** it takes no time, the value is `NaN` and the mark `false`. The wrap is the same either way.
- **What to do:** if the shape matters, set a smaller `Alpha` and read the value again. `FitToInput` brings back rounded corners, but not a slot that was closed.
- **Hidden surface does not count,** eg a closed hollow, parts inside a housing, or the bottom of a hole more than about ten times as deep as wide. The value says nothing about those, nor about a solid that comes out hollow because the wrap went in through an opening.
- **Expect the mark, above all at a coarse alpha.** At the default, a hundredth of the diagonal, four of five real parts have it, at a twentieth nearly every one, and rightly so. The value then tells a rounded corner (a few percent) from a lost shape.
- **Not seen:** a loss that is less deep than 0.5 % of the diagonal, eg fine relief, and one below 0.15 % of the visible surface, eg a single small hole in a large part. No mark does not prove that nothing is lost.
- **Not seen either: a filled space inside a single sheet,** eg a box modelled without wall thickness that the wrap turns into a block. The sheet counts as kept as soon as the wrap follows one of its two sides, so the value is `0` or too low. For such models compare the volume of `Result` with what you expect. At a fine alpha that happened unnoticed on 1 of 91 web models and on none of 197 Thingi10K files; a coarse alpha fills more.
- **Cost:** 0.1 to 0.6 s on the median file, up to 6 s where much surface is hidden, on one thread. At a coarse alpha the wrap itself takes no longer than that, so the time about doubles (last column).

```csharp
var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = 100, MeasureLostSurface = true };
if (wrap.Compute() && wrap.LostSurface)
    Console.WriteLine($"{wrap.LostSurfaceShare:P1} of the visible surface is closed over: try a smaller alpha");
```

Real files ([#4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466), 197 random Thingi10K files and 91 web models):

| `Alpha` | Files with the mark | Median `LostSurfaceShare` | Time on top, all files together | Time on top, median file |
|---|---|---|---|---|
| diagonal / 20 | 97 % and 98 % | 21 % and 29 % | 80 % and 77 % | 133 % and 150 % |
| diagonal / 100 (default) | 80 % and 88 % | 1.0 % and 4.0 % | 34 % and 52 % | 28 % and 52 % |
| at most 0.25 mm, for 3D printing | 32 % and 64 % | 0 and 0.6 % | 3 % and 8 % | 5 % and 12 % |

In the last row an independent comparison of the shapes had judged each file: the mark was on 85 of 94 files that had lost shape and on 5 of 150 right ones. The limit was chosen on these files.

Files read for the first time, at the same fine alpha (0.25 mm):

| Check | Lost shape, with the mark | Right shape, with the mark | of these, closed files | open files |
|---|---:|---:|---:|---:|
| 400 files, before a fault of the view directions was cured | 123 of 133 (92 %) | 18 of 191 (9.4 %) | 3 of 140 | 15 of 51 |
| 400 other files, as it is now | 107 of 127 (84 %) | 15 of 209 (7.2 %) | 4 of 151 | 11 of 58 |

So in the second check 86 % of the results with the mark had lost shape, and 9 % of those without it. In the right results with the mark that were opened, the wrap had mostly filled narrow gaps or seams.

### Narrow gaps (`GuardNarrowPassages`, default `true`)

The wrap enters an opening only if a ball of radius `Alpha` fits through it. Without this guard the carving can slip through a narrower gap that carries no wrap vertex yet, and the size of the wrap can jump by up to 2.4 times with the last bit of `Alpha`.

- **What is entered:** a space with room for the ball is never entered through an opening whose centre line keeps less than `Alpha` from the input, and always through one that keeps more than `Alpha + Offset`. In between it depends on the wrap's vertices. For a hole of width `w` that is `w < 2 * Alpha` and `w > 2 * (Alpha + Offset)`.
- **Other wraps:** most are bit-identical to those without the guard (2,078 of 2,235 on 149 Thingi10K models), the others differ by about 1 % at most. It costs about 8 % more time.
- **Limit:** a space behind a narrow gap that is itself thinner than `2 * Alpha` is not guarded.
- **Counts:** `Counts["steiner_passage"]` is the number of points that closed a gap, `0` on most models.
- **Off:** `GuardNarrowPassages = false` (`MeshRobustRepair.WrapGuardNarrowPassages = false`). It has no effect where `Alpha` is at most `2 * Offset`.
- **Why it holds:** [ALPHA_WRAP_PAPER_NOTES.md](../internal/design/ALPHA_WRAP_PAPER_NOTES.md) section 9.

### Position independence (`CenterInput`, default `true`)

The Steiner points of the wrap are computed in doubles, so a model at map coordinates (UTM, 350000 m) gave another wrap than the same model near the origin.

With `CenterInput = true` the wrap moves its input by the multiple of a power-of-two lattice (at least the bounding box diagonal) nearest to the centre of its bounding box, wraps, and moves `Result` back; a translate by a lattice multiple gives the same wrap in the centred frame.

In the world frames the two results are identical up to one ulp at a few vertices: the move back rounds in each frame (on 93 Thingi10K models at an offset of 350000 m: 76 bit-identical, 17 with 1 to 3 vertices one ulp apart).

- **Other translations are not promised to give the same wrap:** after any other move the centred coordinates differ, and so can the refinement's choices. The volume then differs by up to about 1e-4 of itself and the triangle count by about 1 % (#3684); each wrap still has the guarantees above.
- **Not moved:** an input near the origin, an input where the subtraction would round for any coordinate, and an input whose own or moved coordinates are outside the supported range (2^-128 to 2^128, extent at least 2^-40 of the largest coordinate) are wrapped as before, bit for bit.
- **Rounding of the move back:** `Result` is moved back by rounding, so for an input far from the origin the exact guarantees (eg no contact with the input) hold for the centred frame and up to that rounding in the world frame. `FitToInput` runs after the move back, so its checks hold for `Result` as returned.
- **`ExtractTetMesh`:** moves its vertices back by rounding too; if that flips or flattens a tet (a near-flat sliver tet whose volume is within the rounding of the move back, seen for symmetric inputs of mm to cm size at UTM coordinates), or if a coordinate of the tet is outside the exact predicate's range (magnitude 0 or 2^-100 to 2^100, eg a model near 2^110), it returns `null`. Set `CenterInput = false` for such a model. `MeshTetrahedralization` keeps `CenterInput = false`.

### Triangle Count & Budget on Open Surfaces

- **Scaling on open inputs:** Wrap triangle count scales with `surface area / Alpha^2`, not input triangle count. Open sheets and holes wider than `~2 * Alpha` allow the alpha ball to enter and wrap **both sides** (~2× area at ~2.2× density, costing ~4–5× the time of a closed shell; ~5.6–8.2× with additional soup defects).
- **Sealing holes first:** Unlike `MeshRobustRepair`, direct `MeshAlphaWrap` does not auto-fill holes. Weld and fill short boundary loops (`MeshBoundaryLoops` + `MinimalHoleFill`, see [Hole Filling](#hole-filling)) before wrapping if you want a solid rather than a two-sided shell.
- **Triangle estimate (`EstimatedTriangles`, `EstimatedRimTriangles`):** Always counts open components twice (boundary chain diagonal `> 4 * Alpha`) and adds an offset-band term for open sheets, thin plates (`< 0.2 * Alpha` on consistently oriented components), and sharp edges (`> 45°` dihedral). Tuning constants: `MeshAlphaWrap.RimDensity`, `SharpDensity`, `SheetOffsetDensity`, `SheetOffsetRatio`, `MaxOffsetRatio`.
- **Estimate accuracy & limits:** Typically `0.5–1.3×` actual triangles on closed solids and `0.79–0.96×` on calibrated sheets/plates; thin rods/wires count as plates (conservative overestimate). Narrow holes between `~2 * Alpha` and `~2.7 * Alpha` are not doubled in the estimate, so set `MaxEstimatedTriangles` to ~half your acceptable raw count when such holes are expected.
  - `MaxEstimatedTriangles` caps the estimate (`3 * area / Alpha^2`), not the result: a budget of twice the closed shape's wrap coarsens `Alpha` by only about 1.0-1.1, and the result can stay up to about twice the budget (about the budget with holes alone, about twice it with other soup defects).
- **Budget & safety caps:** `MaxEstimatedTriangles` (`MeshRobustRepair.WrapMaxEstimatedTriangles`, off by default) coarsens `Alpha` and `Offset` together up to `MaxAlphaCoarsening` (`WrapMaxAlphaCoarsening`) until `EstimatedTriangles` fits (`AlphaCoarsening` may be `+Infinity` on tiny requests; inspect `UsedAlpha`/`UsedOffset`). Note that coarser `Alpha` closes holes/cavities narrower than `~2 * UsedAlpha`. Bound runtime with `MaxSteinerPoints` (`Status = PointLimitReached`). `PassageWrap.MaxTriangles` uses its own bulk+open estimate without the offset band.
  - `TwoPassBudget` (`WrapTwoPassBudget`, off by default; needs a budget) corrects the estimate with the real count: the coarsened wrap is a pilot, and a second wrap runs at the alpha its count and `AlphaCoarsening` predict for the budget (the requested alpha if within 1.3 times the budget: the unbudgeted wrap bit for bit).

    A second wrap that is stopped or above that tolerance is rejected; one retry at the geometric mean of the pilot's and the predicted coarsening runs, and if that is rejected too the first wrap is kept (`Counts["budget_pass2"]`, `Counts["budget_pass3"]` 1 or 0). Costs up to the sum of the wraps; see the design note [ALPHA_WRAP_BUDGET_CORRECTION.md][o3].

---

### A shell around the model, or the model itself (`FitToInput`)

| You want | Setting | Result |
|---|---|---|
| a shell that encloses the input: clearance, mould, envelope, safety distance | `FitToInput = false` (default) | the input is strictly inside, `Offset` away; inner corners are rounded by up to about `Alpha` |
| the model itself as a clean solid: volume, simulation or tetrahedral mesh, 3D print, replacement of a defective file | `FitToInput = true` | the surface lies on the input and follows inner corners and curves |

On 50 closed Thingi10K models (`Alpha = diagonal / 40`, `Offset = diagonal / 600`) the median volume error is 13 % as a shell and 0.6 % with `FitToInput`, in about twice the time and with about 1.4 times the triangles (#4474). 18 of the 50 stay off by more than 1 %, nearly all where the wrap closed an opening.

- **How it works:** after the wrap every vertex moves to its nearest point on the input triangles. Then edges are split and flipped and vertices inserted where the surface is still farther than half of `UsedOffset` from the input.
- **What it does not do:** open what the wrap closed. A gap narrower than about `2 * Alpha` and a hollow not reached from outside stay closed; use a smaller `Alpha` for those.
- **For tetrahedra** use a smaller `Alpha`, `diagonal / 100` or `/ 200`: on 10 models the tet mesh of the fitted wrap was right for 8 at that size and for 3 at `diagonal / 40`.
- **What it gives up:** the input is no longer strictly inside (the surface touches it), and the wrap's angle and distance guarantees do not hold. A few very thin triangles appear along sharp edges; remesh afterwards if that matters.
- **Validity:** a step is made only if no new triangle is degenerate (the threshold of `MeshRobustRepair.NotCleanReason`), none folds over and none crosses another (exact test). The result stays closed, 2-manifold, consistently oriented and free of self-intersections, with the wrap's parts and handles, and is the same for every `MaxThreads`.
- **Never worse:** the result is compared with the plain wrap in both directions. If its mean distance is larger, or its largest distance is larger by more than one `Offset`, the plain wrap is returned and `FitReport.KeptPlainWrap` is set. `FitReport` has the distances before and after; they are measured at samples and are no bounds. For a certified bound run `MeshHausdorffDistance` on the result and the input with `CertifiedUpper = true`, `Tolerance = 0.1 * UsedOffset` and `MaxSubdivisions = 1 << 19`; the limit keeps large thin parts to seconds, and `UpperBound` holds also when it is reached.
- **Limit:** `FitReport.LimitReached` says that the refinement stopped at 5 times the wrap's triangles or 20 rounds, with places left that are farther away.
- **Input points:** `Points` given beside the triangles are not followed and could end up outside the fitted surface. The comparison counts their distances, so the plain wrap is returned in such a case. An input of points only has nothing to follow and is unchanged (`FitReport` is `null`).
- **Lifecycle:** it runs only on `Success`; `CancelF` returns `Cancelled` with no result. `ExtractTetMesh()` returns the tetrahedra of the plain wrap.
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs) (`WrapAndFit`).

## `PassageWrap` (Clearance-Certified Wrapping)

- **Namespace & classes:** `PassageWrap`, `PassagePin` (namespace `gs`)
- **Input / mutability:** Read-only input; writes new `DMesh3` to `Result`.
- **Guarantees & limits:** Wraps an input while guaranteeing specified bores, channels, or blind holes (`Pins`: polyline axis + radius) stay open. Computes the coarsest `Alpha` satisfying the analytical carving bound `sqrt((r - offset)^2 - alpha^2) >= pinRadius` from the certified input clearance `r`, wraps, simplifies, and verifies each pin's clearance interval `[ClearanceLow, ClearanceHigh]` and winding number (`PinResults`).
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs)
- **Further reading:** [PASSAGE_WRAP.md](../internal/design/PASSAGE_WRAP.md)

If verification fails, `PassageWrap` tightens `Alpha` (`×0.8`, up to 3 retries) and returns `PassageNotKept` rather than falsely claiming success. Other statuses: `PinBlockedByInput` (pin wider than input clearance), `BudgetExceeded` (exceeds `MaxTriangles`; never coarsens past the pin constraint), and `BoundPremisesHeld = false` (analytical premises did not apply; measurement still decides).

---

## Validating & Checking Mesh Cleanliness

- **Namespace & classes:** `gs.MeshRepairMetrics`, `gs.MeshRobustRepair.NotCleanReason` / `NotCleanReasons` / `FindDefects`, `DMesh3.CheckValidity`, `g3.MeshValidation`
- **Example:** [RepairMetricsExample.cs](../examples/RepairMetricsExample.cs)

`MeshRobustRepair.NotCleanReason(mesh)` returns `""` when the mesh is closed, manifold (no bowties), has no degenerate triangles, is consistently oriented with no inside-out components (by the nonzero rule: an outward shell inside an outward one is no defect, and a result may keep it as a redundant nested shell), and passes the exact self-intersection check.

Call `NotCleanReasons(mesh)` or `FindDefects(mesh)` to inspect all failed checks at once. For a boolean result, what the check says and does not say (the point set, removed components, contacts) is in [Booleans & Imprint](booleans-options.md#what-notcleanreasonresult-covers).

<!-- Removed documents, at an earlier commit -->
[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ALPHA_WRAP_ACCURACY_2026-11.md
[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/ALPHA_WRAP_BUDGET_CORRECTION.md
