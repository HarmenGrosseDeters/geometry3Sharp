# How `MeshTetrahedralization` works

A short paper on tetrahedral meshing. Usage and options are in [the guide](../guides/meshing-2d-and-tet.md); traps, dead ends and the old section numbers are in [TET_MESHING_NOTES.md](../internal/design/TET_MESHING_NOTES.md). The code is `mesh_ops/MeshTetrahedralization*.cs` and `mesh_ops/TetMeshImprover.cs`.

**What this paper covers:** the way with an alpha wrap. A closed input without size or wrap options is meshed without one first ([ENVELOPE_TET_MESHING.md](ENVELOPE_TET_MESHING.md)); the wrap is used for all other inputs, where that way refuses, and with `Method = AlphaWrap`.

## The problem

A simulation needs the inside of a shape filled with tetrahedra that are not too flat. Flat tets (small dihedral angles) spoil the numerics. Real surface files have holes, crossings and tiny sharp features, so the classical route, which recovers the given triangles inside a Delaunay tetrahedralization, often fails on them.

## The idea

Do not recover the input. First build a clean surface around it with an alpha wrap. The wrap is carved out of a Delaunay tetrahedralization, so the cells inside it *already are* a valid tet mesh of exactly that surface. What is left is quality, which refinement and local improvement handle. The price is that the boundary is near the input, not on it, so the result is checked against the input and refined if it drifted.

## The steps

```
input check   enclosed cavities are refused unless asked to fill them
wrap          alpha wrap of the input; its inside cells are the first tet mesh
refine        add circumcentres to bad tets inside; the surface stays fixed
peel          remove flat tets lying on the surface
improve       flips, smoothing, edge splits and contractions on the worst tets
judge         compare volume and holes with the input; if off, wrap finer and repeat
```

**1. Wrap.** It can fail (`WrapFailed`); everything below is for a wrap that finishes. `MeshAlphaWrap` (after Portaneri et al. 2022) with `alpha` = diagonal / 40 and `offset` = diagonal / 600. Its surface is closed and manifold for any input, and the input lies inside it. A space behind a gap narrower than about `2 alpha` is not entered. A closed inward shell inside an outward one (a hollow solid) would be filled, because the wrap only sees the outside; such input is refused with `CavityInput` unless `FillEnclosedCavities` is set.

**2. Refine** (Delaunay refinement, Shewchuk 1998). A tet is bad if its circumradius over its shortest edge exceeds `MaxRadiusEdgeRatio` (2), or if it breaks a size bound; its circumcentre is inserted. The surface is never changed: if an insertion would remove a cell outside the surface, it is undone. A point closer than a fixed floor to a vertex is refused, so the number of points is finite on any input. Tets with a dihedral angle below `SliverDihedralDegrees` (10) get the first of 29 points near the circumcentre that creates no new such tet, or else the best of them (after Li and Teng 2001). Refused tets stay and are counted. Near a ratio of 1 the finite number can be millions, so a work limit stops the run for the time (`PointLimitReached`; the mesh is still valid).

**3. Peel.** A flat tet with two faces on the surface is moved outside, if the surface stays manifold and does not touch the input (tested exactly). The boundary moves inwards by at most the flat tet's height per step; steps can add up. Peeling also runs during refinement, when a flat tet's point is refused, and repeats in a last sweep.

**4. Improve** (after Klingner and Shewchuk 2007). Hill climbing on the smallest dihedral angle: replace the tets around an edge or face by a better set, move vertices, split or contract edges, and keep a change only if the worst angle strictly improves and every tet stays exactly positive. Boundary vertices may move by half an offset from the surface as it is after peeling (`BoundarySlideFactor`), checked exactly against the input and against itself. `FinalDihedralDegrees` allows the same distance once more. Tets still bad get extra passes with a smoothing that follows the worst tets' gradients (Freitag et al. 1995), and, when at most four are left, compound moves that may first make things worse and are undone unless the region ends better.

**5. Judge.** The result must be within `MaxVolumeError` (5 %) of the input's volume and have the same parts and through holes (`RequireSameTopology`). Where faces of the input cross, its shells are not those of its solid; there both are counted on the exact solid (`RequireSameSolid`). No place of the surfaces may be more than 2 % of the diagonal from the other one (`MaxWholeDistance`), which finds a filled groove or gap. Volume is estimated from samples. A closed input is never refused on samples alone: near the limit more samples are taken, and above it or still in doubt it is measured exactly. Open inputs are judged by winding number samples. If a limit is missed, the run is repeated with a finer wrap, up to three times; the third only if the volume alone is missed and a finer offset can help. A finer try stops early if its wrap goes through an opening, or already proves that the volume is missed. If all miss, the status is `InputNotFollowed`, `Compute()` returns false, and `Result` holds the best try.

## Other routes and options

- `KeepInputSurface`: tets that fill the input itself, for small closed parts ([design](../internal/design/TET_KEEP_SURFACE.md)). It refuses rather than falls back.
- `SurfaceTolerance`: tets of a simplified copy within a tolerance of the input, with the wrap as fallback ([design](../internal/design/TET_SURFACE_TOLERANCE.md)).
- `MaxSurfaceDeviation`: a smaller `alpha` only where the input is far from the wrap.
- `MaxRelativeDistance`: a limit on the distance between the surfaces. `MaxDihedralDegrees`: improve large angles too. `BoundaryFollowsSize`: the wrap follows the size options. `StallStopPasses`, `MaxImproveVisitsPerVertex`: less work for fewer good tets.
- `CreaseAngleDegrees`: keeps sharp creases by putting the wrap's surface back onto them; if that fails, the rounded surface is used and counted.
- Size control: `TargetEdgeLength`, `SizeFunction`, `GradingFactor`, `CurvatureSizingFactor`, `TargetTetCount`.
- `FinalDihedralDegrees`: a further improvement pass towards a higher angle.

## What is guaranteed and what is not

**Guaranteed with the default wrap route.** Every tet is exactly positively oriented and the boundary is a closed manifold surface without self-intersections that does not touch the input (when the input has triangles). The same input gives the same result for any thread count, and scaling by 2^k scales the result exactly. `Success` means the volume and hole checks passed. The hole check skips open or self-crossing inputs, inputs with more than 64 parts and vertices shared by two surfaces.

**Not guaranteed.**

- A minimum angle. `Targets` says what was reached; tets can stay below 10 degrees, mostly at the surface.
- That the boundary is the input's. It lies near the offset surface; corners are rounded and narrow concave detail is bridged.
- The topology check compares counts, so a lost and a new hole cancel.
- An exact volume for an open input; it is judged by samples.
- A running time.

## Limits

- Following fine detail costs tets quickly: a finer `alpha` everywhere multiplies the count several times.
- Thin walls gain about `offset * area / volume` of volume on both sides, which a finer offset reduces.
- At a crease of a small angle the tets are bounded by that angle.

## Measured

| Question | Result | Source |
|---|---|---|
| Smallest angle at least 10 degrees, default settings of 2026-12-08, 500 Thingi10K sample | 489 of 491 successes (9 refused for cavities) | #2362, `TetMeshBenchmark` |
| Volume and holes pass with three finer tries, 100 new random models | 89 of 100, 86 of them with every tet at 10 degrees | #2964, run 51467671038, comment 8015280484 |
| `SurfaceTolerance` against the wrap route, 100 new random models | 88 solved against 86; at the median 7.9 times fewer tets | #2964, run 51366309297 |

The angle figure in row 1 is older than the volume check. fTetWild, run as a black box, solves 8 of 10 models refused here, and all of 10 random ones with 6.5 times fewer tets at the median (#2964, comments 7972335346 and 7972730732). It was faster on three small models and slower on others.

## Prior art

- J. R. Shewchuk, *Tetrahedral mesh generation by Delaunay refinement*, 1998.
- X.-Y. Li, S.-H. Teng, *Generating well-shaped Delaunay meshes in 3D*, 2001.
- B. M. Klingner, J. R. Shewchuk, *Aggressive tetrahedral mesh improvement*, 2007.
- C. Portaneri, M. Rouxel-Labbé, M. Hemmer, D. Cohen-Steiner, P. Alliez, *Alpha Wrapping with an Offset*, 2022.

TetGen, CGAL and fTetWild were not read. Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `MeshTetrahedralization.ComputeCore`, `ComputeJudged`, `FollowInput`, `Judge`, `ComputeKeepSurface`, `ComputeWithinTolerance`, `TetMeshImprover`, `TetMeshFidelity`, `TetMeshQuality`, `TetFeatureSurface`, `MeshAlphaWrap`, `Delaunay3`.
