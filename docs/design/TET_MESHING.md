# How `MeshTetrahedralization` works

A short paper on tetrahedral meshing. Usage and options are in [the guide](../guides/meshing-2d-and-tet.md); traps, dead ends and the old section numbers are in [TET_MESHING_NOTES.md](TET_MESHING_NOTES.md). The code is `mesh_ops/MeshTetrahedralization*.cs` and `mesh_ops/TetMeshImprover.cs`.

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

**1. Wrap.** `MeshAlphaWrap` (after Portaneri et al. 2022) with `alpha` = diagonal / 40 and `offset` = diagonal / 600. Its surface is closed and manifold for any input, and the input lies inside it. A space behind a gap narrower than about `2 alpha` is not entered. A closed inward shell inside an outward one (a hollow solid) would be filled, because the wrap only sees the outside; such input is refused with `CavityInput` unless `FillEnclosedCavities` is set.

**2. Refine** (Delaunay refinement, Shewchuk 1998). A tet is bad if its circumradius over its shortest edge exceeds `MaxRadiusEdgeRatio` (2), or if it breaks a size bound; its circumcentre is inserted. The surface is never changed: if an insertion would remove a cell outside the surface, it is undone. A point closer than a fixed floor to a vertex is refused, so the process ends on any input. Tets with a dihedral angle below `SliverDihedralDegrees` (10) get a point chosen near the circumcentre that creates no new such tet (after Li and Teng 2001). Refused tets stay and are counted. Below a ratio of 2 termination is not proven, so a work limit stops it (`PointLimitReached`; the mesh is still valid).

**3. Peel.** A flat tet with two faces on the surface is moved outside, if the surface stays manifold and does not touch the input (tested exactly). The boundary moves inwards by the flat tet's height.

**4. Improve** (after Klingner and Shewchuk 2007). Hill climbing on the smallest dihedral angle: replace the tets around an edge or face by a better set, move vertices, split or contract edges, and keep a change only if the worst angle strictly improves and every tet stays exactly positive. Boundary vertices may move by half an offset from the wrap (`BoundarySlideFactor`), checked exactly against the input and against itself. Tets still bad get extra passes with a smoothing that follows the worst tets' gradients (Freitag et al. 1995), and, when at most four are left, compound moves that may first make things worse and are undone unless the region ends better.

**5. Judge.** The result must be within `MaxVolumeError` (5 %) of the input's volume and have the same parts and through holes (`RequireSameTopology`). Volume is estimated from samples and measured exactly when the estimate is near the limit and the input is closed. If a limit is missed, the run is repeated with a finer wrap, up to three times. If all miss, the status is `InputNotFollowed`, `Compute()` returns false, and `Result` holds the best try.

## Other routes and options

- `KeepInputSurface`: tets that fill the input itself, for small closed parts ([design](TET_KEEP_SURFACE.md)). It refuses rather than falls back.
- `SurfaceTolerance`: tets of a simplified copy within a tolerance of the input, with the wrap as fallback ([design](TET_SURFACE_TOLERANCE.md)).
- `MaxSurfaceDeviation`: a smaller `alpha` only where the input is far from the wrap.
- `CreaseAngleDegrees`: keeps sharp creases by putting the wrap's surface back onto them; if that fails, the rounded surface is used and counted.
- Size control: `TargetEdgeLength`, `SizeFunction`, `GradingFactor`, `CurvatureSizingFactor`, `TargetTetCount`.
- `FinalDihedralDegrees`: a further improvement pass towards a higher angle.

## What is guaranteed and what is not

**Guaranteed with the default wrap route.** Every tet is exactly positively oriented and the boundary is a closed manifold surface without self-intersections that does not touch the input (when the input has triangles). The same input gives the same result for any thread count, and scaling by 2^k scales the result exactly. `Success` means the volume and hole checks passed, where they can be applied.

**Not guaranteed.**

- A minimum angle. `Targets` says what was reached; tets can stay below 10 degrees, mostly at the surface.
- That the boundary is the input's. It lies near the offset surface; corners are rounded and narrow concave detail is bridged.
- The topology check compares counts, so a lost and a new hole cancel; open or self-crossing inputs are not compared.
- Volume of an open input, which has none that is well defined.
- A running time.

## Limits

- Following fine detail costs tets quickly: a finer `alpha` everywhere multiplies the count several times.
- Thin walls gain about `offset * area / volume` of volume on both sides, which a finer offset reduces.
- At a crease of a small angle the tets are bounded by that angle.

## Measured

| Question | Result | Source |
|---|---|---|
| Smallest angle at least 10 degrees, default settings of 2026-12-08, 500 Thingi10K sample | 489 of 491 successes (9 refused for cavities) | #2362, `TetMeshBenchmark` |
| Volume within 5 % of the input after the finer tries, 100 random models | 93 within, 7 refused | #2964, run 51139338806, 2026-12-22 |
| `SurfaceTolerance` against the wrap route, 100 new random models | 88 solved against 86; at the median 7.9 times fewer tets | #2964, run 51366309297 |

The angle figure is older than the volume check. Comparisons with fTetWild, run as a black box, are in [TetMeshBenchmark](../../benchmarks/TetMeshBenchmark/README.md): it keeps the surface much closer and has better angles, and was slower.

## Prior art

- J. R. Shewchuk, *Tetrahedral mesh generation by Delaunay refinement*, 1998.
- X.-Y. Li, S.-H. Teng, *Generating well-shaped Delaunay meshes in 3D*, 2001.
- B. M. Klingner, J. R. Shewchuk, *Aggressive tetrahedral mesh improvement*, 2007.
- C. Portaneri, M. Rouxel-Labbé, M. Hemmer, D. Cohen-Steiner, P. Alliez, *Alpha Wrapping with an Offset*, 2022.

TetGen, CGAL and fTetWild were not read. Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `MeshTetrahedralization.ComputeCore`, `ComputeJudged`, `FollowInput`, `Judge`, `ComputeKeepSurface`, `ComputeWithinTolerance`, `TetMeshImprover`, `TetMeshFidelity`, `TetMeshQuality`, `TetFeatureSurface`, `MeshAlphaWrap`, `Delaunay3`.
