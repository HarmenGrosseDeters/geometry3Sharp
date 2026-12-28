# Release notes, first GitHub release (draft)

Draft for the owner; nothing is released. Name, version and authors are decided
([release-github.md](release-github.md), G3 and G4); the release waits until every core feature is rated robust (owner 2026-12-25).
The text below the line is what would go into the GitHub release. **[open: ...]** marks a number that waits for a run.

---

## geometry3Sharp.Robust 2.0.0-beta.1

A maintained fork of [gradientspace/geometry3Sharp](https://github.com/gradientspace/geometry3Sharp). Most code written
against upstream `1.0.324` keeps compiling: the public API is checked against that package when this one is built. The
exceptions: `Util.ParseInt` returns `int` instead of `float`, the fields `DMeshAABBTree3.box_centers`, `box_extents` and
`Remesher.vModifiedV` (all `protected`) have other types, and there is no .NET Framework 4.5 build (`netstandard2.0` needs
4.6.1 or later). One break in behaviour: `StandardMeshReader.ReadMesh` now throws for 3MF, glTF and GLB files and for
files with several meshes, where it returned the first mesh and dropped the rest; call `ReadMeshes` (one mesh per object)
or `ReadMergedMesh` (all as one) instead. Some behaviour changed, mostly bug fixes: read [Changes for users of 1.0.324](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/docs/UPSTREAM_CHANGES.md)
before you upgrade. Remove a reference to upstream's
`geometry3Sharp` package first: both contain `geometry3Sharp.dll`.

### New since 1.0.324

- Exact mesh booleans (`ExactMeshBoolean`) and a pipeline for imperfect inputs (`SolidBooleanPipeline`).
- Mesh repair with a checked result (`MeshRobustRepair`) and alpha wrapping (`MeshAlphaWrap`).
- Reading and writing PLY, 3MF and glTF/GLB, and `ReadMeshes` / `ReadMergedMesh` for files with several objects.
- Exact 2D Delaunay, constrained and quality triangulation.
- Certified offsets, tetrahedral meshing, exact geodesics, UV atlases.
- Terrain tools: surfaces from scattered points, contours and profiles, slope design, and a LAS point reader.
- Exact swept volumes along a line and Minkowski sums with one convex operand.
- `g3cli`, a command-line tool and MCP server.
- Targets `net10.0` and `netstandard2.0`.

### What you can rely on

"Supported" is a promise about defects: a wrong result is fixed first, and the API stays compatible. It does not say that
nothing fails. "Clean" means closed, manifold, no self-intersection, no degenerate triangle.

| Supported | Measured on real files | Main limit |
|---|---|---|
| Reading and writing OBJ, STL, OFF, PLY, 3MF, glTF/GLB | 467 print files read without lost area **[open: recheck of attributes]** | glTF is not axis- or unit-converted; STL drops triangles whose corners weld |
| `ExactMeshBoolean` | 3,300 of 3,300 operations on clean print pairs clean or consistently empty | Input must be closed and outward |
| `SolidBooleanPipeline` | **[open: run on 100 unused pairs]** | Refuses inputs it cannot answer |
| `MeshRobustRepair` | **[open: fresh random files, by degree of damage, beside MeshFix]** | Can lose thin walls; some files take more than 20 s |
| `MeshAlphaWrap` | **[open: comparison run beside CGAL]** | Can leak through gaps narrower than the ball and goes inside through wide openings |
| 2D triangulation and polygons | 0 defects in 20,796 calls on 350 models | |
| Winding numbers | No sign mismatch between fast and exact on 300 clean models | Near the surface of self-intersecting models a few points differ |

**Usable with a stated limit:** hole filling **[open: run with larger holes]**; `MeshOffset` **[open: run beside OpenVDB]**
(slow at small distances); tetrahedral meshing **[open: run on 200 models]** (the default fills an alpha wrap and is less
accurate in volume); `Remesher` (use `GuardedRemesh`, which checks its result); `Reducer`; deformation (a motion can cross
the mesh over itself); TPMS lattices (some domains refused); exact geodesics (97 of 100 answered; needs triangles with
area); heat geodesics (approximate); UV atlas; plane cut; terrain (243 of 253 slope designs right on 100 tiles without
`LocalFrame`); convex decomposition (slow on some models); sweep along a line (120 of 120 clean); Minkowski sum with one
convex operand (40 of 40 clean, large sums are slow).

**Experimental** (may change or go in any version; classes of upstream 1.0.324 keep their API): `MeshMiteredOffset`,
`QuadRemesher`, hex meshing, point cloud to surface, rotational sweep, `MeshSkinWeights`, `MeshSlicer`,
`MeshSheetExtension`, `OverhangAnalysis`, `Nesting2d`, subdivision surfaces, glTF PBR materials, `MeshTangents`,
`MeshLayoutOptimizer`, `MeshAttributeBaker`, the Godot adapter and every other new class without a rate on real data.

The details and sources are in [What is supported](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/README.md#what-is-supported).

### Defaults that may surprise you

These checks and retries are on unless you turn them off. A result that older builds of this fork returned as success can
now be refused or differ.

- `Remesher.SeparateSweeps` is on (off in `RemesherPro`, `RegionRemesher` and `EdgeLoopRemesher`): all splits run first,
  then all collapses, then all flips.
- The default tet mesher reports `Success` only if the volume is within 5 % of the input (`MaxVolumeError`), the parts
  and holes match (`RequireSameTopology`, `RequireSameSolid`) and the surfaces are at most 2 % of the diagonal apart
  (`MaxWholeDistance`). It tries finer settings first.
- `QuadRemesher` checks its result. For a closed input it refuses a result with folded faces (`ResultCheck`) and runs an
  unclean one up to twice more at 0.85 and 0.75 of the edge length, so a result can have up to 1.8 times the faces
  (`RetryNotClean`). An open input is only reported.
- `MeshRobustRepair` also accepts a result that agrees with the input as given (`AcceptInputAsGiven`).
- `PolyhedralGeodesicDistance` computes a refused or stopped run a second time and returns it only if proven
  (`SecondAttempt`).
- `MeshAlphaWrap` does not enter a space through a gap narrower than the ball
  (`GuardNarrowPassages`).
- `MeshAutoRepair` checks its result for crossing triangles.
- `MeshRobustRepair` notes lost surface in `ResultLosses` (`MarkLostSurface`). A result that lacks more than 10 % of the surface is refused, with the mesh and the reason (`MaxLostSurfaceShare`).
- `Remesher.KeepNarrowGaps` is on (off in `RemesherPro`, `RegionRemesher` and `EdgeLoopRemesher`).
- `MeshRobustRepair` repairs a result that lost an inside-out part once more (`ResolveLostParts`).
- `SmoothedHoleFill` fills inside the hole and leaves the surrounding triangles alone where it can (`KeepSurroundings`).
- `PolyhedralGeodesicDistance` counts a run whose stated error is above 1e-4 of the mesh size as failed.
- `Box3d.Contain(points)` keeps what the box held before, like `Contain(point)` and every other box type. In 1.0.324 it
  fitted the box to the new points only; `Box3d.FitExtents(points)` does that now.

### Known limits

Cases where the library reports success and the result can be wrong:

- `MeshRobustRepair` can lose an open part that is inside out and lies beside another part.
- `MeshRobustRepair`: its solidify step can fill narrow gaps and close an open shell with a false lid, without a mark in
  `ResultLosses` ([#3719](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3719)).
- `MeshRobustRepair` can end in the alpha wrap with only a thin skin around the surface and most of the solid missing.
  The result is marked `EnclosedSpace` in `ResultLosses`, as are right results around enclosed air, eg a lampshade;
  `RefuseWrapMissingVolume` (off by default) refuses both ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)).
- `MeshRobustRepair` and `MeshAutoRepair`: in a file that has triangles stored twice and also gaps or turned triangles, an
  edge of the surface can be turned.
- `MeshRobustRepair`, when it falls back to its grid: a body with walls thinner than a grid cell can lose walls. Such
  bodies are put back where possible; `BodiesLost` counts only those that are more than half missing.
- `MeshAutoRepair` on its own can drop almost the whole surface of a cracked file and return `true`, when the cracks are just
  wider than the welding distance. `SolidBooleanPipeline` with `InputRepair` checks for this.
- `MeshRobustRepair`: a small part far from a large body can come out flat, with no mark ([#4386](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4386)).
- `ExactMeshPartition`: where faces of two solids lie in one plane, a material can touch itself along a side that the
  rounding made, and the result still says `RoundingClean` ([#4397](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4397)).
- `TerrainSlopeDesign`: a wall that a toe reaches only at its start stays by design. `TerrainLeftAtToe` and `Message` name
  such places within `Tolerance` of the toe; the status is `Success`.
- `MeshOffset` can leave out surface or gaps thinner than about a grid cell with status `Success`. `SurfaceComplete` and
  `BandCertified` are then false, except for parts thinner than about 0.02 cells and at most a cell away
  ([#2623](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2623)).
- `PointCloudNormals`: two thin slabs with a narrow gap, or a wall sampled much more sparsely on one side, can give
  confident normals that point the wrong way. This is a limit of the method (see the point cloud guide).
- `MeshRobustRepair` can remove thin walls of web and game models (up to 10 % of the surface) and still report success. `ResultLosses` and
  `LostSurfaceShare` say so.
- `ExactMeshBoolean` expects closed, outward-oriented solids. An inside-out input returns `Success` with a wrong solid. Use
  `SolidBooleanPipeline`, which refuses it.

**[open: inside-out input to `ExactMeshBoolean` will be refused if PR 4490 is merged; drop that limit then]**

A check of the less used classes is still running and finds wrong results in some of them
([#3930](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3930)).

Other limits:

- `TerrainSlopeDesign` without `LocalFrame`, at map coordinates, can refuse a design because of a pinched vertex;
  `LocalFrame` avoids it.
- `SmoothedHoleFill.OffsetDistance` has almost no effect with the default settings, as in 1.0.324 ([#4191](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4191)).
- Exact booleans: some results with parts that touch along an edge still cross themselves there. They are reported as not
  clean ([#3379](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3379)).
- Nearly coplanar terrain sheets can, rarely, give results that are reported as not clean.
- A plain `Remesher` can shrink thin walls from their edges; `LostVolume` reports a loss above 25 % of the closed parts, and
  `GuardedRemesh` keeps the walls.
- `MeshOffset` is slow at small distances ([#3201](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3201)).
- `MeshConvexDecomposition` takes more than 20 s on a few print files (17 of 600 random models) ([#3130](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3130)).
- `MeshMiteredOffset` and `QuadRemesher` are experimental.
- glTF and GLB: coordinates stay Y-up in metres; materials, Draco and meshopt are not supported.

### Licence

Boost Software License 1.0, with vendored code under MIT and Zlib terms (`THIRD-PARTY-NOTICES.txt`, included in the package). The Clipper2
add-on also contains code under BSD-2-Clause terms.

### Files

`geometry3Sharp.Robust.<version>.nupkg`, its symbol package and, separately, `geometry3Sharp.Clipper2.<version>.nupkg`. The packages are
not on NuGet. The assembly is still `geometry3Sharp.dll` with the namespaces `g3` and `gs`.

---

## Package description (draft)

For `<Description>` of `geometry3Sharp_netstandard.csproj` (now "C# library for 2D/3D geometric computing and triangle mesh processing"):

> Triangle mesh and 2D/3D geometry library for .NET: mesh files, repair, exact booleans, remeshing, simplification,
> offsets, triangulation and queries. A maintained fork of gradientspace/geometry3Sharp 1.0.324.

## Before publishing (not part of the notes)

- Fill the **[open: ...]** places from the verdict runs ([#4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466)),
  then give the README's "What is supported" the same numbers.
- Update the limits against the released commit. Last checked on 2026-12-28 against `5236e5c4`.
