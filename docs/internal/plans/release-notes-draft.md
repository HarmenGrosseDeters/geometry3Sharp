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
| Reading and writing OBJ, STL, OFF, PLY, 3MF, glTF/GLB | 467 print files read without lost area **[open: recheck of attributes]** | Reading drops a repeated triangle; STL also drops triangles whose corners weld. glTF is not axis- or unit-converted |
| `ExactMeshBoolean` | 3,300 of 3,300 operations on clean print pairs clean or consistently empty (November, `AllowOpenMeshes = true`); 60 of 60 with plain defaults on 28 December | Input must be closed and outward |
| `SolidBooleanPipeline` | 100 random pairs of web models: 122 of 204 judged operations right, none known wrong | Refuses 4 of 10 judged operations on web models (see below) |
| `MeshRobustRepair` | **[open: fresh random files, by degree of damage, beside MeshFix]** | 17 of 300 web results are wrong without a mark. Can lose thin walls; some files take more than 20 s |
| `MeshAlphaWrap` | **[open: comparison run beside CGAL]** | Goes inside through wide openings. Through a gap narrower than the ball it can still reach a space thinner than twice `Alpha`; `GuardNarrowPassages` does nothing where `Alpha` is at most twice `Offset` |
| 2D triangulation and polygons | 0 defects in 20,796 calls on 350 models | `QualityMesh2` on print-file cross-sections given as plain points and segments stops at its point limit on 17 of 100 and reports it (status `PointLimit`); many triangles can then stay below the asked angle. With closed outlines passed as `Mesh2Ring`: 0 of 86 |
| Winding numbers | No sign mismatch between fast and exact on 300 clean models | Near the surface of self-intersecting models a few points differ |

**Booleans of damaged files:** `SolidBooleanPipeline` repairs a defective input by itself, checks the result against the
inputs as given, and refuses it where the check cannot confirm it. On 100 random pairs of web models (204 operations that
could be judged) it answered 122, none of them wrong, and refused 82 (40 %). All 27 operations on closed files were
answered. With a small opening (less than 1 % of the surface) 9 of 48 were refused, with large ones (above 20 %) 30 of 33.
`Error` gives the first refusal, and `Report.Route` says what the repair did.

Two settings return a result with a warning instead of a refusal: `RepairOnRefusalRefuseNotConfirmed = false`, and
`RepairOnRefusalNewSurface = true`, which also closes openings by a guess. The warning `Report.RepairVolumeNotConfirmed`
does not tell right from wrong: on 10 refused pairs these settings gave 23 right and 6 wrong results out of 30 operations,
nearly all with the warning. Check such a result yourself
([#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786), measured on `8c5fe36f0`).

**Usable with a stated limit:** hole filling **[open: run with larger holes]**; `MeshOffset` **[open: run beside OpenVDB]**
(slow at small distances); tetrahedral meshing **[open: run on 200 models]** (closed inputs are meshed without an
alpha wrap by default, 48 of 49 fresh closed models right against 37 with the wrap, #4466; open inputs use the wrap); `Remesher` (use `GuardedRemesh`, which checks its result); `Reducer` (checks for crossings only); 2D quality meshing (17 of 100 cross-sections given as plain segments stop at the point limit, with status `PointLimit`); deformation (a motion can cross
the mesh over itself); TPMS lattices (some domains refused; on 20 of 100 real domains too little solid or loose pieces with status `Ok`); exact geodesics (97 of 100 answered; needs triangles with
area); heat geodesics (approximate); UV atlas (38 of 100 real models beyond our own limits for charts or distortion, with success); plane cut; terrain (243 of 253 slope designs right on 100 tiles without
`LocalFrame`); convex decomposition (slow on some models); sweep along a line (120 of 120 clean); Minkowski sum with one
convex operand (40 of 40 clean, large sums are slow).

**Experimental** (may change or go in any version; classes of upstream 1.0.324 keep their API): `MeshMiteredOffset`,
`QuadRemesher`, hex meshing, point cloud to surface, rotational sweep, `MeshSkinWeights`, `MeshSlicer`,
`MeshSheetExtension`, `OverhangAnalysis`, `Nesting2d`, subdivision surfaces, glTF PBR materials, `MeshTangents`,
`MeshLayoutOptimizer`, `MeshAttributeBaker`, the Godot adapter and every other new class without a rate on real data.

Sources of the supported rows are in [What is supported](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/README.md#what-is-supported). The `SolidBooleanPipeline` row is newer than that page (the run of #1786 above). Other rates come from the project's feature rating.

### Defaults that may surprise you

These checks and retries are on unless you turn them off. A result that older builds of this fork returned as success can
now be refused or differ.

- `Reducer.CheckSelfIntersections` is on: if a `ReduceTo...` method made new crossings, the input is reduced again with
  `PreventSelfIntersections`. Set it to `false` for the old results.
- `Reducer.PatchMode` is `Automatic`: meshes from 500,000 triangles on are reduced on all cores. The result is another one than on
  one core, of the same quality in the mean, and the same on every machine. At a quarter of the triangles 4 cores are about 1.4 times as
  fast; one core alone is about 12 % slower, and the peak needs about 1.6 times the memory. Where the asked count can't be
  reached (`TargetReached` is false), single models can end farther from the input than on one core. `Off` gives the old
  results. `SolidOps.Simplify`, `MeshOps.Simplify` and `g3cli simplify` change too and have no switch: use `Reducer` with `Off`.

- `Remesher.SeparateSweeps` is on, also in `RemesherPro` and `RegionRemesher` (off in `EdgeLoopRemesher`): all splits run first,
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
- `MeshTetrahedralization` meshes closed inputs without an alpha wrap (`Method`); the tets no longer enclose the input.
- `ExactMeshBoolean` refuses a closed input that is stored inside out where the result would lack that solid
  (`InsideOutInput`, `RefuseInsideOutInputs`).
- `Remesher.KeepNarrowGaps` is on, also in `RemesherPro` and `RegionRemesher` (off in `EdgeLoopRemesher`).
- `Remesher.KeepOpenBorders` is on: the open borders of a mesh no longer shrink (also `RemesherPro` and `RegionRemesher`; off in `EdgeLoopRemesher`).
- `MeshRobustRepair` repairs a result that lost an inside-out part once more (`ResolveLostParts`).
- `SmoothedHoleFill` fills inside the hole and leaves the surrounding triangles alone where it can (`KeepSurroundings`).
- `PolyhedralGeodesicDistance` counts a run whose stated error is above 1e-4 of the mesh size as failed.
- `Box3d.Contain(points)` keeps what the box held before, like `Contain(point)` and every other box type. In 1.0.324 it
  fitted the box to the new points only; `Box3d.FitExtents(points)` does that now.

### Known limits

Cases where the library reports success and the result can be wrong:

- `MeshRobustRepair` can lose an open part that is inside out and lies beside another part.
- `MeshRobustRepair` can fill a narrow gap or put a flat lid on an open shell, without a mark in `ResultLosses`: its
  grid closes what is narrower than a cell, eg slots of 0.14 % of the diagonal. A bowl of one sheet comes back as a solid
  with a flat top. Look at such results; `AddedSurfaceShare` (with `MeasureAddedSurface`) shows a lid as new surface, a
  filled gap has no sure sign ([#3719](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3719)).
- `MeshRobustRepair` can end in the alpha wrap with only a thin skin around the surface and most of the solid missing (up
  to 98 % on a built case, 73 to 89 % on two web files). The result is marked `EnclosedSpace` in `ResultLosses`. The mark
  also appears on usable results around enclosed air, eg a lampshade (all 5 marks among 16 wraps of random web models). Check marked results, or set
  `RefuseWrapMissingVolume` to refuse them ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)).
- `MeshRobustRepair` and `MeshAutoRepair`: in a file that has triangles stored twice and also gaps or turned triangles, an
  edge of the surface can be turned.
- `MeshRobustRepair`, when it falls back to its grid: a body with walls thinner than a grid cell can lose walls. Such
  bodies are put back where possible; `BodiesLost` counts only those that are more than half missing.
- `MeshAutoRepair` on its own can drop almost the whole surface of a cracked file and return `true`, when the cracks are just
  wider than the welding distance. `SolidBooleanPipeline` with `InputRepair` checks for this.
- `MeshRobustRepair`: much of a small part can be missing with no mark when it is a body inside a hollow space, has
  turned triangles, or is a shattered remnant of the same volume (repair guide, `PartsChanged`).
- `ExactMeshPartition`: where faces of two solids lie in one plane, a material can touch itself along an edge that the
  rounding made, and the result still says `RoundingClean`. About 50 of 28,000 generated scenes had one, none of 335 real
  scenes. Where this matters, move one solid slightly so that no faces share a plane
  ([#4397](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4397)).
- `Reducer` at plain defaults can report success with a result far from the input. On 200 fresh web models 31 of 592
  results were more than 5 % of the diagonal away, 28 of them at counts that can't be reached (run before #4703, which
  changed such results). With the count reached, 6 were more than 2 % away without a sign in `LargestErrorEstimate`.
  `SolidOps.Simplify` warns where it finds more than 2 % ([#4622](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4622), [#4686](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4686)).
- `TerrainSlopeDesign`: a wall that a toe reaches only at its start stays by design. `TerrainLeftAtToe` and `Message` name
  such places within `Tolerance` of the toe; the status is `Success`.
- `MeshOffset` can leave out surface or gaps thinner than about a grid cell with status `Success`. `SurfaceComplete` and
  `BandCertified` are then false, except for parts thinner than about 0.02 cells and at most a cell away
  ([#2623](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2623)).
- `PointCloudNormals`: two thin slabs with a narrow gap, or a wall sampled much more sparsely on one side, can give
  confident normals that point the wrong way. This is a limit of the method (see the point cloud guide).
- `MeshRobustRepair` can remove thin walls of web and game models (up to 10 % of the surface) and still report success.
  `ResultLosses` says so from 0.1 % of the input's surface on (`SmallLossMarkShare`); smaller losses have no mark.
- `MeshRobustRepair` can fill a hollow space or cover grooves without a mark: a bug search on small web files found 2 such
  results among 646 repaired ([#4098](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4098#issuecomment-8199907861), round 2 with the fixes of
  [PR 4707](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/4707)).
- `MeshAutoRepair` can turn tiny, far apart or flat parts inside out or collapse them, without a mark ([#4675](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4675) to
  [#4678](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4678)). `MeshRobustRepair` fills the space between close walls without a mark ([#4680](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4680)). Fixes for both are proposed
  in [PR 4707](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/4707).
- Repair can seal an open recess or through-hole into an inner cavity (1 to 3 of 20 looked-at web files, [#4679](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4679)).
- Also reported by the same search and being worked on: the wrap inflates a very thin plate ([#4681](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4681)), and an outer shell
  with many turned triangles around a second shell gives a hollow result in repair and tetrahedral meshing ([#4695](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4695) on a
  made shape, [#4698](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4698), [#4699](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4699)).
- `ExactMeshBoolean` can bend or drop features below about 2e-6 of the diagonal while `RoundingClean` stays true
  (booleans options page; [#4682](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4682), [#4688](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4688)).

A check of the less used classes is still running and finds wrong results in some of them
([#3930](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3930)).

Other limits:

- `GeoTiffReader` marks positions in degrees (`GeographicPositions`, with a note). Heights in feet beside positions in
  metres, and a LAS `CrsWkt` in degrees, are not flagged ([#4480](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4480)).
- `TerrainSlopeDesign` without `LocalFrame`, at map coordinates, can refuse a design because of a pinched vertex;
  `LocalFrame` avoids it.
- `SmoothedHoleFill.OffsetDistance` has almost no effect with the default settings, as in 1.0.324: on a test box the fill
  rose 0.04 for any offset from 0.05 to 0.5. To keep the offset, set `EnableLaplacianSmooth = false` and `SmoothAlpha = 0`,
  with a `TargetEdgeLength` of at most a quarter of the hole's width
  ([#4191](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4191)).
- Exact booleans: some results with parts that touch along an edge still cross themselves there. They are reported as not
  clean ([#3379](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3379)).
- Nearly coplanar terrain sheets can, rarely, give results that are reported as not clean.
- A plain `Remesher` can shrink thin walls from their edges; `LostVolume` reports a loss above 25 % of the closed parts, `PartsLost` one of a single part, and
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
- Update the limits against the released commit. Last checked on 2026-12-30 against `9fbe7914`.
