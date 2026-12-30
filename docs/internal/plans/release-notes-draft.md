# Release notes, first GitHub release (2.0.0-beta.1)

The owner releases this beta on 2026-12-30 with its limits named; further measurements follow and their fixes go into
beta 2. This replaces the rule of 2026-12-25 to wait for every core feature. The text below the line, up to the next
line, is the text of the GitHub release.

---

## geometry3Sharp.Robust 2.0.0-beta.1

A maintained fork of [gradientspace/geometry3Sharp](https://github.com/gradientspace/geometry3Sharp). Most code written
against upstream `1.0.324` keeps compiling: the public API is checked against that package when this one is built. The
exceptions: `Util.ParseInt` returns `int` instead of `float`, the fields `DMeshAABBTree3.box_centers`, `box_extents` and
`Remesher.vModifiedV` (all `protected`) have other types, and there is no .NET Framework 4.5 build (`netstandard2.0` needs
4.6.1 or later). One break in behaviour: `StandardMeshReader.ReadMesh` now throws for 3MF, glTF and GLB files and for
files with several meshes, where it returned the first mesh and dropped the rest; call `ReadMeshes` (one mesh per object)
or `ReadMergedMesh` (all as one) instead. Some behaviour changed, mostly bug fixes: read [Changes for users of 1.0.324](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/v2.0.0-beta.1/docs/UPSTREAM_CHANGES.md)
before you upgrade. Remove a reference to upstream's
`geometry3Sharp` package first: both contain `geometry3Sharp.dll`.

**This is a beta.** Read "Not measured yet", "Missed quality bars" and "Known limits" before you rely on a result.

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

### Not measured yet

- **How often repair gives a wrong result on large real files is not known for this release.** A random sample runs after
  the release, and its fixes go into beta 2. The last rate is from 27 December on an older state and files of mixed size:
  right shape on 197 of 200 print files and 146 of 300 web files; wrong without a mark: 2 of the 200 print results and
  17 of the 300 web results
  ([#4098](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4098#issuecomment-8122300761)). Much has changed since.
- Searches for errors on small web files (about 3,500 files, chosen for being hard) found a handful of wrong results
  without a mark. The ones found are marked now. That is no rate.

### Missed quality bars

Each core feature has a bar against a reference tool, set before the run. These were missed:

| Feature | Bar | Measured |
|---|---|---|
| Tetrahedral meshing against fTetWild | no model more than 1 % off in volume | 10 of 176 closed models are. Right on 169 against 154, with fewer tets ([run](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8172038152)) |
| `SolidBooleanPipeline` against MeshFix, then Manifold | right at least as often | 122 against 146 of 204 operations. That chain also returned 40 bad results without a word; ours refused 82 and none it answered is known to be wrong |
| `MeshConvexDecomposition` against CoACD | success at most 7 points behind | 27 against 34 of 35 small web models. An overlap fallback added since gives about 29 by a local check, still missed ([run](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8205092971)) |
| `MeshAlphaWrap` loss mark | at most 5 % false alarms | 18 of 191 right results marked (9.4 %), 15 of them on open inputs; 123 of 133 losses caught ([run](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8193898475)) |
| `MeshAlphaWrap` against CGAL at default sizes | no slower | right as often (10 against 9 of 200: the default wrap is coarse), but 0.85 s against 0.17 s in the median |

### What you can rely on

"Supported" is a promise about defects: a wrong result is fixed first, and the API stays compatible. It does not say that
nothing fails. "Clean" means closed, manifold, no self-intersection, no degenerate triangle. The numbers come from
different commits of December, not all from the released one.

| Supported | Measured on real files | Main limit |
|---|---|---|
| Reading and writing OBJ, STL, OFF, PLY, 3MF, glTF/GLB | 467 print files read without lost area; nothing lost silently on 55 files with objects and attributes | Reading drops a repeated triangle; STL also drops triangles whose corners weld. glTF is not axis- or unit-converted |
| `ExactMeshBoolean` | 3,300 of 3,300 operations on clean print pairs clean or consistently empty (November, `AllowOpenMeshes = true`); 60 of 60 with plain defaults on 28 December | Input must be closed and outward |
| `SolidBooleanPipeline` | 100 random pairs of web models: 122 of 204 judged operations right, none known wrong | Refuses 4 of 10 judged operations on web models (see below) |
| `MeshRobustRepair` | no rate for this release (see "Not measured yet") | Can give a wrong result without a mark. Can lose thin walls; some files take minutes |
| `MeshAlphaWrap` | at 3D-print sizes right on 126 of 200 print files, CGAL 111; not shown better if CGAL's time-outs count as right | At default sizes the wrap is coarse. Goes inside through wide openings. A space behind a narrow gap that is itself thinner than `2 * Alpha` is not guarded, and `GuardNarrowPassages` does nothing where `Alpha` is at most `2 * Offset` |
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

**Usable with a stated limit:**

- `MeshOffset`: within tolerance on 371 of 400 cases, OpenVDB 322; about 3 times as slow, and slow at small distances.
- Hole filling: on cut patches in clean closed print files right more often than MeshFix (139 against 127, 50 against 40
  and 12 against 9 of 150 at 0.5 %, 5 % and 15 % of the surface). A large fill can have the wrong shape without a mark.
- Tetrahedral meshing: closed inputs are meshed without an alpha wrap, open ones with it (volume can drift on thin parts).
- `Remesher` (use `GuardedRemesh`, which checks its result), `Reducer` (checks for crossings only), deformation (a motion
  can cross the mesh over itself), TPMS lattices, exact geodesics (97 of 100 answered; needs triangles with area), heat
  geodesics (approximate), UV atlas (slower than xatlas, with more seams), plane cut, terrain (243 of 253 slope designs
  right on 100 tiles without `LocalFrame`), convex decomposition, sweep along a line (120 of 120 clean), Minkowski sum with
  one convex operand (40 of 40 clean, large sums are slow).

**Experimental** (may change or go in any version; classes of upstream 1.0.324 keep their API): `MeshMiteredOffset`,
`QuadRemesher`, hex meshing, point cloud to surface, rotational sweep, `MeshSkinWeights`, `MeshSlicer`,
`MeshSheetExtension`, `OverhangAnalysis`, `Nesting2d`, subdivision surfaces, glTF PBR materials and texture baking,
`TerrainTilePyramid`, `MeshTangents`, `MeshLayoutOptimizer`, `MeshAttributeBaker`, the Godot adapter and every other new
class without a rate on real data.

The supported features are also listed in [What is supported](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/v2.0.0-beta.1/README.md#what-is-supported); its
boolean row shows an older, larger run.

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
- `MeshConvexDecomposition` falls back to overlapping hulls where it cannot keep them apart and says so
  (`UsedOverlapFallback`); set `AllowOverlapFallback = false` to get the failure instead.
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
- `Reducer` at plain defaults can report success with a result far from the input. On 200 fresh web models 6 results with
  the asked count reached were more than 2 % of the diagonal away without a sign in `LargestErrorEstimate`. Results at
  counts that can't be reached were far off more often (28 of 592 above 5 %); they are handled better since then, not
  measured again on that sample. `SolidOps.Simplify` warns where it finds more than 2 %. Check `TargetReached`.
- `TerrainSlopeDesign`: a wall that a toe reaches only at its start stays by design. `TerrainLeftAtToe` and `Message` name
  such places within `Tolerance` of the toe; the status is `Success`.
- `MeshOffset` can leave out surface or gaps thinner than about a grid cell with status `Success`. `SurfaceComplete` and
  `BandCertified` are then false, except for parts thinner than about 0.02 cells and at most a cell away
  ([#2623](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2623)).
- `PointCloudNormals`: two thin slabs with a narrow gap, or a wall sampled much more sparsely on one side, can give
  confident normals that point the wrong way. This is a limit of the method (see the point cloud guide).
- `MeshRobustRepair` can remove thin walls of web and game models (up to 10 % of the surface) and still report success.
  `ResultLosses` says so from 0.1 % of the input's surface on (`SmallLossMarkShare`); smaller losses have no mark.
- `MeshRobustRepair` reads walls or copies that lie very near each other as one and can fill the space between them, or
  give a very thin plate many times its thickness ([#4680](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4680), [#4681](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4681)). Such a result is marked
  `ThickenedSurface` or `NarrowSpace` where it has more than 1.25 times the volume of the solids in a careful reading of
  the file. Most are marked, some are not (11 of 64 wrong results on built files); smaller fills and results that lose
  volume have no mark. Seen on built files only.
- `MeshRobustRepair` and `MeshAutoRepair` can close a space that was open to the outside and make it a hollow space. It is marked
  (`UnclearHollowSpace`, `NarrowSpace`, `DoubtfulHollowSpaces`) where the lid has at least 0.1 % of the surface; smaller ones are not
  ([#4679](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4679)).
- `MeshRobustRepair` can accept a small far part that comes out flat ([#4386](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4386)).
- `MeshAutoRepair` keeps your triangles and need not give a clean result or the right shape. On 100 broken print files it
  warned of crossings on 72 of 73 wrong results. A hollow space thinner than the welding distance can be lost.
- `ExactMeshBoolean` can bend or drop features below about 2e-6 of the diagonal while `RoundingClean` stays true
  (booleans options page; [#4682](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4682)).
- `TpmsLattice` with status `Ok` often has loose parts: on 100 real domains with coarse cells (`Divisions = 16`) all
  results were `Ok`, 65 had more parts than the domain has bodies, and 18 were more than 0.015 off the asked volume
  fraction of 0.3 ([#4521](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/4521)). A small body of a domain can end up empty
  ([#4739](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4739)).
- `AutoHoleFill` can "fill" a crack with a triangle of no area and return `true`, in a mesh that already has a triangle of
  no area ([#4683](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4683)).

Less used classes are less checked; more wrong results are likely there.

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
- `ExactMeshSweptVolume` can run out of memory on a large model (seen at 181,000 triangles) ([#4570](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4570)).
- `MeshRobustRepair` can take minutes, and one of its steps does not react to `Cancel` ([#4731](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4731)).
- `MeshTetrahedralization` refuses some damaged closed shells that touch or lie in a hollow ([#4729](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4729)).
- `MeshMiteredOffset` and `QuadRemesher` are experimental.
- glTF and GLB: coordinates stay Y-up in metres; materials, Draco and meshopt are not supported.

### Licence

Boost Software License 1.0, with vendored code under MIT and Zlib terms (`THIRD-PARTY-NOTICES.txt`, included in the package). The Clipper2
add-on also contains code under BSD-2-Clause terms.

### Files

`geometry3Sharp.Robust.2.0.0-beta.1.nupkg`, its symbol package and, separately, `geometry3Sharp.Clipper2.2.0.0-beta.1.nupkg`.
The packages are not on NuGet. The assembly is still `geometry3Sharp.dll` with the namespaces `g3` and `gs`.

---

## Package description (draft)

For `<Description>` of `geometry3Sharp_netstandard.csproj` (now "C# library for 2D/3D geometric computing and triangle mesh processing"):

> Triangle mesh and 2D/3D geometry library for .NET: mesh files, repair, exact booleans, remeshing, simplification,
> offsets, triangulation and queries. A maintained fork of gradientspace/geometry3Sharp 1.0.324.

## Before publishing (not part of the notes)

The steps are in [release-github.md](release-github.md), section 4. Limits last checked on 2026-12-30 against `3ecfd45d8` and pull request #4740 (`891acefa`).
