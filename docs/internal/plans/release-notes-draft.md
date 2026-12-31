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

**This is a beta.** Read "Not measured yet", "Where this beta falls short of its goals" and "Known limits" before you rely on a result.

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

How often repair gives a wrong result on large real files has not been measured for this release. A random sample runs
after the release, and its fixes go into beta 2.

**`MeshRobustRepair` can lose or change parts of a damaged model without a warning, on small files too. Compare the
result with the input.** Some small models take minutes, so give a repair a time limit of your own.

### Where this beta falls short of its goals

- **Tetrahedral meshing:** the volume of the tetrahedra can differ noticeably from the input. Compare the two volumes if
  that matters.
- **`SolidBooleanPipeline`:** on damaged inputs it refuses often, also where repairing the files with other tools first
  would give a usable result. It prefers a refusal to a doubtful result.
- **`MeshConvexDecomposition`:** fails on some models, mostly large or damaged ones, and says so.
- **`MeshAlphaWrap`:** at default sizes the wrap is coarse and slow for what it gives. The loss mark also marks some
  results that are right, mostly on open inputs, and misses some losses. Choose `Alpha` for the detail you need.

### What you can rely on

"Supported" is a promise about defects: a wrong result is fixed first, and the API stays compatible. It does not say that
nothing fails. "Clean" means closed, manifold, no self-intersection, no degenerate triangle.

| Supported | Main limit |
|---|---|
| Reading and writing OBJ, STL, OFF, PLY, 3MF, glTF/GLB | Reading drops a repeated triangle; STL also drops triangles whose corners weld. glTF is not axis- or unit-converted |
| `ExactMeshBoolean` | Input must be closed and outward |
| `SolidBooleanPipeline` | Often refuses damaged inputs, above all those with large openings |
| `MeshRobustRepair` | Can lose or change parts of a damaged model without a warning, on small files too. Some files take minutes, small ones too |
| `MeshAlphaWrap` | Coarse at default sizes. Goes inside through wide openings. A space behind a narrow gap that is itself thinner than `2 * Alpha` is not guarded, and `GuardNarrowPassages` does nothing where `Alpha` is at most `2 * Offset` |
| 2D triangulation and polygons | `QualityMesh2` on outlines given as plain points and segments can stop at its point limit (status `PointLimit`), with triangles below the asked angle. Pass closed outlines as `Mesh2Ring` |
| Winding numbers | Near the surface of self-intersecting models a few points differ between the fast and the exact way |

**Booleans of damaged files:** `SolidBooleanPipeline` repairs a defective input by itself, checks the result against the
inputs as given, and refuses it where the check cannot confirm it. The larger the openings, the more often it refuses.
`Error` gives the first refusal, and `Report.Route` says what the repair did. Two settings return a result with a warning
instead of a refusal: `RepairOnRefusalRefuseNotConfirmed = false`, and `RepairOnRefusalNewSurface = true`, which also
closes openings by a guess. The warning `Report.RepairVolumeNotConfirmed` does not tell right from wrong, so check such a
result yourself.

**Usable with a stated limit:** `MeshOffset` (slow, above all at small distances), hole filling (a large fill can have
the wrong shape without a mark), tetrahedral meshing (open inputs go through an alpha wrap, and their volume can drift on
thin parts), `Remesher` (use `GuardedRemesh`, which checks its result), `Reducer` (checks for crossings only),
deformation (a motion can cross the mesh over itself), TPMS lattices, exact geodesics (needs triangles with area; some
runs are refused), heat geodesics (approximate), UV atlas (can be slow and make many seams), plane cut, terrain (some
slope designs do not come out right, fewer with `LocalFrame`), convex decomposition, sweep along a line and Minkowski
sum with one convex operand (large sums are slow).

**Experimental** (may change or go in any version; classes of upstream 1.0.324 keep their API): `MeshMiteredOffset`,
`QuadRemesher`, hex meshing, point cloud to surface, rotational sweep, `MeshSkinWeights`, `MeshSlicer`,
`MeshSheetExtension`, `OverhangAnalysis`, `Nesting2d`, subdivision surfaces, glTF PBR materials and texture baking,
`TerrainTilePyramid`, `MeshTangents`, `MeshLayoutOptimizer`, `MeshAttributeBaker`, the Godot adapter and every other new
class without a rate on real data.

### Defaults that may surprise you

These checks and retries are on unless you turn them off. A result that older builds of this fork returned as success can
now be refused or differ.

- `Reducer.CheckSelfIntersections` is on: if a `ReduceTo...` method made new crossings, the input is reduced again with
  `PreventSelfIntersections`. Set it to `false` for the old results.
- `Reducer.PatchMode` is `Automatic`: meshes from 500,000 triangles on are reduced on all cores. The result is another one than on
  one core, of the same quality in the mean, and the same on every machine. It is faster on several cores, a bit slower on
  one, needs more memory, and gains nothing when several large meshes are reduced at the same time. Where the asked count
  can't be reached (`TargetReached` is false), single models can end farther from the input than on one core. `Off` gives
  the old results. `SolidOps.Simplify`, `MeshOps.Simplify` and `g3cli simplify` change too and have no switch: use
  `Reducer` with `Off`.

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

#### Wrong results although the call reports success

| When | What you get | What you can do |
|---|---|---|
| `MeshRobustRepair`: walls or copies lie almost on top of each other | The space between them can be filled, or a very thin plate comes out much thicker. Most such results carry `ThickenedSurface` or `NarrowSpace`, not all ([#4680](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4680), [#4681](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4681)) | Compare the volume with what you expect |
| `MeshRobustRepair`: narrow gaps or slots, open shells | A gap can be filled, or an open shell gets a flat lid ([#3719](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3719)) | Look at the result; `MeasureAddedSurface` shows a lid as new surface, a filled gap has no sure sign |
| `MeshRobustRepair`, `MeshAutoRepair`: a recess or through-hole in a damaged file | It can be closed into a hollow space. Larger lids are marked, small ones are not ([#4679](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4679)) | Check for hollow spaces you do not expect |
| `MeshRobustRepair`: thin walls, small or damaged parts, an inside-out part beside another | Parts can be missing or come out flat ([#4386](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4386)). Many losses are marked in `ResultLosses`, but much of a small part can be missing with no mark (inside a hollow space, turned triangles, shattered). After the grid step `BodiesLost` counts only bodies more than half missing | Compare the parts and the surface with the input |
| `MeshRobustRepair`, `MeshAutoRepair`: triangles stored twice together with gaps or turned triangles | An edge of the surface can be turned | Look at sharp edges |
| `MeshAutoRepair` used alone: cracks a bit wider than the welding distance | It can drop most of the surface and return `true` | Compare the area with the input, or use `SolidBooleanPipeline` with `InputRepair` |
| `ExactMeshBoolean`: features very small compared with the whole model | They can be bent or dropped while `RoundingClean` stays true ([#4682](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4682)) | Run small parts on their own |
| `ExactMeshPartition`: faces of two solids in one plane | A material can touch itself along an edge while `RoundingClean` stays true ([#4397](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4397)) | Move one solid slightly |
| `Reducer`: strong reduction, above all of models with many parts or a count that cannot be reached | The result can lie far from the input with status success, and `LargestErrorEstimate` need not show it, also when the count is reached | Check `TargetReached`; `SolidOps.Simplify` warns |
| `MeshOffset`: surface or gaps thinner than about a grid cell | They can be left out with status `Success`. `SurfaceComplete` and `BandCertified` are then mostly false ([#2623](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2623)) | Read both flags, or use a finer cell |
| `TpmsLattice`: coarse cells or small bodies in the domain | Status `Ok` with loose parts, a volume fraction off the asked one, or a body left empty ([#4739](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4739)) | Check `LoosePartCount` and `RealizedVolumeFraction`, use smaller cells |
| `AutoHoleFill`: a crack in a mesh that already has a triangle of no area | The crack is "filled" with a triangle of no area and `true` ([#4683](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4683)) | Check the result for such triangles |
| `PointCloudNormals`: thin slabs with a narrow gap, or uneven sampling | Confident normals that point the wrong way | A limit of the method, see the point cloud guide |
| `TerrainSlopeDesign`: a wall that a toe reaches only at its start | The wall stays by design; status `Success` | Read `TerrainLeftAtToe` and `Message` |

Less used classes are less checked; more wrong results are likely there.

#### Limits that the library shows

| When | What you see | What you can do |
|---|---|---|
| `MeshRobustRepair` ends in the alpha wrap | A thin skin with most of the solid missing, marked `EnclosedSpace`; the mark also appears around wanted hollow air ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)) | Check marked results, or set `RefuseWrapMissingVolume` |
| `MeshAutoRepair` on a broken file | The result keeps your triangles and need not be clean or have the right shape; it usually warns of crossings, not always. A hollow space thinner than the welding distance can be lost | Use `MeshRobustRepair` for a clean solid |
| Exact booleans: parts that touch along an edge, or nearly coplanar terrain sheets | Sometimes reported as not clean ([#3379](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3379)) | Move an operand slightly |
| `MeshTetrahedralization`: some damaged closed shells that touch or lie in a hollow | Refused ([#4729](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4729)) | Repair the file first |
| Plain `Remesher` on thin walls or thin parts | They can shrink; `LostVolume` and `PartsLost` report large losses | Use `GuardedRemesh` |
| `TerrainSlopeDesign` at map coordinates without `LocalFrame` | A design can be refused | Set `LocalFrame` |
| `GeoTiffReader` with positions in degrees | Marked `GeographicPositions`; heights in feet and a LAS `CrsWkt` in degrees are not flagged ([#4480](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4480)) | Check the units |
| `SmoothedHoleFill.OffsetDistance` with default settings | Almost no effect ([#4191](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4191)) | Set `EnableLaplacianSmooth = false` and `SmoothAlpha = 0`, with a `TargetEdgeLength` of at most a quarter of the hole's width |

#### Time, memory and formats

- `MeshRobustRepair` can take minutes, also on small models. One of its steps does not react to `Cancel`
  ([#4731](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4731)), so where a time limit must hold, run the repair in a process that you can stop.
- `ExactMeshSweptVolume` can run out of memory on large models ([#4570](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4570)).
- `MeshOffset` is slow at small distances ([#3201](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3201)); `MeshConvexDecomposition` is slow on some models ([#3130](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3130)).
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
