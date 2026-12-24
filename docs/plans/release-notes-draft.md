# Release notes, first GitHub release (draft)

Draft for the owner; nothing is released. Name, version and authors are decided
([release-github.md](release-github.md), G3 and G4); the release waits until the core functions are robust. The text below the line is what would go into the GitHub release.

---

## geometry3Sharp.Robust 2.0.0-beta.1

A maintained fork of [gradientspace/geometry3Sharp](https://github.com/gradientspace/geometry3Sharp). Most code written
against upstream `1.0.324` keeps compiling: the public API is checked against that package when this one is built. The
exceptions: `Util.ParseInt` returns `int` instead of `float`, the fields `DMeshAABBTree3.box_centers`, `box_extents` and
`Remesher.vModifiedV` (all `protected`) have other types, and there is no .NET Framework 4.5 build (`netstandard2.0` needs
4.6.1 or later). Some behaviour changed, mostly bug fixes: read [Changes for users of 1.0.324](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/docs/UPSTREAM_CHANGES.md)
before you upgrade. Remove a reference to upstream's
`geometry3Sharp` package first: both contain `geometry3Sharp.dll`.

### New since 1.0.324

- Exact mesh booleans (`ExactMeshBoolean`) and a pipeline for imperfect inputs (`SolidBooleanPipeline`).
- Mesh repair with a checked result (`MeshRobustRepair`) and alpha wrapping (`MeshAlphaWrap`).
- Reading and writing PLY, 3MF and glTF/GLB, and `ReadMergedMesh` for files with several parts.
- Exact 2D Delaunay, constrained and quality triangulation.
- Certified offsets, tetrahedral meshing, exact geodesics, UV atlases, terrain tools.
- `g3cli`, a command-line tool and MCP server.
- Targets `net10.0` and `netstandard2.0`.

### What you can rely on

See [What is supported](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/README.md#what-is-supported).

### Defaults that may surprise you

These checks and retries are on unless you turn them off. A result that older builds of this fork returned as success can
now be refused or differ.

- `Remesher.SeparateSweeps` is on (off in `RemesherPro`, `RegionRemesher` and `EdgeLoopRemesher`): all splits run first,
  then all collapses, then all flips.
- The default tet mesher reports `Success` only if the volume is within 5 % of the input (`MaxVolumeError`) and the parts
  and holes match (`RequireSameTopology`). It tries finer settings first.
- `QuadRemesher` checks its result. For a closed input it refuses a result with folded faces (`ResultCheck`) and runs an
  unclean one up to twice more at 0.85 and 0.75 of the edge length, so a result can have up to 1.8 times the faces
  (`RetryNotClean`). An open input is only reported.
- `MeshRobustRepair` also accepts a result that agrees with the input as given (`AcceptInputAsGiven`).
- `PolyhedralGeodesicDistance` computes a refused or stopped run a second time and returns it only if proven
  (`SecondAttempt`).
- `MeshAlphaWrap` does not enter a space through a gap narrower than the ball
  (`GuardNarrowPassages`).
- `MeshRobustRepair` notes lost surface in `ResultLosses` (`MarkLostSurface`); mesh and status are not changed by it.
- `Remesher.KeepNarrowGaps` is on (off in `RemesherPro`, `RegionRemesher` and `EdgeLoopRemesher`).
- `SmoothedHoleFill` fills inside the hole and leaves the surrounding triangles alone where it can (`KeepSurroundings`).
- `PolyhedralGeodesicDistance` counts a run whose stated error is above 1e-4 of the mesh size as failed.

### Known limits

Cases where the library reports success and the result can be wrong:

- Exact booleans: where parts of the result touch along an edge and are nearly coplanar there, rounding can push one
  slightly into the other, with `RoundingClean` true ([#3379](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3379)).
- Exact booleans: a tiny separate part within about 1e-6 of another surface can end up inside it, also with
  `StrictRounding` ([#3463](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3463)).
- `MeshRobustRepair` can remove an inside-out part that is joined to the rest and report a clean success. The loss is
  listed in `ResultLosses` ([#3413](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3413)).
- `MeshRobustRepair` can end in the alpha wrap with only a thin skin around the surface and most of the solid missing.
  `RefuseWrapMissingVolume` (off by default) refuses such a result ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)).
- `MeshRobustRepair`: when the repair falls back to its grid (`UsedSolidify`), a closed body with walls thinner than a
  grid cell, inside a hollow space, can vanish or lose walls with `Apply()` true. `ResultLosses` shows it only above 1 % of the
  input's surface ([#3513](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3513)).
- `MeshRobustRepair`, and `SolidBooleanPipeline` with `InputRepair = AutoRepair`: triangles stored a second time with their own
  vertices can turn an edge of the surface, so that it lies off the input. The result counts as clean and `ResultLosses` does not
  show it. `MeshAutoRepair` does the same and returns `true` ([#3654](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3654)).
- `MeshRobustRepair`, and `MeshAutoRepair` with `PostRepairCleanup`, can cut off the edge of a thin wedge (under 5 degrees) in a
  file with turned-over triangles. The result counts as clean and `ResultLosses` does not show it
  ([#3658](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3658)).
- `MeshAutoRepair` can drop almost the whole surface of a cracked file and return `true`, when the cracks are just wider
  than the welding distance. `SolidBooleanPipeline` with `InputRepair = AutoRepair` or `AutoRepairThenRobust` can then
  report success ([#3414](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3414)).
- With `InputRepair = AutoRepair`, a solid that exactly fills a hollow space and has one of its own comes out filled
  ([#3446](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3446)).
- `MeshOffset` can leave out surface or gaps thinner than about a grid cell with status `Success`. `SurfaceComplete` and
  `BandCertified` are then false, except for parts thinner than about 0.02 cells and at most a cell away
  ([#2623](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2623)).
- `PolyhedralGeodesicDistance`: on meshes with needle triangles a finished run can report distances that are far too long
  ([#3424](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3424)).
- `PointCloudNormals`: two thin slabs with a narrow gap, or a wall sampled much more sparsely on one side, can give
  confident normals that point the wrong way ([#3428](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3428), [#3465](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3465)).
- `MeshRobustRepair` can remove thin walls of web and game models and still report success. `ResultLosses` and
  `LostSurfaceShare` say so.
- `ExactMeshBoolean` expects closed, outward-oriented solids. An inside-out input returns `Success` with a wrong solid. Use
  `SolidBooleanPipeline`, which refuses it.

Other limits:

- Nearly coplanar terrain sheets can, rarely, give results that are reported as not clean (the case that was open is closed,
  [#2978](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2978); some crafted thin walls remain).
- A plain `Remesher` can shrink thin walls from their edges; `LostVolume` reports a loss above 25 % of the closed parts, and
  `GuardedRemesh` keeps the walls ([#3454](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3454)).
- `MeshOffset` is slow at small distances ([#3201](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3201)).
- `MeshConvexDecomposition` takes more than 20 s on many print files ([#3130](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3130)).
- `MeshMiteredOffset` and `QuadRemesher` are experimental.
- glTF and GLB: coordinates stay Y-up in metres; materials, Draco and meshopt are not supported.

### Licence

Boost Software License 1.0, with vendored code under MIT and Zlib terms (`THIRD-PARTY-NOTICES.txt`, included in the package). The Clipper2
add-on also contains code under BSD-2-Clause terms.

### Files

`geometry3Sharp.Robust.<version>.nupkg`, its symbol package and, separately, `geometry3Sharp.Clipper2.<version>.nupkg`. The packages are
not on NuGet. The assembly is still `geometry3Sharp.dll` with the namespaces `g3` and `gs`.

---

## Before publishing (not part of the notes)

- Update the limits and rates against the released commit (limits and defaults checked against `2728be754e` on 2026-12-24);
  several fixes are in review.
