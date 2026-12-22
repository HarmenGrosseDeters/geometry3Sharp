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

### Known limits

- `ExactMeshBoolean` expects closed, outward-oriented solids. An inside-out input returns `Success` with a wrong solid. Use
  `SolidBooleanPipeline`, which refuses it.
- Nearly coplanar terrain sheets can give results that are reported as not clean ([#2978](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2978)).
- On web and game models with thin walls, repair can remove the walls without saying so.
- `MeshAlphaWrap` can leak through gaps narrower than the ball, and its size and time change with tiny changes of the input
  ([#2965](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2965), [#3027](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3027)).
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

- Update the limits and rates against the released commit; several changes are in review.
- The end-to-end boolean rates are being counted again; the support table marks them as pending.
