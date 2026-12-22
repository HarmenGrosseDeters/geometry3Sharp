# What is missing for a GitHub release

List of 2026-12-22 for the owner; nothing here has been released. Direction (owner 2026-12-20): a GitHub release with notes first, NuGet later. Rank 2 of
[week-2026-12-21.md, section 13](week-2026-12-21.md#13-core-first-owner-2026-12-22). Checked on master `7fba879ef`: `dotnet pack` works (API check against 1.0.324 included), one tag exists
(`thingi10k-full-data-20261107`), no release.

## 1. Before a release

| Id | Missing | Why | Who |
|---|---|---|---|
| G1 | End criteria S1 to S3 and R1 of the week plan | a first release should not contain known silent errors on 3D-print files | boolean and repair threads |
| G2 | Licence notice of the vendored code in the package | `math/CoreMath` is MIT (CORE-MATH, CoreMathSharp, musl). The notices are in the source headers, but the package holds only the Boost `LICENSE`, and MIT asks for the notice in every copy | small PR; the owner decides, licences are owner-only |
| G3 | Package identity | `PackageId`, `Authors`, `Company` and `Copyright` are those of upstream, so a user cannot tell the fork's package from upstream's | owner: name and author line |
| G4 | Version and tag | `1.1.0` stands in the project file, and no tag or release notes exist for it | owner: number |
| G5 | Support table in the README | the README lists every class in the same tone; a user cannot see what is robust (section 2) | this thread, after the owner agrees to section 2 |
| G6 | Release notes | `docs/UPSTREAM_CHANGES.md` covers changed behaviour; new operations and known limits need one page | this thread |
| G7 | A green nightly run | the four runs of 2026-12-19 to 2026-12-21 all failed; the open nightly issues are both about MiteredOffset (#2363, #3194) | MiteredOffset threads; the causes of the last four are not checked here |
| G8 | One recommended call | the README example is the exact boolean, which is right only for valid input; it should show the pipeline once S6 is met | boolean thread |

## 2. Supported, usable, experimental (proposal)

| Group | Modules | Promise |
|---|---|---|
| Supported | reading and writing files, exact boolean, `SolidBooleanPipeline`, `MeshRobustRepair`, alpha wrap, 2D triangulation and polygons, winding numbers | defects with a wrong result are fixed first; API stays compatible |
| Usable with stated limits | hole filling, `MeshOffset`, `Remesher`, `Reducer`, deformation, tetrahedra, TPMS lattices, geodesics, UV atlas, plane cut, terrain, convex decomposition, sweep along a line, Minkowski sum | the README names the measured limit; bug fixes only |
| Experimental | `MeshMiteredOffset` until its packages are done, `QuadRemesher`, hex untangler, point cloud to surface, rotational sweep, and every module without a real-data rate | may change or go in any version |

The rate behind each row is on #1786 or in the module's guide. A module moves up only with a number on real data. "Supported" is a promise about defects, not a claim that nothing fails.

## 3. After the first release

- NuGet: the ID `geometry3sharp` belongs to upstream, so it needs another ID or the upstream owner.
- A fresh random sample for every later version, so that the numbers in the README stay true.
- An import check for glTF and 3MF. So far only the 3D-print files were compared with another reader.

## 4. How a release would be made

Prior art: Manifold [publishes on GitHub](https://github.com/elalish/manifold/releases) with a tag, a list of changes and a few files. The smallest version of that here is a tag, the notes of G6 and the two files that `dotnet pack` already makes, uploaded by hand. A release
workflow would be a CI change and is the owner's decision; it is not needed for the first release.
