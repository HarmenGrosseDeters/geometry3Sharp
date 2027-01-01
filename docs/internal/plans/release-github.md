# What is missing for a GitHub release

List of 2026-12-22 for the owner; nothing here has been released. Direction (owner 2026-12-20): a GitHub release with notes first, NuGet later. Rank 2 of
[week-2026-12-21.md, section 13](week-2026-12-21.md#13-core-first-owner-2026-12-22). Checked on master `7fba879ef`: `dotnet pack` works (API check against 1.0.324 included), there is no release
of the library (the tags are the five old `nuget-*` ones and a pre-release that only holds test data).

**Released 2026-12-30, 17:41 (Berlin):** [v2.0.0-beta.1](https://github.com/HarmenGrosseDeters/geometry3Sharp/releases/tag/v2.0.0-beta.1), a GitHub pre-release on commit `e0b12561`, with the
`geometry3Sharp.Robust` and Clipper2 packages and the symbol package. Nothing went to NuGet. The text below is the
plan as it stood before; section 4 stays the steps for a later release.

**2026-12-30:** the owner releases the beta today with named limits. A green full build of the released commit is the
gate; open measurements follow in beta 2.

## 1. Before a release

| Id | Missing | Why | Who |
|---|---|---|---|
| G1 | End criteria E1 and E5 of the week plan and R1; the leak of alpha wrap (#2965, PR #3274), or alpha wrap moves down in section 2 | a first release should not contain known silent errors on 3D-print files | boolean and repair threads |
| G2 | Licence notice of the vendored code in the package | `math/CoreMath` is MIT (CORE-MATH, CoreMathSharp, musl), and so are a few older ports; MIT asks for the notice in every copy | PR #3296 adds the notices and names MIT in the licence field (approved by the owner 2026-12-22) |
| G2b | Three ports with unclear or other terms | done with PR #3315: `MeshICP` and `MeshRepairMetrics.erfc` are written again from published mathematics, `gParallel.for_each` is removed | none |
| G3 | Package identity | Decided by the owner (2026-12-22): package `geometry3Sharp.Robust` (assembly and namespaces unchanged), authors "Ryan Schmidt, geometry3Sharp.Robust contributors, Claude", copyright notices unchanged, no owner name. No NuGet publication before the core functions are robust; a GitHub release is not urgent either | prepared in PR #3327 |
| G4 | Version and tag | Decided by the owner (2026-12-22): `2.0.0-beta.1`, without the beta label once the core is robust. Tag `v2.0.0-beta.1` set on 2026-12-30 | done |
| G5 | Support table in the README | the README listed every class in the same tone. The owner agreed to the groups of section 2 (2026-12-22) | PR #3327 |
| G6 | Release notes | `docs/UPSTREAM_CHANGES.md` covers changed behaviour; new operations and known limits need one page | this thread |
| G7 | A green nightly run | the four runs of 2026-12-19 to 2026-12-21 all failed; the open nightly issues are both about MiteredOffset (#2363, #3194) | MiteredOffset threads; the causes of the last four are not checked here |
| G8 | One recommended call | the README example is the exact boolean, which is right only for valid input; it should show the pipeline once E1 to E6 and S6 of the [week plan](week-2026-12-21.md) (13.2) are met | boolean thread |
| G9 | The Clipper2 addon | Decided by the owner (2026-12-22): a separate second file; it carries `2.0.0-beta.1`, because a stable package must not depend on a prerelease (NU5104) | prepared in PR #3327 |

State on 2026-12-25 (master `4d423f74`): G2, G2b, G3, G5, G6 and G9 are done (PRs #3296, #3315, #3327; notes in
[release-notes-draft.md](release-notes-draft.md)). G1: the alpha wrap leak report #2965 is closed. G8: the README's
first program calls `SolidBooleanPipeline`, which refuses open and inside-out
input. G7 is open until a
nightly run is green on the release commit (one was green on `ebf26e00`, one on `502c41d7`; both are older than batch
four, `e5f2c951`). G4: the tag is the owner's. The owner decided on
2026-12-25 that the beta goes out as a GitHub release, without NuGet, with its known limits named, once the reviewed pull
requests are merged and a nightly run is green. Sweeps and Minkowski sums are part of it, listed by their real-data rates.

## 2. Supported, usable, experimental (agreed by the owner, 2026-12-22)

| Group | Modules | Promise |
|---|---|---|
| Supported | reading and writing files, exact boolean, `SolidBooleanPipeline`, `MeshRobustRepair`, alpha wrap, 2D triangulation and polygons, winding numbers | defects with a wrong result are fixed first; API stays compatible |
| Usable with stated limits | hole filling, `MeshOffset`, `Remesher`, `Reducer`, deformation, tetrahedra, TPMS lattices, geodesics, UV atlas, plane cut, terrain, convex decomposition, sweep along a line, Minkowski sum | the README names the measured limit. Work beyond bug fixes only on the groups marked "now" in [feature-groups.md](feature-groups.md) |
| Experimental | `MeshMiteredOffset` until its packages are done, `QuadRemesher`, hex untangler, point cloud to surface, rotational sweep, and every module without a real-data rate | new classes may change or go in any version; classes of upstream 1.0.324 keep their API (enforced by `dotnet pack`) |

The rates are in the assessment of 2026-12-22 (project files) and partly on #1786 or in the module's guide. File reading, 2D triangulation and winding numbers have no rate of their own on real data yet; they need one before the table goes into the README. A module moves up only with a number on real data. "Supported" is a promise about defects, not a claim that nothing fails.

## 3. After the first release

- NuGet: the ID `geometry3sharp` belongs to upstream, so it needs another ID or the upstream owner.
- A fresh random sample for every later version, so that the numbers in the README stay true.
- An import check for 3MF on a larger real sample. glb files are checked against a second reader (`end_to_end.py import`); for 3MF only single files were.

## 4. How a release would be made

Steps for `2.0.0-beta.1`, in this order:

1. Fix the release commit: the `master` commit that holds the last code change and the final notes. Run `ci.yml` by hand
   on it without `batch` (all jobs, the full net48 suite included) and `nightly` ("Run workflow"). Both must be green.
   A docs-only commit after those runs is fine; the tag then goes on the last commit that changed code.
2. Check the known limits of the [notes](release-notes-draft.md) against the pull requests merged since their last check.
3. Start the workflow `release` by hand (Actions tab, "Run workflow") with the full commit SHA, the version and `dry_run`
   on. It checks that the commit is on `master`, that the version matches the csproj files and that tag and release are
   new; it packs both packages, searches them for the build path, runs both package smoke tests and takes the text of the
   [notes](release-notes-draft.md) from that commit. Look at the files in the run's artifact `release`.
4. Start it again with the same inputs and `dry_run` off. It does the same and then creates the tag
   `v<version>` on the commit and the GitHub pre-release with the text and the package files. Nothing goes to NuGet.

A release by hand, if the workflow cannot publish: `dotnet pack` both projects with
`-p:ContinuousIntegrationBuild=true`, then create the tag and a pre-release on the release page and attach the files.

If step 4 fails halfway, a second start can stop with "the release exists" or "the tag exists". Look before starting again:

- A draft release `v<version>` stays when the run was killed or timed out during the upload, or the clean-up failed.
  Delete the draft on the release page.
- A tag `v<version>` without a release can stay when publishing succeeded but its answer was lost. Check that the tag is
  on the intended commit, then delete it.

The workflow never overwrites a tag or a release. From the build to the publishing run, merge no other change under
`.github/workflows/`: GitHub may then refuse the run's token.

Prior art: Manifold [publishes on GitHub](https://github.com/elalish/manifold/releases) with a tag, a list of changes and a few files. The smallest version of that here is a tag, the notes of G6 and the two files that `dotnet pack` already makes, uploaded by hand. The release workflow
(owner 2026-12-30) is started by hand only; a release is published only on the owner's word.
