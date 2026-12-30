# Tetrahedra and volume meshing reference

Settings, statuses and measured limits. Back to the [task page](meshing-2d-and-tet.md).

---

## 3D Tetrahedral Meshing (`MeshTetrahedralization`)

- **Namespace & classes:** `gs.MeshTetrahedralization`, `gs.TetMeshMarkers`, `gs.TetMeshWriter`
- **Input / mutability:** Takes any triangle mesh (including soups, open or self-intersecting meshes) and builds a valid volumetric tetrahedral mesh; the input is not changed.
- **Two ways, chosen by itself (`Method`, default `Automatic`):**

| Input and options | How the tets are made |
|---|---|
| closed, no size or wrap option set | without a wrap, by [`MeshEnvelopeTetrahedralization`](#tets-inside-a-closed-surface-without-a-wrap-meshenvelopetetrahedralization): the border lies within 0.1 % of the diagonal of the input, on both sides of it; few, large tets; hollow spaces stay empty |
| the same, but that way refuses it | alpha wrap; `EnvelopeRefusal` says why, `Counts["envelope_fallback"]` is 1 (except for an ambiguous closed-shell orientation, which stays `InputNotSupported`) |
| open, or any size, wrap, crease or improvement option set, or all limits on the shape off, or `Method = AlphaWrap` | alpha wrap: the tets fill a surface around the input and enclose it; smaller tets near the surface |

- **How often it is right:** on 176 closed Thingi10K models it had never seen the default gave a right result for 96 % (95 % interval 92 to 98 %), the wrap alone for 73 %. At the median a tenth of the tets, 0.2 instead of 2.5 % volume difference. On 49 further models it was 98 against 76 %. Numbers: [issue 4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8172038152), [second run](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8177553576).
- **Time:** 1.4 times that of the wrap at the median, 2.7 times in total (49 models, 4 cores). Most models take seconds, a few take minutes: two that were very slow took 162 and 62 s, the wrap 15 and 7 s. Long thin triangles on nearly flat or gently curved faces are the reason; ask for the wrap there (next point). Memory: at most 3.5 GB in that run, 1.6 GB with the wrap.
- **When to ask for the wrap (`Method = AlphaWrap`):** the tets have to enclose the input, every model has to be done in seconds, or many tets of about the same size are wanted. For smaller tets set a size (`TargetEdgeLength`, `TargetTetCount`), which selects the wrap too. An option set to its default value does not count as set.
- **With a time limit (`CancelF`):** a cancel ends the call, also while it works without a wrap; the wrap is not tried then and `Result` is null. A limit that was enough for the wrap can now give no tets, so ask for the wrap where a limit counts. `Status` is then `Cancelled` and `Error` is `"cancelled"`.
- **Which way it was:** `UsedWrap` is `true` if `Result` was built on an alpha wrap (its tets enclose the input), `false` if it was not or there is no `Result`. For the default way without a wrap `Counts["envelope"]` is 1, `Wrap` is null and `UsedAlpha` is 0. `SmallPartsKept` is `false` if tiny parts or hollow spaces (below 1 % of the diagonal) were lost, added or joined to others; it is `null` for the wrap, which often loses them too.
- **What follows from here to the next heading is about the wrap,** except the limits (`MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance`), `Fidelity` and `Targets`, which are the same for both.
- **Guarantees & limits:** The result is a valid tetrahedral mesh; `TetMeshQuality.NotValidReason` checks it exactly (null when every tet is exactly positively oriented, every facet is matched or on the boundary, and the boundary is a closed 2-manifold). Reports target compliance (a measurement of the output, not a promise) (`Targets`) against `SliverDihedralDegrees` (default `10°`) and `MaxRadiusEdgeRatio` (default `2.0`). Boundary triangles receive a marker (nearest input triangle's group ID if present, else triangle ID) and tets receive a connected-component region ID.
- **Default compound rescue (`RescueCompoundMaxBadTets = 4`):** On by default when `1..4` bad tets below `SliverDihedralDegrees` (or failing `MaxDihedralDegrees` when active) remain after the improvement and rescue passes.

  Tries transactional seed splits/contractions with temporary quality dips and `O(cavity)` rollback (Klingner & Shewchuk 2007), adding zero work when `0` or `> 4` bad tets remain (`Counts["improve_rescue_compound_passes"]`, `_attempts`, `_accepted`). Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.21.
- **Fidelity to the input:** the tets fill the alpha wrap, which fills everything narrower than alpha (2.5 % of the diagonal at the first try) and adds an offset on every side.

  So `Success` also needs a volume within `MaxVolumeError` (default `0.05`, 5 %) of the input's, the same through holes and parts (`RequireSameTopology` and `RequireSameSolid`, default `true`), and surfaces at most 2 % of the diagonal apart (`MaxWholeDistance`, default `0.02`).

  If the first try misses one, `Compute()` tries up to three finer wraps (`FidelityRetries`; 100 / 2400 and 200 / 5000 from the defaults, about 6 and 23 times the tets; the third below).
- **Thin walls:** the offset lies on both sides of a wall, so it adds about `UsedOffset * area / volume` to the volume error. If the second finer wrap misses only the volume limit, and without that part the error is below 80 % of the limit, a third one keeps its size and makes the offset as fine as needed, at most 20 times. `FidelityRetries = 2` leaves it out.
- **Tries that are not meshed:** the first two wraps are not meshed or checked if their volume alone proves that they are above `MaxVolumeError`. The result is the same as with them, for about 7 % less time on usual models and up to half on slow ones. This is done for limits up to 0.2 and sizes from the defaults on. `Counts["fidelity_retries"]` counts these tries too. It needs a closed, consistently oriented input and no crease, size or `MaxSurfaceDeviation` option; a run with a `CancelF` of its own meshes every try, so that a cancelled one has the best try so far.
- **If no try is within the limits,** `Compute()` returns false with `TetStatus.InputNotFollowed`; `Result` is the best try, a valid mesh, and `Error` says what it misses.
- **To accept more:** set the limit that `Error` names higher, eg `MaxWholeDistance = 0.05` for 5 % of the diagonal; `0` turns a distance or volume limit off, `RequireSameSolid = false` only reports other parts and holes of an input whose faces cross. `MaxVolumeError = 0` with `RequireSameTopology = false` turns all of them off, unless `MaxWholeDistance` or `RequireSameSolid` is set by hand, and gives the first try as it is.
- **Limits that depend on others:** `RequireSameTopology = false` alone turns `RequireSameSolid` off too. `MaxRelativeDistance` looks at the vertices only and does not raise `MaxWholeDistance`: to accept 10 %, set both to `0.1`. With a `SurfaceTolerance` above `0.01` tets within that tolerance are accepted up to twice the tolerance, unless you set `MaxWholeDistance`.
- **What the limits refuse:** on 200 random real models they refused 23 results that had another shape than the input and three that were right (surfaces 2.1, 2.4 and 3.7 % apart). The checks and finer tries took about 22 % more time in total, for half of the models less than 10 %.
- **Cancel and tet counts:** with the wrap, a cancel during the check or a finer try returns `Cancelled` with the best try so far in `Result`; without it a cancel leaves no tets. With `TargetTetCount` the limit is checked, but no finer try runs.
- **Open inputs:** a finer wrap can go through an opening and follow the surface from both sides, a thin shell in place of the solid. Such a try stops before it is meshed, and so does one whose wrap has more than 400,000 triangles; `Error` says so. A finer try keeps the smallest tet size of the first and ends at 400,000 added points. Close the opening first (`MeshRobustRepair`), or accept the default try with `MaxVolumeError = 0` (an open input has no holes to compare, and its distance is measured from the input to the tets only).
- **Numbers of a result (`Fidelity`):** `VolumeError` is the number judged: volume outside the input plus volume of the input without tets. One closed part that does not cross itself is measured by its exact signed volume (`VolumeDrift`, `NaN` for an open input); every other input by samples against the winding number (`ExcessVolume`, `MissingVolume`). `NaN` means that it cannot be measured, eg an open part that fills less than about 0.3 % of its bounding box; `Error` says so and the result is no `Success`. The largest vertex distances both ways are measured too.
- **Exact where samples are not enough:** samples scatter, and triangles that are turned over mislead them. So near the limit (from about 3.7 % for a limit of 5 %) up to 16 times as many samples are taken, and exact booleans measure a closed input before samples refuse it, or if they still leave a doubt. An input that is not closed keeps the best estimate.
- **Triangles that are turned over:** a closed shell that is consistent in the input is never turned. A shell with two directions takes that of the larger share of its area; if the smaller share is above one third and the shell lies in, contains or crosses another shell, `Compute()` returns `InputNotSupported` instead of guessing (orient it consistently first, eg with `MeshRepairOrientation`, then check the direction: a solid faces outward, the wall of a hollow space inward). The exact measure uses the same rule.
- **Small holes:** the volume does not see a filled hole that is small against the part. `RequireSameTopology` does: no through hole filled, no parts joined, no narrow gap bridged in places. It compares the numbers of shells and holes, so one lost and one added hole cancel out; inputs that are open or cross themselves are not compared (next point). For filled pockets there are `MaxRelativeDistance` (off by default, at the vertices) and the limit that is on, `MaxWholeDistance` (below).
- **Inputs of several bodies, or that cross themselves:** a result with other parts, through holes or hollow spaces is no `Success` (`RequireSameSolid`), and `Fidelity.SolidTopology` says how it compares (`Same`, `Different`, `NotComparable`). It compares with the solid of the input, from an exact boolean (`InputShape`, `ResultShape`).

  `ShapeNote` says what differs, or why it could not be checked: the input is open, or its counts are not certain, because parts of it touch or leave slits narrower than about 0.01 % of the diagonal. Such a result passes. `RequireSameSolid = false` with `CheckCrossingInput = false` leaves this out.
- **Limits of that check:** where parts touch anywhere, another number of through holes is `NotComparable`, also if the filled holes are elsewhere. The holes of all bodies are counted together. A body stored inside out counts as a body, but where it overlaps another one the solid has a gap.
- **How far the surfaces are apart:** `Fidelity.WholeSurfaceDistance`, an upper bound that is at most 0.05 % of the diagonal too large, between vertices too. `SurfaceDistance` and `MaxRelativeDistance` look at the vertices only and miss eg a filled groove. Faces inside the input and in slits narrower than 0.01 % of the diagonal do not count. For an open input it is measured from the input to the tets only.

  `MaxWholeDistance` (default `0.02`) refuses a result above 2 % of the diagonal, after finer tries. A value below the limit can count such faces, which makes it larger but not above the limit. Without the limit `MeasureDistance = true` reports it.
- **Not counted by `RequireSameSolid`:** pieces and hollow spaces below 1 % of the diagonal, pieces thinner than 0.01 % and hollow spaces thinner than 0.2 %.
- **Bodies that touch:** they may be joined in the tets, but none may be missing. More than half of each body has to be in the tets, or within 0.2 % of the diagonal of them. So a sheet up to 0.4 % of the diagonal thick that lies on another body can be missing without being noticed, between two bodies one up to 0.9 %.
- **Following a CAD part closely:** for less than 5 %, set the wrap yourself: alpha bridges narrow concave detail, so a smaller offset alone is not enough. `RelativeAlpha = 400` with `RelativeOffset = 10000` kept volume drift within 1 %, surface distance within 0.5 % of the diagonal and every dihedral angle above 5° on 58 of 73 closed CAD parts with at most 400 vertices (median drift 0.5 %, worst 3.3 %; 3 to 48 s, median 10 s).
- **The cost of 400 / 10000** on five of them against the defaults: 59 to 105 times the tets and 12 to 25 times the time. `RelativeAlpha = 300` met it on 53, with about 40 % fewer tets. Check `Fidelity` on your own input. Measurements: [issue 2736](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2736).
- **Example:** [TetMeshExample.cs](../examples/TetMeshExample.cs)
- **Further reading:** [TET_MESHING.md](../algorithms/TET_MESHING.md), [TetMeshBenchmark README](../../benchmarks/TetMeshBenchmark/README.md)

### Tets that fill the input itself (`KeepInputSurface`)

The tets of the wrap fill a surface around the input, those without a wrap one within a tolerance of it. `KeepInputSurface = true` fills the input itself: the boundary of the tets lies on the input faces (within about 1e-6 of the diagonal), sharp edges and thin parts stay, and small parts need far fewer tets than a fine wrap. Example: [TetKeepSurfaceExample.cs](../examples/TetKeepSurfaceExample.cs), design: [TET_KEEP_SURFACE.md](../internal/design/TET_KEEP_SURFACE.md).

- **Input:** closed, consistently oriented, no triangle without area, no faces that cross or touch, at most `KeepSurfaceMaxVertices` vertices (default `400`, after merging equal positions). Anything else is refused with `TetStatus.InputNotSupported`, and `Error` says why. Repair first with `MeshRobustRepair` if the input is defective.
- **Hollow solids** are meshed with the space inside empty, unlike with the wrap, which refuses them.
- **Guarantee:** every result passes `TetMeshQuality.NotValidReason`. The mesher never falls back to the wrap: if it cannot keep the surface, `Status` is `WorkLimitReached` or `SurfaceNotKept` and `Result` is null.
- **Checks of the default mesher:** `MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance` and `MaxRelativeDistance` apply here too. There are no finer tries (`FidelityRetries`), because there is no wrap to refine.
- **Angles are not guaranteed:** the improvement stops once at most 1 % of the tets are below 5°. Check `Targets`. A sharp edge or a thin wall of the input limits what is possible, and long thin parts are the usual reason for a miss.
- **Changed triangles:** triangles inside a flat face may be cut differently (the volume of a part changes by at most 0.001 % by that), and points are added on edges and faces. All input vertices stay.
- **Other options:** wrap, size and crease options are not used; the options of the improvement (`Improve`, `SliverDihedralDegrees`, `MaxImproveVisitsPerVertex`, ...) are. `CancelF` works in every stage.
- **Time:** seconds for most small CAD parts, up to a few minutes for a part near 400 vertices. With a higher `KeepSurfaceMaxVertices` the number of split points the edges need decides, not the size: some larger parts work in minutes, others end with `WorkLimitReached`. The work is limited by counts, not by a clock, so a result is the same on every machine.

### Tets within a tolerance of the input (`SurfaceTolerance`)

`SurfaceTolerance = 0.001` first tries to mesh a simplified copy of the input that stays within 0.1 % of the bounding box diagonal, and uses the alpha wrap only if that is refused. It suits detailed models: about 8 times fewer tets than the wrap at the median, narrow gaps and hollow spaces stay open. It is no way to mesh what the wrap cannot: it solved 88 of 100 random models, the wrap 86. Example: [TetSurfaceToleranceExample.cs](../examples/TetSurfaceToleranceExample.cs)

- **Which one was used:** `SurfaceToleranceRefusal` is null and `Counts["surface_tolerance"]` is 1 if the result is within the tolerance. Otherwise `SurfaceToleranceRefusal` says why the wrap ran, `Counts["surface_tolerance_fallback"]` is 1, and the result is the same as without the option.
- **Reasons for the wrap:** the input is open, has more than `SurfaceToleranceMaxTriangles` triangles (default `250000`), stays too detailed after simplifying, needs too much work, loses a part on the way, has more than 1 % of its tets below 5°, or misses one of the limits of the default mesher. A wall about as thin as 40 times the tolerance or less can miss the volume limit.
- **Guarantee:** every result passes `TetMeshQuality.NotValidReason`. The boundary of the tets is nowhere farther from the input than the tolerance; the other way, from the vertices on the outside of the input to the tets, it is at most twice the tolerance, else the wrap runs. `Fidelity.SurfaceDistance` measures both.
- **Volume:** `Fidelity.VolumeError` is measured by exact booleans here: the volume of the tets outside the input plus that of the input without tets. Do not call `Fidelity.Judge` again on such a result: it takes a closed input as covered, and its number is too low.
- **Defective input:** parts that cross each other or themselves are joined exactly first. A part stored inside out that crosses another part would be lost by that, so such an input goes to the wrap, and so does an open one.
- **Hollow solids** keep the space inside empty; with `FillEnclosedCavities` it is filled.
- **Fewer flat tets (`FinishSurfaceTolerance`, default off):** improves the finished tets once more, without stopping once at most 1 % are below 5°. The new tets are used only if they pass every check above, their smallest angle is not smaller and no more of them are below 5°; `Counts["surface_tolerance_finish"]` is `1` then, else `0`. On 100 random real models it took 19 % more time and 9 % more tets where the input was meshed within the tolerance; 24 of those 76 results still had tets below 5°, 44 without the option.
- **Edges** of the input can move by the tolerance too, so sharp edges are not kept exactly. Use `KeepInputSurface` for that; if both are set, `KeepInputSurface` counts.
- **Other options:** size, wrap and crease options act on the wrap only. `CancelF` ends the call without starting the wrap.
- **Time:** about three times that of the wrap at the median, from seconds to several minutes; a try that ends in the wrap costs its time on top. The work is limited by counts, not by a clock, so a result is the same on every machine.

### Tets inside a closed surface without a wrap (`MeshEnvelopeTetrahedralization`)

**Usable with stated limits, closed inputs only.** A class of its own that fills a closed surface directly. The border of the tets stays within `Tolerance` (default `0.001`, 0.1 % of the bounding box diagonal) of the input. Example: [EnvelopeTetExample.cs](../examples/EnvelopeTetExample.cs). How it works: [ENVELOPE_TET_MESHING.md](../algorithms/ENVELOPE_TET_MESHING.md)

| You want | Use |
|---|---|
| tets from any input, also open or damaged | `MeshTetrahedralization` with its defaults: this class for closed inputs, the wrap for the others |
| the same in the shortest time, or tets that enclose the input | `MeshTetrahedralization` with `Method = AlphaWrap` |
| fewer tets near the input's surface, with the wrap as fallback | `SurfaceTolerance` |
| another tolerance or edge length, or no fallback to the wrap | `MeshEnvelopeTetrahedralization` |
| the input's own triangles as the border, small parts | `KeepInputSurface` |

- **How often it works:** on 212 closed Thingi10K models it had never seen it gave a right result for 97 % (95 % interval 94 to 99 %), `SurfaceTolerance` for 86 % and the wrap for 81 %. On 100 closed CAD parts of one library it was 94 % (88 to 97 %) against 85 and 75 %. On 204 closed web models it was 78 % (72 to 83 %) against 67 % for `SurfaceTolerance`; models that cross themselves are the hard ones (88 of 130, the others 71 of 74). Scans are not measured yet. Numbers: [Measured](../algorithms/ENVELOPE_TET_MESHING.md#measured).
- **Input:** closed. Parts may cross or touch and become one solid; hollow spaces stay empty; a closed shell that is consistent in the input is never turned, and one with two orientations takes the larger area share unless its smaller share is above one third and it lies in, contains or crosses another shell (then refused with `InputNotSupported`). An open surface is refused with `InputNotSupported`: close it first, eg with `MeshRobustRepair`.
- **`Success`:** the tets are valid (`TetMeshQuality.NotValidReason`), no dihedral angle is below 1° and at most 1 % of the tets are below 5°. The limits on volume, parts, holes and distance are those of `MeshTetrahedralization` with the same names and defaults (`MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance`).
- **The tolerance holds one way:** no point of the tets' border is farther than `UsedTolerance` from the input. The other way, from the input to the border, is only measured and limited by `MaxWholeDistance` (2 %); read `Fidelity.WholeSurfaceDistance`. Sharp edges can move by the tolerance.
- **What a `Success` does not promise:** parts and hollow spaces below 1 % of the diagonal (hollow spaces also if thinner than 0.2 %) can be lost or added, or joined to a part that they touch. `SmallPartsKept` is `false` then (`null` if not compared, eg with `RequireSameSolid = false`), and `Counts` has their numbers (`small_parts_input`, `small_parts`, `small_hollows_input`, `small_hollows`).

  One right at the limit can count as small on one side only, so compare the sums with `Fidelity.InputShape` and `ResultShape`. Where parts touch, the number of parts and holes can be uncertain: that is a success with `Fidelity.SolidTopology == NotComparable`, and `Fidelity.ShapeNote` says why.
- **Volume error:** `Fidelity.VolumeError` is the space that only one of input and tets fills, over the input's volume. On 206 right results on Thingi10K it is 0.5 % at the median, above 1 % for 56 of them and at most 4.9 %. With `MaxVolumeError = 0.01` a result above 1 % is no `Success`; one between 1 and 2 % is tried once more with half the tolerance.
- **No success:** `Status` and `Error` say why. With `InputNotFollowed` and `TetsTooFlat` the tets are still in `Result`. The class has no fallback; `MeshTetrahedralization` goes on with the wrap then.
- **Thin walls:** if a limit on the shape is missed, it runs once more with half the tolerance (`RetryFiner`). For walls near or below twice the tolerance set a smaller `Tolerance`.
- **Sharp edges:** an input with edges sharper than about 5° is mostly refused with `TetsTooFlat`, as the tets there are as flat as the edge.
- **Size:** `EdgeLength` (default 5 % of the diagonal) is the length aimed at inside; tets get smaller where the shape needs it.
- **Time:** at the median about twice that of the wrap (275 real models; three times above 10,000 triangles), seconds for most models, minutes for some. The work is limited by counts (`MaxWork`, a work limit per input triangle, `MaxTets`), not by a clock: the result is the same on every machine and with any `MaxThreads`. `MaxThreads = 1` keeps everything on the calling thread; 0 (default) uses all cores. `CancelF` ends the call.

### Limit of the wrap: enclosed cavities are refused (#2081)

Without the wrap a hollow space stays empty, so this concerns inputs that go to the wrap. The alpha wrap sees the outer surface only, so the tets of a hollow solid (a closed inward shell nested inside an outward one, eg a box minus an inner box, a hollow sphere) would fill the cavity: one boundary shell, more volume. Such an input is refused: `Compute()` returns false with `Status` `TetStatus.CavityInput`, `Result` null, and `Error` naming the cavity and its encloser (triangle counts, first triangle, box).

The nesting is the one `MeshPostRepairCleanup` uses for inverted components (interior samples, winding numbers, surfaces that do not meet; open components are not shells): a shell inside another with the *same* orientation (an insert in a housing, overlapping solids) is not a cavity and is meshed as the outer solid; disjoint solids are meshed as usual; an inside-out hollow solid is a cavity too, and so is a flipped insert (a closed inside-out part nested once in an outward one): the geometry cannot tell it from a cavity, so it is refused as one (mesh it with `FillEnclosedCavities`, or repair its orientation first).

The nesting is by parity, so a stack of shells A outward, B outward inside it, C inward inside B, D inward inside C is not reported (C is nested twice, D three times with the orientation of C) and is meshed filled. A component of zero volume (a flat closed sliver) has no orientation and is never a cavity.

Not found (meshed filled): a cavity whose surface touches its encloser's, or one that a third shell crosses (crossing shells have no nesting). The check runs before the wrap on a finite input (non-finite coordinates stay the wrap's `InvalidInput`), so it takes precedence over the wrap's other refusals (eg coordinates outside its range); `CancelF` is checked after it (`Cancelled`).

`FillEnclosedCavities = true` (g3cli: `--fill-enclosed-cavities`) meshes the input with the cavity filled. Meshing the cavity as a hole is a roadmap item ([alpha wrap and repair](../internal/roadmap/alpha-wrap-and-repair.md#open-for-the-future-2026-11-15)).

### Limit: radius-edge next to the fixed boundary

The boundary is the alpha wrap's surface, and the refinement never splits a boundary triangle. Delaunay refinement reaches its radius-edge bound only if it may split boundary triangles that a bad tet encroaches (Shewchuk 1998; TetGen with a preserved boundary, `-Y`, makes no promise either).

So `MaxRadiusEdgeRatio` (default `2`) is **not reached next to the boundary** in general: tets there whose circumcentre lies beyond the surface stay (`Counts["unrefined_bad_tets"]`, `Targets.TetsAboveRadiusEdge`, `Targets.RadiusEdgeMet`; all within half an alpha of the surface). Measured with the defaults: 0 on a sphere, 24-65 of 3.5k-11k tets on a torus, a box with a hole and a twisted bar.

The smallest dihedral angle is not affected (stage 2 works on it; it has no radius-edge objective).

It gets much worse when the interior size (`TargetEdgeLength`, `SizeFunction`) is finer than the wrap's surface spacing: the interior tets shrink, the boundary triangles do not (sphere at `h` = diagonal / 40: 419 of 76k tets; at / 60: 3729 of 255k). Remedies: a finer wrap (`RelativeAlpha`), or the opt-in `BoundaryFollowsSize` below. Details and measurements: [TET_RADIUS_EDGE_AT_SURFACE_2026-11.md][o2].

### Opt-In Controls

- **Interior size control:** `TargetEdgeLength`, `SizeFunction`, and `GradingFactor` refine interior tets independently of the boundary wrap spacing (`RelativeAlpha`); sizes below `alpha / 4` are clamped (`Counts["size_clamped_tets"]`).
- **Curvature size field (`CurvatureSizingFactor`, off by default):** Targets `CurvatureSizingFactor / k_max` at valid wrap vertices (`MeshPrincipalCurvature`, 1 smoothing round), graded into the interior with slope `GradingFactor` (or `0.5` when unset) and clamped below by `0.25 * UsedAlpha`. Combines with other size options by minimum.
- **Target element count (`TargetTetCount`, off by default):** Estimates `h` and `RelativeAlpha` from volume via the `1.43 * V / (0.12 * h^3)` fit on box, sphere, cylinder, and torus (closed solids land within `1.01x-1.42x` on attempt 1, including `thin_plate`/`thin_torus`).

  Scales all active size fields globally without mutating caller options, with at most one retry outside `[0.5x, 2x]` (`Counts["target_tet_count_retry"]`, `target_tet_count_retry_kept`). Clamps `RelativeAlpha` to `[min(2, maxRA), maxRA]` (`maxRA = min(200, RelativeOffset / 4)`), interior sizes to `0.25 * UsedAlpha`, and never exceeds `MaxSteinerPoints`. See [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.19.
- **Boundary follows the size (`BoundaryFollowsSize`, off by default):** With `TargetEdgeLength`, `SizeFunction`, or `CurvatureSizingFactor`, re-wraps with a graded local alpha `0.6 * h` at the input surface (floored at `max(alpha / 4, 3 * offset)`, with angle refinement and half-gradation dihedral retry).

  Cuts most `r-e > 2` boundary tets; costs ~2–4× time on small/curvature meshes (~1.1–2.2× on dense uniform `h`). `Counts["boundary_size_fine_samples"]`, `Counts["boundary_size_wrap_failed"]`; numbers in [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.20.
- **Surface fidelity (`MaxSurfaceDeviation`, `LocalAlphaPasses`):** Experimental (measured on 39 real models only, #4500). Locally refines wrap `Alpha` down to `alpha / 4` (graded with slope `0.25`) where the wrap deviates from the input by more than `MaxSurfaceDeviation` (raised to at least `2 * offset`), capturing concave detail and narrow gaps with roughly half the tets of a uniform finer alpha. Requires triangle inputs; `LocalAlphaPasses` accepts `1..3` (default `1`; any other value is taken as `1`).
- **Better angles (`FinalDihedralDegrees`, default `0` = off):** Improves the finished tets once more until no dihedral angle is below this many degrees. `15` suits most inputs; it takes about 10 % more time and gives about 1 % fewer tets. The new tets are used only if their smallest angle is not smaller and they meet the limits on the input, so this option never turns a success into a failure. `Counts["final_angle"]` is `1` if they are used and `0` if not. Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.22.
  - It does not run where the first improvement missed `SliverDihedralDegrees`, with `Improve = false`, with `KeepInputSurface`, or on a result of `SurfaceTolerance`.
  - **Price:** the improver works for the dihedral angles only. More tets miss `MaxRadiusEdgeRatio` (about 30 % more on generated solids), and an input that met it before may miss it now. Check `Targets.TetsAboveRadiusEdge` if you need that ratio.
  - **Large values:** above about 25 degrees the time grows steeply; at 36 degrees some small meshes ran 200 times as long. Set `MaxImproveVisitsPerVertex` there.
  - Prefer it to a larger `SliverDihedralDegrees`, which also changes the refinement and every finer try and costs more time.
- **Improvement work cap (`MaxImproveVisitsPerVertex`):** Caps bad-tet improvement visits per stage-1 vertex deterministically (counted, not timed) to bound worst-case runtime (`Counts["improve_work_cap_reached"]`).
- **Stall stop (`StallStopPasses`, off by default):** Ends the improvement passes when that many passes in a row neither remove 1 % of the tets below `SliverDihedralDegrees` nor raise the worst angle by 0.1 degrees (counted, not timed). Only floors above the default `10` need it.

  On a thin plate (10 x 10 x 0.1, floor 30), `10` takes the improver from 130 s to 48 s, with the same worst angle and 6 % more tets below the floor; `20` takes 55 s with 5 % more. Small inputs barely gain, and they can lose a little of the worst angle (0.01 degrees on a box). On Thingi10K meshes at floor 20-30, `10` leaves 1-36 % more tets below the floor.

  So it stays opt-in: use it for slow plate-like inputs where time matters more than the last slivers. Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.17.
- **Compound rescue above 4 bad tets (`RescueCompoundMaxBadTets`, default `4`):** By default compound rescue skips meshes with more than `4` bad tets remaining after standard rescue (as without it). Raise `RescueCompoundMaxBadTets` or set it to `0` or less (no cap) to opt in on larger bad clusters (respects `MaxImproveVisitsPerVertex`, `MaxDihedralGuard`, `MaxDihedralStaged`; runs independently of `StallStopPasses`). Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.21.
- **Crease and corner preservation (`CreaseAngleDegrees`, default `0` = off):** Experimental (measured on 24 real models only, before the corner step was added, #4500). When positive, runs the sharp-feature pass (`AlphaWrapFeaturePass`: planes, creases, 3+ plane corners, and bounded retry) on the boundary wrap before tetrahedralization ([TET_MESHING.md](../algorithms/TET_MESHING.md) 17.14).
- **Export formats (`TetMeshWriter`):** Writes Medit `.mesh`, Gmsh `.msh` (4.1 or 2.2), and legacy ASCII VTK `.vtk` (`TetMeshReader` reads them back). Refs store `marker + 1` and `region + 1` (`0` = unmarked).

### Size Control: Curvature, Target Element Count, and Boundary Sizing

All size-control options on `MeshTetrahedralization` are opt-in and off by default. Setting one selects the alpha wrap, also for a closed input. See [TetMeshSizeControlExample.cs](../examples/TetMeshSizeControlExample.cs) for a compiled walkthrough and [TET_MESHING.md](../algorithms/TET_MESHING.md) §17.18–17.20 for design details and benchmarks.

| Option | Default | Effect | Key limits & counts |
|---|---|---|---|
| `CurvatureSizingFactor` | `0` (off) | Sets local target edge length `factor / k_max` from smoothed principal curvature on the wrap, graded into the interior (`GradingFactor`, else `0.5`) and clamped below by `0.25 * UsedAlpha`. | Combines by minimum with `TargetEdgeLength`, `SizeFunction`, `GradingFactor`. `Counts["size_clamped_tets"]`. |
| `TargetTetCount` | `0` (off) | Estimates `h` and `RelativeAlpha` from volume (`1.43 * V / (0.12 * h^3)`) and scales all active size fields globally without mutating caller options; at most one retry outside `[0.5x, 2x]`. | Never exceeds `MaxSteinerPoints`; `RelativeAlpha` clamped to `[min(2, maxRA), maxRA]`. `Counts["target_tet_count_retry"]`, `target_tet_count_retry_kept`. |
| `BoundaryFollowsSize` | `false` | Re-wraps with graded local alpha `0.6 * h` for `TargetEdgeLength`, `SizeFunction`, or `CurvatureSizingFactor` (floored at `max(alpha / 4, 3 * offset)`). | Cuts most `r-e > 2` boundary tets; ~2–4× time on small/curvature meshes (~1.1–2.2× on dense uniform `h`). `Counts["boundary_size_fine_samples"]`, `boundary_size_wrap_failed`. |

In `g3cli tetmesh`, pass `--curvature-sizing-factor`, `--target-tet-count`, and `--boundary-follows-size` (see [mesh-commands.md](../../tools/g3cli/docs/mesh-commands.md#tetmesh)).


---

## Polyhedral and Cut-Cell Volumetric Meshing (`PolyhedralCutCellMesher`)

- **Namespace & classes:** `g3.PolyhedralCutCellMesher`, `g3.PolyhedralMesh3`, `g3.PolyhedralCutMode`, `g3.RationalPlane`, `g3.PolyhedralMeshMetrics`
- **Design & benchmarks:** [POLYHEDRAL_CUT_CELL_MESHING.md](../internal/design/POLYHEDRAL_CUT_CELL_MESHING.md), [PolyhedralCutCellMesherBenchmark README](../../benchmarks/PolyhedralCutCellMesherBenchmark/README.md)
- **Example:** [PolyhedralCutCellMesherExample.cs](../examples/PolyhedralCutCellMesherExample.cs)
- **What it does:** Converts closed multi-material solids (or a precomputed clean `ExactMeshPartition`) into a zero-offset conformal volumetric polyhedral cell complex (`DirectBRep`, `UniformGrid`, `AdaptiveOctree`, or `CustomPlanes`) using exact rational edge-plane intersections and direct polygon-with-holes slicing.
- **Guarantees:** Adjacent cells share bit-identical polygonal faces (`HangingNodeCount == 0`, `DanglingEdgeCount == 0`, `ExactNonPlanarFaceCount == 0`, `InvalidFaceLoopCount == 0`, `NonManifoldCellEdgeCount == 0`), exact per-cell and per-material `6*V` volumes are verified independently on the common power-of-two grid, enclosed cavities and weakly-simple pinched face loops (such as a box resting on a prism along a shared boundary edge) are preserved, separable non-manifold cell edges are radially split into edge-manifold cells, and power-of-two scaling is bit-for-bit invariant.
- **Limits:**
  - *Input & pinched edges:* requires closed, clean solids (`ExactMeshPartition.RoundingClean == true`); fails honestly (`PartitionFailed`, `BudgetExceeded`, or `TopologyError`) otherwise. A single connected material region pinched around a non-manifold cell edge that cannot be disconnected by radial pairing (e.g. a box minus an internal prism whose ridge lies on a box face in `DirectBRep` mode) is refused with `PolyhedralMesherStatus.TopologyError`; cutting across the pinched edge with a grid or custom plane disconnects it into conformal edge-manifold cells.
  - *Cell shape & rounded vertices:* arbitrary cut planes can create non-convex cells and arbitrarily small cut-cell volume ratios near sharp interfaces (`MinCutCellVolumeRatio` reports the worst ratio). Distinct exact vertices in `ExactVertices` can round to identical IEEE-754 `double` coordinates in `Vertices` on extreme slivers (`Metrics.CollidingDoubleVertexCount` reports the count).
  - *Touching solids:* after a rotation, rounded coordinates generally leave two touching faces not exactly coplanar. Where that leaves a gap, even of one unit in the last place, the cells of the two solids share no face there. Where the solids overlap, the common volume goes to one of them (`Rule`) and they do share the face; a grid mode can refuse such an input with `TopologyError`. Rotated solids that touch can so share all, a part or nothing of their common face.
  - *Budgets:* `MaxCells` defaults to `50,000` and `MaxFaces` defaults to `120,000` (returning `PolyhedralMesherStatus.BudgetExceeded` if exceeded), `GridResolution` is capped at `1024` per axis (`<= 1,000,000` grid cells), `OctreeMaxDepth` at `10`, and all slicing modes (`UniformGrid`, `AdaptiveOctree`, `CustomPlanes`) share a `2,000,000` bit-weighted slice face-visit budget.
  - *CustomPlanes caps:* capped at `4,096` planes, a `4,096`-bit raw numerator/denominator cap checked *before* grid shifting and bounds filtering (refusing out-of-bounds planes above `4,096` raw bits rather than skipping them), and a `256`-bit cap on in-bounds plane coordinates shifted onto the mesh's common power-of-two grid (`2^ScaleExponent`, so the effective world-space bit limit depends on `ScaleExponent`); within those caps, duplicate and on/outside-bounds planes are skipped.


---

## Volumetric Mesh Untangling and Hex Quality (`VolumetricMeshUntangler`, `HexMeshQuality`)

- **Experimental:** needs `#pragma warning disable G3EXP002` (see the README).
- **Namespace & classes:** `gs.VolumetricMeshUntangler`, `gs.VolumetricUntangleResult`, `gs.VolumetricUntangleStatus`, `gs.HexMeshQuality`, `gs.HexQualityStatistics`
- **Example:** [VolumetricUntanglerExample.cs](../examples/VolumetricUntanglerExample.cs)
- **What it does:** Untangles inverted tetrahedral (`TetMesh3` or `(vertices, Index4i[])`) and hexahedral (`(vertices, int[][])`) meshes using a 3D Garanzha et al. (2021) regularized barrier solver with deterministic greedy vertex coloring, parallel per-color `3x3` Gauss-Newton steps, and a globally positive-semidefinite Hessian.
- **Inputs & options:** Caller inputs are never modified. Boundary vertices are pinned automatically when `PinnedVertices` is null. Optional `RestVertices` defines per-element reference shapes for deformation untangling, and `TargetPositions` / `TargetWeight` adds soft vertex attraction. Phase 1 work is capped at `MaxStages * SweepsPerStage <= 4,096` (`MaxTotalPhase1Sweeps`, `SweepsPerStage` in `[1, 4,096]`), and `PolishSweeps` is capped at `256` (`MaxPolishSweeps`); exceeding a cap returns `InvalidOptions`.
- **Guarantees & limits:** Uses exact power-of-two working normalization and cross-platform `CoreMath` arithmetic (`Pow2Small`/`Pow2Large` scale invariance and `EnableParallel` vs serial are bit-identical).

  `Success` is returned only when every restored vertex is finite and every element passes exact `ExactPredicates.Orient3d` checks (plus Verdict's 9th principal-axes subtet via filter + `BigInteger` fallback and `ScaledJacobian > 0` for hexahedra); otherwise returns `InvertedElements`, `NonFiniteResult`, `InvalidInput`, `InvalidOptions`, or `Cancelled`.

  For hexahedra, "valid" means positive at the 8 corners and on the principal axes (not a positive Jacobian everywhere inside, and with no separate hex volume check); `IsHexValid` conservatively requires float `ScaledJacobian > 0`, so extreme slivers or overflowing-edge hexes report invalid.

<!-- Removed documents, at an earlier commit -->
[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/TET_RADIUS_EDGE_AT_SURFACE_2026-11.md
