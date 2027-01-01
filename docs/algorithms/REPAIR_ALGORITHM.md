# How `MeshRobustRepair` works

A short paper on the repair pipeline. Usage and options are in [the guide](../guides/repair-and-wrapping.md); traps and dead ends for maintainers are in [REPAIR_NOTES.md](../internal/design/REPAIR_NOTES.md). The code is `mesh_ops/MeshRobustRepair*.cs`.

## The problem

Real triangle files are often broken: holes, triangles that cross each other, bodies stacked inside bodies, parts turned inside out, the same triangle stored twice. A volume, a boolean or a 3D print needs a *clean* mesh: closed, manifold, consistently oriented, without degenerate triangles, inside-out parts or self-intersections. Closing a file is easy. Closing it without changing its shape is hard, because the file often does not say what the shape is.

## The idea

A ladder of methods, from the one that changes least to the one that changes most. The first result that passes its checks wins. Those checks are not the same for every step.

"Solid" means the points where the winding number of the mesh is above one half (Jacobson et al. 2013 generalise it to meshes with holes). "Looks like the input" is mainly a comparison of the two solids: their volume intersection over union must be at least `MinVolumeIoU` (0.99). It is estimated from random points, with a confidence bound that stops as soon as the answer is clear. Only the topology-preserving repair and the exact resolve are held to it. The solidify and the wrap, which change the shape most, are accepted when clean and past their part guards.

## The steps

```
read        weld and orient a reference copy; note the separate parts
pass        parts that are clean and touch nothing are set aside unchanged
repair      stitch, fill holes, fix orientation and slivers           clean and same solid? done
resolve     cut all triangles exactly where they cross                clean and same solid? done
solidify    contour the winding number on a grid                      clean and fine enough? done
wrap        shrink a closed surface onto the input (alpha wrap)       clean and guards pass? done
check       lost parts, filled hollows, nesting
```

`ResultPath` says which step gave the result: `PassThrough`, `Repair`, `ExactResolve`, `Solidify` or `AlphaWrap`. All work happens in a frame scaled by a power of two, so scaling an input by 2^k scales the result and changes nothing else.

**1. Reading.** A reference copy of the input is made with cracks welded and orientation made consistent; the later volume checks compare with it. Nested closed shells follow the nonzero rule: an outward shell inside an outward one merges with it, an inward one inside it is a hollow space. A file with duplicate triangles or edges with three triangles is read a second way if the first reading is refused or loses more than 1 % of it; the second is taken only if it is clearly better.

An input whose triangles all have zero area up to rounding is refused (`NoArea`).

**2. Pass-through.** A wholly clean input is returned as it is. In a scene of 2 to 64 parts, closed clean parts whose boxes meet no other are set aside and returned bit for bit; only the rest is repaired. If the repaired rest then meets one of them, everything is repaired together.

**3. Topology-preserving repair** (`MeshAutoRepair`, `MeshPostRepairCleanup`). Keeps the input's triangles where it can: welds cracks, fixes orientation, fills holes, splits pinched vertices, and removes needles and folds. All lengths are shares of the model's size. A hole gets its minimal fill first. If only fills cross the surface, the step runs once more with fills that do not, and that result is taken if it is clean and passes the volume check.

**4. Exact resolve.** A mesh that only crosses itself is cut exactly along all crossings by the [boolean engine](BOOLEAN_ALGORITHM.md) (a union with nothing). The result is rounded to doubles with `SafeRounding`, which repairs locally what rounding breaks. It is tried on the repaired mesh and, if needed, on the input itself. With more than 200,000 crossing pairs it gives up (`ExactResolveMaxPairs`), unless the opt-in `ExactResolveMaxPieces` allows it: then it stops only when there are more pairs, or more pieces after cutting, than that number. A result marked as having lost surface is compared with a second resolve, which is taken if it lacks at most half as much (`ResolveLostParts`, on by default). If all exact attempts fail against the reference, a result that agrees with the input as given is accepted (`AcceptInputAsGiven`).

**5. Solidify.** The surface where the winding number is one half is contoured on an adaptive grid (128 cells across the diagonal), refined around thin gaps and walls, then reduced (if that makes the surface cross itself, the recorded collapses are applied again except near the crossing). The result is a new surface. Parts smaller than about 16 cells are checked; if one is merged with another or changes volume by more than a quarter, the result is refused.

**6. Alpha wrap** (`MeshAlphaWrap`, after Portaneri et al. 2022), when the solidify fails. If the wrap fails too and the solidify stopped early because it crossed itself, the solidify result is finished after all and taken if clean. First, small holes are filled so that the wrap does not leak through them. Then a box around the input is filled with tetrahedra and carved from outside, as if a ball of radius `alpha` rolled in: it does not pass openings narrower than the ball's diameter, `2 alpha`. That holds because of a guard (`WrapGuardNarrowPassages`, on by default): without it the carving slips through, since the ball is measured against the points inserted so far. Points are inserted at distance `offset` from the input until the surface wraps it. Defaults are `alpha` = diagonal / 300 and `offset` = diagonal / 3000 (chosen differently for inputs under 64 triangles). The carving runs in parallel rounds with the same result for any thread count (the internal setting `RoundWindow = 0` selects the serial loop). The wrap is then simplified within half the offset. Guards refuse a wrap that is too coarse for small parts, that merges them, or that is only a thin shell around both sides of an open surface.

**7. Final checks.** With several parts in one file, lengths that may move surface are taken from the largest part. If a part then loses more than 5 % of its solid, all steps run again with the limits of the whole scene and the better outcome counts; such files cost twice.

A success can still be turned into a refusal:

- a separate part of the input is missing;
- a hollow space is filled (`RefuseFilledHollows`; with the switch off, only if the fallback's own result does not fill it too); the walls are put back first where possible;
- two readings of nested shells differ by more than half.

After a grid or wrap result, small bodies that the grid lost are put back where the mesh stays clean. If the whole scene fails and it falls into 2 to 64 far-apart groups, each group is repaired by itself and the results are joined.

**Around the ladder.** A refused solidify result that only crosses itself in a few places, or a refused result that only misses separate solid parts, is completed and checked again. Last, a result that lacks more than a tenth of the input's surface is refused (`MaxLostSurfaceShare`), with the mesh left for inspection.

Where the repair would end refused, the alpha wrap of the file as it is takes its place: a rough shell with a small added thickness, named as such (`InputWrapWarning`), with marks for hollow space that it fills and solids that it empties. Only a file whose inner shell can be a second body or the wall of a hollow space stays refused (`NestingAmbiguous`, asked of the file itself). Options: `WrapInput` says which files are wrapped (default `GridFilledSpaces`: refused ones and those where the grid step filled a large open space; `SurfaceFiles` also those that are mostly surfaces without thickness; `None` none). Off by default: `RepairLostSurface` tries again where a success lost surface; `KeepExactOnLoss` keeps an exact result that only the volume check refused, if it lacks clearly less of the surface than the grid or wrap result (at most 1 % of it, or at most half as much).

## What is guaranteed and what is not

**Guaranteed.** If `Apply()` returns true, `Mesh` is clean by `MeshRobustRepair.NotCleanReason` (self-intersections included, unless `CheckSelfIntersections` is turned off). If it returns false, `ResultReason` says why. With `MinVolumeIoU` at 0 or below the volume and part checks are off. Parts passed through are unchanged.

**Not guaranteed.**

- That the shape is right. A solidify or wrap result is not compared with the input by volume. The volume and part checks sample points, have thresholds, and judge against a reading of a file that may be ambiguous. Look at important results.
- That triangles survive. The solidify and the wrap build a new surface, about a grid cell, or `offset` to `alpha`, from the input.
- That nothing is lost. `ResultLosses` marks lost surface (on by default); `MeasureLostArea`, `MeasureAddedSurface` and `MeasureFilledSpace` measure more.
- A running time. Large or badly damaged inputs can take from tens of seconds to minutes.

## Limits

- A hole wider than `2 alpha` lets the wrap inside; an open surface then comes out as a shell or is refused.
- Features much finer than a grid cell are lost by the solidify. Thin gaps and walls are refined by up to two levels, down to a quarter of a cell, where there are not too many.
- An opening whose centre line stays between `alpha` and `alpha + offset` from the input is passed or not depending on the points, so the wrap's size can still change with `alpha` or the position.
- Where a file stores triangles facing at random, or a body twice, whether a space is solid is not in the file.

## Measured

| Question | Result | Source |
|---|---|---|
| Clean results on 4476 self-intersecting Thingi10K models | 4449 clean, 24 refused, 2 not loaded, 1 timeout | run 49889522395 (probe build `dcbe70e5`), 2026-12-16 (#2430) |
| Models that needed the alpha wrap | 11, of which 2 refused | #3019, 2026-12-17 |
| Distance to a closed input | median 5.6e-6 of the diagonal on 3187 models | run 48810325797 (#2602) |
| Against MeshFix, 300 self-intersecting models up to 100k triangles | clean 299 vs 217; median time 1.1 s vs 0.19 s; total 569 s vs 1401 s | run 49691300534 (#2900) |

The numbers are from the dates shown and older than parts of the code described. "Clean" does not mean the shape was judged.

## Prior art

- A. Jacobson, L. Kavan, O. Sorkine-Hornung, *Robust Inside-Outside Segmentation using Generalized Winding Numbers*, 2013: the inside test for broken meshes.
- C. Portaneri, M. Rouxel-Labbé, M. Hemmer, D. Cohen-Steiner, P. Alliez, *Alpha Wrapping with an Offset*, 2022: the wrap ([notes](../internal/design/ALPHA_WRAP_PAPER_NOTES.md)). It was implemented from the paper; no CGAL code was read.
- MeshFix (GPL) and fTetWild (MPL) serve only as outside programs to compare with.

Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `MeshRobustRepair.apply_core`, `apply_reported_inner`, `MeshRobustRepairPassThrough.Split`, `MeshAutoRepair`, `MeshPostRepairCleanup`, `resolve_exactly`, `accept_as_given`, `MeshWindingNumberSolidify`, `MeshRobustRepairSolidifyGuard`, `wrap_stage`, `MeshAlphaWrap`, `MeshRobustRepairHollows`, `MeshRobustRepairLostBodies`, `apply_clusters`, `apply_or_complete`, `repair_lost_surface`, `wrap_surface_input`.
