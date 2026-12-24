# The robust repair pipeline of geometry3Sharp: algorithm

Audience: a geometry programmer who does not know the code. This text explains the phases R0 to R9 of `MeshRobustRepair.Apply()`, including the alpha wrap (`MeshAlphaWrap`) in which the pipeline ends, names what each phase takes and gives, the rules that matter, and what is known to go wrong. It does not replace the code or [the guide](../guides/repair-and-wrapping.md). Format and intent follow [BOOLEAN_ALGORITHM.md](BOOLEAN_ALGORITHM.md).

Phase names are those of the keys of `PhaseMilliseconds` where one exists. Issue numbers refer to the repository's issue tracker; "run" means a measurement quoted in that issue. Claims taken from a note or an issue and not re-checked against the code are marked (unverified).

**Status:** docs-only, no tests (the numbers come from the runs and issue comments named in place). A run id or issue comment id names a measurement that was read there; "(unverified)" means taken from a note and not re-read. Two cross-model reads of PR 3037 are folded in.

**Conventions.** `D` is the bounding box diagonal of the input, `alpha` and `offset` are the wrap parameters (`UsedAlpha`,
`UsedOffset`). A "solid" is the region where the winding number of a mesh is above one half, "clean" is
`NotCleanReason(mesh, CheckSelfIntersections) == ""`: closed, manifold, no triangle below the degenerate area threshold (`1e-12 D^2`), no bowtie, consistent orientation, no inside-out component,
no self-intersection (`NotCleanReason` checks these seven defects: empty, not closed, bowties, degenerate triangles, inconsistent orientation, inside-out components, self-intersections).

The working frame is the input scaled by a power of two (`frameScale`), so the pipeline is bit for bit
invariant under `2^k` scaling; lengths in this text are in that frame.

---

## 0. Overview

### 0.1 The idea: a ladder that stops at the first clean, faithful rung

`MeshRobustRepair` promises one thing: if `Apply()` returns true, `Mesh` is clean. It does not promise the input's triangles
survive. It tries the cheapest rung that can keep the input and goes down only when a rung fails its checks. Each rung is
judged by the same two questions: is the result clean, and does its solid agree with the input's solid (`volume_check`:
volume IoU at least `MinVolumeIoU`)? Lost parts are a separate check (R7), and `volume_check` looks at components only with `CheckLostComponents` (off).

```
 input mesh (any: soup, open, self-intersecting, nested shells, many far parts)
   |
 R0 reading               welded oriented reference, nesting readings, list of separable parts, curved-sheet caps
   |
 R1 pass-through          clean closed parts (<= 64, boxes apart) are set aside untouched; a wholly clean input returns here
   |
   |                      (a result that meets a set-aside box, or an unclean union with them, sends the whole input through again)
 R3 topology repair       MeshAutoRepair + MeshPostRepairCleanup            ---- clean + volume ok? ---> done
   |  no
 R4 exact resolve         ExactMeshBoolean (union) + SafeRounding        ---- clean + volume ok? ---> done
   |  no
 R5 solidify              MeshWindingNumberSolidify (winding-number contour) -- clean + not too coarse? -> done
   |  no
 R6 alpha wrap            hole fill, MeshAlphaWrap, simplify, guards        ---- clean + guards ok?  ---> done
   |  no                    (WrapTooCoarse / WrapPartNotKept: back to the finished R5 result, judged as for a failed wrap)
   v
 R7 final checks          lost separable part, nesting ambiguity -> may still turn a true into a false
   v
 R9 result / refusal      Apply() true, or false with ResultReason; what stays in Mesh depends on the guard (see R6.8)

 R2 cluster split is a side branch: if the whole-scene attempt fails and the input has 2..64 far-apart clusters, each cluster
 runs `apply_reported()` alone (R0, R1, R3-R6 and its own R7) and the results are joined (section 8). A wrap that is rejected by WrapTooCoarse or WrapPartNotKept
 falls back to the finished solidify of R5.
```

R7 (the final checks) and R2 (the cluster split, section 8) are cross-cutting; they are explained after the rungs.
`ResultPath` records the last rung that produced the result: `PassThrough`, `Repair`, `ExactResolve`, `Solidify`, `AlphaWrap`.

**`volume_check`** (`MinVolumeIoU` 0.99, 0 or less turns every volume check off): the input's solid is `WithoutFlatSheets` (open components of numerically zero capped volume are dropped, but only where they also cross the solid of the others and fewer than half of their boundary vertices lie on another component; not if all components are flat) or, with `RawInputReference`, the raw copy. The clean results refused here are kept in order; if no exact attempt passes, `accept_as_given` (`AcceptInputAsGiven`, on by default) takes the first that passes the same checks against the raw copy, before R5. Three more checks guard it: `LosesInsideOutParts` (at most `1 - MinVolumeIoU` of the solid missing, parts with a winding number below -0.5 counted as solid where the reading is), `LosesAPartOrCavity` (most of the space that one connected part alone makes solid, or empty, is kept; judged where the winding numbers decide, at least 3/4 or at most 1/4) and the final lost-part check. `VolumeIoUAtLeast` draws up to 100,000 samples (seed 1, z = 4) in rounds from 3125 doubling, and stops as soon as the Wilson interval (or the Bonferroni one over the certified sample cells, where both meshes are winding-closed) lies fully above or below the bound; else `both / (both + onlyOne) >= MinVolumeIoU`. A NaN IoU rejects if the input has a solid, else it accepts where the missing share of the closed parts is at most `1 - MinVolumeIoU`.

### 0.2 What is exact and what is not

- R4 is exact up to a final rounding to doubles (the boolean's exact arrangement, then `SafeRounding`, a verified local repair of
  the rounding defects). R3 is tolerance based. R5 and R6 are approximate by design: the result is a new surface at a
  distance of a grid cell (R5) or of `offset` to about `alpha` (R6) from the input.
- The checks between rungs are mostly sampling (volume IoU on a certified cover, winding numbers); they are the pipeline's weak
  point where inputs are open or nested (see R7).
- The wrap's own guarantees are topological and exact where it matters: closed, 2-manifold, self-intersection-free, strictly
  enclosing the input (`MeshAlphaWrap` class comment); its size and shape are not.

### 0.3 Corpus numbers (Thingi10K, 4476 models, quoted from the repair fidelity runs)

| Quantity | Value |
|---|---|
| Clean results (run 49889522395, 2026-12-16, #2430 comment 7789021753) | 4449 clean, 24 failed, 2 load-failed, 1 timeout |
| Models that end on the alpha wrap path | 11 (census 2026-12-17, #3019 comment 7817600253 and the alpha scan run 50135007385); 2 of them are refused (170991, 85538) |
| Fallbacks of the pass-through of clean parts | 34 of 4476, all end clean, 1.9 % of Apply time (#2432, closed) |
| Distance of the result to a closed input (two runs, two denominators, #2602) | median 5.6e-6 D on 3187 closed models (run 48810325797); above 1e-3 D on 38 of 3103 models, 21 of them Solidify (run 49606366519) |
| Against MeshFix (#2900, run 49691300534, 300 models up to 100k triangles) | median 1.1 s vs 0.19 s, clean 299/300 vs 217/300, total time 569 s vs 1401 s (the library 2.46x faster in total, in-process against MeshFix as subprocess with file I/O); nothing measured above 100k |

---

## 1. R0 Reading the input

**Contract**

- In: a `DMesh3` (any state) and the options. Out: `Mesh` is set to the working copy; the pipeline holds the given input, its
  welded oriented copy (`WeldedOriented`, `givenWelded`), the nesting readings (`NestingReadingsOutwardCached`), the list of
  separable parts (`MeshRobustRepairLostParts.Parts`) and the curved-sheet caps (`CapCurvedSheets`).
- Phase keys: `pre_input`, `pre_cap_sheets`, `pre_parts`, `pre_reference`, `pre_nesting_refs`.
- All keys of `PhaseMilliseconds`: `pre_input`, `pre_cap_sheets`, `pre_parts`, `pre_reference`, `pre_nesting_refs`, `pre_pass_through`, `pre_core`, `repair`, `repair_orient`, `check`, `volume`, `part_solid`, `exact.orient`, `exact.closed`, `exact.gate`, `exact.resolve`, `exact.check`, `exact.volume`, `exact`, `solidify`, `solidify.check`, `solidify.finish`, `solidify.contour*`, `solidify.selfint`, `solidify.cleanup`, `solidify.reduce`, `wrap.fill`, `wrap`, `wrap.features`, `wrap.simplify`, `wrap.target`, `wrap.quality`, `rest`, `lost_parts`, `result_iou`, `nesting`, `lost_area`, `clusters`, `fallback_check`, `frame`, plus `attempt1_*`, `partlimits_*`, `scenelimits_*`, `retry2_*`, `retry4_*`. The wrap's own keys (`MeshAlphaWrap.PhaseMilliseconds`) are not merged in.

**Invariants after the phase**

- The frame is a power-of-two scale (skipped when `RepairF` is set or `NoWorkingFrame`; its time is recorded as `frame` at the end, in the map-back), so every later threshold is relative and `2^k` invariant. Other keys the pipeline writes and this text does not describe: `pre_core`, `exact`, `solidify.cleanup/reduce/finish`, `wrap.features`, `rest`, `lost_parts`, `result_iou`, `nesting`, `lost_area`, `clusters`, `fallback_check`, `attempt1_*`.
- The reference for all volume checks is the oriented welded copy: boundary cracks welded (tolerance in the block below),
  inconsistent orientation per component fixed by the larger patch, the whole mesh reversed if its boundary-capped signed volume
  is negative (`WindingContouring.OrientedCopy`).
- Nested closed shells follow the nonzero winding rule: an outward shell inside an outward one merges, an inward shell inside an
  outward one is a cavity (`MeshPostRepairCleanup.OrientationFlips`, #2609).

**Algorithm**

```
read(input):
  scale to the power-of-two frame
  CapCurvedSheets(input)                   # in place: caps stay in Mesh even if a later check refuses; open sheets that cross a closed solid get a centroid cap per loop when the cap is
                                           # exactly intersection- and degeneracy-free; skipped for standalone parts and 3-vertex loops
  parts  = Parts(input)                    # components linked by padded boxes; "far" if the global degenerate-area threshold
                                           # (1e-12 D^2) would engulf real triangles (global_scale_share > 0)
  ref    = WeldedOriented(input)           # once per Apply(); the volume checks, nesting readings and fallbacks all read it
  nested = NestingReadingsOutwardCached(ref)   # parity reading and nonzero reading (union); the union is stored as the oriented copy
```

**Order and gates** (`apply_reported_inner`): reset; drop unused vertices; `ScaleNotFinite` if the diagonal is not below infinity; `OutsideRange` unless every used coordinate is 0 or has magnitude in [2^-200, 2^400] and the largest extent is at least 2^-40 of the largest magnitude; then the frame.

- `CheckInsideOut` (default off) runs before all of it: `WindingContouring.InsideOutAsAWhole` on the given mesh reverses it in place; an exception, or a false result with `Mesh` still the given one, restores it.
- The frame is skipped (scale 1) when `RepairF` or `NoWorkingFrame` is set, the mesh has no triangle, or `ConfigureRepair` sets an absolute `ToleranceMode` (or throws) on an empty probe. It scales `RoundingAbsoluteTolerance` with the mesh.
- `CapCurvedSheets` needs a boundary edge, `RepairF == null` and `ConfigureRepair == null`. It skips a component that has no boundary loop, only 3-edge loops, or numerically zero volume once capped. It caps only where the closed components' solid is crossed (one vertex with winding above 0.75 and one below 0.25), no triangle of another open component, and no non-incident triangle of its own, is within 0.01 of the shortest edge at a boundary vertex, and the cap has no degenerate triangle and no self-intersection (loop of 3: one reversed triangle, else a centroid fan).
- `Parts` runs unless the lost-part checks are off or `MinVolumeIoU <= 0`: 2 to 4096 components, joined by union-find where boxes padded by 1e-3 overlap; at least 2 groups; a part needs 4 triangles and a finite non-zero diagonal. It samples 64 vertices per part (evenly strided); `FirstLost` calls a part lost if no sample is within 0.25 of its diagonal of a result triangle.
- `WeldedOriented` returns null for an empty mesh, or a closed mesh without orientation conflict. Tolerance: `tol` = 0.01 x the median over vertices of the shortest incident edge; two boundary vertices weld if their distance is at most `tol` and at most 0.01 x the smaller of their shortest edges (grid of cell `tol`, 27 cells). Triangles that collapse are dropped. In the plain reading a triangle that would be the third at an edge is left out. In the full reading every other triangle is kept: at an edge of three or more only two that run against each other share it, and one that cannot be attached keeps corners of its own.
- *Two readings* (`apply_reported`). An input with triangles stored more than once, or with three or more at an edge after the weld, is no mesh. The plain reading, which leaves out what does not fit, runs first. Its result stays, bit for bit, if it lacks at most 1 % of the input (`MeshRobustRepairLoss`). Else the full reading runs on a copy. Its result is taken over a success only if its loss is at most 0.75 of the first one's, and over a refusal only if it lacks at most 1 %. If it is refused with `InsideOutPartLost` and the first result lacks more than 5 % of the solid, the refusal stands. `Mesh` then has the better result of the two. `UsedFullReading` reports it. Always taking the full reading was measured on 4,476 Thingi10K files and lost results that were right (#3248).
- *What a result lacks* (`MeshRobustRepairLoss.Share`), judged against the input as given and not by either reading: the larger of the surface lost outside the result, and of the solid. For the solid, 16,384 random points: missing are those outside the result with a winding number above 0.9 in size and an odd number of crossings in at least 16 of 32 rays; filled are those inside it with a winding number below 0.1 and at most 8 such rays. Where two solids that run the same way overlap, or between two such walls of which one is inside the other, the winding number is 2 and the rays are even: a body in a body, or a hollow with a turned wall. The input does not say which, so by itself a result lacks nothing there. But the full reading may not empty more than 1 % of the solid where the plain one has it solid (or, over a refusal, anywhere there): then its result is not taken, whatever it gains elsewhere.
- *Within 1e-4 of the size* (`MeshRobustRepairLoss.Layer`, a share of the largest part's diagonal), lost surface counts only where a wall is gone: half way to the next surface behind the sample the input is solid, and the result is not. Solid means a winding number of at least 0.75 in size, and surfaces along the normal that lead out (or in) both ways: the winding number alone would take the gap below a sheet that is stored twice for a solid. Not counted are an open sheet on top of a surface that is still there and a surface that moved while its solid stayed. Files have such sheets by the thousand, and the exact resolve drops them. The second look runs only where the plain share is above 1 %. A plain distance limit of 1e-4 would also forgive a plate thinner than that which is gone. Of a thin plate whose triangles face at random only the places where two agree count: whether it is a solid is not in the file.
- A file that is inside out as a whole (less than a tenth of the points with a winding number above 1/2 in size have a positive one) gets the full reading with every triangle turned, so that it gives the same result as its mirror in storage.
- Before the full reading, `MeshRobustRepairRepeats.Drop` removes triangles stored more than once (the same three positions, bit for bit): copies that face the same way down to one; copies that face both ways only where the surface around them needs exactly one. Otherwise a copy takes the edge of a real neighbour in the weld. `RepeatedTrianglesDropped` counts them. They are dropped from a copy: the caller's mesh keeps them, and so does `Mesh` after a call that leaves the input there.
- Before both readings, an input whose only fault is such copies is repaired without them (#3654, `DropMistakes`): with the copies some edge is run more often one way than the other, without them none is. Welded, a copy takes the edge of a real neighbour, a square of the surface falls out and comes back with its other diagonal. With any other fault (a gap, a turned triangle, a face that solids share) the file does not say which copy is one too many, and the copies stay for the readings. A surface of which more than half is stored again stays as well: that can be a body stored twice.
- **Orientation where three or more triangles meet** (`MeshRobustRepairPatches.Orient`, only for inputs with such an edge after the weld). Which two triangles belong together is unknown there, and following the surface over a wrong pair turns a whole piece. The surface of a solid has no border: at each edge as many triangles run one way as the other. So the input's own directions are the start, and patches (triangles that hang together over edges of two that agree) are turned while that shortens the border, the sum over the edges of length times surplus of one direction. The smallest patch goes first, in rounds, and only if its area is at most 0.25 of the square of the border it saves. A large piece thus does not turn for a short seam. The turning can empty a region with the winding number 2, and that is right: the inside of a shell with an opening whose inner surface is stored the wrong way round meets the outer one at the rim (887959 of Thingi10K).
  - Turning either side of a seam closes it. So afterwards the patches with a winding number below -1/2 in front of most of them and none behind are turned together, since nothing in a solid has -1, and the border is made short again. This stays if the border is no longer than before. It finds an open box, stored inside out, that shares a face with another.
  - *Open bodies that are inside out* (only for an input with triangles stored more than once; solids that only touch gained nothing from it): after the components are oriented, the open ones with a winding number below -1/2 in front of most of them are turned, as long as the area that is inside out gets smaller. A closed component is oriented by its volume; an open one has no volume that is sure, but beside others the winding number says it.
  - *What stays inside out is refused* (the same inputs): if the reading has a region with a winding number below -1/2 of more than `1 - MinVolumeIoU` of its solid and the result is empty there, `Apply()` is false with `InsideOutPartLost`. Every stage and every volume check takes the solid where the winding number is positive, so none of them would see the loss.
  - Limits: where both sides of a seam fit, the smaller one can still be the wrong one (314748 and 100030 of Thingi10K lose more surface than with the reading before). A face of many triangles stored twice with different diagonals is not taken as two sheets, so an inside-out box behind it can stay as it is.
- The nesting readings run only with two closed components where one box contains the other; a count of 0 gives none. The union and the parity reading are both `OrientedCopy` (flip `OrientationFlips` components, then reverse all if inside out as a whole).

**Names**: `apply_reported_inner`, `CapCurvedSheets`, `MeshRobustRepairLostParts.Parts`, `WeldedOriented`, `WindingContouring.OrientedCopy`, `MeshRepairOrientation.OrientComponents`, `MeshPostRepairCleanup.NestingReadingsOutwardCached`, `MeshRepairMetrics.NestingBound`.

**Known failure modes**

- Nested shells whose two readings differ by more than half of the union (a thin gap, an insert that fills its housing): refused as
  `NestingAmbiguous`, by design (#2609, closed). Two synthetic scenes are documented limits (an identical outward and inward box with a small box inside, seed 122; a box touching the wall inside a same-orientation box, seed 1516). Same-orientation inward-in-inward shells merge by the nonzero rule, by decision.
- `WeldedOriented` welds boundary vertices and orients the components (it returns null when there is nothing to weld and no orientation conflict); the whole-mesh reversal by signed volume is `WindingContouring.OrientedCopy`, taken lazily. Also read here and not shown: `CheckInsideOut` (mutates and restores `Mesh`), `ScaleNotFinite` / `OutsideRange` refusals.
- A mirror asymmetry: an outward cavity that dents the wall of an inside-out body is reversed with the body and lost (one that only touches it is cut out again, section 7.1). `CheckInsideOut` (opt-in) reverses a whole inside-out input first (PR 2714).
- Sampling in the orientation vote is frame dependent when decided by a coin flip: use the area share on up to 256 triangle points (lesson of #2628).

**Decisions and dropped ideas**

- Nonzero rule as default after the nesting classification of the corpus (16 of 17 inward cases are true designed cavities, #2609 comment 7631373140).
- A raw input reference (`RawInputReference`, off by default) judges the result against the input itself, not against the library's reading of it; it is not default because an unwelded soup cancels by its own winding number (#1548) and results that only the reading accepts would be refused (#2429). `AcceptInputAsGiven` (on by default) asks it only after every exact attempt failed against the reading, so no result accepted by the reading is lost.
- The choice between the readings before the grid (`ChooseReadingFirst`, off by default, #3693; `MeshRobustRepairReadings.cs`). An attempt of the first reading that comes to `Solidify` measures its solid against the input's (`MeshRobustRepairLoss.Solid`) and waits. The second reading then runs.
  - If it ends without `Solidify`, its result stands when it passes and lacks at most 1 %. Closed shells that run the same way must be solid in it, as over a refused first result (#2609): whether the first one would be refused is not known yet.
  - If it comes to `Solidify` too, the reading whose solid is nearer by more than 1/10,000 goes on; the first one goes on at a tie. The second one stops through its own `CancelF`, which asks for the choice, too. The caller's `CancelF` is put back.
  - A first reading that goes on ends as without the option, and the second repair is left out where the two solids differ by less than 1/1,000. Where no second reading is needed (`same_in_both_readings`), nothing is chosen. The clusters of an input are not asked: they belong to the choice for the whole.
- An exact result after the fallbacks (`KeepExactOnLoss`, off by default, #3248), `keep_exact_on_loss`: the clean results that only `volume_check` refused (`asGivenCandidates`) are compared with the result of R5 or R6.
  - One is taken if `MeshRobustRepairLoss.Share` is at most 1 % or half of the fallback's. Within the fallback's tolerance (two cells) it may have at most as much surface off the input, and lack at most `InnerShare` (1e-3) more of the input's surface, inside of the solid too.
  - The last condition keeps a hollow space whose wall has large holes: filled, its wall lies in the solid, and the winding number in it decides nothing. Without it, 14 of 500 random damaged shapes got worse, with it none (45 of 48 changed ones better).
  - It does not see a hollow space whose wall also has repeated triangles, where the fallback fills in some of that wall. `MeshRobustRepairLoss.FillsEmpty` does: more than 1 % of the solid, of the whole or of one part, lies where the fallback has none and the input's winding number is between -3/4 and 0 (the sign turned for an input that runs inward as a whole), and less of it at -3/4 and below, as in a part that is inside out.
  - `MeshRobustRepairLoss.EmptiesAPart` protects small parts, whose loss the shares over the whole do not show: a fifth of one part of the fallback's solid may be empty at most, where three quarters of the rays leave the input by an odd number of triangles.
  - Nor may a loop of a part that crosses itself be empty in it and solid in the fallback's (`MeshRobustRepairPartSigns.EmptiesALoop`): inside of a body such a loop can run backwards, and the exact resolve leaves it empty.
  - Nor may it fill a hollow space (`fills_more_hollows`); with `RefuseFilledHollows = false`, none that the fallback's result does not fill, too.
  - The choice between the two readings is made with the replaced result (`replacedResult`), so an exact result that passed every check in the second reading still comes first. A fallback's result of the second reading must be better than the kept exact one, too: by the loss, or as the kept one hides 1 % more of the input's surface in its solid, or as the kept one has too much `OpenSpace`.
  - `MeshRobustRepairLoss.OpenSpace` is the share of the result's solid that the fallback does not have, where the input's winding number, with repeated triangles counted once, is between -1/2 and 1/2 and its surface is not near. Up to 5 % (`MaxOpen`) it does not count. Above 10 % of the whole the result stays, but is marked (`Losses.OpenSpaceFilled`): refusing it there would cost two to three better results for each worse one that it stops.
- An extra exact attempt for open inputs (`ResolveOpenInputs`, off by default, #3248), after `accept_as_given` and before R5: `resolve_open_input` resolves the repair result with `sum(s_i |w_i|) > 0` as the solid, where `w_i` is the winding number of part `i` alone and `s_i` is -1 for the wall of a cavity and 1 otherwise (`MeshRobustRepairPartSigns`; the plain `w != 0` fills the overlap of two cavities; `s_i = -1` needs the other parts to be solid at 90 % of the sampled points of part `i` with the cavities among them counted, otherwise a body in a cavity would vanish, and the attempt is refused), and `open_volume_check` reads the input by the same sum (with `RawInputReference` the input as given). It leaves out the points with `1/4 < |w| < 3/4`: there the generalized winding number of an open mesh is a guess about the cap of a hole, and the hole fill is another. On open inputs the plain check refused clean resolves whose IoU was 0.92 to 0.985 for the caps alone. `LostComponents` and `LosesAPartOrCavity` guard the rest with the same rule. `CutsIntoTheSolid` refuses a hole fill that caves in: on a flat cap the generalized winding number is about 1/2, so the solid `|w| > 1/2` lies within the true one where a hole was flat or convex, and at most 3 % of it may be missing. An input without such a solid (an arched sheet) decides nothing and is refused. Of 14 random shapes that got worse than with the fallback, this refuses 12, and 5 of 64 gains.
  - The same attempt runs where an earlier exact result was accepted but lacks more than 0.1 % of the input's outer surface (`resolve_with_more_surface`, measured by `MeshRobustRepairLostArea`). The volume check cannot see such a loss: it reads the input by the rule that dropped the region. The new result replaces the first only if it lacks at most half as much, else the first stays, bit for bit.
  - Both ask the checks `Apply()` makes at its end (`FirstLost`, `lost_part`) before they accept, so a fallback keeps its turn, and a refused attempt puts every output back. Parts of zero signed volume are not dropped before the nonzero resolve: two equal lobes cancel, and the rule fills both.
- The same resolve for marked results only (`ResolveLostParts`, on by default, #3413): after the whole repair, if the result is an exact one with `Losses.OuterSurface`, `resolve_lost_parts` repairs a copy of the input once more with `resolve_with_more_surface` switched on, without the try after refused attempts, and takes that result if it lacks at most half as much surface.

---

## 2. R1 Pass-through of clean parts

**Contract**

- In: the working mesh. Out: either `ResultPath = PassThrough` and an immediate return (the whole input is clean, cavities included), or
  `passed` (clean closed components, with non-touching boxes; the split needs at most `MaxFarParts` = 64 components and `RepairF == null`, the whole-mesh return also needs `ConfigureRepair == null`) plus `rest` for the later rungs; the passed parts are put back into the result at the end.
- Phase key: `pre_pass_through`.

**Fallback**: if the repaired `rest` meets a passed box or the union is not clean, `apply_passing_through` calls `reset_outputs_keeping_attempt` (the first attempt's phases stay as `attempt1_*`) and runs the whole-scene attempt with the pass-through off (`passThroughOff`); this is the only caller of that reset together with the second branch of the same method (#2432).

**Invariants**: a part passed through is bit for bit the input's component; no later rung touches it; `PassedThroughTriangles` counts them.

**Algorithm**

```
split(mesh):
  comps = connected components with their boxes
  if mesh is clean as a whole and not ConfigureRepair/RepairF set: return PassThrough       # #1337
  passed = closed components that are clean alone and whose boxes meet no other box          # MeetsAny
  rest   = everything else
```

**Bounds**: `Split` gives up with fewer than 2 or more than 64 components, or none that passes; a part passes if its closed box (touching counts) meets no other box and it is clean. The whole-input return needs `PassThroughCleanParts` (default on), `RepairF == null`, `ConfigureRepair == null` and a clean input, with no component limit.

**Fallback order** (`apply_passing_through`): if the repair of `rest` succeeded and its result meets a passed box, the whole input is repaired again with the pass-through off, and there is no further fallback. Otherwise the union of result and passed parts is built (not if the failed repair left `Mesh` unreplaced; then the input is kept); if the repair of `rest` succeeded but the union is not clean, the whole input is repaired again, and if that fails `Mesh` keeps the union with the union's reason.

**Names**: `MeshRobustRepairPassThrough.Split`, `MeetsAny`, `apply_checked`.

**Known failure modes**

- 34 of 4476 models fall back from the pass-through to the whole scene (#2432 comment 7746841527); an input-side predicate would catch 10 of them (the canary 278141 was already missed by the base `1e-12` predicate, comment 7746841527); closed with option A: leave (#2432).

**Decisions**: the pass-through exists so that a many-part scene with one broken part does not push the clean parts through a lossy rung.

---

## 3. R3 Topology-preserving repair

**Contract**

- In: the (rest) mesh. Out: a mesh meant to be clean, with the input's triangles kept where possible. Phase keys: `repair`, `repair_orient`, `check`, `volume`.
- Accepted only if `NotCleanReason` is empty and `volume_check` passes; otherwise `FallbackReason` records why and R4 starts.

**Algorithm** (`MeshAutoRepair.Apply`, simplified; it has no phase timing, only the `OnStage` callback with the stage names; `RemoveMode` defaults to none; `fill_any_holes` branches on `HoleFillMode` and uses `MinimalHoleFill` with `CheckFill = false`, then `SimpleHoleFiller`; the erosion loop is bounded by `ErosionIterations`):

```
repair(mesh):
  compute tolerances from the input (relative: D)
  remove inside triangles; repair_orientation                                  # orient_1
  repair_cracks (unique); collapse_all_degenerate_edges (boundary edges only); repair_cracks (unique, then any, at 2x tolerance)   # welding
  repair_orientation again; cut_orientation_seams if the mesh stays non-orientable   # seams are cut and the cut sides filled
  remove_loners; fill_trivial_holes; fill_any_holes (per loop: SmoothedHoleFill for n > 4 [HoleFillModes.Smoothed] or LiepaHoleFill for n >= 4, then MinimalHoleFill, then SimpleHoleFiller)
  disconnect_bowties; erosion of boundary triangles if needed (rollback if it empties the mesh)
  collapse_all_degenerate_edges (short edges); repair_orientation(global)
  MeshPostRepairCleanup.Apply   # needle collapses and flips, folds, inside-out components, volume guard
```

**Constants.** `MeshAutoRepair`: relative repair tolerance 1e-8 and minimum edge length 1e-6 of the diagonal (in absolute mode, or where `RepairTolerance` or `MinEdgeLengthTol` differs from its default, 1e-6 and 1e-4, that value is used as set); the relative values are capped at 0.01 x the median edge and at least 16 ulp of the coordinate magnitude; `ErosionIterations` 5; `HoleFillMode` Minimal (`Smoothed` and `Liepa` run only where `ConfigureRepair` sets them); the repair sets `PostRepairCleanup` on. Where far parts make the global threshold engulf real triangles (and the input is closed with at most 64 parts), the relative tolerances are those of the largest component.

**Folds and wedges.** `MeshPostRepairCleanup` flips an edge whose triangles differ by more than 175 degrees only if that unfolds the surface. The sum of 1 - cos(angle) over the five edges of the two triangles must fall by 2.5 or more, and one of the other four edges must be turned by more than 136 degrees. A turned-over triangle has two folds of almost 2 each, and one flip makes both vanish. At a thin wedge or gap along a face a flip leaves a small wall at right angles to both sides, so the sum falls by about 2, even if another thin gap lies beside the edge. At a thin slit across a corner it can fall by 5 (the tip and four right angles), but there is no second fold. Both stay (#3658, #3724). Two limits: a thin zigzag whose middle layer is a single triangle has the shape of a turned-over triangle and is unfolded, and so is a slit across a corner whose walls lean by more than 46 degrees. What lies beside the wedge does not matter. A fold flat within `sqrt(DegenerateAreaFactor)` of the diagonal encloses nothing and is always flipped. About 1 % of the turned-over triangles, those with a blunt second fold, stay; the result of `MeshRobustRepair` is as near to the undamaged shape with them as without.

**Limits per part.** In every other scene of several parts (components grouped where their padded boxes meet, `MeshRepairMetrics.LargestPartDiagonal`), the lengths by which the repair may move or remove surface are fractions of the largest part's diagonal, not of the scene's: the minimum edge length above, `MeshPostRepairCleanup.MaxCollapseDisplacement` (repair stage and exact resolve), the longest edge `collapse_slivers` collapses and the area below which it removes a closed component. The merge distance (1e-8) stays relative to the scene: it closes the cracks of a part, which a smaller one leaves open. So does the degenerate area, as it defines a clean result (`NotCleanReason`). Where an exact resolve then ends with "degenerate triangles", it runs once more with the limits of the scene, but edits only triangles below that area, not needles by their ratio: those are also the sides of a thin plate. Both runs can still lose a thin part, so no clean result of the limits of the part is accepted unseen (guard below). Where no exact result comes out at all, all stages run again from the same input with the limits of the scene, before the approximate stages (`apply_core_with_scene_limits`, phases of the attempt before: `partlimits_*`): some damaged parts need the longer collapses, so a result that is not exact is always the one of the scene's limits. One part, more than 10^8 pairs of boxes to compare, or a largest part below 1e-4 of the scene (`MinPartShare`: that area then covers ordinary triangles, and the handling of far parts above decides): unchanged bit for bit.

**The guard of the limits per part** (`scene_limits_decide`, #3248). A clean result of the limits of the part is compared with the input part by part, by points in the middle of each part's thickness (`MeshRobustRepairPartSamples`: up to 128 per part, taken where the input is solid, kept where the result is; phase `part_solid`). They count a thin wall by its area at any thickness, which a distance between surfaces cannot. The parts are those of the input as given (loose triangles are one part where they fit, or where their corners are nearer than a quarter of the shortest edges at both, `join_across_cracks`; what stays loose is joined where the boxes meet), not of the repair's reading of it, because the reading can lose a very thin wall. If a part lost more than 5 % of its points, or is missing by the lost-part checks, all stages also run with the limits of the scene (phases `scenelimits_*`). The first result stands only where they succeed too and keep no part better; otherwise their outcome is taken, success or refusal. After the second exact run (degenerate triangles, above) they always run, so what they refuse stays refused. Known limits: a loss of up to 5 % of a part's points is not seen, a part whose triangles disagree in orientation has few points or none, a small part whose cracks are wider than that is joined to a larger one beside it and gets few points, and what both limits lose stays lost.

**Loop and endgame** (`repeat_all`):

```
if still open after the fill steps: repeat once; then, while <= 5 erosions and open: delete all triangles on boundary edges and repeat
    (the pre-erosion mesh is saved once and restored if erosion empties it)
still open: fill_inconsistent_loops = true, fill_any_holes       # otherwise loops of inconsistent orientation are skipped and counted
all_done: collapse degenerate edges; disconnect_bowties_final; cut_seams_final (CutOrientationSeams, closed, seams left: copy, cut, orient, fill, revert if not closed); repair_orientation(global); MeshPostRepairCleanup; compact
```

**`MeshPostRepairCleanup`** defaults: `DegenerateAreaFactor` 1e-12, `MaxAspectRatio` 1000, `FoldAngleDeg` 175, `MaxCollapseDisplacement` 1e-4 of the diagonal, `CreaseAngleDeg` 20, `MaxPasses` 10. A triangle is bad if its area is below 1e-12 D^2 or `maxEdge^2 / (2 area) > 1000`: a needle (shortest < 0.1 longest) is collapsed, else the longest edge is flipped, else the shortest collapsed. Collapses are refused when the cumulative volume change per component exceeds `3 sqrt(areaEps) componentArea / 6`, and when a neighbour normal flips (dot < 0.2).

**Acceptance.** Before R4, if the input has an inward closed part next to another component, `MeshRobustRepair` orients the result by the input's solid, then runs `volume_check` and, with a scale disparity, `lost_part`. A result that is unclean while the input has triangles and `ExactResolve` is on leaves the volume check pending until the first two exact tries fail; a differing volume then makes the reference the source of the solidify.

**Names**: `MeshAutoRepair`, `MeshPostRepairCleanup`, `fill_any_holes`, `cut_orientation_seams`, `SmoothedHoleFill`, `MinimalHoleFill`, `LiepaHoleFill`, `SimpleHoleFiller`, `apply_core`, `volume_check`, `MeshRepairMetrics.VolumeIoUAtLeast`.

**Known failure modes**

- Far surface made by the repair itself: `CutOrientationSeams` fills (888456) and needle flips in `fix_degenerate_triangles` (36371, 36088, 112530; a no-flip probe gives 0 far triangles). #2889 tracks a gentler flip rule (draft, owner decision after numbers).
- Hole fill (#2749): the area blow-up of `SmoothedHoleFill` was an oracle bug and is solved (0 blow-ups in run 49994964319); what remains is a volume LOSS question. H3 (a constrained variant, `SmoothedHoleFill { ConstrainToHoleInterior = true }`) is mixed: 5 of 25 holes below -0.05 d^3 still lose, and the farthest moved vertex is within 0.5 hole diameters in 31 of 42 losing holes, so the "expanding region" mechanism was not taken for the cause. Later measurements: remeshing the two rings around the hole does cut off corners and edges next to it, and the fill inside the hole, which also starts from the Liepa triangulation now, is closer on 29 of 32 sampled holes. It is the default (`KeepSurroundings`).
- `MeshAutoRepair` itself sets `CheckFill = false` (#2700); the O(M) per hole cost of a checked `MinimalHoleFill` (387 holes in 356k triangles: 0.56 s without, 1.77 s with) applies to direct users and to `LiepaHoleFill` mode.

**Decisions and dropped ideas**: `CheckFill` default on for direct users (#2700, owner 2026-12-13 after a real-data run), off for the internal callers; the repair stays tolerance based, not exact, because it keeps the input's triangles.

---

## 4. R4 Exact self-intersection resolve

**Contract**

- In: the repaired (or raw) mesh and the oriented reference. Out: a mesh resolved by the exact boolean (an `ExactMeshBoolean` union of the mesh with an empty one, `AllowOpenMeshes = true`, `PrecomputedSelfPairs` of at most `ExactResolveMaxPairs` = 200000, up to `ExactResolveRounds` = 4 rounds), rounded with `SafeRounding` and cleaned (`MeshPostRepairCleanup`, `collapse_slivers`, `SeparateTouchingVertices`). Phase keys: `exact.orient`, `exact.closed`, `exact.gate`, `exact.resolve`, `exact.check`, `exact.volume`.
- Tried in up to four forms, in this order: on the repaired mesh (skipped if R3 was clean but its volume differed); again oriented by the input if the failure was volume or lost part and that orientation differs at all; on the input itself; once more with the cleanups relative to the largest component (`largestScale`) where far-apart parts make the global degenerate-area threshold engulf real triangles.

**Invariants**: the exact arrangement is the input's surface cut at all self-intersections ([BOOLEAN_ALGORITHM.md](BOOLEAN_ALGORITHM.md)); the rounding is local and verified (`MeshRoundingRepair`); a resolve is accepted only if it is clean and passes `volume_check`; a change of genus is recorded (`TopologyChanged`, `GenusBefore`, `GenusAfter`) but rejected only with `RejectTopologyChange` (default false). If the result is clean except for the global degenerate-area threshold on far-apart parts, it is returned with `ResultReason = ScaleDisparity` (`scaleOnly`) and R5 and R6 are skipped.

**Algorithm**

```
resolve_exactly(from, input, orientByInput, largestScale):
  orient components (by the input's solid if orientByInput)
  remove thin pseudo-solids (mean thickness 2|V|/A < 1 ulp) unless they own a vertex of a qualifying input part      # ThinComponentsRemoved
  res = ExactMeshBoolean(from, empty, Union) with SafeRounding and the post-rounding cleanup                       # exact.resolve
  reject if not clean or volume_check fails (genus change only with RejectTopologyChange); reject if lost_part(input, res) when largestScale == false   # PartsLostFarReason
  accept: ResultPath = ExactResolve
```

**The four tries** (`apply_core`):

1. `resolve_exactly(repaired, reference, orientByInput: false)`, only if the R3 result is non-empty and did not fail on volume or parts.
2. if that left nothing, the failure (R3's or try 1's) is volume or parts and no cancel: again with `orientByInput: true`.
3. the pending volume check (R3); then, if the solidify source differs from the repaired mesh: `resolve_exactly(source, ..., false)`.
4. else from the source, the reference (after a far-part rejection) if `global_scale_share > 0` and not the mesh already found not closed: with `largestScale: true`. In any try with far-apart parts, the first result that is clean only up to the global area threshold is set aside; if no try succeeds, it is returned as `ScaleDisparity` (`Mesh` = it, false) and R5, R6 are skipped.

**Inside one try**: orient (by the input if asked, else an oriented copy) [`exact.orient`]; `DropThinComponents` (closed components of mean thickness `2|V|/A` below 1 ulp, without a vertex of a qualifying part; none dropped if all would be); winding-closed test, else "not closed (winding number)" [`exact.closed`]; if there are more than `ExactResolveMaxPairs` (200,000) pairs, "too many self-intersections" [`exact.gate`]; up to `ExactResolveRounds` (4) rounds of union with empty (the pairs are reused in round 0); if a degenerate triangle is left: `MeshPostRepairCleanup`, then, if a degenerate triangle is still left and self-intersections are checked, `collapse_slivers(1e-4, 5)`; `SeparateTouchingVertices(1e-4)`; if `SafeRounding`, `MeshRoundingRepair` runs only if that moved a vertex (the first rounding's remaining count is reused only if no cleanup edited the mesh); only "self-intersections" starts another round. Then `volume_check` [`exact.volume`], the topology check (only a clean closed `from`: same component count, different genus), `lost_part` unless `largestScale`.

**Rounding defaults**: `SafeRounding` on, `RoundingMaxDisplacement` 1e-5 (relative), `RoundingUlpFactor` 256, absolute tolerance 0; `StrictRounding` off (on: ulp factor and tolerance 0). Other limits: 5,000,000 pair tests, defect scale 20,000, growth 4.

**Names**: `resolve_exactly`, `ExactMeshBoolean`, `IsWindingClosed`, `MeshRoundingRepair`, `ExactResolveReason`, `lost_part`, `RoundingMaxDisplacement`.

**Known failure modes**

- Time (issue headlines, possibly stale): #2431 reports overall `Apply()` times of 21-45 s on 0.4-1M triangle inputs (33-55 s with SafeRounding off); the later #2870 cut `ms_repair` (R3, not R4) of 90151 from 15.8 to 4.9 s. #2359 reported 2-2.3 h on rotated 719k-triangle inputs; it did not reproduce after 2026-12-07 (82-110 s on four models, #2359 comment 7661386710; the earlier 289-599 s are in comments 7492699768 and 7523686478).
- Far results on open inputs: the resolve adds only hole caps, but a closed result must cap them, which reads as a large Hausdorff distance (#2602, closed; documented in the guide).
- Volume checks that refuse an exact result because the reading of the input dropped duplicate or collapsing triangles that the exact result keeps (the full reading drops duplicates before both, `RepeatedTrianglesDropped`; 154 Thingi10K fallbacks to Solidify at the time, of which 64 became clean `ExactResolve` results with `RawInputReference`, an opt-in; #2919, #2930). `AcceptInputAsGiven`, on by default, accepts them where they agree with the input as given (#2429).
- 170991: the resolve is rejected on this model with "volume differs from the input; input: not closed (winding number)" (see R6 and #3019).

**Decisions and dropped ideas**: `SafeRounding` over strict rounding as default; `StrictRounding` refuses a result with any rounding defect. A frame-invariant exact path is part of #2221 (step 0 done, baseline and upper bounds).

---

## 5. R5 Winding-number solidify

**Contract**

- In: the oriented reference (`solidifyFrom`). Out: `Solidify.Result`, a closed manifold mesh from the contour of the winding number at 1/2 on an adaptive grid, or `SolidifyReason` (`self-intersections`, `solidify failed`, a not-clean reason, `SolidifyTooCoarse`). Phase keys: `solidify`, `solidify.contour.*`, `solidify.selfint`, `solidify.check`.
- The repair runs the solidify with `RetryOnSelfIntersections = false` and stops it on a self-intersecting contour (finishing it only if the wrap fails too).

**Algorithm** (`WindingContouring`, paper level):

```
solidify(mesh):
  octree = refine cells where the winding number is not decided (octree, resolution SolidifyResolution)      # contour.octree
  sample the winding number at corners; find crossings on edges; Hermite data (normals) from the input      # crossings, hermite
  place dual contouring vertices (one per cell patch: several where patches meet, plus face and edge vertices), build the mesh; detect hidden gaps and walls                 # vertices, gaps, mesh
  ContourRefined: local refinement of undecided cells (SolidifyResolution 128, MaxRefineLevels 2, MaxGrowRounds 2, MaxLocalFraction 0.5,
     KeepLocalAfterGrow true), hidden gap/wall checks (SkipFinalGapCheck true in the repair, NestingCheck false)
  dual contouring resolves self-intersections of the contour (DualContouring.Generate)                      # intersections
  FinishHoles (hole fill of the grid, checked exactly); if StopIfSelfIntersecting and the contour is not free: stop here, Result = raw contour
  PostProcess: cleanup (MeshPostRepairCleanup + RemoveSplinters), then reduce: one quadric Reducer over the whole mesh with
     localized self-intersection replay (UseLocalizedReplay; the 8 slabs belong to the wrap's simplify, R6.8)       # cleanup, reduce
  MeshWindingNumberSolidify checks HasSelfIntersections                                                      # selfint
  (the retry at half the cell is off in the repair: RetryOnSelfIntersections = false; the repair stops on a self-intersecting contour,
   StopIfSelfIntersecting, and finishes it with Solidify.FinishPostProcess only if the wrap fails or is rejected)
```

**Settings of the repair**: grid resolution `SolidifyResolution` 128 (cell = D / 128), adaptive octree, winding isovalue 0.5, `FastWindingBeta` 1.5, `MaxRefineLevels` 2, `MinRefineEdges` 8, `ReduceTolerance` 0.05 cell; the smallest width that can be fixed is `cell / 2^MaxRefineLevels`.

- Grid origin: box minimum minus 2 cells minus `cell * (0.1371, 0.2713, 0.3891)`.
- Octree: a cell is refined if a triangle overlaps it or its corners cross the isovalue; a corner value farther than 0.3 from the isovalue is copied from a neighbour where no triangle meets the edge (closed oriented input only; the open-mesh propagation needs `FWNBeta >= 2` and so is inactive in the repair).
- Hidden gap or wall: two consecutive edge hits with nearly parallel normals (`|n0.n1| >= 0.5`), at least 1e-6 cell apart, a midpoint on the other side of the isovalue, and two surfaces that do not meet there. Only hidden edges whose gap or wall is at least the fixable width are refined (at least 8 of them), locally (2 grow rounds), or globally if the initial region exceeds `MaxLocalFraction` (0.5) of the surface cells.
- Post-process: cleanup and removal of splinters (closed components below 0.01 cell^3 or 0.01 cell x area), reduction within 0.05 cell.
- `SolidifyTooCoarse` (only with `MinVolumeIoU > 0`): a part of at least 4 triangles and diagonal below 16 cells is judged; refused if one result component holds 2 or more parts including a judged one, or its volume differs from the part's by more than 25 % plus `|A| D / 3` (`A` the net vector area of the part's surface, `D` its diagonal; 0 for a closed part).

**Names**: `MeshWindingNumberSolidify`, `WindingContouring.ContourRefined`, `MeshRobustRepairSolidifyGuard.TooCoarse`, `SolidifyReason`.

**Known failure modes**

- Features below one cell are lost by design; a part smaller than 16 coarse cells that is merged with another or changes volume by more than 25 % is refused (`SolidifyTooCoarse`).
- Time: re-measured 2026-12-17 on master 642cb582 (#2429 comment 7807933697, runs 50058113761 and 50058176030): solidify 10.7-25.5 s on 702-2316 triangle inputs, 21.6-51.4 s on 80-107k, 113906 (48k) from 142.8 to 79.7 s; above 20 s on 6 of 7 solid-path models, one run per model on hosted runners.

**Decisions**: grow-round retention of the local refinement (`KeepLocalAfterGrow`) added in #2546, default flipped to on by the owner in #2603 (2026-12-11); the contour is the rung before the wrap because it needs no alpha and keeps thin parts better than a wrap at the default alpha.

---

## 6. R6 The alpha wrap

R6 has three layers: preparation in the repair (hole fill, parameters, budget), the wrap itself (`MeshAlphaWrap`, sections 6.2 to 6.7), and the simplification and guards that follow (6.8). It is reached only when R5 failed or `SolidifyReason` is set and `AlphaWrapFallback` is on (default).

### 6.1 Preparation in the repair

- Short boundary loops on the welded surface are filled (`SimpleHoleFiller` for triangles, `MinimalHoleFill` above) so the alpha ball does not leak: loops with length `<= max(64 alpha, 8 medianEdge)`, `<= 0.25 D`, area `<= 0.5 componentArea`. Phase key: `wrap.fill`.
- Parameters: `alpha = D / WrapRelativeAlpha` (default 300), `offset = D / WrapRelativeOffset` (default 3000); inputs below `SmallInputWrapTriangles = 64` use the larger of `D/300` and `medianEdge / SmallInputWrapEdgeDivisor`.
- Budgets: `MaxEstimatedTriangles` coarsens alpha and offset together by a factor `k` (`AlphaCoarsening`) so the estimated raw size fits; the optional `WrapTwoPassBudget` replaces the estimate by the pilot's real size (6.7).
- The repair's cluster mode caps the wrap's Steiner points by counted work (`ClusterStops.WorkCap`).

**Repair side** (`wrap_stage`), in the order used:

- Small input: `SmallInputWrapTriangles` 64 and both input and solidify source below it (and `lostPartInput == null`): `alpha` = median of the edges longer than 1e-6 D, divided by `SmallInputWrapEdgeDivisor` (4), if above D/300; `offset = alpha / 10` (300 / 3000). Coarser retries multiply both.
- Hole fill: a loop is filled if its length is at most `max(64 alpha, 8 median edges)` and at most 0.25 D (64 is `WrapFillLoopAlphas`, internal), and the area of its fill, measured as the sum of the triangles to the loop's vertex centroid, is at most half its component's area.
- Options passed to `MeshAlphaWrap`: `RelativeAlpha`/`RelativeOffset` (or `Alpha`/`Offset`), cancel, `WrapMaxEstimatedTriangles` (0), `WrapMaxAlphaCoarsening` (0), `WrapTwoPassBudget` (off), `WrapMaxThreads`.
- Cluster cap on Steiner points: `(MaxClusterCountedWork - counted - earlier retries - solidify WindingNodes) / 18`; exceeding it stops with `WrapWorkCap`.
- `CenterInput` (on): the shift per axis is the multiple of the power of two at or above D nearest the box centre (ties up); no shift if not finite, the diagonal is not above 0, the extent is below 2^-40 of the largest magnitude, the subtraction is inexact or subnormal, or the range is left. The result is moved back, which can differ by one ulp at a few vertices. `SnapToInput` (off; the repair does not set it) tries the full step, then 1/2, 1/4 and 1/8.

### 6.2 Contract of the wrap

- In: `Mesh` (or a point list), `Alpha`, `Offset`. Out: `Result`, a closed 2-manifold mesh enclosing the input, no vertex closer than `Offset` to it in the guaranteed case; `Status` (`Success`, `PointLimitReached`, `Failed`, ...), `Counts`, `PhaseMilliseconds`.
- `Compute()` first moves the input by the lattice multiple nearest to its box centre (`CenterInput`, default on, #2751) and moves `Result` back; then `compute_with_retry` (a second attempt with an asymmetric box) and, if enabled, `budget_second_pass`.

### 6.3 Setup (`setup`)

```
setup():
  alpha, offset from the options; contact = ContactTolerance * offset           # AlphaField (local alpha) is read while carving, 6.4; the repair sets none
  estimate raw size; if above MaxEstimatedTriangles: coarsening k = the alpha whose estimate is the budget (forcedCoarsening for pass 2)
  box = input bounds expanded by margin = 2 (offset + alpha) + 1e-3 max(D, offset)         # asymmetric on the retry
  dt = Delaunay3(box)         # the 8 box corners as six tetrahedra around the diagonal 0-7; exact predicates, SymbolicPerturbation off (PlanInsert, used by the rounds, does not support it)
  every cell Inside; push every facet on the hull as a gate
```

Note: the box depends on `alpha`, so every corner of the initial triangulation moves when alpha changes (relevant for #3027, 6.9).

### 6.4 The carving loop (`refine_and_carve_loop`, `carve_rounds_loop`)

Paper: Portaneri et al. 2022 ([ALPHA_WRAP_PAPER_NOTES.md](ALPHA_WRAP_PAPER_NOTES.md)); where the code differs from the paper (the oracle, the dual edge) the text below follows the code. The state is a 3D Delaunay triangulation `dt` whose cells are labelled Inside or Outside; the output at any time is the set of facets between an Inside and an Outside cell. A gate is a facet with an Inside cell `c` and an Outside neighbour `n` that an alpha ball can pass: `Phi(f) > alpha` where `Phi` is the smallest empty-ball radius along the facet's dual edge (`facet_empty_ball`).

```
carve():
  while gates not empty:
    pop gate (c, i) with the largest Phi                       # max-heap, key Phi(f)
    skip if c is no longer Inside or its stamp changed; recompute Phi, requeue if it changed, drop if <= alpha
    (from, to) = dual_edge_endpoints(c, i)                      # circumcentres of n and c; for an infinite n, from = facet circumcentre + (…+ 4 box diagonals) * normal; finite centres clamped to +-4 diagonals
    if rule_intersection(from, to) finds a point p of the offset surface on the edge:   # rule 1
       insert p (insert_steiner)                                # new cells Inside, their outside facets become gates
    elif cell_touches_input(c) and rule_projection(c, i, to) finds p:                  # rule 2: closest point on offset surface
       insert p
    elif cell_touches_input(c): keep the cell (the facet stays on the result)           # rejected rule 2
    else: label[c] = Outside; push the gates of c's Inside neighbours                    # carving
```

The default implementation runs in **rounds** (`RoundWindow` = 256, the window is `max(1, min(RoundWindow, queue / RoundQueueDivisor))` with `RoundQueueDivisor` = 64; `RoundWindow` = 0 selects the serial loop; [ALPHA_WRAP_ROUNDS.md](ALPHA_WRAP_ROUNDS.md)): pop up to `W` gates in heap order, evaluate them in parallel against the state at the start of the round, keep in heap order every gate whose read set misses the write sets of the kept ones, apply the kept gates (ids assigned serially, writes parallel), push the new gates in heap order.

The result is the same for every thread count; the serial loop (`carve_serial`) is the same algorithm with `W = 1`. Only the serial loop, the pinch refinement and the quality refinement insert through `insert_steiner`; the round insertions go through the batch insert (relevant to probes: a trace of `insert_steiner` does not see the main carving).

**Invariants**: a Steiner point lies on the offset surface (rule 1: the first entry of the dual edge into the offset volume, found analytically by `AlphaWrapOracle.FirstEntry` over vertex spheres, edge cylinders and face slabs with BVH pruning; a 60-step bisection only if the edge starts inside the offset; rule 2 on the segment to the projection); with the opt-in `PullPinchPoints` (default false, not set by the repair) pinch points may lie in `[Offset, 2 Offset]`; every insertion is rejected if it is closer than `1e-9 alpha` to a vertex or outside the box; rejected rule-1 points make the offset not guaranteed (`rejected_rule1 > 0` fails the result check).

**Constants of the carve.** `AlphaField`: at the facet centroid, `a < alpha` gives `min(alpha, max(a, 3 offset))`, else `alpha` (NaN: `alpha`); a facet is pushed if its radius is above that. `ContactTolerance` 1e-6 offset. `MaxSteinerPoints` 2,000,000. The empty-ball radius used in the loop is `facet_empty_ball`.

**Names**: `refine_and_carve`, `carve_rounds`, `carve_serial`, `facet_empty_ball`, `rule_intersection`, `cell_touches_input`, `rule_projection`, `insert_steiner`, `Delaunay3.Insert`, `MaxSteinerPoints`.

### 6.5 Refinement at non-manifold spots and for quality

```
refine_non_manifold():     # after the carve
  repeat: find pinch vertices/edges of the label (Inside/Outside) set; for each, pinch_point(c) and insert it (which = 3); carve again
  local trials (LocalPinchTrials) find the spots without a full trial; a confirming full trial at the end
refine_quality():          # RefineMinAngleDegrees = 15 by default, ON in the wrap and in the repair (not to be confused with AlphaWrapQualityPass, off: ImproveWrapQuality on the simplified result)
  quality_point(c, i) for facets with a small angle; insert (which = 4); then refine_non_manifold again
```

**Defaults and definitions.** `MaxNonManifoldRounds` 10, `RefineMinAngleDegrees` 15, `MaxQualityRounds` 10; `PullPinchPoints` off (`PullMaxOffsets` 2). A facet is *poor* if not `shortest edge >= 2 R sin(min angle)`.

- **Trial** (`LocalPinchTrials` on): save labels, `remove_pockets`, `make_manifold(seeds)`; seeds are the previous trial's vertices plus those of changed cells (all the first time); the cells moved from Outside to Inside are the pinch spots; the labels are restored unless a full trial moved nothing. An empty local trial is confirmed by a full one, unless `SkipFirstConfirm` (on) applies to the whole first call of `refine_non_manifold`; then refinement runs once more.
- **Pinch point**, first that applies: the projected circumcentre inside the cell (depth `min(offset, alpha - offset)`); the offset crossing on a dual edge to an inside neighbour whose facet radius is at least that depth; the pulled point (`PullPinchPoints`); if forced and a box corner is in the cell, a point projected strictly inside.
- **Quality point**: `sep = min(offset, alpha - offset)`; if the dual edge has a crossing, it (only if at least `sep` from the facet vertex, else no point); if it has none, the projected circumcentre, within `r - sep` and inside the circumsphere.

Counters: `local_trials`, `local_trials_found/confirmed/missed`, `pinch_corner_points`, `quality_points`. After this step the label is manifold unless `make_manifold` has to move cells.

### 6.6 Pockets, manifold step, extraction

```
remove_pockets(); make_manifold()     # unless the trial already left the labels manifold (manifold_reused)
extract()                            # every Inside/Outside facet is emitted (box facets too); vertices 0..7 count as box corners (boxCornersInResult)
result checks: closed, no bowtie vertex; and only if Status == Success: no box corner on the result, rejected_rule1 == 0   -> Status Failed otherwise
                                     # (PointLimitReached skips refine_non_manifold, refine_quality and those two checks)
```

`remove_pockets` fills Outside cells enclosed by Inside ones (`pocket_cells`); `make_manifold` flips cells in the stars of non-manifold vertices (`manifold_flips`); `ALPHA_WRAP_MANIFOLD_QUALITY.md` records its quality study.

**How they work.** `remove_pockets` floods Outside from the hull cells; unreached Outside cells become Inside. `make_manifold` queues the vertices of result cells (or the seeds), for at most `100 vertices + 1000` steps (else `Failed`); it fixes the star of each edge with more than 2 result facets, then, if no edge fix flipped a cell, of the vertex unless its link is one cycle; with two or more outside components it keeps the exterior or one (the box corner first, else the largest volume) and flips the rest, else it joins inside components or flips one outside cell (not a box corner, then a joining one, then the smallest volume). The queue repeats with `remove_pockets` until nothing changes.

### 6.7 The size of the raw wrap and the two-pass budget (#2430)

The raw wrap has no a-priori size: it follows the offset surface at the density of `alpha`, with rims and sheets close to the input needing triangles of `offset` size. `MaxEstimatedTriangles` estimates it from the input's area and sharp edges (`EstimatedTriangles = EstimateDensity * area / alpha^2 + band and rim terms`), which overshoots the real raw size 1.35 to 6.85 times (census run 50044043296), so no calibration works.

```
TwoPassBudget (opt-in, WrapTwoPassBudget; design [ALPHA_WRAP_BUDGET_CORRECTION.md](ALPHA_WRAP_BUDGET_CORRECTION.md)):
  pass 1 at the estimated coarsening k1 (the pilot); N1 = its real raw triangles
  k2 = max(1, k1 sqrt(N1 / B)); snap to 1 where k1 sqrt(N1 / (g B)) <= 1       # g = BudgetPassTolerance 1.3; k = 1 is the unbudgeted wrap bit for bit
  pass 2 at k2 if k2 / k1 < 0.9, with forcedCoarsening and a point stop at 1.25 g B steiner1 / n1
  accept at N <= g B and Success; else retry at k3 = sqrt(k1) sqrt(k2); if that is rejected too, keep the pilot (recomputed, deterministic)
```

**The estimate** (`AlphaWrapEstimate`, at alpha `a`):

```
effArea = area + OpenArea;  sheetArea = OpenArea + 0.5 ThinArea;  ratio = min(a / offset, 1e6)
band = sheetArea * max(0, ratio - 8) * 0.6;  rim = 1.2 (openBoundary + thinRim) + 0.15 thickSharp
estimate = 3 effArea / a^2 + band / a^2 + rim * ratio / a
coarsening: with rim or band, c = (R + sqrt(R^2 + 4 B (3 effArea + band))) / (2 B), R = rim * ratio; else sqrt(3 effArea / B); at most max(1, MaxAlphaCoarsening); offset scales with alpha
```

The second pass also sets a point cap `ceil(1.25 * 1.3 B * steiner1 / N1)` in `[1, MaxSteinerPoints]`, and runs only with `TwoPassBudget`, a positive budget, a coarsening above 1 and a successful first pass with `k1 > 1` and `N1 > 0`.

Measured on 11 open AlphaWrap-path models and a canary (budgets 50k-400k; runs 50096355704 for D2, 50108345630 and 50125071153 for the retry): bit-identical to unbudgeted wherever the size fits, no accepted wrap above 1.3 B, far-area share never worse than one pass, time median 1.4x of one pass (max 3.8x); the retry rescued 6 of 7 stopped or rejected cells. Default off; a default is an owner decision, not made.

### 6.8 Simplification, features, guards

```
after AlphaWrap.Compute() in apply_core:
  WrapWorkCap       (cluster mode) Status PointLimitReached under a cap -> return false at once, Mesh not set
  WrapTooCoarse     1..64 parts (few_parts, or far_apart_parts) and UsedAlpha + UsedOffset > 0.05 * largest component diagonal -> WrapReason set, the wrap is dropped
  WrapPartNotKept   a separable part below 16 alpha is replaced by a blob (MeshRobustRepairSolidifyGuard.TooCoarse with UsedAlpha) -> same
     (both fall through to the solidify: if Solidify.StoppedOnSelfIntersections the repair runs Solidify.FinishPostProcess(), else it takes Mesh = Solidify.Result, UsedSolidify, ResultReason = SolidifyReason)
else:
  WrapMissingVolume (RefuseWrapMissingVolume, off by default; key wrap.volume): the raw wrap leaves out > 5 % of the solid -> ResultReason, raw wrap in Mesh; then alpha and offset x2, x4
  features (AlphaWrapSharpFeatures, off by default; AlphaWrapFeaturePass, key wrap.features): snap raw vertices onto offset planes, creases and 3-plane corners  # BEFORE the simplification
  simplify_wrap(raw)   # key wrap.simplify: 8 slabs, collapses within half the offset (tiers 0.5 and 0.8 of the allowed deviation), quality >= 0.3,
                       # KeepClearOf, certified; the retries are below
  ReduceToTarget (WrapTargetTriangles / WrapTargetFactor), ImproveWrapQuality (AlphaWrapQualityPass, off)
  Mesh = wrapped; not_clean_reason(wrapped) must be empty (#2733)
  ThinShellWrap     wrapped input has a boundary, wrap volume <= 2 area offset, input solid (|w| > 0.6 on 32^3) above twice that -> ResultReason, wrap kept in Mesh
```

- `WrapMissingVolume` (`MeshRobustRepairWrapVolume`, #3494): a wrap encloses its input, so a point in the input's solid and outside the wrap is lost volume. The share is measured along 24 x 24 lines per axis of the bounding box: the surface cuts a line into pieces (at most 1/8 of the box), and the midpoint of a piece weighs 1 / (sum of 1 / length over the three pieces through it), so thin walls and thick bodies count with their volume. A midpoint counts as solid only where three readings agree: the winding number of the input as given and that of the oriented reference are above 0.6 in size, and at least 16 of 32 rays cross the input an odd number of times (not asked from a winding number of 1.5 on: bodies in one another).
- `WrapTooCoarse` applies to a `Success` or `PointLimitReached` wrap: in lost-part mode (`lostPartInput` set) with at most 64 parts, else only with 2 to 64 parts whose all-triangle diagonal exceeds 13 times the largest part's; it refuses unless `alpha + offset <= 0.05` of the largest part's diagonal. `WrapPartNotKept` uses the per-part solidify guard with `UsedAlpha`.
- `SimplifyWithin` (`SimplifyAlphaWrap`, on): tolerance half the offset, quality at least 0.3, 8 slabs, `keepClearOf` the wrap input, self-intersections checked. Reduce; an unclean result gives null. Certify within the distance; else retry sampled (half the distance; failing slabs only, padded by `max(4 gap, 4 maxDistance)`, else whole); else retry at 0.8 of the maximum deviation (localized slabs first, then whole); else the raw wrap is kept.

**Names**: `MeshRobustRepair.apply_core`, `AlphaWrapFallback`, `MeshAlphaWrap.Compute`, `compute_once`, `setup`, `budget_second_pass`, `MeshRobustRepairSolidifyGuard`, `WrapTooCoarse`, `WrapPartNotKept`, `ThinShellWrap`.

### 6.9 Known failure modes of R6

- **Size depends on alpha in a jumpy way (#3027).** A one-ulp change of alpha at coarsening about 3 changed the raw wrap size 1.4 to 2.2 times (101952, 163739 at 50k); 9 one-ulp cells give 8 distinct sizes (28,064 to 63,570) for 101952 and two states (about 40.2k and 18.5k) for 163739. The wrap is deterministic and its input hash is identical for both alphas. The earlier reading "the first Steiner insertion differs, so the state is wrong from the start" was a probe artefact: the trace saw only the pinch refinement (see 6.4). Cause not understood; the divergence is between setup and the end of the main carving (`cells` 208961 vs 208324 at 101952).
- **Translation dependence (#2965, #2751).** Steiner points are doubles, so near-ties of the refinement depend on absolute coordinates; `CenterInput` (default on) removes this for translates by a lattice multiple. The recheck on master (#2965 comment 7798284929, `CenterInput` on) moved the 2.4x bimodal jump instead of removing it (10 random translations of a 250 m block: 6 in mode A about 28k, 4 in mode B about 68k), and the 1 km pit block dropped from 51.5 s to 32.6 s, still above 20 s. The alpha axis has the same flavour as the translation axis, but no canonical frame exists for a parameter (see the ideas after the table in section 10; none is built).
- **Time (#2226, #2430).** The wrap and its simplification take 9-29 s on 1094-3213 triangle inputs (#2430 issue text, not re-measured here). Alpha-wrap pipelines re-measured 2026-12-17 (#2226 comment 7807933316, run 50058087446): 860049 from 71.9 to 30.9 s, 40118 from 82.4 to 63.2 s, 500097 24.0 s, 222687 and 69261 under 20 s; one run each.
- **Refusals (#3019).** 170991 (32 closed + 731 open parts as counted in #3019, D about 262) ends refused with "scale disparity: a part of the input is lost" at every budget and at alpha factors 1 to 0.25; the only `lost_part` call of the whole `Apply()` is the final check on the 40100-triangle wrap result and it returns lost.
- **Refusals (#3019), 85538.** It is refused by the thin-shell guard from every alpha factor below 2.0 and accepted wraps have a far-area share of at least 0.335 (#3019 comment 7818394989), so that refusal is correct (documented limit). The opt-in retry at alpha x2, then x4 (`WrapLostPartRetry`, PR 3054, default off) passes at x4 for 170991 with a certified Hausdorff of 0.0142 of the diagonal, accepted by the owner 2026-12-18 for the opt-in option.
- A wrap with holes wider than `alpha` lets the ball in; short loops are filled first, long rims are wrapped on both sides.

### 6.10 Decisions and dropped ideas of R6

- Budget: the owner approved the opt-in two-pass D2 and its cost of up to about 10x (#3015, 2026-12-17); the intermediate retry (#3020) was approved by the coordinator; the estimator calibration was dropped because the estimate overshoots 1.35 to 6.85 times with no stable ratio.
- Rounds instead of the serial loop (lever B) for speed; the serial loop stays as the reference.
- `CenterInput` instead of fixing rounding in the Steiner points.
- The angle-quality refinement (`RefineMinAngleDegrees` = 15) is on by default; `AlphaWrapQualityPass`, `AlphaWrapSharpFeatures` and `PullPinchPoints` are the opt-in ones, and the defaults of those are bit-identical to before.
- `PassageWrap` (certified open passages) is a separate class with its own note ([PASSAGE_WRAP.md](PASSAGE_WRAP.md)); not part of the repair ladder.

---

## 7. R7 The final checks

**Contract**: after `apply_core`, `apply_checked_whole_once` runs `lost_part(lostPartInput, Mesh)`; `apply_reported_inner` then puts the walls of filled hollow spaces back (only on success), runs `FirstLost(parts, Mesh)` (only on success), the check for filled hollow spaces, the nesting check and, if asked, the lost-area report. `lost_part` is skipped a second time when `apply_core` already verified it on the same input and result (`ApplyCacheSkippedSecondLostPart`). A failing check turns `Apply()` into false and keeps the result in `Mesh`.

| Check | Where | Rule | `ResultReason` |
|---|---|---|---|
| `lost_part` (winding solids) | `apply_checked_whole_once` (only with `MinVolumeIoU > 0` and a scale disparity), also inside R3 and R4 candidates | a part of the input of at least `MinComponentDiagonal` of the largest component has no covering in the result's solid, judged relative to it | `LostFarPart` (components far apart) |
| `FirstLost(parts)` (separable parts) | `apply_reported_inner` | no result triangle within 0.25 of the part's diagonal of any sampled vertex of the part | `LostFarOpenPart`, `LostFarPart`, `LostSeparatePart` |
| Filled hollow spaces | `apply_reported_inner`, `MeshRobustRepairHollows` | a shell of the input inside its solid that runs against it (winding number at most 1/4 at sampled points it encloses, in the welded, oriented copy or in the input as given) and whose inside the result fills (section 7.1) | `HollowFilled` (`RefuseFilledHollows`, default on) |
| Nesting | `apply_reported_inner` | only if `MinVolumeIoU > 0` and an outward shell lies inside another (`nestedOutward > 0`): the readings differ by more than half | `NestingAmbiguous` |
| Lost area (opt-in) | `MeasureLostArea` | reports, never changes the result | none |

Two different lost-part checks exist and they have different semantics (winding solid versus sampled parts); a diagnostic on one says nothing about the other.

### 7.0 Bodies that the grid loses

`apply_reported_inner`, `MeshRobustRepairLostBodies`; only for results of `Solidify` or `AlphaWrap`, before the hollow spaces are looked at. `FirstLost` joins components whose boxes meet to one part and asks only whether anything of the part is there, so it is silent about a body in the hollow of another one.

1. *Judge.* A body is a closed outward component of the welded, oriented copy; one stored more than once with the same triangles counts once. Up to 200 random points (at least 20, else points just below its surface) that are solid in it and in the input are asked for in the result. More than 5 % missing: damaged.
2. *Group.* Each triangle of the result belongs to the part of the input that is nearest. A component of the result has a part of a body if it holds more than 5 % of that body's area. Damaged bodies and all bodies in the same components go back together, so a sound body that the grid has joined to a damaged one is not lost with it. A group is refused if one of its bodies overlaps another solid, or if its components hold an open part (more than 5 % of the component or of that part).
3. *Put back.* The bodies of a group, each with the walls of the hollow spaces directly in it, replace those components, and with them small pieces that are at least 90 % nearest to bodies that go back. A group that crosses a component that stays, or an earlier group, is left out. The whole mesh must then pass `NotCleanReason` with the self-intersection test: all groups at once, else in halves (at most 8 tries).
4. *Mark.* A body that lacks more than half, also in the mesh with the others put back, and does not fit is counted in `BodiesLost` and sets `Losses.Body`.

No guarantee that every loss is found: only closed components, the 1000 largest, by samples.

### 7.1 Filled hollow spaces

The repair stage turns every closed part outward and the winding fallbacks read a wall with holes by its sign, so a hollow space can be filled in every stage. The check and the repair of it therefore run once, on the final result.

1. *Judge.* Only shells (connected components of the welded, oriented copy) whose box lies in the box of another are looked at, at most 1000. Up to 32 points (at least 8, or no verdict) are taken that the shell encloses and that are solid without it. Points where a winding number is between 1/4 and 3/4 off a whole number of shells do not count. A shell of which more than a fifth lies outside the others is an overlapping part. Random points of the box miss a gap much thinner than its box (a tilted slit): then the points halfway between the two sides of the shell are taken, from up to 64 of its triangles. The points come from a fixed seed per shell, so the verdict is deterministic. A shell that lies on the other components with more than 70 % of its area (the other side can have holes) (within 1e-6 of its diagonal) is the other side of a body stored with two sides, not a hollow space. Nor is a shell that runs outward inside a shell that runs inward: it is a body in that space, also where a body around both has large holes. Nor is a shell whose inside is mostly solid in the file as given (its winding number above 3/4 at more points than those of the space), if the file has another side of its wall: for more than half of its area a triangle at the same place that runs the other way. The weld then kept only the inward one of two sides, joined them, or turned the part. Without another side the wall has some turned triangles in the file: they add up in its winding number (1 at 1/2 of the wall), but the space stays a space.
2. *Put back.* The wall is taken from the input if it is closed and clean; else it is repaired on its own (`MinVolumeIoU` 0.9, no `AlphaWrap`), together with the loose pieces of the input that share an edge with it; this repair puts back the walls in it once more, but the repairs of those put back none, because the pieces can be the whole input again and it would not end. The parts of the result inside the wall are removed; the bodies of the input inside it are added, and so are the walls of hollow spaces in it that the result had kept. A part belongs to the inside only if all its sampled triangle centroids do. If a body inside cannot be closed, the wall is not put back. After each try the new mesh is asked at the points where the components of the input are solid in the space (more than half of the points of each): a try that loses one of them does not count.
   - *What is solid in the space.* Each component is asked for its own winding number, so that doubled bodies, the two sides of one, and bodies that cross do not cancel each other. A point is surely empty only if a wall that runs inward encloses it and every outward component around the point also encloses that wall and does not lie on it. Everything else that an outward component encloses is solid. In doubt nothing is taken away. A component without any surface in the space is no solid in it, whatever its winding number there: holes make that of the body around the space small. The weld can turn a part of a shell the wrong way round, eg one of two boxes that touch: where the reading is -1, that part counts as solid and is asked for by itself.
   - *Its points.* 512 random points, and points halfway from the surface to the next surface behind it, for thin walls. Without another body near, 64 points in the solid are enough. The walls are looked at in parallel, each by itself. Two sides of a body that the weld has joined into one component enclose nothing; then each triangle is taken once, and this one side is oriented by itself.
3. *Accept.* The mesh with all walls is kept if `NotCleanReason` is empty; otherwise in groups, each in halves down to single walls (at most 128 tries in all), and a group is kept only if the mesh stays clean.
   - The walls that meet or cross other surface of the input itself (a dent whose top lies in the plane of the face) are cut out together by an `ExactMeshBoolean` with `SafeRounding`: solid is the result without the walls, plus the bodies in them. The others are added.
   - A wall whose space holds a solid that is no body by itself is cut out with these components as solids, and only if the wall alone would fit: a pillar or a rib that goes through the wall, a body stored twice or with two sides, bodies that cross. Adding the wall would drop them.
   - A wall that only the result crosses, eg the surface of a coarse fallback, is not cut: it would open the space to the outside.
4. *Refuse.* The judge runs again on the final mesh (if step 3 changed it). A space that is still filled sets `HollowFilled`, unless it is nowhere thicker than 1e-5 of the body of the result that fills it (its smallest component that encloses the space; the input can make one body of many small ones that overlap). The thickness is twice the largest depth halfway to the opposite side, at the centre and near the corners of every triangle; volume over area would fail where the lobes of a shell that crosses itself cancel. The check for lost parts leaves the walls of such gaps out too, and counts them: where triangles have their own corners the wall is a part of its own, and the weld of the reading can have joined its two sides.

Guarantee: a kept wall leaves the mesh closed, clean and free of self-intersections, by the same check as every other result. No guarantee: that every hollow space is found. The verdict is sampled, and a wall in many loose pieces has no shell. Two hollow spaces that cross, or one stored twice, have a winding number other than 0 inside and are not seen as empty.

**Definitions.** `lost_part` is `LostComponents` with the largest component as scale: components with a box diagonal of at least `MinComponentDiagonal` (1e-3) of it and positive box volume, the largest 1000 by volume, 32 samples inside each (up to 1024 tries, giving up after 256 without one); lost if at least 8 samples were found and fewer than half are inside the result. `FirstLost` gives `LostFarOpenPart` for an open part, else `LostFarPart` if the parts are far apart, else `LostSeparatePart`, in front of any reason already there. The nesting check uses `min(MinVolumeIoU, 0.5)` as bound, and `MinVolumeIoU` itself if above 1.

**Lost area** (`MeasureLostArea`, if the call succeeded or a result path exists): tolerance = max of the stage term (solidify: 2 cells; wrap: `max(2, 1 + distance)` offsets) and the rounding, plus 64 ulp; 2^19 samples, at most 4 subdivisions (32 for triangles larger than the mean area); a set `LostAreaTolerance` overrides the tolerance; a cancel makes the result false.

**Lost-surface mark** (`MarkLostSurface`, on by default, same condition, after the lost-area report): a second report with the tolerance `LostSurfaceMarkTolerance` (1e-3) times the diagonal of the input's largest part for every path (`MeshRepairMetrics.LargestPartDiagonal`: components grouped where their padded boxes meet; the scene's diagonal grows with the empty space and hid lost walls beside a far part); each lost sample outside the result's solid is sorted by what is behind it (`behind_of`): from the sample along the normal to the next surface of the input, the point half way has a winding number of at least 3/4 where the surface bounds a solid. No such side: `OpenSurface`. The solid is kept, and the surface only moved, if the result is solid behind the sample at half the wall or at the depth by which the stage may move surface (`stage_term`: two grid cells, the wrap's offset), whichever is less (of more than 32,768 such samples every k-th is sorted); else `OuterSurface`. A flag is set above `LostSurfaceMarkShare` (0.01) of the input's area; if only the sum is above, the larger one. Triangles with the same three corners in the result are not sampled. Shares, so independent of the working frame. Measured on web models in #3248.

**Known failure modes**: a part of the input that the grid or ball does not resolve (a blob or a speck replaces it) is caught only by the per-part guards of R5 and R6 or by these checks (#1882, #1930); `MinComponentDiagonal` and the 0.25 coverage are thresholds with no real-data tuning record (unverified).

---

## 8. R2 Cluster split

- `apply_clusters`: if the whole scene fails and the input splits into 2 to 64 clusters (padded boxes, 1e-3 of the diagonals), each cluster is repaired in the scene's working frame and the results are joined. Abort (`ClusterStop`): a cluster fails, overlaps another cluster's box, makes degenerate triangles in the scene, makes an unclean union, or exceeds the work cap.
- `MeshRobustRepairClusters.Split` accepts up to `MaxClusters` = 64 clusters of at most `MeshRobustRepairLostParts.MaxComponents` = 4096 components. 170991 (763 components) is therefore NOT excluded from the cluster path by a component cap; probe run 50188684299 answers why it does not end in clusters: `Split` sees 709 components whose padded boxes form 1 cluster, so it returns null (fewer than 2 clusters) and the whole scene stays one problem with one global alpha (the final `lost_part` runs before `apply_clusters`, so the cluster attempt is only tried after the failure).
- `reset_outputs_keeping_attempt` belongs to the pass-through fallback (R1), not to the clusters.

**Contract.** Takes the scene after the whole-scene attempt failed, with `NoClusterRepair == false`. Gives a joined result of per-cluster repairs, or leaves the whole-scene outcome (`ClusterStop` says why). Padding of the cluster boxes is `1e-3` of the diagonal per box.

**Invariants.** Each cluster instance (`cluster_instance`) is a copy with fresh outputs and runs `apply_reported()`; the union is judged by the same clean check; stops (`ClusterStops`: `ClusterNotRepaired`, `Overlap`, `DegenerateInScene`, `UnionNotClean`, `WorkCap`, `Cancelled`; `None` when none was tried or the union is the result): `MaxClusterWork` = 262144 predicted work before the start, `MaxClusterCountedWork` = 600000 counted units during the clusters (a wrap point cap of what is left / 18 keeps one cluster wrap within it).

```
apply_clusters(scene):
  clusters = Split(scene)                  # 2..64 clusters of padded boxes, from at most 4096 components in all; else null (one problem stays one problem)
  if PredictedWork(clusters) > MaxClusterWork: stop WorkCap
  for each cluster c: r = cluster_instance(c).apply_reported(); abort on failure, box overlap, degenerate scene triangles, or counted work > MaxClusterCountedWork
  union of the results must be clean; else stop
```

---

## 9. R9 Result reporting

`Apply()` returns true only when `ResultReason == ""` and `NotCleanReason` is empty.

For diagnosis: `ResultPath`, `FallbackReason` (why R3 failed), `ExactResolveReason`, `SolidifyReason`, `WrapReason`, `ResultReason`, `RepairVolumeIoU`, `ResultVolumeIoU` (opt-in), `PhaseMilliseconds`, `UsedExactResolve/UsedSolidify/UsedAlphaWrap/UsedInput`, `ClusterCount`, `ClusterStop`.

Further outputs: `ResultPaths` (`None` until a stage produced the result), `MeasureResultVolumeIoU` (switch for `ResultVolumeIoU`), the scale and range refusals (`ScaleNotFinite`, `OutsideRange`, `ScaleDisparity`) and `PassedThroughTriangles`, `ThinComponentsRemoved`, `TopologyChanged`. Reasons of several stages are joined with `"; "` in `ExactResolveReason`. `UsedInput` means that a stage fell back to the input as its source, not that the input is the result.

---

## 10. Open problems seen through this document

| Problem | Phase | What the document says |
|---|---|---|
| #3027 size jumps with alpha | R6 setup, 6.4 carve | the divergence is before the pinch refinement; compare triangulation hashes after setup and after the main carving, with `RoundWindow` 256 and 0, and with the box fixed while alpha changes by one ulp (the box margin depends on alpha) |
| #3019 170991 lost part | R3, R4, R2, R7 | the wrap result loses a part; the wrap is reached because R3 and R4 failed; the cluster path is not excluded by a cap but its padded boxes form 1 cluster (run 50188684299), so the one-global-alpha limit stands; the identity of the lost part is not known |
| #3019 85538 thin shell | R6 guards | refusal is correct by the pre-registered rule; documented limit |
| #2965 translation | R6 `CenterInput` | rechecked (comment 7798284929): jump moved, not removed; 1 km pit 32.6 s |
| #2749 hole fill | R3 | area blow-up solved (oracle bug); the open question is volume loss: look at the 5 remaining losers |
| #2889 needle flips | R3 | gentler flip rule, numbers first |
| #2427, #2429, #2430, #2431, #2359, #2226, #2221 | all | the 20 s rule: each rung has a slow tail; no common cause |

Ideas not built (for #3027): snap alpha to a coarse lattice of a few significant bits so that nearby alphas share one state (the function becomes piecewise constant, the 1.4-2.2x jump between lattice neighbours stays); wrap twice at two alphas and keep the smaller (cost 2x, no guarantee); fix the box margin independently of alpha to test whether the box is the cause (a probe first, not a feature).

## 11. Decisions, parked and dropped ideas across the pipeline

Source: `HANDOVER.md` on the data branch `runs/coordinator` and the issue comments named; each entry is a record of what was decided, not a re-check of the code.

| Item | Phase | Decision |
|---|---|---|
| Patch-wise snap rounding (#2543 draft, #2427 comment 7603552451) | R4 exact | parked by the owner 2026-12-11 (option A); the 4 models still self-intersecting at the rounding stop do not justify it; revisit only on a real corpus case |
| Rounding fast-fail gate (#2427 comment 7597852961) | R4 exact | parked 2026-12-10: the best signal catches 17 of 30 doomed models and saves 1.5-1.9 % of corpus repair time |
| Open-input occupied-space IoU acceptance (#2909) | R7 checks | killed 2026-12-16; probe draft never merged |
| `UseLocalizedReplay` default on (#2504) | R5 solidify, R6 simplify | owner 2026-12-09; made the S3 lever of #2226 (`si_grid` rejection) moot (0 runs on 40118 and 860049), dropped 2026-12-10 |
| `KeepLocalAboveMaxFraction` (#2429) | R5 | kept opt-in |
| `VolumeSampleCells` for open meshes and the `#2454` flip retry of `OrientedCopy` (#2427, #2431) | R0, checks | stopped: both under 10 % of wall time (`RepairApplyCache.GetOrientedCopy` itself is implemented and active) |
| Parallel `apply_clusters` (#2142) | R2 | closed on the owner's decision 2026-12-10: the full repair is 1.4-3.0 s after #2425 |
| Size exception for 90151 (#2874), rounding budget scale 20000 (#2923) | R4 | owner 2026-12-15 and 2026-12-16 |
| `CenterInput` contract "identical up to one ulp after the move back" (#2897, #2905) | R6 wrap | owner 2026-12-17 |
| AlphaWrap equivalent mutant "insert does not mark N" (#2518) | R6 wrap | accepted by the owner 2026-12-10 (0 differences over 2.67M gates on 150 inputs) |
| MeshFix (GPL) and fTetWild (MPL-2.0) as references | evaluation | black box on runners only; never read the code |
| Wrap cap for cluster wraps (59323, PR #2537) | R2, R6 | approved 2026-12-10: stop a cluster wrap past the counted work bound |
| Redundant nested outward shell counts as clean in `NotCleanReason` (#2628) | R3, R7 | owner OK 2026-12-12 |
| Rounding-budget early exit of R4 (#2430 comment 7789021753) | R4 | evaluated, not turned into a PR |
| C4 and C5 levers of #2226 | R6 | dropped: below the 5 % bar |
| Thin-sliver acceptance under `StrictRounding` (#2654) | R4 | bound 1e-5 d, only after the #2145 fallback also fails |
| Clean-return contract across all paths (#2733) | R9 | owner decision; every returned true is clean |
| `RetryOnSelfIntersections` (#2665) | R5 | default on standalone, off in the repair |
| Opt-in wrap retry at coarser alpha (#3019, PR 3054) | R6 | owner 2026-12-18: accept despite Hausdorff 0.0142 above the pre-registered 1e-2; default off |

## Tests, oracles and symptoms

**Tests and oracles.** The result of every path is judged by `MeshRobustRepair.NotCleanReason` (the seven defects) and the volume and part checks of R7; the real-data oracle is `repair-fidelity-thingi.yml` (Thingi10K on runners: clean rate, volume IoU, certified Hausdorff, far-area share). Tests are procedural (`MeshRobust*Tests`), with `Similarity.All()` invariance for every changed operation.

| Symptom | Phase to look at |
|---|---|
| refusal "scale disparity: a part of the input is lost" | R7 `lost_part` after a wrap (R6); cluster split (R2); #3019 |
| refusal "nesting ambiguous" | R0 nesting readings (#2609) |
| clean but far surface in a closed input | R3 needle flips or seam fills (#2889) |
| exact resolve rejected "volume differs" | R4 volume check against the oriented reference |
| size jump when alpha or translation changes by one ulp | R6.4 carving (#3027, #2965) |
| time above 20 s | R5 octree and reduce (#2429), R6 size (#2430, #2226), R4 rounding (#2431) |

**Maintenance.** Names and numbers in this note are as of the head it was written at; when a phase changes, update its section and the symptom table in the same PR. `tools/check_docs.py` checks the identifiers in the `**Names**:` lines.

## 12. References

Portaneri, Rouxel-Labbé, Hemmer, Cohen-Steiner, Alliez, *Alpha Wrapping with an Offset*, SIGGRAPH 2022. Internal: [ALPHA_WRAP_PAPER_NOTES.md](ALPHA_WRAP_PAPER_NOTES.md), [ALPHA_WRAP_ROUNDS.md](ALPHA_WRAP_ROUNDS.md), [ALPHA_WRAP_BUDGET_CORRECTION.md](ALPHA_WRAP_BUDGET_CORRECTION.md), [ALPHA_WRAP_FEATURE_VALIDITY.md](ALPHA_WRAP_FEATURE_VALIDITY.md), [ALPHA_WRAP_MANIFOLD_QUALITY.md](ALPHA_WRAP_MANIFOLD_QUALITY.md), [ALPHA_WRAP_QUALITY.md](ALPHA_WRAP_QUALITY.md), [ROBUST_REPAIR_SCALE_FREE.md](ROBUST_REPAIR_SCALE_FREE.md), [PASSAGE_WRAP.md](PASSAGE_WRAP.md).
