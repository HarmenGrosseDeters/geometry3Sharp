# How `MeshEnvelopeTetrahedralization` works

A short paper on tetrahedra directly inside a closed surface, without an alpha wrap. Usable for closed inputs with the limits measured below. Usage is in [the guide](../guides/tet-and-volume-meshing-reference.md#tets-inside-a-closed-surface-without-a-wrap-meshenvelopetetrahedralization). The code is `mesh_ops/MeshEnvelopeTetrahedralization*.cs` and `mesh_ops/Envelope*.cs`. The default mesher is in [TET_MESHING.md](TET_MESHING.md).

## The problem

`MeshTetrahedralization` used to wrap every input first and fill the wrap (`Method = AlphaWrap`). That works on almost any input, but the wrap costs tets: it follows the input with small triangles everywhere, and the tets behind them are as small. It also closes narrow gaps. The classical route without a wrap keeps every input triangle as it is and fails on dirty input, or makes tets as flat as the thinnest input triangle.

## The idea

Allow the surface to move a little. All that is asked of the border is to stay within a small distance `eps` of the input, the *envelope*. Then slivers at the surface can be cured, and flat regions need few tets. This is the idea of fTetWild (Hu et al. 2020), and the steps follow that paper. This implementation is written from the paper; no code of the program was copied or ported.

## The steps

```
prepare      scale by a power of 2, weld, turn faces that are wound the wrong way,
             simplify within 0.8 eps, halve long edges
background   Delaunay tets of the surface points and a grid
insert       cut every surface triangle into the tets by edge splits
label        inside or outside by the winding number; repair places where the border is no surface
improve      split, collapse, swap, smooth, while the border stays within eps
check        the same limits on volume, parts, holes and distance as the default mesher;
             if one is missed, once more with half of eps
```

**1. Prepare.** `eps` is `Tolerance` (0.001) times the bounding box diagonal. A closed shell that is consistent in the input is never turned. A closed shell whose triangles disagree on their orientation takes the direction of the larger share of its area; if the smaller share is above one third and the shell lies in, contains or crosses another shell, the input is refused with `InputNotSupported` (orient it consistently first, eg with `MeshRepairOrientation`, then check the direction: a solid faces outward, the wall of a hollow space inward). Edges longer than the target length are halved: the planes of long thin triangles side by side cut each other's tets again and again. On one model that alone meant 6.8 million tets instead of 1.3 million.

**2. Insert.** A triangle passes *through* a tet if it cuts its inside. In those tets the edges that cross the triangle's plane are split, the longest first. Each new edge ends on the plane, so no table of subdivisions is needed and the mesh cannot get gaps. Touching is not passing through: counting it as such was why earlier attempts refused triangles, and the inside leaked out there. Where a tet that is flat up to rounding would turn over, the cuts through it move along their edges by less than 0.0005 `eps`.

**3. Label.** Tets clearly off the surface are asked for their winding number and are inside if it is at least 1/2 in size, so a body stored inside out counts as a body and crossing parts as one solid. Slivers at the surface take the side of a neighbour, across the largest face that no input triangle covers first, so a pinhole does not let the inside leak out. Where the border is no surface, eg where parts touch in an edge, a tube of 0.2 `eps` around the place becomes inside.

**4. Improve.** The AMIPS energy of a tet is 3 if it is regular and grows without limit as it gets flat. Passes of splits, collapses, swaps and Newton smoothing lower it, for at most 80 rounds. A step at the border is done only if the new border faces are *certified* within `eps` (`TriangleDeviationBounds`: a bound, not samples) and the border keeps its topology. Tets outside only have to exist.

The steps are those of one thread, whatever the number of threads. Nearly all collapses are refused, so several threads ask about those of a block ahead. They are then taken in order, and an answer is asked again if a step before it changed something at its two points. A vertex moves as soon as its neighbours with smaller numbers have moved.

What depends on the input alone (its exact solid, its thin places) and the exact volumes of step 6 are found beside the rest on other threads. With `MaxThreads = 1` everything runs on the calling thread.

**5. Thin walls.** The envelope is asked from the border to the input. In a wall thinner than about 2 `eps` every point is close to the input, so its rim could move inwards without leaving the envelope. Points on the creases of thin places are therefore attached to border faces, and a step that takes the border away from one is refused.

**6. Check.** Every triangle of the finished border is certified within `eps` once more, also those that no step of the improvement made. The tets are then judged by the code of the default mesher: exact volumes, parts, through holes and hollow spaces (on the exact solid where faces cross), and the distance of the whole surfaces both ways. Added to that are the angles: none below 1 degree and at most 1 % of the tets below 5.

The comparison of parts and hollow spaces leaves out what is smaller than 1 % of the diagonal, parts thinner than 0.01 % and hollow spaces thinner than 0.2 %. A body or a bubble of about the tolerance can therefore disappear, and a slot narrower than the tolerance can close except for a bubble a few tolerances long. Neither is a failure, nor is a small part that is joined to one it touches; `SmallPartsKept` is `false` then, and `Counts` has the numbers for the input and the result (`small_parts_input`, `small_parts`, `small_hollows_input`, `small_hollows`). `RequireSameTopology` of the default mesher counts shells without a smallest size; here it goes by this comparison wherever that finds the same numbers of parts, holes and hollow spaces.

## What is guaranteed and what is not

**Guaranteed with `Success`:** a valid tet mesh with a closed border without crossings, the border nowhere farther than `UsedTolerance` times the diagonal from the input, the angles of step 6, and the limits that are set. The same tets on every run, with any number of threads, and scaled bit for bit with an input scaled by 2^k. No limit depends on the clock.

**Not guaranteed:**

- **The way back.** From the input to the border the distance is measured (`Fidelity.WholeSurfaceDistance`) and refused above `MaxWholeDistance` (2 %), not held within the tolerance.
- **Small parts and hollow spaces**, see step 6: they can come and go, and are only counted.
- **The number of parts and holes where it is not certain.** Where parts of the input touch, or the exact solid cannot be computed, the comparison has no verdict. That counts as a success; `Fidelity.SolidTopology` is then `NotComparable` and `Fidelity.ShapeNote` says why.
- **Sharp edges** can move by the tolerance, too.
- **The same tets for a turned or renumbered input.** The result then is another one within the same limits.
- **A success on every input.** An open surface is refused. A shape limit that is missed twice is refused, with the tets in `Result` and the reason in `Error`.

## Limits

- **Time.** At the median about twice that of the default mesher (whose checks and finer tries are in that time), and about nine times what an estimate from the sizes says. Half of it are the questions whether a step stays within the envelope.
- **Walls near or below 2 `eps`** can lose too much volume and are refused then.
- **Sharp edges of the input.** Tets at an edge of 2 degrees are as flat as that edge. The mesh is refined there in vain, for a minute or more, and refused (`TetsTooFlat`).
- **Walls about as thin as the tolerance.** The tets there have to be as small as the wall is thick. A fin of 0.6 tolerances took 70 s, a disc of 1.2 tolerances 3 minutes and was refused; from about 2 tolerances on such parts take seconds.
- **Gaps narrower than `eps`** that keep tets flat are closed after 20 rounds. If that joins parts or closes a hole, the check refuses the result.
- **Long thin triangles on faces that are nearly, but not exactly, flat.** The simplified surface of such a model has needles about 100 times longer than high. The points of neighbouring ones lie almost in one plane, so the tets between them are very thin, and the plane of every needle cuts them again: up to 3,500 tets for one triangle, 75 to 84 per triangle on two of the slowest models (usual: 7). Nearly all of them are removed again, and that is where the time goes (62 and 162 s on 4 cores, the wrap 7 and 15 s).

  Tried without success: other edge lengths (the number stays the same), swapping the edges towards Delaunay (16 % fewer tets on one, more than 5 million on the other), and a larger distance for "on the plane" (half the tets or fewer, but later steps take longer: 130 and 175 s). Numbers: [issue 2964](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964).

## Measured

The 212 closed inputs among 240 random Thingi10K models that no tet run had used before, drawn and with their bars registered before the run. **Right** means: the method says `Success`, and two checks agree. The first uses the library's exact volumes and counts of parts, the second (inside and outside at 120,000 places) shares nothing with the library. "Wrap" is `MeshTetrahedralization` with `Method = AlphaWrap`, its default until 29 December 2026, here and in the text below; it got the first check only. `SurfaceTolerance` is 0.001 with `FinishSurfaceTolerance`.

| | the class | `SurfaceTolerance` | wrap |
|---|---|---|---|
| Right | 206 (97 %, 94 to 99) | 182 (86 %, 81 to 90) | 171 (81 %, 75 to 85) |
| Says `Success`, a check disagrees | 0 | 13 | 0 |
| Refused | 6 | 17 | 41 |
| Time, median and sum | 10.0 s, 5,122 s | 16.3 s, 4,671 s | 5.3 s, 1,615 s |
| 1st percentile of the angles, median, both right (181) | 19.6 degrees | 10.1 degrees | |
| Tets, median, both right | 5,770 | 12,949 | |

- **More solved models:** 25 are right with the class only, 1 with `SurfaceTolerance` only. Eight of the 25 miss nothing but the angle rule (a tet below 1 degree), which `SurfaceTolerance` does not promise. By the methods' own word it is 13 against 2.
- **The six refusals:** three with tets that are too flat, one volume, one hole or gap, one rim of a thin wall. They take 40 s to 9 minutes, longer than most successes.
- **Small inputs** gain least: in the smallest third the two solve about the same share.
- **What this does not say:** the models are mostly made for 3D printing. CAD parts and web models are below. Nothing is measured for scans yet.

On 275 closed models known before, the class solved 270, `SurfaceTolerance` 248 and the wrap 215. Sources: #2964 (registration 8119734611, run 52130321715).

**As the default of `MeshTetrahedralization`** (176 closed ones among 200 further random Thingi10K models, both checks for each method, #4466, registration 8151096494, run 52399706210):

| | class, the wrap where it refuses | the class alone | wrap |
|---|---|---|---|
| Right | 169 (96 %, 92 to 98) | 166 (94 %, 90 to 97) | 129 (73 %, 66 to 79) |
| Says `Success`, a check disagrees | 2 | 0 | 12 |
| Volumes of the tets and the input differ, median (129 right by both) | 0.17 % | | 2.50 % |
| Time against the wrap, median and sum | 2.0, 3.4 | 1.9, 3.3 | 1 |

- **None is lost:** every model that is right with the wrap is right with the first column. The wrap steps in for ten models and is right on three.
- **Time:** seven models take more than two minutes, 399 s at most; the wrap needs 15 s for that one.
- **Volume:** more than 1 % off on ten of the 169.
- **The built call** on 49 closed models of a further sample, with several cores used better: right on 48, the wrap on 37, none lost; 1.4 times the time of the wrap at the median, 2.7 times in total ([#4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8177553576)).

**CAD parts** (100 closed ones among 133 random files of the FreeCAD parts library, same method, registration 8128954882, run 52209044031): 94 right (95 % interval 88 to 97 %), `SurfaceTolerance` 85, the wrap 75. No wrong success (2 for `SurfaceTolerance`), 0.7 times its time, 1st percentile of the angles 19.2 against 10.0 degrees. The six refusals cross themselves. It is one library of hobby parts, no sample of industrial CAD.

**Web models** (random Objaverse files, same method, two samples of 102 closed ones among 425 and 394 files, registrations 8127436137 and 8137660394, runs 52159696252 and 52215463719): 79 and 80 right, together 78 % (72 to 83 %); `SurfaceTolerance` 70 and 67, together 67 %; the wrap 57 of the first 102. `Success` although a check disagrees: 3 (one of them flush inserts that can be read both ways), `SurfaceTolerance` 11. The time is 1.9 times that of `SurfaceTolerance`. Of the 130 models that cross themselves 88 are right, of the 74 others 71:

- **Causes:** the planes of surfaces inside the solid, and of layers closer than the tolerance that cross each other, cut each other's tets again and again, up to `MaxTets`. Points that rounding put beside the plane of their flat face make tets that are flat up to rounding and cannot be cut.
- **Tried and left out:** a last try from the boundary of the exact solid. On the second sample it lost nothing and solved 4 of 20 refused models that cross themselves; a quarter was the registered bar. Most of the others have a solid whose boundary touches itself in many edges and points, where that start does not help.

The judges, their planted faults, the lists of models and the evaluation are in [benchmarks/TetRealData](../../benchmarks/TetRealData/README.md).

## Prior art

- Y. Hu, T. Schneider, B. Wang, D. Zorin, D. Panozzo, *Fast Tetrahedral Meshing in the Wild*, ACM TOG 39(4), 2020 ([arXiv 1908.03581](https://arxiv.org/abs/1908.03581)): the envelope, incremental insertion, the improvement loop. The program (MPL-2.0) ran as a black box for comparison.

**Where this differs from the paper:** insertion by edge splits only, without a table of subdivisions; border steps certified by a bound instead of samples; a border that keeps its topology; the guard for thin walls; labels by neighbours at the surface; and the check of volume, parts, holes and distance at the end. Further sources are in [docs/sources/meshing-and-repair.md](../sources/meshing-and-repair.md).
