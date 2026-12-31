# How the rotating sweep of `ExactMeshSweptVolume` works

A short paper on the swept volume of a tool that turns while it moves (`Poses`, `Tolerance`). Usage is in [the guide](../guides/booleans-cutting.md#swept-volumes-exactmeshsweptvolume). Ways without rotation keep their own exact construction ([SWEPT_VOLUME.md](../internal/design/SWEPT_VOLUME.md)). The code is `mesh_ops/ExactMeshSweptVolume.Rotation.cs`, `ExactMeshSweptVolume.Motion.cs` and `ExactMeshMinkowskiSum.SurfacePieces.cs`.

## 1. The problem

Given a closed solid `M` (the tool) and a list of poses, find the solid that the tool covers on its way through them. When the tool turns, that solid has curved walls, so no triangle mesh is exactly equal to it. A user who checks a clearance or removes material needs to know on which side the mesh errs, and by how much.

## 2. The idea

Cover the way with convex solids that are slightly too large, and unite them exactly.

- Cut the way into small steps. In one step a point of the tool stays in a triangle whose corners are easy to compute.
- The surface of the tool is a union of convex pieces. The hull of the triangles of a piece's corners covers the way of the whole piece.
- The union of all hulls with the tool at its start covers the sweep. How far a hull reaches beyond the true way has a bound in closed form; the number of steps follows from it.

## 3. What the result is

Let `S` be the true sweep: all points that `M` covers at some time. The result `R` has two properties.

- **It covers the sweep:** every point of `S` lies in `R`, or within `MaxRoundingDrift` of it (section 7 says where that number comes from).
- **It is not much larger:** every point of `R` is within `MaxExcess` of `S`. The hulls alone keep to `Tolerance` times the diagonal of the tool; `MaxExcess` adds the drift.

Between two poses the tool makes one screw motion: it turns about one axis at constant speed and moves along that axis at constant speed. Of the two directions the shorter is taken. Two poses that differ by a half turn have no shorter direction and are refused.

## 4. The steps

```
tool, poses, tolerance
R0 prepare the tool    closed, outward, no overlaps; exact work frame
R1 pieces              the tool's surface as convex pieces, each inside the tool
R2 motions             one screw motion per pair of poses
R3 front pieces        drop the pieces that only move inwards
R4 steps               the smallest number of equal steps whose excess bound keeps the tolerance
R5 hulls               one convex hull per front piece and step, reaching back a little into the step before
R6 union               exact booleans of small groups: blocks of steps first, then along the way with the tool at its start
R7 round and check     clean mesh, drift, and a test that the tool's corners lie in the result
```

## 5. Pieces (R1)

The triangles of the tool are grouped to flat convex patches, and neighbouring patches are joined to larger convex pieces as long as the hull of the piece lies in the tool. The joining is the one of `ExactMeshMinkowskiSum` ([EXACT_MINKOWSKI_SUM.md](../internal/design/EXACT_MINKOWSKI_SUM.md), "Joined convex patches"); every decision is an exact sign.

What matters here: every triangle with an area lies in a piece, and every piece lies in the tool. The joining has a limit on the number of pieces for the Minkowski sum, where it stops early and the sum is refused. A list cut off there lacks surface, and a sweep built from it would lack volume without any sign. The sweep therefore joins without a limit, and counts that no triangle is left out; otherwise it refuses.

## 6. Why the hulls cover the sweep (R2 to R5)

**One point, one step.** Let a point turn about the axis by the angle `2b < 180` degrees in one step and travel by `h` along it, from `P0` to `P1`. Seen along the axis, its way is an arc of radius `r`. The arc lies in the triangle of its ends and the point `Q` where the tangents at the ends meet, at the distance `r / cos b` from the axis. Without travel these three points are enough.

With travel, put two points in place of `Q`: `Q` at half the height, moved by `+d` and `-d` along the axis, `d = (h / 2) (tan b / b - 1)`. Proof: at the fraction `s` in `[-1, 1]` of the step the point has the angle `s b` and the height `s h / 2`. In the triangle it has the weight `w(s) = (cos sb - cos b) cos b / sin² b` at `Q`, and its weights at `P1` and `P0` differ by `sin sb / sin b`. So the ends give the height `(sin sb / sin b) h / 2`, and `Q` has to supply the rest, at most `w(s) d`. For `s` in `[0, 1)` the quotient `(sin sb / sin b - s) / w(s)` grows with `s`: numerator and denominator are both 0 at `s = 1`, and the quotient of their derivatives, `tan b (sin b / b - cos sb) / sin sb`, grows. Its limit at 1 is `tan b / b - 1`. The two points are where the tangents of the helix at the ends end.

**One piece, one step.** The motion is rigid, so at each time a piece is the hull of its moved corners. Each corner lies in the hull of its three or four points, so the whole piece lies in the hull `H` of all of them.

**All of the sweep.** Let `y` lie in the moving tool at some time but not in the tool at its start. Then there is a first time at which `y` lies in the tool, and at that time it lies on the tool's surface, so in a piece, so in a hull. Hence `S` is covered by the tool at its start and all hulls.

**Front pieces are enough.** Let `n` be the outward normal of a triangle and `v` the velocity of the tool at `y`, both at that first time. If `n · v < 0`, the point was in the tool just before, so it was not the first time. So only triangles with `n · v >= 0` somewhere can be met first. In a screw motion the velocity, seen from the tool, does not change with time and is linear over a triangle, so its corners decide once for the whole motion. A piece is left out if all its patches have `n · v <= 0` at all corners. Two sets of points escape this argument: those met first by an edge or a corner, and those met by a face that slides in its own plane. Both have volume zero. The tool is the closure of its inside, so every point of `S` is a limit of points that are covered, and a finite union of closed hulls contains its limits.

## 7. Rounding

Nothing above needs exact positions, but the statement must say what rounding does to it. `MaxRoundingDrift` is the sum of these terms:

| Term | Size |
|---|---|
| the union that makes one solid of a tool that overlaps itself, before the sweep | the rounding and the drift of its repair |
| poses, corners and hull points rounded to a common grid | about 1e-13 of the way's extent |
| front test: a face counts as sliding if it moves outwards by less than 1e-12 of the way | that length |
| each level of the union: positions rounded to doubles, then the repair of defects | the largest drift that the repair reports on that level |
| a thin hollow that the repair fills on a level | the largest distance of a point in it from its walls, if that is more |
| the way back to the caller's coordinates | one last digit of the largest coordinate, and the drift of a second repair if one ran |

The levels add up, because each works on the rounded result of the one before. So the drift is an upper bound, measured in each run: the sum of the worst moves of all unions that follow one another. It is no estimate of the real error, and three things follow.

- It grows with the way. The repair may move a surface by up to 1e-5 of the size of the union, and the union is as long as the way. On the ten small models of section 10, turned near their axis, it is at most 1e-4 of the tool's diagonal. The review of the method measured up to 3e-3 with an axis 300 tool sizes away and 1e-2 at 3,000 and more, as much as the default tolerance; `MaxExcess` then reached 1.9 % of the diagonal at a tolerance of 1 %.
- The real error is far smaller. On those ten models no tested point of the moving tool lay outside by more than 2e-13 of the diagonal, in the review 1.3e-9 on another real tool, and 1.4e-6 on tools made of two nearly equal bodies.
- A clearance must be compared with `MaxExcess`, not with `Tolerance`.

Poses that all have the same rotation, and waypoints, report the same kind of sum for their own unions: the preparation of the tool, the poses rounded to doubles, each union, the merges and the way back.

Growing the hulls by the drift beforehand would hide it, but would turn flat faces that the pieces share into thin steps.

The repair moves surface. It can also remove a closed part. A part with negative volume is a hollow between two hulls; filling it takes nothing away. A solid part that is gone, although the coordinates could describe it, makes the call fail. A wall or gap thinner than twice the drift can close or open.

As a check that shares nothing with the argument above, corners of the tool at the step positions (up to 20,000, evenly chosen) are tested against the finished mesh. If one lies farther outside than the drift, the sweep fails.

## 8. How many steps (R4)

Take a point `p` of the hull `H` of one step. It is a mean of points `c_i`, one in the triangle of each corner `i`, with weights `m_i`. Let `s_i` be the fraction of the way that belongs to `c_i`, and `s` their mean. Compare `p` with the same mean of the corners at the time `s`; that is a point of the moving piece. The difference has three parts.

1. `c_i` against a straight way of corner `i`: the line through its place at mid-step, parallel to its chord and as long. At most `r (1 / cos b - 1) + d`.
2. The straight ways at the different `s_i` against those at `s`. The displacement of a corner is linear in its position, so this part is the sum of `m_i (s_i - s)` times the displacement. The positive weights in it add up to at most 1/4, and so do the negative ones. The result is at most `1/2 sin b L`, with `L` the largest distance between two corners of the piece, seen along the axis. For a piece beside the axis, `L` can be smaller (below).
3. The straight way of the mean point against its true way: at most `r (1 - cos b) + 0.065 r b³`.

So every point of `H` is within

`E = 1/2 sin b L + r (1 / cos b - 1) + r (1 - cos b) + 0.065 r b³ + d`

of the sweep, where `r` is the largest distance of the piece from the axis. The proof holds for the inside of the hull too, so no cavity can hide a larger excess. `E` grows with `b`, so the smallest number of steps is found by bisection.

The first term falls only linearly with the angle. It is real: the hull of a long edge at its two ends is a twisted quad made convex.

**A piece beside the axis.** Part 2 compares at the time `s`, but any time in `[0, 1]` will do. If the error of part 2 points along the way, a slightly earlier or later time takes it away. What remains is the distance from the line along the way. Let every corner be farther from the axis than `L`, seen along the axis. For two corners at the distance `D`, with the part `D_a` along the way of the piece's middle and `D_t` across it, `L` then only needs

`min(D, sqrt(D_t² + q² D_a²) + 2 sin(f / 2) D)`,

where `f` is half the angle under which the piece is seen from the axis (the ways of its points differ in direction by at most that), and `q = g / sqrt(g² + r0²)` with the smallest distance `r0` of the piece from the axis and `g` the travel divided by `2 sin(a / 2)`, `a` the angle of the motion. Without travel `q = 0`. (Seen along the axis, all displacements are the positions turned by a right angle, so "along the way" in the displacements is "away from the axis" in the positions.) The time stays in the motion: the weights of part 2 add up to at most `s (1 - s)`, and with `L <= r0` the shift is at most that, so `s` plus or minus it lies in `[0, 1]`.

**The overlap.** Two hulls of neighbouring steps share the piece at the time between them. After the union with others the two copies of that wall can differ by a last digit, which leaves a gap as thin as paper, and the repair opens it to a crack or a touching corner. So each hull gets one more point: from the middle of the piece at the start of the step, 1/32 of the way back to where it was one step before, but no farther than `o = tolerance / 32`. A point of the larger hull is a mean of this point and a point of `H`; with the middle of the piece in its place it lies in `H` and has moved by at most `o`. So the bound is `E + o`, and the steps are chosen for `E <= tolerance - o`.

**All pieces of a motion take the same number of steps**, the largest that one of them needs. Neighbouring pieces then share their walls bit for bit, and the walls disappear in the union. With a number for each piece the walls would cross at small angles all over the result.

## 9. The order of the union, and time (R6)

The order decides the time, not the number of hulls. United piece by piece over the whole way, the parts of the last levels are thin shells as long as the way, and every union cuts them again: on a tool with 6,248 triangles the last three levels took 32 of 47 s. So eight steps form a block. In a block the hulls are ordered by piece, pieces that are neighbours in space next to each other, and eight at a time are united until one solid is left. Then the blocks and the tool at its start are united in the order of the way. The same tool takes 16 s. Groups of 4 to 32 and blocks of 8 or 16 differ by less than the noise.

Measured on 4 cores (2026-12-31, tolerance 1 %, one run each): eight real tools from Thingi10K with 6,248 to 36,370 triangles, each turned by 90 degrees about an axis through its middle (`mid`), beside it (`off`) and beside it with travel (`screw`).

| Tool | Triangles | Pieces | Hulls | mid / off / screw |
|---|---:|---:|---:|---|
| 159696 | 6,248 | 2,304 | 23,000 to 25,600 | 24.4 / 16.3 / 18.2 s |
| 153961 | 6,628 | 2,579 | 14,200 to 21,100 | 10.3 / 11.4 / 12.7 s |
| 40356 | 7,300 | 1,578 | 22,600 to 34,100 | 19.1 / 12.2 / 18.1 s |
| 1315842 | 10,330 | 2,938 | 19,300 to 25,600 | 22.0 / 13.2 / 15.9 s |
| 100345 | 11,754 | 3,748 | 20,900 to 28,000 | 13.7 / 14.2 / 18.8 s |
| 100507 | 18,708 | 3,642 | 26,900 to 34,300 | 16.5 / 20.7 / 26.2 s |
| 129871 | 36,368 | 13,851 | 85,900 to 110,500 | 65.8 / 80.8 / 114.4 s |
| 129867 | 36,370 | 13,896 | 93,600 to 104,300 | 68.2 / 65.1 / 91.9 s |

All 24 succeed, 14 of them below 20 s. Half of the time of a large sweep is the last two levels, a handful of unions of large solids. What can be reached is estimated from the Manifold library, which is not exact and does not repair its rounding: for the same hulls (`off`) it takes 7.0 s for 40356, 9.5 s for 159696 and 58.0 s for 129867, with the same volume to five digits. So the factor over what is known to be reachable is 1.7, 1.7 and 1.1. A large gain needs fewer or simpler solids, not a faster union. The memory of 129871 stayed at about 1.1 GB.

`Progress` reports the stages `validate`, `surface_pieces`, `steps`, `union` (one step per union) and `finalize`. `Cancellation` is asked in each of them and inside every union.

## 10. What is guaranteed and what is not

**Guaranteed** with `Success` and `SafeRounding`: the two properties of section 3; the result is closed and oriented; it has no crossing triangles unless `Contacts` is above 0; the same input gives the same mesh, in parallel or serial, and for a tool and a way scaled by a power of two the scaled mesh.

**Not guaranteed.**

- That the result nowhere touches itself. The clean-up can leave a corner that touches another part of the surface (`Contacts`). Such a result is still `Success`. It happened in 1 of 30 sweeps of small and 6 of 24 of large real tools.
- That the result is larger by at most `Tolerance`: the rounding comes on top (`MaxExcess`, section 7).
- That a hollow in the sweep that is thinner than the tolerance stays open.
- A running time. In the measurements here tools of 6,000 to 26,000 triangles took 10 to 104 s, and two of 36,000 took 1 to 2 minutes; a more detailed one was refused at the default tolerance. The number of triangles alone does not tell it: mainly the longest convex piece of the surface decides the number of steps (section 8), all pieces take that many, and many small parts add pieces and a larger result.
- A particular number of steps or triangulation.

Measured on ten further real tools that played no part in the development (Thingi10K, chosen at random, 664 to 5,960 triangles), with the same three motions: 30 of 30 succeed, at most 14.7 s. None of 2,000 points per sweep on the moving tool lies outside by more than 2e-13 of its diagonal. The review took ten others (1,004 to 2,484 triangles) with harder motions (two turns, a far axis with travel, 178 degrees): 30 of 30 succeed. The largest excess found is below the bound in all of them. One result touches itself in one corner (62593, `screw`). Of the 24 large sweeps six have one or two such corners.

Nine web models (Objaverse, up to 50,000 faces, drawn at random, 2026-12-31, defaults, the same three motions): seven can be swept in all three, two are refused, and no result is wrong. Two of the seven were swept as they were read. The other five became closed solids by `SolidOps.Repair` first, because a file with openings is no tool (`NotClosed`). They took up to 104 s: a house with rows of thin balusters, 8,940 triangles after the repair, 49,210 hulls (factor 1.5 against Manifold). Of the two refused, one could not be repaired, and one with fine relief (38,234 triangles, 31,795 pieces) needs more hulls than the limit; with `Tolerance` 0.05 two of its motions were tried and succeed, in 160 and 215 s. Nine files show what fails, they give no rate.

## 11. Limits

- Half turns between two poses are refused. A path with curved turning is as good as its poses: between two poses the motion is always the screw motion.
- Half the tolerance takes about twice the hulls. More than 200,000 hulls are refused before the work starts (`BudgetExceeded`).
- A sweep that turns has no exact cycle, so `BuildExactSweepCycle`, `ToExactMesh` and `TrackSegmentGroups` refuse poses that turn; `BatchSegments` has no effect.
- The feature is experimental until its success rate on a random sample of real tools is known.

## Tests

`ExactMeshSweptVolumeRotationTests`: known volumes (a cylinder, a ring, a screw), points on and in the moving tool against the result and points of the result against the motion with a judge that shares no code with the library, the drift of tools made of nearly equal bodies and far from the origin, the written formulas, more than 6,000 pieces, a list of pieces cut short, all similarity frames, reuse, serial against parallel, refusals, progress, and cancelling in every stage.

## Prior art

- J. D. Weld, M. C. Leu, *Geometric representation of swept volumes with application to polyhedral objects*, 1990: the sweep is the solid at its start and the sweep of its surface.
- S. Abrams, P. K. Allen, *Computing swept volumes*, 2000: only surface that moves outwards matters.
- S. A. Ehmann, M. C. Lin, *Accurate and Fast Proximity Queries Between Polyhedra Using Convex Surface Decomposition*, 2001: a surface as convex pieces (used through the Minkowski sum).

Newer methods sample time or space. T. Ju et al., *Lifted Surfacing of Generalized Sweep Volumes*, 2025, and the paper arXiv 2509.09325 work on grids; they are more general, but round sharp edges or depend on resolution, and Ju et al. state that they have no geometric error bound. The hulls here are larger than the sweep on purpose, with a stated bound and sharp edges.

Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `ExactMeshSweptVolume.Poses`, `Tolerance`, `MaxExcess`, `MaxRoundingDrift`, `HullCount`, `Contacts`, `SweepStatus`, `ScrewMotion`, `ConvexSurfacePieces`.
