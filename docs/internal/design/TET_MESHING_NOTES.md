# Notes for maintainers of `MeshTetrahedralization`

What the code does not show. The method is in [TET_MESHING.md](../../algorithms/TET_MESHING.md). Last checked against commit `f30fc4b172` (2026-12-24).

## Traps

| Trap | Why |
|---|---|
| A measure of extra volume alone | Misses missing volume: a finer wrap can enter an open part and leave a shell. |
| Signed volume of parts that cross themselves | Wrong. Use it only for one closed part without crossings. |
| A volume *difference* | Hides lost and added volume when the surface lies on both sides. Add extra and missing volume. |
| A tolerance between two measures | Hid a real error (6.0 % shown as 3.9 %). Ask the exact question instead. |
| Few samples find nothing missing | Not "nothing missing": report NaN and refuse. |
| Triangles of a file that are turned over | Mislead winding-number samples (5.8 % sampled, 0.72 % exact). |
| Judging a result with the library's own measure | Repeats its error. Use an independent judge. |
| Checking against the input after the exact resolve | Resolve drops a part stored inside out that crosses another. Check against the input as given. |
| A far distance | Not always a wrong mesh: a folded sheet inside a solid counts as surface. Look. |
| A finer try without its own limits | Keep the first try's smallest tet size, and limit points and triangles; keep the best try on cancel. |

## Dead ends and decisions

| Tried or decided | Result |
|---|---|
| Stopping on a stall before the target is met | One model stood still for 40,000 visits and then reached it. Only `StallStopPasses` (an option) and, with `SurfaceTolerance`, three idle passes after the target is met stop on a stall. |
| Splitting surface triangles in refinement (built twice) | Midpoint splits cascaded on 6 of 8 shapes; points in the triangles' planes gave 68 % bad tets on a sphere. So the surface is fixed. A surface angle of 25 or 30 gave more bad tets; 15 stays. |
| Keeping the old half-offset bound from the wrap | Two ways were measured; both cost quality (494 to 488 of 500 models at 10 degrees), so the bound was reworded. |
| Faster improver: remember refused boundary moves | They depend on triangles several rings away. |
| Faster improver: a wedge test before splits | Rejects 58 % of attempts, one of which succeeds, so not bit-identical; a perfect rejection test would save at most 31 %. |
| A stall stop by default | Lost tets on every setting. |
| `MaxSurfaceDeviation` with a steeper gradation | Slope 0.25, because at 1 the ball cannot enter a gap; the surface angle step is off there, its short edges cost the 10 degrees. |
| A lower limit on `MaxRadiusEdgeRatio` | None (owner 2026-11-22): where refinement stops ending depends on shape and `alpha`. |
| `CurvatureSizingFactor` with `BoundaryFollowsSize`, curvature of the finer wrap | Tripled the tets at sharp edges; the first wrap's curvature is reused. |
| Improvement with boundary moves but without edge splits | All 361 tets left below 10 degrees touched the surface: the short edges of the wrap's triangles were the lock, not the exact checks. Splitting them in place freed it (17 to 36 of 40 models), and a finer `alpha` did the rest. |
| A target of 15 degrees in refinement and finer tries | 28.5 % more time; use `FinalDihedralDegrees` on the result only. |
| Wrong or false results | Owner 2026-12-22: refused; volume and hole checks on by default. |

## Old section numbers

Reports, benchmark notes, plans and two workflow comments cite sections of the long design document. Its last version is at commit `0771d22c91`.

| Section | Was about |
|---|---|
| 3.3, 4, 10, 10.1, 12, 13 | Slivers, options compared, stage 0 and the fTetWild comparison, sharp features |
| 14, 15, 16 | Stage 1 refinement, stage 2 improvement, the 10 degree floor |
| 17.1 to 17.3, 17.6, 17.9 | Gap table, stages P1 to P5, prior art, output and API |
| 17.5, 17.8 | Go / no-go of the default `alpha` = diagonal / 40, and its 500-model result |
| 17.10, 17.15 to 17.17, 17.22 | Work limits, largest-angle objective, visit cap, stall stop, final angle |
| 17.11, 17.21 | Rescue passes and compound passes |
| 17.12 to 17.14, 17.18 to 17.20 | Size control, local alpha, creases, curvature, target count |

Labels in comments: stages 0 to 2 are wrap cells, refinement and improvement; P1 to P5 the production stages of 17.3; S1-R and S1-F the boundary as the rounded wrap or with recovered creases; T1 to T7 the targets of section 6.
