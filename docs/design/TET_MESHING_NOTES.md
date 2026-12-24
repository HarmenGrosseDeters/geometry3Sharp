# Notes for maintainers of `MeshTetrahedralization`

What the code does not show. The method is in [TET_MESHING.md](TET_MESHING.md). Last checked against commit `0771d22c91` (2026-12-24).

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
| Stopping polishing when the count of bad tets stands still | One model stood still for 40,000 visits and then reached the target. Limits are counts, not time or stall. |
| Improvement without boundary moves or splits | All tets left below 10 degrees touch the surface; needles and wedges on short wrap edges. |
| A target of 15 degrees in refinement and finer tries | 28.5 % more time; use `FinalDihedralDegrees` on the result only. |
| Wrong or false results | Owner 2026-12-22: refused; volume and hole checks on by default. |

## Old section numbers

Reports, benchmark notes and two workflow comments cite sections of the long design document. Its last version is in git before this file was added.

| Section | Was about |
|---|---|
| 10, 12 | Stage 0 result and the fTetWild black-box comparison |
| 14, 15, 16 | Stage 1 refinement, stage 2 improvement, the 10 degree floor |
| 17.5, 17.8 | Go / no-go of the default `alpha` = diagonal / 40, and its 500-model result |
| 17.10, 17.16, 17.17 | Work limits, visit cap, stall stop |
| 17.11, 17.21 | Rescue passes and compound passes |
| 17.12 to 17.14, 17.18 to 17.20 | Size control, local alpha, creases, curvature, target count |
