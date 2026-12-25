# Notes for maintainers of `MeshOffset`

What the code does not show. The method is in [MESH_OFFSET_ALGORITHM.md](MESH_OFFSET_ALGORITHM.md). Last checked against commit `0771d22c91` (2026-12-24).

## Traps

| Trap | Why |
|---|---|
| Testing the offset surface by sample points | Misses narrow crevices; the patch cover replaced it (#2623, PR 3397). |
| A patch on a face of one of two touching parts | Its "offset" lies inside the other part; the side of the input must be tested. |
| A wall of exactly `2 |d|` | It leaves a sheet without volume, which no solid can have. Parts below 0.02 cells are excluded on purpose. |
| A radius bound alone on the rim of a sheet with nearly parallel sides | It splits into 100 million patches. Test the patch corners against one triangle as well, and limit the total, not only each block (#3549). |
| A splitting loop that compares radius plus a fixed error with its stop | It never ends. Compare only the part that splitting reduces. |
| A new limit on the finest cells | Rerun all real cases: a limit of twice the contour lost the largest terrain case, four times did not. |
| Joining a refined part | The seam must lie well inside the refined region, else the mesh does not close. An open part has no volume, so take its orientation from the whole contour. |
| Keeping triangles of the coarse contour far from the origin | They need their own deviation; the maximum plus the way-back rounding loses the certificate. |
| `sqrt` of the squared distance of `FindNearestTriangle` near the surface | Up to 3e-8 too small, which once gave a wrong proof of `Empty`. Use the closest point. |
| Coarse grid cells away from the surface's details (#3201) | 0.73 of the time on ten fresh thin models, not the 0.48 of the cases it was tuned on; with a free surface check still 0.62. The time is in contour and certificate. |
| Testing bit identity of a speed change on one shape | Compare result hashes on several, and `OffsetPointsChecked`: it alone shows a patch left unchecked. |
| Small test lids for the reuse of rounds | They never reach the code that joins onto a joined part, because the damaged area is over half of the surface. |

## Where exactness ends

Exact: the overlap test of the input, the side of a node, the crossing test and the power-of-two scale. Not exact: distances, points on grid edges, cell vertices, node values (stored with 24 bits) and the shift back. The error terms of the band proof (MO-1 to MO-4, CTB-1, CTB-2) are audited by `tools/ErrorBoundAudit/bounds.py`; run it after changing that arithmetic.

## Limits and decisions

- `MaxStoredNodes` is a memory limit: 10 million nodes are about 4 GB. At 25 million, 12 of 21 cases ran out of memory on a runner and only 5 were certified (run 50092614355).
- Both grids are kept: the bit identity of the narrow and the full grid rests on tests that force the narrow one (`ForceSparseForTests`), not on real data. Retiring the full grid needs a real-data comparison first (owner 2026-12-12).

## Dead ends

| Tried | Result |
|---|---|
| A certificate that each cell holds one disc of the level set ([MESH_OFFSET_ENCLOSURE.md](MESH_OFFSET_ENCLOSURE.md)) | Stayed below its stop rule; shelved 2026-11-13. |
| Moving result vertices onto the offset to certify more | Tested and parked ([MESH_OFFSET_CREASE_BAND.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_CREASE_BAND.md), #2623). |
| Weights from the nearest triangle in the cube proof | Needed millions of cubes; the smallest norm of the gradient combination works. |
| Triangle lists instead of the tree in the missing-surface check | Slower, about seven queries per list (#3201). |
| Warm start of that check from the last answer | 5 % only (#3201). |
| Cache for edge points, skipping the first evaluation of a triangle | See [the reflection report](../research/MESH_OFFSET_REFLECTION.md): M0 is input, M1 and M2 grid, M3 contour, M4 band, M5 repair and options, M6 way back. |
| Raising the band tolerance to certify more | Not done: a loosened threshold is the owner's decision. |

## Open (at 2026-12-24)

- Why some triangles just above the tolerance do not move under any refinement is not understood (#2623). A probe of placement rules changed the bound by at most 0.0043 d for a cell margin of 0.001; switching the area floor off changed nothing, so that part is untested (comments 7820579583, 7820616389).
- Speed: the contour stage is the largest avoidable part against OpenVDB; a parallel mesh build has not been tried (#3201).
