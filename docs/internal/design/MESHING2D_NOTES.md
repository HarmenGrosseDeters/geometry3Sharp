# 2D meshing: notes for maintainers

The paper is [MESHING2D_ALGORITHM.md](../../algorithms/MESHING2D_ALGORITHM.md). Here: what was tried and left, and traps. Last checked against commit `f30fc4b172`.

## Dead ends and open points

| Item | State |
|---|---|
| At most 1.25 times the reference's triangles on strongly graded cases | open; 1.4 to 2.0 times ([MESHING2D_GRADING.md](MESHING2D_GRADING.md)) |
| Inserting one point for a union of cavities of several bad triangles | not built |
| Coarsening that retries only changed neighbourhoods across rounds | same results, no gain: smoothing moves about 70 % of the vertices each round |
| Speeding up the choice of the new point | dropped 2026-11-15: it is about 35 % of refinement, spread over many small parts |

## Traps

- **Clean room.** Triangle and Triangle.NET must never be read by whoever writes mesher code. A separate session may compare and report similarities only.
- A vertex within the tolerance of an existing edge must still become a vertex of it, or refinement later splits towards it down to the last bit (found on delaunator's issue43).
- In a cluster of points closer than the tolerance, the order along a segment is not reliable in doubles; splits there can go back and forth.
- In snap rounding, splitting only the critical edge can make the new edge cross another chain. All segments are routed again each round.
- A reference mesher can be the one that is wrong: NetTopologySuite gives wrong in-circle signs at 2^-560 and on near-cocircular input. Judge with the exact oracle.
- Termination proofs do not cover off-centres, shell splits, the snap grid or small input angles. Keep the Steiner limit.
