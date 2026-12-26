# Geodesic distance: notes for maintainers

The paper is [GEODESICS.md](../../algorithms/GEODESICS.md), the arguments are in [GEODESICS_PROOFS.md](GEODESICS_PROOFS.md). Here: what was tried and failed, and traps. Last checked against commit `f30fc4b172`.

## Dead ends

| Tried | Why it failed |
|---|---|
| Exact comparisons of path lengths | It is the sum-of-square-roots problem; expression depth grows with path length. |
| A proven lower bound from the heat method's field | The planned certificate lost 10 to 96 % of the distance (dropped by the owner 2026-11-13). |
| Fast marching as a distance method | Not adopted; obtuse triangles break its ordering. |
| Extra "continuation windows" behind flat vertices (the oracle) | They duplicate ordinary windows (a 5 x 5 plane hit 100,000). Flat vertices start nothing instead ([A.6](GEODESICS_PROOFS.md#a6-a7-2026-11-19-for-review-an-exactly-flat-vertex-needs-neither-emission-nor-continuation-windows)). |
| Pruning rules of Qin et al. in interval form | Gain 0 on flat input and at most 1.8 times on a saddle; not built. |
| Merging two windows that both have a proven-path interval (the oracle) | Upper bounds were up to 8 % loose; merge only if at most one has one. |
| One error number for "too short" and "too long" | Needle triangles inflated it up to the mesh size; two numbers now ([A.15](GEODESICS_PROOFS.md#a15-two-errors-two-bounds-3492)). |
| Adding up all lost bounds in every run | Refused 17 % of runs with narrow triangles; they are counted along chains of vertices after the run. |
| Passing a rejected window's "too long" bound on | Refused about a tenth of the good runs. |
| A constant reserve of 1e-8 in pruning | Up to 11 % more windows; the reserve is 1e-10 of the size plus twice the known loss. |
| Retry of a refused run with short edges merged | Built as draft PR 3383, not merged; `MergeShortEdges` is the manual form. |

## Traps

- The library's cube-grid sphere has reflex edges, so its exact distance can exceed the arc length by about 2e-6: do not use it as a closed-form test shape without that allowance.
- Count the lost bounds before the paths lower the distances, else they are inflated.
- A vertex that drops a window can be wrong by the size of the mesh, not only by the lost bound. Nearly symmetric folded sheets show it; random needle meshes never did. Planting a loss (`PlantedError`) is how to test it.
- A mutant that compares against a raised bound survives a "not smaller" test. Plant a known amount and ask for exactly it.
- A child window's extent must not be taken from the ends of its clip if the crossing function changes branch inside it. This was a wrong lower bound in the oracle (found by exact review).
- Rounding can put the ray to the third corner exactly on the end of an edge. A child lost there gives a straight path away with a small stated error ([A.17](GEODESICS_PROOFS.md#a17-a-window-lost-where-the-split-rounds-onto-the-end-of-the-edge-3424)).
- `NarrowHeight` (1e-9) is a measured threshold, not a proven one.
- Timings taken while builds run on the same machine were more than double.

## Old section numbers

Benchmark notes and reports cite sections of the long design document (last version at commit `f30fc4b172`): 6b the oracle, 6c its width, 6d flat vertices, 6e the public class, 7.1 analytic test cases, A.1 to A.18 now in [GEODESICS_PROOFS.md](GEODESICS_PROOFS.md) with the same numbers.
