# Repair: maintainer notes

Traps and dead ends that the code does not show, for [REPAIR_ALGORITHM.md](../../algorithms/REPAIR_ALGORITHM.md). Last checked at commit `f30fc4b1` (2026-12-24). The measurements are older.

## Traps

- **Two lost-part checks** with different meanings: `lost_part` asks the winding solid, `FirstLost` asks for any result triangle near sampled vertices. A finding on one says nothing about the other.
- **Orientation votes** decided by sampling depend on the frame when they are close to a coin flip; use area shares (#2628).
- **Probing the wrap:** the carving rounds insert points in batches, so a trace of `insert_steiner` sees only the pinch and quality refinement. A probe of this kind once gave a wrong cause (#3027).
- **The wrap's box depends on `alpha`**, so every corner of the start triangulation moves when `alpha` changes.
- **Wrap size estimate:** it overshoots the real size 1.35 to 6.85 times with no stable ratio; do not calibrate it (the two-pass budget measures a pilot instead).
- **Far-apart parts** make the global degenerate-area threshold swallow real triangles; several code paths exist only for this.
- **Stored-twice sheets:** the winding number alone takes the gap below a sheet stored twice for a solid.

## Why `KeepExactOnLoss` has so many conditions

- A hollow space whose wall has large holes would be filled. The limit on extra surface hidden inside the solid prevents it: without it 14 of 500 random damaged shapes got worse, with it none (45 of 48 changed ones better).
- Small parts and loops that run backwards need checks of their own, because shares over the whole model do not show them.
- Above 10 % of open space filled, the result is marked (`OpenSpaceFilled`), not refused: refusing would cost two to three better results for each worse one it stops.

## Dead ends and parked ideas

| Idea | Why not |
|---|---|
| Always read a file the second (full) way | lost results that were right (#3248, 4476 models) |
| Patch-wise snap rounding (#2543) | parked: too few models still fail at rounding (#2427) |
| A fast-fail test before rounding | catches 17 of 30 doomed models, saves under 2 % of corpus time (#2427) |
| Exact rounding (`StrictRounding`) as default | refuses results with any rounding defect |
| Judging against the raw input by default | soups cancel their own winding number (#1548, #2429) |
| Parallel repair of clusters (#2142) | closed: the full repair takes seconds after #2425 |
| Speed levers: volume sample cells for open meshes, flip retry of `OrientedCopy` | each under 10 % of the time (#2427, #2431) |
| Snapping `alpha` to a coarse lattice against size jumps | not built; the cause was the carving through narrow gaps, fixed by the guard (#3027, #2965, PR 3274) |
| `WrapTwoPassBudget` by default | costs up to about 10 times as much (#3015) |
| `WrapLostPartRetry` by default | its result is coarse (0.0142 of the diagonal on 170991) |

## Documented limits

- Model 170991 (763 components) loses a part in the wrap: its padded boxes form one cluster, so it gets one global `alpha` (#3019, closed). The opt-in `WrapLostPartRetry` passes it.
- Model 85538 is refused as a thin shell, correctly (#3019).
- An opening between `alpha` and `alpha + offset` from the input still depends on the inserted points (model 77168, 6.4 % size difference, PR 3274).

## Symptom to place

| Symptom | Look at |
|---|---|
| a part of the input is lost | the check after the wrap; the cluster split |
| "nesting ambiguous" | the two readings of nested shells (#2609) |
| surface far from a closed input | needle flips, seam fills (#2889) |
| "volume differs" | the reference the resolve is judged against |
| over 20 s | the grid and the reduction (#2429), the wrap's size (#2430), rounding (#2431) |

## Decisions

- Nested shells follow the nonzero rule: 16 of 17 inward shells in the test set were real hollow spaces (#2609).
- The workflow `repair-fidelity-thingi.yml` is the real-data check behind the "Measured" table.

The earlier reasoning is in [the reflection report](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/5236e5c4bcfe501f87bfd9454726c41b0561fa7f/docs/internal/research/REPAIR_REFLECTION.md), which uses old phase names: R0 reading, R1 pass-through, R2 cluster split, R3 repair, R4 exact resolve, R5 solidify, R6 wrap, R7 final checks, R9 result.
