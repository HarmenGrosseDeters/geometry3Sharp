# Repair: maintainer notes

Traps and dead ends that the code does not show, for [REPAIR_ALGORITHM.md](REPAIR_ALGORITHM.md). Last checked at commit `0771d22c` (2026-12-24). The measurements are older.

## Traps

- **Two lost-part checks** with different meanings: `lost_part` asks the winding solid, `FirstLost` asks for any result triangle near sampled vertices. A finding on one says nothing about the other.
- **Orientation votes** decided by sampling depend on the frame when they are close to a coin flip; use area shares (#2628).
- **Probing the wrap:** the carving rounds insert points in batches, so a trace of `insert_steiner` sees only the pinch and quality refinement. A probe of this kind once gave a wrong cause (#3027).
- **The wrap's box depends on `alpha`**, so every corner of the start triangulation moves when `alpha` changes.
- **Wrap size estimate:** it overshoots the real size 1.35 to 6.85 times with no stable ratio; do not calibrate it (the two-pass budget measures a pilot instead).
- **Far-apart parts** make the global degenerate-area threshold swallow real triangles; several code paths exist only for this.
- **Stored-twice sheets:** the winding number alone takes the gap below a sheet stored twice for a solid.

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
| Snapping `alpha` to a coarse lattice against size jumps | the jump between neighbouring values stays (#3027, not built) |

## Open

- Wrap size jumps with `alpha` (#3027) and with translation (#2965): cause not understood.
- Model 170991 (763 components) loses a part in the wrap; its padded boxes form one cluster, so it gets one global `alpha` (#3019). The opt-in `WrapLostPartRetry` passes it.
- Model 85538 is refused as a thin shell; the refusal is correct (#3019).
