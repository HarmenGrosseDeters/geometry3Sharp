# Lignite demo: survey reconciliation by exact Boolean

Issue #2958 holds the pre-registration (hypotheses, kill rule, canaries). Code: `demos/LigniteDesktop/SurveyReconciliation.cs`
(`SurveyReconciliation`, `SurveyPlan`), UI button and MCP tool `reconcile_survey` (`MainWindow.Survey.cs`), benchmark mode
`TerrainDigBenchmark replay|record --survey`.

## What it computes

Each chunk of the exact-dig world is a closed solid column (bottom at the grid's `ZMin`). The plan is built as a second column
from a plan height per sample column (`SurveyPlan`: the nominal floor of every applied strip, an annular sector with vertical
walls, never above the original ground). Two exact differences per chunk give

- over-excavation = plan \ mined: material the plan keeps that the machine took (for example the batter wedge beyond the planned wall),
- under-excavation = mined \ plan: ground still above the plan (reach limit, planned but not yet cut).

Per height band (6 m benches) each result is intersected exactly with a slab. Volumes are summed about a local origin per chunk (a sum
about the world origin is cancellation noise at UTM-like coordinates). The solids share their bottom and side faces and are nearly
coplanar wherever a floor was mined to the planned level, which is the point of the test.

## Checks the code makes on every chunk

- both results must be clean: `MeshRobustRepair.NotCleanReason` empty, or the documented `self-intersections` of a result that touches itself
  (`ExactMeshBoolean.Contacts > 0` and `RoundingClean`; plan and ground meet along lines and points by design);
- the bands add up to the whole;
- the volume identity `V(plan) - V(mined) = over - under` holds to 1e-6 relative: an independent check of the two separate Booleans.

A failed chunk is counted with its height-grid value in the totals (flagged `FellBack`), not in the bands.

## Results (2026-12-16, master 6ca9e1d + this branch)

Replay of `cuts-hambach-6h.csv` (402 planned strips) on the real DGM1 block, chunk 16 m: 209 chunks computed, 203 clean, 6 failed
(4 `self-intersections (rounding not clean)`, 1 `degenerate triangles`, 1 volume identity off by 6e-4 m3); the slowest chunk takes 0.9 s, the
whole reconciliation about 16 s on 4 cores. With the same code on flat procedural ground (8 seeds of random stands, 5 slices of 6 strips
each, batter 0.7-1.5): 2986 chunks, 0 failed. The failures therefore need real relief; the repro is the benchmark command, nothing is
committed.

H2 of the pre-registration (agreement with a 1 m grid reference within 1 %) is not a valid check on the real run: the reference reads the
grid view at the sample points and the plan raster is sampled at the same points, so both miss the wall region between samples where the
exact solids differ (reference under-excavation 22 m3, exact 2434 m3). The identity above replaces it as the independent check; the
single-strip test pins the batter wedge against its closed form (within 3 %).

Survivors of the hand mutants: the `Contacts > 0` guard in `CleanReason` (no input found whose result has self-intersections without contacts) and the
identity check (needs a faulty Boolean to fail it).
