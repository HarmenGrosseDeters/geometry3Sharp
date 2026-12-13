# Remesher default `MinTriangleQuality` 0.2 (#2664, 2026-12-12)

Real-data diagnosis on Thingi10K models (GitHub runners, `benchmarks/RealDataModulesThingi`, module `remesh`): the CLI recipe (projection onto the input, creases 30 degrees, smoothing 0.5, 10 passes, target max(mean edge, diagonal / 120)) on clean closed models, 200 models of up to 30000 triangles for the table, 137 models of up to 60000 for the times. "Clean" is `MeshRobustRepair.NotCleanReason` empty; degenerate means a triangle below 1e-12 diagonal squared.

| setting | degenerate triangles | self-intersections | not clean | time per model, median (p90), against the default |
|---|---|---|---|---|
| `MinTriangleQuality` 0 (the old default) | 75 % | 97 % | 97 % | 1 |
| `MinTriangleQuality` 0.2 (the new default) | 0 % | 41 % | 41 % | 1.6x (2.1x) |
| `PreventSelfIntersections` only | 32 % | 0 % | 32 % | 5.5x (9.9x) |
| both (`ApplySafePreset`) | 0.5 % (1 of 200) | 0 % | 0.5 % | 3.4x (5.6x) |

Cause of the degenerate triangles with 0: collapses next to constrained crease or corner vertices (97 % of the operation events), then smoothing and projection moves; the guards for them (`collapse_creates_flat`, `move_degrades`, the projection floor) run only with `MinTriangleQuality > 0` or `PreventNormalFlips`. Refusing only the flat collapses is not enough (64 % of models stay degenerate). Self-intersections start in any stage; only `PreventSelfIntersections` removes them. The residual 0.5 % of the safe preset are splits and flips on edges with both ends on a crease curve.

The self-intersection guard adds about 1.8x on top of the quality guard (summed stage times of 137 models: the extra over the quality-only run is 62 % edge operations, 20 % smoothing, 18 % projection); the filter levers are closed in [REMESHER_PHASE2_MEASURED.md](REMESHER_PHASE2_MEASURED.md).

Prior art (documentation only): the pmp-library remeshing page and the CGAL `isotropic_remeshing` reference state no guarantee against self-intersections or degenerate triangles.

Re-measure after merge: the real-data remesh run (default recipe, expect 0 degenerate) and the quad success rate (`QuadRemesher` keeps 0 explicitly, so no change is expected).

## Second step: the self-intersection guard on by default (#2711, owner 2026-12-13)

Run 49088650331 (master after #2671, 2939 models, the safe preset in the same rows): default 56.7 % clean, safe preset 99.4 %; all 1243 self-intersecting or inside-out default results are introduced by the remesher (the driver skips unclean inputs); the guard cleans 1242 of them. Median time 406 ms to 995 ms (2.5x), p90 3.5x, total 3.1x; models over 10 s: 0 to 41; over 20 s: 14 (0.48 %, longest 41 s). A faster guard does not exist (Verlet-list bound, #2669: 10-30 % at best, killed). Therefore `PreventSelfIntersections` defaults to `true`; the 0.6 % left are degenerate triangles on crease edges (splits and flips with both ends on a curve).
