# Spatial queries against brute force

Compares the query structures (`DMeshAABBTree3`, `PointAABBTree3`, the curve and polygon box trees, the three 2D quadtrees, the hash grids
and `ConvexHull3`) with brute force over all elements on real models, and records the time of both ([#3369](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3369)).
One JSON row per model: per query kind the number of queries, of disagreements, and the mean microseconds of the structure and of the brute force.
The brute force is written for clarity, not speed: the factor says whether a structure pays, not how good it is.

The structure's time is a warm one: after the comparison, its calls of one kind run back to back, once to load the caches and once timed.
A call that follows a brute force over all elements is 3 to 5 times slower, which made the first pilots' times too high
([correction](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3369#issuecomment-7963488606)). On a large model the warm times
are a lower bound for scattered queries, because the second pass repeats the same query paths.

```
dotnet build benchmarks/SpatialQueryBruteForce -c Release
S=benchmarks/SpatialQueryBruteForce/spatial_queries.py
python3 -I $S plan cases.jsonl --count 100            # 100 clean and 100 self-intersecting Thingi10K models and the two canaries
python3 -I $S fetch <dir outside the repository> cases.jsonl
python3 -I $S run cases.jsonl <dir> rows.jsonl --timeout 240
python3 -I $S summary rows.jsonl                      # exit code 1 if a canary is wrong
```

The hull is checked for containment of the input points, hull vertices that are input points and closedness, not against a second hull (a flat or line result is taken as reported);
its time is that of `Compute()`.

Canaries, on a procedural sphere: one must agree on every query kind, one with deliberately damaged brute-force answers must disagree on
every kind. Times are only comparable between runs on the same idle machine.
