# MeshMiteredOffsetThingi

`MeshMiteredOffset` on real closed solids: Outward and Inward at a few distances (fractions of the bounding box diagonal) on a seeded sample of the clean
Thingi10K models (`benchmarks/BooleanComparison/thingi-pairs/clean_models.csv`). Nothing of the data is committed; the models are fetched from
huggingface at run time into a directory outside the repository, and the rows hold ids, sizes, verdicts and times, never a mesh or a coordinate.

One process is one case (model, mode, distance) and prints one JSON row. The verdicts:

| verdict | meaning |
|---|---|
| `ok` | `Success`, closed, finite, `MeshRobustRepair.NotCleanReason(.., checkSelfIntersections: true)` empty, and `MiteredOffsetOracle.CheckSampledContainment` passed |
| `empty` | an Inward inset that consumed the solid (`Compute()` is true, no result); a correct answer, left out of the rates |
| `oracle-fail`, `not-clean` | `Success`, but the result fails the oracle or is not a clean closed solid: a wrong result |
| `refused` | a status other than `Success` / `Empty` (`Failed`, `BudgetExceeded`, ...): the library says no |
| `error`, `load-failed`, `timeout`, `process failed` | breakage of the case itself |

A clean `Success` also has `spike` (#3134): the distance of the farthest result vertex that no face prism, wedge or corner of the offset reaches, in units of the offset distance (0: none). The oracle bounds the distance only, by `sqrt(3) * MiterLimit`, and does not see a spike below that. It does not change the verdict; next to an edge sharper than the miter limit it can be a false alarm.

There is no external reference offset yet; the oracle is the sampled containment and distance check of the library's own tests (`MiteredOffsetOracle`).

```
dotnet build benchmarks/MeshMiteredOffsetThingi/MeshMiteredOffsetThingi.csproj -c Release
S=benchmarks/MeshMiteredOffsetThingi/thingi_offset.py
python3 $S plan cases.jsonl --count 300 --max-tris 20000          # --fractions 0.005,0.02,0.05 --modes Outward,Inward --shard I --shards K
python3 $S fetch ~/thingi-data cases.jsonl
python3 $S run cases.jsonl ~/thingi-data rows.jsonl --timeout 300
python3 $S summary rows.jsonl
python3 benchmarks/MeshMiteredOffsetThingi/test_thingi_offset.py   # planning and summary, no network
```

On GitHub the workflow `mitered-offset-thingi.yml` (manual only, read-only token, GitHub-hosted) runs the shards and writes the summary to the step summary.
