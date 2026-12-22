# WindingAgreementThingi

`DMeshAABBTree3.FastWindingNumber` against the exact `DMeshAABBTree3.WindingNumber` on real Thingi10K meshes. The winding number decides inside and
outside for `MeshWindingNumberSolidify`, `MeshRobustRepair` and the contouring, so a wrong decision there is silent. Nothing of the data is committed; the
models are fetched from huggingface at run time into a directory outside the repository, and the rows hold ids, sizes, counts and times, never a mesh or a coordinate.

One process is one model and prints one JSON row. Each model gets seeded query points of three classes, each with the exact value and the fast value at beta 1.5
(`MeshWindingNumberSolidify.FastWindingBeta`) and at the tree's default 2.0:

| class | points |
|---|---|
| `uniform` | the bounding box grown by 10 % |
| `near` | surface points (random triangle) moved along the triangle normal by +-1e-5, 1e-4, 1e-3, 1e-2, 5e-2 diagonals |
| `grid` | nodes of the lattice `MeshWindingNumberSolidify` samples (cell = diagonal / 128, origin shifted by an odd fraction of a cell) nearest to surface points |

A point is wrong when `(fast > 0.5) != (exact > 0.5)`. A clear mismatch also has `|exact - 0.5| >= 0.25` (an open or self-intersecting mesh can have an exact value near 0.5,
where either answer is defensible). The rates are binned by the distance of the point to the surface over the bounding box diagonal (by decade). The input sets are the clean
list (`BooleanComparison/thingi-pairs/clean_models.csv`) and the self-intersecting list (`selfint_models.csv`).

```
dotnet build benchmarks/WindingAgreementThingi/WindingAgreementThingi.csproj -c Release
S=benchmarks/WindingAgreementThingi/thingi_winding.py
python3 $S plan cases.jsonl --sets clean,selfint --count 300 --max-tris 100000 --points 600     # --shard I --shards K
python3 $S fetch ~/thingi-data cases.jsonl
python3 $S run cases.jsonl ~/thingi-data rows.jsonl --timeout 240       # also prints every row as "row| {json}"
python3 $S summary rows.jsonl                                           # or a job log with "row| " lines
python3 benchmarks/WindingAgreementThingi/test_thingi_winding.py       # planning and summary, no network
```

On GitHub the workflow `winding-agreement-thingi.yml` (manual only, read-only token, GitHub-hosted) runs the shards, prints every row into the job log and writes the summary to the step summary.

## Results

Run 48769600524 (December 2026), 300 clean and 300 self-intersecting Thingi10K models of at most 100,000 triangles, about 450,000 points per set and beta.

| Set | Distance to the surface / diagonal | Mismatches (beta 1.5 and 2.0) | Clear mismatches |
|---|---|---|---|
| clean | all | 0 | 0 |
| self-intersecting | 1e-5 and more | 0.000 to 0.024 % per class and decade, except 1 point of 349 (0.29 %) | 0 |
| self-intersecting | `near` points below 1e-5 | 0.49 % and 0.47 % | 29 points in 8 models at each beta; worst: exact -0.11, fast 0.89 |

On the clean set the exact number is also much faster on these queries (1.2 s against 60 s for both betas together).
