# Convex decomposition judged by shape (#4466)

`MeshConvexDecomposition` with its defaults and CoACD 1.0.14 (MIT, black box) on small web (Objaverse) models, judged by
`judge.py` from the input mesh and the pieces alone. The rules for "right" and the bar are registered on #4466.

| File | What it does |
|---|---|
| `Program.cs` | reads one model (repairs it first if it is not clean), runs our class with its defaults, writes the pieces |
| `run.py` | runs both tools on `ids.txt` (Objaverse shard and uid per line); the first row is a cube and five planted cases |
| `summary.py` | stops if the cube or a planted fault is judged wrongly, then prints the rates |

Run on GitHub with the workflow `convex-shape.yml` (manual). Models are downloaded at run time and are never committed.

CoACD runs through `ConvexDecompositionBenchmark/run_coacd.py` with preprocessing off (the inputs are clean). The time limit of
120 s counts reading and repair for ours, not for CoACD.

`ab/` compares two library versions on the same repaired meshes (#4710): `ab.py` runs both and CoACD, `ab_summary.py` lists misses and lost models first.
