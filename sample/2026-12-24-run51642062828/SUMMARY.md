# Tet meshing runner sample, run 51642062828

- geometry3Sharp commit: f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb; `TetMeshBenchmark refine <id>.stl <alpha> 600` per mesh and alpha (G3_TET_WRAP_TIME=0)
- 500 ids of benchmarks/TetMeshBenchmark/compare/thingi-sample-ids.txt; 2 shards (ubuntu-latest, machines.txt); timeout 600 s per mesh and alpha; relative offset 600
- Rule: docs/design/TET_MESHING.md section 17.5 (benchmarks/TetMeshBenchmark/compare/summarize_sample.py)

| alpha (diagonal /) | rows | Success | valid | self-intersecting | every tet >= 10 | worst min dihedral | input to boundary max, median | boundary to input max, median | tets, median | time median / max (s) | failures |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| / 20 | 500 | 491 | 491 | 0 | 479 | 5.78 | 0.034 | 0.0255 | 4099 | 0.666 / 6.96 | CavityInput=9 |
| / 20 | 500 | 491 | 491 | 0 | 479 | 5.78 | 0.034 | 0.0255 | 4099 | 0.666 / 6.96 | CavityInput=9 |

**alpha / 20: no go** (failed: 1, 2)
- criterion 1: every tet >= 10 degrees on 97.56% of 491 Success meshes (need >= 99%); below: 1004825.stl 5.78, 105230.stl 5.79, 267490.stl 7.64, 785454.stl 7.67, 94152.stl 8.00, 83550.stl 8.09, 225954.stl 8.14, 61258.stl 8.42, 789070.stl 8.50, 1041418.stl 9.02, 96454.stl 9.19, 51884.stl 9.62
- criterion 2: input-to-boundary max, median of per-mesh ratios 1.000 over 491 meshes (need <= 0.85)
- criterion 3: median time 0.666 s against 0.666 s at the base, ratio 1.00 (need <= 2.0)

**Chosen by the rule of 17.5: none (stop and report)** (the coarsest candidate that passes; criterion 4 is checked on the subset)
