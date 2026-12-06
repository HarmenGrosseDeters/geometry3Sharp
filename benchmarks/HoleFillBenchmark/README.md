# HoleFillBenchmark

Hole filling quality on procedural holes. The holes are cut from known surfaces (sphere, bumpy sphere, box, remeshed
capped cylinder, terrain; 35 holes, loops of 4 to 95 vertices), so the deviation of a fill from the removed surface is
measured directly. Fillers compared on the same holes:

- `simple`: `SimpleHoleFiller` (fan)
- `minimal`: `MinimalHoleFill` (the default of `MeshAutoRepair`)
- `smoothed`: `SmoothedHoleFill` with `ConstrainToHoleInterior`, `TargetEdgeLength` = mean loop edge (adds vertices)
- `liepa`: `LiepaHoleFill` (Liepa 2003 weight, no new vertices, exact soundness check)
- `liepa+minimal`: `LiepaHoleFill`, `MinimalHoleFill` where it refuses (what `MeshAutoRepair.HoleFillModes.Liepa` does)

Metrics per hole: filled, a fill triangle intersects the mesh (exact `MeshRepairMetrics.SelfIntersectionPairs`), the
largest dihedral angle across the loop (seam) and inside the fill, the smallest triangle angle of the fill, the largest
distance of 7 samples per fill triangle from the original surface (% of the bounding box diagonal), new vertices and the
median time of the reps. The program prints one TSV row per hole and filler (with `LiepaHoleFill.FailureReason` when it
refuses), then the summary table.

```bash
dotnet run --project benchmarks/HoleFillBenchmark -c Release -- 5    # argument: timed reps per hole (default 5)
```

## Result (2026-12-05, branch `agents/liepa-hole-fill`, 2-core VM, .NET 10)

Before this branch there was no `liepa` filler; the other rows are the existing fillers on the same holes (the
"before" of `MeshAutoRepair` is the `minimal` row, its Liepa mode is the `liepa+minimal` row).

| filler | filled | fill intersects mesh | seam dihedral median / max (deg) | inner dihedral median / max (deg) | min angle median (deg) | deviation median / max (% diag) | time median (ms) |
|---|---|---|---|---|---|---|---|
| simple | 35/35 | 2 | 117.6 / 177.7 | 134.1 / 179.5 | 3.4 | 0.89 / 4.49 | 0.01 |
| minimal | 35/35 | 0 | 16.5 / 173.0 | 20.7 / 175.2 | 5.3 | 0.66 / 6.42 | 3.34 |
| smoothed | 35/35 | 0 | 7.6 / 166.3 | 8.5 / 96.8 | 17.4 | 0.39 / 5.37 | 7.42 |
| liepa | 33/35 | 0 | 14.1 / 90.0 | 17.8 / 90.0 | 9.5 | 0.68 / 4.57 | 1.30 |
| liepa+minimal | 35/35 | 0 | 15.9 / 167.7 | 17.9 / 146.0 | 9.4 | 0.81 / 6.42 | 1.40 |

Medians are over the filled holes of each row, so `liepa` (33) and `liepa+minimal` (35) differ in the median deviation.

Reading:

- Against `minimal`, `liepa` removes the folds: the worst seam dihedral goes from 173.0 to 90.0 degrees (90 is the box
  corner itself), the worst inner one from 175.2 to 90.0. The large wins are on the large holes of curved surfaces
  (bumpy sphere r = 0.6: seam 173.0 to 24.5 degrees, deviation 5.3 % to 2.5 % of the diagonal; terrain r = 4.5: seam
  122.5 to 29.4 degrees). It is about 2.5 times faster (1.3 against 3.3 ms median).
- `liepa` refuses 2 of 35: the two r = 0.6 holes of the cylinder that run over the rim between cap and side ("the fill
  intersects the mesh or folds over the loop"). `minimal` fills them with a seam of 166 and 168 degrees.
- `smoothed` adds vertices and is the smoothest and closest to the removed surface (median deviation 0.39 %); a fill
  that uses the loop vertices only cannot follow the curvature inside a large hole. Liepa's refinement and fairing
  (section 4 and 5 of the paper) are not implemented.
- The default of `MeshAutoRepair` stays `Minimal`: this set is procedural; a Thingi10K A/B of the two modes decides.
