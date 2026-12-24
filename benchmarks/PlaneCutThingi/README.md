# PlaneCutThingi

Plane cuts of random Thingi10K files as they are in the file, defective ones included ([#3366](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3366)): `MeshPlaneCut` + `FillHoles` and `SolidPlaneCut` on the same planes.
Nothing of the data is committed; the models are fetched at run time into a directory outside the repository, and the rows hold ids, sizes, counts, verdicts and times only.

**Planes.** A tenth of each kind. Ordinary: `random`, `axis`. Difficult: through a vertex (`vertex`, `axisvertex`, `3vertices`), along an `edge`, in a `face`, 1e-15 to 1e-5 diagonals beside a face or vertex (`nearface`, `nearaxis`), and tilted by 1e-3 to 1e-12 against an axis (`tilt`).

**Judge.** Separate from the report of the operation. A half is right when all of these hold:

- It has none of the defects of `MeshRobustRepair.FindDefects`; pairs of triangles that only touch are allowed.
- Its volume is that of the input clipped at the plane, within 1e-6 of the cubed diagonal. The volume is taken from a point in the plane, so the cut face adds nothing.
- 8 points per component (up to the 200 smallest), at 0.05 of its size from its surface, find a lost part that is too small for the volume.
- 64 points, half of them 1e-4 diagonals from the surface, are inside or outside as they should be, by a direct sum of solid angles.
- A point within 1e-9 diagonals of the input's surface (less for tiny parts) is drawn again, because inside or outside has no answer there. A triangle without area has no normal, so a point beside it lies on it. The first run counted 59 right cuts as wrong for this reason.
- For `SolidPlaneCut`, both halves together have the volume of the whole.

For an input with crossing or nested shells the solid is where the winding number is positive (`ExactMeshBoolean.Resolve`). For an input that is no solid (open, badly oriented, inside-out) the only right answer is to refuse.

**Weak point of the judge.** `FindDefects` and `Resolve` are library code. The volume of clean inputs and the points are not.

**Limits of the judge.** It accepts a cut face up to about 3e-6 diagonals off the plane; on 20 files the farthest corner was 4.3e-8 diagonals off. It judges one half of `MeshPlaneCut`, both of `SolidPlaneCut`.

**Result (2026-12-22, commit `3791eab1`, 290 random files not seen before, 20 planes each, `SolidPlaneCut`).**

| Input | Files | Right | Wrong, reported as success | Refused |
|---|---|---|---|---|
| closed, clean | 170 | 3,397 | 0 | 3 |
| closed, with defects | 87 | 1,700 | 0 | 40 |
| closed, but inside-out or inconsistently oriented | 7 | 0 | 0 | 140 |
| open | 26 | 0 | 0 | 520 |

- At most 1.2 % of the 257 usable closed files can have a wrong cut (95 % bound, the file as the unit). 0.8 % of their cuts were refused, 37 of the 43 on two files.
- Eight of ten planes are difficult by choice and files above 100,000 triangles are left out, so this is not the rate of everyday use.
- `MeshPlaneCut` + `FillHoles` on the 170 clean files: 2,962 right, 370 reported as success but not right, 68 refused. 313 of the 370 are `nearaxis` and `tilt` planes. Of 77 such cuts on 7 models, all closed, 61 had only nearly degenerate triangles (60 in the walls, 1 in the cap), 6 touched themselves at a vertex and 10 crossed themselves, 8 of them only by a touch ([#3366](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3366#issuecomment-7975629335)).
- Repeated on 2026-12-24 with the marks (`MeshPlaneCut.CutDefects`) and the faster cut beside a large face: every count per file and plane kind is the same. All 378 wrong halves of the 174 clean files (the 170 and 4 known before) are marked, and no right half is. 2 models have a `SolidPlaneCut` above 2 s, 13 had one before; the times are from different machines ([#3366](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3366#issuecomment-8017571607)).
- Details, the blind counter-check and `MeshPlaneCut` on the same planes: [#3366](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3366#issuecomment-7970812644).

```
dotnet build benchmarks/PlaneCutThingi/PlaneCutThingi.csproj -c Release
dotnet benchmarks/PlaneCutThingi/bin/Release/net10.0/PlaneCutThingi.dll canary      # planted errors and known answers, exit 1 on a miss
S=benchmarks/PlaneCutThingi/plane_cut.py
python3 $S plan ~/plane-data cases.jsonl --count 10 --planes 20
python3 $S fetch ~/plane-data cases.jsonl
python3 $S run cases.jsonl ~/plane-data rows.jsonl
python3 $S summary rows.jsonl                                 # or a job log with "row| " lines
python3 benchmarks/PlaneCutThingi/test_plane_cut.py           # the summary, no network
```

On your own machine, Windows included, one command does all steps (build, canary, models, cuts, summary). The folder must be outside the repository; the same command continues after a break.

```
python benchmarks/PlaneCutThingi/plane_cut.py local C:\g3-planecut-data --count 300
```

`--jobs` sets the models at a time; without it the cores and the free memory decide (two cores and 1.5 GB each, two cores left free). It needs git, Python 3.8 or newer and the .NET 10 SDK. The result file holds the commit, ids, numbers and verdicts: no meshes, paths, user or machine names. Verdicts count; times on a laptop do not.

On GitHub: `plane-cut-thingi.yml` (manual only). The models `SolidPlaneCut` was developed on are left out of the sample.
