# PartitionRealData

`ExactMeshPartition` on scenes of several real solids that share space ([#3982](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3982)): how often is every region given to the right material, with each wall there once?
Nothing of the data is committed; the models are fetched at run time into a directory outside the repository, and the rows hold ids, sizes, counts, verdicts, relative deviations and times only.

**Scenes.** Random files as they are, five kinds in turn. They come from Thingi10K, or with `--source web` from a committed random list of web models (Objaverse, CC BY and CC0 only, whole glb files). Most web models are no solids, so a web scene draws up to 20 files and takes the first ones that are. `--source cad` takes one STL file of each family of parts in the FreeCAD parts library (CC BY 3.0, fixed commit) and makes no `parts` scenes; the same file under two names is taken once. A file is left out when a note in its folder or one above names another licence, or when its FreeCAD model does (`All rights reserved` too, which is the default of the program); the job log gives the numbers. Each scene runs with `ExactOccupancyMask` and with one of the three other rules.

| Kind | How it is built |
|---|---|
| `overlap` | three files brought to a similar size, turned at random, placed so that their boxes overlap |
| `touch` | two files, not turned; the lowest plane of one lies exactly in the highest plane of the other, plus a box flush below |
| `nested` | a file, a smaller copy of it about a point inside it, and a box around both |
| `parts` | the closed parts of one file as separate solids, where they are in the file |
| `pieces` | a file cut by two planes with `SolidPlaneCut`; the pieces are the inputs, so walls meet within rounding |

A scene is usable when every input is closed, consistently oriented and has a positive volume. A file that is not is skipped, and the partition of it alone should be refused.

**Judge.** `Judge.cs` has its own vectors, box tree, ray casts and exact predicates and no `using g3`. A result is right when all of these hold:

- Each wall has two different materials, no triangle is there twice, no two corners are in one place, and the boundary of each material closes around every edge.
- No two walls meet in more than what they share (exact test), and no wall is without area.
- Each extracted material is closed, has one fan of triangles per corner, and has the same triangles as its walls (only where a material touches itself along an edge may the triangles there be split at the middle of that edge; the pieces must fill their wall).
- Every corner and middle of a wall lies on the surface of an input, within 1.5e-5 diagonals (the documented rounding is 1e-5).
- Along about 6,000 to 10,000 lines per scene the material is the one the rule names from the winding numbers of the inputs. Lines go through the box, the triangles, every small part and the places where inputs cross. A difference may only lie within 1.5e-5 diagonals of an input surface.
- The regions inside an input that does not overlap itself add up to its volume, within 1e-12 of the cubed diagonal (plus 4 ulp times the area of the inputs if thin cells were absorbed); the materials of the second rule are made of the same regions; the volume of each mesh fits the reported interval.
- An input that goes round a region the wrong way (a part that is inside out, a hollow that sticks out; seen along the lines, longer than 1e-6 diagonals) is named in `InsideOutVolumes`. The region itself is in no material. (An input that is named without such a line does not fail: lines can miss small folds.)

**Limits of the judge.** A layer thinner than about 1.5e-5 diagonals can be missing from the walls while the partition still reports its volume: lines, places and the volume of the mesh all allow for the documented rounding. The summary lists every right result whose mesh volume is more than 1e-9 diagonals times its area off the exact one, to be looked at by hand. A region that no line meets is covered by the volumes only. `touch` puts the planes in one place exactly, but the faces there need not overlap; the row counts the pairs of triangles of the two files that meet in more than a common corner or edge (`pairs_first_two`), and the summary the scenes without one. The judge has no time limit of its own: a scene that it cannot finish counts as no answer, with the step it stopped in.

**Checks of the judge.** `canary` runs scenes with known volumes and plants up to eleven faults in each result (a wall triangle missing, turned or stored twice, an extracted mesh with a hole, in another place or with another diagonal, a material lost, swapped or given to a neighbour, a corner or a material moved). `--plant` does the same on real scenes. A triangle thinner than the rounding has no usable place on a line (the weights of its corners are noise); there the nearest edge gives it, and a canary scene with 24 such needles checks that. A place on an edge has no usable line in any direction (triangles without area on straight edges); then a place 1e-8 diagonals beside it is taken. The exact triangle test gave the same answer as the library's on 1.9 million random pairs.

```
dotnet build benchmarks/PartitionRealData/PartitionRealData.csproj -c Release
dotnet benchmarks/PartitionRealData/bin/Release/net10.0/PartitionRealData.dll canary      # exit 1 on a miss
S=benchmarks/PartitionRealData/partition.py
python3 $S plan ~/partition-data cases.jsonl --count 5              # or --source web, --source cad
python3 $S fetch ~/partition-data cases.jsonl
python3 $S run cases.jsonl ~/partition-data rows.jsonl --plant
python3 $S summary rows.jsonl                                       # or a job log with "row| " lines
python3 benchmarks/PartitionRealData/test_partition.py              # plan and summary, no network
```

On GitHub: `partition-thingi.yml` (manual only). `first` skips the scenes that were used to find and fix causes, so a rate comes from files not seen before.
