# Rules for benchmarks and real-data runs

One page. Each rule comes from a mistake we made; where a workflow can check it, the check is in `tools/dispatch_guard.py` (first step of the `plan` job of 13 measurement workflows, a `guard` job in 27 more) or in the summary script, and the text is only the reason. Measured basis: [perf/WORKFLOW_INVENTORY_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/WORKFLOW_INVENTORY_2026-12.md).

| # | Rule | Mistake behind it | Enforced by |
|---|---|---|---|
| 1 | Question first: write the question, the decision it changes and the stop rule before the run. No decision, no run. | Runs whose result changed nothing. | Guard: input `question` is required (at least 20 characters, or the issue with the preregistration). |
| 2 | Pilot first: about 5 models including a canary (a case with a known result). The full set only if the pilot leaves the question open. | A mitered run of 80 models took 1142 runner minutes (4.3 h wall) to learn what 5 models show. | Guard: more than 8 models or the whole list needs `full_reason`; the defaults are 5 models. Canary: `run_canary` where the workflow has it. |
| 3 | Size by question. "Broken or far too slow" needs a handful. A small rate (a few percent) or a regression needs the full set, and `full_reason` says which. | The pilot cannot settle small rates; the full set is not for "is it broken". | Guard: `full_reason`. |
| 4 | Same inputs when comparing: the comparison refuses runs whose model set, parameters, timeout or commit differ. | #2764: two arms ran with `max_tris` 20000 against a baseline of about 5000; 1 of 80 models matched. | Summary script: `compare` refuses (mitered thread, branch `claude/mitered-bench-runtime`); other workflows: to do, see the inventory. |
| 5 | Record commit, inputs and model ids in the output. | Runs that could not be reproduced or compared. | Plan meta file next to the rows (mitered branch); `lib_sha.txt`. |
| 6 | Stop early: no repeats of a case that already failed in its original form; stop an arm once it has broken its kill rule. | 41.5 % of the case time of run 50709943039 gave no result (300 s timeouts, out of memory). | Opt-in `early_stop` (mitered branch). Kill rule: by hand, in the preregistration. |
| 7 | Estimate runner time before dispatch from measured times; balance shards by measured cost, not triangle count (Spearman 0.41). | Shards of equal triangle count differed 10-fold in time. | Guard prints the estimate (measured seconds per case where known); `cost_csv` (mitered branch). |
| 8 | At most two arms at once; look at the queue first. | 27 runs queued on 2026-12-21; the first job started 15 min after the dispatch. | Guard: refuses with more than 1 other run of the same workflow, or (above a pilot) 5 of all measurement workflows, queued, pending or running and dispatched before this one; `queue_override` names a reason. |
| 9 | Reuse a baseline when the inputs match (same commit, models, parameters) instead of re-running it. | Baseline re-runs on every arm. | By hand: name the baseline run id in `question`; rule 4 checks the match. |
| 10 | After each run, report the time spent without a result (timeouts, out of memory, killed shards) as a share of the runner time. Above 20 %, fix the setup before the next run. | 41.5 % on run 50709943039. | By hand until the summary prints it. The 20 % is a chosen limit, not a measured optimum: the one measured run was at 41.5 %, setup alone is 5 to 15 % of a pilot job (1.5 to 3.5 min of 20). |

A pilot may stop a variant only on a clear failure, never on a narrow difference: cautious early stopping saves time without losing good candidates, aggressive stopping discards them ([arXiv 2405.03389](https://arxiv.org/abs/2405.03389)).

The queue check lets a dispatch through when the GitHub API call fails; the job summary then says "queue not checked".

Dispatch order: pilot (5 models, canary) with `question`; read the result; only then `full_reason` and the full set, once, with the shard count from the estimate. Runs go from master (`ref` set explicitly). A dispatch from a branch uses that branch's workflow file, so a branch that has not merged master runs without the guard.

A new real-data check needs no workflow of its own if it fits `real-data-run.yml`: one benchmark project or test class from a chosen commit, on a seeded sample of elevation windows and Thingi10K meshes, with a canary. What the code has to print is in the header of the workflow.

## Limits written before a run

A limit registered before a run ("at least 2 % of files", "at least 20 % faster") is the **prediction**. It is not changed afterwards, and a miss is always reported first.

- **Never traded.** A silent wrong result is not traded against any gain.
- **Always the owner's decision.** A lost right result goes to the owner with the numbers, for example 12 results clearly better and 1 worse.
- **Everything else is weighed as gain against cost:** how large the gain is and on how many real inputs, what gets worse (time, memory, quality, more refusals, more code and options) and by how much.
- **A narrow miss with a clear gain goes to a decision, not to the end of the work.** The report gives the gain, the cost, the sample size and the smallest next run that would settle it. Then the work goes on or stops for a stated reason.
- A large gain can be worth a cost above a limit (20 % more time for 60 % better results), and a gain too small to matter can be rejected although it meets one.
- A sample that cannot tell the value from the limit (one model more or less flips it) settles nothing: say so.

## How fast should it be? (time against expected time)

20 s is the alarm: a library operation above it gets checked. It is not the target and not a verdict. The verdict is the **factor** = measured time / expected time, and it works in both directions: 5 s is bad if 50 ms is possible, and 60 s is fine if the data is large, the machine small and the method near its limit.

**1. Write the expected time down before optimizing.** It needs a rough range, not a proof (about 30 minutes of work).

- Count the unavoidable work from the **input and output size**, times the measured cost of our own primitives (table below). Do not count our own intermediate pieces, windows or cells: they may be the waste. An icosphere offset went from 924,008 pieces and 21 s to 8,860 pieces and 0.27 s (#2299); its cost per piece had looked normal.
- Use the primitive's cost on this kind of input. Costs from clean shapes can be far too low: the winding number in a stack of thin walls sums thousands of triangles per query.
- Check the growth over three sizes against the theory. Steeper growth is a defect at any time. Use the hard position: tilt the input against the axes (the axis-angle constructor of `Quaterniond` takes degrees). #2230 was closed at 3.4 s with a solid tilted by 0.65 degrees; at 37 degrees it took 20 s.
- If theory gives no usable range, and only then, run a reference tool on the same input and the same machine (table below).

**2. Read a reference correctly.**

- Reference much faster: the gap is ours. Say which part pays for a guarantee the reference does not give (measure it, for example with the check switched off) and which part is avoidable.
- Reference as slow as we are, or failing: the case is probably hard, so it gets a lower priority. That alone does not close it, because both tools can be far from the optimum.

**3. Judge by the factor.** The limits are chosen, not measured; estimates of this kind are good to about a factor of 2 to 3.

| Factor | Meaning | What to do |
|---|---|---|
| up to 3 | near the optimum | Done, also above 20 s: then it is a size exception (owner decision, [README](README.md)), with this estimate as the reason. |
| 3 to 10 | a gap | Name the cause of the rest from a profile. Then fix it or leave it, by importance. |
| above 10 | not done, at 5 s or at 0.5 s | Keep the issue open until a profile explains the rest and it is fixed, or the owner accepts it. |
| unknown | no estimate and no reference | Say "unknown". Never write "fixed" because the time is below 20 s. |

**4. Order the work by factor times use.** A factor of 5 in a default path on normal inputs comes before a factor of 50 in a rare one. Below about 1 s, estimate only what runs often or interactively, and measure warm: the first call in a process adds about 0.1 s of compilation.

**5. Report one line** in the PR or the closing comment: time before and after, expected time and its source, factor, machine (cores, runner or local), input and output size, and what the rest is spent on. Example: "35.6 s; expected 12.4 s (OpenVDB at half our cell, where it comes near our accuracy), factor 3; at our cell it takes 2.3 s but passes only 66 % of the cases, ours 97 %; 4-core runner; median of 207 models at 0.5 % distance; the rest is not explained yet."

### Cost of our own primitives

Local container, 4 cores at 2.3 GHz, .NET 10, master `89780520`, spheres of 42k, 200k and 805k triangles, medians of 3 to 5 warm runs. The queries and the tree build are timed as called; the union uses all cores. Measure again on the machine you compare with.

| Primitive | Cost |
|---|---|
| Pass over all triangles (area) / copy of a `DMesh3` | 0.02 to 0.07 / 0.05 us per triangle |
| `DMeshAABBTree3` build | 0.26 to 0.56 us per triangle |
| Nearest triangle, point near the surface | 1.9 / 2.9 / 6.8 us per query (42k / 200k / 805k) |
| Ray, nearest hit | 1.5 / 2.0 / 3.7 us per query |
| Fast winding number, point in the box / near the surface | 5 to 7 / 12 to 41 us per query |
| The same in a stack of thin walls (Thingi10K 90151, 4,400 to 5,500 triangles summed exactly, #2818) | about 40 to 100 us per query on all 4 cores of a runner |
| `ExactMeshBoolean` union of two overlapping spheres | 5.8 / 2.1 / 1.8 us per input triangle |
| `Delaunay3` insertion (20k / 150k points) | 18 / 8 us per point |
| `ConvexHull3` (2k / 9k / 37k points, all on the hull) | 25 / 16 / 14 us per point (Qhull: 4 to 5) |

### Reference tools per module

GPL and AGPL tools run only as black boxes on GitHub runners; no source is read. "Less" names what the reference does not guarantee.

| Module | Reference (licence) | Where | Less |
|---|---|---|---|
| Exact boolean | Manifold (Apache-2.0); CGAL (GPL), Geogram (BSD) | `thingi-pairs.yml`, `abc-pairs.yml`; `t6-cgal.yml` | Manifold: not exact, closed inputs only |
| `MeshOffset` | OpenVDB (MPL-2.0), libigl (MPL-2.0 core) | `offset-blackbox-compare.yml` | no distance certificate, no intersection-free result |
| `MeshAlphaWrap` | CGAL Alpha_wrap_3 (GPL) | compared 2026-11-12, no workflow | same guarantees |
| Convex decomposition | CoACD (MIT) | `benchmarks/ConvexDecompositionBenchmark` | hulls may overlap or be slightly non-convex |
| Exact geodesics | pygeodesic (MIT) | pip, local | no error bound |
| Remesher | pmp-library (MIT) | `remesh-pmp-reference.yml`, `remesh2-reference.yml` | self-intersections possible |
| Reducer | meshoptimizer (MIT) | `reduce-meshopt-reference.yml` | self-intersections, open results |
| Quad remesher | QuadriFlow, Instant Meshes; QuadWild (GPL) | `quad-reference.yml`, `quad-quadwild.yml` | often not closed or folded |
| Tet meshing | fTetWild (MPL-2.0); TetGen (AGPL) | `tet-compare.yml`, `tet-tetgen-blackbox.yml` | fTetWild moves the surface; TetGen refuses broken input |
| UV atlas | xatlas (MIT) | `uvatlas-compare.yml` | |
| Convex hull, 3D Delaunay | Qhull through scipy | pip, local | not exact |
| Minkowski sum | Manifold (Apache-2.0) | pip `manifold3d` 4, local; not compared yet | not exact |
| Repair as a whole | MeshFix (GPL), fTetWild | `repair-fidelity-thingi.yml` | other goals: compare the time only with the result |
| Preparing a file for print | MeshFix, MeshLab with CGAL's alpha wrap (GPL), PrusaSlicer (AGPL), trimesh (MIT), fTetWild (MPL-2.0) | `printprep-thingi.yml`, mode `compare` | none thickens or scales; the slicer repairs nothing, its layers are judged |

**No reference set up:** `MeshMiteredOffset` (Manifold's union of the face prisms alone gives a lower bound), the solidify step of the repair (OpenVDB covers only the contouring), swept volume, sweep collision, hole fill, ARAP and biharmonic deformation, 2D meshing, terrain operations, medial axis. For these, the estimate or the same case in an easy position (another direction, not rotated) has to do. A new reference tool needs its licence checked first.

Two worked examples: the floor of the exact boolean ([BOOLEAN_ALGORITHM.md](../../algorithms/BOOLEAN_ALGORITHM.md) section 12: each phase against its unavoidable work), and the audit of closed cases ([RUNTIME_FACTOR_AUDIT_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/RUNTIME_FACTOR_AUDIT_2026-12.md)).
