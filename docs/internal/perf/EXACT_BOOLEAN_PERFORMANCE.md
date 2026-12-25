# Exact boolean performance: state and hand-over (October 2026)

This is the hand-over for the performance work on `ExactMeshBoolean` / `ExactMeshArrangement` (with
`ExactTriangulation2`, `ExactPlanarSimplify`, `MeshRoundingRepair` in the boolean path). A new session can continue
from it without the earlier context. Its sources:

- **Status (2026-11-17):** this is the hand-over of October / early November 2026; the state before the work of #223 and
  #248. What came after (Exact Boolean 2.0 and 3.0, the limb kernels, the thread scaling) is in
  [roadmap/exact-boolean.md](../roadmap/exact-boolean.md); the boolean speed work stopped (owner 2026-11-16). The status of
  the candidates of sections 0 and 3 is noted under each heading.
- **PRs:** #181 (rounds 1-3, merged) and #183 (round 4).
- **Measurement chapters:** [benchmarks/BooleanComparison/README.md](../../../benchmarks/BooleanComparison/README.md),
  section "Profile and performance work", with all tables. This document summarizes them and adds what is not
  there.
- **Scripts:** [benchmarks/BooleanComparison/perf/](../../../benchmarks/BooleanComparison/perf/).

## 0. State in November 2026 (after #223 and #248): start here

*Status 2026-11-17: the candidates ranked below are all settled. 1 (a fast exact kernel for the fixed-width planes): superseded,
fixed width does not reach the planes (roadmap "Settled"); the `BigInteger` stages went to generated stack-limb kernels
(P2 #769, `ExactLimbSigns` #772 and #893). 2 (cheaper constructions): merged in #256 (2026-11-01). 3 (the pair search within a
mesh): the self-join is #248; skipping the self-pairs of certified results is EMBER lever 2, parked (owner 2026-11-16).
4: not built. 5 (struct arrays): memory layout done in T2 (#619). 6 (indirect predicates): merged with #246 and its stack.*

The two PRs after this hand-over was written, against the head of #222, measured with `perf/run_classes.sh` (two
alternating rounds, 4 cores, warm) and `perf/exact_hashes.sh` (0 differences in all 263 runs):

| change | `cherchi` | `cgal` | Thingi10K | n-ary | doc |
|---|---|---|---|---|---|
| exact points in fixed width (#223) | −8 % | −8 % | −11 % | −26 % (grid 10 −24.8 %) | [design/FIXED_WIDTH_EXACT_POINTS.md](../design/FIXED_WIDTH_EXACT_POINTS.md) |
| self-join of the box tree (#248) | ±1 % | −9 % | −7 % | noise | [design/PAIR_SEARCH.md](../design/PAIR_SEARCH.md) |

**Where the time is now** (serial, one thread on one core, see "Where the time goes" below; `cgal` / Thingi10K /
`cherchi`):
- pair search 50 / 48 / 39 % before #248, almost all of it within one mesh (`SelfIntersections`);
- all exact work (constructions plus exact predicate stages) 10.4 / 12.9 / 10.9 %, n-ary 41 %;
- the exact stages of the adaptive `Orient3d` (coplanar neighbours in CAD meshes, 90 % with result 0) 7.0 / 6.0 % /
  0 %, about 250 ns each;
- GC 5-11 % serially (13-23 % of the wall time on 4 cores).

**Measured and dropped:**
- precomputed plane terms in `Orient3d` (#248 step B): 0 %. The filter's arithmetic is about 20 ns of the 100-270 ns
  per pair test;
- flat arrays instead of the `InputTriangle` objects in the pair tests (a probe): −4..−9 % of the pair phase, 1-2 %
  of the total;
- chunks on the pinned object heap (#223): no gain;
- generated fixed-shape kernels on the fixed-width points (the predicate-compiler session): no gain.

**Remaining candidates, with measured upper bounds (ranked):**
1. A fast exact kernel "point against triangle plane" for input points (integer grid, the plane in fixed width,
   unrolled for 1-2 limbs), plus an exact shortcut for coplanar neighbours sharing an edge (one `orient2d` in a
   projection instead of `IntersectsBeyondShared`). Bound: 7 / 6 % serially on `cgal` / Thingi10K for the exact
   stages, plus part of `IntersectsBeyondShared` (2.8 s of 32 s on `cgal`); expected 4-6 % on 4 cores. Builds on
   "planes in fixed width" (FIXED_WIDTH_EXACT_POINTS.md, section 12). The general `FixedArith` is too slow for this
   (270 ns on 1-limb values, the same as the adaptive exact stage): it needs a specialized kernel.
2. Cheaper constructions (implicit points built in fixed width, gcd on limbs; the centroid gcd): bound 5-8 % serially
   (the constructions outside the exact stages), n-ary more.
3. The pair search within a mesh as a problem: an option for inputs known to be free of self-intersections (up to
   about 45 % serially, but a weaker guarantee, so an owner decision), caching a mesh's own pairs across booleans
   (exact, helps chained and n-ary booleans), or testing a vertex fan as a whole (research).
4. Orientations reused in a variant of `IntersectsBeyondShared` (#248 step C, not built): at most 1-2 %.
5. Struct arrays / CSR for the per-triangle data (idea 5): 1-2 % on the pair search measured; more on the GC of
   large inputs, not measured.
6. Indirect predicates: they would save part of the 10-13 % exact work on the real-world classes, net estimated 2-6 %;
   up to 40 % on n-ary grids. The compiler session has tested kernels, not wired in.

### SafeRounding on rotated inputs (November 2026)

On rotated (general double) inputs `MeshRoundingRepair` took 72-86 % of a resolve (ROADMAP, shared hotspots). The
upper bound first (profile with `dotnet-trace`, counters in a scratch build), per candidate:

| candidate | measured bound | built |
|---|---|---|
| kernel B (64-bit integer `orient3d`) admitting more exact stages | already 99.9-100 % of them; a 2-limb path would add at most 16,711 calls | no |
| `canonical()`: the vertex list of a position looked up on every call | 4M-930M dictionary lookups, about 20 % of the CPU | yes: the smallest id per position kept per vertex |
| `intersecting_pairs()`: a full search after every pass, also with nothing changed, behind a lock | 8-37 % of the rounding | yes: only the changed triangles searched again; per-triangle slots, no lock |
| work past the evaluation limit (`MaxPairTests`): 16-30M proposals built only to find `SmallestRejectedDrift` | 42327 rotated: 8.5 s of 23.6 s; 1368057: 20 s of 33.5 s | yes: `try_move` computes only the drift of the move (the same value) |
| the budget itself (`MaxPairTests` 20M pair tests, reached after 13-15 s on 5 of 6 cases) | most of what is left | no: a policy question for the owner |

Results bit-identical: the six rotated Thingi10K cases (`BooleanComparison export` of 67709, 42327, 1368057, 102375,
498458, 486343; union, intersection, difference) give the same hashes as master, and so do the 263 runs of the hash
gate (`profile --repeat 1 --safe-rounding` on `cases-cgal.txt`, `cases-thingi.txt`, `cases-cherchi_small.txt`,
`grid:5`, `spheres:20`). `MeshRoundingRepair.CheckOnThisThread` (tests) compares every incremental search with a full
one and every canonical id with the dictionary.

`profile --repeat 1 --safe-rounding` on the six cases (18 runs), 4 cores, one run at a time, sums in seconds:

| build | rounding phase | whole boolean |
|---|---|---|
| master be1a640 | 281.9 | 476.5 |
| + canonical ids | 233.0 (−17 %) | 424.5 (−11 %) |
| + incremental pairs | 208.6 (−26 %) | 389.6 (−18 %) |
| + drift only past the limit | 183.7 (−35 %) | 368.1 (−23 %) |

Largest single gains: 1368057 union rounding 54.6 → 19.0 s, 42327 union 30.6 → 17.1 s. Raw output:
[perf/saferounding_rotated_2026-11-02.jsonl](../../../benchmarks/BooleanComparison/perf/saferounding_rotated_2026-11-02.jsonl).

MeshRepair-400 (`MeshRepairBenchmark`, default repair, 3 meshes at a time, master and the branch one after the other):
all 400 results the same (`after_hash`); repair time 456 s on both (−0.4 %, noise). The robust path rarely reaches
the rotated rounding (42327 takes 1 s there), so the gain is on `ExactMeshBoolean` with general double input.
What is left on the rotated cases is mostly the evaluation budget (the last row of the first table).

### Stop at the evaluation limit (November 2026)

At the effort limit (`MaxEvaluationsPerDefect`, `MaxPairTests`) `improves()` rejects every edit, but the passes went on
proposing edits: 20-26 million moves on 1368057 and 42327 union, about three quarters of their rounding, only to find
`SmallestRejectedDrift` (docs/internal/design/SNAP_ROUNDING_3D.md section 5.5; the shortcut of #327, the last row of the first
table above, made each such move cheap but still made it). Now no edit is proposed after the limit. The meshes are the
same bit for bit; on results that report `EvaluationLimitReached`, `SmallestRejectedDrift` is the smallest over the
edits proposed before the limit (owner 2026-11-12).

`profile --repeat 1 --safe-rounding` on the 11 rotated Thingi10K cases of [SNAP_ROUNDING_3D.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/SNAP_ROUNDING_3D.md) (33 operations), 4 cores,
master 0252998 against the branch, the two builds in turn per case, two rounds, the round with the faster rounding
per operation; raw output [perf/rounding_stop_at_limit_2026-11-12.jsonl](../../../benchmarks/BooleanComparison/perf/rounding_stop_at_limit_2026-11-12.jsonl):

| | master | stop at the limit |
|---|---:|---:|
| rounding, 33 operations | 74.5 s | 50.9 s (−32 %) |
| whole boolean, 33 operations | 283.3 s | 262.7 s (−7 %) |
| 1368057 union, rounding | 17.8 s | 3.9 s |
| 42327 union / intersection / difference, rounding | 9.6 / 3.0 / 3.0 s | 2.8 / 1.7 / 1.8 s |
| 102375 union / intersection / difference, rounding | 4.9 / 2.9 / 3.4 s | 4.6 / 2.6 / 3.0 s |
| result hashes equal | | 33 of 33 |

The 21 operations that do not reach the limit are unchanged within the noise (their rounding differs by under 0.3 s).

### Position search after the passes (November 2026, #755)

What the passes leave is searched for a vertex position that repairs it (docs/internal/design/SAFE_ROUNDING.md section 9). The
search runs only on results that are not rounding clean and have not reached the effort limit, so its cost is bounded
by the limits that exist. The same 33 operations, `profile --repeat 1 --safe-rounding`, 4 cores, master 1f3b6b7
against the branch (36ff5bf), the two builds in turn per case (the order swapped in the second round), two rounds, the
round with the faster rounding per operation; raw output
[perf/rounding_position_search_2026-11-12.jsonl](../../../benchmarks/BooleanComparison/perf/rounding_position_search_2026-11-12.jsonl):

| operations, by their state on master | n | rounding, master | rounding, search | whole boolean, master | search | hashes equal | clean after |
|---|---:|---:|---:|---:|---:|---:|---:|
| rounding clean | 16 | 16.7 s | 16.6 s | 80.3 s | 81.3 s | 16 | 16 |
| not clean, the limit reached (no search) | 12 | 38.3 s | 38.6 s | 163.4 s | 160.3 s | 12 | 0 |
| not clean, below the limit (searched) | 5 | 6.0 s | 7.2 s | 36.0 s | 37.8 s | 0 | 2 |
| all | 33 | 61.0 s | 62.5 s (+2.4 %) | 279.6 s | 279.4 s | 28 | 18 |

- The five searched operations: 1368057 difference and 498458 difference become rounding clean (rounding 0.54 to
  0.62 s and 0.83 to 0.85 s); 498458 union stays unclean (3.29 to 3.48 s); 486343 intersection and difference stay
  unclean and pay the most, 0.61 to 1.21 s and 0.74 to 1.04 s: many defects that no position repairs. None of the
  five reaches the effort limit.
- Before the search remembered the vertices that had failed in a round (found by the review: a corner of several
  intersecting pairs was searched once per pair), 486343 intersection reached the evaluation limit in the search and
  took 1.62 s.
- The hash gate (263 runs, all rounding clean on master) is identical, rounding 4.41 against 4.36 s in the sum.

### SafeRounding's work outside the edits (November 2026, after T1b)

The T1b profile ([EXACT_BOOLEAN_T1B_PROFILE.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/EXACT_BOOLEAN_T1B_PROFILE.md)) found the rounding's edit loop
at 0.5 % of the operation and its serial work outside the edits at 14 % (4 cores). Three bit-identical changes:
`remove_tiny_components` walks the components with its own depth-first search (the order of
`MeshConnectedComponents.FindConnectedT`, so its area and volume sums are the same) with marks instead of hash sets; the
per-triangle scans (anchors, finite and range checks, degenerate triangles, the tree's boxes) run over blocks of 4096
ids in parallel, each block writing its own slots; `atPosition` is sized for the vertices.

The 65 Thingi10K models of the profile (the 56 sampled from the D1 timing set and the 9 slowest roundings; #385
pairing, exported with `BooleanComparison export`), 195 operations, 4 cores, master 79ccaf3 against the branch,
`DOTNET_TieredPGO=0` on both sides (#825: tiered PGO has a random slow mode in the classification), whole sweeps in the
order before, after, after, before, the faster of the two rounds per operation; raw output
[perf/rounding_serial_work_2026-11-13.jsonl](../../../benchmarks/BooleanComparison/perf/rounding_serial_work_2026-11-13.jsonl)
(the probe: `runs/t1b-profile`, `runs/t1b/HashRun`):

| | master | after |
|---|---:|---:|
| rounding, 195 operations | 38.2 s | 32.2 s (−15.7 %) |
| whole boolean, 195 operations | 143.6 s | 136.9 s (−4.7 %) |
| 1150177 union, rounding | 777 ms | 585 ms |
| 375065 union, rounding | 693 ms | 544 ms |
| 519511 union, rounding | 4292 ms | 3527 ms |
| result hashes equal (before / after, both rounds, after on 1 core) | | 195 of 195 |

The edit-heavy operations are unchanged within the noise (119829 union 2109 / 2175 ms: its rounding is the edit loop).
A first run at default settings on master 58644af gave rounding −12.9 % and whole boolean −2.8 %, hashes equal too.

What is left of the serial work: the tree builds (about 5 s of the 24 s rounding at 4 cores on the profile's sample,
partly parallel already), `component_scales` (a union-find) and the `atPosition` dictionary itself.

The thread scaling of the whole boolean on the T6 set (what stays serial, with the tree build as the largest lever and the bounds for 4 and 12 threads):
[BOOLEAN_THREAD_SCALING.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/perf/BOOLEAN_THREAD_SCALING.md).

### Projection filter in SafeRounding's pair test (November 2026, Exact Boolean 2.0 WP3)

On the Thingi10K corpus (#385, harness pairing: B rotated by 20° about (1, 1, 0) and shifted by a quarter of the
extent) rounding is the largest phase of the operations over 5 s (37-44 %), and most of it is pair tests: the first
full exact self-intersection search of the result, then the evaluations of the edits. `MeshRoundingRepair.intersects`
now asks `TriangleTriangleFilter` (#261, exact Orient2d only, no error bound of its own) before
`ExactTriangleIntersection.IntersectsBeyondShared`; the decisions are those of the exact test (checked per pair with
`CheckOnThisThread` in the tests), so the results are bit-identical.

`profile --safe-rounding --repeat 1` per model (all three operations), 4 cores, master ef946d0 against 2baf0f0,
two rounds (master, filter, master, filter), the faster of the two rounds per operation: the 12 models of the closed,
self-intersection free cohort with an operation over 5 s here (36 operations) and 30 random models of that cohort
(seed 20261107, 90 operations). Raw output: [perf/rounding_filter_2026-11-07.jsonl](../../../benchmarks/BooleanComparison/perf/rounding_filter_2026-11-07.jsonl).

| set | operations | hashes different | rounding | whole boolean | median per operation |
|---|---:|---:|---|---|---|
| slow models | 36 | 0 | 100.1 → 84.5 s (−15.6 %) | 259.4 → 242.2 s (−6.6 %) | 0.947 |
| 30 random models | 90 | 0 | 3.30 → 2.76 s (−16.3 %) | 21.3 → 21.0 s (−1.2 %) | 1.000 |

Largest gains on CAD parts with axis-plane faces: 1517923 union rounding 2.69 → 1.15 s, difference 1.80 → 0.60 s.
Operations over 5 s in the slow set: 14 → 12. The #385 spike measured −20..−64 % on the rounding of three selected
cases, Apply only; on the cohort's slow operations the gain is smaller, as most of their pair tests are general
position pairs that the filter leaves to the exact test.

## 1. Current profile

State: master after #181 plus #183. Warm runs: the booleans run in one process after a warm-up, the best of 3
runs is counted per case and operation, and union, intersection and difference each count once. 4 cores.

| class | runs | median / case | total | GC pause | alloc / run |
|---|---|---|---|---|---|
| `cherchi` (13 cases) | 39 | 555 ms | 15.0 s | 17 % | 307 MB |
| `cgal` (50) | 150 | 46 ms | 7.3 s | 5 % | 37 MB |
| Thingi10K (32) | 96 | 76 ms | 6.5 s | 0 % | 53 MB |
| n-ary: grid 5 / grid 10 / spheres 20 (one pass) | 3 | 631 / 5001 / 227 ms | 5.9 s | 32 % | 2.7 GB |

Phases as shares of the total time. A GC pause counts in the phase it falls into. Simplify is part of assembly.

| class | setup | trees | pair search | planes | tri-tri | merge | triangulation | classification | assembly | (simplify) |
|---|---|---|---|---|---|---|---|---|---|---|
| cherchi | 7 % | 8 % | 21 % | 6 % | 6 % | 3 % | 16 % | 13 % | 17 % | 5 % |
| cgal | 5 % | 5 % | 29 % | 2 % | 7 % | 5 % | 12 % | 10 % | 16 % | 5 % |
| thingi | 4 % | 3 % | 30 % | 2 % | 15 % | 8 % | 8 % | 8 % | 14 % | 6 % |
| n-ary | 0 % | 0 % | 2 % | 1 % | 15 % | 19 % | 31 % | 30 % | 1 % | 1 % |

**Filter failures** (exact stages / calls, library built with `-p:G3PredicateStats=true`):

| class | orient2d | orient3d | arr.orient | arr.incircle | arr.along | arr.compare |
|---|---|---|---|---|---|---|
| cgal | 10.3 % | 11.6 % | 11.1 % | 0.17 % | 0.05 % | 4.4 % |
| thingi | 7.0 % | 8.2 % | 10.0 % | 0.01 % | 0 % | 3.6 % |
| cherchi | 0 % | 0 % | 11.9 % | 0 % | 0.04 % | 0 % |
| n-ary | 36 % | 15.5 % | 19 % | 31 % | 9.4 % | 8.8 % |

- On real inputs, 99 % of the `arr.orient` exact stages are triples where one point is constructed on the line
  through the other two (see `claude/collinear-shortcut` below).
- `orient2d` / `orient3d` on `cgal` / Thingi fail where the inputs have exact coplanarities (CAD models).
- In the n-ary grid, `arr.incircle` fails on exactly cocircular grid points.

**Cold runs** (one process per boolean, as `compare.py` runs the tools): `cgal` median 199 ms, Thingi10K 325 ms,
5 small `cherchi` cases 846 ms (before the work: 602 / 917 / 2166 ms). A cold boolean takes about 3 times as long
as a warm one. The difference is the JIT: generic runtime code over the library's value types starts unoptimized.

**Scaling** (after round 2; `perf/scaling.sh`), 1 / 2 / 4 cores:

| inputs | 1 core | 2 cores | 4 cores | speedup 1 -> 4 |
|---|---|---|---|---|
| 5 cherchi cases | 6.1 s | 3.9 s | 2.9 s | 2.08 |
| 12 Thingi10K cases | 6.9 s | 4.6 s | 3.3 s | 2.09 |
| grid 5 | 1.47 s | 1.01 s | 0.73 s | 2.01 |
| bunny 200k + cow 200k | 4.8 s | 3.6 s | 2.8 s | 1.68 |

Merge, parts of the classification and the assembly are serial, and the GC on the large inputs is serial as well.

### How to reproduce

Data: `BDATA` holds `cases/<class>/<case>/{A,B}.off`, one directory per case.

- **Fetching the meshes:** `python3 benchmarks/BooleanComparison/data/fetch.py cgal|cherchi <dir>`. Thingi10K
  comes from `benchmarks/MeshRepairBenchmark/fetch_data.py`.
- **Writing the cases:**
  - `BooleanComparison export <mesh> $BDATA/cases/<class>/<name>` writes the mesh and a rotated, shifted copy.
    This is used for `cgal`, Thingi10K and the single `cherchi` meshes.
  - `BooleanComparison pair <A> <B> $BDATA/cases/cherchi/<A>+<B>` writes the `cherchi` pairs.
- **Case lists:** `perf/cases-*.txt`. A Thingi10K case is the file id.
- **Do not commit the meshes:** they have their own licenses.

```sh
dotnet build benchmarks/BooleanComparison -c Release -o ~/tool_new        # a frozen copy per state
perf/run_classes.sh ~/tool_new out_new          # warm, all classes (about 15 min)
python3 perf/summary.py out_old out_new         # per class: median, total, GC, alloc, phases
perf/exact_hashes.sh ~/tool_new hashes_new.jsonl && python3 perf/hashes.py perf/exact_hashes_reference.jsonl hashes_new.jsonl
perf/scaling.sh ~/tool_new scale_new            # 1 / 2 / 4 cores
perf/cold.sh ~/tool_new cold_new.jsonl cases-cgal.txt
dotnet build benchmarks/BooleanComparison -c Release -p:G3PredicateStats=true -o ~/tool_stats   # filter failures
```

Single cases: `BooleanComparison profile --repeat 5 --ops union,difference <case dir>...`. It prints one JSON line
with `phases_ms`, `phases_alloc_mb`, `gc`, `counts`, `predicates` (stats build) and `hash`.

### Measuring: what we learned

- **Compare only within one session.** The machine's speed drifted by 20-30 % between sessions; the same state
  measured 22.0 s and 15.0 s on `cherchi`.
- **Alternate the tools and run two rounds** (A B A B). The noise is ±5 % on class totals and up to ±10 % on a
  single large case.
- **Never conclude from one case.** The collinear shortcut gave -10..-19 % on fertility + spheres in one
  comparison, but nothing on the class. That comparison had the Int384 spike underneath; see section 2.
- **GC pauses move between phases.** A phase that gets faster can make a later one slower in the table. Look at
  the total and at `gc.pause_ms`.
- **`dotnet-trace` sampled thread time:**
  - Converted to speedscope, it is unreliable when the GC dominates: the threads sit in `PollGC`, and the stacks
    are attributed to the wrong frames.
  - Instead, use:
    - `dotnet-trace collect --profile gc-verbose` with a TraceEvent analyzer for allocation ticks per type and
      frame and the GC events (pause, promoted bytes per generation);
    - `dotnet-gcdump` during a run for the live objects (`report`, sorted by count);
    - direct Stopwatch instrumentation of a phase.
- **Lock contention: use the runtime's contention events, not the sampled stacks.** In the samples,
  `Monitor.Enter_Slowpath` looked like 16 % of the thread time on the n-ary grid. To check it:
  - Run `dotnet-trace collect --providers "Microsoft-Windows-DotNETRuntime:0x4001:5"`, which records the contention
    and GC events.
  - In the TraceEvent analyzer below, sum `ContentionStopTraceData.DurationNs` by the g3 frames of the stack of the
    matching `ContentionStartTraceData`.
  - Waits that average several ms are mostly a lock holder paused by a GC. Only wall-clock A/B runs show what a fix
    gains.
- **Temporary instrumentation must not read environment variables in the hot path.** `GetEnvironmentVariable` per
  call doubled the pair search; read it into a `static readonly` field.
- **Where the time goes: measure serially, once, before a decision** (not a routine step; acceptance stays the
  4-core A/B with `run_classes.sh` and `exact_hashes.sh`).
  - On 4 cores the phase shares mix in how well each phase scales: the pair search is 29 % of `cgal` on 4 cores but
    50 % serially, since it parallelizes better than the rest.
  - For the share of a piece of code, run one thread on one core: `gParallel.SerialOnThisThread = true` around
    `Compute()` (in `Profile.cs` of a probe build), with `taskset -c 0` and `DOTNET_PROCESSOR_COUNT=1`, and time
    the outermost scope only (a `[ThreadStatic]` depth counter: nested calls such as a construction inside an exact
    stage must not count twice).
  - **`taskset` alone is not enough:** the library still starts several threads, which share the core, and a
    stopwatch then counts the time other threads run (the first try gave more exact time than total time).
  - Probes are temporary: build them in a separate worktree into a tool directory of their own, and never commit
    them.
  - Example (November 2026, after #223): the exact work (constructions plus exact predicate stages) is 10-13 % of
    the serial time on `cgal`, Thingi10K and `cherchi`, 41 % on the n-ary cases
    ([design/FIXED_WIDTH_EXACT_POINTS.md](../design/FIXED_WIDTH_EXACT_POINTS.md) and the pair-search design).

The TraceEvent analyzer used:

<details><summary>alloc / GC analyzer (console app, package Microsoft.Diagnostics.Tracing.TraceEvent 3.1.13)</summary>

```csharp
using System; using System.Linq; using System.Collections.Generic;
using Microsoft.Diagnostics.Tracing; using Microsoft.Diagnostics.Tracing.Etlx; using Microsoft.Diagnostics.Tracing.Parsers.Clr;
static class P {
  static void Main(string[] a) {      // P <trace.nettrace>: bytes by type and innermost g3 frame; P <trace> x: GC events
    string etlx = TraceLog.CreateFromEventPipeDataFile(a[0]);
    using var log = new TraceLog(etlx);
    if (a.Length > 1) {
      double start = 0; int gen = 0;
      foreach (var ev in log.Events) {
        if (ev is GCStartTraceData s) { start = s.TimeStampRelativeMSec; gen = s.Depth; }
        else if (ev is GCEndTraceData e) Console.WriteLine($"{start,10:F0} gen{gen} {e.TimeStampRelativeMSec - start,7:F1} ms");
        else if (ev is GCHeapStatsTraceData h) Console.WriteLine($"   promoted g0 {h.TotalPromotedSize0 >> 20} g1 {h.TotalPromotedSize1 >> 20} g2 {h.TotalPromotedSize2 >> 20} MB");
      }
      return;
    }
    var byType = new Dictionary<string, long>(); var byFrame = new Dictionary<string, long>();
    foreach (var ev in log.Events)
      if (ev is GCAllocationTickTraceData d) {
        byType[d.TypeName ?? "?"] = byType.GetValueOrDefault(d.TypeName ?? "?") + d.AllocationAmount64;
        for (var c = ev.CallStack(); c != null; c = c.Caller) {
          string n = c.CodeAddress.FullMethodName;
          if (string.IsNullOrEmpty(n) || !n.Contains("g3.")) continue;
          byFrame[n] = byFrame.GetValueOrDefault(n) + d.AllocationAmount64; break;
        }
      }
    long tot = byType.Values.Sum();
    foreach (var kv in byType.OrderByDescending(k => k.Value).Take(25)) Console.WriteLine($"{100.0 * kv.Value / tot,6:F1}% {kv.Key}");
    foreach (var kv in byFrame.OrderByDescending(k => k.Value).Take(30)) Console.WriteLine($"{100.0 * kv.Value / tot,6:F1}% {kv.Key}");
  }
}
```
</details>

## 2. Everything tried

The gains are the measured gains at the time, from the README tables. All kept changes are bit-identical. Round 1
was measured as a whole; the effects of its single changes were not separated, except where given.

**Round 1** (#181): before -> after, warm, median per case: cherchi 1208 -> 685 ms, cgal 67 -> 56 ms, Thingi
120 -> 106 ms. Cold: 2.3-2.8×.

| change | result | kept |
|---|---|---|
| `AggressiveOptimization` (`core/JitHints.cs`) on the pipeline and on `DMesh3`'s append path; loop bodies as named methods instead of lambdas | most of the cold gain (cold 2.3-2.8× for all of round 1); it does not stop inlining (checked in the disassembly) | yes |
| own stable LSD radix sort (11-bit digits) for the edge groups instead of `Array.Sort(long[], int[])` | the generic sort was 14 % of a cold boolean's main thread | yes |
| merge clusters by hashing the exact canonical point (sorting only for clusters > 64 with a point beyond the double range) | merge 5.8 -> 1.0 s on grid 10, together with the shared constructions | yes |
| shared constructions of coplanar triangles: bucket by the rounded plane approximation, exact proportionality by 2×2 minors, at most 8 per bucket | grid 10: 656k points -> 143k; 13.7 -> 5.7 s | yes |
| exact stages of the arrangement's `Orient` / `InCircle`: the adaptive double path for integer points; `InCircle` as a 3×3 determinant | fewer `BigInteger` operations | yes |
| box tree on arrays, queries without allocation, trees built in parallel; pair search in parallel (`gParallel.ForRange`) | part of round 1 | yes |
| input triangles built in parallel; degenerate test along the largest normal component first | part of round 1 | yes |
| classification in parallel (one `Random` per patch, exact winding numbers) | part of round 1 (scaling 1.55-1.82 -> 1.68-2.09) | yes |
| assembly: arrays instead of dictionaries; CSR incidence in `ExactPlanarSimplify`; `DMesh3.FindEdge` without an iterator; no checks that cannot fail | part of round 1 | yes |
| unboxed id enumeration (`RefCountVector.Indices()`), presized collections, lazy `PlaneData`, reused triangle arrays | with round 1: cherchi 467 -> 322 MB per run | yes |

**Round 2** (#181):

| change | result | kept |
|---|---|---|
| `ReadyToRun` (library precompiled) | same cold times: methods with the JIT hint are not precompiled, and the runtime's generic code over library types is not in the image | no (documented) |
| application setting `TieredCompilation=false` (or `TieredPGO=false`) | cold booleans 1.4-1.9× faster | an application's choice; documented in the README |

**Round 3** (#181):

| change | result | kept |
|---|---|---|
| `InputTriangle` without its own `int[3]` (`Index3i` field), input coordinates in one array of the arrangement | gen0 survivors 103 -> 64 MB; cherchi -8..-10 %, GC 27 -> 22 % | yes |
| closures of `prepare_triangle` / `triangulate` only for touched triangles | allocations -5 % | yes |
| larger chunks of the point lists (on the LOH) | slightly slower (more gen2 collections) | no |

**Round 4** (#183):

| change | result | kept |
|---|---|---|
| exact edge planes only when used (only their approximations are needed on real inputs) | live digit arrays 1.3-1.65M -> 0.6M; cherchi -3..-7 % | yes |
| `ExactPlanarSimplify.group_of`: gcd one component after the other, no division by 1 | simplify -20 % on fertility + spheres | yes |
| `MutationConfigTests` | guards the shard offsets | yes |

**Spikes and tried variants:**

| change | result | kept |
|---|---|---|
| **SIMD filter spike**: `Orient3d` of three points in `Vector256` lanes, same IEEE operations, no FMA. Branch `claude/boolean-simd-spike`, head `b4380c1` | filter ~10 % of samples; pair search -11 %, total ~2 % (noise); a scalar batched version was slower | no |
| **`Int384` spike**: the planes of input triangles in a fixed-width integer, .NET 8+ (`InlineArray`); checked against `BigInteger` on 1M operands. Branch `claude/int256-spike`, head `76863fd` (which also contains the collinear shortcut) | measured without the shortcut: planes phase 285 -> 53 ms on fertility + spheres, allocations -14 %, total about 0 % alone | no |
| **Collinear shortcut**: `Orient` = 0 without exact points when a point is constructed on the line of the other two. Branch `claude/collinear-shortcut`, head `09ca96d`, reviewed, 4/4 mutants killed | 99 % of the exact `Orient` stages on real inputs; GC pause on fertility + spheres -18 %, time 0 % alone. Classes: cherchi ±2 %, cgal -1 %, thingi -2 % | no: below the 10 % bar |
| **`Int384` + collinear shortcut together** (the head of `claude/int256-spike`) | fertility + spheres -5..-7 % (sum of the three operations, two rounds); not measured on the classes | candidate 1 below |
| reused buffers in the tri-tri intersection (pooling); `Span` / `stackalloc` / `ArrayPool` | no gain: short-lived garbage is cheap. The GC cost is the long-lived objects, which pooling does not shorten, and `BigInteger` allocates its digits itself | no |
| `readonly` members on the core structs | nothing to measure: the hot code makes no defensive copies | no |
| `ExactTriangulation2` on flat arrays (twice, also on the triangulation-heavy inputs) | no gain | no |
| **sharded `rationalIndex`** (`AddPoint`; November 2026): the exact points by value, in 64 shards with the hash computed outside the lock, like the implicit points' `keyIndex`. Before, one lock was held while four `BigInteger`s were hashed and compared. The classification adds every piece's centroid through `AddPoint`, in parallel | grid 10: 6164 -> 1159 contentions, 26.5 -> 4.3 s waiting thread time. Wall clock, median of 5 alternating rounds: total 7721 -> 7290 ms (-6 %; -4..-16 % in each round), classification 2495 -> 2253 ms; grid 5: 770 -> 661 ms. Same results | yes (small and simple, though below the 10 % bar) |
| **SafeRounding skips the pairs the exact arrangement decided** (Exact Boolean 2.0 L1, November 2026; docs/internal/design/ROUNDING_EXACT_PAIRS.md): the full self-intersection search does not test pairs of two result triangles whose three vertices are unmoved input points, unchanged since the start | 42 slow and random Thingi10K cohort models × 3 operations, 4 cores, master and L1 alternating, best of 2 (`benchmarks/BooleanComparison/perf/rounding_exact_pairs_2026-11-08.jsonl`): rounding 106.9 -> 83.9 s (-21.5 %), total 293.8 -> 257.9 s (-12.2 %; part of it noise outside the rounding), operations over 5 s 16 -> 10; 1063860 union 7.6 -> 3.7 s, 1063866 union 6.1 -> 3.3 s. 126 of 126 results bit-identical | yes |
| **SafeRounding: the tree of the changed triangles rebuilt after 256 changes, not after every edit** (November 2026): `mark_dirty` dropped it on every edit and the next query rebuilt it from all changed triangles (up to a sixteenth of the mesh), quadratic in the edits; now the triangles changed since the build are scanned linearly (the same result set, checked against a scan under `CheckOnThisThread`) | 42 slow and random Thingi10K cohort models × 3 operations, 4 cores, master and this change alternating, best of 2 (`benchmarks/BooleanComparison/perf/rounding_dirty_tree_2026-11-08.jsonl`): rounding 107.3 -> 65.6 s (-38.9 %), total 294.1 -> 254.8 s (-13.3 %); 119829/119830 union 22.2/22.6 -> 4.2/4.4 s (13000 contractions of input slivers), their differences 4.8 -> 1.8 s; elsewhere unchanged (median rounding ratio 1.01). 126 of 126 results bit-identical. Operations over 5 s 14 -> 15: noise at the 5 s line (a build ran during one round of this branch) | yes |
| **Box tree in Morton order** (`TriangleBoxTree`, November 2026): above 4096 boxes, the boxes sorted once along a Morton curve of their centres (codes over the centres' extent; ranks only where fewer than n/4 codes differ) and every range split at the highest differing bit (Karras 2012; each side at least an eighth), instead of a median split on the longest axis per node (kept below 4096 boxes) | cohort A/B B2-FINAL-1 (126 Thingi10K operations, 4 cores, best of 2, all results identical to master; `runs/boolean2-combined` 89f2943, `runs/boolean2-final/results`), #409 alone -> #409 + this: total 296.8 -> 265.2 s (-10.6 %), SafeRounding 80.5 -> 56.4 s (-30 %), arrangement pairs 48.2 -> 41.0 s (-15 %), operations over 5 s 17 -> 13; 1063860 union 9.4 -> 4.8 s, 1063866 union 7.9 -> 4.0 s. Earlier probe (the first variant, index midpoints) on master + #409, 5 slow models × 3 operations (env-switched, on master + #409, without #406), 5 slow cohort models × 3 operations, 4 cores, best of 2, all hashes identical (`benchmarks/BooleanComparison/perf/box_tree_order_2026-11-08.jsonl`): arrangement pairs median/leaf 8 24.1 s, Morton/leaf 1 22.3, Morton/leaf 8 21.2, Hilbert/leaf 8 21.0 s; SafeRounding 37.6 / 27.8 / 25.7 / 26.1 s; 1063860 union 8.2 -> 4.2 s, difference 5.2 -> 2.4 s. Morton and Hilbert equal within noise (Morton kept: simpler); leaf 8 better than 1 | yes |
| **`ExactPlanarSimplify`: edge-key sets with `EdgeKeyComparer`** (November 2026): its two flip-queue sets of edge keys used the default hash of `long`, the xor of the two point ids, which takes few values for nearby ids, so the sets degraded towards lists; every other edge-key set of the boolean already had the comparer | master 88685b0b, 6 slow cohort models × 3 operations, 4 cores, best of 2, all results identical (`benchmarks/BooleanComparison/perf/simplify_edge_hash_2026-11-08.jsonl`): simplify 14.7 -> 7.6 s (-48 %), total 167.3 -> 158.5 s (-5.3 %); 519511 union 34.7 -> 31.7 s, difference 25.5 -> 22.2 s (simplify 3.9 -> 1.5 s). With the Devillers-Guigue prefilter (#419), which leaves the point ids dense, simplify of 519511 union went 5 -> 10 s; with this 1.35 s | yes |
| GC settings of an application | server GC: -23 % on fertility + spheres, +5..25 % on small inputs; `DOTNET_GCgen0size=0x40000000`: -9 % there, neutral elsewhere; `gcConcurrent=0`: nothing | an application's choice |

## 3. Open ideas, ranked

*Status 2026-11-17: none of the seven is open. 1 is superseded (see the status under section 0), 2 is merged (#246, #250, #257),
3 is done as the self-join of #248 and the `touch_only` filter of #1002, 4 is done by the parallel levers of #631 and #962
(the rest is dropped as past the 80 % point, roadmap "After 3.0"), 5 by T2 (#619) and lever 4 (#768, #881), 6 (n-ary specifics) by P2 and the
limb kernels (#769, #772, #893) as far as they are `BigInteger` stages, 7 (cold start): no measurement is recorded here and none is
scheduled.*

Expected gain against effort. Each comes with its evidence and its risks.

**1. Exact arithmetic without `BigInteger` (fixed width), building on `Int384` and the collinear shortcut.** (Done for the exact points in #223; the planes are still `BigInteger`, see section 0.)
- *Evidence:*
  - n-ary: 30 % classification, 31 % triangulation and 32 % GC are `BigInteger` work (cocircular and coincident
    grid points).
  - fertility + spheres: 32 % of the bytes are `BigInteger` digits, and 0.5-0.7M digit arrays survive: the exact
    plane `P` (4 per plane) and the exact input corners (`ExactBox`, 3 each).
  - The two spikes together already gave -5..-7 % there.
- *Steps:*
  1. Start from `claude/int256-spike`, which has both changes. Take the reviewed version of the shortcut, with its
     tests, from `claude/collinear-shortcut`. Measure the classes; they must clear the bar.
  2. Keep `P` and the corners in `Int384`, converting to `BigInteger` only in the rare exact stages.
  3. `line_direction` (normal × plane normal, up to 2^449) needs 512 bits.
  4. Implicit points need wider types: `EdgePlane` about 270+ bits, `Planes` more.
- *Risks:*
  - Every bit bound must be proven. Coordinates are limited by the grid width, 62-70 bits on real inputs (not 53:
    coordinates near 0 have small exponents). Keep a `BigInteger` fallback above the limit.
  - .NET's `(double)BigInteger` *cuts* to 53 bits (it does not round to nearest); `Int384.ToDouble` copies that,
    and the error bounds assume it (relative error 2^-52).
  - netstandard2.0 needs a fallback, or the same code without `InlineArray`.
  - Determinism is unaffected, because all of this is exact integer arithmetic.
  - The work falls under the mandatory review (CLAUDE.md, `docs/internal/REVIEW_CHECKLIST.md`) and the mutation shard of
    `math/` and the arrangement.
- *Effort:* high; expected gain: large on n-ary and intersection-heavy inputs, small on `cgal` / Thingi.

**2. Indirect predicates instead of rational constructions** (the architectural difference to Cherchi et al.).
- They evaluate the predicates on implicit points (LPI, TPI) directly with floating-point filters and expansion
  arithmetic, without building a rational point: no allocation, no gcd.
- The reference is Attene, "Indirect predicates for geometric constructions" (2020), and Cherchi et al. 2022.
- *Risks:* new error bounds per predicate; a large change.
- License: implement from the papers; check the licenses before reading any code (CLAUDE.md: only MIT, Apache or
  BSD may be ported).
- *Effort:* very high; gain: the largest.

**3. Pair search within a mesh** (cgal / Thingi 29-30 % of the time). (The self-join is done in #248; the rest is ranked in section 0.)
- *Evidence* on bunny 200k + cow 200k: of 170 ms, the box queries of each triangle in its own mesh take about
  65 ms. The exact tests of the 2.4M overlapping pairs take about 90 ms. Of the pairs, 1.84M share a vertex, 0.6M
  an edge, and 120k reach `ExactTriangleIntersection.IntersectsBeyondShared`, which is 17 % of `cgal/fandisk`.
- *Ideas:*
  - a self-join of the box tree, pairs i < j in one traversal;
  - in `touch_only`, reuse the orientations computed by the one-sided tests instead of redoing them in
    `IntersectsBeyondShared`. Use a variant of its own: `IntersectsBeyondShared` is shared with `Reducer`,
    `MeshRepairMetrics` and `DualContouring`.
- *Risks:* exactness (the variant needs its own tests against the original); the pair order does not matter
  (pairs are intersected in parallel).
- *Effort:* medium; gain: about 5-10 % on cgal / Thingi.

**4. Serial phases and scaling** (1 -> 4 cores only about 2×).
- Merge, the serial bucket scan of the planes phase, parts of the classification and the assembly (union-find,
  `DMesh3` construction) run on one thread.
- *Ideas:*
  - a bulk constructor of `DMesh3` from the grouped edges (2-4 % alone);
  - a parallel union-find;
  - the bucket scan in parallel per bucket.
- *Risks:* determinism (point ids are assigned in parallel; output order by `ComparePoints`). The determinism
  tests must cover every new parallel path.
- *Effort:* medium; gain: grows with the core count.

**5. Remaining GC on large inputs** (cherchi 17 %).
- The 400k `InputTriangle` objects (88 bytes, 35 MB survivors) and about 8 collections per touched triangle
  (`HashSet` points, `List` segments, coplanar, output lists).
- *Ideas:*
  - triangles as a struct array; this changes all users of `Triangles`: boolean, simplify, tests;
  - the per-triangle lists in CSR arrays after the intersection phase.
- *Effort:* medium; gain: 3-5 % on large inputs.

**6. n-ary specifics.**
- `arr.incircle` fails on 31 % (exactly cocircular grid points), `orient2d` on 36 %.
- A construction-based shortcut like the collinear one, for points known to be cocircular, would need a
  combinatorial argument. A symbolic perturbation would change the output, so it is not acceptable.

**7. Cold start.**
- Only applications can set the JIT (`TieredCompilation`).
- The library could avoid generic runtime code over its value types on the hot path (an own hash map for
  `PointKey` instead of `Dictionary<PointKey, int>`), so that tier-0 code matters less.
- The gain is unknown; measure with `perf/cold.sh`.

## 4. Guard rails

- **Bit-identical results:**
  - `perf/exact_hashes.sh` runs 263 booleans: all `cgal` and Thingi10K cases and 5 `cherchi` cases, each with
    union, intersection and difference, plus grid 5 and spheres 20.
  - Each run hashes the result mesh (vertex bits, triangles, ids) and the exact result vertices.
  - `perf/hashes.py perf/exact_hashes_reference.jsonl new.jsonl` must report 0 differences after every change. The
    reference is master + #183 on x64 Linux.
  - A change that alters results on purpose is a different kind of PR: say so, and give the reason.
- **Determinism:**
  - `ExactBooleanDeterminismTests` (`SerialEqualsParallel_BitIdentical` with `gParallel.SerialOnThisThread`, and
    repeated runs);
  - the invariance tests over `Similarity.All()` (`InvarianceTests`, among them the coplanar grid);
  - runs on 1 / 2 / 4 cores give the same hashes.
- **Bounds:**
  - Every new or changed error bound or bit-width bound gets the independent review with
    `docs/internal/REVIEW_CHECKLIST.md`, including a check of the bound itself (CLAUDE.md).
  - The filter-bound tests: `ExactFilterBoundTests`, and in `ExactImplicitPointTests` the approximations against
    their bounds, and the exact stages against reference determinants.
- **Mutation:**
  - The `exact-mesh` workflow runs shards (`tests/mutation/stryker-mesh-*.json`) split at the character offsets of
    `build_triangles` (`ExactMeshArrangement.cs`) and `front_winding` (`ExactMeshBoolean.cs`), each at its
    attribute line.
  - `MutationConfigTests` fails when an edit above them moves the offsets. Recompute them as described in
    `tests/mutation/README.md`.
  - The shards must stay above their `break` thresholds.
  - New test classes go into a shard's filter and into the workflow's `paths` / `mesh` pattern.
- **Before every push:** the CI steps of CLAUDE.md.

## 5. The gap to CGAL, Manifold and Cherchi et al.

Their times are from the earlier comparison run (README, "Results"; not rerun since). For a reliable statement,
rerun `compare.py` with all tools on one machine.

| | ours now | CGAL EPECK | Manifold | Cherchi et al. |
|---|---|---|---|---|
| cgal, median per case | warm ~46-60 ms, cold ~200 ms (was 532 ms cold) | 62 ms | 41 ms | 113 ms |
| cherchi, median per case | warm ~555-700 ms (was 3631 ms cold) | 645 ms | 304 ms | 1363 ms |

- **Warm**, we are about on par with CGAL (which runs on one core; we use four). Manifold is 1.5-2.5× faster, and
  we are faster than Cherchi et al.
- **Cold**, we are about 3× slower than CGAL and 5× slower than Manifold. The JIT start explains most of it; the
  C++ tools have none.

Where the rest comes from, as far as the profiles show:

1. **Exact constructions as `BigInteger` rationals.**
   - CGAL EPECK constructs lazily, with interval filters.
   - Cherchi et al. never construct implicit points: indirect predicates with expansions, no allocation.
   - We allocate the digits, and long-lived ones cost GC time: 17 % on cherchi, 32 % on n-ary.
2. **The GC of a managed runtime** on large live sets; the C++ tools have none.
3. **Serial phases.** Scaling is about 2× on 4 cores. Manifold parallelizes almost everything.
4. **Manifold works in floating point** with symbolic perturbation and no exactness guarantee. It does a different
   amount of work and is not a target for exact results.

## Branches

| branch | head | content |
|---|---|---|
| `claude/boolean-simd-spike` | `b4380c1` | SIMD `Orient3d` filter of three points |
| `claude/int256-spike` | `76863fd` | `Int384` planes (and an earlier copy of the collinear shortcut) |
| `claude/collinear-shortcut` | `09ca96d` | collinear-by-construction shortcut in `Orient`, with review fixes and tests (on top of #183's state) |

Keep these branches; do not delete them.
