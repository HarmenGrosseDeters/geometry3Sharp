# Meshing2Benchmark: the acceptance gates of the 2D mesher

This is the working form of [docs/internal/design/ACCEPTANCE_STRATEGY.md](../../docs/internal/design/ACCEPTANCE_STRATEGY.md) for the 2D mesher: an oracle by definition, a differential against
NetTopologySuite, and a golden master. Where to start: [docs/design/MESHING2D_PLAN.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESHING2D_PLAN.md). It holds no mesher: what it judges is registered in
`Candidates/CandidateRegistry.cs`: for M1 the production `g3.DelaunayMesh2`.

```
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- <command>
```

Run it without a command for the list. Every command first runs the oracle's self-check and stops with exit code 3 if that fails.

## Layout

| Path | What |
|---|---|
| `Oracle/` | Its own project, without a reference to the library, so the compiler proves it shares no code with what it judges. Built for netstandard2.0, used by this benchmark and by the test suite |
| `Oracle/Exact.cs` | `BigInteger` predicates by definition: orientation, in-circle, areas, distances, hull, exact sin² of the smallest angle |
| `Oracle/Domain.cs` | The region to mesh, from the rings alone, with its exact area by slab decomposition |
| `Oracle/Oracle.cs` | The verdict: validity, identity, coverage, chains of segments, constrained or plain Delaunay, bounds |
| `Oracle/SelfCheck.cs` | Hand values, correct results accepted, every kind of broken result rejected as that kind, and regressions of what the oracle's independent review found |
| `Oracle/Cases.cs` | The M1 cases: procedural, integer or dyadic, without trigonometry |
| `Oracle/Catalogue.cs` | The F cases of the specification as procedural fixtures, one state per row ([table](../../docs/internal/design/MESHING2D_CATALOGUE.md)) |
| `Oracle/Golden.cs`, `golden/` | Stored rows, recomputed and compared; recording and its rules |
| `Candidates/` | What is judged. Also compiled into the test project |
| `MeshCommand.cs` | The `mesh` command: our mesher on one case, written in the plain text output format. Also compiled into the test project (`Meshing2MeshCommandTests`) |
| `NtsReference.cs` | NetTopologySuite 2.6.0 (BSD-3-Clause) as a black box. This project only, never a dependency of the library |

## The pilot: M1 against NetTopologySuite (2026-10-31)

```
$ dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- differential --larger
oracle self-check: 153 checks passed
m1/tiny-64: ReferenceInvalid: NotDelaunayLocal: edge 2-3 is not locally Delaunay against 62; ...
m1/subnormal-32: ReferenceThrew: LocateFailureException: Locate failed to converge ...
m1/mixed-48: ReferenceThrew: LocateFailureException: Locate failed to converge ...
m1/near-cocircular: ReferenceInvalid: NotDelaunayLocal: edge 2-0 is not locally Delaunay against 3; ...
differential pr200-prototype against nts-2.0.0.0: SameTriangles 24, BothValid 7, ReferenceInvalid 2, ReferenceThrew 2
```

- **24 of 24 comparable cases in general position have the same triangle set**, and 7 of 7 tied cases are both valid with equal counts.
- **In four cases the reference is at fault, not the candidate.** At 2^-560 and on near-cocircular input NetTopologySuite's in-circle test gives a wrong sign, which the oracle shows; on subnormal and mixed magnitudes it
  throws. That is outside what it promises, and it is why the oracle comes first. It only excludes those inputs from the comparison. It does not count against the candidate.
- **The stop rule of the strategy did not trigger.** The reference is 50 lines and adds about a second to a run, far less than the benchmark work it replaces, and it is usable: it agrees wherever its arithmetic suffices. What it does not catch is anything
  the kernel and NetTopologySuite share; the kernel's speed is measured elsewhere (plan, section 2).
- What it replaced: the oracle of #200's benchmark, which truncated coordinates to a 2^-40 grid (`new BigInteger(p.x * 2^40)`), so it could not judge anything finer, and which had a self-test of five broken results.

## M1: the production kernel (`g3.DelaunayMesh2`), 2026-11-01

The kernel of PR #200 is replaced. The gates on the new one: oracle self-check, differential, golden check, catalogue and operation tests all pass
(`ci`, `dotnet test ... --filter "FullyQualifiedName~Meshing2|FullyQualifiedName~DelaunayMesh2"`). The golden rows were re-recorded with the new producer;
their fingerprints did not change, the six tied rows included.

```
$ dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- differential --larger
differential g3-delaunay against nts-2.0.0.0: SameTriangles 24, BothValid 7, ReferenceInvalid 2, ReferenceThrew 2
```

**Performance** (spec 3.1: 100 000 points in about 0.1 s, 1 000 000 in about 1.3 to 2.4 s). The kernel alone, median of 5 runs after a warm-up, allocated bytes
of one run; one result per size checked by `TriangulationMesh2.IsValid` (exact, linear). Linux container, 4 cores, nothing else running, net10:

```
$ dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --repeats 5
runtime .NET 10.0.14, 4 cores, x64
producer,kind,n,triangles,median_ms,min_ms,allocated_mb,valid
g3-delaunay,uniform,1000,1982,2.7,2.6,0.3,yes
g3-delaunay,uniform,4096,8169,10.0,9.8,1.2,yes
g3-delaunay,uniform,65536,131047,133.4,120.9,19.6,yes
g3-delaunay,uniform,1000000,1999963,2047.3,1904.8,313.2,yes
g3-delaunay,grid,1000,1898,2.6,2.5,0.3,yes
g3-delaunay,grid,4096,7938,9.9,9.7,1.4,yes
g3-delaunay,grid,65536,130050,152.0,145.4,22.1,yes
g3-delaunay,grid,1000000,1996002,2704.1,2647.6,351.2,yes
g3-delaunay,utm,1000,1982,2.1,1.7,0.3,yes
g3-delaunay,utm,4096,8169,6.7,6.2,1.2,yes
g3-delaunay,utm,65536,131047,125.2,112.5,19.6,yes
g3-delaunay,utm,1000000,1999844,2043.9,1926.9,351.3,yes
g3-delaunay,clustered,1000,1982,1.5,1.5,0.3,yes
g3-delaunay,clustered,4096,8168,6.5,6.3,1.2,yes
g3-delaunay,clustered,65536,131044,115.4,114.1,19.6,yes
g3-delaunay,clustered,1000000,1999954,2060.2,1940.3,313.2,yes
```

`uniform` is [0,1)², `utm` a 1 km tile at UTM northing on a 1 cm grid, `grid` an integer lattice (every cell cocircular, so the tie rule runs everywhere),
`clustered` half the points in tight clusters. The insertion order over coordinate ranks (after the M1 review) costs about 0.2 to 0.3 s at a million points against a
Hilbert grid over the bounding box (1.76 s uniform, 2.51 s grid before), and removes the quadratic build of an input with one far outlier (200 000
points: 72 million walk steps before, about 12 per point now, test `InsertionOrder_KeepsTheWalksShort_OnEveryDistribution`). Coordinates spread
over hundreds of decades on both axes still walk about sqrt(n) per point. Memory: about 310 to 350 MB allocated for a million points (2 million triangles), against the spec's
"about 100 MB per 100 000 triangles today".

**Against PR #200**, same harness, same machine, measured with a `perf --prototype` option that timed `Prototype200Candidate.Run` and was removed with
that file (to reproduce: take `Candidates/Prototype200Candidate.cs` from commit 5c0a946 and time it on the same points). One run each, with other work
on the machine, so only the order of magnitude counts:

```
producer,kind,n,triangles,median_ms,min_ms,allocated_mb,valid
pr200-prototype,uniform,1000,1982,3746.1,3746.1,1381.3,-
pr200-prototype,uniform,4096,8169,86257.6,86257.6,23648.8,-
pr200-prototype,grid,1000,1898,11093.5,11093.5,4967.1,-
pr200-prototype,grid,4096,7938,456248.1,456248.1,162636.8,-
```

At 4096 uniform points: 86 s and 23.6 GB before, 8 ms and 1.1 MB now. At 1000: 3.7 s and 1.4 GB before, 2 ms and 0.3 MB now.

**net48** could not be measured here (Linux container, no .NET Framework runtime): the library and the tests build for it; the timing on
Windows is open.

How it works ([SOURCES.md](../../docs/SOURCES.md), 2D meshing): Bowyer-Watson cavities on a triangulation closed by ghost triangles (no supertriangle,
no invented coordinates); BRIO rounds along a Hilbert curve, renumbered in that order for cache locality; a visibility walk from the last insertion;
exact predicates for every decision. Afterwards one linear pass verifies orientation, adjacency, the local Delaunay property and the convex hull and
re-triangulates each cocircular Delaunay cell as a fan from its smallest input index (decision D18): the output does not depend on the insertion order.
That pass costs about 20 % of the time.

### M1 Option C: parallel divide-and-conquer (`N >= 16,384`), 2026-12-09

From `16,384` points up (regardless of thread count, including `MaxThreads == 1` — Option (a), so `1T == 0T == 2T == 4T == 8T` bit-identically), `DelaunayMesh2` partitions by deterministic alternating x/y median cuts into a fixed leaf count `K(N)` (`4`/`8`/`16` leaves, independent of thread count), builds leaves in parallel, merges via a bottom-up parallel Dwyer (1987) / Guibas & Stolfi (1985) seam zipper with exact predicates (`SeamWorkLimit(m) = max(256, 8 * m)` in 64-bit `long`; no-area collinear leaves merge directly as sorted chains with `0` fallbacks), and finishes with `CanonicalizeTies`. (Option (b) — canonical triangle reordering on top of master's `1T` kernel — measured `+9.5%..+14.5%` on `2T` / `+19.9%..+21.5%` on `1T` and `+31 MB` at 1M points, exceeding the `~3%` gate.) `N < 16,384`, `M2`, and `M3` use master's single-tree kernel unchanged.

Interleaved before (`origin/master` `7a64699b`, `1T` and `2T` default) vs. Option C (`1T` and `2T`) on a 2-core `.NET 10.0.15` x64 Linux container (`perf --sizes 16384,65536,262144,1000000 --kinds uniform,grid,utm,clustered --repeats 3`, median of 3 interleaved rounds; `0` seam or degenerate fallbacks on every row):

| Kind | N | Master 1T (ms) | Master 2T (ms) | Option C 1T (ms) | Option C 2T (ms) | Speedup vs Master 2T |
|---|---:|---:|---:|---:|---:|---:|
| uniform | 16,384 | 18.6 | 20.1 | 21.9 | 14.7 | 1.37× |
| uniform | 65,536 | 84.6 | 83.8 | 92.0 | 64.0 | 1.31× |
| uniform | 262,144 | 367.3 | 316.7 | 432.1 | 243.7 | 1.30× |
| uniform | 1,000,000 | 1446.0 | 1148.6 | 1913.2 | 1045.0 | 1.10× |
| grid | 16,384 | 36.9 | 32.8 | 37.5 | 25.6 | 1.28× |
| grid | 65,536 | 153.2 | 134.5 | 153.2 | 95.4 | 1.41× |
| grid | 262,144 | 648.4 | 550.3 | 642.3 | 367.8 | 1.50× |
| grid | 1,000,000 | 2638.7 | 2159.6 | 2571.0 | 1471.5 | 1.47× |
| utm | 16,384 | 18.6 | 16.1 | 20.0 | 15.1 | 1.07× |
| utm | 65,536 | 81.2 | 73.0 | 89.5 | 48.6 | 1.50× |
| utm | 262,144 | 362.3 | 283.8 | 420.1 | 224.5 | 1.26× |
| utm | 1,000,000 | 1440.0 | 1143.7 | 1916.4 | 1029.1 | 1.11× |
| clustered | 16,384 | 18.4 | 16.4 | 20.4 | 11.9 | 1.38× |
| clustered | 65,536 | 85.0 | 71.2 | 89.8 | 47.1 | 1.51× |
| clustered | 262,144 | 372.6 | 303.4 | 402.4 | 216.8 | 1.40× |
| clustered | 1,000,000 | 1513.2 | 1208.4 | 1803.5 | 985.2 | 1.23× |

Structured inputs at 20,000 points (`perf --sizes 20000 --kinds lineGrid,twoHLines,twoVLines,onCutX,hugeRange,circleNear --repeats 5`, median of 3 interleaved rounds, `0` seam or degenerate fallbacks):

| Kind | Master 1T (ms) | Master default (2T) (ms) | Option C 1T (ms) | Option C 2T (ms) | Speedup vs Master 2T |
|---|---:|---:|---:|---:|---:|
| lineGrid | 30.6 | 31.2 | 37.2 | 24.3 | 1.28× |
| twoHLines | 29.8 | 31.4 | 27.6 | 21.6 | 1.45× |
| twoVLines | 29.6 | 35.6 | 13.0 | 14.0 | 2.54× |
| onCutX | 25.2 | 23.4 | 28.2 | 22.8 | 1.03× |
| hugeRange | 193.3 | 175.2 | 192.6 | 107.4 | 1.63× |
| circleNear | 20.2 | 21.1 | 24.0 | 16.7 | 1.26× |

Collinear two-line inputs at 1,000,000 points (`perf --sizes 1000000 --kinds twoHLines,twoVLines --repeats 3`, median of 3 interleaved rounds, `0` seam / `0` degenerate fallbacks):

| Kind | Master 1T | Master 2T | Option C 1T | Option C 2T | Speedup vs Master 2T |
|---|---:|---:|---:|---:|---:|
| twoHLines | 2095.7 ms (162.1 MB) | 1882.6 ms (162.2 MB) | 1852.2 ms (204.5 MB) | 1159.8 ms (204.5 MB) | 1.62× |
| twoVLines | 2067.9 ms (162.1 MB) | 1829.9 ms (162.2 MB) | 1533.9 ms (171.7 MB) | 1035.1 ms (171.7 MB) | 1.77× |

`hugeRange` phase breakdown at 20,000 points (`--dc-phases --sizes 20000 --kinds hugeRange --threads 1,2,4 --repeats 5`, `K = 4`, `seam_fb = 0` on all rows):

| Threads | Copy+Val | Partition | LeafBuild | FlatAsm | MergeTree | Publish | Total |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.2 ms | 0.9 ms | 145.5 ms | 1.2 ms | 0.4 ms | 47.8 ms | 196.4 ms |
| 2 | 0.3 ms | 0.9 ms | 78.0 ms | 0.8 ms | 0.3 ms | 27.1 ms | 110.1 ms |
| 4 | 0.3 ms | 3.3 ms | 85.0 ms | 0.9 ms | 0.3 ms | 37.5 ms | 132.8 ms |

`MergeTree` (`0.3–0.4 ms`) and `Partition` (`0.9 ms` at `1T`/`2T`) are negligible (`< 2 %`), with `0` fallbacks. Almost all build work concentrates in the small-exponent leaves because coordinates span `2^-500..2^199` (`Per-leaf K=4`: Leaf 0 `exp=[-500,-329]` `70.8 ms`, Leaf 1 `exp=[-329,-152]` `63.6 ms`, Leaf 2 `exp=[-152,23]` `4.9 ms`, Leaf 3 `exp=[23,199]` `6.4 ms`): all `5,000` points of Leaf 0 and `4,585/5,000` points of Leaf 1 lie below `1e-50` (`permanent <= UnderflowLimit` and outside `Expansion.InRange`, hitting `DoublePredicates.InCircle`), whereas Leaf 2 and Leaf 3 pass the FP filter. Master's single-tree `Build` (`141.8 ms` at `1T`, `143.8 ms` at `2T`) plus `Publish` (`46.9 ms` at `1T`, `27.1 ms` at `2T`) parallelizes only `Publish` (`179.4 ms`), so Option C speeds up `2T` (`107.4 ms` vs `175.2 ms` interleaved); scaling beyond 2 leaves is bounded by Leaf 0's `70.8 ms` critical path (and on 2 cores `4T` adds thread contention).

Phase breakdown at 1,000,000 points (`--dc-phases --sizes 1000000 --kinds uniform,clustered,grid --threads 1,2 --repeats 3`, `seam_fb = 0` on all rows):

| Kind | Threads | Copy+Val | Partition | LeafBuild | FlatAsm | MergeTree | Publish | Total |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| uniform | 1 | 11.4 ms | 195.1 ms | 916.8 ms | 90.1 ms | 13.3 ms | 699.9 ms | 1932.2 ms |
| uniform | 2 | 9.4 ms | 112.6 ms | 487.2 ms | 47.7 ms | 10.4 ms | 379.4 ms | 1065.7 ms |
| clustered | 1 | 12.1 ms | 161.8 ms | 927.8 ms | 75.3 ms | 13.4 ms | 593.9 ms | 1786.1 ms |
| clustered | 2 | 9.6 ms | 98.3 ms | 479.4 ms | 35.3 ms | 11.1 ms | 293.9 ms | 935.7 ms |
| grid | 1 | 7.7 ms | 69.0 ms | 1421.5 ms | 46.3 ms | 11.1 ms | 969.6 ms | 2547.4 ms |
| grid | 2 | 5.7 ms | 42.5 ms | 765.7 ms | 35.0 ms | 9.8 ms | 624.4 ms | 1485.5 ms |

(4/6-core timings are run separately on the GitHub runner and on the owner's machine.)

### M1 Option C: output-identical 1T overhead recovery (`N >= 16,384`), 2026-12-10

Bit-identical to Option C above including forced seam fallbacks (`Vertices`, `InputToVertex`, `Triangles` slot order, and `Neighbours` slot order match `origin/master` `d75c9a69` bit-for-bit): (1) leaf-ordered spatial `Pts[]` and spatial `V[]` kept through `MergeTree` and `Publish` (with `Rep[]` global input-index tie-breaks), (2) packed `CutItem` sequential `PartitionAlternatingCutsPacked`, (3) pre-sliced `flatV`/`flatH` with per-worker reused `LeafScratch` eliminating `FlatAsm`'s 48 MB copy, and (4) lazy `mark`/`startAt` on the prebuilt root kernel. Allocation columns below report process-wide allocations across all threads (`GC.GetTotalAllocatedBytes(true)`).

Phase breakdown at 1,000,000 points on the VM (2 cores, `.NET 10.0.15` x64 Linux; `perf --dc-phases --sizes 1000000 --kinds uniform,clustered,grid,utm --threads 1,2 --repeats 3`, `seam_fb = 0` on all rows):

| Kind | Threads | Copy+Val | Partition | LeafBuild | FlatAsm | MergeTree | Publish | Total | Alloc |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| uniform | 1 | 7.0 ms | 78.2 ms | 900.6 ms | 0.0 ms | 9.9 ms | 363.4 ms | 1355.4 ms | 177.2 MB |
| uniform | 2 | 8.9 ms | 46.3 ms | 450.3 ms | 0.0 ms | 7.3 ms | 194.8 ms | 707.3 ms | 179.6 MB |
| clustered | 1 | 7.1 ms | 66.8 ms | 947.4 ms | 0.0 ms | 10.4 ms | 358.7 ms | 1356.7 ms | 176.8 MB |
| clustered | 2 | 6.3 ms | 43.1 ms | 463.7 ms | 0.0 ms | 7.4 ms | 185.1 ms | 705.2 ms | 179.2 MB |
| grid | 1 | 7.2 ms | 41.3 ms | 1458.5 ms | 0.0 ms | 11.0 ms | 903.7 ms | 2438.6 ms | 203.0 MB |
| grid | 2 | 5.2 ms | 25.9 ms | 763.4 ms | 0.0 ms | 7.9 ms | 562.5 ms | 1372.0 ms | 213.0 MB |
| utm | 1 | 7.6 ms | 78.6 ms | 902.2 ms | 0.0 ms | 10.0 ms | 372.6 ms | 1360.0 ms | 188.6 MB |
| utm | 2 | 9.7 ms | 52.5 ms | 475.8 ms | 0.0 ms | 7.2 ms | 193.4 ms | 730.3 ms | 191.0 MB |

Alternating A/B (median of 5 interleaved rounds, `perf --sizes 1000000 --threads 1|2|4 --repeats 1`, VM, 2 cores, `.NET 10.0.15` x64) vs `origin/master` (`d75c9a69`) Option C:

| Kind (1M) | Threads | Master Option C (ms) | New Option C (ms) | Speedup | Master Alloc (MB) | New Alloc (MB) |
|---|---:|---:|---:|---:|---:|---:|
| uniform | 1 | 1702.0 | 1362.8 | 1.25× | 278.0 | 177.2 |
| uniform | 2 | 942.6 | 749.8 | 1.26× | 278.0 | 179.6 |
| uniform | 4 | 1024.5 | 835.5 | 1.23× | 278.0 | 184.4 |
| utm | 1 | 1695.8 | 1402.2 | 1.21× | 278.0 | 188.6 |
| utm | 2 | 934.6 | 776.3 | 1.20× | 278.0 | 191.0 |
| utm | 4 | 1012.4 | 824.9 | 1.23× | 278.1 | 195.9 |
| clustered | 1 | 1595.9 | 1413.9 | 1.13× | 277.7 | 176.8 |
| clustered | 2 | 968.4 | 777.3 | 1.25× | 277.7 | 179.2 |
| clustered | 4 | 976.7 | 838.8 | 1.16× | 277.7 | 184.0 |
| grid | 1 | 2547.1 | 2384.8 | 1.07× | 300.1 | 203.0 |
| grid | 2 | 1438.5 | 1357.9 | 1.06× | 307.7 | 213.0 |
| grid | 4 | 1571.5 | 1453.3 | 1.08× | 307.8 | 218.0 |

Alternating A/B vs the single-tree kernel (`DivideAndConquer = false`, `perf --ab --sizes 1000000 --kinds uniform,utm,grid,clustered --threads 1,2,4 --repeats 5`, median of 5 alternating rounds, VM, 2 cores, `.NET 10.0.15` x64, `seam_fb = 0` on all rows):

| Kind (1M) | Threads | Single-Tree (ms) | Option C (ms) | Speedup | Single-Tree Alloc (MB) | Option C Alloc (MB) |
|---|---:|---:|---:|---:|---:|---:|
| uniform | 1 | 1412.3 | 1318.7 | 1.07× | 185.0 | 177.2 |
| uniform | 2 | 1142.9 | 727.6 | 1.57× | 185.1 | 179.6 |
| uniform | 4 | 1212.1 | 788.1 | 1.54× | 185.3 | 184.4 |
| utm | 1 | 1372.0 | 1307.0 | 1.05× | 185.0 | 188.6 |
| utm | 2 | 1121.2 | 710.1 | 1.58× | 185.1 | 191.0 |
| utm | 4 | 1156.9 | 768.5 | 1.51× | 185.3 | 195.9 |
| clustered | 1 | 1449.3 | 1349.0 | 1.07× | 185.0 | 176.8 |
| clustered | 2 | 1144.2 | 706.0 | 1.62× | 185.2 | 179.2 |
| clustered | 4 | 1257.3 | 804.1 | 1.56× | 185.3 | 184.0 |
| grid | 1 | 2547.2 | 2426.8 | 1.05× | 207.9 | 203.0 |
| grid | 2 | 2089.1 | 1393.7 | 1.50× | 215.7 | 213.0 |
| grid | 4 | 2167.8 | 1381.4 | 1.57× | 215.9 | 218.0 |

## M2: constrained Delaunay (`g3.ConstrainedDelaunayMesh2`), 2026-11-01

Registered for M2 with the features `m2.cdt`, `m2.domain`, `m2.regions`, `m2.noding`: their 26 catalogue rows of milestone M2 are covered and their golden rows
recorded (`golden/m2.json`); rows of these features that need refinement (milestone M3) wait for M3, and `m2.snap` (explicit tolerance) is not built yet.
Update 2026-11-12: `m2.snap` is built since #277 (2026-11-02); its rows are covered (`Catalogue.CoveredFeatures`).

```
$ dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --repeats 3 --sizes 1000,4000,100000,400000
runtime .NET 10.0.14, 4 cores
producer,kind,n,vertices,triangles,subsegments,median_ms,min_ms,allocated_mb,status
g3-constrained,coastline,1000,1000,998,1000,9.4,7.5,1.6,Success
g3-constrained,coastline,4000,4000,3998,4000,39.7,21.2,6.4,Success
g3-constrained,coastline,100000,100000,99998,100000,650.2,631.5,186.6,Success
g3-constrained,coastline,400000,400000,399998,400000,3171.1,3113.8,795.2,Success
g3-constrained,parcels,1013,1013,1936,1012,5.7,5.3,2.8,Success
g3-constrained,parcels,3961,3961,7744,3960,23.1,22.9,11.2,Success
g3-constrained,parcels,99905,99905,198916,99904,1008.4,988.2,297.2,Success
g3-constrained,parcels,400513,400513,799236,400512,4100.0,4075.5,1203.2,Success
g3-constrained,crossings,1000,29486,58952,57472,402.0,398.0,126.9,Success
g3-constrained,crossings,4000,490339,980650,974678,8522.0,8093.6,2116.1,Success
```

`coastline` is one ring of n points at UTM coordinates (spec 3.1: 400 000 coastline points in less than 5 s; 3.2 s here), `parcels` a grid of square rings
sharing their borders with a point in each, `crossings` n/2 random segments in a unit square (490 000 crossings at n = 4000). Linux, 4 cores, net10, idle;
net48 not measured here. The fixes of the independent review (a final Delaunay check, scaled tolerance tests, a grid of sources for the markers) cost about 0.9 s at 400 000 coastline points and 1.5 s at 400 000 parcel points (2.26 s and 2.64 s before). The crossing case allocates a lot (2 GB for 490 000 crossings): the work list copies the source lists of every piece. Not tuned yet.

How it works ([SOURCES.md](../../docs/SOURCES.md)): the M1 triangulation of all points, then each constraint piece by a walk from its first end point through the
triangulation. A vertex exactly on the piece, or within the automatic tolerance of it and of every input segment it comes from, splits it; a constrained
edge in the way is a crossing, computed exactly and rounded to the nearest double, and both pieces are re-queued through it; otherwise Sloan's flips make
the piece an edge and Lawson's flips restore the constrained Delaunay property. The domain and the region labels follow from one breadth-first pass from
the outside that tracks, per triangle, the set of rings it lies inside of (even-odd); hole and region seeds fill the cells of the constraints.

### M2 Option C: parallel divide-and-conquer point DT (`N >= 16,384`), 2026-12-10

From `16,384` points up across all thread counts (`1T == 2T == 4T == 8T`, without falling back to single-tree Bowyer–Watson by thread count), `ConstrainedDelaunayMesh2` runs `DelaunayMesh2` Option C (`PartitionAlternatingCutsPacked` + `BuildAndAssembleFlatLeaves` + `MergeTree` from `#2536`) for its initial point triangulation (`N < 16,384` and `QualityMesh2` unchanged). Measured on the VM (2 cores, `.NET 10.0.15`, x64 Linux), median of 5 alternating A/B rounds (`DivideAndConquer = false` vs `true`, `GC.GetTotalAllocatedBytes(true)`, `seam_fb = 0`, `degen_fb = 0`, `Status = Success` on all rows):

Command (`400k` and `1M`):
```
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 --no-build -- perf --m2 --ab --kinds coastline,parcels,terrain,column --sizes 400000 --threads 1,2,4 --repeats 5
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 --no-build -- perf --m2 --ab --kinds coastline,parcels,terrain,column --sizes 1000000 --threads 1,2,4 --repeats 5
```

| Kind | Points (`n`) | Triangles | 1T Serial → Opt C | 1T Alloc | 2T Serial → Opt C | 2T Alloc | 4T Serial → Opt C |
|---|---:|---:|---:|---:|---:|---:|---:|
| `coastline` | 400,000 | 399,998 | `1388.6` → `1414.1 ms` (`0.98×`) | `135.3` → `142.5 MB` | `1363.2` → `1199.7 ms` (`1.14×`) | `135.3` → `143.5 MB` | `1398.9` → `1294.9 ms` (`1.08×`) |
| `parcels` | 400,513 | 799,236 | `1810.0` → `1686.1 ms` (`1.07×`) | `250.8` → `259.1 MB` | `1818.7` → `1571.0 ms` (`1.16×`) | `250.8` → `260.1 MB` | `1845.0` → `1537.3 ms` (`1.20×`) |
| `terrain` | 399,424 | 800,214 | `702.2` → `734.1 ms` (`0.96×`) | `219.0` → `220.6 MB` | `678.2` → `552.7 ms` (`1.23×`) | `219.0` → `221.5 MB` | `700.3` → `590.2 ms` (`1.19×`) |
| `column` | 400,004 | 800,002 | `4234.3` → `2291.5 ms` (`1.85×`) | `144.6` → `194.0 MB` | `4256.3` → `1610.0 ms` (`2.64×`) | `144.6` → `195.1 MB` | `4361.4` → `1732.5 ms` (`2.52×`) |
| `coastline` | 1,000,000 | 999,998 | `4143.3` → `4216.6 ms` (`0.98×`) | `335.7` → `353.5 MB` | `4040.4` → `3697.0 ms` (`1.09×`) | `335.7` → `355.9 MB` | `4070.6` → `3746.1 ms` (`1.09×`) |
| `parcels` | 1,001,113 | 1,999,396 | `6327.3` → `5219.2 ms` (`1.21×`) | `614.0` → `634.6 MB` | `4943.2` → `4454.3 ms` (`1.11×`) | `614.0` → `637.0 MB` | `4982.6` → `4506.9 ms` (`1.11×`) |
| `terrain` | 1,000,000 | 2,003,659 | `1918.0` → `1945.7 ms` (`0.99×`) | `548.7` → `551.7 MB` | `1898.0` → `1501.2 ms` (`1.26×`) | `548.7` → `554.1 MB` | `1908.7` → `1543.0 ms` (`1.24×`) |
| `column` | 1,000,004 | 2,000,002 | `15694.3` → `7511.8 ms` (`2.09×`) | `358.2` → `455.6 MB` | `15534.4` → `5028.4 ms` (`3.09×`) | `358.2` → `460.0 MB` | `15545.6` → `5102.4 ms` (`3.05×`) |

This VM has 2 cores; 4+ core timings are measured separately on a 4+ core machine with the same `--ab --threads 4` command.

## M3: quality refinement (`g3.QualityMesh2`), 2026-11-01

Registered for M3 with the feature `m3.refine`; its rows and the M3 rows of the M2 features are covered (41 rows), golden M3 recorded for the 28 rows that are
not slow. `m3.locks`, `m3.refine-again` and `m2.snap` are not built (update 2026-11-12: `m2.snap` since #277; update 2026-11-28: `m3.locks` built; `m3.refine-again` is still pending). The slow rows (`Catalogue.SlowRows`: results of 16 000 to 200 000 vertices, mostly at
a Steiner limit) are judged by

```
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- rows --milestone M3 --seconds 90
```

which runs every covered row of the milestone, prints the oracle's verdict, the sizes and the times (about 45 minutes, mostly oracle time on the large
results); the test suite checks the slow rows only for their status unless `G3_MESH2_SLOW` is set. Known: where many segments cross at small angles
(F-4, F-5) refinement runs into the default Steiner limit (plan, section 9).

`--pending` also runs the pending rows. On master of 2026-11-01 the `m2.snap` rows show that the mesher has no explicit tolerance yet:
the candidate does not pass `SnapTolerance` on (the library has only the automatic one). F-16 (100 009 vertices, at most 2 000), F-17 (8, at most
5) and F-22/b (20 007, at most 1 000) fail; the other snap rows pass, F-15 and F-18/a only because the oracle allows a merge within the tolerance
without demanding it; both lie in the gap band of D14 (pixel width tol), where merged and unmerged pass (`Meshing2SnapGateTests`,
`docs/internal/design/MESHING2D_SNAP.md` section 3c). F-17/b (a hole marker inside a collapsing hole) fails as well.
Update 2026-11-12: since #277 the candidates pass `SnapTolerance` on and the `m2.snap` rows are covered.

## Corpus: public test fixtures (2026-11-01)

The fixtures of earcut (61 polygons), delaunator (7 point sets) and poly2tri (16 polygons) are fetched at run time and never committed (sources and
licenses in `docs/internal/design/MESHING2D_PROVENANCE.md`); polygons run through M2 and M3, point sets through M1 and M3, M3 at 0, 20, 25 and 30 degrees (25 since the O11-unsplittable finding below):

```
python3 benchmarks/Meshing2Benchmark/corpus/fetch.py
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- corpus --seconds 120
```

Result on the head of PR #252 after the fixes below: 84 inputs, 336 runs, **332 pass the oracle, none fails or violates it**; 4 results above
`--judge-limit` (60 000 vertices) are not judged: earcut's water-huge3 at 30 degrees (114 263 vertices) and poly2tri's debug2 in M3 (a star of 10 000
points with very sharp spikes: 310 000 vertices, the Steiner limit, at every angle). Meshing time of all 336 runs: about 6 s; the oracle takes most of
the hour the run needs (poly2tri's debug2 in M2, 10 000 vertices and segments: over 30 minutes).

Found and fixed by the run (each with a regression test or self-check):

| Input | Symptom | Cause, fix |
|---|---|---|
| earcut water-huge, -huge2, -huge3 (M3) | triangles outside the domain, missing segments | a split point rounded onto another constraint through the same end at 0.84 degrees; the sides of the split piece gave stale tags. Tags from a piece only for edges with exactly its sources; no split point within the tolerance of another constraint |
| earcut water (M3) | an input vertex in no triangle | refinement split the sides of a 3.4 degree spike down to where they are within the tolerance of each other; the chains merged and cut off the tip. Same fix (`SpikeAtASmallAngle_KeepsItsApex`) |
| delaunator issue43, robustness1, robustness4 (M3) | angles below the bound, boundary edges off the hull; 100 000 vertices from 36 | points 5e-15 inside a hull edge encroached it for ever. Hull edges inserted as pieces, a vertex within the tolerance of an existing edge becomes a vertex of it (`PointsUlpsInsideAHullEdge_BecomeBoundaryVertices`) |
| earcut infinite-loop-jhl | oracle: empty mesh on a domain with area | a sliver 1e-28 wide, below the tolerance; the oracle now allows empty for a domain whose twice area is at most 2 tube perimeter (self-check 5) |
| earcut water-huge (M3 at 20, 30 degrees) | oracle: two angles below the bound at an apex of 0.84 degrees | inside the zone where the two segments are within the tube of each other no point can be placed; the oracle exempts triangles within 3 tube / sin(angle) of such an apex (self-checks 6 and 7; 8 before #265) |
| earcut water-huge (M3 at 25 degrees; 0, 20 and 30 never ran 25) | oracle: a vertex in a circumcircle across a leg of the 0.84 degree corner | the leg's first piece (2^-22) has its midpoint 1.75e-9 from the other leg, within the mesher's tolerance (1.98e-9): O11 forbids the split point, so conforming Delaunay cannot be reached across it. The oracle mirrors the grid's three unsplittable exemptions for such O11-unsplittable pieces, counted per report (self-checks 7b to 7d, `SpikeOf084Degrees_*`). With it: 84 inputs, 330 M3 runs pass, 6 unjudged; excused once (water-huge at 25, 1 global), none in the catalogue rows |
| earcut eberly-6 | oracle: 10 minutes for 6 339 vertices | floating-point filters in front of the exact segment, ring and marker tests (now 5 s) |

## The oracle's fast path (2026-11-01)

The oracle decides with exact rationals. On large results that took minutes, so it now has a fast path: floating-point filters with
error bounds in front of the exact orientation, in-circle, angle, ring and distance tests (the exact test where the filter cannot decide),
spatial indexes (a 2-d tree for the global empty-circumcircle pass, which now runs at every size; boxes and y buckets for the ring and
segment tests), integer sums over a common power-of-two denominator for the area, and edge keys hashed with mixing. The reference path
(`--oracle reference`, `OracleExpect.Reference`) keeps every test exact; `Meshing2OracleModesTests` compares the verdicts of both on every
covered catalogue row, on four corruptions of each, and runs the self-checks on the reference path.

Measured on one machine (4 cores), the same build of the mesher:

| Run | before | after |
|---|---|---|
| `rows --milestone M3 --seconds 600` (41 rows), oracle time | 705 s | 48 s |
| F-40 at 40 degrees (200 032 vertices), row total | 304 s | 12 s |
| F-4/c (37 568 vertices) | 100 s | 17 s |
| earcut water-huge at 20 degrees (24 220 vertices), oracle | about 105 s | about 8 s |
| earcut water-huge at 30 degrees (49 489 vertices), oracle | about 170 s | about 10 s |

```
G3_ORACLE_TIMING=1 dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- corpus --filter 'earcut/water-huge$' --angles 30
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- rows --milestone M3 --seconds 600
```

The share per check on water-huge at 30 degrees before: conformity 55 % (classifying boundary vertices that round a few ulps outwards, then
exact distances to every ring edge), quality 32 % (an exact sine per triangle), coverage 6 %; the global pass did not run (above
`GlobalDelaunayLimit`). After, with the global pass running: conformity 3.2 s, segments 2.2 s, coverage 1.8 s, the rest below 1 s each. The
indexed global pass found violations the skipped pass had hidden: conforming Delaunay in the merge zone of a small apex, which the oracle now
excuses like the angle bound there (self-check 7).

### Oracle speed (2026-11-02)

The reference session's timings (`mesh` including its oracle) were dominated by the oracle, not the mesher (`mesh --no-oracle`, #319).
Profiled hot spots, all on the fast path only (the reference path keeps every full scan):

- **AngleBound's merge zone** (`InMergeZone`):
  - source directions in doubles once per source, not per pair and triangle;
  - pairs whose sine is surely above the bound are skipped before the exact test;
  - each pair's sine, zone and apex are memoized;
  - a double filter runs before the exact distance to the apex's source.
- **Segments:**
  - grids over the vertices and the ring edges replace the per-source scans;
  - orientation and distance filters in doubles run before the exact crossing and tube tests (`InTube`, `SurelyOneSide`).
- **Coverage:** `LocateExact` uses a grid over the triangles. The probes beyond the boundary edges scanned every triangle.

The grid is the oracle's own small uniform grid (`BoxGrid`), not the library's quadtrees. The oracle references nothing of
geometry3Sharp, so the compiler proves it shares no code with what it judges (owner decision 2026-11-02).

The changes keep the outcome exactly:
- **The grids:** they return a superset of the full scan's candidates, in ascending order, so the lists, the first match, the BFS path
  and the reported end moves are the same.
- **The double filters:** they only skip tests that are surely false, with error bounds of 1e-12 of the coordinates' magnitude.
  They run only for magnitudes in [1e-140, 1e140], with directions normalised first. The review found an overflow at 1.3e154 and
  an underflow of a product of squared lengths at 2^-270. `ExtremeScales_SameVerdictAndDetailsOnBothPaths` compares fast and
  reference, the detail strings included, at 2^-300 to 2^512.
- **Checked:** the corpus (84 inputs, 420 runs at M1/M2 and M3 at 0/20/25/30) gives the same verdicts and details, merge-zone and
  O11 counts included. The 55 catalogue M3 rows give the same output. `Meshing2OracleModesTests` (fast against reference) passes, and
  the self-check passes on both paths.

Oracle time only (`oracle --input --output`, one process each, this 4-core container):

| Output | before | after |
|---|---|---|
| Herne 373600 q20, snap 0.01 (94 238 triangles) | 69.2 s | 14.7 s |
| Herne 373600 q30, snap 0.01 (241 626 triangles) | 100.7 s | 27.2 s |
| poly2tri debug2, M2 (9 998 triangles) | 66.0 s | 12.3 s |
| earcut water-huge3, M2 (15 500 triangles) | 9.7 s | 6.4 s |
| earcut eberly-6, M2 | 3.4 s | 2.1 s |
| Herne 381000 q20, snap 0.01 (5 656 triangles) | 2.2 s | 2.6 s (noise) |

### Oracle speed: the tube of the sources (2026-11-03)

GEOS's TestOverlay-shapely-829/1 (M2, 935 points, 1 112 segments with many crossings: 37 342 vertices, 74 273 triangles) took the
mesher 2.2 s and the oracle more than 600 s in the reference run. The time went into two checks, each testing a vertex exactly against
the tube of every source: `InventedVertices` (every vertex that is no input point, against all sources) and `Marks` (both ends of every
subsegment). Every rational operation reduces by a GCD. On the fast path only:

- **A grid over the source boxes** (widened by the tube) in `InventedVertices`, the same `BoxGrid` as above. It returns a superset in
  ascending order, so the list of near sources is the same.
- **A double filter before the exact test** (`TubeFilter`), for both checks. It decides "certainly farther" when the distance to the
  source's line, bounded from below, exceeds the tube. It decides "certainly within" when the foot certainly lies on the source and the
  distance to the line, bounded from above, is below the tube. The error bounds are those of the orientation filter (ccwerrboundA, used
  as 1e-15 of the sum of the products). Products that underflow, and subnormal squares, leave it undecided.

The self-checks hold the filter's boundaries:
- the tube's two sides on a diagonal source;
- a vertex on a source's extension just beyond its end, inside its box (the foot condition);
- the error band, where the filter must not decide;
- exact zeros on axis-parallel sources.

They run on both paths. Each unsound mutation of the filter's conditions makes one of them fail. The review's mutants are covered
too: the foot's lower end, the exact-zero shortcut and the cross product's error in the upper bound. A fuzz test,
`Meshing2OracleTubeFilterTests`, compares the filter with the exact distance at the tube's boundary in the frames 2^-300 to 2^512.

Oracle time only (`oracle --input --output`, one process each, this 4-core container):

| Output | before | after |
|---|---|---|
| GEOS shapely-829/1, M2 (74 273 triangles), total | 714 s | 20 s |
| of it InventedVertices | 540 s | 0.7 s |
| of it Marks | 158 s | 0.6 s |

`Segments` (13.6 s here) keeps its own filters (`InTube`, with a far side only).

### Conformity searches: certified STRtree pruning (2026-11-08, #411)

On the fast path (binary64 output) `Conformity` finds the used vertices that touch a triangle and the properly crossing edge pairs with
NetTopologySuite STRtrees (an oracle-only dependency) and certified pruning: a point node is skipped when the affine maximum of a triangle
edge's orientation over its closed box is negative; an edge node when its containing polygon (the exact endpoint hull up to 16 vertices,
else its box corners) lies on one closed side of the query line, or the query segment on the closed outer side of a polygon edge. The leaf
tests are the oracle's unchanged `OrientV` filter with the exact fallback. The reference path keeps the sweep (`BoxPairs`). Proofs,
controls and measurements: [OracleIndexPilot](../OracleIndexPilot/README.md).

What it costs and gains (edge component, one 2-CPU container): where edge boxes overlap massively the sweep is quadratic and the hull
search wins (a 301 453-triangle former timeout: 5.9 s against 1.7 s for 4096 sampled queries; a comb of 8000 diagonal chains: 6.4 s
against 1.4 s); on convex boundaries, where few nodes can be pruned, it stays about 3-4 times slower than the sweep (a 60 000-point
lens: 0.25 s against 0.93 s), growing like n log n.

| Variable | Values | Default |
|---|---|---|
| `G3_ORACLE_POINT_INDEX` | `strtree`, `sweep` | `strtree` |
| `G3_ORACLE_EDGE_INDEX` | `strtree-hulls`, `sweep` | `strtree-hulls` |

Unset, empty or blank means the default; case and surrounding blanks do not matter. Any other value stops the command at its start
(exit code 2) and `Oracle.Check` before any work, with the variable, the value and the accepted values. With
`Oracle.CheckFastPathForTests` (the oracle tests) both searches are compared with the sweep pair for pair
(`Meshing2OracleStrtreeTests`, `Meshing2OracleFastPathCheckTests`).

`G3_ORACLE_TIMING` laps: the former `conformity` lap is now `conformity: point-triangle`, `conformity: edge-crossings` and
`conformity: remaining` (duplicate and unused vertices, the domain). `recheck.py` reads lap names generically (`ORACLE <name> <ms> ms`).

## ALKIS tiles: fetch, prepare, sample (2026-11-12)

Real cadastral data, fetched at run time from the original source and never committed: Geobasis NRW, `opengeodata.nrw.de`, product
"Grundrissdaten vereinfacht" (`produkte/geobasis/lk/akt/gru_vereinfacht_gpkg`, licence dl-de/zero-2-0). The host delivers one GeoPackage per
district (Kreis or kreisfreie Stadt, 32 to 263 MB zipped), not per tile; the layers used are `Flurstueck` (parcels) and `GebauedeBauwerk`
(buildings), `Nutzung` (land use) only to classify tiles in the sample. Scripts in `corpus/` (Python 3 standard library only):

| Script | Does |
|---|---|
| `alkis_tiles.py` | downloads a district (cache dir, archive SHA-256 printed), prepares tiles; `--herne` = the three Herne tiles of `herne_ratchet.py` |
| `alkis_sample.py` | the stratified, seeded sample (`--plan`, `--draw`), see its docstring for the rule |
| `alkis_run.py` | runs `mesh` (mesher, then the oracle) per input, one process each, resumable `results.jsonl`, flags SLOW / SLOW-ORACLE / STEINER / INVALID / CRASH / TIMEOUT |

Preparation of a tile (fixed, the same for Herne and the sample): a square of 200 m whose south-west corner is the tile name
(`easting_northing`, UTM 32N); the whole boundary rings (not clipped) of every parcel and building whose bounding box intersects the
tile; one point per coordinate pair and one segment per point pair; no rings, holes or regions (the domain is the convex hull); coordinates
as in the source, `snap_tolerance 0.01`, `steiner_limit 200000`, `resolve_crossings 1`. Files: `m2_<tile>s.txt` (M2), `base_<tile>_q<20|30>s.txt`
(`conforming 1`), `cq_<tile>_q<20|30>s.txt` (`mode constrained`). The tile size and the "not clipped" rule are not written in older notes; they
were read off the tile names, `MESHING2D_SPEC.md` (100 to 200 m tiles) and `MESHING2D_HULL_GRID.md` (Herne points outside the tile), and checked
against the recorded constrained-mode counts (below).

**Reproducibility.** The host's "akt" data change over time, so a sample or a Herne result is reproducible per archive SHA-256: `alkis_tiles.py` prints it, and `alkis_sample.py` writes the archives (file, size, SHA-256) and the tile list into `sample.json`. `--only` and `--first` select from the full draw and never change it (`test_alkis_sample.py`, offline, in CI).

**Herne, fetched and prepared by `alkis_tiles.py --herne` (archive sha256 `1d92eb85...39232`, 2026-11-12, master `2b26172`).** All 12 runs of
`herne_ratchet.py` are VALID, RefinementPinch 0, exit 0. Input sizes: 371800 474 points / 513 segments, 373600 1 713 / 1 925, 381000 323 / 333.

| Run | triangles now | recorded (document) |
|---|---|---|
| cq 371800 q20 / q30 | 7 502 / 24 006 | 7 506 / 24 433 (SMALL_ANGLES) |
| cq 373600 q20 / q30 | 57 085 / 153 886 | 57 113 / 154 284 (SMALL_ANGLES) |
| cq 381000 q20 / q30 | 3 051 / 8 221 | 3 053 / 8 315 (SMALL_ANGLES) |
| base 371800 q20 / q30 | 13 315 / 31 145 | 20 912 / 49 835 (GRADING, 2026-11-04) |
| base 373600 q20 / q30 | 83 933 / 157 954 | 91 827 / 206 700 (GRADING); 241 626 at q30 (2026-11-03) |
| base 381000 q20 / q30 | 3 740 / 8 290 | 5 384 / 12 990 (GRADING) |

The constrained-mode counts agree within 1.7 %, so the input is the same. The base counts are lower than the older tables because those predate the
small-angle rule in the conforming mode (`MESHING2D_SMALL_ANGLES_CONFORMING.md`, 2026-11-08); these numbers are the new reference. Not tuned.

### ALKIS sample run (2026-11-12)

41 tiles of 200 m from 11 districts, drawn by `corpus/alkis_sample.py` (seed `g3-alkis-2026-11-12`, 10 disjoint strata, rule fixed before the
first run), 5 runs per tile (M2; M3 default mode q20 and q30; M3 constrained mode q20 and q30), 205 runs, snap 0.01 m, Steiner limit 200 000.
Library: master `7668b57`, 4-core container, one process at a time, one run each (JIT included; times are indicative). Commands:
`alkis_sample.py --draw --cache <dir> --out <dir>`, then `alkis_run.py --sample <dir>`. Fetch: 1.7 GB of district archives (the host serves no
single tiles); their SHA-256 are in `sample.json` (`archives`), the data are reproducible per archive hash. Wall time 2800 s, of which the mesher
228 s and the oracle 2161 s.

**Result: 202 of 205 runs VALID, 3 INVALID. No crash, no hang, no mesher failure, no Steiner-limit hit, no mesher run above 20 s (longest
6.6 s).** The oracle took more than 20 s on 42 runs (the dense tiles; longest 56 s, `base_366000_5637200_q30s`). A silent drop (an
unused input vertex, an uncovered segment) is a verdict of the oracle and would show as INVALID. Cells: triangles / mesher time / oracle time.

| stratum | district | tile | points / segments | M2 | base q20 | base q30 | cq q20 | cq q30 |
|---|---|---|---|---|---|---|---|---|
| tiny | Köln | 349200_5653200 | 2204 / 2652 | 4540 / 375 ms / 6.8 s | 55809 / 2829 ms / 42.0 s | 127856 / 3476 ms / 54.9 s | 28285 / 1900 ms / 27.2 s | 92026 / 2585 ms / 45.9 s |
| tiny | Düsseldorf | 345800_5683600 | 1825 / 2134 | 3791 / 465 ms / 8.1 s | 54836 / 2283 ms / 39.2 s | 114648 / 3576 ms / 49.6 s | 37217 / 2399 ms / 25.0 s | 101909 / 3069 ms / 40.2 s |
| tiny | Duisburg | 346800_5695800 | 1432 / 1821 | 2919 / 336 ms / 2.7 s | 31652 / 1480 ms / 20.8 s | 73794 / 2563 ms / 31.6 s | 24177 / 1634 ms / 18.7 s | 69247 / 2062 ms / 31.5 s |
| tiny | Dortmund | 400000_5703800 | 1869 / 2184 | 3751 / 351 ms / 5.0 s | 29410 / 1456 ms / 23.6 s | 68260 / 2247 ms / 34.1 s | 21522 / 1599 ms / 17.8 s | 63151 / 1957 ms / 32.7 s |
| huge | Euskirchen | 332400_5586800 | 165 / 169 | 311 / 87 ms / 0.2 s | **INVALID** | 34337 / 2071 ms / 6.7 s | 10735 / 892 ms / 3.3 s | 26403 / 1404 ms / 5.2 s |
| huge | Siegen-Wittgenstein | 437400_5619400 | 903 / 947 | 1787 / 212 ms / 0.9 s | 11689 / 834 ms / 4.2 s | 25621 / 1505 ms / 9.2 s | 9271 / 844 ms / 3.9 s | 24574 / 1251 ms / 9.1 s |
| huge | Höxter | 507600_5728000 | 632 / 674 | 1258 / 211 ms / 0.8 s | 6392 / 548 ms / 2.2 s | 14824 / 958 ms / 4.1 s | 5203 / 536 ms / 2.0 s | 13781 / 866 ms / 3.5 s |
| huge | Borken | 345400_5739200 | 287 / 300 | 562 / 163 ms / 0.2 s | 28973 / 1405 ms / 7.1 s | 54073 / 1801 ms / 10.9 s | 19080 / 1536 ms / 5.2 s | 50601 / 1775 ms / 10.2 s |
| mining | Rhein-Erft-Kreis | 329800_5643000 | 277 / 291 | 542 / 154 ms / 0.3 s | 4251 / 393 ms / 1.7 s | 7485 / 517 ms / 2.0 s | 2948 / 351 ms / 1.0 s | 7471 / 549 ms / 1.9 s |
| mining | Düren | 315200_5639000 | 159 / 179 | 306 / 115 ms / 0.2 s | 17471 / 1065 ms / 4.7 s | **INVALID** | 11738 / 1016 ms / 3.7 s | 28438 / 1476 ms / 6.6 s |
| mining | Rhein-Erft-Kreis | 331000_5641400 | 138 / 146 | 261 / 117 ms / 0.2 s | 3839 / 356 ms / 1.2 s | 6815 / 508 ms / 1.8 s | 2560 / 350 ms / 0.7 s | 6731 / 482 ms / 1.3 s |
| mining | Düren | 326600_5640000 | 189 / 200 | 367 / 120 ms / 0.2 s | 3940 / 468 ms / 1.4 s | 8755 / 675 ms / 2.1 s | 2677 / 405 ms / 0.8 s | 7248 / 514 ms / 1.6 s |
| river | Duisburg | 345600_5702400 | 366 / 399 | 719 / 184 ms / 0.4 s | 9727 / 677 ms / 2.6 s | 21299 / 978 ms / 4.4 s | 7397 / 699 ms / 1.8 s | 21246 / 1264 ms / 4.2 s |
| river | Köln | 362400_5639600 | 501 / 516 | 982 / 191 ms / 0.6 s | 13809 / 961 ms / 5.0 s | 30287 / 1649 ms / 10.9 s | 9698 / 777 ms / 3.4 s | 26623 / 1521 ms / 8.0 s |
| river | Düsseldorf | 344800_5677000 | 1347 / 1553 | 2889 / 575 ms / 4.6 s | 116467 / 3615 ms / 41.1 s | 256200 / 6640 ms / 55.6 s | 61684 / 2418 ms / 23.6 s | 183943 / 4386 ms / 40.4 s |
| river | Dortmund | 397000_5712600 | 362 / 396 | 695 / 173 ms / 0.4 s | 9084 / 754 ms / 2.9 s | 18935 / 937 ms / 5.5 s | 6627 / 640 ms / 2.1 s | 17178 / 883 ms / 4.6 s |
| industrial | Duisburg | 339000_5699200 | 979 / 1019 | 1991 / 256 ms / 2.1 s | 17992 / 1095 ms / 6.3 s | 38334 / 1781 ms / 10.1 s | 13061 / 944 ms / 5.2 s | 38276 / 1322 ms / 9.4 s |
| industrial | Dortmund | 402200_5707000 | 412 / 461 | 808 / 182 ms / 0.4 s | 4996 / 423 ms / 1.7 s | 12025 / 716 ms / 2.7 s | 4012 / 423 ms / 1.2 s | 11914 / 721 ms / 2.5 s |
| industrial | Rhein-Erft-Kreis | 351400_5637800 | 1127 / 1211 | 2238 / 265 ms / 2.4 s | 11829 / 767 ms / 5.3 s | 29719 / 1237 ms / 11.8 s | 9756 / 742 ms / 4.7 s | 28035 / 1054 ms / 11.3 s |
| industrial | Duisburg | 342400_5701400 | 327 / 337 | 627 / 156 ms / 0.3 s | 10252 / 800 ms / 3.8 s | 21362 / 1098 ms / 5.3 s | 7806 / 719 ms / 2.3 s | 20911 / 1188 ms / 5.2 s |
| forest | Euskirchen | 336000_5597800 | 229 / 239 | 446 / 129 ms / 0.2 s | 1806 / 276 ms / 0.6 s | 3958 / 398 ms / 1.0 s | 1333 / 295 ms / 0.4 s | 3800 / 382 ms / 1.0 s |
| forest | Siegen-Wittgenstein | 459400_5642800 | 960 / 1030 | 1906 / 245 ms / 1.2 s | 10795 / 687 ms / 4.2 s | 24426 / 1291 ms / 8.3 s | 8485 / 762 ms / 3.3 s | 23795 / 1077 ms / 8.1 s |
| forest | Höxter | 528800_5721000 | 1316 / 1426 | 2649 / 297 ms / 2.0 s | 16774 / 1011 ms / 9.4 s | 38108 / 1818 ms / 20.2 s | 11605 / 910 ms / 6.1 s | 34500 / 1416 ms / 17.6 s |
| forest | Düren | 324000_5625800 | 149 / 152 | 283 / 104 ms / 0.1 s | **INVALID** | 44042 / 1535 ms / 7.5 s | 2413 / 292 ms / 0.9 s | 6683 / 578 ms / 1.4 s |
| farmland | Borken | 342800_5750200 | 260 / 271 | 483 / 121 ms / 0.4 s | 8962 / 729 ms / 3.0 s | 17631 / 1133 ms / 4.6 s | 5782 / 597 ms / 2.0 s | 15729 / 860 ms / 3.7 s |
| farmland | Höxter | 518000_5712800 | 157 / 162 | 299 / 101 ms / 0.2 s | 4062 / 333 ms / 1.0 s | 9806 / 610 ms / 2.1 s | 2599 / 315 ms / 0.7 s | 7415 / 545 ms / 1.6 s |
| farmland | Düren | 315000_5647000 | 75 / 80 | 127 / 80 ms / 0.1 s | 3534 / 349 ms / 1.1 s | 10209 / 738 ms / 2.9 s | 3140 / 387 ms / 1.1 s | 7518 / 522 ms / 1.6 s |
| farmland | Euskirchen | 336800_5606000 | 160 / 173 | 301 / 106 ms / 0.2 s | 3265 / 320 ms / 1.1 s | 8425 / 580 ms / 2.2 s | 1950 / 309 ms / 0.8 s | 5069 / 439 ms / 1.4 s |
| village | Euskirchen | 342400_5600000 | 694 / 740 | 1373 / 199 ms / 0.7 s | 6009 / 453 ms / 2.0 s | 13975 / 735 ms / 4.0 s | 4872 / 469 ms / 1.6 s | 13779 / 653 ms / 3.7 s |
| village | Höxter | 504400_5723200 | 611 / 636 | 1204 / 167 ms / 0.6 s | 7020 / 481 ms / 2.2 s | 15402 / 921 ms / 5.0 s | 5248 / 498 ms / 1.7 s | 14218 / 842 ms / 4.3 s |
| village | Borken | 322000_5745000 | 593 / 626 | 1177 / 184 ms / 1.0 s | 4482 / 387 ms / 1.9 s | 10560 / 711 ms / 3.1 s | 3848 / 412 ms / 1.5 s | 10503 / 719 ms / 2.9 s |
| village | Siegen-Wittgenstein | 427200_5642800 | 639 / 662 | 1262 / 188 ms / 0.6 s | 7431 / 538 ms / 2.0 s | 17161 / 1029 ms / 3.9 s | 5454 / 505 ms / 1.6 s | 14974 / 877 ms / 3.4 s |
| suburb | Bielefeld | 468800_5763400 | 1062 / 1194 | 2143 / 351 ms / 1.9 s | 12129 / 915 ms / 6.0 s | 29242 / 1260 ms / 12.2 s | 10048 / 887 ms / 4.3 s | 27838 / 1637 ms / 10.7 s |
| suburb | Dortmund | 392600_5714800 | 1170 / 1254 | 2392 / 242 ms / 3.0 s | 55265 / 2015 ms / 21.7 s | 119560 / 2814 ms / 36.3 s | 32644 / 1473 ms / 13.1 s | 108303 / 2523 ms / 32.1 s |
| suburb | Köln | 357800_5637800 | 1000 / 1084 | 1994 / 253 ms / 1.8 s | 11974 / 793 ms / 5.8 s | 27983 / 1203 ms / 10.0 s | 9539 / 891 ms / 4.8 s | 26894 / 1139 ms / 9.6 s |
| suburb | Düsseldorf | 346200_5689200 | 1246 / 1354 | 2538 / 388 ms / 2.4 s | 35603 / 1960 ms / 18.4 s | 77719 / 2486 ms / 30.5 s | 22926 / 1349 ms / 12.3 s | 69389 / 2265 ms / 26.5 s |
| centre | Köln | 356800_5650800 | 2325 / 2660 | 4745 / 534 ms / 10.9 s | 38216 / 2190 ms / 35.0 s | 87456 / 2727 ms / 44.7 s | 27286 / 1762 ms / 28.1 s | 76179 / 2668 ms / 42.0 s |
| centre | Düsseldorf | 349600_5675600 | 1911 / 2125 | 3863 / 439 ms / 7.1 s | 42061 / 2438 ms / 27.6 s | 96429 / 2885 ms / 40.2 s | 27321 / 1820 ms / 21.4 s | 81378 / 2456 ms / 35.4 s |
| centre | Dortmund | 400000_5704200 | 1888 / 2078 | 3793 / 411 ms / 6.1 s | 33791 / 1679 ms / 24.5 s | 74198 / 2634 ms / 35.1 s | 18598 / 1518 ms / 15.4 s | 69963 / 2659 ms / 33.0 s |
| centre | Köln | 366000_5637200 | 1080 / 1243 | 2146 / 340 ms / 1.8 s | 60880 / 2677 ms / 48.6 s | 94130 / 3302 ms / 55.6 s | 44951 / 2225 ms / 18.9 s | 92023 / 2770 ms / 32.1 s |
| centre | Düsseldorf | 345600_5681800 | 2034 / 2232 | 4189 / 420 ms / 7.0 s | 60831 / 2126 ms / 35.7 s | 130120 / 3080 ms / 43.1 s | 38684 / 2495 ms / 26.7 s | 117081 / 2825 ms / 39.1 s |

**Findings** (every INVALID; minimized by delta debugging over the segments, small enough to post in an issue). The first version of the draw let a cell
count for two strata and changed 7 of the 41 tiles when corrected; the table above is the corrected draw, and the first draw's extra findings are listed too:

| Run | Verdict | Minimal input | Issue | On the head of #724 (dcef774) |
|---|---|---|---|---|
| default q20, Euskirchen 332400_5586800 (huge parcels) | AngleBelowBound | 7 points, 4 segments | #723 | VALID |
| default q20, Euskirchen 324000_5625800 (forest) | AngleBelowBound | not minimized | #723 (same signature) | VALID |
| default q30, Rhein-Erft 315200_5639000 (mining) | NotDelaunayLocal / Global | 6 points, 4 segments (`min_angle_deg 30`, `conforming 1`) | #728 | INVALID |
| first draw only: default q20 and q30, Düsseldorf 343600_5678000 and Köln 366200_5642600 (centre; 4 runs) | NotDelaunayLocal / Global | not minimized (25 000 to 128 000 triangles) | #728 | not replayed |
| first draw only: constrained q30, Köln 366200_5642600 | AngleBelowBound, below 30 degrees | 6 points, 3 segments (`mode constrained`) | #729 | INVALID |

An independent exact check of the output of the mining input (#728) finds the same non-Delaunay edge as the oracle. The oracle time is a finding of its
own, not a mesher defect: it takes up to 55 s here and up to 127 s on the first draw's dense tiles.

Reproduce: write the tile with `alkis_tiles.py --district <key> --tile <tile>` (or take the minimal inputs from the issues) and run
`dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- mesh --input <file> --output <out> --milestone M3`.

**Job started by hand.** `.github/workflows/nightly.yml`, job `alkis`, only with the input `alkis_only` (before a release or after a change to the 2D meshers; the daily run dropped it on 2026-12-25, the generated `QualityMesh2ParcelTests` stand for it in the normal tests): the first tile of each stratum (10 tiles, 50 runs, about 11 minutes). `alkis_run.py --known
alkis_known.json` exits 1 on a failing run that is not listed and on a listed run that now passes (a ratchet like `herne_ratchet.py`). The rest of the sample runs by hand. The cache is saved right after the preparation, so a night with a finding still fills it. If the host is down the job fails at "Cache key", before any run (expected for a nightly). `alkis_known.json` is empty since #724 (the one finding of the subset, #723, is fixed).
Cost on GitHub (ubuntu-latest, `workflow_dispatch` with `alkis_only`, 2026-11-12): cold (cache miss) 10.6 min of job time: fetch and prepare 60 s (about 1 GB of district archives), build 19 s, mesher and oracle 9.0 min; warm (cache hit, the prepared inputs of about 2 MB) 6.2 min: build 13 s, mesher and oracle 5.7 min. The runs differ by the runner, not only by the cache; the cache saves the download and the preparation (about 1 min and 1 GB).

## Herne ratchet and the snapped-area report (2026-11-03)

`herne_ratchet.py` meshes the 12 Herne runs (prepared ALKIS tiles, snap 0.01 m, not in the repository; `--inputs <dir>`), judges them
at M3, and exits non-zero unless every run is VALID and its RefinementPinch count (a known violation of the strict decision on Q17,
listed by the oracle without failing; `docs/internal/design/MESHING2D_HULL_GRID.md` section 8) equals its limit exactly. A run with fewer
lowers its limit in the script with the change that removed them. `--snapped-area` adds the mesh area minus the snapped domain's
(exact, px²); CI does not run it, and `oracle`, `rows` and `corpus` take the same switch.

| Run (q20 / q30) | RefinementPinch | mesh - snapped area, px² | oracle, #362 → this change, s | with --snapped-area, s |
|---|---|---|---|---|
| base 371800 | 215 / 217 | 0 / 0 | 4.3 → 4.2 / 6.0 → 6.4 | 6.9 / 12.4 |
| base 373600 | 64 / 66 | 0.5 / 0.5 | 21.1 → 22.4 / 49.6 → 51.6 | 48.6 / 76.5 |
| base 381000 | 21 / 21 | 21.5 / 24.5 | 3.2 → 2.9 / 3.5 → 4.0 | 3.6 / 4.5 |
| cq 371800 | 85 / 217 | 0 / 0 | 3.2 → 3.5 / 5.7 → 5.5 | 4.6 / 12.2 |
| cq 373600 | 44 / 66 | 0 / 0.5 | 11.2 → 10.1 / 32.9 → 29.0 | 33.0 / 58.0 |
| cq 381000 | 11 / 21 | 7.5 / 24.5 | 2.8 → 2.3 / 3.3 → 3.3 | 2.5 / 4.2 |
| total | | | 146.9 → 145.2 | 267.0 |

One run each, one process at a time, this 4-core container; the oracle's new rules cost 0 to 10 % per run (noise included), the
report 2.3 to 3.6 times on the large runs.

## The golden master

`golden/m1.json` holds one row per case of the CI subset: fingerprints, counts, status, exact quality values; no times and no mesh data. The format is defined in
[docs/internal/design/MESHING2D_GOLDEN_FORMAT.md](../../docs/internal/design/MESHING2D_GOLDEN_FORMAT.md), so that other producers can make comparable rows without our code.

- **Checked** by `Meshing2GoldenTests` in the normal test suite, on net10 (Linux in CI, Windows locally) and net48 (Windows), and by `golden check`. A different value fails.
- **Updating:** `golden update --milestone M1 --reasons <file>`, with one line `<case><TAB><reason>` per new, changed or removed row. It refuses all of it if a case fails the oracle or the differential, or has no reason. In a pull request CI compares
  with the base branch: a changed row without a new reason fails (`golden verify-changes`). The reviewer sees the reasons in the diff; an update without a reason counts as a regression.
- **M2 and M3 have no rows yet**, because nothing has passed their gates: [plan, section 4](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESHING2D_PLAN.md).
- **Rows of another producer** stay out of the repository until the owner decides: `compare --rows <file>` or `G3_MESH2_REFERENCE_ROWS`, skipped with a message if absent, not in CI.
- **Our output as a file**, to set beside a reference output: `mesh --case <id> --output <file>` runs the candidate of the golden rows (the same one and
  the same options) on a case and writes the result in the plain text output format (format, section 4), or as Triangle's `.node` / `.ele` / `.poly`
  files when `<file>` ends so (the common exchange format of 2D meshers; written from Triangle's published format description, no Triangle code).
  `mesh --input <file> --output <file>` takes an input file: the plain text input format, or Triangle `.poly` / `.node` (the domain is what
  the segments enclose, as Triangle `-p` gives it, mapping and limits in the [g3cli README](../../tools/g3cli/README.md#triangle-files-poly-node-ele);
  hole points remove holes, regional attributes are integer labels; quality options from
  `--min-angle`, `--max-area`, `--steiner-limit`). An input equal to a case (the same input_sha256, eg written by `case`) is that case: judged with
  its expectations and compared with its golden row. Any other input is judged with the default expectations of its milestone (`--milestone`, or
  inferred from its options), which know nothing a case states (a required failure, stated areas, kept or removed points), so its exit code 1 means
  "the oracle objects under default expectations", not necessarily a fault of the mesher. It prints the row's fingerprints, the oracle's verdict
  and the comparison with the golden row; exit code 0 if valid and equal (or no row), 1 if invalid or different, if the mesher threw, or if Triangle
  files were asked for a failed result (they have no failure status; none are written), 2 for wrong usage, an unreadable input, an output
  directory that does not exist, or an option or input the mesher refuses (eg a snap tolerance too small for the coordinates, or a snap
  tolerance with `--milestone M1`, whose Delaunay mesher has none). The written files read back give the golden row's fingerprints (`Meshing2MeshCommandTests`). A snap tolerance (in the text input, or `--snap-tolerance` for Triangle input) is applied by the candidates as in the golden rows (m2.snap, #277).

  ```
  dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- mesh --case f-23/angle-20 --output ours.txt
  #   triangles_fp b26c528c..., subsegments_fp b03956b9..., vertices_fp d265ee67..., oracle VALID, golden: same as the recorded row
  dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- mesh --case f-23/angle-20 --output ours.ele    # ours.node, .ele, .poly
  dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- mesh --input lake.poly --output lake_ours.ele --min-angle 30
  ```

## Constrained-quality golden gate

The default M3 golden file and `golden/m3-constrained.json` are separate suites.
The constrained suite contains all 52 covered, non-slow M3 catalogue cases that
do not explicitly require Conforming. It creates fresh canonical inputs with
`mode constrained`, so their hashes differ from the default inputs. F-38/a–e run
with the angle check enabled, as in #394. The independent oracle must accept each
result before it is recorded, and it is rerun on every check; matching a stored
fingerprint alone cannot excuse an invalid output.

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -- golden check --milestone M3 --mode constrained
dotnet run --project benchmarks/Meshing2Benchmark -c Release -- golden update --milestone M3 --mode constrained --reasons /tmp/reasons.tsv
```

Updates require a per-row reason, just like the default suite. `--mode constrained`
requires M3; a missing or unknown mode value is a usage error. `ci` checks this
suite as well as default M1/M2/M3. `Meshing2GoldenTests` runs it on net10.0 and
net48, including negative mode selection and fresh-instance isolation controls.
No default golden row or production mesher is changed by this addition.

Two rows intentionally record a reached Steiner limit (f-12/b and f-37); their
limit/bad-triangle fields are protected too. An oracle-valid limited output is
not a claim that every requested quality bound was achieved.

The [reference recheck tools](rechecks/README.md) separately regenerate historical
exceptions against pinned public inputs. They retain failures/timeouts and do not
promote reference rows into golden truth.

## The quality mesher on jittered parcels: pair-key hashing (2026-11-10, QA 2.0 T5)

```
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --quality --sizes 30,60,90,120,240
```

A side x side grid of square rings sharing their borders, the inner corners jittered by a quarter cell, `QualityMesh2` at 30 degrees, the mesher alone,
one run after the warm-up, with a snap pixel of 1/64 cell (`parcels-snap`) and without (`parcels`). Linux container, 4 cores, net10. This is the proxy for
the Herne tiles, which are not in the repository.

The 64-bit pair keys of the refinement (source pairs of the small-angle cache, unsplittable pieces, grid cells) used the default hash of a long, lo ^ hi, which for
(a << 32) | c is a ^ c: neighbouring ids fall on a few dozen values, so 200 000 pairs made one chain per lookup. 20 of the 22 seconds of the 56 000 triangle snap run
were in `SpansSmallAngle` (profile by stopwatches around the phases of `Compute`, `Bad` and `SpansSmallAngle`; `SplitSegment` itself was 1 %). The pair keys now use the
shared `EdgeKeyComparer`; the meshes are the same (same triangle counts, the golden rows unchanged).

| side | triangles (snap) | before ms | after ms | triangles (no snap) | before ms | after ms |
|---|---|---|---|---|---|---|
| 30 | 3 429 | 340 | 274 | 3 352 | 53 | 51 |
| 60 | 13 610 | 890 | 384 | 13 760 | 553 | 87 |
| 90 | 31 684 | 5 540 | 821 | 31 833 | 3 858 | 252 |
| 120 | 56 032 | 22 279 | 1 612 | 54 329 | 17 969 | 298 |
| 240 | 219 395 | not run | 7 823 | 226 612 | not run | 2 081 |

The triangle counts before the fix are the same (3 429, 13 610, 31 684, 56 032 with snap; 3 352, 13 760, 31 833, 54 329 without). After the fix the no-snap run is near linear (4.2x the triangles, 7x the time from 120 to 240); the snap run grows 3.9x the triangles in 4.9x the time, the rest
is not the hash (snap rounding itself, 1.5 s at 56 000 triangles in the profile): a follow-up.

## The lfs yardstick (2026-11-17)

`dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- lfs [--cases f-11/a,f-11/b,f-40/angle-33.75] [--levels 6]`
meshes the cases with `QualityMesh2` (default and constrained quality) and integrates I = ∫ 1/lfs² (Ruppert's local feature
size) over the output; it prints the triangles per unit of I for ours and for the reference counts of MESHING2D_GRADING.md.
Results and reading: [GEOGRAM_MEASUREMENTS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/GEOGRAM_MEASUREMENTS_2026-11.md), item 2.

## Quality statistics per angle bound (2026-11-30, grading step 0)

`dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- angles [--cases f-11/a,...|all] [--angles case,20,30,33] [--repeats 3] [--no-oracle] [--mode constrained] [--reduce] [--smooth n]`
meshes each case with `QualityMesh2` at its own minimum angle and at 20, 30 and 33 degrees (`AngleStats.cs`) and prints per run:
triangles and vertices, the reference row where one is recorded (only the rows of
[MESHING2D_REFERENCE_COMPARISON.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESHING2D_REFERENCE_COMPARISON.md) section 3 and
[MESHING2D_GRADING.md](../../docs/internal/design/MESHING2D_GRADING.md) section 1) and the ratio to it, the smallest, median smallest and
largest angle, the share of triangles with a smallest angle below 20 / 30 degrees and a largest angle above 90 / 120 / 150 degrees,
for the cluster cases the vertices per octave of distance from the cluster (octaves from 4 eps to 1/4), the mesher time (median of
`--repeats`) and the oracle's verdict. Cases: the catalogue rows named, and procedural inputs `p/cluster-k` (f-11's three points at
2^-k), `p/pair-k` (two points 2^-k apart), `p/slit-k` (a hole 2^-k wide), `p/random-n` (n random integer points), `p/comb-n` (n
teeth). `--coarsen-local` sets `CoarseningLocalSmoothing` with `--coarsen` (raw: `perf/angles-coarsen-local-2026-12-01-net10.txt`); `--max-angle d` sets a maximum angle on every case (raw before/after of the MaxAngle split point: `perf/angles-maxangle-*-2026-12-01-net10.txt`, of the two phases with relocation: `perf/angles-maxangle-relocate-2026-12-01-net10.txt`); `--reduce` and `--smooth` switch on the existing post-passes O14 and O15. Raw output:
[perf/angles-2026-11-30-net10.txt](perf/angles-2026-11-30-net10.txt) (master cfdc5540; default mode, constrained mode, then
`--reduce`). Every run is judged ok. The reading is in [MESHING2D_GRADING.md](../../docs/internal/design/MESHING2D_GRADING.md) section 5.

## The planar-map stress measurement (2026-11-22)

`dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- planarmap [--kinds soup,bundle,pencil-exact,pencil-near,junction-ulp,junction-tiny,overlap-exact,overlap-near,tchain] [--sizes small,large|<n>] [--tolerances 0,9.5367431640625e-07] [--repeats 3] [--judge [--judge-limit 40000]]`
runs `ConstrainedDelaunayMesh2` as an exact planar map on procedural segment sets that are near-degenerate in the ways projected 3D
curves are (`PlanarMapStress.cs`): a random soup as the reference, bundles of near-parallel segments, many segments through one point,
ends that almost meet, collinear overlaps, a chain of T-junctions. Per row: the crossing and contact pairs and the time to find them
alone (`detect`, a grid and the filtered exact `Orient2d`: the floor of any arrangement method), status, output size, median time,
allocation, the Delaunay triangulation of the output's vertices alone, with a snap tolerance the time of `SnapRounding2.Apply` alone
with its rounds and points, and with `--judge` the oracle's verdict (every kind of violation with its count). A measurement, not a gate;
exit code 1 if a result is `Failed` or judged invalid. The vertex counts are the used vertices (the mesh keeps merged input points). Raw output: `perf/planarmap-*-net10.txt`. Results, reading and the four findings (a
`NodingLimit` on heavy collinear overlap, superlinear edge recovery on near-parallel bundles, the cost of snap rounding on long
segments with many hot pixels, a marker disagreement of mesher and oracle under snap rounding):
[ROBUST_PLANAR_MAPS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ROBUST_PLANAR_MAPS_2026-11.md).

### SnapRounding2 certified filters, 64-bit span sort, query-point restore, and O(1) Origin dedup (2026-11-28)

```sh
DOTNET_TieredPGO=0 dotnet run -c Release -f net10.0 --no-build --project benchmarks/Meshing2Benchmark -- \
  planarmap --kinds soup,bundle,overlap-near,tchain --sizes small --tolerances 9.5367431640625e-07,0.0009765625 --repeats 3
```

Paired before (`origin/master` `2959dfaa`, `geometry3Sharp.dll` SHA-256 prefix `0518d61f5cdc4d15`) vs after (`2b708ba0fbac868a`; final binary `935de858d1d6214a` after removing two unreachable checks in `EntryInterval` and adding a `+Infinity` guard in `TryCrossingPixelFast`) on the same idle Linux VM (.NET 10.0.15, 2 cores, x64; `total_ms` is median of 3 runs of `ConstrainedDelaunayMesh2`, `alloc_mb` is current-thread allocations of one full mesher run, `snap_ms` is `SnapRounding2.Apply` alone). All output counts (`status`, `vertices`, `used_vertices`, `triangles`, `subsegments`, `snap_rounds`, `snapped_points`) and the bit-identical golden corpus hash (`SnapRounding2_ProceduralCorpus_MatchesGoldenBitIdenticalHash`) are unchanged.

| Case | Tol | Before `snap_ms` | After `snap_ms` | Snap speedup | Before `total_ms` | After `total_ms` | Before MB | After MB |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `soup` (500) | 2^-20 | 808.0 | 285.4 | 2.83x | 1313.9 | 700.2 | 422.6 | 169.4 |
| `soup` (500) | 2^-10 | 1320.3 | 389.9 | 3.39x | 2039.0 | 1102.9 | 597.0 | 166.5 |
| `bundle` (250) | 2^-20 | 4832.9 | 1040.1 | 4.65x | 5171.2 | 1446.6 | 1766.0 | 677.9 |
| `bundle` (250) | 2^-10 | 396.7 | 96.2 | 4.12x | 490.3 | 172.0 | 173.7 | 79.9 |
| `overlap-near` (1984) | 2^-20 | 1992.9 | 449.0 | 4.44x | 3137.5 | 1507.0 | 1389.6 | 465.2 |
| `overlap-near` (1984) | 2^-10 | 1425.1 | 328.3 | 4.34x | 2393.1 | 1263.1 | 1002.0 | 337.4 |
| `tchain` (10001) | 2^-20 | 250.0 | 138.9 | 1.80x | 455.4 | 328.4 | 154.4 | 95.3 |
| `tchain` (10001) | 2^-10 | 248.0 | 123.2 | 2.01x | 353.4 | 228.9 | 138.4 | 66.1 |

## M1 kernel speed: radix insertion order, deferred validation formatting, hot-path loops (2026-11-29)

Paired before (`master` `cddd95f4`, after `#1824` and `#1853`) vs after on the same Linux container (.NET 10.0.15, 2 cores, x64, `Release`, `DOTNET_TieredPGO=0`), median of 5 runs after warm-up:

```sh
DOTNET_TieredPGO=0 dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 --no-build -- perf --sizes 1000000 --repeats 5
DOTNET_TieredPGO=0 dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 --no-build -- perf --m2 --kinds coastline --sizes 10000,100000 --repeats 5
```

`alloc MB` is `GC.GetAllocatedBytesForCurrentThread()` for one single-threaded `Compute()` run (`perf`'s `allocated_mb` column: cumulative managed allocations on the calling thread, not retained heap or peak memory). Peak RSS (`VmHWM` from `/proc/self/status`, single-case process per row) and full output SHA-256 (vertices, `InputToVertex`, triangles, neighbours, and for M2 also `TriangleLabels` and `Subsegments`) were measured on both `cddd95f4` and this branch:

| Case | before median (min) ms | after median (min) ms | time delta | before alloc MB | after alloc MB | before peak RSS MB | after peak RSS MB | output |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| M1 `uniform` 1M | 2 010.9 (1 989.7) | 1 529.4 (1 482.3) | -23.9 % | 313.2 | 192.7 | 271.2 | 191.6 | bit-identical |
| M1 `grid` 1M | 3 059.3 (3 007.5) | 2 529.8 (2 480.6) | -17.3 % | 351.2 | 230.7 | 309.6 | 203.7 | bit-identical |
| M1 `utm` 1M | 1 980.3 (1 928.3) | 1 464.5 (1 441.7) | -26.0 % | 351.3 | 230.8 | 302.2 | 200.0 | bit-identical |
| M1 `clustered` 1M | 1 933.7 (1 920.0) | 1 488.8 (1 470.4) | -23.0 % | 313.2 | 192.7 | 271.2 | 206.6 | bit-identical |
| M2 `coastline` 10k | 44.7 (30.6) | 38.9 (37.3) | -13.0 % | 11.8 | 11.6 | — | — | — |
| M2 `coastline` 100k | 491.0 (477.2) | 430.9 (427.4) | -12.2 % | 117.7 | 116.2 | 106.5 | 108.4 | bit-identical |

Changes: linear-time 8-bit LSB radix `InsertionOrder` reusing one pair of ping-pong buffers and `ushort[]` `[0, 65535]` grid ranks (mapping `-0.0` to `+0.0` and preserving ascending index order on ties, verified element-for-element identical to `master`'s `Array.Sort` + `SortTies` order), 4-bit-per-axis 2 KB `HilbertLut`, direct `Vector2d[]` overload avoiding temporary `x`/`y` copies in `DelaunayMesh2.Compute`, deferred `"points[" + i + "]"` validation formatting (only on error), direct cavity boundary capture (`tmpU`/`tmpV`/`tmpOut`, no `boundary[]` or `% 3`), flattened union-find roots in `CanonicalizeTies`/`Fan`, and `% 3` removal in `Extract`. No changes to `ExactPredicates.cs`; `grid` remains limited by its exact cocircular `InCircle` fallbacks. All golden suites (`ci`: 28 M1, 33 M2, 60 M3, 60 M3-constrained rows) have 0 differences.

## M2 exact filters: near-point prefilter and dense cover grid (2026-12-07, #2220 PR 2)

Paired before (`master` `66657e3e`, with the memory compaction of #2280) vs after, same Linux container (.NET 10.0.15, 4 cores, x64, `Release`, workstation non-concurrent GC), `ConstrainedDelaunayMesh2.Compute` on the `Perf.cs` inputs. Each process warms up (at least 3 runs and 400 ms), takes 9 samples (5 from 100k points and for `crossings`) of at least 40 ms, and reports the median; 5 rounds alternate master/branch and branch/master; the table gives the median of the five round medians and their range. The container's timer noise is 10-30 %, the allocation columns are deterministic. The output is bit-identical (hashes of 53 pinned cases, `ConstrainedDelaunayMesh2FilterTests`).

| Case | before ms (range) | after ms (range) | speedup | before MiB | after MiB |
|---|---:|---:|---:|---:|---:|
| `coastline` 10k | 12.1 (11.3-16.0) | 9.9 (9.8-10.6) | 1.22x | 4.9 | 4.3 |
| `coastline` 400k | 963 (896-1 029) | 777 (737-830) | 1.24x | 198.9 | 168.9 |
| `parcels` 9,941 | 26.3 (23.0-34.7) | 17.7 (17.4-19.8) | 1.48x | 9.4 | 8.7 |
| `parcels` 400,513 | 1 870 (1 772-1 907) | 1 179 (1 077-1 238) | 1.59x | 381.9 | 350.6 |
| `crossings` 1,000 | 155.9 (137.3-170.2) | 142.3 (138.8-189.8) | 1.10x | 62.4 | 62.3 |
| `crossings` 2,000 | 707.5 (632.2-749.8) | 692.0 (657.7-851.6) | 1.02x | 258.5 | 258.4 |
| `column` 20k (jittered, worst case) | 44.6 (44.1-48.1) | 50.8 (46.7-54.6) | 0.88x | 7.1 | 7.7 |
| `column` 80k (jittered, worst case) | 281.6 (266.4-291.6) | 286.0 (276.6-311.7) | 0.98x | 27.8 | 30.0 |

Phases on `parcels` 400k before #2280 (a `Stopwatch` around each phase, median of 7): `MergeNearPoints` 210 -> 32 ms, `BuildGrid` 252 -> 103 ms, the grid query of `CoverSubsegment` 563 -> 230 ms, its star walk 372 ms (unchanged). On `coastline` 400k `MergeNearPoints` is 140 -> 27 ms.

What the filters are. `MergeNearPoints` takes the points in lexicographic (x, y) order, which the two radix sorts of the insertion order leave behind (the x sort starts from the y order), and looks for a pair with `|dx| <= tol` and `|dy| <= tol`; with none, the merge changes nothing and both hash dictionaries are skipped, and the ranks serve the insertion order, so no sort is repeated. The cover grid is a dense array (counting sort of the traversed cells, source order within a cell) instead of a sorted key list and a `Dictionary<long, int>`; the cells and their sources are the same, and the cover result is a union, so it does not depend on the order of the candidates.

Worst case of the prefilter. Points whose x differ by less than the tolerance, but are not equal (a near-vertical road with noise in x, `--kinds column`: x within 0.3 tolerance, y 0.9 apart), make the x window as long as the input while the box never holds two points; an unbounded sweep takes n^2 / 2 steps (2 s at 20k points, 32 s at 80k). The sweep is therefore bounded by a budget of 16 n + 4096 steps, after which the merge runs as before: the cost is the two radix sorts (the insertion order sorts again afterwards, as before) plus at most 16 n steps, O(n) in every case, and the output is the hash path's. The `column` rows show that price: about 6 ms at 20k points (14 %) and within the noise at 80k.

Not reached, and why. The step-0 estimate for `CoverSubsegment` was -2.2 s on `parcels` (all of the phase). A subsegment is skipped only when no source passes within the tube of both ends, and the cover test also walks the stars of both ends as a second chance for rounding in the traversal; neither can be proved empty without a spatial index, so the grid stays and is made cheap (dense cells, no hash probe, no `Source` copy per candidate). The remaining cost on `parcels` is the star walk (about 0.4 s at 400k) and about 12 candidates per call. On `crossings` (57k calls, 27 candidates each, about 50 long segments per cell) the candidates dominate and the dense array changes little; cells sized by the tube instead of `sqrt(m)` would cut them, but change which candidates are looked at, so they need their own proof.

## M2 cover certificate: per-vertex near lists (2026-12-07, #2220 PR 3)

Paired before (master with #2301, `a997abbc`) vs after, after the review fixes of #2306 (a per-source stamp for the duplicate check of the near lists, which was quadratic in a list; the machine was noisier than for the first measurement: `crossings` 1,000 / 2,000 / 4,000 were 1.12x / 1.16x / 1.28x then, `parcels` 400k 1.10x), same container and protocol as the filters above (warm-up, samples of at least 40 ms, 5 rounds alternating master/branch and branch/master, median of the five round medians with their range). The output is bit-identical (pinned hashes of `ConstrainedDelaunayMesh2FilterTests`, and `FiltersOff_And_HashGrid_GiveTheSameResult` against the scans). Design and proof: [CDT_M2_COVER_CERTIFICATE.md](../../docs/internal/design/CDT_M2_COVER_CERTIFICATE.md).

| Case | before ms (range) | after ms (range) | speedup | before MiB | after MiB |
|---|---:|---:|---:|---:|---:|
| `crossings` 1,000 | 158.6 (135.5-230.9) | 147.6 (117.3-199.8) | 1.08x | 62.3 | 63.1 |
| `crossings` 2,000 | 790.7 (693.4-915.6) | 718.4 (596.9-758.2) | 1.10x | 258.4 | 261.3 |
| `crossings` 4,000 (7 rounds) | 4 038 (3 460-4 275) | 2 955 (2 739-3 628) | 1.37x | 1 046.4 | 1 058.1 |
| `parcels` 9,941 | 27.7 (17.9-31.6) | 18.8 (16.6-21.6) | 1.48x | 8.7 | 9.4 |
| `parcels` 400,513 (7 rounds) | 1 210 (1 104-1 581) | 1 103 (992-1 291) | 1.10x | 350.6 | 372.7 |
| `coastline` 10k (no cover) | 14.8 (10.0-16.0) | 10.5 (10.3-13.9) | 1.41x (noise: no cover calls) | 4.3 | 4.3 |

Why the gain is below the 29-40 % bound of the design note. The skip removes the scans of a subsegment, but the near lists are built once per vertex with the same grid query and star walk the scans did at each end: a vertex has 1.9 subsegments with a cover call on both inputs (`crossings` 600: 21,776 calls, 11,338 lists; `parcels` 30: 1,861 calls, 962 lists), not the 4 assumed, so the grid and star work halves, not vanishes. The per-call loop over the two lists costs about what the scans' candidates did on `parcels` (7.5 sources per vertex, 15 per call against 11.5 candidates per call) and little on `crossings` (1.9 per vertex against 20-27 candidates). Hence 12-28 % on `crossings` (the cover phase there is 29-31 %) and 7-10 % on `parcels` (its `BuildGrid`, about 100 ms at 400k, and the per-call loop remain). The memory rises by the per-vertex offsets and the pool (+0.7 to +19 MiB).

## M2 crossing filter: certified double-word `Builder.Intersection` (2026-12-07, #2220 Lever A)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds crossings --sizes 1000,2000,4000 --repeats 5
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds parcels,coastline --sizes 10000,400000 --repeats 5
```

Paired before (`origin/master` `b468f5d3`, after #2280, #2301 and #2306) vs after, same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`, workstation non-concurrent GC) on the exact `Perf.cs` inputs above, using the same paired driver protocol as PRs 2 and 3 (warm-up at least 3 runs and 400 ms, 9 samples — 5 for `crossings` and from 100k points — of at least 40 ms, 5 alternating rounds `master/branch` and `branch/master`, 7 rounds for `crossings` 4,000; median of round medians with range, deterministic single-run current-thread allocations, full output SHA-256 hash). Design, error-bound chain and rounding proof: [CDT_M2_INTERSECTION_FILTER.md](../../docs/internal/design/CDT_M2_INTERSECTION_FILTER.md).

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | fallbacks / calls | output |
|---|---:|---:|---:|---:|---:|---:|---|
| `crossings` 1,000 | 206.7 (198.5-216.2) | 132.6 (130.8-140.5) | 1.56x | 63.0 (1,121.5) | 17.5 (311.2) | 0 / 28,486 (0.00 %) | bit-identical |
| `crossings` 2,000 | 1,008 (982-1,063) | 678 (645-717) | 1.49x | 261.3 (1,129.6) | 70.8 (305.8) | 0 / 119,309 (0.00 %) | bit-identical |
| `crossings` 4,000 (7 rounds) | 4,521 (4,293-4,632) | 3,256 (3,083-3,316) | 1.39x | 1,058.1 (1,131.4) | 282.4 (302.0) | 0 / 486,339 (0.00 %) | bit-identical |
| `parcels` 9,941 (control) | 32.0 (28.0-33.9) | 34.1 (28.0-38.3) | 0.94x (noise: 0 calls) | 9.4 (501.3) | 9.4 (501.3) | 0 / 0 | bit-identical |
| `parcels` 400,513 (control) | 1,853 (1,837-1,866) | 1,826 (1,825-1,921) | 1.01x | 372.7 (489.0) | 372.7 (489.0) | 0 / 0 | bit-identical |
| `coastline` 400,000 (control) | 1,526 (1,479-1,576) | 1,532 (1,521-1,555) | 1.00x | 168.9 (442.6) | 168.9 (442.6) | 0 / 0 | bit-identical |

Against the step 0b upper bound on `crossings` 4,000 (~1,343 ms net and 775.7 MiB in `Intersection(BigInteger)`): the double-word filter saves **1,265 ms (-28.0 %)** and **775.7 MiB (-73.3 %, 1,131 -> 302 B/tri)** with **0 fallbacks out of 486,339 crossings**. The remaining ~78 ms vs the zero-cost bound (~160 ns per crossing) is the certified `DoubleWord` evaluation itself (6 `Diff`, 6 `*`, 4 `+/-`, 1 residual-certified `Div`, 2 `RoundsTo`), with zero heap allocations. Control inputs with no crossings (`parcels`, `coastline`) are unchanged in allocations and within timer noise.

## M1 `CanonicalizeTies`: proportional-to-ties small-tie path and scratch reuse (2026-12-07, #2220 M1 TieFan)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --sizes 1000000 --kinds utm,grid,uniform,clustered --repeats 5
```

Paired before (`origin/master` `64f5532f`) vs after, same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`, workstation non-concurrent GC) on the exact `Perf.cs` inputs above, using the PR 2/PR 3 paired protocol (warm-up ≥ 3 runs and 400 ms, 5 samples per process, 5 alternating rounds `master/branch` and `branch/master`; median of round medians with range, deterministic single-run current-thread allocations, full output SHA-256 hash).

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | mem delta | output |
|---|---:|---:|---:|---:|---:|---:|---|
| M1 `utm` 1M (1 tie) | 1,388 (1,337-1,432) | 1,299 (1,291-1,379) | 1.07x | 230.8 (121.0) | 192.7 (101.0) | -38.1 MiB | bit-identical |
| M1 `grid` 1M (998k ties) | 2,340 (2,302-2,368) | 2,369 (2,330-2,386) | 0.99x | 230.7 (121.2) | 215.5 (113.2) | -15.2 MiB | bit-identical |
| M1 `uniform` 1M (0 ties) | 1,401 (1,362-1,434) | 1,400 (1,370-1,509) | 1.00x | 192.7 (101.0) | 192.7 (101.0) | 0.0 MiB | bit-identical |
| M1 `clustered` 1M (0 ties) | 1,406 (1,394-1,437) | 1,431 (1,404-1,476) | 0.98x | 192.7 (101.0) | 192.7 (101.0) | 0.0 MiB | bit-identical |

Against the step 0b upper bound on `utm` 1M (38.1 MiB and 38.7 ms in `CanonicalizeTies` for a single cocircular tie edge): recording up to `DefaultSmallTieCap = 4096` tie edges and compacting only the participating triangles (`m <= 2 * ties`) eliminates **38.1 MiB (-16.5 %, 121.0 -> 101.0 B/tri)** and saves **89 ms (-6.4 %)** including the reduced GC pressure. On `grid` 1M (dense ties above the cap), replacing the cloned `fill` array with an in-place `+2`-offset counting sort and reusing kernel scratch arrays (`startAt`, `tmpV`, `tmpOut`) instead of allocating `nextVertex[N+1]` and `nextOutside[N+1]` saves **15.2 MiB (-6.6 %, 121.2 -> 113.2 B/tri)** with slot-for-slot identical output.

## M2 memory levers: 2-pass dense `BuildGrid`, streaming `InsertConstraints`, compact `Source` (2026-12-07, #2220 M2 memory)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds parcels,coastline --sizes 10000,400000 --repeats 5
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds crossings --sizes 1000,4000 --repeats 5
```

Per-lever deterministic single-run current-thread allocations (`origin/master` `57bcd6b3`, post-Lever A, then each commit in order; same idle Linux VM, .NET 10.0.15, x64 `Release`, workstation non-concurrent GC):

| Stage | `parcels` 400k (799,236 tris) | delta | `coastline` 400k (399,998 tris) | delta | `crossings` 4k (980,650 tris) | delta |
|---|---:|---:|---:|---:|---:|---:|
| `origin/master` (`57bcd6b3`) | 372.7 MiB (489.0 B/tri) | — | 168.9 MiB (442.6 B/tri) | — | 282.4 MiB (302.0 B/tri) | — |
| + Lever 1 (`BuildGrid` 2-pass dense) | 314.8 MiB (413.0 B/tri) | -57.9 MiB (-76.0 B/tri) | 168.9 MiB (442.6 B/tri) | 0.0 MiB | 281.0 MiB (300.5 B/tri) | -1.4 MiB (-1.5 B/tri) |
| + Lever 2 (`InsertConstraints` streaming) | 278.2 MiB (365.0 B/tri) | -36.6 MiB (-48.0 B/tri) | 150.5 MiB (394.6 B/tri) | -18.3 MiB (-48.0 B/tri) | 280.9 MiB (300.4 B/tri) | -0.1 MiB (-0.1 B/tri) |
| + Lever 3 (`CompactSource` 24 B) | 253.8 MiB (333.0 B/tri) | -24.4 MiB (-32.0 B/tri) | 138.3 MiB (362.6 B/tri) | -12.2 MiB (-32.0 B/tri) | 280.9 MiB (300.3 B/tri) | -0.1 MiB (-0.1 B/tri) |
| **Combined (Levers 1+2+3)** | **253.8 MiB (333.0 B/tri)** | **-118.9 MiB (-31.9 %)** | **138.3 MiB (362.6 B/tri)** | **-30.5 MiB (-18.1 %)** | **280.9 MiB (300.3 B/tri)** | **-1.6 MiB (-0.6 %)** |

Paired before (`origin/master` `57bcd6b3`) vs after (all three levers combined), 5 alternating rounds `master/branch` and `branch/master` (warm-up ≥ 3 runs and 400 ms, 9 samples — 5 for `crossings` and ≥ 100k points — of ≥ 40 ms; median of round medians with range, deterministic current-thread allocations, full output SHA-256 hash):

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | mem delta | output |
|---|---:|---:|---:|---:|---:|---:|---|
| `parcels` 9,941 | 32.0 (28.0-33.3) | 35.3 (30.0-38.4) | 0.91x | 9.4 (501.3) | 6.5 (345.3) | -2.9 MiB | bit-identical |
| `parcels` 400,513 | 1,885 (1,799-1,918) | 1,788 (1,770-1,869) | 1.05x | 372.7 (489.0) | 253.8 (333.0) | -118.9 MiB | bit-identical |
| `coastline` 10,000 | 16.0 (15.6-24.9) | 19.3 (12.1-21.1) | 0.83x | 4.3 (450.3) | 3.5 (370.3) | -0.8 MiB | bit-identical |
| `coastline` 400,000 | 1,578 (1,538-1,665) | 1,551 (1,492-1,601) | 1.02x | 168.9 (442.6) | 138.3 (362.6) | -30.5 MiB | bit-identical |
| `crossings` 1,000 | 130.7 (124.7-136.3) | 133.0 (129.3-144.5) | 0.98x | 17.5 (311.2) | 17.3 (307.4) | -0.2 MiB | bit-identical |
| `crossings` 4,000 | 3,209 (3,083-3,315) | 3,276 (3,190-3,457) | 0.98x | 282.4 (302.0) | 280.9 (300.3) | -1.6 MiB | bit-identical |

Against the stated upper bounds (`-119 MiB` on `parcels 400k`, `-30.5 MiB` on `coastline 400k`): all three levers match their predicted byte bounds exactly (`-57.9 MiB` from 2-pass dense `BuildGrid`, `-48.0 B/edge` from streaming `InsertConstraints`, `-32.0 B/source` from 24-byte `CompactSource`), reducing `parcels 400k` by **-118.9 MiB (-31.9 %, 489.0 -> 333.0 B/tri)** and `coastline 400k` by **-30.5 MiB (-18.1 %, 442.6 -> 362.6 B/tri)** with bit-identical output hashes across every case. Wall time is **time-neutral within noise (0.83-1.05x across cases, with overlapping ranges on the 400k cases)**; the small-size 0.83-0.91x slowdown reflects calling `SourceStore.GetCoords` up to 4 times per source in `BuildGrid` (endpoint bounding box, cell-bounds pass, pass-1 count, pass-2 fill) instead of reading coordinates inline from an array of 56-byte `Source` structs.

Live-output lower bound vs measured allocations after this PR (where the live floor is the exact sum of the arrays retained on `ConstrainedMesh2` — public `Vertices`, `InputToVertex`, `Triangles`, `Neighbours`, `TriangleLabels`, `Subsegments` + `Markers` arrays, plus internal point-location `fullV`/`fullH`/`slotId`/`fullX`/`fullY` and refine-again `subsegSource*`/`compactSavedSources`/`ExistedBeforeRefinement`):

| Case | Live output floor | Measured after PR | Remaining gap | Dominant gap contributors |
|---|---:|---:|---:|---|
| `parcels` 400k (799,236 tris) | 132.6 B/tri (101.1 MiB: 66.0 public + 66.6 loc/src) | 333.0 B/tri (253.8 MiB) | 200.4 B/tri (152.7 MiB) | M1 kernel + order/merge (~78 B/tri), `CoverSubsegment` dense CSR + `BuildNear` (~48 B/tri), `InsertConstraints` `CompactSource` + `k.Sources`/`k.Seg` (~48 B/tri), `Build()`/`RingParity` scratch (~26 B/tri) |
| `coastline` 400k (399,998 tris) | 177.0 B/tri (67.5 MiB: 72.0 public + 105.0 loc/src) | 362.6 B/tri (138.3 MiB) | 185.6 B/tri (70.8 MiB) | M1 kernel + order/merge (~116 B/tri, `V ≈ T`), `InsertConstraints` `CompactSource` + `k.Sources`/`k.Seg` (~44 B/tri), `Build()`/`RingParity` scratch (~26 B/tri) |
| `crossings` 4k (980,650 tris) | 141.6 B/tri (132.4 MiB: 91.7 public + 49.9 loc/src) | 300.3 B/tri (280.9 MiB) | 158.7 B/tri (148.5 MiB) | Kernel 2x geometric array growth from 4k to 490k vertices in `Cross` (~108 B/tri), `InsertPiece` + `k.Sources` growth (~32 B/tri), `BuildNear` + `Build()` scratch (~19 B/tri) |

## M2 `Cross` hints: hinted location from `h / 3` and canonical interior edge split (2026-12-07, #2220 Option B)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds crossings --sizes 1000,2000,4000 --repeats 5
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --kinds parcels,coastline --sizes 400000 --repeats 5
```

Paired before (`origin/master` `c11dd355`, post-Lever A and #2337) vs after, same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`, workstation non-concurrent GC) on the exact `Perf.cs` inputs above, using the PR 2/PR 3 paired protocol (warm-up ≥ 3 runs and 400 ms, 5 samples per process, 5 alternating rounds — 7 rounds for `crossings` 4,000; median of round medians with range, exact `DelaunayKernel2.WalkSteps`, deterministic single-run current-thread allocations, full output SHA-256 hash).

| Case | before ms (range) | after ms (range) | speedup | before `WalkSteps` | after `WalkSteps` | walk delta | alloc MiB | output |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `crossings` 1,000 | 137.8 (136.7-140.0) | 119.6 (111.1-131.6) | 1.15x | 240,521 | 21,983 | -90.9 % (10.9x fewer) | 17.5 -> 17.5 | bit-identical |
| `crossings` 2,000 | 685 (645-699) | 592 (574-615) | 1.16x | 974,070 | 80,082 | -91.8 % (12.2x fewer) | 70.8 -> 70.8 | bit-identical |
| `crossings` 4,000 (7 rounds) | 3,337 (3,201-3,556) | 3,009 (2,912-3,450) | 1.11x | 3,903,271 | 303,205 | -92.2 % (12.9x fewer) | 282.4 -> 282.4 | bit-identical |
| `parcels` 400,513 (control) | 1,883 (1,840-1,903) | 1,868 (1,849-1,893) | 1.01x | 1,231,046 | 1,231,046 | 0.0 % | 372.7 -> 372.7 | bit-identical |
| `coastline` 400,000 (control) | 1,544 (1,525-1,603) | 1,570 (1,532-1,663) | 0.98x | 1,795,645 | 1,795,645 | 0.0 % | 168.9 -> 168.9 | bit-identical |

Locating each crossing once from `h / 3` (instead of twice from stale `hint`) cuts `WalkSteps` by **90.9-92.2 %** (10.9-12.9x fewer) and saves **328 ms (-9.8 %)** on `crossings` 4,000 (~91 ns per eliminated walk step across 3.60M steps; the residual cost is the 303k remaining walk steps, 486k `NearVertexInTriangle` checks, and 486k `InsertPointLocated`/`Legalize` flips). Lower bound vs measured walk count on `crossings` 4,000: each of the ~486k `Cross` locations starts at `h / 3` (floor: 0 triangle-to-triangle transitions when the rounded crossing lands inside or on `h / 3`, i.e., ~486k walk starts with 0 extra steps); the measured total is **303,205 steps** (~0.62 steps per crossing), and the gap is explained by 1-step crossings into twin `H[h] / 3` (or a neighbouring triangle after `double` rounding moves the intersection slightly off `h / 3`) plus the ~11k walk steps of the initial 4,000-point M1 triangulation. Canonicalizing shared interior edges in `Cross` to `min(e, H[e])` makes `Cross` permanently independent of `hint` and `walkState`, keeping all `crossings` / `FilterCases` hashes and all 182 other golden rows bit-identical while changing only triangle slot order — and hence constructed-vertex first-use IDs in `Build` (`identity_fp` only, with 0 vertex-set, oriented-triangle-set, label, or subsegment-set diffs) — on 5 M3 rows (`f-4/a`, `f-4/b`, `f-5`, constrained `f-4/b`, `f-5`).

## M1 serial levers and Option A parallel non-`Build` phases (2026-12-07, #2220)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --sizes 1000000 --kinds uniform,utm,grid,clustered --repeats 5
```

Paired before (`origin/master` `7da44638`) vs Commit 1 (serial levers alone: bit-aligned zero-extra-alloc MSD `InsertionOrder`, redundant-`inf`-check removal in `VerifyScan`, fused ghost scan into `HullIsConvex`) and Commit 2 (Option A: parallel `Copy+Val`, `InsertionOrder`, `Perm+init`, `VerifyScan`, and `Extract+mapping` from `n >= 16384` via `gParallel.ForRange`, keeping `Build` and `ConstrainedDelaunayMesh2` serial). Same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz — ~1.74 effective cores under dual-process burn, x64, `Release`, workstation non-concurrent GC), PR 2/PR 3 paired protocol (warm-up >= 3 runs and >= 400 ms, 5 samples per process, 5 alternating rounds `master/branch` and `branch/master`; median of round medians with range, full output SHA-256 hash). Allocation columns report **total process managed allocations** (`GC.GetTotalAllocatedBytes(true)` under `#if NET`, which includes all parallel worker threads; on `net48`, `Perf.cs` falls back to `GC.GetAllocatedBytesForCurrentThread()` and counts only the calling thread).

**Commit 1 (serial levers only) vs `origin/master` `7da44638`:**

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | output |
|---|---:|---:|---:|---:|---:|---|
| M1 `uniform` 1M | 1,456 (1,423-1,514) | 1,404 (1,368-1,413) | 1.04x | 192.7 (101.0) | 192.7 (101.0) | bit-identical |
| M1 `utm` 1M | 1,395 (1,381-1,484) | 1,376 (1,354-1,387) | 1.01x | 192.7 (101.0) | 192.7 (101.0) | bit-identical |
| M1 `grid` 1M | 2,469 (2,403-2,487) | 2,433 (2,416-2,464) | 1.01x | 215.5 (113.2) | 215.5 (113.2) | bit-identical |
| M1 `clustered` 1M | 1,456 (1,438-1,524) | 1,409 (1,396-1,437) | 1.03x | 192.7 (101.0) | 192.7 (101.0) | bit-identical |

**Commit 1 + Commit 2 (Option A parallel non-`Build`, default `MaxThreads = 0`, 2 cores) vs `origin/master` `7da44638`:**

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | mem delta | output |
|---|---:|---:|---:|---:|---:|---:|---|
| M1 `uniform` 1M | 1,498 (1,487-1,508) | 1,161 (1,149-1,182) | 1.29x | 192.7 (101.0) | 192.8 (101.1) | +0.1 MiB | bit-identical |
| M1 `utm` 1M | 1,434 (1,415-1,457) | 1,128 (1,123-1,156) | 1.27x | 192.7 (101.0) | 192.8 (101.1) | +0.1 MiB | bit-identical |
| M1 `grid` 1M* | 2,378 (2,360-2,405) | 2,008 (1,992-2,024) | 1.18x | 215.5 (113.2) | 223.3 (117.3) | +7.8 MiB | bit-identical |
| M1 `clustered` 1M | 1,505 (1,499-1,521) | 1,206 (1,192-1,220) | 1.25x | 192.7 (101.0) | 192.8 (101.1) | +0.2 MiB | bit-identical |

\*`grid` 1M re-measured in 5 alternating rounds against `origin/master` `4eba2bb5` (unchanged in M1 since `7da44638`) after switching per-block tie storage from doubling `List<int>` (`+24.1 MiB`) to fixed 16 KiB SOH `TieSlabList` chunks: the `+7.8 MiB` delta is `7.61 MiB` for 998,001 cocircular tie pairs at 8 B/pair plus `~0.2 MiB` of partial last slabs, per-block histograms, and MSD scratch (each block's slabs are released immediately after the deterministic ascending-block `Union` merge, before `CanonicalizeDenseTies` allocates `count`/`members`). General-position inputs (`uniform`, `utm`, `clustered`) add only `0.1-0.2 MiB`.

**Per-phase lower bound, measured time, and gap (`uniform` 1M and `grid` 1M, median of 5 after warm-up):**

| Phase (`uniform` 1M, 2M tris) | Serial lower bound | `master` (1T) | Commit 1 (1T) | Commit 2 (2T `gParallel` / `WorkerTeam`) | Remaining gap & explanation |
|---|---:|---:|---:|---:|---|
| `Copy+Val` | ~3 ms (32 MB R/W at ~10 GB/s) | 16.0 ms | 12.0 ms | 5.3 / 8.8 ms | Near DRAM floor (validation + `-0.0` norm + 16 MB zero-init) |
| `InsertionOrder` | ~35 ms (2× rank + BRIO/Hilbert + 26 MB alloc/zero) | 284.1 ms | 207.6 ms | 142.6 / 108.9 ms | Commit 1 cuts 21-pass LSB to bit-aligned MSD (-76.5 ms); 2T scales ~2.0-2.6x; remaining gap is random scatter into `kB`/`iB`/`grid` (24 MB working set > L2) |
| `Perm+Init` | ~12 ms (48 MB R/W + kernel array alloc) | 42.9 ms | 35.9 ms | 33.8 / 34.0 ms | Memory-bandwidth + random `vertices[order[r]]` gather + `V`/`H`/`mark`/`reject` zero-init |
| `Build` (serial) | ~260 ms (2M `Locate` + 6M cavity `InCircle` fast-path + writes) | 746.7 ms | 794.3 ms | 764.6 / 778.4 ms | Left serial in Option A; random pointer chasing in 64 MB `V`/`H`/`X`/`Y` accounts for ~2.9x over fast-path predicate floor |
| `VerifyScan` + `HullIsConvex` | ~65 ms serial / ~33 ms 2T (2M `Orient2d` + 3M `InCircle` + 6M twin checks + 64 MB scan) | 297.7 ms | 309.4 ms | 148.0 / 151.0 ms | Scales **2.0x** on 2 cores (100% linear); ~4.5x gap to fast-path floor is L3-thrashing random `H[f]`/`V[f]`/`X[vd]`/`Y[vd]` chases across 64 MB |
| `Extract+mapping` | ~20 ms serial / ~12 ms 2T (108 MB R/W across `V`/`H`/`id`/`triangles`/`neighbours`) | 106.3 ms | 114.6 ms | 73.0 / 73.2 ms | Scales ~1.5x; remaining gap is random `id[H[e]/3]` and `rep[V[e]]` gathers + 48 MB output array zeroing |
| **Total (`Full`)** | ~395 ms (1T) / ~330 ms (2T w/ serial `Build`) | **1,510.8 ms** | **1,528.0 ms** | **1,200.9 / 1,207.9 ms** | Hits the 2-core Amdahl ceiling (~1.26-1.29x with ~50% serial `Build`) |

On `grid` 1M (998,001 exact cocircular ties): `Order` drops `172.7 -> 135.4 -> 76.0 / 68.0 ms` (2.3-2.5x), `CanonicalizeTies` drops `951.0 -> 882.0 -> 599.3 / 590.9 ms` (`VerifyScan` halves from ~573 ms to ~285 ms on 2 cores while serial `TieFan` stays ~310 ms because adjacent cocircular cells rewrite each other's outside `H[o]` twins), `Extract` drops `71.7 -> 47.7 ms`, and `Build` stays serial at ~1,350 ms (dominated by exact cocircular `InCircle` fallbacks).

**Why `VerifyScan` checks everything on every call:** `DelaunayMesh2` guarantees linear-time verification of orientation (`Orient2d > 0` on every real triangle), mutual half-edge adjacency (`H[f] == e && V[f] == vn && V[fNext] == ve`), local Delaunay (`InCircle <= 0` on every interior edge, returning `Triangulation2Status.Failed` on any defect instead of silently returning a corrupt mesh), and D18 tie collection (`InCircle == 0` edges for canonical fan re-triangulation). On `uniform` 1M, a sub-pass breakdown of `VerifyScan` measured `Orient2d = 70.5 ms`, `Twin = 98.3 ms`, and `InCircle = 201.4 ms` (277 ms combined vs ~65 ms compute+streaming floor). None of the checks can be skipped without weakening the public contract or D18 canonicalization, so parallelizing `VerifyScan` across disjoint slot blocks (2.0x on 2 cores) is the right lever.

**Measured cause of the `16 x 62.5k` 14-18 % serial cache gain (for Option C):** Running 16 independent 62.5k-point slices serially on `uniform` 1M gives `Order = 278.3 ms` (-61 ms vs 340 ms monolithic), `Build = 948.3 ms` (~flat vs monolithic), **`Canon/VerifyScan = 184.7 ms` (-131 ms / -41.5 % vs 316 ms monolithic)**, and `Extract = 236.5 ms`. The bulk of the serial cache win comes from `VerifyScan`'s random `V`/`H`/`X`/`Y` lookups fitting inside L3 cache (~4 MB per 62.5k leaf vs 64 MB monolithic) plus L2 locality in `Order`, rather than from `Build` itself.

## M3 `QualityMesh2` coarsening fast paths: direct star-walk cavity, `ScaleBFast`, fused fan bounds, and `FlushChanges` dedup (2026-12-07, #1990)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- angles --no-oracle --repeats 1 --seconds 300 --angles 20,30,33 --cases p/area-130000 --coarsen 100 [--coarsen-local] [--coarsen-threads T]
```

Paired before (`origin/master` `0e84a277`) vs after on `p/area-130000` (unit square, `MaxArea = 1/130000`, `SteinerLimit = 300,000`, `Conforming = true`, ~200k input triangles before coarsening), on the same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`).

Protocol: 5 alternating rounds (`master/branch`, `branch/master`, 2 warm-ups on `p/area-2000` per process, median with range), total process managed allocations via `GC.GetTotalAllocatedBytes(true)`, and full SHA-256 digest over exact vertex coordinate bits, triangle indices, and subsegments (table shows the 16-hex prefix):

| Case (`--coarsen 100`) | before ms (range) | after ms (range) | speedup | before MiB | after MiB | output (SHA-256 prefix) |
|---|---:|---:|---:|---:|---:|---|
| `p/area-130000` 30° global 1T | 15,475 (15,400-15,668) | 9,474 (9,319-9,555) | 1.63x | 122.5 | 122.1 | bit-identical (`0FFE454346A99368`) |
| `p/area-130000` 30° global 2T | 11,508 (11,430-11,656) | 7,470 (7,408-7,704) | 1.54x | 124.2 | 124.0 | bit-identical (`0FFE454346A99368`) |
| `p/area-130000` 30° local 1T | 9,039 (8,956-9,083) | 5,814 (5,762-5,946) | 1.55x | 121.3 | 122.4 | bit-identical (`34FE9AB42CD1752F`) |
| `p/area-130000` 30° local 2T | 7,684 (7,490-7,762) | 5,130 (5,087-5,435) | 1.50x | 122.7 | 124.3 | bit-identical (`34FE9AB42CD1752F`) |
| `p/area-130000` 20° global 2T | 8,339 (8,295-8,529) | 5,752 (5,574-5,829) | 1.45x | 91.1 | 91.2 | bit-identical (`0E2FDFD9CCFB3158`) |
| `p/area-130000` 33° global 2T | 11,514 (11,386-11,644) | 7,658 (7,438-7,746) | 1.50x | 146.1 | 146.5 | bit-identical (`8DE1EFE118328E3F`) |

**Per-phase coarsening breakdown (`p/area-130000`, 30°, `--coarsen 100`, instrumented build vs `b6cf1d7f`; `~` adjusted by the post-N1 end-to-end delta against `0e84a277`):**

| Phase | before 1T -> after 1T (global) | before 2T -> after 2T (global) | before 1T -> after 1T (local) | Lower bound & remaining gap |
|---|---:|---:|---:|---|
| `ReduceSteiner` | 1,037 -> ~1,040 ms | 572 -> 523 ms | 438 -> 445 ms | 823k calls (`PrepareDeletion` + bounds); scales 1.8x at 2T; < 10% share |
| `SiftPass` | 10,690 -> ~5,530 ms (**1.93x**) | 6,776 -> ~3,450 ms (**1.96x**) | 5,818 -> ~3,050 ms (**1.91x**) | Direct star-walk cavity (zero `HashSet`/`Dictionary`), fused `FreeSteiner(v/w)`, verbatim `sa` pigeonhole with `ScaleBFast`, fused fan bounds, deferred `divsd`. Residual ~3.45 s (2T): ~1.52M cavities × (ODT + 5 × `EvalSiftFan` + 190k pushes) |
| `OdtSmooth` | 2,140 -> 1,648 ms (**1.30x**) | 2,271 -> 1,698 ms (**1.34x**) | 1,158 -> 707 ms (**1.64x**) | `ScaleBFast` + inlined `Exponent`/`ScaleOf`; `FlushChanges` stamp dedup cuts ~450 ms on `--coarsen-local`. Residual 2T gap: adjacent vertices `v, v+1` invalidate ~35% of moves even in a `SpecBlock = 16` probe (shipped `SpecBlock` stays `256`) |
| **Coarsen total** | **13,873 -> ~8,285 ms (1.67x)** | **9,626 -> ~5,670 ms (1.70x)** | **7,417 -> ~4,200 ms (1.77x)** | All configurations 5.1-9.5 s end-to-end (well below the 20 s rule; 100% bit-identical on every input) |

## M1/M2 serial `Build` cache-locality & hot-loop levers (2026-12-08, #2220 Lever B)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --sizes 1000000 --kinds uniform,utm,grid,clustered --repeats 5
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --sizes 400000 --kinds coastline,parcels --repeats 5
```

Paired before (`origin/master` `129dec11`) vs after on the same idle Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`), 5 alternating rounds (`master/branch`, `branch/master`) with warm-up per process. Allocation scope: M1 rows report total process managed allocations via `GC.GetTotalAllocatedBytes(true)` (default `MaxThreads = 0`), while M2 rows report current-thread allocations via `GC.GetAllocatedBytesForCurrentThread()` (serial M2). All M1/M2/M3 golden rows (187 rows, 0 diffs) and 1M/400k output hashes are 100% bit-identical, and `serial == parallel` bit-for-bit.

**Per-item paired breakdown on M1 `uniform` 1M (default `MaxThreads = 0`, median of 5 alternating rounds vs `origin/master` `129dec11`):**

| Item | Upper bound | before ms (range) | after ms (range) | before -> after MiB (B/tri) | Status & finding |
|---|---|---:|---:|---:|---|
| 1. Single stamp array (drop `reject[]`, `stamp += 2`, `~i` small-tie marks) | -7.63 MiB (-4.0 B/tri); ~1-2% time | 1,195 (1,193-1,224) | 1,212 (1,207-1,227) | 192.8 -> 185.2 (101.1 -> 97.1) | **Kept** (-7.6 MiB exact; cavity boundary already L3-warm) |
| 2. + Interleaved `Vector2d[] Pts` (replacing separate `double[] X, Y`) | 1 cache-line fetch per vertex instead of 2 | 1,195 (1,187-1,212) | 1,180 (1,162-1,187) | 192.8 -> 185.2 (97.1) | **Kept** (-32 ms vs Item 1; 5/5 rounds faster than master) |
| 3. + Lazy `startAt` + L1 `O(nb^2)` small-cavity scan (`<= 24`) | -3.81 MiB (-2.0 B/tri) | 1,213 (1,197-1,236) | 1,248 (1,214-1,269) | 192.8 -> 181.3 (95.1) | **Reverted** (+36 ms regression; L3-warm `startAt` beats `O(nb^2)` branches) |
| 4. + `Locate` & `Cavity` inner-loop tightening (unsigned `/ 3u`, hoisted loads & capacity checks, 1-branch ghost check) | ~30-60 ms over ~10M walk + ~12M cavity steps | 1,193 (1,190-1,207) | 1,161 (1,145-1,170) | 192.8 -> 185.2 (97.1) | **Kept** (5/5 rounds faster; `grid` 2,144 -> 2,090 ms) |

**Final paired summary (Items 1 + 2 + 4 vs `origin/master` `129dec11`, 5 alternating rounds):**

| Case | before ms (range) | after ms (range) | speedup | before MiB (B/tri) | after MiB (B/tri) | mem delta | output |
|---|---:|---:|---:|---:|---:|---:|---|
| M1 `uniform` 1,000,000 | 1,192 (1,171-1,224) | 1,165 (1,146-1,173) | 1.02x | 192.8 (101.1) | 185.2 (97.1) | -7.6 MiB | bit-identical (`E641ADC628EC1EA1`) |
| M1 `utm` 1,000,000 | 1,148 (1,129-1,163) | 1,139 (1,127-1,146) | 1.01x | 192.8 (101.1) | 185.2 (97.1) | -7.6 MiB | bit-identical (`81D162702ABA97F8`) |
| M1 `grid` 1,000,000 | 2,107 (2,088-2,134) | 2,090 (2,062-2,132) | 1.01x | 223.3 (117.3) | 215.7 (113.3) | -7.6 MiB | bit-identical (`698AADB688CFEEAE`) |
| M1 `clustered` 1,000,000 | 1,201 (1,186-1,219) | 1,197 (1,181-1,290) | 1.00x | 192.8 (101.1) | 185.2 (97.1) | -7.6 MiB | bit-identical (`63901299E91FE409`) |
| M2 `coastline` 400,000 | 1,683 (1,658-1,699) | 1,594 (1,592-1,633) | 1.06x | 138.3 | 135.3 | -3.0 MiB | exact counts (5/5 faster) |
| M2 `parcels` 400,000 | 1,961 (1,933-1,990) | 1,959 (1,926-1,983) | 1.00x | 253.8 | 250.8 | -3.0 MiB | exact counts |

**Rejected AoS `V`/`H` probe (uncommitted 5-round paired `Build`-only measurement on 1M points):** SoA `V[]`/`H[]`/`mark[]` ran in `737.1 (723-763) ms` (`uniform`) and `1,324.4 (1,300-1,428) ms` (`grid`). Packing `V+H` into a 24-byte struct regressed to `762.2 ms` (`0.97x`) and `1,377.7 ms` (`0.96x`) due to 64-byte cache-line straddling and a 3-way twin-edge store branch. A 32-byte aligned `V+H+Mark+Pad` struct ran in `709.9 ms` (`1.04x`, -27 ms / ~2.3% end-to-end) and `1,304.0 ms` (`1.02x`), which gives back the entire `-7.6 MiB` Item 1 memory win (`+7.6 MiB` padding) and would touch every `V`/`H` site in `QualityMesh2` and `ConstrainedDelaunayMesh2`. Keeping SoA `V`/`H` is clearly better.

## M2 segment-recovery & walk hot-path levers (2026-12-09, #2220 Lever M2)

```sh
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --sizes 400000 --kinds coastline,parcels --repeats 1
dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 -- perf --m2 --sizes 4000 --kinds crossings --repeats 1
```

Paired before (`origin/master` `fa70a68f`, post-`#2447`) vs after on the same Linux VM (.NET 10.0.15, 2 cores Intel Xeon 2.30 GHz, x64, `Release`), 5 alternating rounds (`before/after`, `after/before`) with warm-up per process. Allocation scope: current-thread managed allocations via `GC.GetAllocatedBytesForCurrentThread()` (serial M2). All 187 golden rows (M1/M2/M3/M3-constrained) have 0 diffs and every bit of output is unchanged.

**Targeted upper bounds (Step 0 sub-phase profile):** `seg.find_edge + seg.star_and_walk + seg.recover_sloan_total` (incl. `seg.lawson_restore`) = **`904.5 ms`** (~57%) on `coastline` 400k, **`281.4 ms`** (~14%) on `parcels` 400k, and **`~859 ms`** (~28%, incl. `cross.restore_edge = 333.1 ms`, plus `Flip` inside `Legalize`) on `crossings` 4k.

**Incremental per-item paired breakdown (5 alternating rounds per item against the previous kept commit):**

| Item | `coastline` 400k delta (wins) | `parcels` 400k delta (wins) | `crossings` 4k delta (wins) | Mem delta | Status |
|---|---:|---:|---:|---:|---|
| 1. `Flip` tightening (unsigned `/ 3u`, remainder `e1`/`e2`/`f1`/`f2`, hoisted `V`/`H`/`Seg`/`leaving`, exact 4-vertex `leaving[]` writes) vs `cf7036d2` | `-390 ms` noisy / `-55 ms` quiet (4/5) | `-20 ms` (2/5) | **`-92 ms` (4/5)** | `0.0 MiB` | **Kept** |
| 2. + `RecoverEdgeSloan` `k == 1` fast path + flat power-of-two ring buffer (`int[]` replacing `Queue<int>`/`Queue<long>`) vs Item 1 | **`-41 ms` (5/5)** | **`-22 ms` (4/5)** | `+28 ms` (3/5, noise) | `0.0 MiB` | **Kept** |
| 3. + `RestoreDelaunayPending` flat `int[]` stack + 1-branch inline ghost check + `%`-free `FindEdge` vs Item 2 | **`-37 ms` median / `-45 ms` quiet (3/5)** | `+36 ms` (2/5, jitter) | `-1 ms` (2/5) | `0.0 MiB` | **Kept** |
| 4. + `InsertPiece` spoke-cached direct star walk + hoisted piece-tolerance vector + exact power-of-two `Scaled` fast path vs Item 3 | **`-76 ms` (5/5)** | **`-78 ms` (5/5)** | **`-207 ms` (5/5)** | `0.0 MiB` | **Kept** |

**Final paired summary (Items 1–4 vs `origin/master` `fa70a68f`, 5 alternating rounds):**

| Case | before ms (range) | after ms (range) | delta ms | speedup | wins | before -> after MiB | output |
|---|---:|---:|---:|---:|---:|---:|---|
| M2 `coastline` 400,000 | 2,038 (1,777-2,442) | 1,744 (1,534-2,140) | -294 | 1.17x | 4/5 | 135.3 -> 135.3 (+0.0) | exact counts; 187/187 golden 0 diffs |
| M2 `parcels` 400,000 | 2,036 (1,965-2,062) | 1,931 (1,918-1,986) | -105 | 1.05x | 5/5 | 250.8 -> 250.8 (+0.0) | exact counts; 187/187 golden 0 diffs |
| M2 `crossings` 4,000 | 3,381 (3,305-3,437) | 3,177 (3,074-4,427) | -204 | 1.06x | 4/5 | 273.1 -> 273.1 (+0.0) | exact counts; 187/187 golden 0 diffs |


