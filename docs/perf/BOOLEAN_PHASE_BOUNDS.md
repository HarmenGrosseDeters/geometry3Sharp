# Where an exact boolean's time goes, phase by phase, against a lower bound (B2, 2026-12-07)

The question (owner, 2026-12-06): per phase of `ExactMeshBoolean` on the Thingi10K reference set, what is a lower bound
under stated assumptions? How does the measured time decompose into counters, how far is it from the bound, and why?
The answer is a ranked list of gaps, with levers and their upper bounds. There is no target time. This file has the
rounding (section 2) and simplify (section 3). The ranked list is in section 4, the questions for the owner in section 5.
The other phases (pairs, setup, trees, merge, classification, triangulation, input) follow in later revisions.

Related: [ROUNDING_COST_2026-11](../research/ROUNDING_COST_2026-11.md) (the first search, `near`, the tree; its levers
1 and 2 are built), [EXACT_BOOLEAN_PERFORMANCE](EXACT_BOOLEAN_PERFORMANCE.md),
[COPLANAR_REGION_CLIPPING](../design/COPLANAR_REGION_CLIPPING.md) (the pair path, follow-up `#2293`).

## 1. The reference set and its phases

Nine Thingi10K pairs, three operations each (27 booleans), `thingi-pairs.yml` on 4-core runners, method `ours`. The
jobs are `normal-138,191,837,979,988` and `size-10,51,84,96`. Manifold takes 7.8 s for the 27 operations.

| phase | master 66a9f14f (#2282) ms | share | after lever 2 (#2298) ms | note |
|---|---:|---:|---:|---|
| intersections.pairs | 40,762 | 50.1 % | 36,682 | lever 1 (#2300): no plane of the set passes the cost rule; the path off measured 6,370 |
| assembly (with simplify) | 15,380 | 18.9 % | 11,135 | simplify 12,631 -> 8,257 (lever 2) |
| rounding | 12,617 | 15.5 % | 12,340 | section 2 |
| setup | 2,644 | 3.3 % | 2,915 | |
| intersections.trees | 2,266 | 2.8 % | 2,500 | |
| merge | 2,044 | 2.5 % | 2,275 | |
| classification | 1,486 | 1.8 % | 1,429 | |
| input | 1,127 | 1.4 % | 1,168 | |
| triangulation | 1,123 | 1.4 % | 1,131 | |
| intersections.planes, cull, intersect | 1,405 | 1.7 % | 1,475 | |
| **total** | **81,285** | | **73,505** | 10.4x and 9.4x Manifold |

Runs 47710670736 (`b2-ref-master-2282`) and 47718002018 (`b2-ref-simplify`). Both have the same triangle counts and
volume bits on 27 of 27 operations. Runner noise between two runs is up to ±30 % on a small operation (p0051, p0979:
every phase moves together).

**Cold code in every number.** `thingi-pairs.yml` runs one boolean per process, so every code path is compiled at its
first use in each operation (tiered JIT: tier 0 first, optimized only after many calls). A new path pays that once per
operation. Measured on the pair path choice of #2300 (a rotated grid box of 475k triangles): 106-153 ms cold against
about 20 ms warm, and 13 ms with tiered compilation off. That cost is real for a process that runs a single boolean (a
CLI call), but it is absent in a long-running process. A comparison of a new path against an old one on these runs
therefore includes it; `JitHints.Optimize` on the new loops removes most of it.

## 2. Rounding (`MeshRoundingRepair.Apply`, `SafeRounding`)

### 2.1 What it must do, and the lower bound

The rounding takes the boolean's output (n triangles, its corners rounded to doubles), finds what the rounding broke
(intersecting pairs, degenerate triangles, false contacts), repairs it by edits, and checks the components (tiny,
thin, zero volume) and the volume.

**Assumptions of the bound:**
- (A1) Every triangle is read once: the result must be checked for components and volume.
- (A2) Only a triangle with a rounded corner can take part in a new intersection: the pairs of two exact triangles
  of the start are known not to intersect ([ROUNDING_EXACT_PAIRS](../design/ROUNDING_EXACT_PAIRS.md)). Call their count m.
- (A3) An edit's evaluation tests the triangles around the moved vertex against their box neighbours.

The bound is `c1 n / threads + c2 m log n + c3 E`. Here c1 is one pass with an area, a volume term and a box per
triangle (about 20 flops and 72 bytes read, ~20 ns). c2 is a tree query and its few pair tests (~1 µs). E is the pair
tests of the evaluations. For the probe below (n = 670,744, m = 17,847, E = 1,489, 4 threads) that is about 3-5 ms +
5 ms + 2 ms, so **10-15 ms**.

### 2.2 Measured: what the time is

The reference set (master, from the run's own counters):
- Rounding is 12.6 s of 81.3 s.
- Per operation it follows the output size, not the edits: 1.1-1.5 µs per output triangle. p0084 union has 952k
  triangles and takes 1.4 s; p0051 union, 718k and 0.9 s.
- The edits are few: 0-15 on 21 of 27 operations, at most 190.
- Evaluations: at most 308.

The exception is p0138: 64k triangles, 1.0 s per operation. It has 236-308 evaluations and 1.6-2.2M pair tests (5-10k per
evaluation, its long thin triangles), so it is evaluation-bound.

| pair | op | output tris | rounding ms | edits | evaluations | pair tests | tests per evaluation |
|---|---|---:|---:|---:|---:|---:|---:|
| p0084 | union | 952,316 | 1,395 | 2 | 2 | 443 | 222 |
| p0051 | union | 718,486 | 910 | 3 | 4 | 624 | 156 |
| p0010 | union | 560,560 | 619 | 8 | 8 | 1,394 | 174 |
| p0096 | union | 332,978 | 376 | 0 | 0 | 0 | - |
| p0138 | union | 64,400 | 998 | 190 | 308 | 1,612,550 | 5,236 |
| p0138 | difference | 43,160 | 1,071 | 155 | 236 | 2,228,152 | 9,441 |
| p0979 | union | 42,402 | 645 | 56 | 68 | 736,348 | 10,829 |
| p0837 | difference | 5,570 | 238 | 14 | 15 | 123,055 | 8,204 |

All 27 rows are in the run's `*_rounding` records.

**The step split, procedural probe:** a blob pair of 744k + 75k triangles, union, 4 threads, master c6abb1b48 plus
step timers (branch `claude/boolean-speed-probe-rounding`, measurement only). The output has 670,744 triangles, m = 17,847
are not exact, 12 edits, one build of the tree of changed triangles. Rounding takes 735 ms of the 1.64 s boolean:

| step | ms | what it is | its own bound |
|---|---:|---|---:|
| tiny-components loop | 173 | per component: area, volume, box, `tripleNorms` (3 square roots per triangle), a second pass for closedness; serial; the component search (a DFS over all triangles) runs lazily inside it | ~10 (A1, parallel) |
| first pair search | 108 + 32 | 17,863 queries (m), 302k box hits (17 per query), about 1 µs per hit; most hits share a corner with the query triangle, so the separating axes cannot reject them and the full filtered test runs. The axes (32 ms) are computed for all n triangles, used for the m queries and their hits | ~5 + 1 |
| first tree | 86 | the boxes and `TriangleBoxTree` over all n | needed only around the m |
| `atPosition` | 56 | `Dictionary<Vector3d, List<int>>` over all vertices, a list per vertex | ~5 |
| component scales | 48 | a second component search and per-component sizes | shares the pass of A1 |
| volume before / after | 42 / 23 | serial sums over all triangles | part of A1 |
| anchors, boundary, exact flags, degenerate, finite, range | 65 | one scan each over all triangles or vertices | part of A1 |
| passes (12 edits) | 16 | evaluations | ~2 |

**Ratio:** 735 / 10-15 ms, about 50x.

**The step split on the reference set** (hosted run 47735907031, the same probe branch, 27 operations): rounding 12,688
ms, of it 10,679 ms in the timed steps of `Apply`. About 2.0 s are spent in the boolean's rounding phase outside
`Apply`: the copy and snapshot around it, not yet split.

| step | ms | share of the rounding | where |
|---|---:|---:|---|
| first pair search | 2,966 + 344 (axes) | 26 % | p0979, p0837, p0138, p0988: 530-730 box hits per query (long thin results), 0.13-0.44 s per operation; elsewhere 15-30 hits per query |
| passes (edits and their evaluations) | 1,759 | 14 % | p0138 (0.36-0.43 s per operation) and p0979 union; at most 3 builds of the changed tree, at most 256 pending |
| tiny-components loop | 1,456 | 11.5 % | the large outputs: p0084 0.37 / 0.23 s, p0051 0.27 s, p0010 0.16 s |
| setup scans: `atPosition`, scales, degenerate, finite, boundary, anchors, exact flags, range | 2,340 | 18 % | O(n), all operations |
| first tree | 1,017 | 8 % | O(n log n), all operations |
| volumes before and after | 729 | 6 % | O(n), serial |
| outside `Apply` | about 2,000 | 16 % | not split yet |

### 2.3 Why the gap: one explanation per step

- **Many passes, each over everything.** Nine scans of n triangles or vertices run one after the other. Several of them
  are serial (the volumes, the tiny loop, the component search), and most use dictionaries or lists per element. The
  bound needs one or two parallel passes.
- **The tiny loop decides nothing on a large solid, but pays for everything.** The 670k-triangle main component is
  neither tiny nor thin, nor of zero volume, by orders of magnitude. The loop still computes `tripleNorms` (needed only
  for the keep shortcut of `volume_below`) and a closedness pass. **Prototype (measured):** a parallel block sum with
  a margin of 1e-6 decides "clearly kept", and every other component takes the serial loop as before. The loop goes
  173 -> 69 ms (union) and 187 -> 82 ms (difference), with the same result hashes. What is left is the lazy serial DFS.
- **One-ring hits in the first search.** The box of a triangle meets the boxes of its about 12 neighbours around its
  corners, and a triangle that shares a corner is never apart along a separating axis. Each such hit costs a filtered
  exact test (about 1 µs with the canonical-id lookups). A shared corner or edge can be decided by two or three
  orientation tests.
- **The tree and the axes over all n for m queries.** Only the m non-exact triangles query. Their hits can be exact
  triangles anywhere in their boxes, so an index over the n is needed. But the axes are needed only for the queried
  triangles and their hits, and the tree only for the triangles whose box meets a non-exact one.
- **The G5 lead (`near` rebuilds the tree of changed triangles every 256 pending, O(D^2 / 256) per main rebuild).** It is
  real in form, but it has no room on this set: D, the changed triangles, stays below a few hundred (at most 190 edits).
  The blob probe had one build and at most 41 pending triangles per query. It matters only on operations with thousands
  of edits, as in the procedural `plate_24` / `67709` class of ROUNDING_COST_2026-11 (section 6). A Bentley-Saxe cadence
  would make it O(D log^2 D) there, with the same edit order and so the same result.
- **112-130 pair tests per evaluation (G5):** on the clean operations of the set, 46-386 per evaluation, the box
  neighbours of the star of the moved vertex. That is at the bound (A3) within a small factor. On p0138, p0979 and p0837 it is
  5-11k, the long thin triangles of their results: the first search of ROUNDING_COST_2026-11 section 3.3 has the same
  cause (hundreds of hits per box), and the separating axes are not used in the evaluations.
- **Hub caps (outside this set).** On a fan cap of 16k wedges whose hub corner was rounded, the first search tests 17.7M box
  pairs (all rejected by the axes): 768 ms of a 64k-triangle union. The wedge boxes all contain the hub. This is the
  O(d^2) of the arrangement's pair search (#2257), here in the rounding.

### 2.4 Levers and upper bounds (rounding)

Upper bound: the gain if the step went to its own bound. The blob figures are measured on the probe; the reference-set
figures are the step's time on the set less its bound (section 2.2).

| # | lever | upper bound, blob (of 735 ms) | reference set (of 12.7 s) | output | size |
|---|---|---:|---:|---|---|
| R2 | first search: shared-corner hits decided by orientation tests before the full test; on long thin results, a cheaper rejection of box hits (ROUNDING_COST_2026-11 section 5: split-clipped boxes lost, the axes are in); axes only for queried triangles and their hits | -110 ms | -2.5 to -3 s | identical (the same predicate answers) | M, exact review |
| R3 | one fused parallel setup scan (anchors, boundary, finite, range, exact flags, degenerate) and `atPosition` as a sorted array of (position, vertex) | -150 ms | -2 s | identical (sets, not orders) | M |
| R1 | tiny loop: the "clearly kept" filter (prototyped: -104 ms on the blob) plus a parallel component labelling, the DFS order kept only for the components that go to the serial loop | -160 ms | -1.3 s | identical by construction (the filter only skips what the serial loop would skip) | S-M |
| R1b | after R1 (#2305): run the component labelling only when some component can reach `ClearlyKeptFrom` (eg skip it when no component of the first pass has 4096 triangles). R1 costs +1 to +5 % of `Apply` where none does (1024 spheres of 300 triangles: 469 to 495 ms) | 0 (the blob has a large component) | small, on inputs of many small components | identical | S |
| R9 | the 2 s outside `Apply`: split it first | - | up to -2 s | - | diagnosis |
| R7 | evaluations on long thin results: the separating axes in the evaluations' pair tests | - | p0138 / p0979: up to -1.5 s | identical | S-M |
| R6 | the tree only over triangles whose box meets a non-exact one (lever 1a of EXACT_BOOLEAN_SPEED_LEVERS_2026-11) | -70 ms | -0.8 s | identical | M |
| R5 | the volumes before and after in parallel blocks | -55 ms | -0.6 s | **changes the reported volume bits** (another summation order), not the mesh; needs the owner | S |
| R4 | the component scales and the tiny loop share one component labelling | -40 ms | -0.4 s | identical | S, after R1 |
| R8 | `near`: changed tree by Bentley-Saxe levels (G5) | 0 | 0 on this set (at most 3 builds) | identical | M, not recommended now |

Together R1-R4, R6 and R7 bound the rounding of the reference set at about 4-5 s (from 12.7 s), R9 not counted: about
-8 s, or -15 % of the total once levers 1 and 2 are in (about 50 s). Order by bound per size: R1 (small, prototyped),
R3, R2, then the diagnosis R9.

## 3. Simplify (`ExactPlanarSimplify`, inside assembly)

### 3.1 What it must do, and the two bounds

Simplify removes, one at a time, the points that the arrangement added inside flat regions. Each removal
retriangulates the point's link polygon (m points) by ear clipping, and must give the same result, ear for ear.

- **Bound with the same output (the contract of #2298):** the ears must be the same, so every ear is found and its
  emptiness tested. The work is at least E = sum over the removals of (m - 2) ears, times the cost of one ear: an
  orientation, an index query that returns O(1) points, and the edge checks. That is about 0.1-0.2 µs. On the fan cap of
  64k triangles (FanCylinder 16000 + ball, union) E = 3.45M ears, so the bound is 0.35-0.7 s.
- **Algorithmic bound (another output):** a flat region of r triangles can be retriangulated once from its boundary,
  in O(r log r), instead of point by point. The sum of the link polygons grows faster than r on a fan: 3.45M ears for 64k
  triangles. On the same cap that is about 50 ms. It changes the triangulation of every flat region, so it is a design
  decision for the owner, not a speed lever.

### 3.2 Measured

| | fan cap 64k: simplify ms | per ear | ratio to the same-output bound |
|---|---:|---:|---:|
| master 66a9f14f | 7,181 | 2.1 µs | 10-20x |
| after #2298 (lever 2) | 2,384 | 0.69 µs | 3.5-7x |

On the reference set, simplify is 12.6 s on master and 8.3 s after #2298. 11.4 s of the 12.6 are p0084's three
operations, and p0988 intersection takes 0.4-0.55 s. The run records no ear count; a counter `EarIndexedPolygons` /
`EarPointVisits` exists for tests.

### 3.3 Why the gap after lever 2

- **Tree visits per ear grow with m** (about 3.5x per doubling): the ears of a convex ring are the fan from its last
  point, long thin triangles whose boxes hold a share of the ring that grows with it. A query structure for thin
  triangles (the ear's own half-planes) would bring the visits to O(1 + k).
- **The tree is built per removal** (O(m log m)), although consecutive removals in a fan share most of their link points.
- **Below 256 points** the plain loop runs. It is O(m^2) per polygon with prefilters, which is right for small m (measured:
  the index did not pay below 256).

**Lever S1 (bounded):** the thin-ear query. At most the part of the 0.69 µs per ear that is visits: about 0.4 µs, so -1.4 s
on the cap and -2 s on p0084's three operations. Output identical. M, exact review.
**Lever S2:** the region-at-once retriangulation. Down to about 50 ms on the cap, but another output: the owner decides.
Design note: [PLANAR_SIMPLIFY_REGIONS.md](../design/PLANAR_SIMPLIFY_REGIONS.md) (region CDT against cavity-at-once, measured).

## 4. Ranked gaps (rounding and simplify), by upper bound on the reference set

Bounds are of the reference set's 78.6-81.3 s on master. A lever "after" another counts only what is left.

| rank | gap | upper bound | lever | output | status |
|---|---|---:|---|---|---|
| 1 | first rounding search on long thin results and shared-corner hits | -2.5 to -3 s | R2 | identical | after R1 |
| 2 | rounding setup scans, one at a time, several serial | -2 s | R3 | identical | after R1 |
| 3 | rounding outside `Apply` | up to -2 s | R9: split it first | - | diagnosis |
| 4 | simplify: tree visits per ear (after #2298) | about -2 s (p0084) | S1 | identical | open |
| 5 | rounding evaluations on long thin results | up to -1.5 s | R7 | identical | open |
| 6 | tiny-components loop | -1.3 s | R1 | identical | next PR (prototyped) |
| 7 | rounding tree over all triangles | -0.8 s | R6 | identical | open |
| 8 | volumes before and after | -0.6 s | R5 | changes the reported volume bits | owner question 1 |
| 9 | component scales next to the tiny loop | -0.4 s | R4 | identical | after R1 |
| - | simplify, point by point instead of per region | -5 s or more (p0084) | S2 | another triangulation | owner question 2 |

Done or in review: the pair path choice (#2300: pairs 39.9 -> 9.75 s on 24 of the 27 operations; 4 s above the path
off, being explained) and the indexed ear clipping (#2298: simplify 12.6 -> 8.3 s).

## 5. Questions for the owner (answered 2026-12-07: R5 accepted, after R1 as its own PR; S2 a design note first)

1. **R5, the volume sums in parallel.** `VolumeBefore` and `VolumeAfter` (and the volume checks that use them) are
   serial sums today. A parallel sum over fixed blocks is deterministic, but it rounds differently, so the reported
   volumes change in their last bits. The mesh does not change; a decision at a volume threshold could, in theory,
   flip at a tie. Bound: -0.6 s on the reference set. Accept a one-time change of the reported bits?
2. **S2, simplify per region.** Retriangulate each flat region once from its boundary, in O(r log r), instead of
   removing its new points one at a time with an ear clip per removal. It gives another (equally valid) triangulation
   of every flat region, so every result hash with a simplified flat region changes. Bound: from 2.4 s to about 50 ms
   on the 64k fan cap; on p0084, several seconds per operation. Worth a design note?

## 6. Pairs, assembly, and where the gap to Manifold lies

The owner's question: is the remaining factor to Manifold the cost of exact arithmetic, or still a removable cost? The data
is the path-off run (47708548618, `b2-ref-lcp-off`). It is the state that #2300 aims for, and its 27 results equal master's.

### 6.1 The phases sorted by kind

| kind | phases | ms (27 operations) | per input triangle |
|---|---|---:|---:|
| exact arithmetic proper | planes (exact planes of the triangles in pairs) 1,193, intersect (exact segment points) 128, merge crossings and predictions 370, triangulation (exact CDT) 885, classification (exact winding, stacks) 1,635 | 4,211 | 0.47 µs |
| bookkeeping over every triangle | setup (point welding 1,939; triangles 1,140), trees 2,383, cull 463, pairs 6,370, merge points 1,299, assembly without simplify 3,459, input 1,113 | 18,176 | 2.05 µs |
| rounding repair | rounding | 11,921 | 1.34 µs |
| flat-region simplification | simplify | 8,188 | 0.92 µs |
| **all** (with about 0.5 s not in these phases) | | **43,029** | **4.85 µs** |
| Manifold (the whole boolean) | | 7,841 | 0.88 µs |

The input of the 27 operations is 8.87M triangles in all (each pair's inputs, once per operation).

**Answer, in short.** Exact arithmetic is not the gap. The phases that do exact arithmetic take 4.2 s, about half of
Manifold's whole run (7.8 s). The other 38 s are passes over all triangles (welding, trees, the self-join of the pairs, assembly,
rounding), most of which are far from the intersection and leave the boolean unchanged, and the point-by-point
simplification of flat regions.

### 6.2 Pairs (after #2300)

- **What the phase does:** the candidate pairs between the two meshes and, for union and difference, the self-join of every
  triangle (self-intersections), with the tree of each mesh from `intersections.trees`.
- **Measured (path off):** 6.4 s. The same inputs give 0.3-0.9 s for a union and 0.04-0.3 s for an intersection, where
  culling leaves out the triangles away from the other mesh. So most of the phase is the self-join over all triangles of a
  union. Per input triangle: 0.07-1.1 µs on the clean meshes, 2-9 µs on p0138, p0837, p0979 and p0988 (fans of CAD
  meshes, vertex degrees up to 604: the box pairs of a self-join around a vertex of degree d grow as d^2).
- **Lower bound:** a self-join visits O(n log n) node pairs plus the box pairs it reports. Without hubs that is about
  6 box neighbours per triangle, each excluded in O(1) as sharing a corner. At about 50 ns per triangle that is 0.45 s for
  the set. The gap to the measured 6.4 s is the hub pairs (d^2 per hub vertex) and the shared-corner box pairs that are
  tested and then skipped. The counts that would split it (box pairs per self-join, of them sharing a corner) are not in
  the runs yet; they are the next probe.
- **After #2300 the phase is 10.1 s on these runs, not 6.4 s.** The cost of the path choice above the path off (about
  3.7 s) is under investigation (#2300), with two hypotheses measured and refuted. The section is updated when that is
  closed.
- **Levers (bounded):**
  - P1, the self-join without the topological neighbours: skip the box pairs of triangles that share a corner before
    the box test, from the mesh topology. Bound: most of the 6.4 s on the hub meshes.
  - P1b, a normal-cone patch certificate (#2311; Volino & Magnenat-Thalmann 1994, Schvartzman et al. 2010, Wang et al. 2017):
    the pairs inside one certified patch of an input mesh are skipped. Measured bound with the contour condition, on the pair
    loop: −46 % on the path off (6.63 → 3.56 s; P1 optimistic −27 %), −40 % on the default path (16.8 → 10.1 s; P1 −23 %).
    The patch build decides: the probe's costs 2.8 µs per triangle, break-even is about 0.35 µs (1 µs if built once per mesh).
    The default path's proxy self-join runs serially (16.8 s against 6.6 s in parallel on the path off): its own lever.
  - P2, the self-join only where it can find something. An input mesh certified free of self-intersections (by the
    caller, or cached per mesh) needs no self-join. Bound: up to the 6.4 s, but it needs an API decision of the owner.

### 6.3 Assembly without simplify

3.5 s in all. Of it:
- `order` 1.3 s and `vertices` 0.9 s: the output pieces are sorted into their output order, and the exact points are
  turned into vertices;
- `coords` 0.4 s and `edges` 0.4 s;
- `gather` 0.2 s and `pairing` 0.2 s.

It is about 0.4 µs per input triangle, and it is O(output). Bound: one pass over the output that writes the mesh, about
0.05 µs per triangle, so a factor of about 8. The unions of the large outputs carry it: p0051 union 0.63 s, p0010 union
0.41 s. The biggest single item is the order. It sorts all pieces, of which most are unsplit input triangles in input
order, so only the split ones need sorting. That bound is about -1 s.

### 6.4 What this changes in the ranking

Next to rounding (section 2, about -8 s bounded) and simplify (S1, S2), the remaining removable cost is in passes over
unchanged triangles: setup, trees, pairs, merge points and assembly order, 15 s on the set. An output-sensitive pipeline
would touch the far triangles once, to copy them; that is the structural lever behind several of the levers above (R3,
R6, P1, the assembly order). The exact phases as measured take about 0.5 µs per input triangle, about half of Manifold's
whole run per triangle: with the bookkeeping at its bounds, the exact pipeline would be within a small factor of
Manifold, and the factor would come from exact arithmetic only in that last part.
