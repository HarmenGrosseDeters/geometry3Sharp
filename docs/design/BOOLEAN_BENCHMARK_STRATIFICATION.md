# Stratified boolean benchmark

Status: phase 1 done (the features, the strata of the existing runs, the first report: section 9), owner decision 2026-12-08; phase 2 (the procedural
families for the gaps) planned in section 10; phase 3 (the stratified pool, the covering array, the regression pool) follows it.

## 1. Why

The boolean classes of `benchmarks/BooleanComparison` grew one at a time: `thingi-pairs` (the EMBER protocol on 1000 Thingi10K pairs and 100 large
pairs), `thingi-contact` (exact contact placements), `abc-chained` (chains on ABC CAD models) and `abc-pairs`. Each answers its own question, but
together they do not say **which kinds of input are covered**: a random Thingi10K pair is almost always a generic transverse intersection of two clean
meshes, so one global average over 3000 operations hides the inputs where a method breaks (exact contact, hubs, dense clusters, dirty inputs). The
defects of the last months came from such inputs (#1630 fans, #1047 model 42327, the inside-out residues of the chains).

The benchmark therefore describes every pair by **cheap features** computed before any boolean, assigns it a **stratum on each of eight difficulty
axes**, and reports **per stratum**, with a coverage header that names the empty and the under-sampled strata. No published benchmark of mesh
booleans stratifies its inputs this way (section 8); the method is taken from the benchmark practice of optimization and SAT solving.

## 2. Axes and strata

The plan was consolidated from an independent second-model taxonomy and approved by the owner (2026-12-08). The thresholds are those of
`data/strata.py` (the constants at its top); a stratum that neither the features nor the row decide is **unknown**, never guessed.

| axis | strata | feature (pre-run) | rule |
|---|---|---|---|
| 1 scale & asymmetry | small, medium, large, asymmetric | T_A + T_B, max / min | asymmetric if the ratio >= 50; else small < 10k, medium < 100k, large |
| 2 input validity & topology | clean-manifold, multi-component, self-intersecting, open-far, open-crossed, non-manifold-degenerate | NotCleanReason per model, components, boundary edges, boundary vertices in the overlap box | open-crossed: a boundary vertex inside AABB(A) ∩ AABB(B); open-far: boundary outside it |
| 3 contact & coplanarity | generic-transverse, exact-coplanar, exact-touch-pinch, near-coincident, disjoint-contained | the placement of a contact class; else exactly coplanar and near-coincident box-candidate pairs | near-coincident: normals within 1e-4 rad, vertices within 1e-4 x diagonal of the plane, not exactly coplanar |
| 4 intersection density | sparse, moderate, dense-local, face-amplified | the box candidates of a sweep: share of triangles in the overlap, mean, max and p99 candidates per triangle | face-amplified: p99 > 1000 (owner 2026-12-09: the p99, was the maximum; coordinator 2026-12-09: 1000, was 100); dense-local: mean > 8 or max > 50; sparse: < 1 % in the overlap and mean < 2 |
| 5 combinatorial extremes | normal, high-valence-hub, large-planar-patch | vertex degree and coplanar patches restricted to the overlap box, the triangles in it | hub: max degree >= 256; patch: > 100 coplanar triangles and at least a fifth of the overlap's triangles (owner 2026-12-09) |
| 6 rounding / cluster stress | well-shaped, sliver-rich, micro-cluster-prone | p99 aspect and smallest angle of the triangles in the overlap box, most vertices in a cell of 1e-5 x diagonal in the overlap | cluster: >= 16 vertices in a cell; sliver: p99 aspect > 1e3 inside the overlap only (owner 2026-12-09; coordinator 2026-12-09: without the smallest-angle criterion) |
| 7 coordinates | unit-origin, far-from-origin, scale-mismatch, full-mantissa | |centre| / diagonal and diagonal ratio of the placed pair; the share of coordinates that a float cannot hold, of the models before the placement (model table) | far: > 1e3; mismatch: ratio >= 1e3; full mantissa: > 50 % in either model (owner 2026-12-09; was the placed pair) |
| 8 operation structure | binary, short-chain, deep-chain, n-ary | the class | chains of 3-5 steps are short, >= 20 deep; n-ary >= 8 operands |

`exact-touch-pinch` has no pre-run feature yet: a contact through a vertex or an edge only is not told apart from a face contact by the box
candidates. Phase 2 adds it with the targeted placements (section 4).

During a run, ours also records the stratum's own stress (the filter failures, the coplanar pairs, the largest defect cluster, the drift, the
removed components, the effort-limit hits); those are outcomes, not features, and stay out of the stratum assignment.

## 3. Features

`BooleanComparison pair-features <dir>` measures the placed pair `A.off`, `B.off`; `model-features <out.csv> <mesh>...` one model per line. Both use
only O(T) scans, one sort-and-sweep over the triangle boxes inside the overlap box (closed boxes: a face contact has a flat overlap box, which counts)
and `ExactPredicates.Orient3d` for coplanarity; no exact triangle-triangle test and no boolean. The sweep stops at 5e7 candidate pairs
(`candidates_truncated`). The pair features of a typical Thingi10K pair take 0.1-0.2 s.

Since phase 1, `compare.py` stores the pair features in every pairwise row (`input.features`; `BOOLCMP_FEATURES=0` turns them off), so every class
collects them from its next run. The rows of earlier runs are tagged by `.github/workflows/boolean-features.yml`: it places every pair of the
committed lists as `compare.py` does, measures it without running a boolean, and reports the stored rows with these features (`strata.py report
--features`). The model and pair feature tables are numbers per model id and per pair id; the owner approved committing such a table (no geometry, no
per-vertex data, no thumbnails).

## 4. Selection (phases 2 and 3)

- **Stratified real pairs.** Pre-index Thingi10K and one ABC chunk with the model table, bucket the models per stratum, draw stratum-targeted pairs with
  SplitMix64 (any model at most 3 times per stratum), and pose each pair for its stratum: a random rotation for generic pairs, the exact transforms of
  `thingi-contact` for coplanar and near-coincident pairs, targeted placements for open-far against open-crossed and for a hub inside the overlap.
- **Sample sizes.** 30 pairs per one-dimensional real stratum: with 90 operations and no failure, the rule of three bounds the failure rate below
  3.3 % (95 %), and a pair-defect rate of 10 % is seen with about 96 % power. 10-15 pairs for the expensive strata (large, deep chains), 3 per
  covering-array cell, 5-8 points per procedural family.
- **Covering array.** A pairwise (t = 2) covering array over the core axes with the forbidden combinations removed, about 30-35 cells x 3
  replicates, filled from the real pool or, where it has nothing, from procedural fallbacks.
- **Hard-case mining.** Static (the top 1 % tails of the features) and from telemetry (operations above 5 s, not clean, a defect cluster above 100,
  an effort limit, a disagreement between methods), into the regression pool.
- **Procedural families** with a scaling knob for the strata real data lacks: hub slices (64 / 512 / 4096 / 16384), cluster density, UTM offsets with
  a scale mismatch, open-boundary crossings, chain depth (5 / 25 / 100).

The three gaps to fill first (phase 2): micro-cluster-prone geometry in the overlap; high-valence hubs with a size asymmetry in the overlap; dirty
distinct pairs split into open-far and open-crossed (and self-intersecting inputs with exact or near contact).

## 5. Report

Never one global average (`strata.py report`):

- **(A) Coverage header.** Per axis the populated strata of the total, the cases per stratum, the under-sampled strata (fewer than 30 cases), the
  empty ones and the unknown cases; the 2-way coverage (the cells stratum x stratum over all axis pairs that have a case) with the blind spots listed;
  the worst stratum of the reference method (its clean rate and its broken-or-failed rate).
- **(B) Outcomes per stratum and method.** Rejected (the method refuses the input) apart from failed (failure, crash, timeout); the tiers **clean**
  (including an empty result whose volume identities hold and that the rounding did not empty), **degenerate-only** (closed, no self-intersection,
  the identities hold, only degenerate triangles: a report column approved by the owner; `NotCleanReason` is unchanged), **emptied by rule** (empty
  because the rounding removed thin components, the thin-solid rule of 2026-11-19: neither clean nor broken, owner 2026-12-09; `NotCleanReason` and
  `RoundingClean` unchanged) and **broken**. A pinched result (correct, touching itself at an edge or a vertex) is clean and counted. The clean rate is
  given with its 95 % Wilson interval, over the accepted operations without the emptied ones; the largest identity error; for ours the removed components and the effort-limit hits.
- **(C) Timing on the shared subset.** Only the operations every compared method solved (clean or degenerate-only), with their count of the stratum's
  operations; median, p90, max, operations above 5 s and 20 s, the shifted geometric mean (shift 10 ms), the paired per-operation ratios to the
  reference method (median, geometric mean, p90), and PAR-2 over the whole stratum as a secondary number (a result emptied by rule counts as solved; an operation not solved counts twice the
  timeout). Performance profiles (Dolan and Moré) per axis follow with the stratified pool. CGAL EPECK's budget is spread evenly over the strata it
  accepts (eg 10 pairs per stratum) instead of a uniform sample.

## 6. Pools

- **Stratified pool**, frozen per version.
- **Reference sample**: 200-300 unstratified `thingi-pairs` pairs, for continuity with the runs before.
- **Regression pool**, append-only and never averaged: case id, issue or PR, stratum, symptom, oracle expectation and the time after the fix; 1-3 of the
  smallest reproducers per root cause plus a procedural stand-in; a case moves from tracked-failing to locked-regression with a time gate of 1.5-2x;
  it is split into fast and heavy once it holds about 100-150 external cases.

## 7. Phase 1

- `Features.cs` (`pair-features`, `model-features`), the features in every `compare.py` row, the model table in `abc-pairs`.
- `data/strata.py`: `tag`, `report`, `features` (the features of a manifest without a boolean); `test_strata.py`.
- `.github/workflows/boolean-features.yml`: the features of the `thingi-pairs` and `thingi-contact` lists and the stratum report of their stored rows
  (and of the `abc-chained` rows, whose axes other than scale and operation stay unknown: their inputs after the first step are results).
- The first report: [section 9](#9-first-report) (run 48238158132).

## 8. Prior art

The citations were checked against the publisher or DOI records (Crossref) on 2026-12-08; where a detail could not be checked, it says so.

- **EMBER** (P. Trettner, J. Nehring-Wirxel, L. Kobbelt, *EMBER: Exact Mesh Booleans via Efficient & Robust Local Arrangements*, ACM TOG 41(4),
  SIGGRAPH 2022, [doi:10.1145/3528223.3530181](https://doi.org/10.1145/3528223.3530181)): the random-pair protocol of `thingi-pairs` (random pairs of
  solid Thingi10K models, normalized, randomly rotated, overlapping). The protocol details here follow our own README and a later description; the
  evaluation section of the paper was not re-read for this note.
- **Mesh arrangements** (Q. Zhou, E. Grinspun, D. Zorin, A. Jacobson, *Mesh arrangements for solid geometry*, ACM TOG 35(4), 2016,
  [doi:10.1145/2897824.2925901](https://doi.org/10.1145/2897824.2925901)) and **Thingi10K** (Q. Zhou, A. Jacobson, arXiv:1605.04797, 2016): the
  robustness baseline, and the per-model statistics (manifoldness, self-intersections, degeneracies) that this note's model table extends.
- **Cherchi et al.** (G. Cherchi, M. Livesu, R. Scateni, M. Attene, *Fast and robust mesh arrangements using floating-point arithmetic*, ACM TOG 39(6),
  2020, [doi:10.1145/3414685.3417818](https://doi.org/10.1145/3414685.3417818); G. Cherchi, F. Pellacini, M. Attene, M. Livesu, *Interactive and
  robust mesh booleans*, ACM TOG 41(6), 2022, [doi:10.1145/3550454.3555460](https://doi.org/10.1145/3550454.3555460)): evaluated on Thingi10K and
  on dedicated stress cases (eg thickened disks), chosen by hand, not by measured features.
- **Lévy** (B. Lévy, *Exact predicates, exact constructions and combinatorics for mesh CSG*, ACM TOG 44(5), 2025,
  [doi:10.1145/3744642](https://doi.org/10.1145/3744642), arXiv:2405.12949): its **ThingiCSG** set is 83 OpenSCAD CSG trees (OpenSCAD's examples and
  tests, a tutorial, the author's regression cases), not derived from Thingi10K; a curated set of hard cases, close to our regression pool.
- **Manifold** (Apache-2.0) keeps its hard cases as unit tests; **MeshLib** publishes vendor comparisons (blog pages of 2024 and 2026, not verified
  here); the **Open-Boolean-Benchmark** runners (github.com/Open-Boolean-Benchmark) run about 15 libraries through one I/O contract with self-reported
  capability tags, which our `obb` runner uses. None of them stratifies by features.
- **MIPLIB 2017** (A. Gleixner et al., *MIPLIB 2017: data-driven compilation of the 6th mixed-integer programming library*, Math. Prog. Comp. 13(3),
  443-490, 2021, [doi:10.1007/s12532-020-00194-3](https://doi.org/10.1007/s12532-020-00194-3)): instances chosen for diversity over feature clusters
  (the clustering details from the paper's summaries, not re-read in full).
- **Instance space analysis** (K. Smith-Miles, D. Baatar, B. Wreford, R. Lewis, Computers & OR 45, 12-24, 2014,
  [doi:10.1016/j.cor.2013.11.015](https://doi.org/10.1016/j.cor.2013.11.015); K. Smith-Miles, M. A. Muñoz, ACM Computing Surveys 55(12), 2023,
  [doi:10.1145/3572895](https://doi.org/10.1145/3572895)): instances described by features, where each algorithm does well, and the gaps of an
  instance set; the coverage header is its one-dimensional form.
- **Combinatorial testing** (D. R. Kuhn, R. N. Kacker, Y. Lei, *Practical Combinatorial Testing*, NIST SP 800-142, 2010,
  [doi:10.6028/NIST.SP.800-142](https://doi.org/10.6028/NIST.SP.800-142)): t-way covering arrays, the source of the pairwise array of section 4.
- **PAR-2** (SAT Competition, eg the [2024 tracks](https://satcompetition.github.io/2024/tracks.html): the runtime plus twice the timeout for an
  unsolved instance), the **shifted geometric mean** (as in T. Achterberg, *Constraint Integer Programming*, PhD thesis, TU Berlin, 2007; the section
  and the shift values there were not checked) and **performance profiles** (E. D. Dolan, J. J. Moré, *Benchmarking optimization software with
  performance profiles*, Math. Prog. 91(2), 201-213, 2002, [doi:10.1007/s101070100263](https://doi.org/10.1007/s101070100263)).

A search for a formal stratification of mesh boolean benchmarks found none (2026-12-08: the papers above, the OBB runners, the MeshLib pages).

## 9. First report

**Sources** (2026-12-09), ours / manifold / CGAL EPECK:
- the stored rows of four classes;
- the pair features from the rows themselves (`thingi-contact`, `abc-pairs`, which carry them since #2466), or from the table of run 48238158132 of `boolean-features.yml` (`thingi-pairs`: the 1100 pairs placed and measured, no boolean).

| class | run | library | date | features |
|---|---|---|---|---|
| `thingi-pairs`, `thingi-pairs-size` | 48163829861 | 1713c660 | 2026-12-08 | table (run 48238158132) |
| `thingi-contact` | 48243816659 | fe31cd58 | 2026-12-09 | in the rows |
| `abc-pairs` | 48235389831 | e0720575 | 2026-12-09 | in the rows |
| `abc-chained` | 46138598811 | 2959dfaa | 2026-11-28 | none: unknown but scale and operation |

The binary rows come from three libraries of 2026-12-08/09; the chains are older. The feature tables and the first version of this report
(with the November contact rows) are on `runs/boolean-features/run-48238158132-phase1`.

**Coverage** (1925 cases):

| axis | populated | cases per stratum | empty |
|---|---|---|---|
| scale | 4 / 4 | medium 1386, small 395, large 120, asymmetric 24 | – |
| validity | 4 / 6 | clean-manifold 1459, multi-component 355, non-manifold-degenerate 4, self-intersecting 1 | open-far, open-crossed |
| contact | 4 / 5 | generic-transverse 1095, disjoint-contained 344, near-coincident 194, exact-coplanar 186 | exact-touch-pinch (no feature yet) |
| density | 4 / 4 | dense-local 959, moderate 132, sparse 97, face-amplified 31 (706 unknown: the `abc-pairs` rows and the chains) | – |
| combinatorial | 3 / 3 | normal 1542, large-planar-patch 265, high-valence-hub 12 | – |
| rounding | 2 / 3 | well-shaped 971, sliver-rich 248 (706 unknown) | micro-cluster-prone |
| coordinates | 2 / 4 | unit-origin 1166, full-mantissa 653 | far-from-origin, scale-mismatch |
| operation | 2 / 4 | binary 1819, short-chain 106 | deep-chain, n-ary |

- **2-way coverage:** 209 of 473 cells (44 %).
- **Empty strata:** the gaps the plan names for phase 2 (open-far / open-crossed, micro-cluster-prone, far-from-origin, scale-mismatch, deep chains, n-ary), plus exact-touch-pinch, which needs a feature first.
- **Under-sampled:** the hub stratum holds 12 pairs, under the 30 of the plan.

**The owner's decisions of 2026-12-09.** The thresholds of the first version did not separate the Thingi10K data: sliver-rich held 87 % of the
pairs, full-mantissa 92 % (by construction of the EMBER rotation), face-amplified 66 % and large-planar-patch 46 %. The owner decided:
- slivers count inside the overlap box only;
- full mantissa is taken from the models before the placement (the model tables);
- face amplification is decided on the p99 of the candidates per triangle;
- the planar patch must hold at least a fifth of the overlap's triangles, and more than 100. With that share, 265 of the 1819 binary pairs fall in the stratum (it was 1010); a tenth would give 532, a third under 148.

The new overlap features come from the re-measurement, run 48263190979 of `boolean-features` (`run-48263190979-phase1b`). It covers 1219 pairs of
the `thingi-pairs` and `thingi-contact` lists; the 31 refused contact placements have none. A row measured before a feature existed takes the keys it
lacks from that table, and its own values win. The 600 `abc-pairs` rows get the new features with their next run, so their rounding and density
stay unknown until then, as do the chains.

**Two calibrations, coordinator decisions of 2026-12-09** (benchmark classification constants; the owner can overrule them). With the owner's
rules alone, two strata still held most of the measured pairs:
- **sliver-rich: 873 of 1219 (72 %).** 625 of them were there only through the smallest angle, one angle below 0.1° among the overlap's triangles; the median smallest angle in the overlap is 0.013°.
- **face-amplified: 509 (42 %),** with the median p99 of the candidates per triangle at 77.

The coordinator dropped the smallest-angle criterion (sliver-rich: the p99 aspect inside the overlap above 1e3) and raised face amplification to a p99 above 1000. The strata now hold 248 (20 %) and 31 (2.5 %, about the 30 per stratum of the plan).

Outcomes in the calibrated strata:
- **sliver-rich:** ours 731 of 744 operations clean, 12 emptied by rule, 1 degenerate-only; manifold degenerate-only in 36 %; CGAL EPECK broken in 33 of 144.
- **face-amplified:** ours clean in all 93; manifold degenerate-only in 72 of 93 (77 %); CGAL EPECK (4 pairs) 7 clean, 5 degenerate-only.

**Outcomes per contact stratum** (operations clean / degenerate-only / emptied by rule / broken; rejected 0):

| stratum | ours | manifold | CGAL EPECK |
|---|---|---|---|
| generic-transverse (1095 pairs) | 3285 / 0 / 0 / 0 | 1886 / 1399 / 0 / 0 | 649 / 134 / 0 / 0 (261 pairs) |
| exact-coplanar (186) | 556 / 0 / 0 / 2 | 373 / 141 / 0 / 44 | 363 / 153 / 0 / 14, 28 failed |
| near-coincident (194) | 452 / 1 / 129 / 0 | 326 / 180 / 0 / 76 | 3 / 189 / 0 / 355, 35 failed |
| disjoint-contained (344) | 1032 / 0 / 0 / 0 | 961 / 71 / 0 / 0 | 534 / 0 / 0 / 0 (178 pairs) |

- **Pinched results count as clean.** Correct, touching themselves only at an edge or a vertex, they are clean per `analyze.py` (owner 2026-11-17) and the plan ("pinches shown"). The first version of `strata.py` counted them as broken; this report fixes that and shows them in a column. Ours has 56 pinched results among the exact-coplanar ones, mostly mirror differences.
- **Ours, binary.** 5457 operations:
  - 5325 clean (99.94 % of the 5328 not emptied);
  - 1 degenerate-only;
  - **129 emptied by rule**: the difference of a model and its copy shifted by a few ulps is, exactly, a shell a few ulps thick, which the thin-solid rule removes. That is 69 of 69 in `abc-pairs` and 60 of 60 in `thingi-contact`.
  - **2 broken**: pinched mirror differences whose volume identities miss 1e-7 (`thingi-contact` mirror p0024, 1.3e-7; `abc-pairs` c0199, 2.4e-5).
  - The worst stratum of ours is exact-coplanar: 99.6 % clean.
- **Ours, the short chains** (November library): 298 of 318 clean, 19 emptied by rule, 1 broken.
- **Manifold** is never broken on generic pairs, but degenerate-only in 43 % of them; on near-coincident pairs it is broken in 13 %.
- **CGAL EPECK** is clean on generic and disjoint pairs (with some degenerate-only results). On near-coincident pairs it is clean in 3 of 582 operations (189 degenerate-only, 355 broken, 35 failed).

**Timing on the shared subset** (binary: 1989 of 2457 operations that all three solved; ratios per operation to ours):
- **Medians:** ours 250 ms, manifold 33 ms, CGAL EPECK 55 ms; median ratios 0.14 and 0.25.
- **Above 5 s:** CGAL EPECK 22 operations, ours 1; none above 20 s in the shared subset.
- **PAR-2 per stratum** (a result emptied by rule counts as solved): exact-coplanar 2.7 s (ours) against 47 s (manifold) and 46 s (CGAL EPECK); near-coincident 1.5 s against 78 s and 402 s; all binary 1.1 s against 29 s and 106 s.
- **Outside the shared subset:** issue #2478, two ulp-shift differences of ours at 25-26 s.

**Open points for phase 2:**
- **The `abc-pairs` rows:** their next run measures the new features.
- **Not verified here:**
  - the identity drift of 9 `abc-pairs-self` pairs (up to 4.6e-6, clean results);
  - whether the pinches of the mirror differences are exactly those of the exact result.
- **Issue #2478:** its procedural stand-in shows a union left with degenerate triangles at a pair-test budget stop.
- **Missing features:** the chains have none; a `boolean-features` mode for their first steps would tag them.

## 10. Phase 2: the gap families

Status: the three gap families built (#2485) and run once (section 10.5); the coordinate and chain families added (section 10.7, not yet run on a runner). The three gaps of section 4 come first. They are procedural families, each with a
scaling knob. Each family has a target stratum, and the pair features must put each point of it there; a point that lands elsewhere is a failed
generator, not a data point.

### 10.1 Where they live

- **Generator:** the command `synth-strata` of `BooleanComparison` (`StrataFamilies.cs`), next to `synth` (`Synthetic.cs`). It writes one case directory per point (`A.off`, `B.off`, `info.json` with the analytic volumes where known) and a manifest of compare.py cases.
- **Classes:** `strata-proc-<family>`. Rows carry the pair features as every compare.py row does, so `strata.py report` places them.
- **No data fetch:** the meshes are procedural, so the families run in the PR tier (a small point per family) and in full on a runner (the whole knob range).

### 10.2 The families

| family | target stratum | construction | knob (points) | oracle |
|---|---|---|---|---|
| `cluster` | rounding: micro-cluster-prone (16+ vertices in a 1e-5 x diagonal cell inside the overlap), with clean inputs | the unit box with its top face refined at the centre into a patch of k x k cells of side s x diagonal (a ring of corner fans around a grid); B is a box whose faces cross the top face through the patch: dense tiny triangles at the crossing, the 42327 type (#1047) | k = 8, 16, 32, 64 at s = 2e-6; s = 3e-6, 4e-6 at k = 16 (6 points) | the volumes of two boxes (the refinement does not change the solid) |
| `hub` | combinatorial: high-valence-hub for v >= 256 (v = 64 is the control: normal), and scale: asymmetric where 2v / T_B >= 50 | a cone over a regular v-gon (apex and base centre of valence v) against a 12-triangle box or a 108-triangle sphere around the apex | v = 64, 512, 4096, 16384, each against the box and the sphere (8 points) | the identities |
| `dirty` | validity: open-far and open-crossed; self-intersecting with contact exact-coplanar or near-coincident | (a) a sphere of radius 0.45 at (1, 0.5, 0.5) against the unit box meshed 16 x 16 per face, with a hole of h boundary edges (one triangle, or an m x m cell block) at the centre of the face x = 0 (far) or x = 1 (crossed); (b) two overlapping boxes in one mesh against a box on its face x = 1.5, exactly or turned by 1e-6 rad about that face's centre | h = 3, 12, 48 for both placements of (a), 6 points; (b) 2 points | the identities; ours runs as `ours` (AllowOpenMeshes, as the benchmark always ran it) and as `ours_closed` (the library default: open inputs refused, reported as rejected) |

**Changes from the first plan** (found while building, enforced by the check):
- **cluster:** at s = 1e-6 the patch's triangles are degenerate by `NotCleanReason` (the relative threshold), so the family starts at 2e-6. Its target includes clean-manifold validity. At 5e-6 the densest cell holds exactly 16 vertices, the threshold, so the points stop at 4e-6.
- **hub:** 64 is below the hub threshold, so it is the control. The asymmetry is computed per point, not assumed.
- **dirty:** the sphere grew to radius 0.45, so that the overlap box holds the border of the largest hole. The near contact is a tilt of 1e-6 rad, not a parallel gap of one ulp: the box candidates use exact closed boxes, so a parallel gap separates them and the feature could not see the contact.

Every family is deterministic: the knob alone fixes the mesh, with no random numbers. The points are small enough for the PR tier at their smallest
knob, under 5 s per point for ours; larger knobs run on the runner.

### 10.3 Checks of the generator (tests, before any run)

- Each point's pair features put it in its target stratum.
- For each family, the knob moves the feature that the stratum is about: vertices per cell for `cluster`, valence for `hub`, boundary vertices in the overlap for `dirty`.
- The analytic volumes of the closed points hold for ours at the smallest knob (one boolean per family).
- Mutants: a generator that misplaces the refinement patch (outside the overlap), or the hole (crossed where far is meant), must fail the stratum check.

### 10.4 Run and report

- **The runner job:** `.github/workflows/strata-families.yml` (`workflow_dispatch`, one job, no data fetched). It writes the full knob range, fails on a point that misses its target (`data/strata_families.py check`), and runs ours, ours_closed, manifold and CGAL EPECK as black boxes. The rows and the stratum report go to `runs/strata-families` and into the log.
- **Open inputs:** for ours (AllowOpenMeshes), a result is generally not closed, so the report shows such results rather than judging them.
- The report merges these rows with the real pools. Each family's line states its points and which knob values failed or were slow.
- A point that breaks ours goes to the regression pool (section 6) with its smallest knob as the reproducer.

### 10.5 First run (2026-12-09)

Run 48282105273 of `strata-families.yml` (master d71149d5, label `first`, 4 cores, CGAL 6.1.1, manifold3d 3.0.1, 300 s per boolean); the rows and the stratum report are in `runs/strata-families/run-48282105273-first`. All 22 points land in their target strata. Operations per family and method (3 operations per point):

| family | method | clean | degenerate-only | broken | rejected | median / max ms |
|---|---|---|---|---|---|---|
| cluster (6 points) | ours | 18 | 0 | 0 | 0 | 70 / 414 |
| | ours_closed | 18 | 0 | 0 | 0 | 70 / 409 |
| | manifold | 18 | 0 | 0 | 0 | 1 / 10 |
| | cgal_epeck | 4 | 14 | 0 | 0 | 4 / 7 |
| hub (8 points) | ours | 23 | 1 | 0 | 0 | 404 / 75012 |
| | ours_closed | 23 | 1 | 0 | 0 | 410 / 76956 |
| | manifold | 21 | 3 | 0 | 0 | 213 / 4004 |
| | cgal_epeck | 0 | 16 | 8 | 0 | 286 / 1596 |
| dirty (8 points) | ours | 14 | 0 | 10 | 0 | 138 / 192 |
| | ours_closed | 6 | 0 | 0 | 18 | 30 / 31 |
| | manifold | 3 | 0 | 3 | 18 | 1 / 1 |
| | cgal_epeck | 0 | 0 | 0 | 24 | – |

**What the families show**
- **hub, speed (ours):** union and difference at a hub of valence 16384 take 70 to 77 s (manifold 3 to 4 s, CGAL 1.6 s), of which 56 to 63 s are the phase `intersections.pairs`; the intersection of the same pair takes 1.4 to 3.7 s (pairs 92 to 102 ms). From v = 4096 to 16384 the phase grows from 3.7 s to 56 s, about the square of the valence. This is above the 20 s rule for one input: #2492. The cone base is a plane of v triangles, so the linear coplanar path is chosen. There, each side triangle queried the base by its whole box (all v base triangles at the axis), and the side star was self-joined by boxes without the hub join of #2230. The intersection culls the base and takes the legacy path. Fixed in the PR of #2492, with output byte-identical to the run.
- **hub, rounding (ours):** the difference at v = 16384 (box) stops at the pair budget (5M pair tests, 2165 evaluations) and keeps 1892 degenerate triangles: degenerate-only, the only non-clean closed result of ours in the run.
- **cluster, accuracy (ours):** all 18 are clean, but at k = 32 (s = 2e-6) and at s = 4e-6 (k = 16) the union and the difference differ from the analytic volume by 3.0e-8 relative (about 1e-7 absolute), the intersection by 1e-15. The rounding edits there move vertices by up to 2.8e-5, about 14 cells; manifold and CGAL stay at 1e-16 to 1e-14. The other four points are at 1e-15 to 1e-12. The drift stays inside the documented bound: in every row of ours, the largest move is at most the bound the repair applied (`RoundingMaxDisplacement` 1e-5 times the diagonal; at most 1.0 times the bound, at k = 32 difference). It is a known accuracy gap of the rounding, not a defect.
- **CGAL EPECK:** exact, but its float output keeps degenerate triangles: 4 of 18 cluster and none of 24 hub operations are clean. It refuses every open or self-intersecting input.
- **dirty (ours):** the 6 self-intersecting operations are clean (manifold: 3 broken, among them an empty intersection; CGAL refuses them). Open inputs (AllowOpenMeshes) give results that are not closed exactly where the hole is part of the result: the union for far holes, the intersection and the difference for crossed holes, and at h = 48 also the union of the crossed hole (10 broken, as section 10.4 expects). ours_closed refuses all 18 open operations, as manifold and CGAL do.

### 10.6 After the three gaps

- Done in section 10.7: far-from-origin with scale-mismatch and deep chains (5 / 25 / 100). n-ary in section 10.8.
- exact-touch-pinch, which needs a feature first.
- The covering array, filled from the real pools with these families as fallbacks.

### 10.7 The coordinate and chain families

| family | target stratum | construction | knob (points) | oracle |
|---|---|---|---|---|
| `coord` far | coordinates: far-from-origin (centre / diagonal > 1e3), contact generic-transverse | two boxes of side 1 (8 x 8 cells per face), the second shifted by (0.5, 0.25, 0.125), both moved by `offset` along all axes | offset = 1e4, 1e8, 1e12 (3 points); every vertex is exact (the ulp of 1e12 is 1.2e-4) | the volumes of the two boxes |
| `coord` mismatch | coordinates: scale-mismatch (diagonal ratio >= 1e3), scale asymmetric | a box of side `ratio` (8 x 8 cells per face) at the origin, a box of side 1 poking 0.25 through its face x = ratio / 2 | ratio = 1e3, 1e6, 1e9 (3 points) | the volumes of the two boxes |
| `coord` farmismatch | coordinates: far-from-origin (the first rule of `strata.py` hides the mismatch) | the mismatch pair moved by `offset`, with offset > 1e3 x ratio | (5.6e6, 1e3), (1e10, 1e6) | as mismatch |
| `chain` | operation: short-chain (depth 5), deep-chain (25, 100) | a row of boxes 0.9 apart (the y and z faces exactly coplanar, the x faces overlapping by 0.1), united one after the other, then a cube void subtracted at the centre of each of the first boxes; an Open Boolean Benchmark request | depth = 5, 25, 100 booleans (3 points) | the volume of the row minus the voids, at the last result |

- **Checks:** as in section 10.3. The pair features put each `coord` point in its target stratum (`strata_families.py check`); a chain has no pair, so its stratum is the class (`strata-proc-chain-<depth>`: `CHAIN_CLASSES` in `strata.py`). Mutants of the tests: the far point moved back to the origin, the mismatch box shrunk to ratio 10, a chain under the wrong depth class, a generator that drops a void, and one that does not move the far pair.
- **Reporting:** a sequence row has no `union_*` columns, so `strata.py` reads its last result as the operation `final`: clean when closed, manifold, free of self-intersections, degenerate and zero-area triangles and unpaired edges, with the analytic volume; a pinch stays clean, as in the binary rows (`expected_error` <= 1e-7).
- **Local check (ours, 2026-12-10):** all 11 points land in their strata and are clean in 12 to 1129 ms of the boolean (the depth-100 chain 1.1 s, the others under 140 ms). The identity error of the mismatch points is 1.2e-8 at ratio 1e6 and 1.2e-11 at 1e9, below the tolerance of 1e-7 but unexplained (#2547).
- **The volume oracle is blind there:** the error is relative to the volume of the big box (1e9 at ratio 1e3, 1e27 at 1e9), so the 0.25 poke cannot fail a mismatch point; for these points a clean verdict is structural only (closed, manifold, no self-intersections) until #2547 is decided.
- **Run:** `.github/workflows/strata-families.yml` writes these points with the others (default families). Its `FAMROW` lines list the `final_*` columns of a chain as well (owner approved the one-word workflow change, 2026-12-10).

### 10.8 The n-ary family

| family | target stratum | construction | knob (points) | oracle |
|---|---|---|---|---|
| `nary` | operation: n-ary (8 or more operands) | m x m x m unit cubes 0.9 apart (each face plane shared by a layer of cubes, neighbours overlapping by 0.1), united one after the other as an Open Boolean Benchmark request | m = 2, 3, 4, 5: 8, 27, 64, 125 operands (7 to 124 booleans) | the cube of side 0.9 (m - 1) + 1 |

- **What it measures:** all tools get the same request, a chain of unions; the class `strata-proc-nary-<operands>` puts the rows in the n-ary stratum. It does not measure the one-pass boolean of `ExactMeshBoolean` over all operands (`BooleanComparison nary`, README): that needs a method of `compare.py` that runs one pass, a follow-up, because the workflow's method list is owner-set.
- **Checks:** the class gives the stratum (`check_case`, as for chains); the test counts 8 loads and 7 unions, and the point is clean with the analytic volume.
