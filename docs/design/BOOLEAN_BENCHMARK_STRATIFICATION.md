# Stratified boolean benchmark

Status: phase 1 (the features, the strata of the existing runs, the first report), owner decision 2026-12-08. Phases 2 and 3 (the stratified pool,
the procedural families for the gaps, the covering array, the regression pool) follow the phase 1 report.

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
| 4 intersection density | sparse, moderate, dense-local, face-amplified | the box candidates of a sweep: share of triangles in the overlap, mean and max candidates per triangle | face-amplified: max > 100; dense-local: mean > 8 or max > 50; sparse: < 1 % in the overlap and mean < 2 |
| 5 combinatorial extremes | normal, high-valence-hub, large-planar-patch | vertex degree and coplanar patches restricted to the overlap box | hub: max degree >= 256; patch: > 100 coplanar triangles |
| 6 rounding / cluster stress | well-shaped, sliver-rich, micro-cluster-prone | p99 aspect, smallest angle, most vertices in a cell of 1e-5 x diagonal in the overlap | cluster: >= 16 vertices in a cell; sliver: p99 aspect > 1e3 or an angle < 0.1° |
| 7 coordinates | unit-origin, far-from-origin, scale-mismatch, full-mantissa | |centre| / diagonal, diagonal ratio, share of coordinates that a float cannot hold | far: > 1e3; mismatch: ratio >= 1e3; full mantissa: > 50 % |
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
  the identities hold, only degenerate triangles: a report column approved by the owner; `NotCleanReason` is unchanged) and **broken**; the clean rate
  with its 95 % Wilson interval; the largest identity error; for ours the removed components and the effort-limit hits.
- **(C) Timing on the shared subset.** Only the operations every compared method solved (clean or degenerate-only), with their count of the stratum's
  operations; median, p90, max, operations above 5 s and 20 s, the shifted geometric mean (shift 10 ms), the paired per-operation ratios to the
  reference method (median, geometric mean, p90), and PAR-2 over the whole stratum as a secondary number (an operation not solved counts twice the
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
- The first report: [section 9](#9-first-report) (after the hosted run).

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

Follows the hosted run of `boolean-features.yml`.
