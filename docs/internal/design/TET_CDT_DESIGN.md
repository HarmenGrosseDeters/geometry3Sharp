# Tet P4(c): an input-conforming constrained Delaunay tetrahedralization (design study, 2026-12-13)

**Status:** design study for the owner and an independent cross-check; no library code, no runs. Research track 1, redirected by the owner on
2026-12-13 ("the tet function is used, so continue"). It is the stage 0 study that [plans/tet-p4c-input-conforming-cdt.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/plans/tet-p4c-input-conforming-cdt.md)
option B asked for; P4(c) itself stays parked until the owner's go on the pre-registered spike (section 9). Pre-registration:
issue [#2736](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2736) (supersedes the interior-probe pre-registration of #2734).

## 1. Result in short

1. **What the study is for.** Today `MeshTetrahedralization` fills the alpha wrap, an offset surface about diagonal / 600 from the input, and
   reaches >= 10 degrees on 489 of 491 successful Thingi10K meshes ([TET_MESHING.md](../../algorithms/TET_MESHING.md) 17.21). Its gap is the surface: not the input
   (median input-to-boundary 0.031 of the diagonal at the default alpha, 17.1 rank 1). An exact CDT gives a mesh whose boundary is the input surface.
2. **The algorithm exists and is robust on valid input.** Diazzi, Panozzo, Vaxman, Attene (2023) compute the CDT of a piecewise-linear complex
   with 100 % success on the 4408 valid Thingi10K models, using indirect predicates for Steiner points on input segments. Its limits:
   it bounds no dihedral angle, it adds many Steiner points (average 25k, worst 10 million), and 1.2 % of models take over 60 s.
3. **The kernel gap is larger than "one new point type".** The generator emits only one-implicit-point `orient3d` (LPI, TPI) on the integer grid,
   no indirect `inSphere` at all, and nothing with a scalar parameter `t`. `Delaunay3` stores `Vector3d`, so implicit points need a core
   refactor. Section 4.
4. **The quality goal does not carry over for free.** The CDT bounds no dihedral. Hard ceilings are the input's smallest dihedral, cap triangles
   (an angle near 180 degrees) and thin parts; needle triangles alone do not force a small dihedral. Whether CDT plus a quality pass reaches
   5 degrees on real input is open and is the main question of the spike (section 7, 9).
5. **Recommendation: staged, with a slow rational reference implementation first** (section 9), run on a stratified sample under a declared runtime
   budget. Step 0 is a census with existing code, step 1 the reference in a benchmark project, step 2 (the fast implementation) only after the
   owner sees the step 1 numbers. Effort of the whole scope: 5 to 7 months (the bare CDT 3 to 4).

## 2. What was read

- **Read in full:** (a) L. Diazzi, D. Panozzo, A. Vaxman, M. Attene, *Constrained Delaunay Tetrahedrization: A Robust and Practical Approach*,
  arXiv:2309.09805v1 (18 Sep 2023), all 15 pages including appendices A and B; (b) J. R. Shewchuk, *Constrained Delaunay Tetrahedralizations and
  Provably Good Boundary Recovery*, 11th International Meshing Roundtable 2002 (12 pages, from the author's PDF). Both from the PDF text; figures
  were not inspected, and the figure-heavy parts of (b) came out noisy. The published TOG version of (a) may differ from v1.
- **Skimmed only (abstract and introduction):** Shewchuk, *Sweep algorithms for constructing higher-dimensional constrained Delaunay
  triangulations*, SoCG 2000. Downloaded, not read: Shewchuk 1998 (existence condition) and 2003 (CDT by flips).
- **Not obtainable here (host not reachable) and so not read:** H. Si, K. Gärtner 2005 and 2011 (segment and face recovery, Steiner positions,
  cavity expansion). Also not read: Mitchell and Vavasis 2000. The paper's section 3.3 summary of Si's split rules is all I have. Reading them stays a gate before step 2.
- **Not read:** Attene 2020 (indirect predicates), Edelsbrunner and Mücke 1990 (simulation of simplicity), Mitchell and Vavasis 2000 (named by the
  cross-check, section 7).
- **Read earlier in this repo (not re-read in full):** the 2026-11 dihedral-floor spike and the 2026-12-12 exact-quality note under `docs/internal/research/`,
  [TET_MESHING.md](../../algorithms/TET_MESHING.md) sections 12, 16, 17.1, 17.21, [INDIRECT_PREDICATES.md](INDIRECT_PREDICATES.md) sections 1 to 4,
  [SAFE_ROUNDING_THINGI10K.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/perf/SAFE_ROUNDING_THINGI10K.md).
- **Never opened:** the reference code of the paper (licence not checked, listed GPL / LGPL in the plan), TetGen (AGPL), CGAL (GPL).
- **Review:** a blind independent cross-check of the first version (#2736, comment of 2026-12-13) returned CHANGES; this version applies its findings.

## 3. The algorithm as the paper states it

Input: a PLC (vertices, segments, polygonal facets, closed under intersection). Output: a tetrahedralization of the convex hull with exactly the
input vertices plus Steiner points on input segments, in which every input facet is a union of tet faces, constrained Delaunay.

1. **Delaunay tetrahedralization** of the input vertices by Bowyer-Watson insertion.
2. **Segment recovery** (Si and Gärtner): a segment missing from the DT is split at a Steiner point on it. Segments are classed by the number of acute
   end vertices (0, 1, 2). Class 2 is split at its midpoint. Otherwise the "reference point" is the encroaching vertex whose circle through the segment
   has the largest radius, and the split point is the intersection of the segment with a sphere around an end vertex (or the midpoint), so it can be
   irrational. Splitting repeats because a segment present before can go missing after an insertion.
3. **Face recovery**: a facet pierced by DT edges is missing. The tets around the piercing edges form cavities, split by the facet's plane into two
   half-cavities. Each half-cavity is re-tetrahedralized by a local Delaunay of its vertices, expanded across boundary triangles that are absent.
4. **The gap the paper found in TetGen's theory** (section 3.5): the expansion can add a tet from across the facet's plane, so the two half-cavity
   meshes intersect. It happens on 2 of 4408 models. The fix is a **modified gift-wrapping** (after Shewchuk 2000b) for those cavities: one tet at a
   time on the open boundary, valid when (i) the apex is on the inner side (orient3d), (ii) the tet meets cavity boundary triangles only in shared
   sub-simplices, (iii) no visible cavity vertex is in its circumsphere. Cospherical ties are broken by a symbolic perturbation that depends only on
   the vertex order in one global vector (the paper's Algorithm 1: `inSphere`, then `orient3D` on the sorted indices).
5. **Interior / exterior** by flood fill across unconstrained faces from ghost tets, switching label at each PLC facet (needs an even number of
   facets at every segment; otherwise winding numbers, out of the paper's scope).
6. **Steiner points are implicit.** A Steiner point is `t*v1 + (1-t)*v2` with a double `t` in (0, 1), the LNC type. The paper observes that the point
   must be exactly on its segment (else the PLC is deformed and the proofs fail) but that its position along the segment can move without changing
   connectivity, so a rounded `t` is a valid exact point on the segment. Predicates are written with the LNC coordinates substituted: 5 versions of
   `orient3d` and 6 of `inSphere` after row swaps (appendix A gives filter constants for each; they are the paper's and must be re-derived here).
7. **Post-processing**: rounding all LNC points to doubles keeps the mesh valid in 93.22 % of the models; edge and face swaps that decrease the
   maximal AMIPS energy (never across constrained facets) raise that to 99.77 %. The paper gives no dihedral bound and does not optimize quality
   itself; it uses TetGen's refinement on its CDT as an example (Fig. 9), which we cannot do (licence).

Reported numbers (their C++, one core of an AMD EPYC 7452, 4408 valid Thingi10K models): average 4.3 s, 76 % under 1 s, 1.2 % over
60 s, worst 33 min (all 4408; the figure 95.2 % under 10 s belongs to the 4030 models where TetGen and the earlier method also succeed); segment recovery is 74.5 % of the time; Steiner points average 25k (4.9k without the 9 % of models above 50k), worst 10.2 million;
peak memory average 46.5 MB, worst 8.88 GB. Versions with CORE or GMP rationals are thousands of times and more than 10 times slower (first 20 models).
TetGen fails on 378 of 4408 (8.6 %), 720 with its snapping off.

## 4. Predicates and constructions: needed against what the kernel has

| Need (paper) | Kernel today | Gap |
|---|---|---|
| Exact `Orient3d`, `InSphere` on explicit points | `ExactPredicates.Orient3d` / `InSphere` (adaptive, doubles) | none |
| Incremental DT, exact, ties by perturbation | `Delaunay3` (Bowyer-Watson, box of 8 corners, `SymbolicPerturbation` by vertex id via `ExactBisectorSoS.InSphere`) | it stores `Vector3d`: point location, conflict tests and the tie-break must accept implicit points, a core refactor that is a work item of its own, not a table cell. The box corners are extra vertices (exterior) |
| LNC implicit point with `orient3d` x5 and `inSphere` x6 | `tools/PredicateCompiler` generates only `Orient3dLPI` and `Orient3dTPI` (`indirect.spec`: one implicit point, inputs on the integer grid). The segment-segment point (SSI) is a hand-derived point kind, not generated. There is no indirect `inSphere` | predicates with 2 to 5 implicit arguments, which need the scalar `t` (outside the integer-grid input model); wider fixed-width fallbacks; `inSphere` up to degree 10; our own filters and bounds (the paper's constants are a cross-check only). 4 to 6 weeks, tier L |
| Further tests the algorithm needs | none | diametral-sphere and circumradius tests for the split position, acute-vertex classification of segments, side-of-facet classification, point-in-tet and segment-triangle tests with LNC arguments |
| Steiner point bookkeeping | `ExactPoint3` (rational) | a Steiner point is always expressed against the endpoints of the **original** input segment (not nested), so repeated splits keep one parameter `t` per point |
| Constrained, mutable tet mesh: constraint flags, cavity removal and re-fill | `Delaunay3` has cell removal on insert and `UndoLastInsert`, no constraint flags, no external cavity filling | new structure or an extension |
| Segment recovery, face recovery, half-cavity local Delaunay, expansion, gift-wrapping with the three validity conditions | none | new |
| Interior / exterior | winding number exists; flood fill is new | small |
| Rounding to doubles, swap pass | `TetMeshImprover` has flips with exact safety checks on doubles | reuse; constrained faces fixed |
| Constraint-aware refinement and improvement | stage 1 refines a wrap surface it may refine; stage 2 improves it | the paper calls this open research for exact meshes (its section 6.3); see section 7 |

Parallelism: the paper's pipeline is serial. Exact-code rules (CLAUDE.md): no FMA, no `float`, no parallel loops in the new exact files; they go on
`.editorconfig` / `ExactCodeAllowList.cs` and get the hand-mutant review.

## 5. Input: what must hold, and what we do with the rest

- **What the paper needs**: a valid PLC, meaning no intersections beyond shared sub-simplices and no degenerate facets. It excludes intersecting
  models (4408 of the 10 000 remain) and does not repair them. The flood fill needs an even number of facets at every segment (section 3, item 5); closed and manifold input is what the census measures, not what the CDT needs.
  `NotCleanReason == ""` is stricter (bowties, tiny triangles, contacts), so a set defined by it is **not** the paper's 4408 and "the paper's 100 %"
  is not like for like. Step 0 therefore counts both: a PLC-valid test (exact intersection test, degeneracy test) and `NotCleanReason`.
- **Repair is optional, a route for the rest**: only the exact-resolve route of `MeshRobustRepair` (`ExactMeshArrangement` plus `SafeRounding`)
  keeps the result a rounded copy of the input's own arrangement. The solidify and alpha-wrap fallbacks produce the very surface P4(c) is meant to
  replace and are not accepted; a model that needs them is counted as "not repairable exactly". Per model the route and the distance from the
  repaired surface to the input are recorded. `SafeRounding` drifts by up to 1.0e-5 of the diagonal (its `RoundingMaxDisplacement`), and the
  repaired solid is clean for 4439 of 4476 only counting every route; the exact-resolve route with SafeRounding is taken for 2520 models (205 go to solidify; `docs/internal/perf/SAFE_ROUNDING_THINGI10K.md`, self-intersecting models only), and 2520 is the figure that counts here. The census does not run this repair: it is a step 1 measurement. "Exact" then
  means exact with respect to the repaired input; the claim is stated that way everywhere, in the issue too.
- **Open or non-closed input** has no inside; refuse with a status (`InputNotClean`), as `MeshTetrahedralization` already refuses cavities
  (`CavityInput`). An odd number of facets at a segment needs the winding rule and is refused in step 1.
- **Near-degenerate input** (very thin features, segments passing within rounding of vertices) is where Steiner counts explode (the 10 million case,
  segment recovery 86 % of its time). A work cap with a refusal status is a design requirement (CLAUDE.md 20 s rule).

## 6. What "exact surface" means in our output

`TetMesh3` has double coordinates. Three statements, from strongest to weakest:

1. **Exact (rational)**: input vertices bit-identical, Steiner points exactly on their segments as rational LNC points, every input facet an exact
   union of boundary triangles. Held inside the algorithm and in the reference implementation (`ExactPoint3`).
2. **Rounded, certified**: each Steiner point rounded to the nearest double; the output is accepted only if exact predicates on the rounded doubles
   give positive tets, a closed manifold boundary and no boundary self-intersection (`TetMeshQuality.NotValidReason` plus the exact self-intersection test). The
   surface then deviates from the input by about one ulp per Steiner point; the bound is reported, not assumed. The paper measures 93.22 % of models
   surviving rounding and 99.77 % after swaps.
3. **Not representable**: the paper gives a counterexample (a Schönhardt polyhedron inside one cell of the double grid), so some inputs have no valid
   rounded mesh. Status `NotRepresentable`, no silent fallback to the wrap.

Boundary triangles of the output do not map one to one onto input triangles (edge Steiner points split them). A provenance array (output boundary
triangle to input triangle, by construction, not by search) belongs in the output from the start; it closes the 17.1 rank 4 gap for this mode.

## 7. Quality after the CDT, and why the old goal needs a measured answer

- **The CDT is not a quality mesh.** The paper states that Delaunay in 3D admits slivers and that its meshes are not optimized; its own post-process
  only swaps to avoid rounding failures. Shewchuk 2002 bounds edge lengths of the recovered mesh by the local feature size (no segment shorter than
  a quarter of it, theorems 2 and 3), which says nothing about dihedral angles. Delaunay refinement on a CDT bounds radius-edge ratios under
  conditions on the input's small angles (Shewchuk 2000a, cited, not read), not dihedral angles.
- **Hard ceilings that need no mesh.** (1) At an input edge with interior dihedral theta the tets around it share theta, so a conforming mesh has a
  tet with dihedral <= theta (spike note 3.1). (2) A **cap** triangle (one angle near 180 degrees) puts a long edge next to a vertex almost on it; a
  tet on a cap face is flat unless the cap is split by a Steiner point on its long edge, and an LNC edge point can do that without any point inside
  the facet. (3) A thin part whose surface triangles are far larger than the thickness forces thin tets between them. **Needle** triangles (a small
  angle) alone do not force a small dihedral (spike note 3.1).
- **Frozen surface, correctly stated.** A tet whose four vertices are boundary vertices can still be removed by a flip or by interior points; what
  stays is the boundary faces themselves. So "an interior-only pass cannot change them" is false; "the boundary triangles are the input's" is true,
  and the improver must treat constrained faces and edges as fixed (a flip or contraction that removes one is refused).
- **Facet Steiner points.** Shewchuk 2002 section 8 shows vertex insertion into and deletion from a CDT, so a point inside a facet is allowed by
  theory; the paper of Diazzi et al. does not implement it (its section 6.3). It needs an implicit point on a triangle (three rational weights) and
  its predicates, one more generator extension. Edge points (LNC) are enough for caps; facet points matter for thin parts and for size jumps.
- **Reuse**: stage 1 (Delaunay refinement with `RefinementSupport`) and stage 2 (`TetMeshImprover`) work on doubles with exact safety checks. They
  need constraint awareness (above) and a decision whether the improver may split a constrained edge by an LNC point (arm B2 of the spike).
- **Prior art on a proven floor.** For a conforming mesh no practical method is known; Mitchell and Vavasis (2000, named by the review, not read)
  bound the aspect ratio, with a bound that depends on the input's smallest angles (not verified, paper not read), with boundary Steiner points and constants far from usable. The 5 degree threshold
  of the brief is a fair target for an empirical claim, not a proven one.
- **Prediction, recorded before any run (revised)**: on raw Thingi10K input, the share of meshes below 5 degrees is dominated by input
  triangulations with a small input dihedral or cap faces. For meshes without those, arm B2 reaches 5 degrees on most. I have no number; the
  spike reports the rates and I do not claim the prediction holds.

## 8. Cost against today's mesher

| | Today (`MeshTetrahedralization`, default alpha / 20) | CDT (paper, C++) | CDT here (estimate) |
|---|---|---|---|
| Time, median / tail | 0.66 s median, 12.6 s max on the 40-mesh subset (17.1) | 76 % under 1 s, average 4.3 s, 95.2 % under 10 s on the 4030 models where TetGen and the earlier method also succeed, 1.2 % over 60 s, worst 33 min | median about 1 to 3 s if the C# port is 1.5 to 3 times the C++ (an assumption); the tail needs a work cap |
| Output size | median 6k tets (procedural), about 20k on 38781 and 282598 | Steiner points: average 25k, worst 10M, before any refinement | more than today on most meshes; refinement adds |
| Surface | wrap, 0.031 diagonal median input-to-boundary | the input, exact | the input, certified after rounding (section 6) |
| Dihedral | >= 10 degrees on 489 of 491 | unbounded | measured (section 9) |
| Effort | built | n/a | **5 to 7 months of one developer, tier L** (judgement of the cross-check, accepted; TET_MESHING.md 17.3's 3 to 4 months fits the bare CDT). Parts: LNC predicates and bounds 4 to 6 weeks, `Delaunay3` implicit-point refactor (not in the earlier estimate), mutable CDT structure and segment recovery 3 to 4 weeks, face recovery and gift-wrapping 4 to 5 weeks, flood fill, rounding, provenance 2 weeks, constraint-aware refinement and improver 6 weeks or more (most underestimated), reviews and mutants on top |

The 3x time rule of the brief is plausible for the median and fails the tail unless a cap is built in; the median ratio is a step 2 measurement.
**Step 1 runtime (upper bound before any run, CLAUDE.md):** the paper's rational versions are more than 10 times slower than the indirect one and a
C# `BigInteger` implementation is likely several times slower again; a judgement of 100 to 400 s per model, so a full 4.4k set would take hundreds of
core-hours. Step 1 therefore runs on a stratified sample under a declared budget (section 9), and the work cap cuts exactly the hard tail, so the
capped share is reported and counted in every rate.

## 9. Staged plan with stop rules (pre-registered on #2736)

**Step 0, no library change (census, runner; `benchmarks/TetCdtCensus`, workflow `.github/workflows/tet-cdt-census.yml`, owner approval 2026-12-13)** on the Thingi10K models (the 500-mesh tet sample, the 40-mesh subset and the canary 112544): counts; the exact PLC-valid test and `NotCleanReason`; for the PLC-valid
set (the exact-resolve-repaired set, route and drift recorded, is measured in step 1, not here: the census runs no repair): smallest input dihedral, smallest triangle angle, **number of cap faces**
(an angle >= 170 degrees), a **thin-feature ratio** (per triangle: its longest edge over the inward hit distance of one ray from the centroid), and with `Delaunay3`
on the input vertices the number of segments and facets missing from the DT. Canaries below.

**Step 1, reference CDT in `benchmarks/` (rational `ExactPoint3`, slow)**: segment recovery, face recovery, gift-wrapping fallback, flood fill,
and the existing improver in two arms: **B1** constrained edges and faces fixed, no Steiner points; **B2** constrained edges may be split by exact
points on their segment. Runs on a stratified sample (by input class and triangle count) of about 200 models, per-model cap 600 s, declared budget
40 core-hours; capped models stay in every denominator and are reported separately. Gates and rules, fixed now:
- **Completion**: at least 90 % of the sample finishes within the cap; otherwise report and stop for the owner (the rational version is then too slow
  to be a reference).
- **Invalid result** (not valid, not conforming, or a facet not an exact union of boundary triangles) on a finished mesh: a defect to diagnose first.
- **Dihedral rule**, decided on the set D = meshes with input minimum dihedral >= 5 degrees **and** no cap face: stop the "CDT plus improver" route
  if fewer than 95 % of D reach a worst dihedral >= 5 degrees in arm B1 **and** in arm B2. The unconditional rate, the rate by cap / thin /
  dihedral stratum, and the exclusions are reported. "Mostly explained" means at least 80 % of all failing meshes lie in a cap, thin or
  small-dihedral stratum.
- **Controls (the run is invalid without them)**: C1 the same improver with the boundary frozen on today's wrap mesh of the same models (reproduces
  the >= 10 degree result, shows the improver can reach it when the boundary is good); C2 the same CDT pipeline on an isotropically remeshed surface
  of the same models (does the failure come from the input triangulation?).
- **Reference comparison (needs the owner's licence decision)**: the authors' CDT tool or TetGen as a **binary black box on runners** (no source read),
  on a 100-model subset: Steiner counts and times. If our Steiner count median differs from the black box by more than 2x, find the cause before any
  further step (implementation or corpus); not itself a kill.
- **Rounding survival** is reported against the paper's 93.22 % and 99.77 %; no gate.
- A kill counts only when the probe matches the paper's behaviour on the canaries, a profile shows where time and Steiner points go, and a
  procedural known-result case shows the probe sees it; otherwise "stopped, cause not understood".

**Canaries and known-result cases**: (1) the unit cube with each of the 64 diagonal patterns of its faces: the expected result (a CDT of the 8
vertices exists without Steiner points, or not) comes from a brute-force enumeration of all tetrahedralizations of the 8 vertices, computed by an
independent test oracle before the run; (2) the Schönhardt prism: at least one missing constraint or Steiner point and a valid CDT of the augmented
PLC (the exact count depends on the tie-break and is not asserted); (3) segment recovery property check on small constructed inputs: the original
segment equals the union of sub-segments (exact collinearity), each sub-segment is an edge of the final DT and strongly Delaunay; (4) the paper's
Thingi10K model 112544 (its Fig. 13, where TetGen fails): must give a valid CDT within the cap. Every run logs the checked-out ref and commit.

**Step 2, the fast implementation (only after the owner's go and a second cross-check)**: LNC predicates through the `PredicateCompiler`, the
`Delaunay3` refactor, structure and recovery in `mesh_ops`, constraint-aware stages 1 and 2, provenance, a new opt-in `MeshTetrahedralization`
boundary mode with statuses `InputNotClean` and `NotRepresentable`. Gate before code: Si and Gärtner 2005 and 2011 read. Time rule: median <= 3
times today's on the same mesh and runner; any model above 20 s gets one tracking issue with a work-cap status, never a silent refusal.

**Real data**: Thingi10K via the existing runner workflow pattern, never downloaded in the cloud; a new workflow or workflow input is an owner
decision. A blind counter-review of every kill sees only the data.

## 10. Weakest points and untested assumptions

1. All performance numbers are the paper's (v1, C++, their machine); the C# factor of 1.5 to 3, and the 100 to 400 s of the rational reference, are guesses.
2. The paper's 100 % is on 4408 models selected by the PLC conditions; our PLC-valid set and our repaired set are different sets and may behave
   differently (more thin features, repaired sliver geometry).
3. Si's split positions and the termination proof are known to me only through the paper's description and Shewchuk 2002's variant (midpoint
   bisection and sphere-clipped ends with radii that have slack); "any rounded `t` is exact and terminates" is the paper's claim about exactness,
   and I have not checked it against the termination argument. Si and Gärtner are unread.
4. The dihedral prediction (section 7) is reasoning, not a measurement on an exact surface; the cap and thin-feature strata are my definitions.
5. The paper's rounding survival is measured without our improver; ours may do better or worse.
6. The effort figure is a judgement; the constraint-aware refinement is the part with the least basis.
7. Whether callers need the exact surface enough to carry 5 to 7 months is the owner's call; steps 0 and 1 give the evidence before that spend.

## 11. Prior art

TetGen (Si 2015; AGPL, not read) does 3D CDT with Steiner points and fails on 8.6 % of Thingi10K; the CDT of Diazzi et al. 2023 is the robust version
(paper read); Shewchuk 2002 gives the protection and recovery theory it builds on (paper read). fTetWild and TetWild give up exactness for an
envelope (our wrap pipeline is closer to this idea, with a 4 times lower tet count in the 2026-11 comparison); CGAL `Mesh_3` uses protecting balls
and restricted Delaunay (GPL, not read); isosurface stuffing gives a proven dihedral floor on an approximate boundary (the 2026-11 spike, option A).
For an exactly conforming mesh no practical method proves a dihedral floor; Mitchell and Vavasis prove an aspect-ratio bound with impractical constants.
