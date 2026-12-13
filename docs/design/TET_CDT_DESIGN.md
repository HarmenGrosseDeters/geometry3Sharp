# Tet P4(c): an input-conforming constrained Delaunay tetrahedralization (design study, 2026-12-13)

**Status:** design study for the owner and an Opus cross-check; no library code, no runs. Research track 1, redirected by the owner on
2026-12-13 ("the tet function is used, so continue"). It is the stage 0 study that [plans/tet-p4c-input-conforming-cdt.md](../plans/tet-p4c-input-conforming-cdt.md)
option B asked for; P4(c) itself stays parked until the owner's go on the pre-registered spike (section 9). Pre-registration:
issue [#2736](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2736) (supersedes the interior-probe pre-registration of #2734).

## 1. Result in short

1. **What the study is for.** Today `MeshTetrahedralization` fills the alpha wrap, an offset surface about diagonal / 600 from the input, and
   reaches >= 10 degrees on 489 of 491 successful Thingi10K meshes ([TET_MESHING.md](TET_MESHING.md) 17.21). Its gap is the surface: not the input
   (median input-to-boundary 0.031 of the diagonal at the default alpha, 17.1 rank 1). An exact CDT gives a mesh whose boundary is the input surface.
2. **The algorithm exists and is robust on valid input.** Diazzi, Panozzo, Vaxman, Attene (2023) compute the CDT of a piecewise-linear complex
   with 100 % success on the 4408 valid Thingi10K models, using indirect predicates for Steiner points on input segments. Its limits:
   it bounds no dihedral angle, it adds many Steiner points (average 25k, worst 10 million), and 1.2 % of models take over 60 s.
3. **Our kernel has most of the machinery and lacks one piece.** `Delaunay3` (exact Bowyer-Watson with a symbolic-perturbation mode), exact
   `Orient3d` / `InSphere` on doubles, `ExactPoint3` (rational), `ExactMeshArrangement` / `MeshRobustRepair` for intersection-free input, and the
   `PredicateCompiler` for indirect predicates exist. Missing: the "linear combination" point type (LNC) with its 5 + 6 predicate variants, a
   constrained mutable tet structure, segment and face recovery, gift-wrapping fallback, and constraint-aware refinement. Section 4.
4. **The quality goal does not carry over for free.** After recovery every tet uses input vertices or edge Steiner points, so the boundary layer is the
   input mesh's own triangulation. A surface edge forces one tet angle to be <= the input dihedral there, and a sliver input triangle forces thin tets
   unless points are added inside facets (which the paper does not support). I predict that the brief's rule (worst dihedral >= 5 degrees on 95 % of
   meshes) is **not** met by CDT plus a frozen-boundary improver on raw Thingi10K input; the spike measures it and splits the result by the input's own
   minimum dihedral (section 7, 9).
5. **Recommendation: staged, with a rational-number reference implementation first** (section 9). Step 0 is a census with existing code (cheap), step 1
   a slow exact reference in a benchmark project that answers Steiner counts, failure modes and the dihedral question on real data, step 2 (the
   fast indirect-predicate implementation, about 3 to 4 months, tier L) only after the owner sees the step 1 numbers.

## 2. What was read

- **Read in full:** L. Diazzi, D. Panozzo, A. Vaxman, M. Attene, *Constrained Delaunay Tetrahedrization: A Robust and Practical Approach*,
  arXiv:2309.09805v1 (18 Sep 2023), all 15 pages including appendix A (floating point filters) and appendix B (tetrahedron validity for
  gift-wrapping). Read from the PDF text; the figures were not inspected, so numbers below come from text and captions only. The published TOG
  version may differ from v1.
- **Read earlier in this repo (not re-read in full):** the 2026-11 dihedral-floor spike and the 2026-12-12 exact-quality note under `docs/research/`,
  [TET_MESHING.md](TET_MESHING.md) sections 12, 16, 17.1, 17.21, [INDIRECT_PREDICATES.md](INDIRECT_PREDICATES.md) sections 1 to 4.
- **Not read, so only known through the paper's description:** Si and Gärtner 2005 and 2011 (segment and face recovery, Steiner positions), Shewchuk
  2000b (sweep / gift-wrapping), 2002 and 2003 (CDT existence, recovery by flips), Attene 2020 (indirect predicates), Edelsbrunner and Mücke 1990
  (simulation of simplicity). They must be read before any code (section 9, step 2 gate).
- **Never opened:** the reference code of the paper (licence not checked, listed GPL / LGPL in the plan), TetGen (AGPL), CGAL (GPL).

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

Reported numbers (their C++, one core of an AMD EPYC 7452, 4408 valid Thingi10K models): average 4.3 s, 76 % under 1 s, 95.2 % under 10 s, 1.2 % over
60 s, worst 33 min; segment recovery is 74.5 % of the time; Steiner points average 25k (4.9k without the 9 % of models above 50k), worst 10.2 million;
peak memory average 46.5 MB, worst 8.88 GB. Versions with CORE or GMP rationals are thousands of times and more than 10 times slower (first 20 models).
TetGen fails on 378 of 4408 (8.6 %), 720 with its snapping off.

## 4. Predicates and constructions: needed against what the kernel has

| Need (paper) | Kernel today | Gap |
|---|---|---|
| Exact `Orient3d`, `InSphere` on explicit points | `ExactPredicates.Orient3d` / `InSphere` (adaptive, doubles) | none |
| Incremental DT with exact predicates, ties by perturbation | `Delaunay3` (Bowyer-Watson, box of 8 corners, `SymbolicPerturbation` by vertex id via `ExactBisectorSoS.InSphere`) | the box corners are extra vertices (fine as exterior); the paper's tie rule differs from ours, only consistency within one run matters |
| LNC implicit point, `orient3d` x5, `inSphere` x6 | none; `PredicateCompiler` generates LPI / TPI / SSI predicates ([INDIRECT_PREDICATES.md](INDIRECT_PREDICATES.md)) | new construction type in the generator, filters and exact fallback derived by our tool, bounds review (tier L); the paper's constants are only a cross-check |
| Exact rational point | `ExactPoint3` (BigInteger, homogeneous) | usable as the slow reference of step 1 |
| Constrained, mutable tet mesh: constraint flags on edges and faces, cavity removal and re-fill | `Delaunay3` has cell removal on insert and `UndoLastInsert`, no constraint flags, no external cavity filling | new structure or a `Delaunay3` extension |
| Segment recovery with Si's split positions | none | new; the split positions need Si 2005 (not read) |
| Face recovery, half-cavity local Delaunay, expansion | none | new |
| Gift-wrapping with the three validity conditions, point-in-tet, segment-triangle by `orient3d` | the sub-tests are orient3d only (paper algorithms 3 and 4); the LNC variants are the gap | new |
| Interior / exterior | winding number exists (`MeshWinding*`, fast and exact); flood fill is new | small |
| Rounding to doubles, swap pass | `TetMeshImprover` has flips with exact safety checks on doubles | reuse for the swap; its edge-swap rules must treat constrained faces as fixed |
| Input made intersection-free | `ExactMeshArrangement`, `SafeRounding`, `MeshRobustRepair.NotCleanReason` | see section 5 |
| Constraint-aware refinement (facet encroachment, circumcentres) | stage 1 `Delaunay3.RefinementSupport` refines a wrap surface it may refine | constraints and facet Steiner points (another implicit type, section 7) |

Parallelism: the paper's pipeline is serial. Exact-code rules (CLAUDE.md): no FMA, no `float`, no parallel loops in the new exact files; they go on
`.editorconfig` / `ExactCodeAllowList.cs` and get the hand-mutant review.

## 5. Input: what must hold, and what we do with the rest

- **PLC validity**: no self-intersections beyond shared sub-simplices, no degenerate (zero-area) facets, no duplicate vertices. The paper's dataset is
  the 4408 models that satisfy this, out of the 10 000 Thingi10K meshes; **its 100 % is on that subset**, not on the corpus.
- **Our route for the rest**: repair first. `MeshRobustRepair` (with `ExactMeshArrangement` and `SafeRounding`) makes the input clean on 4446 of 4476
  Thingi10K models (repair-fidelity run, 2026-12-12), at the cost that the surface the CDT conforms to is the **repaired** one (documented tiny
  volume change, about 1e-9 for SafeRounding, and the fidelity notes of #2609). So "exact" always means exact with respect to the repaired,
  `NotCleanReason == ""` mesh; the status of the repair stays visible.
- **Open or non-closed input** has no inside; refuse with a status (`InputNotClean`), as `MeshTetrahedralization` already refuses cavities
  (`CavityInput`). Non-manifold edges with an even number of facets are fine for the flood fill; odd ones need the winding rule and are refused in
  step 1.
- **Near-degenerate input** (very thin features, segments passing within rounding of vertices) is where Steiner counts explode (the 10 million case,
  segment recovery 86 % of its time). A work cap with a refusal status is a design requirement, not an option (CLAUDE.md 20 s rule).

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
  only swaps to avoid rounding failures. Termination of Delaunay refinement on a CDT is shown by Shewchuk 2000a / 2002 under conditions (acute
  input angles break it; the 2026 chamfering paper in [TET_DIHEDRAL_FLOOR_SPIKE_2026-11.md](../research/TET_DIHEDRAL_FLOOR_SPIKE_2026-11.md) is about
  that) and bounds radius-edge ratios, not dihedral angles.
- **A hard upper bound that needs no mesh**: at an input edge with interior dihedral theta the tets around it share theta, so the worst dihedral of
  any conforming mesh is <= theta (spike note 3.1). The census of the input's smallest dihedral is therefore the first measurement.
- **Why the boundary layer is the problem here**: today's bad tets are boundary needles at the wrap (TET_MESHING.md 16.1: 0 of 361 interior). On an
  exact surface the boundary triangles are the input's, with arbitrary shapes and size jumps. Freezing the surface and improving only the interior
  (flips, interior splits, smoothing) cannot change a tet whose four vertices are all boundary vertices. Refining toward quality therefore needs
  either interior Steiner points (circumcentre insertion, which our stage 1 already does) or Steiner points on facets, which keep the surface exact as a
  point set but need an implicit "point on a triangle" type (three rational weights) beyond the paper (its section 6.3 names this as a limitation).
- **Our reuse**: stage 1 (Delaunay refinement with `RefinementSupport`) and stage 2 (`TetMeshImprover`: flips, edge splits, contractions, smoothing,
  compound rescue) work on doubles with exact safety checks. They need two changes: constrained faces and edges are fixed (a flip or contraction that
  would remove one is refused), and boundary vertices are frozen except Steiner points that slide along their own segment, if at all.
- **Prediction, recorded before any run**: raw CDT plus the frozen-boundary improver leaves a tet below 5 degrees on a visible share of real meshes,
  and most of those have an input dihedral or sliver input triangles that explain it. Whether the share is above the 5 % of the brief's rule is open;
  I have no number. The spike reports the pass rate overall and conditional on the input's minimum dihedral being >= 5 degrees.

## 8. Cost against today's mesher

| | Today (`MeshTetrahedralization`, default alpha / 20) | CDT (paper, C++) | CDT here (estimate) |
|---|---|---|---|
| Time, median / tail | 0.66 s median, 12.6 s max on the 40-mesh subset (17.1) | 76 % under 1 s, average 4.3 s, 1.2 % over 60 s, worst 33 min | median about 1 to 3 s if the C# port is 1.5 to 3 times the C++ (an assumption, no measurement); the tail needs a work cap |
| Tets | median 6k (procedural inputs), about 20k on the two hard Thingi meshes 38781 and 282598 | one Steiner count per model: average 25k, worst 10M, before any refinement | more than today on most meshes; the refinement adds to it |
| Surface | wrap, 0.031 diagonal median input-to-boundary | the input, exact | the input, certified after rounding (section 6) |
| Dihedral | >= 10 degrees on 489 of 491 | unbounded | measured (section 9) |
| Effort | built | n/a | 3 to 4 months, tier L (estimate of TET_MESHING.md 17.3, kept): LNC predicates and bounds 2 to 3 weeks, mutable CDT structure and segment recovery 3 to 4, face recovery and gift-wrapping 4 to 5, flood fill, rounding, provenance 2, constraint-aware refinement and improver 4 or more, reviews and mutants on top |

The 3x time rule of the brief is plausible for the median and fails the tail unless a cap is built in; the median ratio is a step 2 measurement, because
the rational reference of step 1 cannot meet it by design.

## 9. Staged plan with stop rules (pre-registered on #2736)

**Step 0, no library change (census, runner)**: on the PLC-clean Thingi10K models (after the existing repair, plus the 4408 already-valid subset
identified by `NotCleanReason == ""` on the raw input): input vertex / segment / facet counts, smallest input dihedral and smallest triangle angle,
and with `Delaunay3` on the input vertices the number of segments and facets missing from the DT. This predicts the Steiner work and the dihedral
ceiling. Canary: unit cube (known counts), Schönhardt prism (must report at least one missing constraint; known to need a Steiner point).

**Step 1, reference CDT in `benchmarks/` (rational `ExactPoint3`, slow)**: segment recovery, face recovery, gift-wrapping fallback, flood fill, on the
step 0 set under a work cap. Answers: Steiner counts against the paper's, failure modes (including cavity expansion failures, 2 of 4408 in the paper),
exactness (section 6, statement 1 verified by exact tests), rounding survival (statement 2), and the dihedral question with the existing improver
(constrained faces fixed). No time claim. Kill and gate rules, fixed now:
- **Invalid result** (not valid or not conforming by the exact tests) on any mesh that completes: not a kill, a defect to diagnose first.
- **Dihedral**: stop the "CDT plus improver" route if fewer than 95 % of the meshes whose input's smallest dihedral is >= 5 degrees reach a worst
  dihedral >= 5 degrees. The unconditional rate is reported next to it. Meshes where the input dihedral is below 5 degrees are excluded from the
  decision and counted, since no conforming mesh can pass there (section 7).
- **Steiner work**: if the median Steiner count per model is more than 3 times the paper's reported average without its tail (4.9k) on a comparable
  subset, find the cause (implementation or corpus) before any further step; it is not itself a kill.
- A kill counts only when the probe matches the paper's behaviour on the canaries, a profile shows where time and Steiner points go, and a
  procedural case with a known result (Schönhardt prism: one Steiner point; an edge with an encroaching vertex: one split) shows the probe sees it;
  otherwise it is reported as "stopped, cause not understood".

**Step 2, the fast implementation (only after the owner's go and the Opus cross-check)**: LNC predicates through the `PredicateCompiler`, the structure
and recovery in `mesh_ops`, constraint-aware stages 1 and 2, provenance, new `MeshTetrahedralization` boundary mode (opt-in, `InputNotClean` /
`NotRepresentable` statuses). Gate before code: the unread papers of section 2. Time rule: median <= 3 times today's on the same mesh and runner, any
model above 20 s gets an issue and a work-cap status, never a silent refusal.

**Real data and checks**: Thingi10K via the existing runner workflows (never downloaded in the cloud); a workflow or workflow input is an owner
decision. Every run logs the checked-out ref and commit; canaries must match or the run is invalid; a blind counter-review of every kill sees only
the data. Procedural meshes only for the canary and known-result cases.

## 10. Weakest points and untested assumptions

1. All performance numbers are the paper's (v1, C++, their machine); the C# factor of 1.5 to 3 is a guess.
2. The 100 % success is on the 44 % of Thingi10K that already satisfies the PLC conditions; our repair-first route changes the surface, and the
   repaired set may behave differently (more thin features).
3. Si's split positions and the proof of termination are known to me only through the paper's description; "any rounded `t` is exact" is the paper's
   claim about exactness, and I have not checked that it also preserves the termination argument.
4. The dihedral prediction (section 7) is reasoning from the old diagnosis (boundary needles on the wrap), not a measurement on an exact surface.
5. The paper's rounding survival (93.22 % / 99.77 %) is measured on its own CDTs without our improver; ours may do better or worse.
6. Whether callers need the exact surface enough to carry 3 to 4 months is the owner's call; the plan is built so that step 0 and 1 give the
   evidence before that spend.

## 11. Prior art

TetGen (Si 2015; AGPL, not read) does 3D CDT with Steiner points and fails on 8.6 % of Thingi10K; the CDT of Diazzi et al. 2023 is the robust version
(paper read); fTetWild and TetWild give up exactness for an envelope (our wrap pipeline is closer to this idea, with a 4 times lower tet count in
the 2026-11 comparison); CGAL `Mesh_3` uses protecting balls and restricted Delaunay (GPL, not read); isosurface stuffing gives a proven dihedral
floor on an approximate boundary (the 2026-11 spike, option A). No published method proves a dihedral floor for an exactly conforming mesh.
