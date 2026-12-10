# Cross-disciplinary brainstorms, second set: two briefs (2026-12-10)

Same format as [CROSSDISC_BRIEFS.md](CROSSDISC_BRIEFS.md). Each brief is self-contained and meant for one session (Fable, or Opus at high effort; GX on a model family other than the author's).

Brief 4 (quad remesher) is written from the first corpus run (#2535) and the failure diagnosis of 2026-12-10. The diagnostic run that separates the causes is planned for 2026-12-11. Run the brief after that run is in, and paste its numbers into the "Measured" section first. Brief 5 (snap rounding) can run now.

These rules apply to both:
- **Mode.** Read-only: no push, no PR, no comment on GitHub. Return the result as text.
- **Language.** English.
- **Licences.** Papers and textbooks are fine. Do not use code or documentation of GPL libraries (CGAL, libQEx, QuadWild, CoMISo, libigl copyleft parts), Triangle or Triangle.NET. Permissive code (Instant Meshes BSD-3, QuadriFlow BSD/MIT) may be named as prior art but nothing is ported from this session.
- **Privacy.** Do not name or describe the owner's private CAD cases. Do not include local paths in the result. Public corpus ids (Thingi10K) may be named.
- **Honesty.** Cite only sources you are sure of, with authors, year and venue; mark a citation "from memory" when you cannot verify it. Mark every analogy as "transferable", "partly transferable" or "not transferable", with the reason. An honest "nothing transferable" is a valid result. Do not claim a guarantee that you have not argued.
- **Do not repeat what is closed.** Each brief lists what the repository already measured or ruled out. A proposal that only re-opens one of these must say what is new.
- **Hard constraints of the library.** Any proposal must respect them:
  - **Exact decisions** where a topology decision is made (orientation, intersection, inside/outside): exact or certified predicates on IEEE doubles, no tolerance in the topology.
  - **Determinism.** The same input gives a bit-identical output: serial equals parallel, independent of thread count; input-order independence where the API promises it.
  - **Scale invariance.** A uniform scaling by 2^k gives a bit-identical scaled result.
  - **Bounded effort and honest status.** A deterministic work budget. When it is hit, or a check fails, the result says it is not clean. It never reports success for a result that fails its closure check.
  - **Provability.** Prefer methods with a correctness argument. A heuristic is acceptable only if its failure is detected and reported.
  - **Tests are procedural.** No mesh files are committed. A proposal names the procedural family that tests it.
- **Output.** Return these sections:
  1. A restatement of the problem in your own words.
  2. A table of analogies and prior art (the fields named in the brief and others). For each: the field, the concept, the source, how it maps, and its transferability with the reason.
  3. Your top 1-3 proposals in detail: the mechanism, why it fits the constraints, an upper bound or complexity, risks, the first measurement or prototype, and the **kill criterion** (the result that makes us stop).
  4. A ranking against the "good answer" criteria of the brief, with one sentence per rejected route.
  5. Open questions.

---

## Brief 4: A quad remesher that closes on real, high-genus input

**Context.** `QuadRemesher` turns a closed, manifold triangle mesh into a quad-dominant mesh (option `PureQuads`: pure quads). The pipeline (design: `docs/design/QUAD_REMESHING.md`):
1. isotropic remeshing of the input (`Remesher`);
2. a 4-RoSy cross field (Knöppel, Crane, Pinkall, Schröder 2013: smallest eigenvector of a Hermitian connection Laplacian, `SparseCholesky`);
3. a position field (Jakob, Tarini, Panozzo, Sorkine-Hornung 2015: local Gauss-Seidel smoothing of lattice positions, multiresolution);
4. face extraction from the integer offsets of the position field (`Extract`, `BuildFaces`), with repairs: tie flips, link repair, and a hole fill (`QuadHoleFill`, #2382, closes a hole of up to 48 sides with a quad cap if it is a valid disk);
5. optional stage 3B (`PureQuads`): QuadriFlow-style (Huang et al. 2018) min-cost flow over the integer offsets, a local SAT repair, and extraction, with an exact check that the integer map has no inverted triangle (`det(D0, D1)` as `int`).

The status is `Success` only if the result is closed and manifold as polygons and as triangles (#2338 R1, #2353). Otherwise the status is `NoFaces` and the result is open.

**Measured (first corpus run, #2535, run 48635582098).** 850 closed, clean, single-component Thingi10K models, stratified by size (under 2k to over 100k triangles), default options, `TargetEdgeLength` 0.08 / 0.04 / 0.02 of the bounding-box diagonal.
- **Success (closed manifold, the input's Euler characteristic):** 11.4 % / 14.0 % / 18.1 %. Any of the three sizes: 25.8 %. No exceptions and no wrong successes; every success matches the input's Euler characteristic.
- **By genus at 0.04:** genus 0: 25 %; genus 1: 15 %; genus 2: 5 %; genus 3-9: 0 %; genus 10 and up: 0 %. Zero successes for genus 3 and above (245 models). At 0.02 genus 3-9 reaches 10 %. Triangle count and target-edge to input-edge ratio show no clear trend.
- **A finer target is not monotone better:** 34 models succeed at 0.08 but not at 0.04. Finer targets drop more faces in absolute number (median boundary vertices of the open result: 36 / 82 / 163).
- **Quality of the successes (median):** quad share 72 / 84 / 90 %, irregular vertices per vertex 27 / 17 / 10 %, corner deviation p95 29 / 23 / 18 degrees. The procedural gates are quads at least 95 % and corner p95 at most 15 degrees, so even the successes are below them on real parts.
- **Diagnosis of the 723 failing results at 0.04 (plus 8 with no face):**
  - not near misses: the median failing result has 6-10 separate holes, 360 have 8 or more; 323 have 6 or more disconnected patches; only 115 are one connected patch. Genus 0 fails by tearing as well;
  - hole filling is capped: after capping every hole with a disk, only 64 of 723 (9 %) have the input's topology, so a perfect hole fill lifts 14 % to about 21.5 %;
  - why the existing fill gives up: holes of 3-6 sides whose cap faces away from the surface (a fold of the field; 199 models, 1 with correct topology); a large hole that no chord splits (291 models, 36 correct); a hole above 48 sides (130 models, 11 correct);
  - failing results of genus 2 and above: only 4 of 304 have the input's topology.
- **Time:** median 1.6-2.8 s, p90 3.6-5.2 s; three runs over 20 s, all on 0.6-0.94M triangle inputs.
- **Model 35269** (40,246 triangles, genus about 6) is typical: 9 dropped faces and 64 boundary vertices at 0.04.
- **Stage 3B on procedural shapes (54 gate runs, `benchmarks/QuadFlow3BGate`):** 25 clean, 29 fallbacks, 0 undetected bad. Raising the SAT budget by 10x or 100x saves 0 of 26 budget fallbacks: the failures are structural, not budget-limited. Nearly all persistent folds can be un-inverted locally by undoing one flow correction, and folds are spread over the surface, not at seams. With integer jumps freed on the frozen edges (`docs/research/QUAD_INTEGER_JUMPS_2026-11.md`) 52 of 54 gate runs are clean. A sheaf-Laplacian solve predicts whether a run fails (AUC 0.92-0.97) but not where. Clause learning in the local repair was stopped (3 of 29 fallbacks fixed).
- **Open measurements (the diagnostic run of 2026-12-11 and a `PureQuads` corpus run at 0.04 and 0.02):** where the tearing starts (field, position field, or extraction), how many failures are thin features below the target edge length, and the `PureQuads` closed rate on the same 850 models. Paste these numbers in before running the brief.

**Not measured.** Open and multi-component inputs, `PreserveCreases`, `SizeAdaptation` (all off in the run), non-clean models, quality of the field itself (singularity count against the Poincare-Hopf sum 2 - 2g).

**Hypotheses on the table (none tested).**
- H1: the position field is not a locally embedded planar graph (M1 missing links, M2 folded faces in `QUAD_EXTRACTION_GUARANTEE.md`), and real input makes this common: Instant-Meshes-style extraction is heuristic and known to leave holes.
- H2: the target edge length is larger than local feature size on many parts (thin walls, small handles, ribs), so the lattice cannot resolve the feature and the extraction tears there. This would explain the genus effect without a topology argument, and the non-monotone behaviour in the target size.
- H3: the cross field has the wrong singularity structure on high-genus input (too many or wrong-index singularities, or field alignment that conflicts with the handle loops), so no valid integer map exists for the lattice that was chosen.
- H4: the input isotropic remesh (stage 1) already damages thin features.

**What is closed (do not repeat).**
- Local fixes only: hole fill is capped at about +7.5 points (21.5 % in total) even if perfect, because 91 % of failures are torn results.
- Raising the 3B budget; pairing triangles (Blossom-Quad) as the remesher (quality: 26 degrees off 90 at p50, `QUAD_REMESHING.md` section 2); porting MIQ, QEx, QuadWild or Lyon et al. as they stand (XL, GPL or ILP solvers; paper-only reimplementation is allowed but costs).
- Sheaf obstruction as a localizer (`QUAD_SHEAF_OBSTRUCTION_2026-11.md`), clause learning (`QUAD_3B_CLAUSE_LEARNING_2026-11.md`).

**The question.** Which route gives a *robust* closed quad mesh (closed manifold, the input's genus, honest status) on real high-genus input, with a quality that is useful (quads at least 80 %, irregular vertices below about 15 %), and in what order should the library build it? Candidate routes to rank, each with its upper bound on the 850-model corpus and its cost:
1. **Valid integer-grid map plus exact extraction.** Make the map valid by construction (stage 3B as the primary path, integer-jump freedom, a quantization of a T-mesh as in Campen, Bommes, Kobbelt 2015), then extract with exact predicates in the parameter domain (QEx, Ebke et al. 2013, from the paper only). Question: where does 3B fail on real genus >= 2 input, and does extraction from a map with a few remaining folds (QEx tolerates small flips) close what 3B cannot?
2. **Local re-extraction of lost regions** in the lattice chart (the #2399 idea): upper bound 64 models (+7.5 points).
3. **Layout first** (patches from a coarse quad layout, QuadWild-style with a min-cost-flow or ILP-free quantization instead of an ILP), so every patch is a disk with a known boundary and cannot tear.
4. **Topology-aware setup.** Handle and tunnel loops (Dey, Li, Wang), a cut graph, or a coarse base mesh (a quad-dominant guarantee from a coarse closed quad mesh refined by subdivision and projection: Catmull-Clark of any closed polygon mesh is a closed pure-quad mesh of the same genus). Question: can a closed coarse polygon mesh of the right genus be built robustly first, and then be refined toward the target size? (Prior art: Tarini et al. polycubes, Livesu et al.; from memory.)
5. **A guaranteed-closed fallback ladder.** If the field route tears, fall back to a route that cannot tear (the triangle mesh paired into quads with Catmull-Clark closure, or a coarser target), reporting the lower quality honestly, so the status is a quality tier and not a failure.

**Where to look (suggestions, not limits):**
- Mathematics: Poincare-Hopf and index theory for 4-RoSy fields on genus g; Hodge decomposition and Morse-Smale complexes (Dong et al. 2006, spectral quadrangulation); the theory of branched covers and holonomy for seamless parametrizations; discrete conformal maps (circle patterns); combinatorial maps and Euler-characteristic bookkeeping.
- Physics and materials science: nematic liquid crystals and defects on surfaces (disclination charges on a torus and on higher-genus surfaces, Vitelli and Nelson; from memory), dislocations and grain boundaries in crystals (a quad mesh as a lattice with defects), phase-field and Ginzburg-Landau models of orientation fields.
- Geometry processing in the community: QuadriFlow, Instant Meshes, QEx, integer-grid maps, T-mesh quantization, frame fields (Panozzo et al. 2014), robust parametrization (Shen, Zorin et al. 2019 "Progressive embedding", Zhou and Zorin et al. on injectivity; from memory), Reliable Feature-Line Driven Quad-Remeshing (Pietroni et al. 2021), quad layouts from sparse constraints.
- Operations research: min-cost flow and integer programming on bi-directed graphs; totally unimodular relaxations; constraint-solving for parity and holonomy constraints.
- Meshing practice: CAD and finite-element quad meshing (paving, unstructured quadrilateral meshing by indirect methods), where closure is a hard requirement.

**Specific sub-questions:**
- What do robust implementations do when the position field has folds or missing links on real input (QEx's treatment of degenerate and flipped parameter-domain triangles; QuadriFlow's treatment of its remaining singularities)? Which of these steps can be done with the library's exact predicates and `MinCostFlow`?
- Is a genus-0 failure rate of 75 % (at 0.04) a field problem or a feature-size problem, and what cheap measurement (local feature size against the target edge length per model; field singularity count against 2 - 2g) separates H2 from H1 and H3?
- Is there a published or known reason why high-genus input is harder for field-aligned methods (a handle loop that the field must align with, a cut graph with nontrivial holonomy), and does a cut-graph or handle-loop-aware field fix it?
- Which route keeps the 2^k scale invariance and determinism without extra cost (all lattice arithmetic on integers; the field solve is already deterministic)?

**What a good answer looks like.**
- A ranking of the routes above (and any you add) by expected closed rate on the 850-model corpus, each with its upper bound derived from the numbers in "Measured", not a feeling.
- One measurement per route that can be done on the GitHub runners in under a day and kills or confirms it (for example: the `PureQuads` closed rate on the 723 failures; the count of failures with local feature size below the target edge length; the share of failures whose integer map has at most k folds).
- A statement of what is guaranteed and what is only detected, per route, in the sense of the constraints above.
- A staged plan where every stage is a separate PR with a procedural test family (for example: genus-g tori and handlebodies with sizes near and below the target edge length, a plate with holes, a thin-walled box), and the first stage is at most about a week.
- An honest "this route cannot close on real input" for any route that cannot, with the argument.

---

## Brief 5: Patch-wise snap rounding for the clusters where the rounding repair stalls

**Context.** The exact boolean (`ExactMeshBoolean`) returns a mesh whose vertices are exact points. `MeshRoundingRepair` (SafeRounding) rounds it to IEEE doubles and repairs the defects that rounding creates (intersections, degenerate triangles, inverted triangles, contacts) by exact-predicate-checked local edits: edge contractions, flips, and vertex moves, each bounded by a maximum displacement `MaxDisplacement` = 1e-5 of the diagonal (plus a small absolute term of a few ulps of the largest coordinate; the drift bookkeeping is per vertex and cumulative). Every edit is checked with exact predicates. A global deterministic budget (pair tests, evaluations) bounds the effort; on exhaustion the result reports `NotCleanReason`. The design is in `docs/design/SAFE_ROUNDING.md`, the budget levers in `docs/research/ROUNDING_BUDGET_LEVERS_2026-12.md`. Brief 1 of `CROSSDISC_BRIEFS.md` describes the general problem; this brief is about one specific candidate approach and the question whether it is worth a week.

**The candidate (owner 2026-12-08, `docs/plans/week-2026-12-08.md`).** A time-boxed spike on *patch-wise snap rounding* as a fallback where the repair stalls on a dense cluster:
1. cut out the stalled patch (the defect triangles grown by a few rings) with a fixed boundary;
2. snap the patch to a local grid that is well inside the drift bound;
3. resolve the patch exactly (an exact arrangement of the snapped patch);
4. put it back, and keep it only if `NotCleanReason` and the drift check pass; otherwise keep the old result.

The spike starts after stratified benchmark phases 1-2 show how often such clusters occur. It is the region-level counterpart of the per-vertex edits. Literature named in the plan: Valque's thesis 2024 and Lazard and Valque 2025 (iterated snap rounding variants), Hershberger's stable snap rounding, Packer's iterated snap rounding with a drift bound.

**What stalls (measured).** Two shapes, with different causes:
- **Opposite-sheet clusters (the "42327 type"):** a model united with, or subtracted from, its slightly rotated copy. Many exact vertices sit within a few ulps of surfaces of the other copy. Hosted 2-core run at the default budget (master after #2439, certify-thingi run 48125009429): union stops with 103,813 intersections and 816 degenerate triangles left (43,463 defect triangles in 16 clusters, the largest 24,474 vertices and 41,408 triangles); difference stops with 17,290 intersections and 399 degenerates (7,960 defect triangles in 21 clusters, the largest 4,016 vertices). About 97 % of the evaluations are rejections (31-41 evaluations per accepted edit, 430-519 exact tests per evaluation). Reaching zero defects by the present search needs about 330-450M exact tests for the union (170-250 s on one core) and 85-100M for the difference (about 50 s). The drift is close to the bound on the union. The tie exit (#2456) reduced the defect triangles left by 9-14 % (intersections by 14-22 %) and did not make the clusters clean.
- **Hub clusters (the #1630 fans):** capped cylinders and their 2-ulp shifts: a few vertices of very high valence (about 4,900 per cap fan), 19,616 degenerate triangles and no intersection left at 15360 slices. This type is mostly a cost problem (enumeration around hubs), not a stall of the repair, and 3840 and 7680 slices are clean since O3c (#2394).
- **Corpus view (#2427, hosted runners, master 8e2a738d):** 4,439 of 4,476 Thingi10K repair runs are clean with SafeRounding on, 4,411 with it off; 107 are above 20 s. So the stalled cluster is a rare tail on the corpus, and one aim of the spike is to find out how rare.

**What is already measured or closed in the repository (do not repeat).**
- **Option B of `SAFE_ROUNDING.md` section 8** (snap to a drift-bounded grid, then resolve the whole mesh again, per round): 33 of 41 generated leftovers become clean (always within the drift bound), and on 399 Thingi10K self-unions the clean count goes 188 to 209 when run on every unclean result (+3 when run only on the 38 rounding failures). It is closed as a default for two reasons: time (median 30 s on the failures, 12 of 38 over 120 s; 7 clusters over 120 s because the arrangement of snapped coincident geometry is huge) and the Hausdorff side (9 of 21 new clean results lie far from the exact result, 1.0e0 to 9.3e4 times the bound; the second resolve removes what the winding number of the snapped mesh excludes on open inputs). The recommendation was to do B *locally*, as a patch with fixed boundary. The optimistic estimate of that (12 Thingi runs that hit the limit): the defect triangles plus 3 rings are 286 to 15,088 triangles (median 7 % of the mesh) and resolve in a median of 0.17 s (max 16 s), a lower bound of the cost; it does not tell whether the patch fits back.
- **The paper grid variant (Bpaper)** with no drift bound: 16 of 41 generated leftovers; 194 of 399 on Thingi10K, and its grid at UTM coordinates is 0.3 of a unit.
- **Global guaranteed rounding (Devillers, Lazard, Lenhart, SoCG 2018 / DCG 2020)** proves an intersection-free complex but not a closed manifold; its output has 16 to 370 times the triangles; every vertex moves to a coarse grid. Closed as a global scheme (`SNAP_ROUNDING_3D_GUARANTEE_2026-11.md`). A local form of it was judged cheap in triangles and without proof (the seam to the untouched result must be verified and the patch grown on failure).
- **The certified empty ball** (Milenkovic and Sacks 2019 d-separation) as a guarantee or filter: closed, its acceptance set is a subset of what the exact search already accepts; 0 of 186 leftover vertices are certified (`SNAP_ROUNDING_EMPTY_BALL_GUARANTEE_2026-11.md`). The separating-axis prefilter and clearance skins: closed. The position search (#755) and its plateau variant: no-go at the measured leftovers.
- **The coupled escalation** in `ExactMeshPartition` (several sheets rounded together with a global audit) exists for multi-material complexes (`EXACT_PARTITION_COUPLED_ROUNDING.md`).
- **Side-chain-packing style labelling** (dead-end elimination, tree decomposition on the interaction graph; `CLUSTER_ROUNDING_AS_LABELING_2026-12.md`) and the cross-checks of Brief 1 (2026-12-09): the lattice-width argument of the first brief was wrong (it used the coarsest ulp), "disjoint footprints commute" was wrong, lexicographic order is not unique. Probes still open there: a census of what stops after the current levers; a whole-sheet move along one of 13 exact separating axes (on `hub_v16384_box`, 4.4M of the 5M exact tests go to one opposite-sheet cluster); cluster-level parallel rounding (Amdahl: at most 6-12 %).

**The question.** Is patch-wise snap rounding the right region-level fallback for opposite-sheet clusters, and if yes, what exactly should it be so that it is *exact-checked, deterministic, scale invariant and bounded*? If not, what is?

Concretely, for a patch P (a set of triangles with a fixed boundary, taken from a mesh that is closed, manifold, and has defects only inside P):
1. **The snap.** Which grid, how is its size chosen from 2^k-covariant quantities only (for example a power of two derived from the exponent of the diagonal or of the largest coordinate), and which snapped position does a vertex get (nearest grid point, a hot-pixel rule as in Hobby 1999 and Greene-Yao 1986, or the iterated variant)? Why would a coarser grid *remove* the cluster: near-coincident sheets within a cell become exactly coincident, so the exact resolve sees coplanar or identical geometry instead of ulp-thin slivers? What happens to sheets that are separate but closer than a cell (they merge; is that allowed within the drift bound and the "same solid" contract)?
2. **The seam.** The boundary of P stays on the double lattice, and the interior is on the coarse grid. What keeps the triangles between them non-degenerate and non-intersecting? A margin zone with a graded grid, a fixed ring of boundary vertices, a patch grown until the seam is clean, or a snap that fixes all boundary vertices?
3. **The resolve.** What exact operation turns the snapped patch into a valid patch (an arrangement of the patch alone with the boundary as a constraint, a local boolean, or a retriangulation of the merged sheets)? Option B's second resolve was the cost and the Hausdorff problem: how does one bound what the resolve removes, with an exact or certified check, so the Hausdorff side is covered and not only the vertex drift?
4. **Termination and cost.** Can the patch resolve itself blow up (the 7 clusters over 120 s)? What deterministic work cap makes the fallback bounded, and what does the result report when the cap is hit?
5. **Determinism and order.** Several patches in one mesh: do they commute, and if they do not, what exact-coordinate order makes the result independent of the thread count and the input order (the earlier cross-check showed that disjoint footprints are not enough: the conflict region must include the boxes of the added triangles)?
6. **Acceptance.** Is "`NotCleanReason` is empty and drift is within the bound" enough, or must the patch result also prove that it is the same solid within the bound (no lost or gained volume above a threshold; the exact volume of the symmetric difference of the patch before and after)?

**Where to look (suggestions, not limits):**
- Computational geometry: 2D snap rounding and its variants (Hobby 1999; Greene and Yao 1986; Guibas and Marimont 1998; Halperin and Packer 2002; Hershberger's stable snap rounding; Packer's iterated snap rounding), in 3D (Fortune 1999; Devillers, Lazard, Lenhart; Valque and Lazard), and the hardness results (Loffler, van Dijk, Wolff on rounding planar graphs; check the exact claims).
- CAD kernel practice: tolerant modelling and sewing (Parasolid and ACIS-style tolerant edges and vertices; "gap closing" and "healing" as practised in STEP import), shape healing (Mueller-Hannemann; from memory), the use of a local tolerance region around coincident faces (a fuzzy boolean with a tolerance zone), merging of near-coincident faces before a boolean.
- Robust geometry: controlled perturbation (Halperin and Shelton), consistent rounding (Milenkovic), "iterated snap rounding with bounded drift", scaled-grid booleans (Cherchi et al. 2020 on indirect predicates on a grid, for how a lattice interacts with the exact kernel).
- Numerical and discrete topology: persistent features below a resolution, local homotopy; contact mechanics (incremental potential contact) as a source of move proposals.
- Anything else you know that treats "many near-coincident sheets in a small region" as one object (cluster-level, not vertex-level).

**Specific sub-questions:**
- Cluster size: the opposite-sheet clusters have thousands to tens of thousands of triangles. Does a patch-level method pay at that size, or is it equivalent to the whole-mesh option B that was closed on time?
- Is there a *certificate* (a cheap exact check) that a snapped patch is a valid replacement: boundary unchanged, closed, manifold, no intersection, same solid within the drift bound? Which parts are only checked and which are proven?
- Can the snap grid be chosen per cluster from an exact measure (the thinnest sheet pair, the number of coincident vertices per cell) so it is as fine as possible and still removes the cluster, with a deterministic ladder of grid sizes (for example 2^k cells from fine to coarse, each step a bounded try)?
- How do CAD kernels bound the damage of merging near-coincident faces (tolerance accumulation, "tolerance creep")? Does their practice map to our cumulative per-vertex drift accounting?

**What a good answer looks like.**
- A verdict per question 1-6 above, each with a mechanism and an argument, and a clear statement of what is proven, what is certified at run time, and what is only measured.
- A decision on the **spike scope**: the exact one-week plan (what is built, what procedural families test it, which existing building blocks it reuses: `MeshRoundingRepair` drift bookkeeping, `ExactMeshBoolean` on a patch, `SeparationCertificate`, `benchmarks/SnapRoundingExperiment` mode `patch`), and the **kill criterion** in numbers (for example: fewer than X of the Y procedural cluster cases clean within the drift bound and within a patch resolve of Z seconds, or any case that changes the solid beyond the bound).
- The probe that comes first and costs a day: for example the census of how many clusters of the stratified benchmark are opposite-sheet clusters at all; if there are fewer than three, the answer is "do not build".
- A comparison with the cheaper alternatives the repository already has or planned (a larger budget for such a cluster, a whole-sheet move along an exact separating axis, resolving only the cluster with its fixed boundary and a larger drift bound, the removal rule), so the spike is chosen on its upper bound and not by habit.
- An honest "this does not remove the cluster, it only moves it" if that is the answer.
