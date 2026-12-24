# Cone placement and integer seams for quad remeshing (literature study and spike proposal)

Status: literature and repository reading (2026-12-13, research track 5 of [the open-work plan](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5/docs/plans/open-work-plan-2026-12-12.md)), plus the stage 0 census of section 8 (runs 49084735928 and 49090493494). No library change. Papers only; no GPL source was opened. Sources marked *(memory)* were cited from memory of the paper and need a check before they are quoted elsewhere; the others were opened (abstract or page text) on 2026-12-13. Claims marked *hypothesis* are untested.

## Question

The quad remesher (`QuadRemesher`) closes 687 of the 850 Thingi10K models of [quad_thingi_list850.txt](../../benchmarks/MeshRepairBenchmark/cases/quad_thingi_list850.txt) with `RetryFinerScales` and `RetryAdaptedEdge` (80.8 %, #2535); the target is 99 % (842 models). A hole-filling closing step is dead: of 157 open results only 6 have the input's Euler characteristic once the holes are capped (run 49060827305), the rest lost handles or fell into pieces. Can a global construction with integer rounding of the field and the seams (cone placement, integer seams, a seamless parametrisation) close the rest, and what is the cheapest measurement that tells?

## Result in short

- **The 99 % target is out of reach for any single global step; say so before the spike.** It needs 155 of the 163 open models (95 %). The newest published cone and parametrisation method (Liu 2026, below) gets a valid rectangular parametrisation on 211 of 278 clean QuadWild meshes (76 %) and 3 of 50 raw Thingi10K meshes (the corpus selection, aspect ratio 10 or more with 2k to 50k faces, is as summarised from the paper page and not checked against the paper's text). A seamless route can raise the rate; it does not reach 99 % alone. The spike below is a go / no-go for "a failure-only tier that closes a measurable share", not for the target.
- **The strongest argument for the global route is topological, not statistical.** The failing models lose handles (genus 4 or more: 75 of 163 are above the 0.01 edge floor, cause unknown) or fall apart (a genus 2 input comes back as three spheres). The local pipeline never forces the translations around a handle cycle to be integers. A mixed-integer map does (Bommes, Zimmer, Kobbelt 2009 *(memory)*): the 2g cycle translations are integer unknowns, so a handle cannot be lost. This is *hypothesis H-handle*, and stage 0 below tests it cheaply.
- **Thin walls are the other half (254 of 283 failures tear at walls thinner than 1 edge).** An intrinsic parametrisation does not see the thickness: lattice points are placed by barycentric coordinates in the map, not by 3D proximity. Our extraction uses 3D geometry at several steps (cluster means, short-edge collapse, tangent-plane rotation systems, `SurfaceAngle` through a nearest-triangle query), which is where two sheets 0.3 edges apart can mix. This is *hypothesis H-thin*, untested.
- **Cone placement by physics-like relaxation (the first hypothesis of the track) is already half in the library.** The smoothest cross field (Knöppel 2013, `CrossField`) places its singularities where a Coulomb-like energy puts them. What is not there is the second half: moving and pairing the discrete cones under the integer constraints (index in quarter units, total fixed by the Euler characteristic, holonomy around handles in Z4). Reformulated *H-cones*: relax continuously, then snap charges to vertices and merge pairs of opposite sign under those constraints; measure the excess over the minimum 4|chi| first (stage 0).
- **Recommended spike:** three stages with kill rules (section 6); stage 0 needs no solver (a census over the 163 open models), stage 1 a real-valued seamless solve and an exact flip count, stage 2 the integer rounding. Stage 0 can stop the track in a day.

## 1. What the repository already holds (search before design)

| Building block | Where | What it gives the global route |
|---|---|---|
| Smoothest cross field, singular faces with index in quarter units, `IndexSum` | `CrossField` | the field and its cones; `IndexSum` must equal chi per component |
| Integer offsets per triangle edge, frame transitions, breadth-first rotation, min-cost flow, exact `det(D0,D1)` inversion count, SAT repair, extraction of quads | `QuadFlowRepair` (PureQuads, after QuadriFlow, Huang et al. 2018) | the discrete side of an integer-grid map and its exact check |
| Rounding of the frozen edges on a doubled network (bi-directed flow) | `FreeFrozenEdges`, [QUAD_INTEGER_JUMPS_2026-11.md](QUAD_INTEGER_JUMPS_2026-11.md) | integer jumps without a new solver; 52 of 54 gate runs clean on procedural shapes |
| Size field and rotation that make the lattice closer to existing | `IntegrableFrames` | the real-valued part of a seamless map (Gauss-Newton on the curl) |
| Cone flattening, disc cut, BFF | `ConeFlattening`, `MeshDiscCut`, `BoundaryFirstFlattening` | cut graph and cone-metric flattening |
| Sparse Cholesky with refactorisation | `SparseCholesky` | greedy rounding with re-solves, as MIQ needs |
| Closure invariants I1 to I4 of the extraction and the hole fill fallback | [QUAD_EXTRACTION_GUARANTEE.md](../design/QUAD_EXTRACTION_GUARANTEE.md), `QuadHoleFill` | the checker for any new route |

Earlier spikes the new work must not repeat: [QUAD_SEAMLESS_SEED_2026-11.md](QUAD_SEAMLESS_SEED_2026-11.md) (a rectangular or Penner parametrisation as a seed: irregular vertices 17 to 44 % lower, no gain in pure quads, quantisation and QEx missing, reference code GPL), [QUAD_INTEGER_JUMPS_2026-11.md](QUAD_INTEGER_JUMPS_2026-11.md), [QUAD_SHEAF_OBSTRUCTION_2026-11.md](QUAD_SHEAF_OBSTRUCTION_2026-11.md) (area ratio of the map as an obstruction signal) and the option B of [QUAD_EXTRACTION_GUARANTEE.md](../design/QUAD_EXTRACTION_GUARANTEE.md) section 5 (QEx-style extraction, parked: 2000 to 4000 lines, "revisit if pure quads become the main product or the fold rate drops"). All of those ran on procedural shapes. None ran on the failing Thingi10K models; that is the new part.

## 2. Map of the current pipeline and where a global integer step sits

`QuadRemesher.Compute` -> `ComputeCore` -> `ComputeStages`:

1. `CrossField.Compute` (Knöppel: a smoothest 4-RoSy field, an eigenproblem; singularities are read off per face).
2. Optional `IntegrableFrames` (size and rotation per vertex, only a smoothing of the curl; a wall-thickness size field raised the curl and did not help on the corpus).
3. `PositionField.Compute` (Jakob et al. 2015 style: a per-vertex lattice origin, local smoothing over a hierarchy; **no global integer constraint, no cut graph, the offsets between neighbours are rounded locally**).
4. `Extract`: clusters of vertices with zero offset (union-find), unit links, `CleanupGraph`, `BuildFaces` (rotation system in the tangent plane, drop rules for size and facing), repairs `TryPlanarize` and `SurfaceRotationRepair`.
5. Optional `QuadFlowRepair` (PureQuads): integer offsets per edge, flow, SAT, extraction; falls back on 11 to 20 % of the procedural gate runs.
6. Guards and retries in `ComputeCore`: refined copy (0.5 target), `QuadHoleFill`, `RemeshRetry`, `RetryFinerScales`, `RetryAdaptedEdge`.

**Where the global step goes.** Two places, in order of cost:

- **Option G1 (a new stage 3, the seamless map).** Cross field (stage 1) -> cut graph (tree-cotree, 2g generators plus a spanning tree to the cones) with the frame transitions from the field -> real-valued seamless solve (u, v per vertex, transitions in Z4, translations real) -> rounding of the cone positions and the cut translations to integers (mixed-integer, greedy) -> an integer-grid map. Extraction by the existing `QuadFlowRepair` machinery (exact integer det, flow, SAT) or by a QEx-style tracer written from the paper. It replaces `PositionField` on the failing path only. A failure-only tier after `RetryAdaptedEdge`, so the 687 successes stay bit-identical (the rule that worked for the retries).
- **Option G2 (a quantisation in front of `QuadFlowRepair`).** Keep `PositionField`, but add the missing cycle constraint: the cut graph of the input, an integer translation per cut cycle (2g unknowns plus one per cone path), solved by the bi-directed flow that `FreeFrozenEdges` already uses. Smaller (no new solver), but it inherits the position field's local rounding, which is the stage that produced the lost handles. Use G2 only if stage 0 shows that the position field's offsets are fine and only the cycle values are wrong.

Singularities and cones in this pipeline: a field singularity of index +1/4 is a valence-3 vertex of the quad mesh, -1/4 a valence-5 vertex. On a closed orientable surface of genus g the indices sum to chi = 2 - 2g, so there are at least 4 |chi| quarter singularities (24 valence-5 vertices at genus 4, 72 at genus 10). A seamless map needs every cone to sit at a lattice point, which is the integer condition the position field never enforces.

## 3. Literature (what each method does, what it assumes, what it costs us)

| Method | Idea | Guarantee | Fit |
|---|---|---|---|
| QuadCover (Kaelberer, Nieser, Polthier, Eurographics 2007) *(memory)* | branched covering by a frame field; the singularity indices must sum to chi | no bijectivity | defines the cone condition; the cut graph and the transitions in G1 |
| Periodic global parametrisation (Ray et al. 2006) *(memory)* | smoothest field with prescribed indices, then a seamless parametrisation | no integers | precedent for G1's first half |
| MIQ (Bommes, Zimmer, Kobbelt 2009) *(memory)* | the seamless solve with integer unknowns (translations on cuts, cone positions on the lattice), greedy rounding with re-solves | no bijectivity, folds possible | G1's second half; the Cholesky with refactorisation is there |
| Integer-grid maps (Bommes et al. 2013) *(memory)* and QEx (Ebke et al. 2013) *(memory)* | a map that is injective by an orientation constraint, then an exact extraction | the closed result if the map is valid | parked option B; reference code GPL, paper only |
| Quantised global parametrisation (Campen, Bommes, Kobbelt 2015) [paper page](https://www.graphics.rwth-aachen.de/publication/03251) | quantises the seam positions of a (possibly invalid) seamless map to get a valid integer-grid map, with a guarantee of the closed layout | by construction of the quantisation | the robust rounding the MIQ greedy lacks; the best candidate for stage 2 |
| Parametrisation quantisation with free boundaries (Lyon et al. 2019) [paper](https://www.graphics.rwth-aachen.de/media/papers/300/LyonCampenBommesKobbelt_Siggraph2019_TrimmedQuadMeshing.pdf) | the same for trimmed layouts | | the T-mesh route; XL |
| Min-deviation flow in bi-directed graphs for T-mesh quantisation (Heistermann, Warnett, Bommes 2023) [page](https://cgg.unibe.ch/publication/011282/) | quantisation of a layout as a flow in a bi-directed graph | exact for the layout | the same graph class `FreeFrozenEdges` already solves |
| QuadriFlow (Huang et al. 2018) [page](https://stanford.edu/~jingweih/papers/quadriflow/) | integer offsets by min-cost flow, then subdivision and repair | none; **reported failure on thin and high-genus inputs is our own measurement, not theirs** | already built (`QuadFlowRepair`) |
| Instant Meshes (Jakob et al. 2015) [page](https://vcg.isti.cnr.it/Publications/2015/JTPS15) | the position field of stage 3 | none | the stage a G1 replaces |
| Rectangular surface parametrisation (Corman, Crane, TOG 44(4) 2025) and Penner coordinates (Capouellez et al., TOG 44(4) 2025), as cited in the repository note, not re-read here | seamless maps with no shear, cone metrics | seamless, not bijective | studied in [QUAD_SEAMLESS_SEED_2026-11.md](QUAD_SEAMLESS_SEED_2026-11.md) |
| Efficient computation of integer-constrained cones (Du, Fang, Liu, Fu 2025) [arXiv:2512.20904](https://arxiv.org/abs/2512.20904v1) | alternates positions, integer cone angles and cone count; moves, adds and pairs cones; reported about 30 times faster than earlier cone methods at comparable cone count and distortion | rotationally seamless conformal map; no quad meshing in the abstract | the cone-count minimisation of H-cones (pairing) |
| Direction-guided integer cone optimisation via Hodge decomposition (Liu 2026) [arXiv:2611.39518](https://arxiv.org/pdf/2611.39518) | splits the edge discrepancy of a field into log scale, angle correction and a harmonic handle residual, scores integer edge matchings with factorisations reused per mesh | 211 valid maps of 278 clean meshes; **3 of 50 raw Thingi10K meshes (aspect ratio 10 or more), the paper itself says validity stays low there** | the realistic upper bound: global cone methods also fail on raw thin CAD; the harmonic handle residual is the term H-handle is about |
| Integrable odeco fields (Couplet et al. 2026, authors and venue as listed on the arXiv page; only the first 100k characters of the page were read) [arXiv:2604.03889](https://arxiv.org/html/2604.03889) | field and singularity placement optimised jointly with integrability; orthogonal frames with variable length | local injectivity not guaranteed discretely | joint placement; high cost, MAMBO and smooth models only |
| Viertel, Osting 2019 (harmonic cross-valued maps, Ginzburg-Landau) [arXiv:1708.02316](https://arxiv.org/pdf/1708.02316) | the cross field as a minimiser of a Ginzburg-Landau energy; defects as vortices | none | the liquid-crystal analogy below, already written as a quad method |
| Trivial connections (Crane, Desbrun, Schroeder 2010) *(memory)* | a field with prescribed singularities and holonomy by one linear solve | exact index and holonomy | places cones by hand or by an energy; cheap, fits the library's `SparseCholesky` |

What the table says for us: (1) cone placement is solved well enough on clean data; (2) robust integer rounding is the part with a guarantee (Campen 2015, Heistermann 2023), and `QuadFlowRepair` already holds half of it; (3) on raw thin CAD every global method published fails often, so the thin-wall problem (H-thin) is where this track can say something new.

## 4. Cross-discipline ideas (the owner's list), each with a mapping and a test

| Idea | Mapping to the problem | Test (cheap first) | Verdict before measuring |
|---|---|---|---|
| **Crystal topological defects** (Vitelli, Lucks, Nelson 2006, [arXiv:cond-mat/0604203](https://arxiv.org/abs/cond-mat/0604203)) | a 2D crystal on a curved surface needs disclinations (5 and 7 neighbours = valence 5 and 3 vertices) that screen the Gaussian curvature; the defects repel each other and are attracted by curvature of the matching sign; dislocations (scars) appear when the surface is too large for the lattice | the cone count and positions of the smoothest field against the minimum charge distribution (Coulomb energy with the curvature as background): is the library's field near the minimum, and how many extra dislocations does `PositionField` add (the seed note counted 75 to 133 irregular vertices against 8 field singularities on genus 0) | the best fit: it explains why cones sit at curvature and why genus g needs 4 (2g - 2) of valence 5. Not new for the field (the smoothest field already behaves so), new for the *discrete charge assignment* |
| **Liquid-crystal defect relaxation** (Vitelli, Nelson 2004 *(memory)*; Viertel, Osting 2019) | nematic order on a surface, defects of charge +-1/2 relax, and unlike pairs annihilate; for a 4-RoSy the charges are +-1/4 | gradient flow of the discrete charges on the vertices with annihilation of opposite pairs closer than a radius, total charge fixed | stage 1b of H-cones; the pair annihilation is the same move as "pairing cones" of Du et al. 2025 |
| **Cartography: interrupted projections** (Goode, Dymaxion) | the cut graph is chosen so that the unavoidable distortion falls in regions that matter least; the seams of a seamless map are free (the transitions are quarter turns) but the *rounding* of the translations on them is not | choose the tree-cotree cut by the cost of the translation to be rounded (short cut, through flat regions), compare the number of flipped triangles after rounding | weak for seamless maps (cuts are invisible) but real for the rounding; cheap to try inside stage 2 |
| **Tailoring darts** | a dart removes a wedge of angle deficit and sews it: a cone of angle 90 degrees times an integer; the seam of the dart is a lattice line | none separate from the cone condition; it names the correct constraint: the cone angles are multiples of pi/2 and the dart seams are integer-translation seams | the same object as QuadCover's cone condition in other words; use it in the documentation, not as a method |
| **Kirigami** | cuts make a flat sheet conform to a curved surface; the pattern of cuts defines the strain | cut the thin wall open (a slit through the rim) so that the wall's two sheets become two discs with a seam, and let the seamless map treat them as separate charts joined at the rim | *hypothesis H-slit*: a way to treat walls thinner than one edge as two sheets of a double cover; costs a feature detector; park behind H-thin |
| **Gridshell form-finding, Chebyshev nets** (equal edge lengths, shear allowed; [Pottmann group](https://www.geometrie.tuwien.ac.at/ig/publications/deployable/deployable.pdf), Baek et al. 2018 [PNAS](https://www.epfl.ch/labs/flexlab/wp-content/uploads/2018/01/71_2017_PNAS_Baek_Elastic_Gridshells.pdf)) | a quad net with equal edge lengths and free shear covers a surface of any curvature with few or no defects, which an orthogonal lattice cannot | the shear freedom relaxes the seamless condition: allow a small shear (not rotation only) in the real-valued solve, count flips | the cheapest "extra freedom" in the solve; a shear of 10 degrees is within quad quality for many uses. Test in stage 1 with the existing `IntegrableFrames` rotation term widened |

Physics-like relaxation, the first hypothesis of the track, thus becomes: *H-cones* = (1) minimise the Coulomb energy of integer charges with the discrete Gaussian curvature as background on the vertices (a sparse solve with the cotangent Laplacian for the continuous potential, then a greedy discrete assignment); (2) annihilate and pair; (3) hand the cones to the cut graph. The measurement that decides it is in stage 0.

## 5. Why the failures could be caused by the lack of a global step (and what would falsify that)

Facts from the memory of earlier runs (all measured by this project; the project's quad notes): 254 of 283 failures tear at walls thinner than one edge; models with p05 wall thickness of at least 0.5 edge close 98 %; crease share and genus are independent drivers (genus 4 and more, 75 models, cause unknown); a wall-thickness size field raised the curl; `PreserveCreases` lost 198 of 687; of 157 open results only 6 have the Euler characteristic of the input after capping.

- **H-handle** says the lost handles come from cycle translations that are not integers. *Falsifier:* the position field's integer offsets, read on the failing results, are already consistent around the handle cycles (the cycle sum of the rounded translations is zero for every generator). Then the handles are lost in the extraction (H-thin), and G2 is pointless.
- **H-thin** says the 3D geometric steps of the extraction mix sheets. *Falsifier:* replacing the rotation system and the cluster means by intrinsic ones (neighbour order from the field's own frame, positions by the map) closes none of the thin-wall failures.
- **H-cones** says the field has far more singularities than 4 |chi| on the failing models (noise pairs at rims), and the position field pays for them with dislocations. *Falsifier:* the singular faces number at most 1.5 times the minimum on the 163.

## 6. Spike proposal with kill rules

Common frame: benchmark project only (`benchmarks/QuadIntegerSeamSpike`, no library change); rows from the existing failure lists (the diagnostic run 49060827305 and the G4 run; the 163 are the 850 list minus the 687); Thingi10K meshes only on GitHub runners from a cloud thread; no mesh files committed; procedural controls first (a genus 2 to 10 pretzel plate, thin and thick, which reproduces "genus 2 comes back as three spheres" if H-handle holds). Every stage reports the 687 successes as a negative control on a 30-model sample (their result must not change; the spike is a failure-only tier).

**Stage 0: census, no solver (one day).** Per failing model: genus and components (the input mesh's own, `MeshTopology`), `CrossField.IndexSum` against chi, singular faces against 4 |chi|, the number of opposite-sign pairs within 2 edges, the cycle sums of the position field's rounded offsets around a tree-cotree generator set, and the number of wall-thin rim vertices at each cone. Kill rule: if the field is consistent (`IndexSum` = chi, singularities at most 1.5 times the minimum) **and** the position field's cycle sums vanish on at least 80 % of the failing handles, then H-cones and H-handle are false; stop the global-integer line and report H-thin as the only open question (its test is an intrinsic extraction, a separate small spike on `BuildFaces`). Otherwise go to stage 1.

**Stage 1: real-valued seamless solve (about one week).** Tree-cotree cut graph, transitions from the field, the seamless solve with fixed cones and real translations (`SparseCholesky`, the `IntegrableFrames` Gauss-Newton as the starting point, optionally widened with a shear term, section 4), the flip count by exact `Orient2d` on the parametric triangles. Kill rule: fewer than 40 of the 157 open models (25 %) have a fold-free real-valued map (area flipped below 0.1 %) on the models that pass stage 0's field checks; then the integer step has nothing to round, stop.

**Stage 2: integer rounding and extraction (two to three weeks).** Greedy rounding of cone positions and cut translations with re-solves (MIQ), then the quantisation of Campen 2015 for the maps that stay invalid (written from the paper), and the extraction by `QuadFlowRepair` and its exact det test. Success counts as: closed result, the input's Euler characteristic, `MeshRobustRepair.NotCleanReason`-style closure of the quad mesh and of its triangulation, coverage at least `MinOpenCoverage`, corner quality as today. Go rule: at least 40 of the 157 (25 %) and none of the 30 controls changed; stop rule: fewer than 16 (10 %). In between, one more iteration on the thin-wall subset (H-slit) and then decide. A tier that closes 40 more lifts the rate from 80.8 % to 85.5 %; 99 % needs the other fallbacks of [the 163](#result-in-short) too.

**Costs and constraints for any library step that follows.** An invariance test over `Similarity.All()` (2^k scales bit for bit), a reuse test, a serial and deterministic solve (no parallel floating-point reduction), tests on the success path that check closure and the Euler characteristic, a `ReaderFuzzTests` entry only for a new reader (none here), licences in `docs/SOURCES.md` (papers only; libQEx and any GPL parametrisation code are not read). Time: at most 3 times the current failing-path time (about 20 s for the largest models), no test above 5 s.

## 7. Prior art for the owner (the decision lines)

- Global parametrisation routes (MIQ, QEx, Campen 2015) have guarantees on valid maps and fail on raw thin CAD; the newest cone method reports 3 of 50 valid on raw Thingi10K, so this project's 80.8 % on 850 raw Thingi10K models is already above the published global methods' reported rate on raw thin meshes (a comparison of different corpora, not like for like).
- Field-aligned local methods (Instant Meshes, QuadriFlow) fail silently or on thin parts; ours refuses honestly.
- Robust practice for thin inputs elsewhere is to fix the input first (remesh, thicken, or treat a wall as a double cover); our `RemeshRetry`, `RetryFinerScales` and `RetryAdaptedEdge` are exactly that and gave +10 points. H-slit is the next step in that direction.

**Recommendation.** Run stage 0 now (a day of work, no solver, falsifies three hypotheses at once). Go to stage 1 only if it does not kill the line. Keep the 99 % target open but report the ceiling (a global step plausibly adds 5 to 10 points, not 18).

## 8. Stage 0 results (run 49084735928, 2026-12-13)

**Setup.** `BENCH_QUAD_CENSUS=1` in `MeshRepairBenchmark` (`QuadCensus.cs`, a probe; no library change) reads the cross field and the position field that a `QuadRemesher` run used (`qr.Positions`), with the settings of run 48966412729 (`RetryFinerScales`, `RetryAdaptedEdge`), on all 850 models (687 closed, 163 open); the benchmark driver reads optional `BENCH_QUAD_*` settings from `cases/quad_ours_env.txt` (absent on master). Run on GitHub runners at ref `2814ede6`; rows on the data branch `runs/quad-reference`, `run-49084735928`.

**The probe matches master.** All 850 rows have the same status and outcome as run 48966412729 (687 closed, 163 `NoFaces`; 0 differences). Procedural self-test (`--quad-census-selftest`; 23 checks, all pass: 14 probe checks described here and 9 canaries of 8.1, the PASS lines that start with "canary"): the field's index sum equals chi on a sphere (8 cones), a torus and a thin slab; the probe's quarter-turn sign convention agrees with the field's index on the smooth shapes (0 mismatches; the flipped convention gives 247 to 545 dislocations instead of 41 to 61); a lattice turned by 30 degrees at every 9th vertex raises the dislocation count 41 -> 372 (sphere), 61 -> 287 (torus), 20 -> 91 (slab); the thin share is 0 on sphere and torus and 0.87 on the slab (its four rim walls are not thin). Limits: the census describes the last position field of the run (the first attempt for a failing model, the taken retry for a closed one), at the target of that attempt; the transport check disagrees with the field at sharp rims (the slab has 43 such faces).

**Result: thin walls decide, genus does not.** A face is thin if the ray along its inward normal hits the surface within half the target edge. 209 models have at least 5 % thin faces; 140 of them fail (67 %). Of the 641 others only 23 fail (3.6 %); 140 of the 163 failures (86 %) are thin models. Genus looks like a driver only because it correlates with thinness. The table covers the 711 single-component models of the 850 (the 139 models of several components, 94 closed and 45 failing, are left out because a genus is not defined for them):

| genus | thin share below 5 %: fail / models | thin share 5 % or more: fail / models |
|---|---|---|
| 0 to 1 | 5 / 376 (1.3 %) | 26 / 77 (34 %) |
| 2 to 3 | 6 / 76 (7.9 %) | 10 / 14 (71 %) |
| 4 to 7 | 8 / 64 (12.5 %) | 14 / 18 (78 %) |
| 8 or more | 3 / 40 (7.5 %) | 46 / 46 (100 %) |

The failure predictors by the area under the ROC curve (failing against closed, 163 and 687 models): thin share 0.93, transport inconsistency (quarter turns around a triangle that do not sum to zero where the field has no cone, per face) 0.91, singular faces per face 0.87, opposite-sign partner within 3 rings 0.85, `|IndexSum - chi|` 0.78, genus 0.74, singular faces over the minimum 4 |chi| 0.72, dislocations per face 0.67, lattice area ratio after the flow 0.64.

**What each hypothesis does now.**

- **H-cones: alive, and larger than expected.** The index sum equals chi on only 55 of the 163 failures (34 %; 576 of 687 closed, 84 %), so on two thirds of the failing models the field violates the Poincare-Hopf sum, before any integer step. The median failing model has 662 singular faces against a minimum of 40 (13.5 times the larger of 4 |chi| and 8; 159 of 163 are above 1.5 times); the closed ones have 64 against 8 (4.5 times). 86 % of the singular faces of a failing model have an opposite-sign partner within three triangle rings (39 % on closed models): dipoles, not cones. The kill rule of section 6 (a consistent field and at most 1.5 times the minimum) holds for 4 of 163, so it does not stop the track.
- **The position field's own matching is inconsistent on the failures.** The quarter turns of the transport around a triangle disagree with the field's index on 12 % of the faces of a failing model (median 1057 faces) against 0.4 % on closed ones. The nearest-rotation matching of `PositionField` is not cycle consistent there, which a global map (one cut graph, one transition per cut) would not allow.
- **H-handle: not tested, and the stage 0 test was ill posed.** The integer offsets are integers by construction, so a cycle sum is an integer whether or not the lattice is consistent; what is lost is a real-valued translation that the local rounding cannot represent, and that shows as dislocations near the cycle. The dislocation count is a weak discriminator (0.67; median 26 per 1000 faces on failures against 12 on closed ones, but 0.4 per cone against 1.8), the lattice area ratio after the flow is below 0.75 on 80 of 162 failures (49 %) and on 105 of 687 closed ones (15 %). A direct test needs the real-valued holonomy of a tree-cotree generator (stage 1).
- **H-thin: refined by 8.1.** The thin share is the best predictor, but the defects of the field do not sit on thin faces; they sit at sharp creases (the rims of thin walls). The opposite wall is not what the field sees.

**Flow diagnostics.** On the failures the pure-quad flow ends `BudgetExceeded` on 161 of 163, on the closed models on 330 of 687 (`FlippedFaces` 210, `Success` 60): not a discriminator, the repair is outside its contract on most inputs.

### 8.1 Where the defects sit (run 49090493494)

**Question (pre-registered on #2535, no threshold).** Is the cause an intrinsic defect of the field (a field spike helps) or 3D proximity of the opposite wall / the extraction (it does not)? Measured per face of the position field's mesh: the distance to the opposite wall in target edges (inward ray) and whether the face lies at a sharp crease (an edge with a dihedral angle above 45 degrees); for dipoles, isolated singular faces, position-field inconsistencies, dislocations and tears (hole boundary vertices of the failed result mapped to the nearest input face); and, for dipoles, whether they persist when the field is recomputed on an isolated open patch (15 triangle rings around the face, so the opposite wall is in it only if reachable over a rim).

**Validation.** All 850 rows have the status of run 48966412729 (0 differences, 0 exceptions); the self-test passes (thickness and crease classes on a slab next to a torus, tear points on the slab and on the torus, the scale of the result, and on an ellipsoid with a bump a patch that is the whole mesh keeps all 6 tested cones with 0 of 6 spurious at the controls). Not covered by a canary: the patch test on a real dipole (none is known on a procedural mesh), and 39 % of the patch field computations on the failing models failed (open patches), so the persistence rates cover the rest.

**Pooled over the faces of the 163 failures** (large models weigh most; per-model medians below):

| defect | faces | opposite wall within 0.5 edge | at a crease | thin and not at a crease | thin or next to a thin face |
|---|---|---|---|---|---|
| all faces | 7.25 M | 51 % | 22 % | 39 % | 58 % |
| dipole | 285 k | 52 % | 64 % | 16 % | 73 % |
| isolated singular face | 32 k | 53 % | 77 % | 12 % | |
| position-field inconsistency | 399 k | 47 % | 90 % | 6 % | 79 % |
| dislocation | 88 k | 54 % | 60 % | 19 % | |
| tear point | 23.5 k | 48 % | 35 % | 35 % | 61 % |

On the 139 failing models with 5 % or more thin faces the same holds: thin faces are 64 % of all faces, 55 % of the dipoles, 54 % of the tear points, 48 % of the inconsistencies (median per-model enrichment of dipoles over the thin share: 0.92; 32 of 139 models above 1.2). On the 687 closed models: 2 % of the faces are thin and 23 % of the dipoles are; the crease share is 7 % of the faces and 55 % of the dipoles (median per-model enrichment 4.9; failing models 1.3, because creases are 22 % of their faces).

**Isolated patch.** Dipoles persist on a patch without the opposite wall in 329 of 537 cases on the failures (61 %): 269 of 357 at a crease (75 %), 60 of 180 away from creases (33 %). The controls (faces without a singular face) show a singular face in 142 of 622 patches: 114 of 221 at a crease (52 %), 28 of 401 away from creases (7 %). Away from creases the persistence is 33 % against 7 % spurious: intrinsic to the field on that mesh, but only a third of the dipoles; at creases the test does not discriminate (a patch field makes singular faces at half of the control creases).

**Joint effect on the failure rate** (per model; thin = 5 % or more thin faces):

| | crease share below 10 % | 10 to 25 % | 25 % or more |
|---|---|---|---|
| thin share below 5 % | 13 / 321 (4 %) | 3 / 264 (1 %) | 8 / 57 (14 %) |
| thin share 5 % or more | 23 / 47 (49 %) | 19 / 57 (33 %) | 97 / 104 (93 %) |

**What the data supports.** (1) The opposite wall is not where the defects are: no enrichment of dipoles, inconsistencies or tears on thin faces, and in sheet interiors away from creases they are depleted (dipoles 16 % against 39 % of the faces). A mechanism where the 3D proximity of the other sheet disturbs the field is not supported (as expected, the field is intrinsic). (2) The defects of the field concentrate at sharp creases, where an intrinsic smoothest field has to turn within a rim strip that is narrower than its mesh; dipoles away from creases persist on an isolated patch (5 times the spurious rate), so at least part of the defect is a property of the field on that mesh, not of the extraction. (3) Thin walls matter through their rims: thin models with many creases fail 93 %, thin models with few 49 %, creased models without thin walls 14 %. (4) Tears sit at creases (1.6 times their share) and not on thin faces (1.0 times).

So the explanation the data supports is neither "a smoother field" nor "3D proximity": it is the field and the position field at the rims of thin plates. A field spike is justified only in a crease-aware form (the existing `CrossField.AlignCreases` option aligns the field with the creases; it is off in the default run and was never measured on its own, `PreserveCreases` changes the position field too and lost 198 closed models). Limits: single inward ray for the thickness (a face tilted against its normal may miss the wall), crease threshold 45 degrees, pooled shares dominated by large models, patch tests failed on 39 % of the attempts.

**Consequence for the spike.** The global seamless solve (stage 1) is not first: a field that is wrong at the rims makes a seamless map wrong at the rims. Cheapest next measurement, no new code but one switch: the census with `AlignCreases` on (index sum, dipoles, inconsistencies, closed count on the 163 and on the 687 as control), and the same with the crease angle at 30 and 60 degrees. If dipoles at creases drop and closures rise, the crease-aware field is the lever; if not, the rim strip is a mesh-resolution problem (the strip is narrower than one edge) and the lever is the mesh (a remesh that keeps creases and rims at the target edge), not the field.

## Sources

Opened on 2026-12-13: [Du, Fang, Liu, Fu, arXiv:2512.20904](https://arxiv.org/abs/2512.20904v1); [Liu, arXiv:2611.39518](https://arxiv.org/pdf/2611.39518); [Couplet, Chien, Chemin, Bommes, arXiv:2604.03889](https://arxiv.org/html/2604.03889); result lists for the quantisation, T-mesh, QuadriFlow, Instant Meshes, Vitelli-Lucks-Nelson, gridshell and Viertel-Osting pages linked above (titles and abstracts only). Not opened *(memory)*: Kaelberer et al. 2007 (QuadCover), Ray et al. 2006, Bommes et al. 2009 (MIQ), Bommes et al. 2013 (integer-grid maps), Ebke et al. 2013 (QEx), Crane et al. 2010 (trivial connections), Vitelli and Nelson 2004, Corman and Crane 2025, Capouellez et al. 2025. Add the entries to `docs/sources/` before any library step (the CLAUDE.md rule), not in this note's PR.

### 8.2 AlignCreases census (runs 49097153650 at 60 degrees, 49113271463 at 30 degrees)

Pre-registered on #2535: the lever needs at least 16 of the 163 failures to close; otherwise the mechanism counts as confirmed only if median crease dipoles drop by 30 % and the index sum equals chi on at least half of the 163.

| crease angle | closed of 163 | lost of 687 | aligned share of crease faces | median crease dipoles | index sum = chi |
|---|---|---|---|---|---|
| off (baseline) | 0 | 0 | about 0.41 | 347 | 55 |
| 60 | 11 | 13 | 0.94 | 245 (-29 %) | 55 |
| 30 | 8 | 21 | 0.97 | 265 (-24 %) | 55 |

Both angles fail the rule. Aligning the field to creases works as a mechanism (alignment near 1, fewer singular faces) but does not remove the cones at rims and loses more models than it closes. Reading: the rim strip of a thin plate is too narrow for a quad grid, a mesh-resolution problem, not a field-smoothness problem. The field track stops here (cause understood). Not tested: the position field at creases, and the patch-persistence bias for these arms.
