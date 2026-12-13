# Fast intersection-free deformation and remeshing: literature and cross-discipline ideas (research track 4, 2026-12-13)

**Status:** literature study, no library code, no runner run. Papers and abstracts only; no GPL code (CGAL and others) was read. Numbers
come from existing repo measurements ([SelfIntersectionBenchmark README](../../benchmarks/SelfIntersectionBenchmark/README.md), entries c, e, f, g, h).
Citations marked "(not re-fetched)" are from memory and need a check before they go into `docs/sources/`; the others were checked in the review of this note.

## 1. Result in short

1. **Two different baselines.** The remesher guard (`PreventSelfIntersections`) already runs exact pair tests behind a hash grid and a filter.
   Its cost is the number of candidate pairs, and two thirds of the pairs share a vertex and need an exact test anyway. A per-vertex margin or
   Verlet skin can save at most 5 to 10 % there: the pair tests without a shared vertex cost 5 to 14 % of the check (entry e), and a perfect
   candidate list at most 25 to 30 % of it (entry h), realistically below 10 %. **That lever is closed; do not reopen it.**
2. **ARAP (`ArapMeshDeformer`) has no intersection guard at all.** A guard for it competes with a *global* sweep (`MeshSweepCollision`: every
   vertex-triangle and edge-edge pair over a path), not with a local pair test. Here a per-vertex margin can remove most of the work, because
   most vertices are far from every other sheet. This is the track's real opening.
3. **The one lemma everything rests on** (section 3): if every vertex moves less than half the distance of every stencil it belongs to, no
   contact can occur. Offset Geometric Contact (OGC, SIGGRAPH 2025) is this lemma with a per-vertex truncation and a refresh when 1 % of the
   vertices have used their bound. It reports 9x to 343x over IPC variants, with no CCD and no global line search.
4. **Recommended spike (section 6):** a vertex clearance bound for ARAP drags, certified at the end by one exact
   `MeshRepairMetrics.HasSelfIntersections`, against the baseline "solve, then `MeshSweepCollision` over the path". Kill rule below, with the
   probe validation Harmen asked for on 2026-12-13.
5. **Cross-discipline ideas** rank as: kinetic certificates and Verlet skins (same lemma, better refresh rule), ORCA half-spaces (fixes the stall
   at contact), air meshes (an exact `Orient3d` end certificate with no broad phase, but needs an exact conforming tet mesher), cell vertex
   models (weak fit).

## 2. What exists in the library

- `ContinuousCollision` and `MeshSweepCollision` (docs/design/CCD.md): conservative CCD per pair, broad phase by sub-step box trees, `toi` over a
  linear path. `NoCollision` is a proof. Used by benchmarks only (`CcdBenchmark`, `RemeshQualityBenchmark`); no deformer calls it.
- `Remesher.PreventSelfIntersections`, `Reducer.PreventSelfIntersections`: exact stack (grid, `TriangleTriangleFilter`, exact test).
- `MeshRepairMetrics.HasSelfIntersections`: the exact global check (vertex-star join), usable as an end certificate.
- `ArapMeshDeformer`: Procrustes start (#2683) and an energy-safeguarded Anderson acceleration (#2688). That guard protects the energy, not
  the embedding. `Compute(handles, initialPositions)` takes a start, which fits a path of steps.
- Prior work in the repo that this note does not repeat: the patch certificate (stopped), the clearance filter and Verlet lists for the remesher
  (stopped, entries e and h), the per-pair CCD speed (done).

## 3. The displacement lemma (the core of ideas 1, 3 and 4)

Let a stencil be a pair of non-adjacent features: vertex-triangle, or edge-edge. Let d_s be its distance at the reference positions. The distance
of a point to a triangle, and of two segments, is 1-Lipschitz in the displacement of the primitives' vertices.
- If every vertex x of the stencil moves by at most b_x, the distance after the move is at least d_s minus (the largest b_x of the first
  primitive plus the largest b_x of the second).
- Choose b_x = gamma * min over the stencils containing x of d_s, with gamma < 1/2 (OGC uses 0.45). Then the sum is below d_s: the distance stays
  positive for every non-adjacent stencil, so no two non-adjacent features meet.
- It needs no CCD and no time parameter, and it holds for any path from the reference to the end point, not only a linear one.
- **Adjacent features are not covered.** Two triangles that share an edge can fold over without any distance going to zero. A local check of
  each moved vertex's star (orientation of the one-ring, the existing shared-vertex tests of `TriangleTriangleFilter`) stays necessary.
- **The stencil set must be complete.** A vertex bound from the nearest triangle alone is not enough: a triangle vertex u far from every other
  vertex can move far while a vertex v sits near the triangle's interior. Each vertex needs the distances of its incident faces and edges to
  non-incident vertices and edges as well. OGC's bound (its eq. 21, relaxation factor 0.45 in the experiments) covers the full stencil, as the review of this note
  confirmed from the paper. The spike still checks our version with random and adversarial bounded moves against the exact oracle.
- Rounding: distances computed in doubles carry a relative error near 1e-15. With gamma = 0.45 the 10 % slack absorbs it unless d_s is below
  about 1e-14 of the coordinate scale; then b_x = 0 (the vertex is frozen) or the pair goes to the exact path. The bound is degree 1 in the
  coordinates, so 2^k scaling must stay bit-identical.

## 4. Ranked ideas

| # | Idea | Source | Gain here | Mapping to our exact stack | Risk |
|---|---|---|---|---|---|
| 0 | Speculate, then verify: solve ARAP unguarded, run `MeshSweepCollision` over the path, take `toi` | IPC line search (Li 2020), speculative CCD | baseline, exists | all exact already | none |
| 1 | Per-vertex clearance bound with truncation and rare refresh | OGC (Chen et al. 2025), Bridson et al. 2002 | most vertices skip all pair work | bound in doubles with slack; end certificate by `HasSelfIntersections`; star check by the existing shared-vertex tests | stalls near contact |
| 2 | Kinetic certificates, Verlet skin: expiry time per stencil, rebuild when the skin is used up | Basch, Guibas, Hershberger 1999; Verlet 1967 | better refresh rule than "1 % exhausted"; reuse of broad phase across frames | candidates are boxes inflated by the skin; any superset is allowed, results unchanged | list upkeep |
| 3 | Half-space (separating plane) bounds instead of a ball | ORCA (van den Berg et al. 2011) | no stall when sliding along a surface | plane through the closest feature, side test is an `Orient3d` sign | more bookkeeping |
| 4 | Air mesh: tetrahedralise the empty space, keep every tet positive | Müller, Chentanez, Kim, Macklin 2015 | end certificate with no broad phase | exact `Orient3d` per air tet; needs a conforming exact exterior tet mesh (exact CDT, parked) | high, locking |
| 5 | Conservative advancement per vertex | Mirtich 1996 | same as 1 for linear paths | same lemma; already in the clearance note | low |
| 6 | Cell vertex model contacts (local contact, T1 events) | Fletcher et al. 2014 | weak | does not apply: prevents nothing between sheets | low value |

Rows 5 and 6 are listed for completeness; they are not recommended.

## 5. The ideas in more detail

**Idea 0, the baseline.** A drag of K frames is K ARAP solves and K sweeps, or one sweep per K frames with a bisection on `toi`. What is not
known is the share of the sweep in the total, and how many candidate pairs it passes for a typical drag. The first measurement of section 6
answers this before any design.

**Idea 1, clearance bounds (OGC).** OGC truncates each vertex's displacement to its own bound, so a vertex near a contact is slowed and distant
vertices move freely. It refreshes the bounds when 1 % of the vertices have used theirs. It states a limit: with few contacts and high
speeds, convergence is slower than IPC's line search. For ARAP the truncated iterate is not a descent step of the energy, but the energy-safeguarded
Anderson step already discards candidates that raise it, so a truncation can be one more safeguarded candidate.
- A handle that is dragged *through* the mesh has no feasible target. The honest result is "stopped at contact": the largest feasible
  fraction of the path, as `toi` gives it. The API should report that status; it must not report `Success`.

**Idea 2, kinetic certificates and skins.** A kinetic data structure keeps a set of certificates and an event queue ordered by failure time. For a
displacement-bounded motion the failure time of a stencil is the iteration at which the sum of the two largest bounds reaches d_s. Molecular
dynamics does the same with a skin: a neighbour list is built with radius r + skin, and rebuilt when the largest displacement exceeds skin/2.
- This is the right frame for the sweep's broad phase, which today rebuilds its sub-step trees per call. Reuse across the frames of one drag
  is the lever; README entry h bounds a perfect list on the remesher at 25 to 30 % of the check, which is the ceiling for the broad phase there.

**Idea 3, half-spaces.** The isotropic ball of idea 1 goes to zero as a vertex slides along a close surface. ORCA gives each agent one linear
constraint per neighbour (a half-plane in velocity space, found from the neighbour's relative position and radius) and solves a small linear
program per agent, in parallel and reciprocally. The mesh analogue: one half-space per stencil, normal along the closest feature direction, so
tangential motion stays free. It is also the form that maps to an exact test: the side of a vertex against a plane through the feature is an
`Orient3d` sign.

**Idea 4, air meshes.** Müller et al. tetrahedralise the empty space between objects once, with the objects' vertices as tet vertices. Every
air tet gets the constraint that its signed volume stays non-negative; an inverted tet is a collision, found with no broad phase. The paper
maintains the mesh by flips and edge removals only in air. The orientation constraints keep the state collision-free (the paper's section
4.2); the limit is locking of the air mesh under large relative rotation, which flips alone do not prevent.
- With positive orientation of all air tets at the end and a fixed outer box, the air mesh is a locally injective map of a fixed domain, and
  the surface cannot cross itself. This is an exact end certificate: `Orient3d` per tet.
- It needs a conforming exterior tet mesh with the surface exact. `MeshTetrahedralization` meshes an alpha wrap; the exact CDT is parked
  ([EXACT_TET_QUALITY_2026-12.md](EXACT_TET_QUALITY_2026-12.md)). Park until that exists.

**Idea 7, origami layer ordering: not covered.** The track brief names it. Layer ordering of a folded sheet (which layer lies above which, a
consistency problem on a flat-folded pattern) is a global combinatorial check on a different object; no reading was done for this note.

**Idea 6, cell vertex models.** Epithelial vertex models avoid overlap by construction: an edge that gets shorter than a threshold undergoes a T1
topology change, and all contacts are between neighbours in a fixed cell graph. For a surface mesh the same trick would be to merge sheets
that touch, which is a Boolean, not a guard. The transferable part, that all checks are local to a graph neighbourhood, is already used.

## 6. Spike proposal: vertex clearance bound for ARAP drags

**Question.** For an ARAP drag of K frames, is a clearance-bound guard, certified once at the end by the exact check, at least 30 % faster in
wall time than the baseline (solve, then `MeshSweepCollision` per frame), with the same final positions and `toi`?

**Build (probe, no library change).** In a benchmark project: (a) compute b_x with the stencil lemma from `TriangleHashGrid` queries (incident
faces and edges against non-incident vertices and edges); (b) between ARAP iterations, truncate each free vertex to its bound; (c) refresh the
bounds when 1 % of the vertices are exhausted; (d) at the end run `HasSelfIntersections` and the star check. Procedural inputs only.

**Cases.** A long thin plate bent by two far handles (mostly far from contacts); a bumpy sphere dented against its far side; two parallel plates
with a 1e-3 gap squeezed (negative control: no gain expected); a handle dragged through its own mesh (must stop at contact, not succeed).

**Probe validation (all three before a kill counts).**
1. *The probe matches master.* With the guard off, the probe's ARAP result is bit-identical to master's, and its baseline sweep gives the same
   `toi` and candidate-pair count as `MeshSweepCollision` run directly. With the guard on, every final state passes the exact oracle. A single
   failure is a bug in the bound, found and fixed, not a kill.
2. *A profile explains the time.* `dotnet-trace` (cpu sampling) splits the baseline into ARAP solve, tree build, tree queries, narrow-phase CCD,
   and the guard into bound queries, truncation and refresh. The share of the sweep in the baseline must be known before any ratio is read.
3. *A procedural case with a known gain.* Two plates 100 edge lengths apart, only one deformed: the predicted refresh count is one, and the
   probe must show it. If it does not, the probe is wrong and the spike is not killed.

**Kill rule.** Stopped if, after the three checks, the guard saves less than 30 % of the baseline's wall time on the plate and sphere cases,
or if more than 5 % of vertices sit at a zero bound for most iterations on them. The report says "stopped, cause understood" or "not
understood"; the second means the probe is re-checked first. Soundness is never traded: no case may end in an intersecting state.

**Also required if it becomes a feature.** Invariance over `Similarity.All()` (2^k scales bit for bit), a reuse test, a determinism test (the
nearest queries are read-only, so parallel equals serial by construction, but it needs a test), and a status for "stopped at contact".

## 7. What this track does not recommend

- Another candidate-list or clearance variant for the remesher guard (entries e, g, h: below 10 %).
- A barrier energy (IPC proper): it needs a solver rewrite around ARAP's local/global iteration, and Zheng, Luo and Li (2025) report ill-conditioned barrier
  systems and time-of-impact locking as bottlenecks of IPC.
- Air meshes before an exact conforming exterior tet mesher exists.

## 8. Sources (papers only; none ported)

- M. Li, Z. Ferguson, T. Schneider, T. Langlois, D. Zorin, D. Panozzo, C. Jiang, D. Kaufman, *Incremental potential contact: intersection- and
  inversion-free, large-deformation dynamics*, ACM TOG 39(4), 2020, doi:10.1145/3386569.3392425 (not re-fetched).
- A. H. Chen, J. Hsu, Z. Liu, M. Macklin, Y. Yang, C. Yuksel, *Offset Geometric Contact*, ACM TOG 44(4), 2025 (summary read).
- J. Zheng, Z. Luo, M. Li, *Robust and Efficient Penetration-Free Elastodynamics without Barriers*, arXiv:2512.12151 (abstract read).
- M. Müller, N. Chentanez, T.-Y. Kim, M. Macklin, *Air meshes for robust collision handling*, ACM TOG, SIGGRAPH 2015,
  doi:10.1145/2766907 (preprint abstract and sections 3.3 and 4.2 read).
- B. Wang et al., *A large-scale benchmark and an inclusion-based algorithm for continuous collision detection*, ACM TOG 40(5), 2021; D. Belgrod
  et al., *Time of impact dataset for continuous collision detection and a scalable conservative algorithm*, arXiv:2112.06300 (both already
  in docs/sources).
- J. van den Berg, S. J. Guy, M. Lin, D. Manocha, *Reciprocal n-body collision avoidance*, Springer Tracts in Advanced Robotics 70, 2011,
  doi:10.1007/978-3-642-19457-3_1 (search result only).
- J. Basch, L. J. Guibas, J. Hershberger, *Data structures for mobile data*, J. Algorithms 31(1), 1999. L. Verlet, *Computer
  experiments on classical fluids*, Phys. Rev. 159, 1967.
- R. Bridson, R. Fedkiw, J. Anderson, *Robust treatment of collisions, contact and friction for cloth animation*, SIGGRAPH 2002,
  doi:10.1145/566570.566623.
- D. Harmon, E. Vouga, R. Tamstorf, E. Grinspun, *Robust treatment of simultaneous collisions*, ACM TOG 27(3), 2008, doi:10.1145/1360612.1360622
  (listed for the contact treatment only; its relation to half-space bounds was not checked). *Asynchronous contact mechanics* (2009) is a separate paper.
- B. Mirtich, *Impulse-based dynamic simulation of rigid body systems*, PhD thesis, UC Berkeley, 1996 (conservative advancement; cited in
  [RESEARCH_REDUCER_REMESHER.md](../design/RESEARCH_REDUCER_REMESHER.md)).
- K. Smith, S. Schaefer, *Bijective parameterization with free boundaries*, ACM TOG 34(4), 2015, doi:10.1145/2766947 (step bounds that keep a
  map injective; related, not used here).
- A. G. Fletcher et al., *Vertex models of epithelial morphogenesis*, Biophys. J. 106, 2014.
- Titles only, not read: *Fast GPU-based two-way continuous collision handling* (arXiv:2211.04045), *GIPC* (arXiv:2308.09400), *PaMO* (arXiv:2509.05595).
