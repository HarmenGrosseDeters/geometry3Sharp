# Cross-disciplinary brainstorms: three briefs

Each brief is self-contained and meant for one session (Fable, or Opus at high effort).

These rules apply to all three:
- **Mode.** Read-only: no push, no PR, no comment on GitHub. Return the result as text.
- **Language.** English.
- **Licences.** Papers and textbooks are fine. Do not use code or documentation of GPL libraries (CGAL), Triangle or Triangle.NET.
- **Privacy.** Do not name or describe the owner's private CAD cases. Do not include local paths in the result.
- **Honesty.** Cite only sources you are sure of, with authors, year and venue. Mark every analogy as "transferable", "partly transferable" or "not transferable", with the reason. An honest "nothing transferable" is a valid result.
- **Hard constraints of the library.** Any proposal must respect them:
  - **Exact decisions.** Every geometric decision (orientation, intersection, inside/outside) uses exact or certified predicates on IEEE doubles. No tolerance-based decisions in the topology.
  - **Determinism.** The same input gives a bit-identical output: serial equals parallel, and the result is independent of thread count and input order where the API promises it.
  - **Scale invariance.** A uniform scaling by 2^k gives a bit-identical scaled result.
  - **Bounded effort.** A global, deterministic work budget. When the budget is hit, the result reports that it is not clean; it never fails silently.
  - **Provability.** Prefer methods with a correctness argument. A heuristic is acceptable only if its failure is detected and reported.
- **Output.** Return these sections:
  1. A restatement of the problem in your own words.
  2. A table of analogies from other fields (biology, chemistry, physics, mathematics, materials science, operations research, others). For each: the field, the concept, the source, how it maps to our problem, and its transferability with the reason.
  3. Your top 1–3 proposals in detail: the mechanism, why it fits the constraints, an upper bound or complexity, risks, and what a first measurement or prototype must show.
  4. Open questions.

---

## Brief 1: Rounding an exact mesh to floating point without breaking its topology

**Context.** A library computes mesh booleans (union, difference, intersection) exactly. The result's vertices are exact rational or implicit points, which are intersections of input planes and segments. The output, however, must be a triangle mesh with IEEE double coordinates. Rounding each vertex to the nearest double can create defects that the exact result does not have:
- self-intersections, where triangles pass through each other after rounding;
- degenerate triangles of near-zero area;
- inverted orientation;
- touching parts that were separate.

**What is done today.** After rounding, a local repair applies edge contractions, flips and tiny vertex moves, each move bounded by a maximum displacement of about 1e-5 of the diagonal. Every edit is checked with exact predicates on the doubles. A global budget (pair tests, evaluations) bounds the effort. The repair has no guarantee: it can stop at its budget with defects left, and then reports the result as not clean.

**Where it fails (measured).**
- **Dense clusters.** Many exact vertices fall within a few ulps of each other, for example where several near-parallel surfaces meet. The local search churns and reaches its budget.
- **Ulp shells.** When a solid is subtracted from a copy of itself shifted by a few ulps, the exact result is a shell a few ulps thick, with hundreds of thousands of pieces. It cannot be represented in doubles. Removing it is the current rule; repairing it first wastes the whole budget.
- **Unions of nearly coincident surfaces.** One stand-in stops at its budget with 76,820 degenerate triangles left.

**Known theory.**
- 2D snap rounding (Hobby; Greene and Yao; Guibas and Marimont; Halperin and Packer) is practical and has guarantees.
- In 3D, rounding while preserving topology is provably possible (Fortune 1999; Devillers, Lazard and Lenhart), but the known constructions blow up the output, polynomially and impractically.
- Iterated snap rounding variants (Valque and Lazard 2025) are practical but come without a guarantee.

**The question.** Given an exact embedded triangle mesh (closed, manifold, non-self-intersecting), find positions on the double lattice for all vertices that:
1. keep the combinatorial structure, or change it only by local, well-defined operations such as merging vertices that coincide on the lattice, collapsing edges below resolution, or removing components below resolution;
2. keep the embedding valid: no intersections, consistent orientation;
3. move every vertex by a bounded amount (a few ulps, or a small multiple of the rounding unit);
4. use effort close to linear in the size of the mesh, in practice.

If no such position exists, the method should detect that locally and say what minimal change of topology is needed.

**Where to look (suggestions, not limits):**
- Mathematics: lattice reduction, nearest-lattice-point and closest-vector problems (Babai, LLL); integer programming with geometric constraints; discrete topology; rigidity theory.
- Chemistry and biophysics: molecular mechanics and energy minimization under steric constraints; protein structures on lattices (HP models); conformational search that avoids self-intersection.
- Polymer physics: self-avoiding walks and chains on lattices; excluded-volume constraints; knot invariants that must be preserved.
- Materials science and crystallography: placing atoms on lattice sites while keeping bond topology; defect formation and annealing.
- Physics: constrained relaxation, contact mechanics, collision response with guaranteed non-penetration (e.g. incremental potential contact).

**Specific sub-questions:**
- Is there a local certificate that proves a cluster can be rounded without defects, or that it cannot?
- How do other fields bound the work of resolving dense local conflicts?
- Is there a formulation where the order of processing does not matter? That matters for determinism.

---

## Brief 2: Neighbour search among long, thin, uniformly slanted triangles

**Context.** The mesh-boolean pipeline first finds all candidate pairs of triangles whose bounding volumes overlap, then tests each pair exactly. The tools are axis-aligned bounding-box (AABB) trees, an outlier-box partition for a few long triangles among many short ones, and hub-star decomposition, which pairs the triangles of a high-valence vertex fan by angle instead of by box.

**Where it fails (measured).** These are meshes where nearly all triangles are long, thin strips at a common slant:
- fan-capped cylinders rotated off-axis: 128k triangles, each a long strip;
- two tilted cylinders;
- a rotated box with a cylinder attached at its rim.

In these meshes 99.98–100 % of all triangles are long strips, so outlier methods do not apply. The median triangle is itself long. The AABB of a slanted strip is mostly empty space, and the internal nodes of the tree are world-axis boxes that protrude across the slanted geometry. As a result the pair search stays about quadratic: up to 230 million box-pair tests at 128k triangles, and 9–19 s for the candidate search alone. A test that prunes with tighter per-axis bounds reduced the work by 11–27 % but made the wall time 8–43 % slower, because each node test costs more.

**Planned options, not yet decided:**
- an oriented-bounding-box (OBB) tree;
- a PCA frame per mesh region: rotate into the principal frame and use AABBs there.

**The question.** Find a broad-phase method for sets of n triangles in 3D that:
- finds every pair whose triangles actually intersect or touch (no false negatives; false positives are allowed and filtered exactly);
- grows close to linearly in n plus the number of true pairs, even when every triangle is long and thin (aspect 100–10,000) and the orientations are similar but not identical, including meshes with several dominant directions;
- is deterministic, and scale- and rotation-robust (works for every orientation, not only axis-aligned ones);
- has a low constant: in our measurement, a tighter but costlier node test made things slower.

**Where to look (suggestions, not limits):**
- Physics and chemistry, molecular dynamics: neighbour lists for rod-like and anisotropic particles (spherocylinders, liquid crystals, polymers); cell lists in rotated or nematic-aligned frames; Verlet lists with orientation.
- Astrophysics and plasma physics: anisotropic n-body methods; field-aligned grids (flux-aligned coordinates in fusion plasma simulation).
- Computational biology: contact detection for filaments (actin, microtubules, DNA), fibre networks.
- Mathematics and computational geometry: capsule or line-swept-sphere hierarchies; k-DOPs; slab and sweep methods in rotated frames; locality-sensitive hashing for segments.
- Robotics and graphics: continuous collision detection for cloth and hair (strand-strand contact), the closest analogue in practice.

**Specific sub-questions:**
- What do molecular dynamics codes do when all particles are long rods with a nematic order parameter near 1?
- Is there a frame choice (per cluster, data-driven) under which AABBs of slanted strips become tight, with a cost model that predicts when it pays off?
- How do strand-contact methods in hair and cloth simulation avoid quadratic work?

---

## Brief 3: Overlap-free decomposition of the mitered offset of a non-convex polyhedron

**Context.** A library computes the mitered offset of a closed triangle mesh, outward, inward or both sides, at distance d. Edges and vertices get sharp miter extensions, clamped by a miter limit, instead of rounded ones. The offset solid is built as an exact union (mesh boolean) of per-element pieces:
- a prism per face (the face swept along its normal by d);
- a wedge per edge (filling the dihedral gap);
- a corner polyhedron per vertex (filling the gap at the vertex).

For robustness, corners currently carry an overlap slab into the neighbouring pieces. That inflates the union's input: corner pieces cause 73–90 % of all pieces in the union's arrangement, and the overlap slabs alone 42–46 %. The union dominates the runtime.

**What has been found.**
- At strictly convex vertices, the corner can be restricted to the vertex's Voronoi cone: the set of directions q with dir_e·q ≤ 0 for every incident edge e. That piece is interior-disjoint from all face prisms and edge wedges. With exactly shared vertex coordinates, the duplicate walls cancel and the slabs vanish.
- At mixed vertices (some reflex edges), the same construction appears to carry over.
- At saddle vertices (Gaussian curvature < 0), the Voronoi cone is only the point {0}. No corner is needed for the Euclidean band up to distance d, but dropping it removes miter fill above d, which changes the offset's shape.
- Measured shares on three targets: strictly convex corners make up only 6–47 % of corners, and saddles up to about 70 % on a wavy sheet.

**The question.** For a non-convex polyhedral surface (closed manifold, or open with rims) and a mitered offset with a miter limit:
- What is a decomposition of the offset solid into convex or simple pieces that are interior-disjoint (no overlap) and conforming (shared walls match exactly), so that the union is pure gluing, including at mixed and saddle vertices?
- What is the right definition of the miter fill at a saddle vertex, so that it is consistent with edges and faces, preferably unique, and as small as possible?
- Can the pieces be built from a small set of shared points, computed once, so that walls coincide exactly in floating point?

**Where to look (suggestions, not limits):**
- Materials science and crystal physics: the Wulff construction (crystal shapes as intersections of half-spaces; sums of support functions); crystal growth and facet evolution at concave and saddle-like junctions.
- Mathematics: Minkowski sums of non-convex polyhedra; mixed volumes; normal fans and normal cycles of non-convex polyhedra (Federer, Fu; Cheeger, Müller and Schrader); straight skeletons in 3D; the Steiner formula and its non-convex generalizations.
- Chemistry: solvent-accessible and solvent-excluded molecular surfaces (Connolly; Richards); power diagrams and alpha shapes (Edelsbrunner) for unions of balls, with exact, overlap-free decompositions.
- Physics: wavefront propagation and eikonal equations (an offset is a wavefront at time d); shocks and caustics at concave regions; Huygens' principle with polyhedral wavefronts.
- CAD and solid modelling: offsetting by unions of face, edge and vertex primitives (Rossignac and Requicha 1986); boundary evaluation of Minkowski sums (Campen and Kobbelt 2010).

**Specific sub-questions:**
- In the normal-cycle or normal-fan view of a non-convex polyhedron, what object plays the role of the vertex normal cone at a saddle, and what does it suggest for the miter fill?
- Does the Wulff construction, or the support-function sum, give a canonical mitered offset with a natural overlap-free cell decomposition?
- Do molecular-surface algorithms decompose unions into conforming pieces in a way that would carry over to polyhedral primitives?
