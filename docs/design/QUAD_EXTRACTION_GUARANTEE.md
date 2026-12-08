# Quad extraction with a closure guarantee: design note (R2 of #2338, 2026-12-07)

Status: option A (narrowed) implemented as a fallback, section 8 (owner decision 2026-12-07); the design below is unchanged. Scope: the face extraction of
`QuadRemesher` (stage 2, `Extract`, `BuildFaces` and its repairs), issues #2338 and #2339.

## 1. The problem

`QuadRemesher` reports `Success` for a closed input only if the result is closed as polygons and as triangles (#2338 R1). The guard
makes the failures honest (#2353). It does not make them rarer. Lane B2 measured three failure modes, all of one property: the graph of the
position field is not a locally embedded planar graph.

- **M1, missing links.** Neighbouring lattice clusters get no unit link, so several quads merge into one face of more than
  `MaxFaceSides` sides, which `BuildFaces` drops. The reduced plate with tie flip seed 1 drops faces of 12, 8 and 8 sides.
- **M2, folded faces.** A traced loop faces away from the vertex normals and is dropped (plate seeds 3, 6 and 8 once M1 is repaired).
- **M3, a closed polygon mesh that does not triangulate closed.** A face is folded over an edge that two other faces share, so every
  ear is blocked, `DPolyMesh.ToDMesh3` cuts that edge anyway and `DMesh3` refuses the triangles. Found on master in sweeps of the
  fuzzer's procedural inputs: the refined run of `profile 16 2` with `PreserveCreases` (1 of 1360 runs), and first runs on refined
  copies of `torus 4 0` and `torus 4 1` (2 of 147 inputs at 21 settings each; `QuadRemesherTriangulatedResultTests`).

The result depends on tie-breaks of an equal input. On the reduced plate, 2 of 9 valid triangulations of the same exact faces close
(#2338). Remesher → QuadRemesher depends on the triangle order (#2339; on master 44e1dc41 the wedge and twin-box tie flips all close).
Local repairs (a degenerate pre-pass, coplanar Lawson flips, ear-clip splits of oversize faces) each moved the failures to other
inputs (the table of #2338).

## 2. What the extraction does today (the library search)

- `Extract` merges mesh vertices whose position-field offset is zero (union-find) into clusters, one per lattice point. It links
  clusters whose offset is one lattice unit (`SlotOffset`, filtered by `MismatchLimit`). `CleanupGraph` collapses short edges and
  removes valence-2 vertices.
- `BuildFaces` sorts the neighbours of each vertex counter-clockwise in its tangent plane (a **rotation system**) and traces every
  directed edge to the face on its left. It then drops loops with more than `MaxFaceSides` sides and loops that face away from the
  normals, and splits vertices whose kept faces form several fans.
- The repairs re-run `BuildFaces` on variants of the graph: `TryPlanarize` removes crossing links, `SurfaceRotationRepair` replaces
  the neighbour order at bad loops by surface directions. Each is kept only if it drops fewer faces.
- Stage 3B (`QuadFlowRepair`, `PureQuads`) already builds an integer offset per triangle edge with the frame transitions, detects
  inverted triangles of that integer map exactly (`det(D0, D1)` of small integers) and extracts quads from it. It runs on closed
  meshes without `PreserveCreases`, and falls back on 11 to 20 % of its gate runs because of folds (QUAD_REMESHING.md 4.4, 4.4a).

**Key observation.** Tracing faces from a rotation system always gives a closed orientable surface: every directed edge lies in
exactly one face (the Heffter-Edmonds rotation principle; Mohar and Thomassen, *Graphs on Surfaces*, 2001, section 3.2). The holes
do not come from the tracing. They come from the two drop rules (size, facing), which turn a face that is valid topologically but bad
geometrically into a hole. M3 is the same thing one level down: the face is kept, but its triangulation is not.

## 3. The invariant

A result of a closed input is acceptable when the extracted graph G with its rotation system satisfies:

1. **I1, embedded.** In the local chart of every vertex (its lattice frame), the links of the vertex leave in distinct directions, in
   the cyclic order of the rotation system, and no two links of the 1-ring cross.
2. **I2, small faces.** Every traced face has 3 to `MaxFaceSides` sides.
3. **I3, oriented.** Every traced face has positive area against the normals of its vertices.
4. **I4, triangulable.** Every face triangulates by `DPolyMesh.ToDMesh3`'s rule without a cut on an edge of the mesh.

I1 to I4 together give a closed polygon mesh whose triangulation is closed. I1 makes the faces simple polygons in their charts. The
rotation system makes the faces cover every directed edge once. I2 and I3 remove the drop reasons. I4 removes M3. None of them gives
the right genus or a faithful surface by itself: that stays the job of the position field (section 6, risk 2).

## 4. Option A: enforce the invariant while linking (an embedded-graph extraction)

Changes to the extraction only. Field, position field and the stage 3B flow stay as they are.

- **A1, linking in a canonical order with an exact crossing test.** Candidate unit links are inserted in a fixed order (mismatch,
  then the cluster ids). A link is accepted only if it keeps I1. The test runs in integer lattice coordinates (the `dq, dt` offsets of
  `SlotOffset` are integers), so the crossing test is exact without new predicates. Near a singularity the chart has a transition,
  and the test uses the frame of the link's lower endpoint, as stage 3B does. Today's `TryPlanarize` (remove crossings after the
  fact) becomes a check that never fires.
- **A2, splitting oversize faces in the chart (M1).** A face with more than `MaxFaceSides` sides is split along a lattice diagonal
  that lies inside the face in its chart and is not yet an edge of the mesh. This is the ear-clip split B2 measured (6 of 9 plate
  seeds closed), now inside an embedded graph, so a split cannot cross a link.
- **A3, resolving folded faces by merging (M2).** A face that fails I3 loses its shortest link: the face merges with a neighbour,
  and A2 splits the merged face again if it is too large. Each round removes a link, so the loop ends after at most E rounds. A face
  that is still folded when its links are used up stays a reported failure (`NoFaces` with its reason): the guarantee is closure,
  not success on every input.
- **A4, a triangulability check (M3).** Each face is checked with `ToDMesh3`'s rule against the mesh's edges while it is created. A
  blocked face is split by A2 at another diagonal, or gets a centre vertex (a star; always triangulable when the face is star-shaped
  in its chart, which I1 and I3 give).

**Mode.** Run A only where today's extraction fails, as the refined retry does: a result that is closed today stays the same bit for
bit, and every hash pin keeps. A default-on replacement would move every pin and needs a separate owner decision.

**Upper bound.**

| part | library lines | tests |
|---|---|---|
| A1 linking with the chart test | 200-300 | crossing test unit cases, exact in integer offsets; the I1 checker as a test oracle |
| A2 split in the chart | 100-150 | oversize faces of the plate seeds |
| A3 fold merge with its bound | 100-150 | plate seeds 3, 6, 8 (M2) |
| A4 triangulability during creation | 50-100 | the M3 profile, the folded dart of `QuadRemesherOpenReasonTests` |
| wiring as a fallback path, statuses | 50 | reuse, invariance over `Similarity.All()`, determinism (serial) |
| total | **500-750** | **400-600**; 3 to 5 working days |

- **New stages:** one (the fallback extraction). It reuses `PolyGraph`, `BuildFaces`'s tracing, `SlotOffset` and the closed guard.
- **Acceptance (proposal):** the plate seeds 0 to 8 and the #2339 wedge and twin-box tie flips close; the 1360-run sweep gives no
  silent open result and no more `NoFaces` than master; every existing pin keeps; each new test at most 5 s.

## 5. Option B: QEx-style extraction from an integer-grid map

QEx (Ebke, Bommes, Campen, Kobbelt 2013) extracts a quad mesh from an **integer-grid map**: a seamless parametrization whose integer
iso-lines form the quads. It traces those iso-lines through the triangles across the transition functions, sanitizes the map so the
extraction needs no tolerance thresholds, and has a strategy for common local fold-overs. Where other methods leave holes,
non-quad polygons or no output, it can produce an all-quad mesh. Ebke, Schmidt, Campen and Kobbelt 2016 make the parametrization
route interactive on high-resolution models. The public reference implementation, libQEx, is GPLv3: approach from the papers only,
never its code.

- **What the library has.** Stage 3B's integer offsets per edge with transitions and the exact inversion test are most of an integer
  map's discrete side. The library has no global seamless parametrization solve (the Mixed-Integer Quadrangulation of Bommes,
  Zimmer and Kobbelt 2009, or quantization).
- **What it would take.** A seamless map solve (mixed-integer, or 3B's flow extended to positions), the iso-line tracer with exact
  orientation tests of integer points against parameter triangles (`AdaptivePredicates.Orient2d` suffices), the face tracer, and
  boundaries and creases as map constraints (3B supports neither today).
- **Upper bound:** 2000-4000 library lines, 3 to 5 new stages, 3 to 6 weeks. Tests: the stage 3B gate runs, the plate and #2339 seeds,
  the fuzzer sweep, invariance (the map's integer data is exact; the solve is not bit-stable under rotation).

## 6. Risks

1. **A changes faces where it runs.** A fallback run gives other faces than today's dropped-face result. That is a result where today
   there is a `NoFaces`, so no pin moves, but the fallback's quality (quads share, irregular vertices) needs its own measurement.
2. **Closure is not faithfulness.** A closed result can have the wrong genus or cover a region twice where the position field folds.
   The coverage guard (#2227) and the Euler check of the tests stay necessary. Neither option proves faithfulness; B comes closer,
   because a valid integer-grid map is a cover of the surface by construction.
3. **Termination of A3.** It is bounded by the link count, but merges near a singularity can cascade into large faces. A2 then has to
   split them. Measure the face-size distribution on the plate seeds before building A3.
4. **B's dependency on a fold-free map.** QEx tolerates local fold-overs only. Stage 3B's integer map still has folds on 11 to 20 % of
   its gate runs, so B inherits that rate until the map solve improves. That is a separate project (the 3B fold diagnosis:
   QUAD_REMESHING.md 4.4).
5. **Order dependence (#2339).** A canonical link order (A1) removes the dependence on the input's triangle order inside the
   extraction. It does not remove the dependence of the cross and position fields on tie-breaks. The #2339 seeds measure how much of
   it is left.

## 7. Recommendation

**Option A as a fallback extraction, behind a measurement gate.** It addresses M1 to M3 where they arise, reuses the graph and the
tracing, keeps every output that is closed today bit for bit, and costs about a week. First step (half a day, no library change): an
I1 to I4 checker as a test oracle, run over the plate seeds, the #2339 seeds and the sweep, to count which invariant breaks first per
failure. If I1 (crossings) explains most of them, A1 alone is the first PR.

**Option B: parked.** It is the route with the stronger guarantee in the literature, but it needs a seamless map solve the library
does not have, and its weak point (fold-overs of the map) is the one stage 3B has not solved. Revisit it if the pure-quad map's fold
rate drops, or if pure quads become the main product.

How others solve it: field-aligned extraction (Jakob et al. 2015) is heuristic with clean-up; guaranteed extraction comes from
integer-grid maps (QEx 2013, Ebke et al. 2016). Option A borrows the closure argument of rotation systems (Mohar and Thomassen) and
keeps the field-aligned pipeline.

## 8. Implemented: the fallback (owner decision 2026-12-07)

The owner approved option A narrowed by the checker of #2361: A2 and A3 first, then A4, and A1 only locally, never as a global rule at linking.

**Where it runs.** `QuadHoleFill` (`mesh_ops/QuadHoleFill.cs`) runs only at the backstop of the closed guard: where the extraction, its crossing and surface repairs and the refined retry all failed. It works on the open polygon result, not on the graph. A dropped face's loop is exactly a hole of the result, so this is the same split as A2 in the graph. It covers the `PreserveCreases` path too (171 of the 286 refusals on the inputs before #2326), and a result that closes without it is never touched (bit for bit, by construction).

**The steps.**
- **A2:** every hole (a loop of boundary edges, opposite in direction so the fill is oriented like its neighbours) is split into faces of at most `MaxFaceSides` sides. The chord is the most balanced diagonal of the loop projected on the plane of its Newell normal (taken relative to a vertex of the loop). The diagonal test is exact on the projected coordinates (`ExactPredicates.Orient2d`: the adaptive predicate inside its range `Expansion.InRange`, the double one outside); the projection itself is rounded. A loop that is not simple in that plane (a hole bent over an edge) takes the shortest chord whose two parts face the surface. Holes that touch at a vertex are cut apart where the walk comes back to a vertex of its loop.
- **A3:** a hole whose pieces would face away from the input surface (a folded face) is merged with the original face across one of its edges, at most `MaxMerges` (4) times, and split again.
- **A4:** a face that `DPolyMesh.ToDMesh3` skips, or that it cuts along an edge of the mesh, is split by a chord that is no edge.
- **Caps:** a hole above `MaxHoleSides` times `MaxFaceSides` (48 sides) is a region the extraction lost, not a dropped face, and is refused; that also bounds the split's O(n^3) work per chord. Above 64 holes or 64 A4 splits the result is refused as well (the work budget, below). The fallback does not run after a successful `PureQuads` repair (its faces are no quads).
- **A1:** not built. The checker showed that I1 breaks on about 8.6 % of the clusters of good and refused runs alike. The fallback's checks are the local guard instead.

**The checks.** The result is used only if all of these hold; otherwise the refusal stays, with its reason:
- closed as polygons and as triangles;
- manifold, with at most `MaxFaceSides` sides;
- the input's Euler characteristic;
- every new face faces the input surface nearest to its centroid;
- every vertex of the open result still used;
- area at most `MaxAreaRatio` (1.1) of the input's;
- coverage at least `MinOpenCoverage`.

The last three exclude a gross double cover, such as a pillow of two faces over one region. They do not exclude a local overlap of up to about 10 % of the area: the checks are combinatorial plus the area bound, and a new face is judged by the input normal at its centroid, not tested for overlap with its neighbours.

**Termination and work.** A result with more than `MaxHoles` (64) holes is refused before the first round. Every A2/A3 round fills a hole or merges it with one original face (at most 4 merges; a merge can cut a hole that passes a vertex twice into at most `MaxFaceSides` + 2 holes), so there are at most H + 4 (`MaxFaceSides` + 3) rounds for H holes. Every A4 round splits a face into faces of fewer sides, at most `MaxBlockedSplits` (64) rounds. Each round costs O(F) for F faces, and a split of a loop of n <= 48 vertices makes at most n - 3 chords, each found in O(n^3): the work is linear in F. On the sweep the fills that close used at most 5 holes and no A4 split.

**Results (`QuadHoleFillSweepTests`, Nightly, and the checker's baseline).**
- **The sweep of #2353:** 1360 runs; 1068 close without the fallback and are unchanged. The fallback closes 77 of the 292 refused runs (on the inputs before #2326, which changed the boolean output and with it the tie-flip inputs: 90 of 286), every one with the input's Euler characteristic and area of at most 1.1 of the input's. On the runs it closes, I2 and I4 on the result are 0, and so is I3 on the faces it made. The checker judges I3 independently of the fallback: a face's fan normal against the sum of the input normals near its vertices, each taken a quarter of the way to the centroid.
- **The reduced plate of #2338:** 4 of the 7 refused seeds close (0, 3, 4, 7; seeds 1, 2 and 5 stay refused). The #2339 wedge seeds 3 and 8 close too.
- **The M3 cases of #2353:** the refined profile and the refined `torus 4 1` close by A4.
- **The 215 runs still refused** (the breakdown was measured on the 194 refusals of the code before the hole cap and the relative Newell normals, on the inputs before #2326):
  - 102 have a hole that no chord splits. These are large holes, 7 to 177 vertices with a median of about 25: regions the extraction lost, not single dropped faces.
  - 46 have a hole that still faces away after 4 merges (M2).
  - 25 keep a vertex of two fans.
  - 12 would drop vertices, 5 would change the Euler characteristic, 3 have a face that cannot be split, and 1 is below the coverage bound.
- **Cost:** about 280 library lines. The fallback runs only on refused runs; the longest run of the sweep with it took 5 s under load.

## Sources

- W. Jakob, M. Tarini, D. Panozzo, O. Sorkine-Hornung, *Instant field-aligned meshes*, ACM TOG 34(6), 189:1-189:15, SIGGRAPH Asia 2015.
- H.-C. Ebke, D. Bommes, M. Campen, L. Kobbelt, *QEx: robust quad mesh extraction*, ACM TOG 32(6), SIGGRAPH Asia 2013,
  DOI 10.1145/2508363.2508372.
- H.-C. Ebke, P. Schmidt, M. Campen, L. Kobbelt, *Interactively controlled quad remeshing of high resolution 3D models*, ACM TOG 35(6),
  218:1-218:13, SIGGRAPH Asia 2016, DOI 10.1145/2980179.2982413.
- D. Bommes, H. Zimmer, L. Kobbelt, *Mixed-integer quadrangulation*, ACM TOG 28(3), SIGGRAPH 2009.
- B. Mohar, C. Thomassen, *Graphs on Surfaces*, Johns Hopkins University Press, 2001 (rotation systems).
- M. Botsch, L. Kobbelt, *A robust procedure to eliminate degenerate faces from triangle meshes*, VMV 2001; M.-C. Rivara, 1984
  (longest-edge bisection); C. L. Lawson, 1977 (max-min-angle flips): the local repairs B2 measured. They help but cannot carry
  the guarantee.
