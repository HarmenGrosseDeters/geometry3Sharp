# The mitered offset of geometry3Sharp: algorithm

Audience: a geometry programmer who does not know the code. This text explains the phases P0 to P7 of `MeshMiteredOffset`
(modes `Outward`, `Inward`, `DoubleSided`), names what each phase takes and gives, the rules that matter, and what is known
to go wrong. It does not replace the code and it does not replace [MITERED_OFFSET_STRATEGY.md](MITERED_OFFSET_STRATEGY.md),
which holds the corpus measurements and the ranked causes; this text is the map. It follows the format of the exact boolean
document (phases with contract, invariants, algorithm, failure modes, decisions). Phases are named by the function that
does the work; there are no line numbers. Claims taken from a design note or an issue comment and not re-checked against
the code are marked (unverified). Issue numbers refer to the repository's issue tracker; "run" means a measurement quoted in
that issue.

Conventions. All geometry of the offset is built in a normalised working frame (P0). `d` is the offset distance in that frame.
`n_f` is the unit normal of a face. A face is convex at an edge if the solid's interior angle there is less than pi (for an
`Outward` offset the edge needs a wedge, a reflex edge does not); "mitered" means the wedge's outer face is the intersection of
the two offset planes, "beveled" means it is cut at `MiterLimit * d`.

---

## 0. Overview

### 0.1 Pipeline and the data handed on

```
 closed solid or open sheet (doubles), Mode, Distance, MiterLimit, options
   |
 P0 frame, validation        work vertices/triangles in a power-of-two scaled, origin-shifted frame; d       fail: InvalidInput, InvalidParameters, NotClosed
   |
 P1 faces, patches, planes   valid faces, orientation, patches of coplanar faces, one offset plane per patch
   |                          (fast path: convex Inward inset, no boolean)
 P2 construction             primitives: face prisms, edge wedges, vertex corners (+ caps, fillers), all convex, outward oriented
   |
 P3 cancel, exact boolean    one closed 2-cycle; Union / Difference / self-union by generalized winding   fail: BudgetExceeded, InsideOut, Failed
   |
 P4 rounding                 nearest doubles, repaired within a bound (SafeRounding)                      fail: Failed (RoundingNotClean)
   |
 P5 check and cleanup        distance window, flat-region simplification (verified, may roll back)         fail: Failed (distance, thin blade)
   |
 P6 unscale, world repair    result in input units; repair in world coordinates where an origin was used   fail: Failed
   v
 Result (DMesh3), Status, Error, Contacts, counters, AcceptedRemovedVolume, RoundingClean
```

### 0.2 The central idea

- **The offset is a union of convex pieces.** The outward offset of a closed solid is the solid united with one convex
  polyhedron per face (a prism of height `d`), per convex edge (a miter wedge) and per convex vertex (a corner polyhedron).
  The inward offset is the solid minus the same family. The double-sided offset of a sheet is the union of the prisms of
  both sides with wedges and corners. This is the explicit polyhedral union of Cao et al. (papers only; see `docs/SOURCES.md`).
- **The union is exact.** All pieces go into one exact arrangement with winding-number classification (see the exact
  boolean document); the result surface is the boundary of the union, with no tolerance in the decision.
- **The only inexact steps are the construction in doubles and the final rounding.** The pieces are computed in doubles, so
  neighbouring pieces meet only up to the rounding of the input. Everything in P1 and P2 exists to make neighbours agree
  bit for bit (one plane per patch, one function per plane point, identical triangulation of shared walls), and the exact
  cancellation of bit-identical opposite triangles (P3) removes the shared walls before the boolean sees them.
- **Safety net.** Rounding is verified and repaired (P4), the result must keep every vertex between `0.9 d` and about
  `1.05 sqrt(3) MiterLimit d` from the input (P5), and the whole result must be a clean solid. Otherwise the call refuses.

### 0.3 The output specification

For a closed, positively oriented input `M` with the offset distance `d > 0`:

| Mode | Result (the exact solid; the output is a rounded approximation of its boundary) |
|---|---|
| `Outward` | `M` united with the miter-limited offset: points within `d` of `M`, with convex edges and vertices mitered (bevel-clamped above `MiterLimit d`). Same-orientation overlapping or nested shells count as one solid; an inside-out shell is refused. |
| `Inward` | `M` minus the same family built on the inside: points deeper than `d`. An empty inset is `Status = Empty` with `Compute()` true. |
| `DoubleSided` | Closed or open sheet thickened to the union of its two offsets, thickness `2 d`; rim vertices of a flat sheet are exempt from the distance window. |

What the output guarantees when `Status = Success` and `SafeRounding` is on: closed, 2-manifold except counted exact
contacts, positively oriented, no crossing self-intersection, no degenerate triangle above `1e-12` of the squared diagonal
(`MeshRobustRepair.NotCleanReason == ""`), every vertex between `0.9 d` and the upper bound from the nearest input point.
What it does not guarantee: the triangulation (it depends on the input order and on the frame, see P0 and #2764); the exact
distance of every vertex (only the window); that the surface is the exact offset where the repair moved a vertex (at most
`5 %` of `d`, `1e-5` of the diagonal, whichever is smaller).

### 0.4 How the pieces relate to the exact boolean

| Piece | Where built | What it must agree on with its neighbours |
|---|---|---|
| Face prism | `append_prism` (also `ConvexPolyhedron.CreateExtrudedPrism`) | bottom is the input face, top is the offset face; the side wall over an edge is shared with the neighbour prism and with the wedge |
| Edge wedge | `emit_edge_wedge` | its two outer faces lie in the two offset planes; its end caps are shared with the wedge of the collinear next edge and with the corner |
| Corner polyhedron | `emit_vertex_corner_clipped`, Voronoi-cone cell (`C1`), bisector-cap cell | its faces lie in the offset planes of the faces at the vertex and meet the wedge end caps |

---

## 1. P0 Frame and validation

**Contract**

- In: `Mesh` (never modified), `Mode`, `Distance`, `MiterLimit` (1 to 1e4, default 4), `SafeRounding` (default true), `MaxPieces`, `SimplifyFlatRegions`, `OutwardOctreeDrop`, `RepairRetryOrders` (default 0).
- Out: work vertices and triangles in the frame, `dWork`, the scale exponent and the origin; or a failure status with `Result = null`.
- `Compute()` is `compute_runs` (the small-offset retry, P4) around `compute_once`.

**Invariants after the phase**

- Every vertex is finite and the extent is in `[2^-900, 2^900]`; `Distance` is at least 1024 ulp of the largest world coordinate and `dWork` is in `[1e-12, 1e6 / MiterLimit]` of the extent.
- The frame is `x_work = (x - origin) * 2^-k`: `k` is the exponent of the extent, the origin per axis is the box midpoint only if the subtraction is exact for every vertex (Knuth's TwoDiff), else 0. Both are exact, so a power-of-two scaling of the input gives bit-identical work vertices (#2214).
- Vertices at the same exact position are welded; triangles with coincident vertices are skipped before the box is computed.
- By default (#2764, #2828) the work mesh is renumbered by coordinates (`canonicalize_input_order`: vertices by coordinate, each triangle rotated to start at its lowest vertex, triangles sorted), so that the result does not depend on the input's numbering.

**Algorithm**

```
compute_once():
  validate parameters; collect triangles welded by exact position                    # InvalidInput / InvalidParameters
  extent, maxCoord; reject Distance below 1024 ulp(maxCoord)
  k = exponent of extent;  origin = per-axis exact midpoint or 0
  workVerts = (v - origin) * 2^-k;  dWork = Distance * 2^-k
  if canonical order enabled (and no provenance hook): renumber by coordinates
  compute_in_work_frame(workVerts, tris, dWork, ...)      # P1 to P5, in the frame
  verify and unscale (P6)
```

**Failure modes**

- A distance below the part's limit with `SafeRounding`: the repair cannot keep the slivers under the degenerate area (#2145); documented limits are 1e-9 of the diagonal for axis-aligned boxes, 3e-6 to 2e-5 for acute parts and general rotations.
- The result depends on the frame (rotation, mirror) even after the canonical order: 59 of 297 comparable cases on 80 Thingi10K models change class over 5 rotations and a mirror (run 49732335734, #2764). The causes are P4 (rounding repair is chaotic in its edit order) and the budget of the repair (#2763).

**Decisions and dropped ideas**

- Canonical input order is the default (owner, 2026-12-14): it removes the numbering dependence, not the frame dependence. Corpus A/B (run 49410707886): 34 vs 32.67 not-ok of 320 (+0.4 point); 4 cases refused only in canonical.
- Dropped: a shift by the box midpoint without the exactness test (it rounded the input into folds at UTM coordinates, #2214).

---

## 2. P1 Faces, patches, planes

**Contract**

- In: work vertices and triangles.
- Out: per face: valid or not (non-degenerate, exact orientation), unit normal, patch id; per patch: one offset plane `n . x = c`; per vertex: umbrellas (edge-connected fans), convex / reflex / mixed classification, boundary rim edges.
- Slivers and degenerate faces are filtered; for `Outward` and `Inward` the filtered faces must cancel in exact opposite pairs (else `InvalidInput`), for `DoubleSided` an uncancelled sliver is refused.

**Invariants after the phase**

- The remaining faces are winding-balanced (every welded edge is used equally often in both directions), so the input is closed in the winding sense for `Outward` and `Inward` (else `NotClosed`).
- Coplanar faces of one manifold patch share one bit-identical unit normal (`canonicalize_coplanar_normals`, dot threshold `1 - 1e-10`, about `1.4e-5` rad), so that rotated flat quads produce identical offset planes and exactly cancelling diagonal walls.
- One shifted plane per offset plane (`PatchPlanes`, the per-plane face rule, #2363): the plane of a patch is `n . x = c` with `c` the largest `n . v` over the patch plus `d` (smallest minus `d` for inward). Every emitter puts its point of that plane at `p + (c - n . p) n`, one function of the point and the plane. Patches that share a vertex and have bit-equal normals share one plane and one `c`.

**Algorithm**

```
faces:   valid[f] = not sliver and prism orientation exact; check cancelled invalid faces (Outward/Inward) or refuse (DoubleSided)
orient:  DoubleSided: orient each edge-connected manifold sheet component consistently (valid faces only)
patches: flood fill over coplanar neighbours with dot >= 1 - 1e-10; one normal per patch (average, normalised)
planes:  PatchPlanes: c_patch = max (n . v) + d       # same bits for every primitive that reads the plane
classify vertices: convex-only, reflex, mixed (convex and reflex edge, or non-manifold edge)
build umbrellas and rim edges before any wedge is emitted (wedges clip against endpoint faces)
fast path: Inward of an exactly convex solid -> try_convex_inset (below)
```

**Failure modes**

- Patch averaging tilts the normals of near-antiparallel blades (#2062): a thin blade of thickness below `1e-6` is refused with the documented `ThinBladeRefusal`.
- A patch is a chain of near-coplanar faces, not a plane: the plane `c` is the largest `n . v`, so on a smooth, nearly flat region (terrain) the offset plane lies up to the patch's height spread above the true `d` for most of its faces. The spread is bounded by `1.4e-5` rad times the patch extent (unverified as a bound on the output; measured only as "small against `d`" on the terrain case, #2979).
- The per-plane rule fixed one family of 1-ulp membranes (#2363 cause 1, 2); it holds only for faces that read the plane. A primitive that computes its own `v + d n` brings the membrane back (see P2).

**Decisions and dropped ideas**

- The convex `Inward` fast path (`try_convex_inset`, #1806, #2022): the inset of an exactly convex solid is the polytope cut from a box by the shifted patch planes, emitted as fans, welded within `1e-3 d`, and checked as every other result. It avoids the `O(n^3)` arrangement at needle tips. It accepts reflex edges up to a tolerance (`1e-3 d`), so the result is the same solid within the repair bound, not bit-identical to the general path. Any failed check falls back to the general path (`ConvexInsetFellBack`).
- Dropped: a global shared vertex pool for all primitives (design R2-B' in the strategy note, owner chose to build it in steps); it was replaced by the plane table and the clip book (P2). Dropped: exact rational construction of every offset vertex (tier L exact code, not worth the bounds proofs).

---

## 3. P2 Construction of the primitives

**Contract**

- In: faces with planes, umbrellas, vertex classes.
- Out: one mesh `combined`: the union of closed, strictly outward-oriented convex polyhedra, a triangle list per polyhedron, plus (with a provenance hook) the kind of every triangle (`WorkMesh`, `Prism`, `Wedge`, `CornerOuter`, `CornerSlab`, `OctreeFiller`).

**Invariants after the phase**

- Each polyhedron is closed and strictly outward oriented about its centroid, so its winding number is 0 or 1 everywhere; the sum `w(C)` over all polyhedra is therefore at least 0. If any emitted polyhedron fails the strict positive-orientation check (`nonPositivePolyhedron`), P3 takes the two-mesh path.
- Shared walls are triangulated by vertex id with one canonical diagonal per edge, so two pieces that share a wall emit the same triangles with opposite orientation; this is what P3 cancels.
- Two wedges of the same two offset planes meeting at a vertex have the same end cap (#2579): `WedgeClipBook` plans all wedges first and lets a clip plane that splits a cap clip every wedge that shares the cap, in one canonical order.

**Algorithm**

```
for each valid face f:           append_prism(f)          # bottom = input face, top = offset plane point per vertex, canonical edge diagonals
                                                        # (shared-wall bisector-cap cells replace prisms and wedges where they qualify)
plan wedges:  for each manifold convex edge (pa -> pb): polygon of miter or bevel (MiterLimit), cap polygons, clip planes of endpoint faces
              (exact 180 degree fold: razor fold, special case)
emit wedges:  WedgeClipBook closes the clip planes over shared caps; emit_edge_wedge (CreateExtrudedPrism + Clip)
non-manifold edges: one wedge per material sector under pi (Outward), per interior sector over pi (Inward), see #1956
corners:     per (vertex, umbrella): convex Tier-1 vertices -> Voronoi-cone cell with exact end-cap matching (C1, falls back to legacy);
             other corners -> emit_vertex_corner_clipped (clipped by the planes of the incident faces, back stop plane, bevel cap)
             thin blade rim: in-plane back stop and bevel cap (NearRazorSumLength 1e-3)
optional:    octree drop (build_certified_octree): buried prisms, wedges and corners replaced by cuboid fillers (Inward always, Outward opt-in)
```

**Failure modes (links to issues)**

- Membranes: shared caps or walls that differ in triangulation or by an ulp leave a hair-thin slab that the exact union keeps; it shows as a result vertex at `0 d` or `0.03 d` from the input (#2579, #2363 causes 1, 2, 4, #2640, #2979).
- Piece blow-up: unpartitioned overlapping prisms, deliberate overlap slabs (`rhs = 0.02`) and high-face corners give `O(n^3)` pieces (#1806, #2040, #2299, #2464, #2114). `MaxPieces` refuses with `BudgetExceeded` before triangulation.
- Thin blades and knife edges: a corner without a back stop gets a spurious cone (#2062, #2363 cause 3, #2214).
- Path sprawl: clipped and unclipped wedge builders, two corner builders, bisector caps and the C1 cell are parallel paths; every new change must remove one.

**Decisions and dropped ideas**

- Cancel before the boolean (P3) rather than rely on the boolean: exact opposite pairs of bit-identical triangles are removed; by linearity of the winding number on closed 2-cycles this leaves `w(x)` unchanged everywhere (Jacobson et al. 2013; Zhou et al. 2016).
- Dropped: culling triangles that lie inside other polyhedra before the arrangement (Cao 3.3): it breaks the closed 2-cycle the winding classification needs unless whole polyhedra are culled; the cull step was tried and failed its kill rule (dead wedges are rarely inside one piece, 2026-12-11).
- Dropped: octree drop of buried pieces for `Outward` by default (valid-reference sweep: 2 better, 7 worse). Kept: `Inward` always uses it (7 of 11 inward cliff timeouts solved).
- Open: building every face of a shared plane from one exact plane definition, instead of the double plane table, would remove the remaining ulp slabs; not built (see section 9).

---

## 4. P3 Cancel and exact boolean

**Contract**

- In: `workMesh` (the input in the frame) and `combined`.
- Out: the boundary mesh of the union (Outward), difference (Inward) or union of the sheet pieces (DoubleSided) as an exact arrangement result with exact vertices, handed to P4.

**Invariants after the phase**

- `CancelExactOppositeTriangles` removed pairs of triangles with bit-identical vertices and opposite orientation; the arrangement sees one closed 2-cycle (PWN: every cell has an integer winding number).
- `Outward`: the union is `w(M) + w(C) >= 1`. This holds only if `w(M)` is 0 or 1 everywhere, which a pre-check of `workMesh` alone establishes: inside-out cell -> refuse `InsideOut`; winding above 1 -> `resolve_self_overlapping_work_mesh` (exact self-union, cells with winding at least 1 become the solid) and offset again; clean -> cancel across `workMesh` and `combined` into one unwelded 2-cycle plus an empty second operand (so the cell graph stays active).
- `Inward`: `Difference(workMesh, cancelled combined)` with cancellation inside `combined` only. `DoubleSided`: a single-mesh `Union` of `combined` with cancellation of shared walls and opposite prism bottoms.

**Algorithm**

```
cancelled = CancelExactOppositeTriangles(combined or workMesh + combined)
Outward:  if nonPositivePolyhedron: Union(workMesh, combined)                       # fallback, OutwardPreCheckFellBack
          else pre = ExactMeshBoolean(workMesh, empty, Union){SkipMeshOutput};      # winding of the input alone
               InsideOut -> refuse; WindingOutsideZeroOne -> resolve_self_overlapping_work_mesh; clean -> Union(cancelled, empty)
Inward:   Difference(workMesh, cancelled)
DoubleSided: Union(cancelled, empty)
options passed on: SafeRounding, StrictRounding = SafeRounding, AcceptThinRemovedThickness, RoundingMaxDisplacement,
                   RoundingDegenerateArea, RoundingRetryOrders = RepairRetryOrders, MaxPieces, CellGraphMinMeshes, CellGraphMinPatches
```

**Failure modes**

- `BudgetExceeded` (the piece count of P2 above `MaxPieces`): the cost grows with the pieces, about linearly for most inputs, cubically where `d` exceeds the local thickness of a finely tessellated sharp feature.
- Time: a terrain-sized input of 7920 triangles takes 30 to 56 s (#2979); `Inward` cliff cases are dominated by global collisions of distant pieces, not local overlap (#2363 cliff note).
- A refusal of the first boolean with `RoundingNotClean` at `d < 1e-4` of the diagonal triggers one more run with the small-offset degenerate area (P4).

**Decisions and dropped ideas**

- A bit-identical cancel is exact and cheap, so it replaces any tolerance weld of coarse radius (dropped: weld by radius, it moves vertices by up to `d`-scale amounts).
- Dropped: output-sensitive exact boolean and hierarchical exact union as part of this class (both are exact-boolean topics; see its document).

---

## 5. P4 Rounding

**Contract**

- In: the exact result of P3 (every vertex an exact point).
- Out: the result in doubles, `RoundingClean`, counters (`rounding_degenerate`, `rounding_edits`, `rounding_retries`), or `Failed` (`RoundingNotClean`, `BudgetExceeded` of the repair is a refusal, too).

**Invariants after the phase**

- With `SafeRounding`: the rounding repair (`MeshRoundingRepair`, inside `ExactMeshBoolean`) ends with no intersecting pair, no false contact and no degenerate triangle, or the call refuses (`StrictRounding`).
- Every vertex moved at most `RoundingMaxDisplacement = min(1e-5, 0.05 d / diag)` (tied to `dWork` so a repair at small `d` never moves the surface by multiples of `d`).
- Removed slivers: components thinner than `1e-5 d` that the repair removes are accepted as a documented bound (`AcceptedRemovedVolume`, #2642, #2654), only after the repair's own fallback also fails.

**Algorithm**

```
exact vertices -> nearest doubles (one rounding)
MeshRoundingRepair.Apply: local verified edits (contraction, flip, zip, move, vertex removal), pair-test budget per part (#2763, #2923)
if clean: done
if RepairRetryOrders > 0 and 1..5 degenerate triangles left (no intersection, contact, effort limit, scale flag):
    for variant in 1..3: repair the saved exact result with another edit order (OrderVariant bit 1: largest first, bit 2: other collapse direction); first clean result wins
if refused with RoundingNotClean and d < SmallOffsetLimit (1e-4 of the diagonal): compute_runs runs the whole offset once more with rounding_degenerate_area(d)
```

**Failure modes**

- The repair is chaotic in its edit order; the leftover is 1 to 5 degenerate triangles at distance `d` at convex or flat input edges (22 of 22 refusals analysed, #2363). A bound factor of 1.01 to 1.5 on the drift bound rescued 4 to 5 of 14 refusals but created 1 to 4 new ones (not monotone, #2641): the repair is not a function of the bound alone.
- The retry (opt-in): 26 of 40 qualifying refusals rescued, 0 bad, 1708 earlier successes identical (step-0 probe); library control run: non-budget flips 24 to 11, non-budget refusals 88 to 62; one rescued case took 2.34 times the time (waived).
- Classes outside the retry: more than 5 degenerate triangles left; a vertex below `0.9 d` (P5); pair-test budget stops (the 12 merged-front prism pairs need 5.0 to 8.1 million tests, #2763).

**Decisions and dropped ideas**

- Retry ladder is an opt-in option (owner, 2026-12-15 and 2026-12-17), default flip is open (section 9).
- Dropped: loosening the drift bound as a ladder (a loosened threshold is owner-only and not monotone); dropped: frame-independent tie-breaks in the repair (they would change successful outputs and only move the flips, Opus structural judgment 2026-12-16).

---

## 6. P5 Result check and cleanup

**Contract**

- In: the rounded result in the frame.
- Out: the checked and, where it pays, simplified result; or `Failed`.

**Invariants after the phase**

- Distance window (`verify_result_distances`): every vertex lies between `0.90 d` and `MiterLimit * sqrt(3) * 1.05 * d` from the input surface (`DoubleSided` rim vertices of flat sheets exempt, via a segment BVH of the boundary edges). A `0.90` to `1.0 d` notch passes silently; a `0.99 d` bound is an owner decision (#2740: 3285 successes had minimum `0.998 d`).
- Simplification (`try_simplify_coplanar_faces`, `CoplanarSimplifier`, #2080): flat patches get one fixed plane from their largest non-sliver triangle; redundant interior and straight-crease vertices are removed with exact 2D `Orient2d` and `InCircle`; seams, boundary edges, non-manifold edges and contacts are locked. The candidate must be closed, clean, volume-consistent and inside the window; localized self-intersections lock the offending 1-rings and retry up to two times (#2416), else roll back to the unsimplified result.

**Failure modes**

- A result vertex far below `0.9 d`: a membrane or notch left by P2 (`0 d` at an input crease, #2579; `0.5 d` knife edges, #2062; `0.03 d` on the terrain block, #2979). With a lost thin-blade rim corner the message is replaced by `ThinBladeRefusal`.
- Triangle count instability across sub-ulp shifts (4.7 times, #2345) before #2416.

**Decisions and dropped ideas**

- The window and the cleanliness check are the safety net, not a proof; the independent oracle (`MiteredOffsetOracle`: sampled containment with a winding tree, exact convex reference) is a test-time tool only.
- Dropped: simplification with exact plane provenance pass-through (R5-B, only if a B-rep consumer needs it).

---

## 7. P6 Unscale and world repair

**Contract**

- In: the checked result in the frame; the origin and scale exponent of P0.
- Out: the result in input units; `Contacts` (exact touching vertex positions duplicated for `DMesh3`).

**Algorithm**

```
if origin == 0:  verify NotCleanReason in the frame (exact power-of-two unscale cannot change it); unscale by ScaleB
else:            record point ids before unscaling; unscale; check for new false contacts (has_new_false_contact) and NotCleanReason
                 on an exponent-shifted copy if coordinates exceed [2^-100, 2^100] (extreme_world_shift);
                 if defects: MeshRoundingRepair in world coordinates (SharedPositionsTouch, MaxDisplacement = min(1e-5, 0.05 d / diag), PointIdF);
                 re-verify the distance window in the frame
```

**Failure modes**

- World-space false contacts or degeneracies created by the UTM unscaling; refusal when the world repair cannot clear them within its bound.

---

## 8. Cross-cutting

### 8.1 Modes and their paths

| Path | When | Notes |
|---|---|---|
| Convex inset fast path | `Inward`, exactly convex solid (tolerance `1e-3 d`) | no boolean; #1806 |
| Single-mesh Outward | closed input, all polyhedra positive, pre-check clean | one 2-cycle plus empty operand |
| Two-mesh Outward | nonPositivePolyhedron, or pre-check fails for another reason | `OutwardPreCheckFellBack` |
| Self-overlap resolution | winding above 1 in the input | one exact self-union, then offset again |
| Bisector-cap cells | closed qualifying `DoubleSided` solids | #2299, #2464, #2424 |
| Octree drop | `Inward` always, `Outward` opt-in | certified cuboid fillers |

### 8.2 Determinism

- Every step is a function of the work frame; `2^k` input scalings give bit-identical results (invariance tests over `Similarity.All()`); rotations and mirrors give a clean result of the same status in most, not all, cases (#2764).
- No parallel loop exists in the construction; the exact boolean and the repair carry their own determinism tests.

---

## 9. Open problems seen through this document (2026-12-17)

| Problem | Phase | What the document shows |
|---|---|---|
| #2979 terrain block refused (7920 triangles; 3024 triangles) | P2 and P4 | At 7920 triangles one degenerate triangle is left (P4), now rescued by the retry at 56 s. At 3024 triangles the exact union keeps a double-sided membrane on wedge, prism and corner faces (P2); the retry cannot reach it because P4 ends clean and P5 refuses. |
| #2640 result vertex below `0.9 d` | P2, checked in P5 | A P2 defect, not a rounding case: the same vertices appear with `SafeRounding` off. The classes of P2 that make them: shared caps that differ in triangulation (#2579, fixed for collinear creases), planes that differ by an ulp (#2363), clip planes that cut one wedge's cap only. |
| #2641 retry as default | P4 | The retry only acts on a refusal, so it cannot change a success; a default flip needs bit-identity of successes on a runner corpus, the oracle on rescued results and a memory measurement (the saved exact result is kept for every boolean). |

What the document changes: the three problems sit in different phases and have different cures. P4 problems get more orders and a larger budget; P2 problems need construction that makes neighbours agree by construction, and P4 cannot fix them.
