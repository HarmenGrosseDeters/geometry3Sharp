# The mitered offset of geometry3Sharp: algorithm

Status: first version (owner request 2026-12-17), revised after the reviews of PR 3036. Derived from `mesh_ops/MeshMiteredOffset*.cs`, `mesh_ops/ExactMeshBoolean*.cs`, `MeshRoundingRepair.cs`, the design notes it links and the tests named in section 10. Every claim carries its evidence where it is a number or a decision: **[code]** read in the code, **[doc]** taken from a design note or `HANDOVER.md` and not re-read in code, **[run]** a measured number with its source (run id or issue comment). Untagged structural statements are [code]. A reader who finds a claim the code contradicts fixes this file in the same PR as the code.

Audience: a geometry programmer who does not know the code. This text explains the phases P0 to P6 of `MeshMiteredOffset`
(modes `Outward`, `Inward`, `DoubleSided`), names what each phase takes and gives, the rules that matter, and what is known
to go wrong. It does not replace the code and it does not replace [MITERED_OFFSET_STRATEGY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MITERED_OFFSET_STRATEGY.md),
which holds the corpus measurements and the ranked causes; this text is the map.

It is organised in phases, each with contract, invariants, algorithm, failure modes and
decisions, and **Names** lines, which `tools/check_docs.py` checks against the library sources. Phases are named by the function
that does the work; there are no line numbers. Issue numbers refer to the repository's issue tracker; "run" means a measurement
quoted in that issue.

Conventions. All geometry of the offset is built in a normalised working frame (P0). `d` is the offset distance in that frame.

`n_f` is the unit normal of a face. An edge is convex if the solid's interior angle there is less than pi; the `Outward` offset
needs a wedge at a convex edge (and a reflex edge needs none), the `Inward` offset needs a wedge, built on the inside, at a reflex
edge, and `DoubleSided` builds wedges on the side where the sheet's angle exceeds pi.

"Mitered" means the wedge's outer face is
the intersection of the two offset planes, "beveled" means it is cut at `MiterLimit * d`. A Voronoi-cone cell (`C1`) is a corner
polyhedron bounded by the offset planes of the faces at a strictly convex vertex, with no back stop; a bisector-cap cell is a
per-face cell of a smooth closed `DoubleSided` region whose walls cancel exactly (see P2).

---

## 0. Overview

### 0.1 Pipeline and the data handed on

```
 closed solid or open sheet (doubles), Mode, Distance, MiterLimit, options
   |
 P0 frame, validation        work vertices/triangles in a power-of-two scaled, origin-shifted frame; d       fail: InvalidInput, InvalidParameters, Cancelled
   |
 P1 faces, patches, planes   valid faces, orientation, patches of coplanar faces, one offset plane per patch   fail: InvalidInput, NotClosed, InsideOut
   |                          (fast path: convex Inward inset, no boolean, straight to P6)
 P2 construction             primitives: face prisms, edge wedges, vertex corners (+ caps, fillers), all convex, outward oriented
   |
 P3 cancel, exact boolean    one closed 2-cycle; Union / Difference / self-union by generalized winding   fail: BudgetExceeded, InsideOut, InvalidInput, Cancelled, Failed
   |
 P4 rounding                 nearest doubles, repaired within a bound (SafeRounding)                      fail: Failed (RoundingNotClean)
   |
 P5 check and cleanup        distance window, flat-region simplification (verified, may roll back)         fail: Failed (distance)
   |
 P6 unscale, world repair    result in input units; repair in world coordinates where an origin was used   fail: Failed
   v
 Result (DMesh3), Status (Success, Empty, Cancelled or a failure), Error, Contacts, AcceptedRemovedVolume and AcceptedRemovedComponents, RoundingClean, PolyhedraCount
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
- **Safety net.** Rounding is verified and repaired (P4), the result must keep every vertex between `0.95 d` and about
  `1.05 sqrt(3) MiterLimit d` from the input and in reach of a piece of the offset (P5), and the whole result must be a clean solid. Otherwise the call refuses.

### 0.3 The output specification

For a closed, positively oriented input `M` with the offset distance `d > 0`:

| Mode | Result (the exact solid; the output is a rounded approximation of its boundary) |
|---|---|
| `Outward` | `M` united with the miter-limited offset: points within `d` of `M`, with convex edges and vertices mitered (bevel-clamped above `MiterLimit d`). Same-orientation overlapping or nested shells count as one solid; an inside-out shell is refused. |
| `Inward` | `M` minus the same family built on the inside: points deeper than `d`. An empty inset is `Status = Empty` with `Compute()` true. |
| `DoubleSided` | Closed or open sheet thickened to the union of its two offsets, thickness `2 d`; for a clean closed solid exactly `Outward` minus `Inward`; vertices within `1.10 d` of an open boundary edge are exempt from the lower bound of the distance window (P5). |

What the output guarantees when `Status = Success` and `SafeRounding` is on: closed, 2-manifold except counted exact
contacts, positively oriented, no crossing self-intersection, no degenerate triangle (area below `1e-12` of the squared diagonal).
`MeshRobustRepair.NotCleanReason` is empty except for exact touching contacts, which are counted in `Contacts` and accepted
(`is_pure_contacts_only`). Every vertex lies between `0.95 d` and the upper bound from the nearest input point.

What it does not guarantee: the triangulation (it depends on the input order and on the frame, see P0 and #2764); the exact
distance of every vertex (only the window); that the surface is the exact offset where the repair moved a vertex (at most
`5 %` of `d`, `1e-5` of the diagonal, whichever is smaller).

### 0.4 How the pieces relate to the exact boolean

| Piece | Where built | What it must agree on with its neighbours |
|---|---|---|
| Face prism | `append_prism` | bottom is the input face, top is the offset face; the side wall over an edge is shared with the neighbour prism and with the wedge |
| Edge wedge | `emit_edge_wedge` (a wedge clipped by endpoint faces is built by `ConvexPolyhedron.CreateExtrudedPrism` and `Clip`) | its two outer faces lie in the two offset planes; its end caps are shared with the wedge of the collinear next edge and with the corner |
| Corner polyhedron | `emit_vertex_corner_clipped`, Voronoi-cone cell (`C1`); bisector-cap cells replace prisms, wedges and the corners at their interior core vertices | its faces lie in the offset planes of the faces at the vertex and meet the wedge end caps |

---

## 1. P0 Frame and validation

**Contract**

- In: `Mesh` (never modified), `Mode`, `Distance`, `MiterLimit` (1 to 1e4, default 4), `SafeRounding` (default true), `MaxPieces` (default 0: no limit), `SimplifyFlatRegions` (default true), `OutwardOctreeDrop` (default false), `RepairRetryOrders` (default 0).
- Out: work vertices and triangles in the frame, `dWork`, the scale exponent and the origin; or a failure status with `Result = null`.
- `Compute()` is `compute_runs` around `compute_once`: run 1 is the default; runs 2 and 3 need `SafeRounding`; run 2 (`smallOffsetFallback`) only if run 1 was refused with `RoundingNotClean` and `d` is below `SmallOffsetLimit` (1e-4 of the diagonal); run 3 (`acceptThinRun`, #2642, #2654) only if the refusal was by removed slivers alone. An `Inward` `Empty` from run 3 is turned back into the refusal. `Cancelled` ends the ladder at once.
- After those runs a last one with the rounding's conflict search follows (`conflictRun`, #2978, #3194, #2641), on the input of run 1.
- Runs 2 and 3 and the conflict run change only the rounding (P4), not the exact result, which takes most of the time. So a run keeps the exact results of its booleans (`run_boolean`, #1806), and a boolean of a further run with the same operands is only rounded again (`ExactMeshBoolean.ComputeFrom`). The operands, the cover, the work mesh, `dWork` and the settings before the rounding are compared, coordinates bit for bit: what the run is meant to change does not count. All outputs and counters are those of a run that computes its booleans; nothing is kept after `Compute`.
- Public settings not listed above: `CanonicalInputOrderEnabled` (default true) and `Cancellation`.

**Invariants after the phase**

- Every vertex is finite and the extent is in `[2^-900, 2^900]`; `Distance` is at least 1024 ulp of the largest world coordinate and `dWork = Distance * 2^-k` (see below) satisfies `1e-12 <= dWork` and `dWork * MiterLimit <= 1e6`.
- The frame is `x_work = (x - origin) * 2^-k`: `k` is the exponent of the extent, the origin per axis is the box midpoint only if the subtraction is exact for every vertex (Knuth's TwoDiff), else 0. Both are exact, so a power-of-two scaling of the input gives bit-identical work vertices (#2214).
- Vertices at the same exact position are welded; triangles with coincident vertices are skipped before the box is computed.
- By default (#2764, #2828) the work mesh is renumbered by coordinates (`canonicalize_input_order`, skipped by the provenance probe hook on master: vertices by coordinate, each triangle rotated to start at its lowest vertex, triangles sorted), so that the result does not depend on the input's numbering.

**Algorithm**

```
compute_once():
  validate parameters; collect triangles welded by exact position                    # InvalidInput / InvalidParameters
  extent, maxCoord; reject Distance below 1024 ulp(maxCoord)
  k = exponent of extent;  origin = per-axis exact midpoint or 0
  workVerts = (v - origin) * 2^-k;  dWork = Distance * 2^-k
  if canonical order enabled (and no provenance hook on master): renumber by coordinates
  compute_in_work_frame(workVerts, tris, dWork, ...)      # P1 to P5, in the frame
  verify and unscale (P6)
```

**Names**: `Compute`, `compute_runs`, `compute_once`, `run_boolean`, `ComputeFrom`, `canonicalize_input_order`, `scale_vec`.

**Failure modes**

- A distance below the part's limit with `SafeRounding`: the repair cannot keep the slivers under the degenerate area (#2145); documented limits are 1e-9 of the diagonal for axis-aligned boxes, 3e-6 to 2e-5 for acute parts and general rotations ([doc] `docs/guides/contouring-and-offsets.md`).
- The result depends on the frame (rotation, mirror) even after the canonical order: 59 of 270 comparable cases on 80 Thingi10K models change class over 5 rotations and a mirror, against 49 for the file order ([run] runs 49732335734 and 49989407225, #2764 comment 7804811908; the runs differ by PR 2923, which confounds the budget part). The causes are P4 (rounding repair is chaotic in its edit order) and the budget of the repair (#2763). Two causes in the repair of long thin triangles that lie askew to the axes are removed (2026-12-24): exact tests of pairs that are far apart used up its effort limit ([ROUNDING_EFFORT_CHARGE.md](../internal/design/ROUNDING_EFFORT_CHARGE.md)), and the measured drift gave up ([SAFE_ROUNDING_D1_DRIFT.md](../internal/design/SAFE_ROUNDING_D1_DRIFT.md) section 9). On 280 offsets of 10 models in 7 frames each 5 are still refused, all of hubs with long needles in stacks of nearly coinciding layers; before, 47 of 299 comparable results had changed with the frame (own machine, #2764 has the registration).

**Decisions and dropped ideas**

- Canonical input order is the default (owner, 2026-12-14): it removes the numbering dependence, not the frame dependence ([run] #2764 comment 7804811908: 59 vs 49 total flips, 21 vs 29 without a budget stop; canonical did not reduce them). Corpus A/B [run] (run 49410707886, a comment on PR 2828): 34 vs 32.67 not-ok of 320 (+0.4 point); 4 cases refused only in canonical. Accepted cost (owner): the 128-slice needle cone of #2842 went from 1.2 s in file order to a `BudgetExceeded` refusal after about 17 s in canonical order ([run] #2842 body; a comment on #2842 says about 20 s and gives the 1.2 s).
- Dropped: a shift by the box midpoint without the exactness test (it rounded the input into folds at UTM coordinates, #2214).

---

## 2. P1 Faces, patches, planes

**Contract**

- In: work vertices and triangles.
- Out: per face: valid or not (non-degenerate, exact orientation), unit normal, patch id; per patch: one offset plane `n . x = c`; per vertex: a mixed flag (a convex and a reflex edge, a non-manifold edge, or an open boundary edge), umbrellas (edge-connected fans) and boundary rim edges (the last two are built after the fast path below).
- A face is a sliver if twice its area is at most `1e-12` of the squared longest edge (edges rescaled by a power of two), or if the prism of height `d` is not exactly positively oriented (`Orient3d`). No valid face is `InvalidInput`. For `Outward` and `Inward` the filtered faces must cancel in exact opposite pairs (else `InvalidInput`), for `DoubleSided` an uncancelled sliver is refused (`InvalidInput`).
- `Outward` and `Inward` refuse an input that is not closed in the winding sense (`NotClosed`) and, after that, a closed input of negative signed volume (`InsideOut`, `anchored_signed_volume`).

**Invariants after the phase**

- For `Outward` and `Inward` the input is closed in the winding sense (`ExactMeshBoolean.IsWindingClosed`), and if faces were filtered the remaining faces are still winding-balanced (every welded edge is used equally often in both directions), else `InvalidInput`.
- Coplanar faces of one manifold patch share one bit-identical unit normal (`canonicalize_coplanar_normals`: a flood fill whose members have `seedNormal . faceNormal > 1 - 1e-10` against the seed's normal, about `1.4e-5` rad, so a patch is not an unbounded chain), so that rotated flat quads produce identical offset planes and exactly cancelling diagonal walls.
- One shifted plane per offset plane (`PatchPlanes`, the per-plane face rule, #2363): where the rule is active, the plane of a patch is `n . x = c` with `c` the largest `n . v` over the patch plus `d` on the `+n` side, and the smallest `n . v` minus `d` on the `-n` side (`Inward`, `DoubleSided`). It is active only for a patch that touches a mixed vertex and whose height spread `cMax - cMin` is positive and at most `1e-3 d`; other patches use `v + d n`. Every emitter puts its point of that plane at `p + (c - n . p) n`, one function of the point and the plane. Patches that share a vertex and have bit-equal normals share one plane and one `c`.

**Algorithm**

```
faces:   valid[f] = not a sliver and prism orientation exact; no valid face -> InvalidInput
orient:  DoubleSided: orient each edge-connected manifold sheet component consistently (valid faces only)
build workMesh keeping every triangle (vertices duplicated at non-manifold edges)
Outward/Inward: not IsWindingClosed -> NotClosed;  signed volume < 0 -> InsideOut
filtered faces: not winding-balanced or not cancelling in pairs -> InvalidInput (DoubleSided: any uncancelled sliver)
patches: canonicalize_coplanar_normals: flood fill over neighbours, seed-normal dot > 1 - 1e-10; one area-weighted normal per patch
mixedVert[v] = a convex and a reflex edge at v (is_same_offset_plane skips edges whose offset planes coincide, manifold_edge_orient decides
               convex or reflex), or a non-manifold edge, or an open boundary edge     # the only per-vertex class made here
planes:  PatchPlanes: patches that meet at a vertex with bit-equal normals are merged; c = max(n . v) + d (and min(n . v) - d on -n)
         only for patches that touch a mixed vertex with 0 < spread <= 1e-3 d          # same bits for every primitive that reads the plane
fast path: Inward, no filtered face, convex up to tau -> try_convex_inset; success returns to P6 directly (no P2 to P5)
```

Order in the code: the convex fast path runs before the wedge and corner planning, and the bisector caps and the octree drop (P2) are planned before the primitives are emitted; the umbrellas and rim edges are built before the first wedge is emitted.

**Names**: `canonicalize_coplanar_normals`, `PatchPlanes`, `is_same_offset_plane` (#2521: two faces at an edge whose offset planes coincide need no wedge), `manifold_edge_orient`, `try_convex_inset`.

**Failure modes**

- Patch averaging tilts the normals of near-antiparallel blades (#2062): the direction of `n1 + n2` is then that of the tilt. The wedges and corners of a blade take their bevel direction from the edge instead ([MITERED_BLADE_JOINS.md](../internal/design/MITERED_BLADE_JOINS.md)).
- A patch with spread is offset by its highest vertex, so most of its faces are off their own `d` by up to the spread; the rule is therefore active only when the spread is at most `1e-3 d` (`PatchPlanes`). Nothing was measured about this on the terrain case (#2979); no claim is made about its effect there.
- The per-plane rule fixed one family of 1-ulp membranes (#2363 cause 1, 2); it holds only for faces that read the plane. A primitive that computes its own `v + d n` brings the membrane back (see P2).

**Decisions and dropped ideas**

- The convex `Inward` fast path (`try_convex_inset`, #1806, #2022): the inset of a convex solid (a manifold sphere with `V - E + F = 2` whose vertices lie within `tau` of every face plane, `is_convex_sphere`) is the polytope cut from a box by the shifted patch planes (a patch that bulges by more than `tau` gets one plane per face), emitted as fans, welded within `1e-3 d` (`ConvexInsetWeldFactor`), and checked as every other result. It avoids the `O(n^3)` arrangement at needle tips. It accepts reflex edges up to a tolerance `min(1e-2 d, max(1e-6 d, 64 ulp))`, so the result is the same solid within the repair bound, not bit-identical to the general path.

- Its result must pass `NotCleanReason == ""` (no pure-contacts exemption, also with `SafeRounding = false`), the distance window and two depth checks; any failed check falls back to the general path (`ConvexInsetFellBack`).
- Dropped: a point-only global shared vertex pool for all primitives (design R2-B', #2524); the recommendation of the decision note, taken by the owner on 2026-12-11 [doc], is the per-plane canonical vertex set and triangulation, built in steps: the plane table and the clip book (P2). Dropped: exact rational construction of every offset vertex (tier L exact code, not worth the bounds proofs).

---

## 3. P2 Construction of the primitives

**Contract**

- In: faces with planes, umbrellas, mixed flags.
- Out: one flat mesh `combined` that holds the triangles of closed, strictly outward-oriented convex polyhedra, plus (with a provenance hook) the kind of every triangle (`WorkMesh`, `Prism`, `Wedge`, `CornerOuter`, `CornerOverlapSlab`, `OctreeFiller`).

**Invariants after the phase**

- Each polyhedron is closed and strictly outward oriented about its centroid, so its winding number is 0 or 1 everywhere; the sum `w(C)` over all polyhedra is therefore at least 0. If any emitted polyhedron fails the strict positive-orientation check (`nonPositivePolyhedron`), P3 takes the two-mesh path.
- Shared walls are triangulated by vertex id with one canonical diagonal per edge, so two pieces that share a wall emit the same triangles with opposite orientation; this is what P3 cancels.
- Two wedges of the same two offset planes meeting at a vertex have the same end cap (#2579): `WedgeClipBook` plans all wedges first and lets a clip plane that splits a cap clip every wedge that shares the cap, in one canonical order.
- A clip plane taken over from a neighbour (#2363) belongs to the shared cap, not to the wedge behind it. If it rises along that wedge's edge it would cut the wedge, and further on the edge itself (`0 d`: a small boss on a box face). Such a plane is tapered (`WedgeClipPlan.Tapers`): at the shared cap it keeps its bits, so both sides split the cap alike; toward the far cap its offset grows linearly until it is clear of that cap, and it is not passed on from there. A result with such a wedge was refused before, so it has to keep the upper distance bound with 2 % slack instead of 5 % (P5). Tests: `MeshMiteredOffsetRisingClipPlaneTests`, `MeshMiteredOffsetSharedCapTests`.

**Algorithm**

```
plan:        bisector caps (closed DoubleSided solids only): per-face cells with exactly cancelling walls that replace prisms, wedges and the corners
             at their interior core vertices; certified octree (Inward always, Outward opt-in; not with bisector caps or open/odd edges), built here
for each valid face f:           append_prism(f)          # bottom = input face, top = offset plane point per vertex, canonical edge diagonals
plan wedges:  for each manifold convex edge (pa -> pb): polygon of miter or bevel (MiterLimit), cap polygons, clip planes of endpoint faces
              (exact 180 degree fold: razor fold, special case)
emit wedges:  WedgeClipBook closes the clip planes over shared caps; emit_edge_wedge (CreateExtrudedPrism, then Clip only when clip planes exist,
              falling back to the wedge's own planes if the inherited ones collapse it)
non-manifold edges: one wedge per material sector under pi (Outward), per interior sector over pi (Inward); DoubleSided: exterior over pi on +n, interior over pi on -n (#1956)
corners:     per (vertex, umbrella) with at least two convex edges: strictly convex Tier-1 vertices -> Voronoi-cone cell with exact end-cap matching (C1, falls back to legacy);
             other corners -> emit_vertex_corner_clipped (clipped by the planes of the incident faces, back stop plane, bevel cap)
             a corner at a blade (an edge whose miter is longer than MiterLimit) is cut at the miter limit instead of dropped (#2062, MITERED_BLADE_JOINS.md)
             one convex edge, or only two offset planes, and a face that is off its offset plane -> append_flat_vertex_cells (#2363, below)
octree drop: buried prisms, wedges and corners were skipped where the octree proves them dead; the filler cuboids are emitted after the corners.
             Two fallbacks re-run the whole phase without the drop: OctreeFellBackThinRim (a rim corner was lost) and, Outward only,
             OctreeFellBackNoBenefit (fewer than OctreeMinDropsPerFiller = 10 drops per filler box)
```

**The cells over a vertex with one convex edge** (`append_flat_vertex_cells`, #2363). The faces of a patch take its mean normal, so an edge `e` of such a face is not exactly perpendicular to it (`|n . e|` up to about `1e-5` for a unit `e`). The offset planes of two such neighbours then meet in a line that does not run through the two prism corners `v + d n` at the edge, and the prisms stand apart at the vertex by about `1e-5 d`.

- With two or more convex edges the corner polyhedron covers this. With exactly one there was no polyhedron, and a hole about `1e-5 d` wide could reach down to `v`: a clean result with a vertex at `0 d`, refused by the check of P5.
- The cells are the tetrahedra of `v` and a fan of the polygon of the prism corners `v + d n` around `v`, bit for bit the prisms' points. Between the two corners of the convex edge they also take the points of the wedge's end, so the two share that polygon; without them a gap of an ulp stayed.
- They are added only at a closed umbrella where some `|n . e| > 1e-12`. All their points are at most `(1 + 1e-6) d` from `v` (a shifted plane: as far as its prisms), so they stay in the ball around `v` that the offset contains anyway.
- An open sheet (`DoubleSided`) ends flat at its rim, so near the rim the offset does not contain that ball. A vertex with a rim nearer than `1.002 d` gets no cells; a hole there is still refused.
- The exact orientation of each cell is tested, not `is_strictly_positive_polyhedron`: the rounded centroid of so thin a cell can lie outside it.
- A vertex on a straight crease of two planes (real model 42882) has two convex edges but no corner polyhedron, because that needs three planes. The same hole stayed between the ends of the two wedges. The polygon then has the wedge points of both edges. They are used up to the farther of the two corners at the edge, which a shifted plane puts a few `1e-6 d` farther out than `d`.
- Tests: `MeshMiteredOffsetNarrowFanTests`, `MeshMiteredOffsetFlatVertexCellTests`, `MeshMiteredOffsetFlatCreaseTests`.

**Where a region of bisector-cap cells ends** (`find_mixed_border_verts`, #2363). The cell of a face ends at the bisector planes to its neighbours around a vertex, and behind such a plane the neighbour's cell goes on. At the border of the region the neighbour can be an ordinary face, whose prism ends at its own edges.

- Only convex edges at the vertex: the cells contain the prisms and wedges, nothing is added.
- Only concave edges: near the vertex the nearest offset plane also belongs to the nearest face, nothing is added.
- Both kinds (`IsMixedBorderVert`): the core faces there and the edges between them get their ordinary prisms and wedges as well as the cells. The wedges are also recorded, so the corner polyhedron counts all convex edges. The vertex then has every piece that a vertex outside the region has.

Without these pieces a slit down to the vertex stayed open and the offset was refused.

**The wedge cross-section** (`emit_edge_wedge`; `n1`, `n2` the two face normals on the side being offset):

```
profile = [0, d n1, ..., d n2]
if |n1 + n2| > 1e-12:
   u = normalise(n1 + n2);  m = the lexicographically smaller of n1, n2 (#2051: two collinear wedges then get the same points, bit for bit)
   c = clamp(u . m, 1e-15, 1)
   if 1 / c <= MiterLimit:  one apex (d / c) u
   else: s = (1 - MiterLimit c) / sqrt(1 - c^2)
         two bevel points d (MiterLimit u +- s w), w the unit part of m orthogonal to u, if sin > 1e-12, |w| > 1e-12, s > min(1e-7 MiterLimit, 1e-6)
         and the six exact Orient3d tests of the fan at both ends agree; else one apex d MiterLimit u
else:                               # razor fold, n1 = -n2: an orthogonal bevel cap
   u = normalise(m x edge), turned away from the third vertex of the first face;  points d (n1 + MiterLimit u), d (n2 + MiterLimit u)
```

The wedge is dropped unless every fan triangle of the section has the same strict orientation at both ends; a negative one swaps `pa` and `pb`. With per-plane face rules the face points lie on the shifted planes (the same function as the prism caps) and a 4-point apex of two shifted patches is moved onto both (only if `1 - (n1.n2)^2 > 1e-6`), unless that inverts the section (#2607). Endpoint planes are clipped where `n . edge < -1e-6` and a profile point passes `1.001 d` along `n`; the clip tolerance is `max(1e-11 d, 1e-15 max|coordinate|)`; a clipped wedge with six times its volume below `1e-12 d^3` is not emitted. Tests: `MeshMiteredOffsetTests.RazorFold_DoubleSided_IsTheSlabExtendedByTheClampedMiter`, `MeshMiteredOffsetSharedCapTests`.

**The shared-cap key** (`WedgeClipBook`): a wedge is booked under `(isNegSide, refTriA, refTriB)`. Two caps are the same polygon if they have the same length and apex and their points are equal in the same or in the reverse order (`same_cap`, value equality). `Propagate` groups the wedge ends with the same cap at a vertex and, until nothing changes, hands a plane that splits one member's cap (points more than `Eps` on both sides) to the others; a shared wedge clips all planes in the order (normal, origin, offset, patch). Tests: `MeshMiteredOffsetSharedCapTests.Book_*`.

**Clipped corners** (`emit_vertex_corner_clipped`, in units of `d`): needs 3 distinct face planes. Box `[-B, B]^3` with `B = 16` doubled until `>= 4 MiterLimit`; clip tolerance `max(1e-11, 1e-13 B)`; a vertex at `0.5 B` or beyond rejects the corner (after the cut back described at the end of this paragraph). Edge planes are `dir . p <= min(0.02, 0.25 |e| / d)` (#2213); a back stop `-nAvg . p <= min(0.01, 0.25 |e| / d)` exists where an axis with `nAvg . n_i > 1e-9` for all `i` is found (normal sum, else negated edge sum, else the dual-cone centroid). Bevel and partner planes, and the boundary-rim planes of open sheets, also clip the box. With a back stop: a protrusion along `nAvg` beyond `MiterLimit (1 + 1e-5)` is clipped by `nAvg . p <= MiterLimit`, else each oblique outer apex (positive against all normals, 3 planes within `1e-4`) with `|p|` above that gets such a clamp; then, for every remaining outer apex, each edge plane it violates relaxes to `min(|e|/d, dir . p + 0.02)`. If the corner reaches `0.5 B`, it is cut back with the unrelaxed edge planes; a tip still longer than `MiterLimit` is cut by the offset plane of the face across the ridge (`ridge_plane_across`: the face across the edge opposite to the vertex, if the vertex lies on its inner side; every point within `d` of the vertex satisfies that plane, so the cut cannot open a gap); it is rejected only if it then still reaches `0.5 B` (#2363, the exposed vertex below). If no bevel cap was applied, a last clamp cuts every vertex direction still beyond `MiterLimit (1 + 1e-5)`. The corner is emitted if six times its volume is above `1e-12`.

In `Outward` and `Inward` a tip that still reaches the box after these cuts ends at the natural miter of the corner (`cut_tips`, below), if the face normals have a strict cone (`hasBackStop`). Without one the corner stays rejected: at a saddle it is unbounded, and at a knife edge (#2062) the cut would leave a gap of 0.90 to 0.95 `d`, so a corner with a blade edge is cut at the miter limit instead.

In `DoubleSided` the cut-back corner is bounded further, because nothing removes a tip that leaves the sheet (`Outward` and `Inward` union it with, or subtract it from, the solid). A vertex on the rim of an open sheet gets no cut-back corner: the sheet ends flush there, and the corner reaches the box only because no rim plane holds it (eg a finely stepped round rim that is reflex by noise). For the other vertices three planes, each at least `d` from the vertex, so no gap can open:

A corner of an open sheet can have the same long flat tip and still end inside the box (#3278). It ends at the natural miter too, unless that is above `MiterLimit`: such a corner has a bevel cap, whose corners rightly lie a little beyond the limit. The natural miter says nothing at a saddle, nor where a sliver with a stray normal lies among the faces. There a tip that comes out on the other side of a face of the vertex is cut at the longest miter of the vertex's ridge edges (`longest_ridge_miter`), again only below `MiterLimit`. Cutting every `DoubleSided` corner like this was tried and dropped: at a closed solid it takes away volume that `Outward` has. If the rounding then refuses the result, Compute runs again with these cuts 0.3 % and 10 % farther out (`sheet_tip_runs`), and after all other runs once with the plain union without cuts (`plain_union_run`, P4). "Open" is decided for each edge-connected part of the input, so a closed solid beside an open sheet keeps the corners of `Outward` and `Inward`. Tests: `MeshMiteredOffsetTwoSidedShellTests`.

- `rim_plane_across`: if the edge across is a rim, the plane flush with it. It is refused where a vertex of the umbrella lies beyond it (a reflex rim).
- `cut_tips`: vertices farther out than the natural miter of the corner (`natural_miter`: 1 / cos of the smallest cone around the face normals, `sqrt(2)` at a right-angled edge, `sqrt(3)` at a cube corner, 1 at a saddle; the wedges are separate pieces and keep their own reach) are cut at that distance. The other planes see only the faces next to the umbrella: a tip along an almost flat, narrow strip runs on past them (4.6 `d` on a real model). A corner that is unbounded before this cut stays rejected, except where a rim plane was refused, since no plane holds it there.
- `DoubleSided`, a ridge that splits into a narrow fan at a vertex (#2363, real model 120790): the tip runs along the ridge up to the box, and without the corner a slit down to the vertex stays open. Where the face normals have a strict cone (`hasBackStop`) this corner is cut at the natural miter too, as in the other two modes. An open rim of the same connected sheet within that reach ends it flush first (`clip_at_near_rims`, also rims beyond the umbrella), else it would stand out past the end of the sheet by up to `d`; left out there, a slit stayed that the distance check does not see next to a rim. The rim of another sheet close by does not cut, and a rim whose plane has the vertex on its outer side (the far side of a hole) does not either: both would leave a slit. Tests: `MeshMiteredOffsetSplitRidgeTests`.
- All modes, a flat tip of middle length (#2363, real models 442388, 1312953, 472049): between two nearly opposite edges the tip can end after the envelope `sqrt(3) * MiterLimit` and before the box check of step 5 (at `8 d` for `MiterLimit` 4 and below), and the cap of step 3 cuts only along its own axis. Such an offset was refused, or it was reported as a success with a vertex up to 5 % outside of the envelope. Step 7 measures the distance of the corner to the faces around the vertex and cuts what lies beyond the envelope, `MiterLimit * d` from its nearest point, until nothing does. A corner that is long but runs along a ridge keeps its length. Tests: `MeshMiteredOffsetLongTipTests`.
- `wall_plane_across`: if the edge across is a valley from this side, the offset plane of that face on its other side; else the tip runs through a thin wall. It clips after the box check, since it must not make an unbounded corner acceptable.

The distance check allows about 7 `d` at the default miter limit and does not see such a spike; the check for spikes does (P5). Reference for a closed solid: the volume of the shell is that of the outward offset minus that of the inward one.

**Spikes: where a corner stands out past the offset** (`cut_spikes`, step 8 of `emit_vertex_corner_clipped`, #3134). The planes above are those of the faces at the vertex. A corner that runs past its own edges can stand out over other faces, by several `d` over a flat or smooth face, and the result was a `Success`. Four ways lead there:

- Two nearly parallel faces: the common point of three offset planes lies far out (6.5 `d` for a vertex moved by `1e-4 d` on the chamfer edge of a bar), and step 3 relaxes the edge planes up to it.
- Two nearly opposite edges at a vertex near an edge: their overlap margins of 0.02 `d` leave a long flat tip between them.
- No plane holds the corner behind the faces: it runs through a thin wall and out of its other side; on an open sheet the corner of one side comes out on the other.
- A fold of an open sheet runs into the rim: only the planes of the folded faces hold the corner there, and it runs past the rim, where the sheet should end flat.

The rule: let `q` be the point of the input nearest to `x`. `x` belongs to the offset if it lies on or below the offset plane of every face that meets at `q`, since `x - q` lies in the cone of their normals there. Each vertex of a corner is tested (`OffsetPlanesAt.Excess`): first against the faces around `v`, which settles most of them, then against the whole surface by the tree.

- The vertex that stands out farthest is cut first, by the offset plane of the face it stands out over, until none stands out by more than `SpikeSlack` = 0.002 `d` (at most `MaxSpikeCuts` = 60 cuts).
- Never cut are the ball of radius `d` around `v` and the parts of the corner that belong to the offset whatever lies around (`OffsetPlanesAt.OwnParts`): the part over `v` itself, behind the edge planes, and the parts over its ridges, where a neighbour's plane can have cut the wedge shorter than the corner. The plane is moved out to spare them. If it then cuts nothing, planes between these parts and the tip are tried; a tip that none of them separates stays, and P5 has to see it.
- Beyond the rim of an open sheet there is no offset plane. If `q` lies on the rim, the overhang of `x` is its distance from the cone of the normals at `q` (the miters of the ridges lie in it). Above `RimOverhang` = 1.2 `d` the corner is cut at an overhang of `d`, by the plane between that cone and the point; the ball around `v` and the cone stay. Of the part over a rim vertex only the piece in the cone counts as its own, since the edge planes there leave everything beyond the rim.
- Which side `x` lies on is decided by the normals at `q`, weighted with the angles of the faces (`side_of`): straight above one face of a sharp ridge a point lies behind the plane of the other one.
- A corner is convex and covers its ball and its ridges, so a flat bulge between two ridges can stay (up to 0.28 `d` seen). Splitting such a corner would avoid it; not done, since it is rare and small.
- Relaxing no edge plane at all (the first cause) was tried and dropped: 40 of 1,152 tests failed, among them holes of 0.62 `d` where bisector-cap cells end.
- Not tried: moving the vertex's offset point to the one nearest to the vertex, or splitting it into several, as methods with one offset point per vertex do. Here the pieces are united exactly, so it is enough to end them at the right planes.
- Tests: `MeshMiteredOffsetSpikeTests`, `MeshMiteredOffsetSpikeInternalsTests`.

**Convex C1 corner** (`try_emit_c1_convex_corner`): needs at least 3 non-coplanar incident edges, each a manifold edge matched with an unclipped convex wedge of at least 4 profile points, and a cone axis; every slab face of the cell must match a wedge end cap one to one with no unsnapped vertex, and any miss falls back to the clipped corner. It makes the same clips at `rhs = 0` for the edge planes, no back stop. A vertex is excluded if it touches a coplanar patch of two or more triangles whose vertex heights spread more than `C1PatchPlanarityUlps` = 64 times the ulp of the largest world coordinate in the work frame (`compute_c1_non_planar_patch_verts`). Profile points of the wedges must satisfy the planes within `1e-6`; vertices snap to the pool of wedge points within `min(1e-6, 0.25 x the smallest pool distance)`, which must exceed `1e-12`. Tests: `MeshMiteredOffsetTests_ConvexC1CornersInternals` (the planarity slack: `CornerLift_NearCoplanarNonPlanarPatch_SkipsTopCornersAndMatchesBound`, `Float32RotatedSubdividedBox_SkipsBentPatches_WhileDoubleKeepsC1`).

**Names**: `append_prism`, `emit_edge_wedge`, `WedgeClipBook`, `emit_vertex_corner_clipped`, `cut_spikes`, `OffsetPlanesAt`, `build_bisector_caps`, `build_certified_octree`, `wedge_section_not_inverted` (#2607, reverts an inverted apex), `put_clipped_wall_points_behind_prism_walls` and `WedgeWallBehindPrismEnabled` (#2979, the wall nudge below), `OffsetPrimitiveKind` (`CornerOuter` the clipped corner polyhedron, `CornerOverlapSlab` the deliberate overlap slab of the corner).

Owner decisions of 2026-12-09 that bound this phase [doc, strategy note section 8.8.9]: Saddle Contract A (#2497, the smallest valid miter fill that contains all prisms and wedges) and the first C1 step for strictly convex Tier-1 vertices only (#2510).

**Failure modes (links to issues)**

- Membranes: shared caps or walls that differ in triangulation or by an ulp leave a hair-thin slab that the exact union keeps; it shows as a result vertex at `0 d` or `0.03 d` from the input (#2579, #2363 causes 1, 2, 4, #2979: the hinge crack, see the wall nudge below).

- Earlier diagnostics of the `0 d` vertex (#2640 comments 7664063844, 7664882626, 7665714758): neither `SimplifyFlatRegions = false` nor `PerPlaneFacesEnabled = false` removes it, and in the `Outward` provenance run only wedge triangles (5 to 8) meet there. Both fit the missing corner, which also occurs without shifted planes.
- The exposed vertex (#2640, #2363; fixed 2026-12-21): where the face normals at a vertex lie nearly on one great circle (a finely faceted cylinder, a crease that bends slightly) or a shifted patch plane meets a nearly parallel one, three planes meet many `d` out along an edge. The edge plane relaxed to that point let the corner grow to the box, the corner was rejected, and the gap between the end caps of the wedges reached the vertex (`0 d`). A vertex a little off a straight ridge lost its corner the same way: its two nearly opposite edges leave a flat tip `0.02 d / sin(gap)` long. The relaxation is not needed for coverage: beyond an edge plane the wedge and the prisms of that edge cover everything below the offset planes. The tip ends at the offset plane of the face across the ridge, where the offset ends. Smaller margins shorten the tip too, but below the rounding noise of the patch planes they left gaps in a sweep (0.6 to 0.98 `d`). Tests: `MeshMiteredOffsetExposedVertexTests`, `MeshMiteredOffsetTests_CutBackCorners`.

- Piece blow-up: unpartitioned overlapping prisms, deliberate overlap slabs (`rhs = 0.02`) and high-face corners give `O(n^3)` pieces (#1806, #2040, #2299, #2464, #2114). `MaxPieces` refuses with `BudgetExceeded` before triangulation.
- Thin blades and knife edges: a corner without a back stop got a spurious cone or was dropped (#2062; the `0.5 d` knife edge of #2363 cause 3; #2214). Solved by the joins of [MITERED_BLADE_JOINS.md](../internal/design/MITERED_BLADE_JOINS.md).
- Path sprawl: clipped and unclipped wedge builders, two corner builders, bisector caps and the C1 cell are parallel paths; every new change must remove one.

**Decisions and dropped ideas**

- Cancel before the boolean (P3) rather than rely on the boolean: exact opposite pairs of bit-identical triangles are removed; by linearity of the winding number on closed 2-cycles this leaves `w(x)` unchanged everywhere (Jacobson et al. 2013; Zhou et al. 2016).
- Dropped: culling triangles that lie inside other polyhedra before the arrangement (Cao 3.3): the cull step failed its kill rule (dead wedges are rarely inside one piece, 2026-12-11), and the second step-0 result removed 100 % of the all-dead wedges and still solved 0 of 8 Outward cliffs (#2363, comment 7631304823).
- Dropped: octree drop of buried pieces for `Outward` by default (valid-control rerun, #2363 comment 7669330426: 3 timeout to success and 4 timeout to refused against 5 success to timeout and 1 refused to timeout, median time ratio 1.13; an earlier sweep with a mismatched control was invalidated). Kept: `Inward` always uses it ([run] 7 of 11 inward cliff timeouts solved, #2363 comment 7630616390).
- Other killed lines of #2363, listed so they are not retried blindly: shrinking-ball pre-trimming, post-cancel excision with the cell graph, tubes of L2, near-coplanar plane sharing (Candidate A), the apex shift of a wedge whose faces differ in shift (Candidate B, `WedgeApexShiftConsistentEnabled`, default off), corners clipped in the absolute frame (`CornerAbsoluteFrameEnabled`, default off), corner-local facet merge, cluster-wise repair. [MITERED_SHELL_CELLS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MITERED_SHELL_CELLS.md) (#2040) is parked.
- Tested and not supported (#2979): on the terrain block all operand triangles on the outer walls lie exactly in their plane (0 ulp) in the failing and in the succeeding case, and snapping the wall vertices changed nothing. A shared exact plane definition for those faces is therefore not the cure for that case (section 9).
- The wall nudge (#2979, the hinge crack). After an endpoint clip (`poly.Clip` in `emit_edge_wedge`) each new point of a wedge wall is a rounded copy on the wall plane and can tilt by less than an ulp about the input edge against the unclipped wall of the face prism, which is the same plane; tilted outwards it leaves a hair-thin void that the union keeps and P5 refuses (a vertex at `0.03 d`). Before the clip the wedge and prism wall points are bit-equal.
- The step: a new point within `1e-9` of the wall length of a wall plane is moved by ulps (first step `2^-53` of its largest coordinate, growing by `1.5`, at most 80 iterations) along the wall normal, away from the wedge, until exact `Orient3d` puts it on or behind all four triangle planes of the prism wall quad (either diagonal is possible). The move is capped at `4e-9` of the wall length, beyond which the point stays as clipped. A point on both walls moves along the sum of the two directions.
- Limits of the nudge: wedges that share an end cap take the first wedge's result from `WedgeClipBook.NudgeMap` (key = the bits of the clipped point), so the shared cap still cancels bit for bit (#2579); a later wedge whose wall would need a further move keeps that point. A hinge point can leave the input surface by the move, which is inside the union only because the work mesh is part of it. The move is not rechecked against the clip face. Cracks of other kinds (wedge against wedge, above `0.9 d`) are not covered. Switch: `WedgeWallBehindPrismEnabled` (internal, default on).

---

## 4. P3 Cancel and exact boolean

**Contract**

- In: `workMesh` (the input in the frame) and `combined`.
- Out: the boundary mesh of the union (Outward), difference (Inward) or union of the sheet pieces (DoubleSided) as an exact arrangement result with exact vertices, handed to P4.

**Invariants after the phase**

- `CancelExactOppositeTriangles` removed pairs of triangles with bit-identical vertices and opposite orientation; the arrangement sees one closed 2-cycle (PWN: every cell has an integer winding number).
- `Outward`: the union is `w(M) + w(C) >= 1`. This holds only if `w(M)` is 0 or 1 everywhere, which a pre-check of `workMesh` alone establishes: an inside-out cell (or an undecided one) -> refuse `InsideOut`; winding above 1 -> `resolve_self_overlapping_work_mesh` (exact self-union, cells with winding at least 1 become the solid) and offset again; clean -> cancel across `workMesh` and `combined` into one unwelded 2-cycle plus an empty second operand (so the cell graph stays active).
- `Inward`: `Difference(workMesh, cancelled combined)` with cancellation inside `combined` only; its `InsideOut` and winding checks are made on that boolean's classification, after it (as for every two-mesh `Outward`). `DoubleSided` of open parts alone, a soup or overlapping solids: a single-mesh `Union` of `combined` with cancellation of shared walls and opposite prism bottoms.
- `DoubleSided` with clean closed solids `M` (the edge-connected parts without an odd edge; winding 0 or 1, checked by a boolean of `M` alone, which also says no when `MaxPieces` stops it; inside-out solids are turned over first) keeps the polyhedra of the two sides apart (#3278): `Difference(M + C_out + S, M - C_in - S)`, where `S` are the polyhedra of the open parts (none for a closed input; in the second operand only those whose box meets a solid). The winding of `M + C_out` is at least 1 exactly in the outward offset, that of `M - C_in` exactly in the inward one, so the shell is `Outward` minus `Inward`, united with the slabs of the sheets. Solids that touch along an edge are the exception: there the shell also has the wedge across the gap (P2). Where covered cut lines are left out, the two surfaces of the shell are computed by two booleans ([MITERED_COVERED_CUT_LINES.md](../internal/design/MITERED_COVERED_CUT_LINES.md)); both are judged at the size of the whole shell.
- `plain_union_run`: the last run of `DoubleSided`, only after a refusal: the plain union of the polyhedra of both sides without cut tips. It runs where solids touch along an edge and the distance check refuses the shell (`Inward` can have a gap there) or refuses a sheet with cut tips (seen where a sheet hangs on an edge of a solid), and where the rounding of the exact shell or of a sheet with cut tips left a defect. Such a result can still have a tip outside the shell.
- A triangle folded back by exactly 180 degrees gets a wedge on each side. In one union the part of a corner that lies on the other side of `M` stayed: `Outward` absorbs it into the solid, the shell showed it as a tip of up to `MiterLimit d`. The corners are those of `Outward` and `Inward`, without the extra planes of an open sheet (P3).

**Algorithm**

```
Outward:  if nonPositivePolyhedron: Union(workMesh, combined)                       # fallback, OutwardPreCheckFellBack, no cancel first
          else pre = ExactMeshBoolean(workMesh, empty, Union){SkipMeshOutput};      # winding of the input alone
               pre cancelled -> Cancelled;
               preOk and (InsideOut cell or InsideOutUndecided > 0) -> refuse InsideOut (direct exit);
               preOk and winding outside {0,1} -> resolve_self_overlapping_work_mesh (direct exit);
               preOk -> cancelled = CancelExactOppositeTriangles(workMesh + combined); Union(cancelled, empty)
               pre failed (e.g. BudgetExceeded) -> Union(workMesh, combined), uncancelled
Inward:   cancelled = Cancel(combined); Difference(workMesh, cancelled)
DoubleSided: cancelled = Cancel(combined); Union(cancelled, empty)
             clean closed solid: Difference(Cancel(workMesh + combined), Cancel(workMesh - combinedNeg))
after the boolean (Inward and every two-mesh Outward): InsideOut cell of the input -> refuse InsideOut;
          winding outside {0,1} -> resolve_self_overlapping_work_mesh    # these two checks use the boolean's own classification
options passed on: SafeRounding, StrictRounding = SafeRounding, AcceptThinRemovedThickness (non-zero only in run 3), RoundingMaxDisplacement,
                   RoundingDegenerateArea, RoundingRetryOrders = RepairRetryOrders, MaxPieces, CellGraphMinMeshes = 2, CellGraphMinPatches = 64
after the boolean the checks run in this order: Cancelled, BudgetExceeded, InsideOut, winding outside {0,1}, then a failed boolean (RoundingNotClean)
resolve_self_overlapping_work_mesh: a negative-winding check first (InsideOut), then an exact self-union without MaxPieces, RoundingDegenerateArea or cell-graph
         settings; a failure there is InvalidInput; the offset is rebuilt from the resolved mesh once (a second need is InvalidInput)
```

**Names**: `CancelExactOppositeTriangles`, `resolve_self_overlapping_work_mesh`, `ExactMeshBoolean`, `CellGraphMinMeshes`, `CellGraphMinPatches`, `OutwardPreCheckFellBack`.

**Failure modes**

- `BudgetExceeded` (the predicted piece count of the exact arrangement above `MaxPieces`, checked before triangulation; not a count of P2 polyhedra): the cost grows with the pieces, about linearly for most inputs, cubically where `d` exceeds the local thickness of a finely tessellated sharp feature.
- Time: a terrain-sized input of 7920 triangles takes 32 s unretried (a refusal) and 56 s with `RepairRetryOrders = 3` ([run] #2979 comment 7816624651); the cliff cases of both modes are dominated by global collisions of distant pieces (the medial-axis side of the offset), not local overlap ([run] #2363 comments 7624809213, 7630616390).
- A refusal of the first boolean with `RoundingNotClean` at `d < 1e-4` of the diagonal triggers one more run with the small-offset degenerate area (P4).

**Decisions and dropped ideas**

- A bit-identical cancel is exact and cheap, so it replaces any tolerance weld of coarse radius (dropped: weld by radius, it moves vertices by up to `d`-scale amounts).
- Dropped: output-sensitive exact boolean and hierarchical exact union as part of this class (both are exact-boolean topics; see its document).

---

## 5. P4 Rounding

**Contract**

- In: the exact result of P3 (every vertex an exact point).
- Out: the result in doubles and `RoundingClean`, or `Failed` (`RoundingNotClean`; a repair that reaches its effort limit, `EvaluationLimitReached`, is a `RoundingNotClean` refusal, too). The repair counters live in `ExactMeshBoolean`, not in `MeshMiteredOffset`.

**Invariants after the phase**

- With `SafeRounding`: the rounding repair (`MeshRoundingRepair`, inside `ExactMeshBoolean`) ends with no intersecting pair, no false contact and no degenerate triangle, or the call refuses (`StrictRounding`).
- Every vertex moved at most `RoundingMaxDisplacement = min(1e-5, 0.05 d / max(1, diag))`, diag the diagonal of the bounds of `combined`, `combinedNeg` and (unless `DoubleSided`) `workMesh` (tied to `dWork` so a repair at small `d` never moves the surface by multiples of `d`).
- Removed slivers: components thinner than `1e-5 d` that the repair removes are accepted as a documented bound (`AcceptedRemovedVolume`, #2642, #2654), only in run 3 of `compute_runs` (P0), after the default and small-offset runs were refused.

**Algorithm**

```
exact vertices -> nearest doubles (one rounding)
MeshRoundingRepair.Apply: local verified edits (contraction, flip, zip, move, vertex removal), pair-test budget per part (PairTestsMaxParts 8, PairTestsDefectScale 20,000 per defect; #2763, #2923)
if clean: done
if SafeRounding, RepairRetryOrders > 0 and 1..5 degenerate triangles left (no intersection, contact, effort limit, scale flag, outside-range flag):
    for variant in 1..min(3, RoundingRetryOrders): repair the saved copy of the result mesh from before the first repair with another edit order (`OrderVariant & 1`: largest bad triangle first, `OrderVariant & 2`: other collapse direction first); first clean result wins
in the last run (after a refusal, conflict search on), with RepairRetryOrders = 0: the same three orders for 1..20 degenerate triangles left, each with every stage of the repair, side by side on several threads; the clean one with the smallest number wins, whichever ends first (`RoundingLastOrders`, `MeshRoundingRepair.FirstClean`, #2764, #3697)
if refused with RoundingNotClean and d < SmallOffsetLimit (1e-4 of the diagonal): compute_runs runs the whole offset once more with rounding_degenerate_area = min(1e-12, 1e-4 (dWork / diagInput)^2)
```

**The repair's constants** (the defaults of `MeshRoundingRepair`; P4 and P6 override some): `MaxDisplacement` 1e-5 (P4 lowers it, above), `DegenerateArea` 1e-12, `MaxPasses` 4, `MaxEvaluationsPerDefect` 50, `MaxPairTests` 5,000,000, `PairTestsDefectScale` 20,000, `PairTestsMaxGrowth` 4, `PairTestsMaxParts` 8, `PairTestsPartTriangles` 1000, `MaxStripTriangles` 64, `UlpFactor` 256 (0 in P4, which rounds strictly, and in P6), `AbsoluteTolerance` 0, `RemoveTinyComponents` on. P6 lowers `MaxDisplacement` to `min(1e-5, 0.05 d / diag)`, and P4 can lower `DegenerateArea` for small offsets. Tests: `MeshRoundingRepair*Tests`.

**Names**: `MeshRoundingRepair`, `OrderVariant`, `RoundingRetryOrders`, `RepairRetryOrders`, `RoundingMaxDisplacement`, `RoundingPairTestsDefectScale`, `PairTestsMaxParts`, `AcceptedRemovedVolume`, `compute_runs`.

**Failure modes**

- The repair is chaotic in its edit order; the leftover is 1 to 5 degenerate triangles at distance `d` at convex or flat input edges ([run] #2363 comment 7725700669: all 7 cases analysed end in that leftover; none of the 22 refusals involved the fast path). A bound factor above 1 on the drift bound rescued 4 to 5 of 14 refusals but created 1 to 4 new ones at 1.01 to 1.1 and none at 1.5 (not monotone, [run] #2641 comment 7783461052): the repair is not a function of the bound alone.
- The retry (opt-in): [run] 26 of 40 qualifying refusals rescued, 0 bad, 1708 earlier successes with identical triangle counts (step-0 probe, #2641 comment 7795004681; not a mesh hash); library control, retry on (run 49976069007) against off (50017544890), #2641 comment 7807338616: non-budget flips 24 to 11, non-budget refusals 88 to 62, 26 control refusals became successes, none the other way; one rescued case took 2.34 times the time (waived by the owner; #2641 comments 7800995619, 7803040630). Every boolean keeps a copy of its mesh from before the repair while `RepairRetryOrders > 0`.
- Classes outside the retry: more than 5 degenerate triangles left; a vertex below `0.95 d` (P5); pair-test budget stops (the 12 merged-front prism pairs need 5.0 to 8.1 million tests, [run] #2763 and PR 2891).

**Decisions and dropped ideas**

- The repair-order retry ladder (#3007) is an opt-in option (owner OK 2026-12-17); the 2026-12-15 input-order retry of #2363 was a different, abandoned idea. The default flip is open (section 9).
- Dropped: loosening the drift bound as a ladder (a loosened threshold is owner-only and not monotone); dropped: frame-independent tie-breaks in the repair (they would change successful outputs and only move the flips, structural review of 2026-12-16 in the thread notes).
- Decisions of the owner that shape P4 and the octree drop [doc, `HANDOVER.md`]: the pair-test budget per part (PR 2891) and its growth from 20,000 defects (option B, PR 2923, 2026-12-16); the `Inward` octree drop default-on with accepted triangulation differences (#2643, 2026-12-12); the C1 corner rounding-film bound (symmetric difference at most 8 ulp times the area, 2026-12-09).

---

## 6. P5 Result check and cleanup

**Contract**

- In: the rounded result in the frame.
- Out: the checked and, where it pays, simplified result; or `Failed`.

**Algorithm**

```
verify_result_distances(result, input): for every vertex, dist = distance to the input surface; slack = 64 ulp of the coordinate scale
    dist > MiterLimit sqrt(3) 1.05 d + slack          -> Failed (too far; 1.02 instead of 1.05 if a wedge has a tapered clip plane, P2)
    dist < 0.95 d - slack                              -> Failed (too near), unless DoubleSided and the vertex is within 1.10 d + slack of a boundary edge (segment BVH)
verify_no_spikes(result, input): every vertex is at most 0.3 d past a piece of the offset -> else Failed ("the result has a spike")
try_simplify_coplanar_faces (if SimplifyFlatRegions): CoplanarSimplifier on a work budget; the candidate is checked (closed, clean when SafeRounding, volume, distance window);
    a localized self-intersection locks the pairs' vertices and retries up to 2 times, bailing out above FinalCheckPairCap pairs; else the unsimplified result stays
both run inside compute_in_work_frame right after the boolean, also with SafeRounding = false (the simplifier then skips the cleanliness checks)
compute_once, before P6: an empty result is Empty for Inward, Failed for Outward and DoubleSided
```

**Names**: `verify_result_distances`, `verify_no_spikes`, `try_simplify_coplanar_faces`, `CoplanarSimplifier`.

**Invariants after the phase**

- Distance window (`verify_result_distances`): every vertex lies between `0.95 d` and `MiterLimit * sqrt(3) * 1.05 * d` from the input surface (`DoubleSided`: a vertex within `1.10 d` of any open boundary edge is exempt from the lower bound only, via a segment BVH of the boundary edges). The bound was `0.90 d` until #2740 (owner 2026-12-21): a `0.93 d` notch passed.
- No spike (`verify_no_spikes`, `OffsetPlanesAt.Belongs`, #3134): a vertex farther than `1.3 d` is at most 0.3 `d` (`ResultSpikeSlack`: the bulges above are allowed) past the offset planes at its nearest point, or past the wedge of an edge or the corner of a vertex within the upper bound of the window (the miter of a sharp edge can rightly stand over another face). It is a net behind the cuts of P2, not a proof: in reach of a blade (an edge whose miter is longer than `MiterLimit`) or of an edge with more than two faces it accepts more, because the ends of the miters are not planes of faces there. No other run follows this refusal: `plain_union_run` cuts fewer tips, and it had turned a refused tip of 1.7 `d` into a `Success` with one of 3.9 `d`.
- Simplification (`try_simplify_coplanar_faces`, `CoplanarSimplifier`, #2080): flat patches get one fixed plane from their largest non-sliver triangle; redundant interior and straight-crease vertices are removed with exact 2D `Orient2d` and `InCircle`; seams, boundary edges, non-manifold edges and contacts are locked. The candidate must be closed, clean, volume-consistent and inside the window; localized self-intersections lock the offending 1-rings and retry up to two times (#2345, #2416), else roll back to the unsimplified result.

**Failure modes**

- A result vertex far below `0.95 d`: a membrane, notch or missing corner left by P2 (`0 d` at an input crease, #2579, or at an exposed vertex, #2363; `0.5 d` knife edges, #2363 cause 3; thin blades, #2062; `0.03 d` on the terrain block, #2979).
- Before #2416 (merged 2026-12-08), sub-ulp origin shifts flipped whether a few localized triangles crossed a fold in the simplifier's candidate, and the triangle count changed up to 4.7 times on one case (#2345, [doc] strategy note).

**Decisions and dropped ideas**

- The window and the cleanliness check are the safety net, not a proof; the independent oracle (`MiteredOffsetOracle`: sampled containment with a winding tree, exact convex reference) is a test-time tool only; the Thingi10K driver runs it on every `Success` row.
- Dropped: simplification with exact plane provenance pass-through (R5-B, only if a B-rep consumer needs it).

---

## 7. P6 Unscale and world repair

**Contract**

- In: the checked result in the frame; the origin and scale exponent of P0.
- Out: the result in input units; `Contacts` (exact touching vertex positions duplicated for `DMesh3`).

**Algorithm**

```
SafeRounding off: count contacts, RoundingClean = false, unscale, done (no cleanliness check)
origin == 0:  NotCleanReason in the frame (an exact power-of-two unscale cannot change it); refuse unless "" or pure contacts; unscale by ScaleB
origin != 0:  record exact point ids; unscale; has_new_false_contact on the unscaled mesh; NotCleanReason on a copy shifted by a power of two
              if the largest exponent is beyond 100 in magnitude (extreme_world_shift);
              if defects: MeshRoundingRepair on that copy (SharedPositionsTouch, UlpFactor = 0, AbsoluteTolerance = 0, PointIdF,
              MaxDisplacement = min(1e-5, 0.05 dCheck / max(1e-300, checkDiag))), shift back, re-check; then verify_result_distances again in the frame
```

**Failure modes**

- World-space false contacts or degeneracies created by the UTM unscaling; refusal when the world repair cannot clear them within its bound; an unscale that overflows fails. With `SafeRounding = false` the world check is skipped. Exact touching contacts alone are accepted (`is_pure_contacts_only`). A world repair that empties an `Inward` result gives `Empty`.

**Names**: `unscale_mesh`, `has_new_false_contact`, `extreme_world_shift`, `MeshRoundingRepair` (world mode).

---

## 8. Cross-cutting

### 8.1 Modes and their paths

| Path | When | Notes |
|---|---|---|
| Convex inset fast path | `Inward`, convex solid up to the tolerance of P1 | no boolean; #1806 |
| Single-mesh Outward | closed input, all polyhedra positive, pre-check clean | one 2-cycle plus empty operand |
| Two-mesh Outward | nonPositivePolyhedron, or the pre-check fails (not by `Cancelled`) | `OutwardPreCheckFellBack` (also set on the direct pre-check exits) |
| Self-overlap resolution | winding above 1 in the input | one exact self-union, then offset again |
| Bisector-cap cells | closed `DoubleSided` solids, per qualifying region; no octree drop with them | #2299, #2464, #2424 |
| Octree drop | `Inward` always, `Outward` opt-in | certified cuboid fillers |

### 8.2 Determinism

- Every step is a function of the work frame; `2^k` input scalings give bit-identical results (the invariance tests assert bit identity for the exact similarities of `Similarity.All()`, the power-of-two scalings); rotations and mirrors give a clean result of the same status in most, not all, cases (#2764).
- No parallel loop exists in the construction; the exact boolean and the repair carry their own determinism tests.

---

## 9. Open problems seen through this document (2026-12-17)

| Problem | Phase | What the document shows |
|---|---|---|
| #2979 terrain block refused (7920 and 3024 triangles) | P2 and P4 | 7920: one degenerate triangle is left (P4), rescued by the retry at 56 s ([run] #2979 comment 7816624651). 3024: the exact union keeps a double-sided membrane on wedge, prism and corner faces (P2); P4 ends clean, so the retry cannot act, and P5 refuses. It lies on an interior grid line; the wall faces are exact. Cause (found 2026-12-18): the hinge crack of the wall nudge in section 3; with the nudge the 3024-triangle case is a clean success (the repository test is a smaller analogue, a terrain block of 560 triangles). The 7920-triangle case is the P4 case named first in this row (#2979 comments 7818622864, 7820852425, 7820908067, 7834407037). |
| #2640 result vertex below `0.9 d` (closed 2026-12-17, folded into #2363) | P2, checked in P5 | Not caused by `SimplifyFlatRegions` or the per-plane rule (both tried off, #2640 comments 7664063844, 7664882626). In the `Outward` provenance run only wedge triangles met at the vertex (comment 7665714758). Cause found 2026-12-21: the corner of the vertex was rejected (the exposed vertex in section 3). The #2979 terrain block is separate: its vertices stay with `SafeRounding` and the simplifier off (own trace, #2979 comment 7818070559). |
| #2641 retry as default | P4 | The retry only acts on a refusal, so it cannot change a success. A default flip needs a mesh hash of the successes on a runner corpus (the earlier check compared triangle counts), the oracle on rescued results (the driver runs it on every success row, 0 failures so far) and a memory measurement (with the retry on, every boolean with `SafeRounding` keeps a copy of the result from before the repair; with `RoundingRetryOrders = 0` it keeps none). |

What the document shows: the three problems sit in different phases. P4 problems get more orders and a larger budget. The `0 d` and `0.03 d` vertices are P2 construction defects that P4 cannot reach. The reading "faces on one shared exact plane would remove the fins" is not supported: the plane table already exists and the wall faces are exact. The terrain fins need a trace of the sloped faces along the grid line, not a plane-definition change.

---

## 10. Tests and oracles: which check guards which guarantee

| Guarantee | Check |
|---|---|
| Result is an exact-ish offset: containment against a reference | `MiteredOffsetOracle` (sampled containment with a winding tree, exact convex reference), used by `MeshMiteredOffsetOracleTests` and the real-data driver `benchmarks/MeshMiteredOffsetThingi` |
| `2^k` scalings give bit-identical results | invariance tests over the exact similarities of `Similarity.All()` (the check is `s.IsExact`), e.g. `MeshMiteredOffsetCellGraphTests`, `MeshMiteredOffsetConvexInsetTests`, `MeshMiteredOffsetCreaseVertexTests`, `MeshMiteredOffsetSharedCapTests` |
| Shared caps and per-plane faces (membranes) | `MeshMiteredOffsetSharedCapTests`, `MeshMiteredOffsetCreaseVertexTests`, `MeshMiteredOffsetTests_WedgeWallBehindPrism` (the nudge at unit level and a terrain block through the pipeline) |
| Convex inset fast path | `MeshMiteredOffsetConvexInsetTests` |
| Bisector caps, cell graph, thin acceptance, small distances | `MeshMiteredOffsetTests_BisectorCaps`, `MeshMiteredOffsetSharedCellBorderTests` (where the cells end), `MeshMiteredOffsetCellGraphTests`, `MeshMiteredOffsetTests_AcceptThin`, `MeshMiteredOffsetSmallDistanceTests` |
| Repair retry ladder (opt-in) | `MeshRoundingRetryOrdersTests` |
| Real inputs: refusal and flip classes | the Thingi10K runner workflow `mitered-offset-thingi.yml` (runners only), rows in the job logs |

## 11. Maintenance

Constants of P2 to P5 that the sections above do not carry, verified in the code at the time of writing:
- P2 bisector caps: `MaxBisectorVertexValence = 32`; a vertex takes a Voronoi-style cap only if every unique normal has `n_i . nAvg > 0.70` (a strict cone of about 45 degrees half-angle).
- P1 convex fast path: `ConvexInsetCheckBudget = 2^22` checks.
- P4: `RoundingMaxPairTests = 5,000,000`, grown with the initial defects by at most `RoundingPairTestsMaxGrowth = 4` (see the P4 decisions).
- The `DoubleSided` orientation (`orient_manifold_components_deterministically`, P1) is a breadth-first walk over edges with exactly two valid triangles, edges in sorted key order, seeds in triangle order (after the canonical input order). A component that cannot be oriented (a Moebius strip) keeps what the first path to each triangle gave it; there is no other tie-break.

A change to a phase's contract, to a constant named here or to an owner decision updates this file in the same PR (`tools/check_docs.py` checks that the names on the **Names** lines exist; `tools/check_doc_constants.py`, run by hand, compares the constants written next to names with the code; neither checks the other claims). A new failure class gets a row in section 9 with its phase. Numbers tagged [run] are dated by their source and are not refreshed unless re-measured.
