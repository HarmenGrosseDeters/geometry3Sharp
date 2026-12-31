# Structural stability: support graph, load paths and toppling for solid pieces

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tier M (non-exact code that calls exact
operations; section 7 names the parts that would be tier L if chosen).
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`). Second user: the Cleavestone demo
(`demos/Cleavestone/src/Cleavestone.Core/Geometry/StructuralAnalysis.cs`), which has its own support BFS.

## 1. Problem

Both games answer the same questions with their own code: which pieces still stand after a hit, which fall, and which way
a tower tips. Neither answer is checked against a definition.

The siege (`SiegeWall.cs` on PR #177):

- **Tower toppling** (`CheckTowerStability`): centre of mass from `MeshMeasurements.MassProperties`. Support points are
  all vertices within 0.70 m above the piece's own lowest point, with no terrain query and no contact with other blocks.
  The hull is a private monotone chain in doubles, and the CoM may lie up to 5 cm outside it and still count as stable.
  The topple direction runs from the mean of the hull vertices (not the area centroid) to the CoM. The landing point uses
  the vertex average, not the CoM.
- **Collapse** (BFS after an impact): a block is grounded if its AABB bottom is within 0.55 m of five terrain samples. A
  block is supported if the XY overlap of its AABB with supported blocks below covers 45 % of its AABB footprint. There is
  no adjacency graph: each step rescans all pairs (O(n²) per step). Only tiers hit in this impact are checked.
- Tests: the collapse test asserts only the breached volume and closed meshes, not which blocks fell. Timings (0.11 ms
  warm, 12.6 ms cold for one tower check) come from the PR body only, with no machine named.

Cleavestone: a support BFS over connected components with an AABB-tree contact tolerance of 0.06, and a "cantilever"
rule on AABB centres. Its design note cites a CoM-vs-support-polygon check that does not exist in the code.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Mass, CoM, inertia | `MeshMeasurements.MassProperties` (doubles, integrals relative to the first vertex; result depends on triangle order) | public, upstream; outside the determinism-proof scope |
| Pieces and adjacency | `SolidFracture.Pieces`, `Contacts` (pair, shared area; found by bit-identical reversed triangles; inner faces carry `InteriorGroupID`) | public; contacts have no geometry |
| Contact faces between touching solids | `ExactMeshPartition.Interfaces()`, `NeighborsOf`, `ExtractInterface(a, b)` (mesh with normals from a to b) | public, tier L; needs exactly coplanar contact |
| Exact 2D hull | `ConvexHull2` with `QT_DOUBLE` (exact `Orient2d`) | public; may keep collinear points |
| 2D containment | `Polygon2d.Contains` (floating-point `IsLeft`), Clipper2 `Intersection` and `Union` (integer grid, 2^k exact) | public |
| Components | `MeshConnectedComponents` | public, upstream |
| Statics, support polygon, load path | none | missing (grep over code and docs) |

## 3. How others solve it (prior art)

- **Support graphs in game destruction.** NVIDIA Blast (BSD-3) stores chunks with a support graph whose edges are bonds
  with an area, a normal and a centroid. "World" bonds anchor to the static world, and a chunk island with no path to the
  world becomes dynamic. Unreal Chaos uses connection graphs between clusters with strain thresholds
  ([Destruction Overview](https://dev.epicgames.com/documentation/unreal-engine/destruction-overview)).
- **Stability of block assemblies.** Whiting, Ochsendorf and Durand 2009, "Procedural Modeling of Structurally-Sound
  Masonry Buildings" (SIGGRAPH Asia), test a block assembly by a linear program on interface forces with friction cones.
  Our 2D rule "CoM inside the support polygon" is the single-body special case on a flat support.
- **Toppling.** A rigid body on a planar support topples when its CoM projects outside the convex hull of its contact
  region. This is textbook statics, and every physics engine uses it implicitly.
- Prior art for a cheap game rule: Blast's bond graph with world bonds. We copy the idea, not the code.

## 4. Proposal

### 4.1 `SupportGraph` (tier M)

Input: a set of closed pieces, a ground (a terrain mesh or a height function), and a contact rule. Output, deterministic:

- **Contacts with geometry.** For each touching pair: the contact patch (triangles), its area, centroid and mean normal.
  - Pieces from `SolidFracture`: patches are found by matching the reversed `InteriorGroupID` triangles of two pieces.
    This is exact, because `SolidFracture` already shares the inner faces bit for bit. A small public extension of
    `SolidFracture.Contact` (patch triangle ids, centroid, normal) would avoid the second match.
  - Separate solids with a gap (the siege courses are 0.08 m apart): a contact tolerance is required. Candidate pairs come
    from the AABB tree, and patches are the faces whose distance is at most the tolerance, with opposite normals. This is
    floating point, not exact, and the note says so. An exact route through `ExactMeshPartition.Interfaces()` works only
    for coplanar contact, so it is not the default.
- **Ground bonds.** Faces of a piece within a tolerance of the ground and facing down.
- **Bearing faces.** A contact counts as bearing for the upper piece if its normal lies within a friction cone around
  "up" (the cone is a parameter of the rule; Voronoi break faces are inclined, so a cone is needed).
- **Queries:**
  - `Grounded(piece)`: is there a path of bearing contacts to the ground? Computed for all pieces by one BFS from the
    ground bonds over the adjacency list (O(V + E), not O(n²)).
  - `Remove(pieces)` returns the pieces that lose every path to the ground. This is the collapse set.
  - `SupportPolygon(piece)`: the convex hull (`ConvexHull2`, exact side tests) of the bearing patches projected to XY.
  - `Topples(piece, out direction)`: CoM outside the support polygon. The direction runs from the nearest point of the
    polygon to the CoM. An optional margin is a parameter of the rule.
- Determinism: pieces and contacts in a fixed order (by input index), BFS in that order, results bit-identical on a
  second run and under 2^k scaling (CLAUDE.md invariance test). `MassProperties` depends on triangle order, so pieces are
  passed in a stable order; a permutation test documents the effect.

### 4.2 What it does not do

No forces, no friction solve, no dynamics. A force-based check (Whiting et al.) is a later option if the game needs
arches or cantilevers that stand by friction. The rule here is conservative only in the cases it states: a piece with
no bearing path falls; a piece with a path but the CoM outside its support topples.

## 5. Interface sketch

```csharp
public sealed class SupportGraph
{
    public SupportGraph(IReadOnlyList<DMesh3> pieces, ISupportGround ground, SupportRule rule);
    public SupportGraphStatus Compute(CancellationToken ct = default);
    public IReadOnlyList<PieceContact> Contacts { get; }   // A < B, Area, Centroid, Normal, Bearing(A on B / B on A)
    public bool IsGrounded(int piece);
    public IReadOnlyList<int> RemoveAndCollect(IReadOnlyList<int> removed); // pieces that lose support, sorted
    public bool Topples(int piece, out Vector2d direction, out Polygon2d support);
}
```

`SupportRule`: contact tolerance, friction cone half-angle, ground tolerance, topple margin. Length parameters must
scale linearly with input scale (or be expressed relative to piece/scene scale, per `REVIEW_CHECKLIST.md` class 2). The
names are open. A constructor from a `SolidFracture` result fills the contacts without the tolerance search.

## 6. Integration into the siege

| Today (PR #177) | With `SupportGraph` |
|---|---|
| AABB overlap ≥ 45 % per block, O(n²) per step | Bearing contacts between real faces, one BFS over the adjacency list |
| Ground = AABB bottom near five terrain samples | Ground bonds against the terrain mesh (or the height function) |
| Tower support = vertices within 0.70 m of its own bottom | Support polygon of its bearing contacts, including the block it stands on |
| Topple direction from hull-vertex mean, landing from vertex average | Direction from the support polygon to the CoM; landing from the CoM |
| Only struck tiers checked | The graph is global; a breach in a lower tier can bring down an upper one, as in the real wall |
| Collapse test checks volume only | Tests check the exact collapse set |

With the pre-fractured blocks of `GAME_DESTRUCTION_EDITS.md` (proposal), the contacts of each block's cells come from
`SolidFracture` for free, and detached cells drop out of the graph.

Gameplay effects: undermining (sappers, the moat flood) can bring a wall down without a direct hit; a tower notched on the
enemy side topples outward for the right reason; players can read collapses because they follow the visible contacts.

## 7. Task brief

- **Goal:** a public `SupportGraph` that answers grounded, collapse set and topple for closed pieces, deterministically.
- **Scope:** a new class (`mesh_ops/` or `queries/`), an optional small extension of `SolidFracture.Contact` (additive
  fields), tests, a guide section, a docs example with a procedural wall and tower.
- **Non-goals:** no change to the behaviour of upstream classes (`MassProperties`, `ConvexHull2`); no forces or dynamics;
  no change to exact code. If the exact `ExactMeshPartition.Interfaces()` route is wanted, that part is tier L.
- **Interface:** section 5. Status enum with `InvalidInput`, `OpenPiece`, `Cancelled`.
- **Acceptance:**
  - Oracle cases built procedurally with known answers: a stack of boxes (removing the bottom box drops all above it); a
    symmetric lintel resting on two upright piers (stands while both piers remain; removing either pier drops or topples
    it); a leaning block whose CoM overhangs its footing (expected to topple under the no-force rule of section 4.2); a
    notched tower (topples toward the notch, direction within 1° of the analytic one); a cantilever beyond its CoM
    (topples) and short of it (stands).
  - The collapse set of 200 random removals on a procedural three-ring wall equals a brute-force reference that tests every
    pair of pieces (no adjacency list) on the same rule.
  - Invariance over `Similarity.All()` (bit-identical sets and directions at 2^k scales, with `SupportRule` length
    parameters scaled by 2^k with the input); reuse test (compute twice); repeated runs equal.
  - Speed: a wall of 64 blocks with 5 cells each: build at most 20 ms, `RemoveAndCollect` at most 1 ms (median of 5, the
    machine named). If the build is slower, the contact search is the first lever.
- **Sources:** Blast and Chaos docs (concepts only), Whiting et al. 2009, textbook statics. List in the matching
  `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).
- **Budget and stop rule:** one session, one PR. Stop and report if the tolerance contact search cannot meet the oracle
  cases without per-case tuning.
- **Report:** one PR, independent review (non-exact classes; the class for new public API).

## 8. Open questions for the owner

1. Is the rule "bearing path to the ground, CoM inside the support polygon" enough for the game, or should friction-held
   arches stand too (a force-based check, more work)?
2. Should the tolerance contact search for separate solids be in the library, or should the game keep its blocks touching
   exactly (no 0.08 m gap), so that the exact and cheap `SolidFracture`-style matching suffices?
