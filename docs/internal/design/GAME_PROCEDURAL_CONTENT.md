# Procedural content for games: wall kits, deterministic noise, rocks, buildings and characters

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tier M for new public generators/helpers
(P1 docs example only is tier S; P5 `SheetCut` is tier M over public CDT or tier L if adding new exact splitting; no
change to existing exact code).
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`). Other users: the Vigil village
(`HouseBuilder` in `src/LanternLane.Vigil.Core`), and the game's character pipeline.

## 1. Problem

The siege builds its content from boxes and hand-written shapes. Today (PR #177):

- **Walls** are oriented boxes from `TrivialBox3Generator`, shortened by a length factor of 0.985 so that corners do not
  overlap. That leaves gaps at the corners. No miters, no crenellations, no gates. `CreateBeveledBox` does not bevel.
- **Crater solid:** a hand-made UV sphere displaced by sin/cos noise. The boolean input depends on libm, whose last bits
  differ between runtimes and platforms (see `GAME_DETERMINISTIC_ASSETS.md`, proposal).
- **Environment** (rocks, trees, props) is built from Godot primitives.
- **Buildings:** `HouseBuilder` in Vigil.Core already builds village houses with `PolygonRoofGenerator` and the straight
  skeleton, but the siege does not use it.
- **Characters:** SDF → `MarchingCubes` → `Reducer`, baked; custom heat-diffusion weights in the game's `Skinning.cs`.
  The 3D `Cloth.cs` is position-based dynamics with no cut; a 2D bend `Cloth.cs` has a floating-point `Cut`.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Wall along a path | `RailSweepGenerator` (profile with holes along a rail, `MiterLimit`, caps, groups, `VerifyClean`) | public; closest match for walls |
| Openings and crenellations | mesh booleans (exact) | public |
| Blocks that touch exactly | `ExactMeshPartition` (single arrangement, conformal bit-identical interfaces, tier L); `SolidFracture` (shared inner faces, bit-identical); `SolidPlaneCut` (single cuts only; `CutFacesMatch` may be false when `IsExact` runs) | public |
| Roofs and buildings | `PolygonRoofGenerator`, `StraightSkeleton2d` | public |
| Rocks | `ConvexHull3`, `SolidFracture` | public; no rock generator |
| Noise | none public | missing |
| Character skin weights | `MeshSkinWeights` (G3EXP003) | experimental; picks the wrong limb on 6 of 20 test figures |
| Deformation | `LaplacianMeshDeformer`, ARAP | public; ARAP takes about 2 s at 10k vertices, not real time |
| Cloth | none. `ClothSimulationFilter` is a LiDAR ground filter (Cloth Simulation Filter, Zhang et al. 2016), not a cloth simulation | missing |

## 3. How others solve it (prior art)

- **Modular wall kits:** procedural tools (eg Houdini's Sweep SOP) build walls by sweeping a profile along a curve
  with mitered corners, then cut openings and add crenels as boolean or instanced parts.
- **Gradient noise:** Perlin 2002, "Improving Noise" (SIGGRAPH); Gustavson 2005, "Simplex noise demystified" (public
  domain reference code). Both need only integer hashing, multiply and add, so they are bit-reproducible without libm.
- **Rocks:** convex hulls of jittered points plus displacement, or Voronoi fracture of a convex blank (Blender's Rock
  Generator, Houdini's Voronoi Fracture).
- **Buildings:** straight-skeleton roofs (Aichholzer et al. 1995; Kelly and Wonka 2011, "Interactive Architectural
  Modeling with Procedural Extrusions").
- **Skinning:** Baran and Popović 2007 (heat diffusion weights, as in the game); Jacobson et al. 2011 bounded biharmonic
  weights.

## 4. Proposal

### P1. Wall kit example and helper (tier S as docs example; tier M if public `WallKit`)

A docs example and, if it proves general, a small helper `WallKit`:

1. `RailSweepGenerator` with a closed rail (the ring) and the wall profile; `MiterLimit` gives clean corners, no gaps.
2. Crenellations and gates by exact boolean (merlon boxes subtracted along the crown; a gate arch subtracted at the
   gate station).
3. Blocks: partition the wall in **one `ExactMeshPartition` arrangement** containing all course and joint planes (not
   chained `SolidPlaneCut` calls). Per `docs/guides/remeshing-and-deformation.md`, multi-plane cuts into pieces that fit
   use one `ExactMeshPartition`, not sequential cuts; per `docs/guides/deformation-and-cutting-reference.md`,
   `CutFacesMatch` can be `false` (for example when `IsExact` runs), and independent vertical cuts on staggered courses
   create T-junctions. A single partition removes the 0.08 m course gap, produces conformal bit-identical shared faces,
   and lets `SupportGraph` (see `GAME_STRUCTURAL_STABILITY.md`, proposal) match contacts exactly.

Output per block: a closed mesh with face groups (outer face, inner face, crown, joint). `VerifyClean` and closed /
manifold checks in the tests.

### P2. Deterministic noise (tier M)

`GradientNoise` with 2D/3D Perlin (2002) and simplex (Gustavson) on integer hashing, no `Math.Sin`, `Math.Exp` or
`Math.Pow`. The output is bit-identical across runtimes; a golden-value test pins it. The crater solid and rocks use it
instead of sin/cos.

### P3. Rock generator (tier M)

`RockGenerator`: jittered points from a seeded generator → `ConvexHull3` → optional displacement by P2 along vertex
normals (sampled in unit-normalized coordinates), with a self-intersection check that reports a failure status instead
of silently returning a broken mesh (`REVIEW_CHECKLIST.md` class 1); or a `SolidFracture` of a convex blank for angular
stones. Deterministic for a seed; closed and manifold.

### P4. Buildings in the siege (game side)

Reuse the village `HouseBuilder` for the siege's inner town, so the buildings inside the ring are real meshes that can be
hit (and fractured by `GAME_DESTRUCTION_EDITS.md`, proposal) instead of Godot primitives. No library change.

### P5. Characters (game side, with one library item)

- Keep the game's own heat-weight `Skinning.cs` until `MeshSkinWeights` passes the 20-figure test without wrong limbs.
- ARAP is not real time (about 2 s at 10k vertices), so it is for bake-time pose fixing only.
- Capes and banners: simulation stays in the game. The library item is a `SheetCut` utility (tier M if built purely on
  existing public `ConstrainedDelaunayMesh2`; tier L if it adds new exact predicates/splitting) that cuts a triangulated
  sheet along a polyline and returns the parts, so a banner can be torn by a hit. The 2D bend cloth in the game already
  has a floating-point cut; the utility would make a robust cut reusable.

## 5. Interface sketch

```csharp
public static class GradientNoise
{
    public static double Perlin3(int seed, Vector3d p);
    public static double Simplex2(int seed, Vector2d p);
    public static double Fbm3(int seed, Vector3d p, int octaves, double lacunarity, double gain);
}

public enum RockGeneratorStatus { Ok, InvalidInput, SelfIntersection }

public sealed class RockGenerator
{
    public int Seed; public int PointCount; public Vector3d Size; public double Roughness;
    public RockGeneratorStatus Status { get; }
    public bool Generate(out DMesh3 mesh);
}

public static class SheetCut
{
    public static IReadOnlyList<DMesh3> Cut(DMesh3 sheet, IReadOnlyList<Vector2d> polylineInUv);
}
```

The names are open.

## 6. Integration into the siege

| Today (PR #177) | With the proposal |
|---|---|
| Boxes with corner gaps (length factor 0.985) | Swept ring wall with mitered corners (P1) |
| No crenellations or gates | Boolean crenels and gate arches (P1) |
| 0.08 m gap between courses | Blocks partitioned in one `ExactMeshPartition`, touching exactly (P1) |
| Crater from sin/cos noise (libm inputs) | Crater and rocks from deterministic noise (P2, P3) |
| Rocks and props from Godot primitives | `RockGenerator` meshes, baked (P3) |
| Village houses only in the village | `HouseBuilder` for the siege town (P4) |
| Banners do not react | Torn by hits through `SheetCut` (P5) |

## 7. Task brief

- **Goal:** the siege's walls, rocks and craters come from deterministic library generators, and its blocks touch exactly.
- **Scope:** P1 example (and helper if general), P2 `GradientNoise`, P3 `RockGenerator`, P5 `SheetCut`; tests, guide
  sections, docs examples. P4 and the rest of P5 are game work.
- **Non-goals:** no change to upstream generators (`TrivialBox3Generator` and others keep their output); no change to
  exact booleans; no cloth simulation in the library; no change to `MeshSkinWeights` (that is its own G3EXP003 track).
- **Interface:** section 5 (`GradientNoise`, `RockGenerator`, `RockGeneratorStatus`, `SheetCut`).
- **Acceptance:**
  - Wall kit: a ring of 8 segments with crenels and a gate, partitioned in one `ExactMeshPartition`; every block closed,
    manifold, finite; neighbouring blocks share faces bit for bit (checked by reversed-triangle matching); total volume
    equals the swept volume minus the openings (exact).
  - Noise: golden values at 100 fixed points (bit-identical, pinned in the test); gradient continuity across cell
    borders; same output under .NET's x64 and Arm64 runs in CI if available.
  - Rocks: closed, manifold, no self-intersection for 1 000 seeds (or explicit `RockGeneratorStatus.SelfIntersection`
    without silent fallback); same mesh for the same seed.
  - `SheetCut`: the parts' areas sum to the sheet's area; the cut edges match bit for bit.
  - Invariance: `Similarity.All()` at 2^k scales for P1 and P5; for P3 (`RockGenerator`), 2^k scaling of `Size` with
    noise sampled in unit-normalized coordinates gives identical topology and 2^k-scaled vertices; reuse; repeated runs
    equal.
- **Sources:** Perlin 2002, Gustavson 2005 (public domain), Aichholzer et al. 1995, Kelly and Wonka 2011, Baran and
  Popović 2007, Zhang et al. 2016 (for the `ClothSimulationFilter` naming note). List in the matching
  `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).
- **Budget and stop rule:** P2 and P3 in one session and one PR; P1 in one; P5 in one. Stop and report if the wall kit
  booleans are slower than 1 s per ring at bake time.
- **Report:** one PR per step, independent review (non-exact classes, new public API; the exact-boolean consumer class
  for P1).

## 8. Open questions for the owner

1. Should the wall kit become a library helper, or stay a docs example the game copies?
2. Is a public noise class in the library welcome (it is not geometry in the narrow sense), or should it live in a
   demo or the game?
3. Is a `SheetCut` utility worth a library class, or should the game keep its own cut?
