# 2D Meshing, 2D Polygons (Clipper2) & 3D Tetrahedralization

This guide covers exact 2D Delaunay and quality meshing (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `QualityMesh2`), 2D polygon booleans/offsets via the optional `geometry3Sharp.Clipper2` add-on (`Clipper2Polygons`), loop nesting (`PlanarComplex`), 2D convex hulls (`ConvexHull2`), and 3D tetrahedral meshing (`MeshTetrahedralization`).


---

## Common tasks

The samples assume `using g3; using gs;`. `outline` is a `GeneralPolygon2d` and `mesh` a closed `DMesh3` of your own.

| I want to | Go to |
|---|---|
| Triangulate points and edges | [Triangulate](#triangulate-an-outline) |
| Get well-shaped triangles for simulation | [Quality mesh](#a-mesh-with-well-shaped-triangles) |
| Union, difference or offset of polygons | [Polygon booleans](#2d-polygon-booleans--offsets-geometry3sharpclipper2) (add-on) |
| Split a polygon into convex pieces | [Convex pieces](#convex-pieces) |
| Build a roof over a footprint | [Roof](#roof-over-a-footprint) |
| Fill a solid with tetrahedra | [Tetrahedra](#tetrahedra-in-a-solid) |

### Triangulate an outline

```csharp
var input = new ConstrainedMesh2Input {
    Points = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 6), new Vector2d(0, 6) }
};
input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2().Compute(input);
if (cdt.Status == Triangulation2Status.Success)
    Console.WriteLine("triangulated");
```

More: [constrained Delaunay](#2d-delaunay--constrained-delaunay-triangulation).

### A mesh with well-shaped triangles

```csharp
var input = new ConstrainedMesh2Input {
    Points = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 6), new Vector2d(0, 6) }
};
input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
var quality = new QualityMesh2 { MinAngle = 25, MaxArea = 0.5 }.Compute(input);
```

More: [quality meshing](#2d-quality-meshing-qualitymesh2).

### Convex pieces

```csharp
ConvexPartition2dResult pieces = ConvexPartition2d.HertelMehlhorn(outline);
```

More: [convex partition](#2d-convex-partition-convexpartition2d). See also
[visibility](#2d-visibility-polygon-visibility2d) and [shortest paths](#2d-shortest-paths-in-a-walkable-area-navmeshpath2d).

### Roof over a footprint

```csharp
PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(outline, slope: 1.0);
```

More: [straight skeleton and roofs](#2d-straight-skeleton-and-roof-generation-straightskeleton2d-polygonroofgenerator).

### Tetrahedra in a solid

```csharp
var tet = new MeshTetrahedralization(mesh);   // Automatic: closed meshes are meshed directly, others are wrapped
if (!tet.Compute())
    Console.WriteLine($"{tet.Status}: {tet.Error}");
else
    Console.WriteLine($"{tet.Result.Tets.Count} tets");
```

Setting `RelativeAlpha` or `RelativeOffset` overrides `Automatic` and forces the alpha wrap (see [method selection](tet-and-volume-meshing-reference.md#3d-tetrahedral-meshing-meshtetrahedralization)). More: [tetrahedral meshing](#3d-tetrahedral-meshing-meshtetrahedralization).


---

## 2D Delaunay & Constrained Delaunay Triangulation

Triangulates points and outlines with exact predicates. Crossing segments are split, and points very close to a segment (about `2^-41` of the size) are snapped onto it. Coordinates up to `1e70`.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-delaunay--constrained-delaunay-triangulation).

---

## 2D Quality Meshing (`QualityMesh2`)

Adds points until angles and areas meet your bounds.

- Sharp corners of the input stay sharp; those triangles are counted in `BadTriangles`.
- There is a limit on added points. Check the result's status and counts, not only that you got a mesh.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-quality-meshing-qualitymesh2).

---

## 2D Polygon Booleans & Offsets (`geometry3Sharp.Clipper2`)

Union, difference and offset of polygons, in the optional package `geometry3Sharp.Clipper2`. It never throws on bad input; read `Status`. Features smaller than one grid step vanish.

```csharp
using g3;
using g3.Clipper2;

Clipper2Result merged = Clipper2Polygons.Union(footprints);
Clipper2Result zone = Clipper2Polygons.Offset(merged.Polygons, 3.0,
    new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 2 });
Clipper2Result free = Clipper2Polygons.Difference(new[] { parcel }, zone.Polygons);
if (!free.Ok)
    Console.WriteLine($"{free.Status}: {free.Error}");
```

Full text: [2D meshing reference](meshing-2d-reference.md#2d-polygon-booleans--offsets-geometry3sharpclipper2).

---

## 2D Voronoi Fracture (`PolygonFracture2d`)

Breaks a polygon into pieces around given points, eg for destructible objects.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-voronoi-fracture-polygonfracture2d).

---

## 2D Cage Deformation Weights (`CageWeights2d`)

- **Namespace & classes:** `gs.CageWeights2d`, `gs.CageWeightMethod`, `gs.CageWeightsStatus`
- **Example:** [CageWeights2dExample.cs](../examples/CageWeights2dExample.cs)
- **What it does:** Binds arbitrary 2D points to a simple closed `Polygon2d` cage using either cancellation-free Mean-Value Coordinates (`MeanValue`, Hormann & Floater 2006, zero trigonometry) or cotangent-Laplacian harmonic weights (`Harmonic`, Joshi et al. 2007, solved once via `SparseCholesky` on a `QualityMesh2` interior triangulation). Call `Deform` or `DeformInto` to deform bound points in real time as exact affine combinations of moved cage vertices.
- **Guarantees & limits:** Both methods preserve partition of unity and linear reproduction on convex and concave cages, normalize by an exact power of two (`2^k` scale bit-identical), call no platform `libm` directly (`Harmonic` uses `QualityMesh2`, whose `Refiner` holds an existing transitive `libm` edge), and run parallel rows bit-identically to serial. `Harmonic` stays non-negative inside concave cages via Delaunay M-matrix clamping; features below `2^-41` or hitting `SteinerLimit` report `TriangulationFailed`, and outside points project onto the nearest cage edge. Invalid cages report `InvalidInput`.

---

## 2D Parallax Overdraw Culling & Transition Masks (`ParallaxLayerBlender2d`)

- **Namespace & classes:** `g3.Clipper2.ParallaxLayerBlender2d`, `ParallaxLayerInput`, `VisibleParallaxLayer`, `ParallaxTransitionZone` (optional package `geometry3Sharp.Clipper2`)
- **What it does:** `ComputeVisibleRegions` subtracts accumulated foreground layer unions from each back layer on a shared `ClipperFrame` to eliminate hidden overdraw (with optional `skirtOverlapMargin` inset so back silhouettes tuck beneath front layers). `ComputeTransitionMask` computes exact layer overlap (optionally expanded by `transitionWidth / 2`) and triangulates an XY `DMesh3` whose grayscale `VertexColors` ramp from `0` (back-exposed boundary) to `1` (front-exposed boundary).
- **Guarantees & limits:** Single-threaded and deterministic; power-of-two scaling is bit-identical on shared integer grids. When `skirtOverlapMargin == 0`, visible areas sum to the total union area without sliver overdraw. Overlap triangles keep positive `+Z` area and finite vertex weights in `[0, 1]`. Empty overlap returns `BlendMesh == null`.

---

## 2D Convex Partition (`ConvexPartition2d`)

Splits a polygon with holes into convex pieces.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-convex-partition-convexpartition2d).

---

## 2D Visibility Polygon (`Visibility2d`)

Returns what a point can see between the walls of a mesh.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-visibility-polygon-visibility2d).

---

## 2D Shortest Paths in a Walkable Area (`NavMeshPath2d`)

Finds a path through a triangle mesh. It is the shortest inside the corridor found, not always the shortest overall.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-shortest-paths-in-a-walkable-area-navmeshpath2d).

---

## 2D Straight Skeleton and Roof Generation (`StraightSkeleton2d`, `PolygonRoofGenerator`)

Computes the straight skeleton of a polygon and builds roofs or bevels. Self-crossing or invalid outlines are refused with a reason.

Full text: [2D meshing reference](meshing-2d-reference.md#2d-straight-skeleton-and-roof-generation-straightskeleton2d-polygonroofgenerator).

---

## Loop Nesting & 2D Convex Hull (Core Library)

`PlanarComplex.FindSolidRegions` sorts loops into outers and holes; its default simplification tolerance of `0.1` is absolute, so set it for small shapes. `ConvexHull2` computes the hull of points.

Full text: [2D meshing reference](meshing-2d-reference.md#loop-nesting--2d-convex-hull-core-library).

---

## 3D Tetrahedral Meshing (`MeshTetrahedralization`)

Fills a mesh with tetrahedra. It succeeds only if the result has the input's volume (within 5 %), parts and holes, and surface (within 2 % of the diagonal).

- A closed mesh is filled up to 0.1 % of the diagonal from its surface, with few, large tets; hollow spaces stay empty. Where that is refused, and for open meshes, the tets fill a wrap around the input.
- `Method = AlphaWrap` always takes the wrap: the tets enclose the input, and slow models are done in seconds. Setting a size or wrap option selects it too.
- Thin walls make the wrap add volume, so they are the usual reason for `InputNotFollowed`. `Error` names the limit that was missed.
- `KeepInputSurface = true` fills the input itself, for clean solids up to 400 vertices.
- Angles are not guaranteed.
- The wrap refuses enclosed cavities.

Full text: [Tetrahedra and volume meshing reference](tet-and-volume-meshing-reference.md#3d-tetrahedral-meshing-meshtetrahedralization).

---

## Polyhedral and Cut-Cell Volumetric Meshing (`PolyhedralCutCellMesher`)

Fills a solid with cells that are cut where they meet the surface, eg for simulation.

Full text: [Tetrahedra and volume meshing reference](tet-and-volume-meshing-reference.md#polyhedral-and-cut-cell-volumetric-meshing-polyhedralcutcellmesher).

---

## Volumetric Mesh Untangling and Hex Quality (`VolumetricMeshUntangler`, `HexMeshQuality`)

Repairs inverted volume cells by moving vertices, and measures hex quality.

Full text: [Tetrahedra and volume meshing reference](tet-and-volume-meshing-reference.md#volumetric-mesh-untangling-and-hex-quality-volumetricmeshuntangler-hexmeshquality).
