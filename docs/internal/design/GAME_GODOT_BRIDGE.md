# Godot bridge for games: axis frames, crease normals, tangents, partial updates and LOD

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tier M for G1-G6 (new public addon and
non-exact mesh APIs); tier S for G7 (documentation only). No exact code.
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`), which builds its Godot meshes by hand
today. Other users: every demo with a Godot front end, and the terrain interop of PR #4753.

## 1. Problem

The siege does not use `addons/geometry3Sharp.Godot`. Today (PR #177, `src/LanternLane.Vigil.Godot/Siege/`):

- **Axes by hand.** Vertices are mapped (x, y, z) → (x, z, −y) and the winding is flipped. The map is a proper rotation
  (determinant +1), so it does not change handedness; the flip is needed only because Godot treats clockwise triangles
  as front faces. Every call site repeats both steps.
- **Flat soups.** `BuildStoneMesh` emits one vertex per triangle corner with the face normal: no index buffer, no UVs, no
  tangents, so the stone shader cannot use normal maps and the vertex count is three times the triangle count.
- **Groups through colour alpha.** Fresh cut faces carry alpha = 1 in the vertex colour, read by `siege_stone.gdshader`.
  This works, but it is an implicit contract between the mesh builder and the shader.
- **Whole rebuilds.** Terrain is rebuilt whole every 0.08 s when dirty; water is rebuilt whole every 0.08 s
  unconditionally. No LOD.

The addon (GodotSharp 4.8, 37 tests) has `FlipWinding`, `SplitByFaceGroups` and smooth area-weighted normals. It
already has `GodotSurfaceData.Tangents` and `ArrayMesh` tangent upload, but `GodotMeshData.FromDMesh3` always passes
`null` for tangents. It has no axis option, no crease normals and no LOD export, and its `UpdateArrayMesh` always clears
every surface. The library has `MeshTangents.BuildRenderReadyLayout` (MikkTSpace; `UvOrigin.TopLeft` for Godot), which splits
vertices only on corner normals it is given; no crease split-normal generator exists.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Godot array mesh | `addons/geometry3Sharp.Godot`: `GodotMeshData.FromDMesh3` with `GodotMeshExportOptions` (`FlipWinding`, `SplitByFaceGroups`, smooth normals), `ToArrayMesh`, `UpdateArrayMesh` | public addon |
| Axis frame | none in the addon (each caller maps by hand) | missing |
| Corner normals with a crease angle | none | missing |
| Tangents and render layout | `MeshTangents.BuildRenderReadyLayout` (MikkTSpace, splits on given corner normals and UV seams); `GodotSurfaceData.Tangents` upload already exists in addon, but `FromDMesh3` passes `null` | public / partial in addon |
| Terrain tiles to Godot, seam-exact normals | `GodotTerrainTileInterop.ToGodotMeshData`, `TerrainTileNormals` | PR #4753, open |
| Local terrain updates | `TerrainTilePyramid.UpdateRegion` | PR #4725, open |
| LOD meshes | `Reducer`; `PartitionedReducer` (drops groups and attributes); Reducer KeepShape | public; KeepShape is PR #4754, open |

## 3. How others solve it (prior art)

- **Crease normals:** Blender "Auto Smooth" / "Smooth by Angle" and the glTF exporters split a vertex where the dihedral
  angle between adjacent faces exceeds a threshold, and average area- or angle-weighted face normals inside each smooth
  fan (Thürrner and Wüthrich 1998 for angle weights).
- **Tangents:** MikkTSpace (Mikkelsen 2008) is the de facto standard; Godot and Blender both use it, so tangents baked
  with it match the normal maps.
- **Partial updates:** Godot's `RenderingServer.mesh_surface_update_vertex_region` updates a byte range of a surface
  without reallocating; Terrain3D and other Godot terrain plugins use fixed-topology tiles with LOD per tile.
- **LOD:** Godot 4 generates LODs on import by meshoptimizer simplification; `ArrayMesh.add_surface_from_arrays` accepts
  an LOD dictionary of index arrays for the same vertices.

## 4. Proposal

### G1. Axis frame option in the addon (tier M)

`GodotAxisFrame` with `ZUp` (the library's terrain convention, map (x, y, z) → (x, z, −y)) and `YUp` (identity). Add it
to `GodotMeshExportOptions`, `GodotMeshImportOptions` (round-trip), `GodotCollisionData` (`FromConvexHull`,
`FromConvexDecomposition`, `FromConvexMeshes`, `ToConcaveTriangleSoup`), and PR #4753's
`GodotTerrainTileInterop.ToGodotMeshData` (which currently exports Z-up verbatim), so render meshes, terrain tiles and
colliders all share one frame and apply the winding flip once. Tests: a known right-handed triangle has determinant +1
under the map and front-facing winding in Godot.

### G2. `MeshCreaseNormals` (tier M)

Corner normals with a crease angle: for each vertex, split its triangle fan at edges whose dihedral angle exceeds the
threshold (and at group borders if asked), average angle-weighted face normals per fan. The output feeds
`MeshTangents.BuildRenderReadyLayout`, which already splits on corner normals and UV seams. Deterministic: fans walked in
triangle id order.

### G3. Tangent and UV export (tier M)

`GodotMeshData.FromDMesh3` passes the render-ready layout (positions, corner normals, UVs, MikkTSpace tangents) into
the existing `GodotSurfaceData.Tangents` field instead of `null`. UVs for procedural stone come from a box projection
per face group; the projection is part of the proposal only as a helper, not a new UV unwrapper.

### G4. Groups as a vertex attribute or as surfaces (tier M)

Two documented options: a custom vertex channel (`ARRAY_CUSTOM0`) carrying the group id, or one surface per group
(`SplitByFaceGroups`, already there). The custom channel replaces the colour-alpha contract and keeps one draw call.

### G5. Partial updates (tier M)

Godot 4 `ArrayMesh` cannot replace one surface in place when vertex or index counts change (`SurfaceRemove` shifts all
higher surface indices, and `ArrayMesh` is capped at `MaxArrayMeshSurfaces = 256` in `GodotResourceExtensions.cs`).

- Terrain: **one `ArrayMesh` / `MeshInstance3D` per tile**, updated with the existing `UpdateArrayMesh`. A terrain edit
  rebuilds only the tiles that `TerrainTilePyramid.UpdateRegion` reports (#4725), with seam-exact normals from
  `TerrainTileNormals` (#4753).
- Water: fixed topology, so add a `UpdateVertexRegion` helper backed by `RenderingServer.MeshSurfaceUpdateVertexRegion`
  to update positions only, and only when the water changed.

### G6. LOD meshes (tier M on top of KeepShape)

`Reducer` moves surviving vertices to quadric-optimal or midpoint positions (it has no endpoint-only collapse mode), and
`MeshTangents.BuildRenderReadyLayout` splits vertices at attribute seams so `DMesh3` vertex ids do not map 1:1 to GPU
vertex indices. Therefore `Reducer` output cannot be dropped into Godot's `ArrayMesh` LOD dictionary (which shares the
LOD-0 vertex buffer). Instead, export 2-3 **separate `ArrayMesh` meshes** from `Reducer` with KeepShape (#4754) and
switch them via Godot `GeometryInstance3D.VisibilityRange`. Groups and attributes must survive, so `PartitionedReducer`
is not used until it keeps them. Native `ArrayMesh` LOD-dictionary indices would require a future endpoint-only collapse
mode in `Reducer` plus seam-split index remapping.

### G7. Threading rule (documentation)

The addon already separates the two steps: `GodotMeshData.FromDMesh3` builds plain arrays, and `ToArrayMesh` /
`UpdateArrayMesh` create or fill Godot objects. The guide states the rule (build off the main thread, apply on the main
thread), and a test checks that the build step touches no Godot object.

## 5. Interface sketch

```csharp
public enum GodotAxisFrame { YUp, ZUp }

public static class MeshCreaseNormals
{
    public static MeshCornerNormals Compute(DMesh3 mesh, double creaseAngleDeg, bool splitAtGroups);
}

// New opt-in fields on GodotMeshExportOptions (defaults keep today's output):
//   GodotAxisFrame AxisFrame;  MeshCornerNormals? CornerNormals;  bool Tangents;  GroupChannel Groups;
// Matching AxisFrame parameter on GodotMeshImportOptions, GodotCollisionData.*, and
// GodotTerrainTileInterop.ToGodotMeshData (PR #4753).
// Fixed-topology partial update for water (terrain uses one ArrayMesh per tile with existing UpdateArrayMesh):
public static void UpdateVertexRegion(this ArrayMesh target, int surface, int byteOffset, byte[] data); // main thread
```

The names are open; existing addon functions keep their behaviour.

## 6. Integration into the siege

| Today (PR #177) | With the proposal |
|---|---|
| Hand-written axis map and winding flip | `GodotAxisFrame.ZUp` in one place (G1) |
| Flat soup, no index, no UVs, no tangents | Indexed render layout with crease normals, UVs, tangents (G2, G3); normal-mapped stone |
| Fresh faces through colour alpha | Group id in `CUSTOM0`, read by the shader (G4) |
| Terrain whole rebuild every 0.08 s when dirty | Rebuild only the dirty tiles (G5) |
| Water whole rebuild every 0.08 s unconditionally | Vertex-region update, only when changed (G5) |
| No LOD | 2-3 separate LOD `ArrayMesh`es switched by `VisibilityRange` (G6) |
| Mesh build on the main thread | `FromDMesh3` off-thread, `UpdateArrayMesh` / `UpdateVertexRegion` on the main thread (G7) |

## 7. Task brief

- **Goal:** the siege exports every mesh through the addon with one axis frame, crease normals, tangents and partial
  updates.
- **Scope:** G1 to G6 in the addon (including `GodotCollisionData` and PR #4753 interop alignment for G1) and one new
  library class (`MeshCreaseNormals`), pure-managed `GodotMeshData` / `GodotCollisionData` tests in
  `tests/geometry3Sharp.Godot.Tests` (which has no Godot native runtime), an optional Godot-CLI runtime smoke test for
  `ArrayMesh` / `RenderingServer` checks, a guide section and a docs example.
- **Non-goals:** no change to the default behaviour of existing addon functions (new options are opt-in); no impostors
  or billboards; no shader work in the library; no new UV unwrapper; no endpoint-only `Reducer` mode for native
  `ArrayMesh` LOD dictionaries (deferred).
- **Interface:** section 5 (`GodotAxisFrame`, `MeshCreaseNormals`, opt-in `GodotMeshExportOptions` fields,
  `UpdateVertexRegion`).
- **Acceptance:**
  - A cube with a 30° crease angle gives 24 corner normals, each equal to an axis direction; a cylinder gives smooth
    sides and sharp caps; a sphere with 89° gives no splits.
  - Tangents from `FromDMesh3` equal `MeshTangents` on the same layout bit for bit.
  - In `geometry3Sharp.Godot.Tests`: the `ZUp` frame matrix has determinant +1, and `GodotMeshData`,
    `GodotCollisionData` and `GodotTerrainTileInterop` agree on vertex positions and winding for a test triangle.
  - In the optional Godot-CLI smoke test: a `ZUp` export of a right-handed triangle is front facing, and
    `UpdateVertexRegion` updates positions on a fixed-topology surface without touching other surfaces.
  - Invariance of crease normals over `Similarity.All()`; reuse; repeated runs equal.
  - Speed, to be measured: export time of the siege wall and terrain before/after (median of 5, machine named), from
    lantern-lane PR #179's `tools/SiegeMeasure` or a new addon benchmark.
- **Sources:** Mikkelsen 2008 (MikkTSpace), Thürrner and Wüthrich 1998, Godot 4 documentation (`ArrayMesh`,
  `RenderingServer`, `GeometryInstance3D.VisibilityRange`). List in the matching `docs/sources/<domain>.md` catalog
  (indexed by `docs/SOURCES.md`).
- **Budget and stop rule:** G1 to G4 in one session and one PR; G5 and G6 after #4725, #4753 and #4754 are merged.
- **Report:** one PR per step, independent review (non-exact classes, new public API; addon classes).

## 8. Open questions for the owner

1. Should the axis frame be a parameter of every export (explicit) or a property of an exporter object?
2. Group ids: custom channel (one draw call) or surfaces per group (simple shaders, more draw calls) as the default?
3. Should G5 and G6 wait for #4725, #4753 and #4754, or should the addon get a terrain-independent surface update first?
