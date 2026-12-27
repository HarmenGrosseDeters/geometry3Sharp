# geometry3Sharp.SharpGLTF

Optional glTF 2.0 / GLB scene, node-hierarchy, PBR metallic-roughness material, and embedded texture bridge for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp), built on [SharpGLTF.Core](https://github.com/vpenades/SharpGLTF) (`1.0.7`, MIT license).

```csharp
using System.IO;
using g3;
using g3.SharpGLTF;

using var stream = new MemoryStream();
GltfSceneBridge.WriteGlbToStream(scene, stream, new GltfSceneExportOptions { AutoCenterOrigin = true });
stream.Position = 0;

GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(stream, new GltfSceneLoadOptions
{
    MergePrimitivesPerNode = true,
    RejectNonFinite = true
});
```

## Features

- **Scene hierarchy (`GltfMeshScene`, `GltfSceneNode`):** preserves rigid node transforms as double-precision `Frame3d` values; nodes with non-unit scale, shear, or reflection bake their linear transform into vertices (reversing triangle winding on negative determinant and transforming normals via the scaled cofactor matrix).
- **PBR materials and embedded textures (`PbrMaterial`, `GltfTextureAsset`):** preserves glTF metallic-roughness factors, emissive factors, alpha mode/cutoff, `DoubleSided`, per-face-group materials (`GroupMaterials`), and immutable copies of embedded image bytes (`"embedded:<index>"` URI convention).
- **Large-coordinate precision (`OriginOffset`, `AutoCenterOrigin`):** subtracts a double-precision origin offset (stored as `g3OriginOffset` in scene extras) and per-node local bounds center before narrowing residuals to glTF 32-bit float positions, keeping sub-millimeter precision at UTM `1e8` coordinates.
- **Attribute transfer (`TransferSceneAttributes`):** carries UVs, normals, colors, and triangle material groups across mesh operations via `MeshAttributeTransfer` and `SourceMap` (or automatic `SourceTracker` correspondence).
- **Validation:** enforces `MaxVertices`, `MaxTriangles`, node-hierarchy cycle/depth limits, and `RejectNonFinite` checks before allocating geometry buffers.
- **Stream ownership:** `WriteGlbToStream` and `LoadFromStream` leave caller streams open; `LoadFromStream` rejects external file references.
