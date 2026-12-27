# geometry3Sharp.Unity

Unity adapter for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp) (`g3`): right-handed to left-handed coordinate and rotation conversions, a headless `UnityMeshData` bridge for `DMesh3` and `DPolyMesh`, and `#if UNITY_2021_3_OR_NEWER` extension methods for `UnityEngine.Mesh` and `Mesh.MeshData`.

- **NuGet package:** `geometry3Sharp.Unity` (targets `net10.0` and `netstandard2.0`; depends only on `geometry3Sharp.Robust`, with zero proprietary Unity DLL references).
- **Unity Package Manager (UPM):** `com.gradientspace.geometry3sharp.unity` (Unity `2021.3+`, with `geometry3Sharp.Unity.asmdef` referencing the core `geometry3Sharp` assembly from the root `geometry3Sharp.asmdef` or precompiled `geometry3Sharp.dll`).

## Quick Start

### Headless / Server-Side Bridge (`UnityMeshData` & `UnityHandedness`)

```csharp
using g3;

DMesh3 solid = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();

// Export right-handed DMesh3 -> left-handed Unity buffers (NegateZ + flipped triangle winding)
UnityMeshData meshData = UnityMeshData.FromDMesh3(solid);

// Import back to right-handed DMesh3 (preserves signed volume, manifoldness, normals, UVs, colors, face groups)
DMesh3 roundTrip = meshData.ToDMesh3();
```

### Inside Unity (`#if UNITY_2021_3_OR_NEWER`)

```csharp
using g3;
using UnityEngine;

Mesh unityMesh = solid.ToUnityMesh();
// Or copy into an existing Mesh or writable Mesh.MeshData buffer:
UnityMeshData data = UnityMeshData.FromDMesh3(solid);
data.ApplyTo(unityMesh);
```

## Handedness & UTM Coordinates

- **Flip axes (`UnityHandednessFlipAxis`):** `NegateZ` (default: `(x, y, z) -> (x, y, -z)`) or `NegateX` (`(-x, y, z)`).
- **Triangle winding & outward normals:** exporting flips `(a, b, c)` to `(a, c, b)` and reflects normals, keeping outward normals outward and preserving signed volume.
- **Rotations (`ConvertQuaternion`, `ConvertMatrix3`):** applies exact `M * R * M` conjugation (`(-qx, -qy, qz, qw)` for `NegateZ`; `(qx, -qy, -qz, qw)` for `NegateX`), satisfying `ConvertPosition(q * v) == ConvertQuaternion(q) * ConvertPosition(v)`.
- **Tangents (`ConvertTangent`):** reflects `xyz` and negates `w` so the bitangent handedness matches.
- **Large / UTM coordinates (`OriginOffset`):** subtracts `OriginOffset` in double precision before casting to `float` on export and adds it back in double precision on import.

## Mesh Data Guarantees

- **Sparse-ID compaction:** `FromDMesh3` compacts sparse vertex IDs in a single pass.
- **Deterministic submeshes:** when `SplitSubMeshesByFaceGroup` is true and the mesh has groups, submeshes are emitted in ascending `FaceGroupId` order and triangles stay in ascending triangle-ID order within each group. Note that Unity `Mesh` submeshes are indexed `0..subMeshCount-1`, so `ToUnityMeshData` maps submesh index `s` to `FaceGroupId = s`.
- **Index format:** selects `UnityIndexFormat.UInt32` when `VertexCount > 65535`, otherwise `UInt16`.
- **Fail-fast validation:** `RejectNonFinite` (default `true`) rejects `NaN`, `Infinity`, and double coordinates that overflow `float`. `ToDMesh3` checks `AppendTriangle < 0` and throws on non-manifold edges or degenerate triangles instead of dropping faces.

## Further Reading

- [Getting Started guide](../../docs/guides/getting-started.md)
