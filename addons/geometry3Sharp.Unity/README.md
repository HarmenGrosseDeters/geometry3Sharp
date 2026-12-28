# geometry3Sharp.Unity

Unity adapter for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp) (`g3`): right-handed to left-handed coordinate and rotation conversions, a headless `UnityMeshData` bridge for `DMesh3` and `DPolyMesh`, and `#if UNITY_2021_3_OR_NEWER` extension methods for `UnityEngine.Mesh` and `Mesh.MeshData`.

- **NuGet package:** `geometry3Sharp.Unity` (targets `net10.0` and `netstandard2.0`; depends only on `geometry3Sharp.Robust`, with zero proprietary Unity DLL references).
- **Unity Package Manager (UPM):** `com.geometry3sharp.robust.unity` (Unity `2021.3+`, with deterministic `.meta` files committed for every UPM asset and `geometry3Sharp.Unity.asmdef` referencing the core `geometry3Sharp` assembly).

## Verification Status (No Unity Editor Available)

No Unity Editor (`2021.3 LTS` or `Unity 6`) is available in this headless Linux environment.
`UnityEngineExtensions.cs` is compiled with `UNITY_2021_3_OR_NEWER` defined and unit-tested against a minimal, test-only Unity 2021.3 LTS API stub in `tests/geometry3Sharp.Unity.Tests/`.

Actual Unity Editor package import, assembly-definition resolution, `G3_USING_UNITY` integration, and visual rendering checks (orientation, handedness, normals, UVs, and `> 65,535`-vertex meshes) remain **untested** and await a maintainer with Unity installed.

## Supplying `geometry3Sharp` in a Unity Project

Because `geometry3Sharp.Unity.asmdef` declares `"references": ["geometry3Sharp"]`, supply the core library using **Option A** below on current Unity releases (`2021.3 LTS`, `2022.3 LTS`, and `Unity 6`). Neither path has been run inside a Unity Editor yet; `.csproj` is for `dotnet`/NuGet builds only.

### Option A: Prebuilt `netstandard2.0` DLL (Recommended)

Build the core library for `netstandard2.0`:

```bash
dotnet build geometry3Sharp_netstandard.csproj -c Release -f netstandard2.0
```

Copy `bin/Release/netstandard2.0/geometry3Sharp.dll` (and optionally `geometry3Sharp.xml`) into `Assets/Plugins/geometry3Sharp/` with **Auto Referenced** enabled in Unity's Plugin Inspector (the default).

- **No `G3_USING_UNITY` implicit operators:** the prebuilt DLL is compiled without `G3_USING_UNITY`. Use the explicit `UnityEngineExtensions` helpers (`ToUnity()` / `ToG3()`, `ToUnityPosition()` / `ToG3Position()`, etc.) instead of implicit `g3` <-> `UnityEngine` casts.
- **Editing `geometry3Sharp.Unity.asmdef`:** an `.asmdef` `"references"` entry resolves only other `.asmdef` assets (not loose DLLs), so remove `"geometry3Sharp"` from `"references"` when using a prebuilt DLL. If **Auto Referenced** is disabled on the plugin, also set `"overrideReferences": true` and `"precompiledReferences": ["geometry3Sharp.dll"]`.
- **Immutable PackageCache:** packages installed via git URL live in the read-only `Library/PackageCache/`. Embed or copy the package into `Packages/` or `Assets/` before editing `geometry3Sharp.Unity.asmdef`.

### Option B: Source Import (Currently Blocked on Unity's C# 9.0 Compiler)

Source import is currently **blocked** on Unity `2021.3 LTS`, `2022.3 LTS`, and `Unity 6` because their C# 9.0 compiler does not support the C# 10 syntax used in `math/CoreMath/` (file-scoped namespaces such as `namespace g3.CoreMathPort;` and `readonly record struct` declarations for `Uint128`, `Dint`, and `Tint`).

If targeting a future Unity release with C# 10+ support, place the core library source folders (excluding `addons/`, `tests/`, `benchmarks/`, `demos/`, `tools/`, `docs/`, and `Properties/`) under `Assets/geometry3Sharp/` alongside the root `geometry3Sharp.asmdef`:

```json
{
    "name": "geometry3Sharp",
    "references": [],
    "optionalUnityReferences": [],
    "includePlatforms": [],
    "excludePlatforms": [],
    "allowUnsafeCode": true
}
```

In a source-import setup, optionally add `G3_USING_UNITY` to Unity's Scripting Define Symbols to enable implicit float conversions between `g3` and `UnityEngine` value types.

## Relationship to `DMesh3Buffers` (#4264)

PR `#4264` (`DMesh3Buffers` / `DPolyMeshBuffers`) is still in review and has not merged to `master`. This package is not stacked on `#4264`; once `#4264` merges, `UnityMeshData` will rebase onto `DMesh3Buffers` and keep only Unity-specific handedness, winding, index format, and submesh logic.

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
