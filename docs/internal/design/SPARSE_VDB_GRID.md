# Sparse Hierarchical Voxel / SDF Grid (`spatial/Vdb/`)

**Status:** Stage 0 design + Stage 1/2 implementation (WP 5D, Tier L).
**Branch:** `feat/sparse-vdb-grid` (branched off `origin/master` `bf7e8d92`).
**Scope:** Standalone clean-room VDB-style sparse tree, cached accessor, narrow-band mesh-to-SDF builder, sparse level-set CSG/offset/smoothing operations, and active-leaf Marching Cubes extraction under `spatial/Vdb/`.

---

## 1. Sources & Clean-Room Boundary

This module is implemented clean-room from published algorithms only (no external GPL or LGPL code inspected or copied, and no existing upstream `1.0.324` files modified):

- K. Museth, *VDB: High-Resolution Sparse Volumes with Dynamic Topology*, ACM Trans. Graph. 32(3), Article 27, 2013 (3-level sparse B+ tree with constant tiles, bitmasks, and cached value accessor).
- K. Museth, *NanoVDB: A GPU-Friendly and Portable VDB Data Structure for Real-Time Rendering and Simulation*, SIGGRAPH 2021 Talks (compact node layout and coordinate-shift invariants).
- W. E. Lorensen and H. E. Cline, *Marching Cubes: A High Resolution 3D Surface Construction Algorithm*, SIGGRAPH 1987 (consistent 256-case triangulation table).
- J. A. Sethian, *A Fast Marching Level Set Method for Monotonically Advancing Fronts*, PNAS 93(4), 1996 (3D Godunov upwind Eikonal fast marching for morphological offsets beyond the initial band width).
- Inigo Quilez polynomial smooth minimum/maximum (pure algebraic, zero transcendental calls).

---

## 2. Tree Architecture & Memory Layout

The tree is a fixed-depth 3-level hierarchy matching the `Root -> 16³ Internal -> 8³ Leaf` topology:

| Level | Branching | Voxels per node | Metadata | Approximate size (`float` / `double`) |
|---|---|---|---|---|
| `Root` | Sparse map (`Dictionary<VdbBlockKey, VdbRootEntry<T>>`) | `128³ = 2,097,152` per super-block | Constant tile value + active flag, or child pointer | ~32 B per constant interior `128³` tile |
| `InternalNode` | `16³ = 4,096` child/tile slots | `8³ = 512` per slot | `ulong[64] ChildMask`, `ulong[64] ValueMask`, `Children[4096]`, `Values[4096]` | ~49 KiB / ~65 KiB (64 blocks max in `512³`) |
| `LeafNode` | `8³ = 512` voxels | `1` per voxel | `ulong[8] ActiveMask`, `Values[512]`, `ActiveCount` | ~2.2 KiB / ~4.2 KiB per active leaf |

**Invariants:**

1. For every `InternalNode` slot `s` in `[0, 4095]`, `ChildMask[s]` and `ValueMask[s]` are disjoint (`(ChildMask[w] & ValueMask[w]) == 0`).
2. A slot with `ChildMask[s] == 1` holds a non-null `VdbLeafNode<T>` in `Children[s]`.
3. A slot with `ChildMask[s] == 0` represents a constant `8³` tile with value `Values[s]` and active flag `ValueMask[s]`.
4. A `Root` entry with `Child == null` represents a constant `128³` super-block tile with `TileValue` and `IsTileActive`.
5. Absent `Root` keys implicitly evaluate to `(BackgroundValue, isOn: false)`.
6. Linear ordering within nodes is `z`-major, `y`-middle, `x`-minor:
   - `InternalSlot(ix, iy, iz) = (iz << 8) | (iy << 4) | ix`
   - `LeafSlot(lx, ly, lz) = (lz << 6) | (ly << 3) | lx`
7. `VdbBlockKey` orders canonically by `(Z, Y, X)`, so iterating sorted root keys and slot indices enumerates every active leaf and voxel in strictly increasing global `(z, y, x)` order.

**Memory budget comparison at `512³`:**

- Dense `DenseGrid3f` (`512³`): `536,870,912` B (`512 MiB`).
- Sparse `SparseVoxelGrid<float>` on a sphere (`r = 0.35`, `HalfWidth = 3`): only the surface shell allocates `8³` leaves (~5k–10k leaves ≈ 11–22 MiB + < 4 MiB internal nodes), while the deep interior compresses to `8³`/`128³` constant `-bandWidth` tiles (>15x lower memory than dense `512³`).

---

## 3. Signed Integer Coordinate Decomposition

Voxel indices `(x, y, z)` are 32-bit signed two's-complement integers decomposed via Euclidean floor division and non-negative modulo using arithmetic right shifts (`>>`), never truncating integer division (`/` or `%`):

```text
rootKey  = (x >> 7, y >> 7, z >> 7)
internal = ((x >> 3) & 15, (y >> 3) & 15, (z >> 3) & 15)
leafKey  = (x >> 3, y >> 3, z >> 3)
local    = (x & 7, y & 7, z & 7)
```

Exact decomposition examples:

| `x` | `rootX = x >> 7` | `internalX = (x >> 3) & 15` | `localX = x & 7` | Reconstruction `rootX*128 + internalX*8 + localX` |
|---|---|---|---|---|
| `-1` | `-1` | `15` | `7` | `-128 + 120 + 7 = -1` |
| `-8` | `-1` | `15` | `0` | `-128 + 120 + 0 = -8` |
| `-9` | `-1` | `14` | `7` | `-128 + 112 + 7 = -9` |
| `-128` | `-1` | `0` | `0` | `-128 + 0 + 0 = -128` |
| `-129` | `-2` | `15` | `7` | `-256 + 120 + 7 = -129` |
| `int.MinValue` | `-16777216` | `0` | `0` | `-2147483648` |
| `int.MaxValue` | `16777215` | `15` | `7` | `2147483647` |

World-to-index conversion keeps `Origin` and `VoxelSize` in IEEE-754 `double` (UTM-safe: subtracting `Origin` near `6e6` before dividing by `VoxelSize` preserves sub-millimetre precision). All double-to-integer floor casts check `MathUtil.IsFinite` and `[int.MinValue, int.MaxValue]` bounds before casting; expanded bounding boxes in `SparseMeshSdfBuilder` compute bounds in `long` with a 16-voxel safety margin for Marching Cubes neighbor lookups.

---

## 4. Narrow-Band SDF Invariants & Sign Propagation

For a closed, outward-oriented mesh `M`, `VoxelSize = h > 0`, and `HalfWidthVoxels = w >= 1`:

1. `bandWidth = w * h`.
2. Exterior constant value (`BackgroundValue`) is `+bandWidth`; interior constant value is `-bandWidth`.
3. Every voxel `p = IndexToWorld(i, j, k)` with exact point-to-triangle distance `d(p, M) <= bandWidth` is **active** (`IsValueOn == true`) with value `sign(p) * d(p, M)` (zero normalized to `+0.0`).
4. Sign convention matches `MeshSignedDistanceGrid`: **negative inside** (`WindingNumber(p) >= 0.5`), **positive outside** (`WindingNumber(p) < 0.5`).
5. **Triangle-inequality sign propagation (closed meshes only):** For 6-adjacent voxels `p, q` spaced by `h`, if `d(p, M) + d(q, M) > h * (1 + 1e-5) + coordSlack`, no surface point can lie on segment `[p, q]`, so `p` and `q` share the exact same winding number. Never propagate from `d == 0` or from ambiguous winding `|w - 0.5| < 0.1`.
6. **Tile sign fill (closed meshes only):** Empty `128³` root blocks inside the mesh AABB and connected components of empty `8³` slots inside allocated `InternalNode`s are guaranteed strictly farther than `bandWidth >= h` from `M`, so one `WindingNumber` query per connected tile component accurately signs solid interiors (`-bandWidth`) and enclosed cavities (`+bandWidth`).
7. **Open meshes:** Neighbor propagation and tile flood-fill are disabled; each active voxel queries its winding number directly.
8. **Hierarchical triangle binning:** Each triangle's expanded AABB (`triBounds ± bandWidth`) culls `128³` super-blocks, `32³` sub-blocks, and `8³` leaves via exact `DistPoint3Triangle3(center, tri) <= bandWidth + halfDiag + slack`, keeping leaf memory tight even for large diagonal triangles.
9. **Origin convention:** Passing `Origin = null` anchors `Origin` at `meshBounds.Min` (exact double), guaranteeing both UTM integer-range safety and bit-identical `2^k` scaling invariance. Callers combining multiple meshes via CSG must pass a shared `Origin` and `VoxelSize`.

---

## 5. Level-Set Operations & Active-Leaf Marching Cubes

### Binary CSG (`SparseLevelSetOps`)

- `Union(a, b) = min(a, b)`, `Intersection(a, b) = max(a, b)`, `Difference(a, b) = max(a, -b)`.
- `SmoothUnion`, `SmoothIntersection`, `SmoothDifference` use polynomial smooth min/max (`h = max(k - |a - b|, 0) / k`, term `-h² * k * 0.25`) with zero transcendental (`libm`) calls.
- **Saturated tile guard:** The smooth blend term is suppressed when both inputs are saturated exterior (`a >= bgA && b >= bgB`) or saturated interior (`a <= -bgA && b <= -bgB`), preventing global background drift of `-k/4`.
- Compatibility check enforces exact `Origin`, `VoxelSize`, `HalfWidthVoxels`, and positive finite `BackgroundValue` equality; interior/exterior constant tiles are propagated across the union of root blocks and internal slots, followed by `Prune()`.
- `blendRadius` for `Smooth*` is validated in `(0, bandWidth]` so smooth blends stay confined to the narrow band.

### Morphological Offsets (`Offset`, `Dilate`, `Erode`, `Open`, `Close`)

- `offsetDistance > 0` dilates outward (`φ' = φ - d`); `offsetDistance < 0` erodes inward (`φ' = -Dilate(-φ, |d|)`).
- Arbitrary offsets exceeding `HalfWidthVoxels * VoxelSize` are handled via deterministic 3D Godunov upwind Fast Marching (binary min-heap keyed strictly by `(double dist, int z, int y, int x)`) seeded from all active positive-band voxels plus crossing-adjacent voxels across discontinuous CSG jumps and negative constant-tile faces.
- `DilateInternalDouble` preserves the sign of `grid.BackgroundValue` so `Erode` and `Close` keep unallocated `128³` exterior blocks at `+bandWidth` while retaining un-eroded interior `+bandWidth` tiles before final negation.
- `SolveGodunovEikonal` shifts by `a` and normalizes by `h` (`db = (b - a)/h`, `dc = (c - a)/h`), avoiding overflow at `h = 2^±515` and cancellation when `a >> h`.
- Uses only `Math.Sqrt` (zero `libm`); stops popping past `|d| + bandWidth`; enforces an explicit FMM pop budget (`max(65,536, 2 * MaxActiveLeaves * 512)`), `MaxActiveLeaves` on each internal sparse grid (`distGrid`, `acceptedGrid`, `result`), and `CancellationToken`.
- `Open(g, r) = Dilate(Erode(g, r), r)` and `Close(g, r) = Erode(Dilate(g, r), r)`.

### Smoothing (`SmoothGaussian`, `SmoothMeanCurvature`)

- Double-buffered (never mutates input; zero read-write races under parallelism); requires positive finite `BackgroundValue` (and guards `int.MinValue`/`int.MaxValue` neighbor indexing).
- `SmoothGaussian`: 6-neighbor discrete Laplacian with weight in `(0, 1]`.
- `SmoothMeanCurvature`: voxel-normalized (`v / h`) 3D level-set mean curvature flow (`dt` in `(0, 0.25]`, clamped per-step update `<= 0.5 * h`, overflow/underflow-safe at `2^±515`).

### Active-Leaf Marching Cubes (`SparseMarchingCubes`)

- Visits only active leaves plus the unallocated negative-side seam slices (`x = 7`, `y = 7`, `z = 7`) touching an active leaf, assigned disjointly via a 7-bit seam mask so every crossing cell is evaluated strictly once (guarding `int.MaxValue` cell neighbors).
- Uses exact integer `GridEdgeKey(ex, ey, ez, axis)` (no `long` bit-packing limit, no `G3E0005`, no floating-point coordinate hash collisions).
- Sorts edge endpoints so `fa <= fb` before interpolation (scaling by `0.5` if `fb - fa` overflows), guaranteeing bit-identical vertex positions from all 4 adjacent cells.
- Applies configurable `CornerClamp` (default `2e-3`) so on-node surfaces stay above `MeshRobustRepair.NotCleanReason`'s degenerate area floor (`1e-12 * diag²`) up to `512³` grids.
- Evaluates blocks in parallel via `gParallel.ForRange` with thread-local `SparseGridAccessor`, then assembles vertices and triangles serially in canonical `(z, y, x)` block/cell order (`AllowParallel = true` == `false` bit-identically).

---

## 6. Resource Limits, Determinism & Portability

- **Memory caps:** `MaxActiveLeaves` (default `262,144` leaves ≈ `560 MiB` float / `1.1 GiB` double) is checked strictly before mutating masks or inserting nodes. In `SparseMeshSdfBuilder`, Phase 1 bounds candidate leaves to `max(64, 4 * MaxActiveLeaves + 64)`, and Phase 3 interior root-block tile fill is bounded by `MaxTileFillRootBlocks` (default `32,768`, throwing `InvalidOperationException` above cap). In `SparseLevelSetOps.Offset`, `distGrid`, `acceptedGrid`, and `result` are each capped by `MaxActiveLeaves`, and FMM pops are capped at `max(65,536, 2 * MaxActiveLeaves * 512)`.
- **Cancellation:** Every build, CSG, FMM, smoothing, and contouring loop polls `CancellationToken.ThrowIfCancellationRequested()`, and parallel `AggregateException`s are unwrapped cleanly.
- **Determinism & `libm`:** Zero `System.Math.{Sin,Cos,Tan,Atan2,Asin,Acos,Pow,Exp,Log}` calls anywhere under `spatial/Vdb/` (uses only algebraic arithmetic and `Math.Sqrt`).
- **`net48` / `netstandard2.0`:** Pure portable SWAR `PopCount` and De Bruijn `TrailingZeroCount`, `BitConverter.DoubleToInt64Bits`/`Int64BitsToDouble` for `NextUp`/`NextDown`, `MathUtil.IsFinite`, no `MathF`, no `Range`/`Index`, no `HashCode.Combine`.
- **No `G3E0005`:** Root/seam/edge keys are typed structs (`VdbBlockKey`, `GridEdgeKey`).

---

## 7. Tier L Hand-Applied Mutants (`M1`–`M10`)

Each mutant breaks one core invariant and is killed by a dedicated test in `tests/geometry3Sharp.Tests/SparseVdbGridTests.cs`:

| ID | Mutant | Target file | Killing test & input |
|---|---|---|---|
| `M1` | Replace Euclidean floor `x >> 3` / `x & 7` with truncating `x / 8` / `x % 8` | `VdbTypes.cs` | `NegativeCoordinates_RoundTripAndCrossBoundary` (`-1, -8, -9, -128, -129`) |
| `M2` | Fail to pre-fill sibling voxels or clear `ValueMask` when splitting a tile into a leaf/internal node | `SparseVoxelGrid.cs` | `TileSplit_PreservesSurroundingTileValuesAndActiveFlags` |
| `M3` | Omit `TopologyVersion` check in `SparseGridAccessor` cache validation | `SparseGridAccessor.cs` | `Accessor_InvalidatesCacheAfterPruneClearAndSetTile` |
| `M4` | Change `leafCount >= MaxActiveLeaves` to `>` or increment `leafCount` before throwing | `SparseVoxelGrid.cs` | `MaxActiveLeaves_ExactBoundaryAndRollback` |
| `M5` | Skip signing empty interior `8³` or `128³` root tiles in Phase 3 flood fill | `SparseMeshSdfBuilder.cs` | `MeshSdf_DeepInteriorAndCavitySignFill` (incl. unallocated interior `128³` root block) |
| `M6` | Propagate winding sign across adjacent voxels without the `d(p) + d(q) > h` guard | `SparseMeshSdfBuilder.cs` | `MeshSdf_ThinWall_NoSignBleedAcrossSurface` + `MeshSdf_ExactnessAgainstOracle_BoxSphereLShapeHollow` |
| `M7` | Apply polynomial smooth min/max blend unconditionally to saturated background/interior tiles | `SparseLevelSetOps.cs` | `Csg_SmoothUnion_PreservesBackgroundAndInteriorTiles` (incl. `SmoothIntersection` / `SmoothDifference` raw scalar test) |
| `M8` | Shift active SDF values directly in `Offset` without FMM band expansion/reinitialization | `SparseLevelSetOps.cs` | `LevelSetOps_LargeDilateAndErode_BeyondHalfWidth` (`±5h` on `HalfWidth = 3` + `128³`-straddling erode) |
| `M9` | Omit negative-side face, edge, or corner seam bits (`bit 0..6`) of unallocated neighbor leaves in MC | `SparseMarchingCubes.cs` | `MarchingCubes_CrossLeafSeam_WatertightAtActiveToTileBoundary` (face, edge, and corner seams) |
| `M10` | Skip `(fa <= fb)` sorting, canonical block sorting, or `CornerClamp` in MC | `SparseMarchingCubes.cs` | `MarchingCubes_ExactOnNodeBox_CleanAndParallelEqualsSerial` + `MarchingCubes_CanonicalOrderAndEdgeSymmetry` |
