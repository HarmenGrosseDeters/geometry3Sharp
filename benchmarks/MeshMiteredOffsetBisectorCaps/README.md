# MeshMiteredOffsetBisectorCaps (#2299)

In `MeshMiteredOffset` `DoubleSided` mode, smooth curved regions historically emitted overlapping `+n` and `-n` face prisms plus convex edge wedges and 47-triangle vertex corners. On the two intersecting cube-spheres of #2299 (`EdgeVertices = 12`, `d = 0.02`, 2,730 input triangles), those uncancelled overlaps produced 1.65 million exact arrangement pieces and 204,876 patches (~38 s on 2 vCPUs).

Exact distributive-law bisector-cap decomposition (`mesh_ops/MeshMiteredOffset.BisectorCaps.cs`) replaces overlapping prisms, wedges, and corners across interior smooth regions (convex, shallow-saddle, and flat-patch vertices with `n_i · n_avg > 0.70`, no bevel clamp or endpoint-plane clip, and union-group product `<= 8`) with shared-wall core bisector cells derived from a single welded normalized vertex pool per vertex. Adjacent core cells share bit-identical edge and cap walls (with symmetric coplanar-split propagation across opposite cap edges and all-or-nothing coplanar-patch coupling at borders), so internal walls cancel in `CancelExactOppositeTriangles` before `ExactMeshBoolean` starts. Border faces, seams, sharp corners (`n_i · n_avg <= 0.70`), and open rims stay on the standard prism/wedge/corner path.

## Command

```bash
dotnet build benchmarks/MeshMiteredOffsetBisectorCaps/MeshMiteredOffsetBisectorCaps.csproj -c Release
dotnet run --project benchmarks/MeshMiteredOffsetBisectorCaps -c Release --no-build -- 3
```

Per case: one JIT warm-up on two intersecting spheres (`ev = 4`), then interleaved paired rounds (`off` vs `on` alternating order, `BisectorCapsEnabled = false` vs `true`, matching unmodified `origin/master` `691c3bd4`). Exit code is 1 if any result is not clean (`MeshRobustRepair.NotCleanReason(result, true) != ""`).

## Measured (net10.0, Release, 2 vCPUs, Linux VM, interleaved)

| case | input tris | off pieces | on pieces | off patches | on patches | off ms | on ms | speedup | vol relDiff | clean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| spheres ev=6 d0.02 | 632 | 288,236 | 94,378 | 33,810 | 7,038 | 6,004.0 | 2,517.4 | 2.38x | 1.44e-7 | clean |
| spheres ev=8 d0.02 | 1,172 | 616,364 | 151,262 | 74,839 | 11,849 | 13,530.0 | 3,825.0 | 3.54x | 5.88e-8 | clean |
| spheres ev=10 d0.02 | 1,870 | 1,057,930 | 195,102 | 130,491 | 13,869 | 23,002.1 | 4,902.1 | 4.69x | 4.47e-8 | clean |
| spheres ev=12 d0.02 | 2,730 | 1,645,228 | 248,248 | 204,876 | 18,036 | 38,152.4 | 6,677.6 | 5.71x | 3.10e-8 | clean |
| single sphere ev=12 d0.02 | 1,452 | 920,528 | 12,568 | 118,637 | 2 | 19,329.9 | 405.5 | 47.67x | 2.93e-8 | clean |
| icosphere s3 d0.02 | 1,280 | 924,008 | 8,860 | 193,519 | 2 | 22,225.8 | 261.4 | 85.02x | 2.62e-9 | clean |
| torus 12x10 d0.02 | 240 | 74,372 | 480 | 6,172 | 2 | 2,397.6 | 43.8 | 54.75x | 2.10e-10 | clean |

On closed smooth manifolds without sharp creases (`single sphere ev=12`, `icosphere s3`, `torus 12x10`), 100% of internal bisector walls cancel to 2 patches (outer shell + inner shell), giving 48x–85x speedups. On the two intersecting spheres of #2299 (`ev=12`, with a sharp 90-degree concave intersection seam), pieces drop 6.6x (1.65M to 248k), patches drop 11.4x (205k to 18k), and runtime drops from 38.2 s to 6.7 s (5.7x faster, well under the 20 s limit).
