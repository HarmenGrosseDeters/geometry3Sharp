# MeshMiteredOffsetBisectorCaps (#2299)

In `MeshMiteredOffset` `DoubleSided` mode, smooth curved regions historically emitted overlapping `+n` and `-n` face prisms plus convex edge wedges and 47-triangle vertex corners. On the two intersecting cube-spheres of #2299 (`EdgeVertices = 12`, `d = 0.02`, 2,730 input triangles), those uncancelled overlaps produced 1.65 million exact arrangement pieces and 204,876 patches (~38 s on 2 vCPUs).

Exact distributive-law bisector-cap decomposition (`mesh_ops/MeshMiteredOffset.BisectorCaps.cs`) replaces overlapping prisms, wedges, and corners across strictly interior smooth regions (manifold vertices with `n_i · n_avg > 0.70`, no bevel clamp or endpoint-plane clip, and union-group product `<= 8`) with shared-wall core bisector cells derived from a single welded normalized vertex pool per vertex. Adjacent core cells share bit-identical edge and cap walls (with symmetric coplanar-split propagation across opposite cap edges and all-or-nothing coplanar-patch coupling at borders), so internal walls cancel in `CancelExactOppositeTriangles` before `ExactMeshBoolean` starts. Border-ring core faces also emit their standard `+/-n` prisms (whose bases cancel bit-for-bit) so concave-side cutbacks at core/border transitions are unconditionally covered even when an adjacent border face is narrower than `d * sin(alpha)`. Non-core border faces, seams, sharp corners (`n_i · n_avg <= 0.70`), and open rims stay on the standard prism/wedge/corner path.

## Command

```bash
dotnet build benchmarks/MeshMiteredOffsetBisectorCaps/MeshMiteredOffsetBisectorCaps.csproj -c Release
dotnet run --project benchmarks/MeshMiteredOffsetBisectorCaps -c Release --no-build -- 1
```

Per case: one JIT warm-up on two intersecting spheres (`ev = 4`), then interleaved paired rounds (`off` vs `on`, `BisectorCapsEnabled = false` vs `true`, matching unmodified `origin/master` `691c3bd4`). Exit code is 1 if any result is not clean (`MeshRobustRepair.NotCleanReason(result, true) != ""`).

## Measured (net10.0, Release, 2 vCPUs, Linux VM, interleaved)

| case | input tris | off pieces | on pieces | off patches | on patches | off ms | on ms | speedup | vol relDiff | clean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| spheres ev=6 d0.02 | 632 | 288,236 | 139,014 | 33,810 | 16,263 | 6,266.6 | 3,365.3 | 1.86x | 1.71e-7 | clean |
| spheres ev=8 d0.02 | 1,172 | 616,364 | 223,204 | 74,839 | 26,965 | 12,958.3 | 5,203.8 | 2.49x | 6.05e-8 | clean |
| spheres ev=10 d0.02 | 1,870 | 1,057,930 | 296,178 | 130,491 | 34,717 | 23,472.7 | 6,851.9 | 3.43x | 4.58e-8 | clean |
| spheres ev=12 d0.02 | 2,730 | 1,645,228 | 370,350 | 204,876 | 42,931 | 35,427.6 | 8,526.4 | 4.16x | 3.18e-8 | clean |
| single sphere ev=12 d0.02 | 1,452 | 920,528 | 12,568 | 118,637 | 2 | 18,460.5 | 615.7 | 29.98x | 2.93e-8 | clean |
| icosphere s3 d0.02 | 1,280 | 924,008 | 8,860 | 193,519 | 2 | 21,475.7 | 272.5 | 78.82x | 2.62e-9 | clean |
| torus 12x10 d0.02 | 240 | 74,372 | 480 | 6,172 | 2 | 2,220.2 | 24.7 | 89.94x | 2.10e-10 | clean |

On closed smooth manifolds without sharp creases (`single sphere ev=12`, `icosphere s3`, `torus 12x10`), 100% of internal bisector walls cancel to 2 patches (outer shell + inner shell), giving 30x–90x speedups. On the two intersecting spheres of #2299 (`ev=12`, with a sharp 90-degree concave intersection seam), pieces drop 4.4x (1.65M to 370k), patches drop 4.8x (205k to 43k), and runtime drops from 35.4 s to 8.5 s (4.16x faster, well under the 20 s limit).
