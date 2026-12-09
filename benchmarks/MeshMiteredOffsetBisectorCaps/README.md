# MeshMiteredOffsetBisectorCaps (#2299, #2464)

In `MeshMiteredOffset` `DoubleSided` mode, smooth curved regions historically emitted overlapping `+n` and `-n` face prisms plus convex edge wedges and 47-triangle vertex corners. On the two intersecting cube-spheres of #2299 (`EdgeVertices = 12`, `d = 0.02`, 2,730 input triangles), those uncancelled overlaps produced 1.65 million exact arrangement pieces and 204,876 patches (~32.4 s on 2 vCPUs); on `CubeSphere(ev=16)` (`d = 0.02`, 2,700 tris) they produced 1.81 million pieces (~39.2 s).

Shared-wall bisector-cap cells with bit-exact wall cancellation (`mesh_ops/MeshMiteredOffset.BisectorCaps.cs`) engage **only on closed `DoubleSided` solids where smooth interior regions qualify** (manifold vertices with valence `<= 32`, `n_i · n_avg > 0.70`, no bevel clamp or endpoint-plane clip, union-group product `<= 8`, and net-positive strictly-interior face yield: `strictCoreFaces >= 2 * borderCoreFaces` and `strictCoreFaces >= 25%` of valid faces). Adjacent core cells share bit-identical edge and cap walls (with symmetric coplanar-split propagation across opposite cap edges and all-or-nothing coplanar-patch coupling at borders), so internal walls cancel in `CancelExactOppositeTriangles` before `ExactMeshBoolean` starts; core faces never emit extra standard prisms. Open/odd-edge meshes (`WaveSheet 8x8/16x16/24x24`, open hemispheres) skip `build_bisector_caps` in `O(1)` via `!hasOpenOrOddEdge`, while closed sharp/low-yield meshes (`spheres ev=4`, sharp CAD solids) exit during the linear-time pre-check / Step 4 yield gate; both stay bit-identical to the standard prism/wedge/corner path (`1.00x`, zero regressions).

Where bisector caps engage, the output changes relative to the legacy overlapping-prism path: off-plane notch facets disappear (every result triangle on smooth spheres lies on a shifted input face plane within `1e-6 * d`), volume shifts by `1.5e-7` to `1.5e-5` relative (even smaller, `1.9e-10` to `1.7e-7`, on the `d = 0.02` cases below), Hausdorff distance shifts by up to `0.016 * d`, and every result passes `MiteredOffsetOracle.CheckSampledContainment`.

## Command

```bash
dotnet build benchmarks/MeshMiteredOffsetBisectorCaps/MeshMiteredOffsetBisectorCaps.csproj -c Release
dotnet run --project benchmarks/MeshMiteredOffsetBisectorCaps -c Release --no-build -- 3
```

Per case: one JIT warm-up on two intersecting spheres (`ev = 4`), then interleaved paired rounds (`off` vs `on`, `BisectorCapsEnabled = false` vs `true`, matching unmodified `origin/master` `5e6ecebf`) using default `SimplifyFlatRegions = false`. *(Note: the `#2464` spike reported `7.5–8.8x` on `CubeSphere ev=8/12` because `MeshMiteredOffsetProvenance` runs with `SimplifyFlatRegions = true`, where post-boolean flat simplification adds fixed overhead after the 2-patch boolean; with default `SimplifyFlatRegions = false` here, `ev=8/12` run `25.3x / 41.3x` faster while `ev=16` runs `8.2x` faster because 12 border vertices still enter the arrangement.)* Exit code is 1 if any result is not clean (`MeshRobustRepair.NotCleanReason(result, true) != ""`) or fails `MiteredOffsetOracle.CheckSampledContainment`.

## Measured (net10.0, Release, 2 vCPUs, Linux VM, interleaved vs `origin/master` `5e6ecebf`)

| case | input tris | capV | off pieces | on pieces | off patches | on patches | off ms | on ms | speedup | vol relDiff | bit-eq | clean | oracle |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---|
| WaveSheet 8x8 d0.05 | 128 | 0 | 72,882 | 72,882 | 7,006 | 7,006 | 2,084.7 | 2,005.5 | 1.04x | 0.00e+0 | yes | clean | PASS |
| WaveSheet 16x16 d0.05 | 512 | 0 | 329,078 | 329,078 | 28,707 | 28,707 | 8,144.7 | 7,852.0 | 1.04x | 0.00e+0 | yes | clean | PASS |
| WaveSheet 24x24 d0.05 | 1,152 | 0 | 794,744 | 794,744 | 68,713 | 68,713 | 20,081.4 | 19,766.0 | 1.02x | 0.00e+0 | yes | clean | PASS |
| CubeSphere ev=8 d0.02 | 588 | 296 | 332,696 | 4,696 | 42,944 | 2 | 6,388.5 | 252.6 | 25.29x | 2.40e-8 | no | clean | PASS |
| CubeSphere ev=12 d0.02 | 1,452 | 728 | 915,216 | 12,568 | 118,876 | 2 | 17,358.4 | 419.9 | 41.34x | 1.20e-8 | no | clean | PASS |
| CubeSphere ev=16 d0.02 | 2,700 | 1,268 | 1,808,212 | 190,076 | 235,269 | 18,678 | 39,162.7 | 4,768.6 | 8.21x | 9.36e-9 | no | clean | PASS |
| spheres ev=4 d0.02 | 260 | 0 | 92,870 | 92,870 | 9,569 | 9,569 | 2,019.4 | 1,986.6 | 1.02x | 0.00e+0 | yes | clean | PASS |
| spheres ev=6 d0.02 | 632 | 194 | 288,256 | 138,366 | 33,810 | 16,230 | 5,461.8 | 3,097.7 | 1.76x | 1.72e-7 | no | clean | PASS |
| spheres ev=8 d0.02 | 1,172 | 405 | 616,332 | 222,042 | 74,839 | 26,980 | 12,488.7 | 4,923.4 | 2.54x | 4.81e-8 | no | clean | PASS |
| spheres ev=10 d0.02 | 1,870 | 715 | 1,057,826 | 294,364 | 130,493 | 34,736 | 21,744.1 | 6,416.3 | 3.39x | 4.45e-8 | no | clean | PASS |
| spheres ev=12 d0.02 | 2,730 | 1,094 | 1,645,268 | 367,830 | 204,876 | 42,923 | 32,418.5 | 7,777.7 | 4.17x | 3.21e-8 | no | clean | PASS |
| icosphere s3 d0.02 | 1,280 | 642 | 924,008 | 8,860 | 193,519 | 2 | 20,569.5 | 326.9 | 62.92x | 6.81e-10 | no | clean | PASS |
| torus 12x10 d0.02 | 240 | 120 | 74,372 | 480 | 6,172 | 2 | 2,092.3 | 34.6 | 60.45x | 1.91e-10 | no | clean | PASS |

- **No-regression check:** Open `WaveSheet 8x8 / 16x16 / 24x24` and low-yield `spheres ev=4` bypass bisector caps completely (`capV = 0`), producing bit-identical meshes to `origin/master` at `1.02x–1.04x` (zero overhead) and passing the containment oracle.
- **Closed smooth gain:** With default `SimplifyFlatRegions = false`, `CubeSphere ev=8 / 12 / 16` drop from `6.4 s / 17.4 s / 39.2 s` to `0.25 s / 0.42 s / 4.77 s` (`25.3x / 41.3x / 8.2x`; with `SimplifyFlatRegions = true` as in `#2464`, `ev=8 / 12` are `7.5–8.8x`), `icosphere s3` and `torus 12x10` cancel to 2 patches (`62.9x / 60.5x`), and the #2299 intersecting spheres (`ev=12`) drop from `32.4 s` (`1.65M` pieces) to `7.8 s` (`368k` pieces, `4.17x` faster). Every result is clean and passes `MiteredOffsetOracle.CheckSampledContainment`.
