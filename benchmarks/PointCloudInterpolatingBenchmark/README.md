# Co3Ne against C1 (issue #887)

Does an interpolating reconstruction (Co3Ne, Boltcheva and Lévy 2017, as in geogram) help point cloud to surface? Test only; the
library is unchanged. Pre-registration, stop rule and judge: [issue #887](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/887).

- `Program.cs`: C1 (`PointCloudSurface`), the alpha wrap, the prototype, `MeshAutoRepair` (`fill`), then `MeshRobustRepair` (`repair`).
- `Co3Ne.cs`: the prototype, ported in outline from geogram (BSD-3, notice in the file).
- `scripts/`: data (`gen.py`, `thingi.py`, `lidar.py`), judge (`common.py`), planted wrong results (`plant.py`), `run.py`, `summary.py`.

```bash
export CO3NE_WORK=/tmp/co3ne VORPALITE=<geogram build>/bin/vorpalite     # Python: numpy, scipy, open3d, laspy, lazrs
dotnet build -c Release
cd scripts && python3 plant.py && python3 gen.py && python3 thingi.py && python3 lidar.py
python3 run.py c1,wrap,geogram10,geogram10+fill,geogram10+repair,proto,proto-serial,proto+fill,poisson,bpa && python3 summary.py
```

## Results (2026-12-22)

4-core cloud container (times indicative), library `543be578`, geogram `1be32a4`. 20000 points per case (a torus canary of
6000, airborne LiDAR windows of 23k to 58k). Distances are in median point spacings, mean of both directions to the true surface.
The Co3Ne radius (10 spacings) was chosen on the procedural scenes and then frozen.

**Checks.** The judge flags a removed patch, a bridge triangle, a non-manifold fin, a flipped triangle and a shifted surface.
The sphere comes out closed with distance 0.017; C1 on the 6000-point torus gives 0.0073, the value in the design note.

**Stop rule** (clean and uneven procedural cases and 10 Thingi10K models, 14 cases): not triggered.

| | value |
|---|---|
| Mean distance, Co3Ne + fill over C1 (8 cases where C1 returns a surface) | median 0.36, range 0.14 to 0.57 |
| Closed and manifold with at most 1 % holes after fill | 14 of 14 (geogram and prototype) |
| Also free of self-intersections and other library defects after fill | 5 of 14 (prototype: 4 of 14) |
| Clean after `MeshRobustRepair` too | 14 of 14, but 4 lose 1.1 to 26 % of the surface |
| Time: C1 where it succeeds, geogram, prototype | 11 to 59 s, 0.04 to 0.4 s, 0.5 to 2.4 s |

| Thingi10K (10 models, no repair) | median distance | worst |
|---|---|---|
| geogram Co3Ne | 0.086 | 0.235 |
| Open3D ball pivoting | 0.124 | 0.348 |
| Open3D screened Poisson | 3.2 | 10.7 (normals oriented by Open3D failed on several: not a fair Poisson verdict) |

C1 returns `NormalsFailed` (`AmbiguousOrientation`) on 6 of the 10 Thingi10K models, on all 4 LiDAR windows, both gap scenes and
the thin plate.

| LiDAR window (held-out 10 %: mean distance to the surface) | prototype + fill | geogram (no fill) | ball pivoting | Poisson | wrap |
|---|---|---|---|---|---|
| tile 32_294_5628, all returns | 0.17 | 0.24 | 0.28 | 0.31 | 1.87 |
| tile 32_294_5628, ground | 0.045 | 0.050 | 0.059 | 0.049 | 0.66 |
| tile 32_330_5645, all returns | 0.031 | 0.037 | 0.040 | 0.049 | 0.41 |
| tile 32_330_5645, ground | 0.032 | 0.036 | 0.039 | 0.048 | 0.64 |

**Where it loses.**
- 1 % noise (one torus scene): distance 0.96 against C1's 0.73, and many open edges before filling.
- Two sheets 2 spacings apart: Co3Ne connects them (hundreds of bridge triangles). At 6 spacings almost none.
- Open surfaces stay open, which is right, but `MeshRobustRepair` on them removes 7 to 34 % of a LiDAR window.

**Prototype against geogram.** Same distances within a few percent; the same bytes serial and parallel. It has more open edges
before filling (no post-processing step) and is several times slower (its own k-d tree, no tuning).

**Not covered.** No handheld or turntable object scans (the Stanford repository is not reachable from the build machine); the real
scans are airborne LiDAR. No scans with outliers or misaligned passes.

Real data: Thingi10K models were downloaded to a temporary folder and deleted; none is committed. LiDAR: Land NRW, dl-de/zero-2-0.
