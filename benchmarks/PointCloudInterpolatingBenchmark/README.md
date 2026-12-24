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

**Verdict (corrected after the review of PR 3411).** Co3Ne does not replace C1 and is no way to a solid. At most it is an
opt-in that returns an **open** surface from points with little noise, without hole filling. That use is not yet shown on real object scans.

**Stop rule** (clean and uneven procedural cases and 10 Thingi10K models, 14 cases): **triggered as registered** (after hole
filling and repair, 4 of 14 lose more than 1 % of the surface, the limit is 1 in 5). It is not triggered with filling alone.

| | value |
|---|---|
| Mean distance, Co3Ne + fill over C1 (9 cases where C1 returns a surface) | median 0.36, range 0.15 to 0.76 |
| of which the 4 procedural scenes / the 5 Thingi10K models | median 0.19 / 0.56 (the registered bar was 0.5) |
| Closed and manifold with at most 1 % holes after fill | 14 of 14 (geogram and prototype) |
| More than 1 % of the area farther than 2 spacings from the truth after fill | geogram 2 of 14, prototype 3 of 14 |
| Also free of self-intersections and other library defects after fill | 5 of 14 (prototype: 4 of 14) |
| Clean after `MeshRobustRepair` too | 14 of 14, but 4 lose 3.5 to 26 % of the surface |
| Time: C1 where it succeeds, geogram, prototype (filling not included) | 28 to 65 s, 0.1 to 0.3 s, 0.8 to 1.5 s |

**Noise** (20000-point torus, mean distance in spacings, noise sigma in spacings):

| sigma | 0.25 | 0.5 | 1 |
|---|---|---|---|
| C1 | 0.15 | 0.20 | 0.29 |
| prototype, no fill | 0.13 | 0.23 | 0.38 |
| prototype + fill | 0.13 | 0.23 | 0.62 (8 % of the area invented) |

The lead is nearly gone at a quarter of a spacing and C1 is better from half a spacing on.

| Thingi10K (10 models, no repair) | median distance | worst |
|---|---|---|
| geogram Co3Ne | 0.086 | 0.235 |
| Open3D ball pivoting | 0.124 | 0.348 |
| Open3D screened Poisson | 3.2 | 10.7 (normals oriented by Open3D failed on several: not a fair Poisson verdict) |

C1 returns `NormalsFailed` (`AmbiguousOrientation`) on 6 of the 10 Thingi10K models, on all 4 LiDAR windows, both gap scenes and
the thin plate.

| LiDAR window (held-out 10 %: mean distance to the surface), no hole filling | prototype | geogram | ball pivoting | Poisson | wrap |
|---|---|---|---|---|---|
| tile 32_294_5628, all returns | 0.19 | 0.24 | 0.28 | 0.31 | 1.87 |
| tile 32_294_5628, ground | 0.050 | 0.050 | 0.059 | 0.049 | 0.66 |
| tile 32_330_5645, all returns | 0.037 | 0.037 | 0.040 | 0.049 | 0.41 |
| tile 32_330_5645, ground | 0.036 | 0.036 | 0.039 | 0.048 | 0.64 |

**Do not fill an open surface.** `MeshAutoRepair` closes all 4 terrain windows with a second layer over the whole area: about half
of the area of the filled mesh is then in triangles with an edge above 10 spacings (`long_area` in the judge). The distance columns
do not show it.

**Where it loses.**
- 1 % noise (one torus scene): distance 0.96 against C1's 0.73, and many open edges before filling.
- Two sheets 2 spacings apart: Co3Ne connects them (hundreds of bridge triangles). At 6 spacings almost none.
- Filling invents surface (above), and `MeshRobustRepair` on the open Co3Ne mesh removes 7 to 34 % of a LiDAR window.
- Simulated scans in the review (6 views, hidden parts missing, noise 0.25 spacings; not rerun here): filled results cross
  themselves on 10 of 10, C1 returns `NormalsFailed` on 9 of 10.

**Point order.** The prototype's edge keys need a mixing hash: with the default hash of `long`, 40000 points stored in scan order
took 26 s instead of 1.8 s (same output on all 20 data sets). Fixed in `Co3Ne.cs`.

**Prototype against geogram.** Same distances within a few percent; the same bytes serial and parallel. It has more open edges
before filling (no post-processing step) and is several times slower (its own k-d tree, no tuning).

**Real object scans** (not run yet): `python scripts/real3d.py <real3d-ad-ply.zip>` runs the narrow test of #887 and prints why
C1 refuses (#3426). Data: Real3D-AD camera scans, CC BY 4.0, downloaded by hand from the link in its repository.

**Not covered.** No real handheld or turntable object scans (the Stanford repository is not reachable from the build machine); the real
scans are airborne LiDAR. No scans with outliers or misaligned passes.

Real data: Thingi10K models were downloaded to a temporary folder and deleted; none is committed. LiDAR: Land NRW, dl-de/zero-2-0.
