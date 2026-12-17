# Tutorial 6 — Implicit Modeling, Thin Shells, and Lattices

*Part 6 of 8 · Previous: [Tutorial 5](05-voxels-winding-and-solidify.md) · Next: [Tutorial 7](07-dmesh3-provenance-and-geodesics.md) · [Tutorials Index](README.md) · Compiled Example: [Tutorial06ImplicitAndLatticesExample.cs](../../examples/Tutorial06ImplicitAndLatticesExample.cs)*

This tutorial revisits the implicit-modeling notes from [Signed Distance Fields (2017)](http://www.gradientspace.com/tutorials/2017/11/21/signed-distance-fields-tutorial) and [Implicit Surface Modeling (2018)](http://www.gradientspace.com/tutorials/2018/2/20/implicit-surface-modeling).

**Audience:** Users generating thin shells, cellular structures, or multi-slice lofts who need clean closed solids at coarse grid spacing or branching topology changes.

**Outcomes:**
- Replace single-field `MarchingCubes` on sub-cell walls (`w < h`) with `TwoLevelMarchingTetrahedra`.
- Generate clean, spatially graded uniform and skeletal TPMS structures with `TpmsLattice`.
- Loft planar sections — including 1-to-2 branching saddles — into closed meshes via `ContourLoft` and `ContourLoftStack`.

---

## 1. Thin Shells (`MarchingCubes` vs. `TwoLevelMarchingTetrahedra`)

### Then: Single-Field Marching Cubes Shatters Thin Shells

In `1.0.324`, extracting a thin shell meant implementing `ImplicitFunction3d` (or composing `ImplicitSphere3d` and `ImplicitHalfSpace3d`) for `|f(p)| - t` and contouring `0` with `MarchingCubes`. When the wall thickness `2t` drops below the cell size `h`, grid corners on both sides of the shell stay positive and the sheet breaks into fragments or disappears.

In `CompareThinShellContouring` (`r = 1.0`, `t = 0.0125`, `h = 0.10`, clipped by `z <= 0.5`), the wall is `w = 0.0250` (`CellSize = 0.10`). Classic `MarchingCubes` emits `1,888` triangles split across `154` disconnected pods holding only `0.004252` volume out of `0.235628`:

<!-- snippet: Tutorial06ImplicitAndLatticesExample.cs#t06_classic_mc_thin_shell -->
```csharp
var mc = new MarchingCubes {
    Implicit = singleField,
    IsoValue = 0.0,
    Bounds = bounds,
    CubeSize = cellSize
};
mc.Generate();
DMesh3 mcMesh = mc.Mesh;
```
<!-- /snippet -->

### Now: Two-Level Marching Tetrahedra

`TwoLevelMarchingTetrahedra` contours both walls (`f = +t` and `f = -t`) plus the optional domain half-space `z <= 0.5` consistently inside each subdivided tetrahedron, keeping thin sheets connected even when thinner than a grid cell:

<!-- snippet: Tutorial06ImplicitAndLatticesExample.cs#t06_two_level_mt -->
```csharp
var twoLevel = new TwoLevelMarchingTetrahedra {
    Field = sphereField,
    HalfWidth = halfWidth,
    Domain = capDomain,
    Bounds = bounds,
    CellSize = cellSize
};
twoLevel.Generate();
DMesh3 twoLevelMesh = twoLevel.Mesh;
```
<!-- /snippet -->

On the same input (`h = 0.10`), `TwoLevelMarchingTetrahedra` builds `1` closed clean component (`14,576` triangles, `0` self-intersections) with volume `0.235254` (`0.16 %` error vs. analytical `0.235628`).

| Contoured Thin Bowl (`w = 0.0250`, `h = 0.10`) | Triangles | Components | Volume | Outcome |
|---|---|---|---|---|
| `MarchingCubes` (`\|f\| - t`) | `1,888` | `154` | `0.004252` | `154` shattered pods (`ExpectedVol = 0.235628`) |
| `TwoLevelMarchingTetrahedra` | `14,576` | `1` | `0.235254` | Closed, clean, `0` SI (`0.16 %` error) |

---

## 2. Uniform and Graded Lattices (`TpmsLattice`)

Hand-evaluating trigonometric fields in `MarchingCubes` left open box boundaries and required trial-and-error offsets for target solid fraction. `TpmsLattice` maps `VolumeFraction` via sampled quantiles, caps boundaries cleanly, and runs exact self-intersection checks (`VerifySelfIntersections = true`).

For `TpmsStyle.Sheet`, keep walls at least two cubes thick (`CellSize / Divisions`): `gyroidSheet` uses `Divisions = 24` to realize `0.2859` volume fraction (target `0.30`, mean thickness `0.0834`). The graded `SkeletalLow` run uses `Divisions = 12` with `VolumeFractionAt` (which overrides fixed `VolumeFraction`):

<!-- snippet: Tutorial06ImplicitAndLatticesExample.cs#t06_tpms_lattices -->
```csharp
var gyroidSheet = new TpmsLattice {
    Type = TpmsType.Gyroid,
    Style = TpmsStyle.Sheet,
    CellSize = 1.0,
    Divisions = sheetDivisions,
    VolumeFraction = 0.30,
    Box = box,
    VerifySelfIntersections = true
};
gyroidSheet.Compute();
if (gyroidSheet.Status != TpmsStatus.Ok || gyroidSheet.Mesh == null)
    throw new InvalidOperationException("Gyroid TPMS failed: " + gyroidSheet.Status + " " + gyroidSheet.Message);

var gradedNetwork = new TpmsLattice {
    Type = TpmsType.Gyroid,
    Style = TpmsStyle.SkeletalLow,
    CellSize = 1.0,
    Divisions = divisions,
    VolumeFractionAt = p => 0.22 + 0.32 * p.z,
    Box = box,
    VerifySelfIntersections = true
};
gradedNetwork.Compute();
if (gradedNetwork.Status != TpmsStatus.Ok || gradedNetwork.Mesh == null)
    throw new InvalidOperationException("Graded TPMS failed: " + gradedNetwork.Status + " " + gradedNetwork.Message);
```
<!-- /snippet -->

- `gyroidSheet`: `12,196` triangles, `Status = Ok`, `0` self-intersections, `RealizedVolumeFraction = 0.2859`.
- `gradedNetwork` (`0.22 + 0.32 * p.z`): `1,944` triangles, `Status = Ok`, `0` self-intersections, `RealizedVolumeFraction = 0.3444`, bottom-half triangle area `1.7388` vs. top-half `2.9274`.

---

## 3. Section Lofting (`ContourLoft` and `ContourLoftStack`)

`ContourLoft` connects single closed contours with minimum-area triangulation (`ContourLoftCost.MinimumArea`) and optional planar caps. `ContourLoftStack` handles multi-slice elevation stacks with 1-to-2 topology branching (`LoweredSaddle = true`):

<!-- snippet: Tutorial06ImplicitAndLatticesExample.cs#t06_contour_loft_stack -->
```csharp
var frustumLoft = new ContourLoft {
    Cost = ContourLoftCost.MinimumArea,
    Caps = true,
    CheckSelfIntersections = true
};
ContourLoftResult frustum = frustumLoft.Compute(lower, upper);
if (frustum.Status != ContourLoftStatus.Success || frustum.Mesh == null)
    throw new InvalidOperationException("ContourLoft failed: " + frustum.Status);

var slices = new List<IList<IList<Vector3d>>> {
    new List<IList<Vector3d>> { Circle(0.0, 0.0, 0.0, 2.4, 24) },
    new List<IList<Vector3d>> {
        Circle(-1.05, 0.0, 1.8, 0.75, 16),
        Circle(1.05, 0.0, 1.8, 0.75, 16)
    },
    new List<IList<Vector3d>> {
        Circle(-1.05, 0.0, 3.6, 0.55, 16),
        Circle(1.05, 0.0, 3.6, 0.55, 16)
    }
};
var stackLoft = new ContourLoftStack {
    CapEnds = true,
    LoweredSaddle = true,
    CheckSelfIntersections = true
};
ContourLoftStackResult branch = stackLoft.Compute(slices);
if (branch.Status != ContourLoftStackStatus.Success || branch.Mesh == null)
    throw new InvalidOperationException("ContourLoftStack failed: " + branch.Status);
```
<!-- /snippet -->

| Loft Case | Status | Triangles | Volume | Clean & Grouping |
|---|---|---|---|---|
| `ContourLoft` frustum (`r1 = 2, r2 = 1, h = 2`) | `Success` | `92` | `14.493867` | Clean (`2.451e-14 %` volume error) |
| `ContourLoftStack` (`LoweredSaddle = true`) | `Success` | `196` | `23.305183` | Clean, `0` SI, `3` slab loft groups |

![Comparison of MarchingCubes sub-cell shattering, TwoLevelMarchingTetrahedra thin bowl, graded Gyroid TPMS, and branching ContourLoftStack](assets/t06-implicit-thin-shells-and-tpms.png)

---

## See Also

- [Contouring, Offset Surfaces, Lofting & TPMS Guide](../contouring-and-offsets.md)
- [Repair, Solidification & Wrapping Guide](../repair-and-wrapping.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
- ["Then and Now" Tutorials Index](README.md)
