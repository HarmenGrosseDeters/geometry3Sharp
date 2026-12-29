# Showcase A: Civil Site Model (UTM Grading to Watertight Plinth & Subsurface Tets)

**Audience:** Civil, GIS, architectural, and simulation developers moving terrain, earthworks volumes, building massing, watertight cellular models, and tetrahedral FEM meshes through a single coordinate-safe C# pipeline.

Every geometry input, breakline, building footprint, and test check in [SiteModelShowcaseExample.cs](../../examples/SiteModelShowcaseExample.cs) is procedural, deterministic, and checked by `SiteModelShowcaseTests` and `DocExamplesTests`.

- **Design note:** [SHOWCASE_SITE_MODEL.md](../../internal/design/SHOWCASE_SITE_MODEL.md)
- **Compiled source:** [SiteModelShowcaseExample.cs](../../examples/SiteModelShowcaseExample.cs)
- **Scene renderer:** [SiteModelScene.cs](../../../tools/DocRender/Scenes/SiteModelScene.cs)

---

## End-to-End Architecture

1. **UTM terrain & breaklines (`ConstrainedDelaunayMesh2`):** Triangulate a procedural `80 x 60` m hillside (`224` triangles) centered at `(632000, 5712000, 100)` m while enforcing outer perimeter rings and `3` diagonal swale breakline segments.
2. **Certified slope grading (`TerrainSlopeDesign`):** Grade a closed `20 x 16` m pad at `z = 0` m plus an access apron descending to `-0.8` m at `1:1.5` (`Tolerance = 0.05` m, `LocalFrame = true`, `Directions.Auto`), keeping double-precision ULP resolution around zero.
3. **2.5D vs. 3D cut/fill cross-check (`TerrainVolumeDifference` + `ExactMesh`):** Verify `SlopeDesign` volumes against `TerrainVolumeDifference` (`BeforeOverlaps = 0`, `AfterOverlaps = 0`) and cross-check total cut/fill (`slopeDiff + padDiff`) against one shared lazy `ExactMesh` DAG.
4. **Extruded massing, cellular plinth & 3MF/GLB export (`MeshExtrudeMesh`, `MeshMiteredOffset`, `TpmsLattice`):** Extrude an L-wing pavilion and stepped tower onto `DesignSolid`, scale `1:200`, hollow a `12` mm inset plinth frame filled with a Gyroid sheet lattice (`CellSize = 0.080`, `Divisions = 8`, `VolumeFraction = 0.42`), and round-trip binary `.3mf` and `.glb`.
5. **Subsurface finite elements (`MeshTetrahedralization`, `TetMeshMarkers`, `TetMeshWriter`):** Tetrahedralize `DesignSolid` via creased alpha-wrap meshing (`RelativeAlpha = 20`, `RelativeOffset = 300`) and export Gmsh 4.1 (`Msh41`) ASCII output with `0` inverted tetrahedra.

![Site Model: UTM CDT, Slope Grading, Volumes and Massing](assets/site-model-grading-and-buildings.png)

---

## Stage 1: UTM Terrain TIN with Breaklines

Building directly at Zone 32N easting/northing coordinates `(632000, 5712000, 100)` m demonstrates why breaklines belong inside `ConstrainedDelaunayMesh2` before grading begins: the swale constraints lock drainage edges across the hillside grid (`224` triangles, `3` segments).

<!-- snippet: SiteModelShowcaseExample.cs#site_cdt_terrain -->
```csharp
var input = new ConstrainedMesh2Input();
int nx = 13, ny = 10;
double x0 = -40.0, x1 = 40.0, y0 = -30.0, y1 = 30.0;
var outerIndices = new List<int>();
var heights = new List<double>();

for (int j = 0; j < ny; ++j) {
    double ly = y0 + (y1 - y0) * j / (ny - 1);
    for (int i = 0; i < nx; ++i) {
        double lx = x0 + (x1 - x0) * i / (nx - 1);
        Vector3d w = toWorld(lx, ly);
        input.Points.Add(new Vector2d(w.x, w.y));
        heights.Add(w.z);
    }
}
// Enforce outer perimeter edges explicitly in CCW order.
for (int i = 0; i < nx - 1; ++i) outerIndices.Add(i);
for (int j = 0; j < ny - 1; ++j) outerIndices.Add(j * nx + (nx - 1));
for (int i = nx - 1; i > 0; --i) outerIndices.Add((ny - 1) * nx + i);
for (int j = ny - 1; j > 0; --j) outerIndices.Add(j * nx);
input.Rings.Add(new Mesh2Ring(outerIndices.ToArray()));

// Add diagonal swale breakline segments across the site.
double[,] swaleCoords = {
    { -32.0, -20.0 }, { -12.0, -8.0 }, { 8.0, 4.0 }, { 28.0, 18.0 }
};
int baseIdx = input.Points.Count;
for (int k = 0; k < swaleCoords.GetLength(0); ++k) {
    Vector3d w = toWorld(swaleCoords[k, 0], swaleCoords[k, 1]);
    input.Points.Add(new Vector2d(w.x, w.y));
    heights.Add(w.z - 0.15 * scale);
}
for (int k = 0; k < swaleCoords.GetLength(0) - 1; ++k)
    input.Segments.Add(new Mesh2Segment(baseIdx + k, baseIdx + k + 1, marker: 10));

input.Heights = heights;
var cdt = new ConstrainedDelaunayMesh2 { ResolveCrossings = true };
ConstrainedTriangulation2Result cdtResult = cdt.Compute(input);
if (cdtResult.Status != Triangulation2Status.Success)
    throw new InvalidOperationException("CDT terrain failed: " + cdtResult.FailureDetail);
DMesh3 utmTerrain = cdtResult.Mesh.ToDMesh3(labelsAsGroups: false);
```
<!-- /snippet -->

---

## Stage 2: Slope Grading in an Exact Local Frame

At UTM magnitudes, binary64 spacing is `~9.3e-10` m; setting `LocalFrame = true` shifts the workspace origin near the toes (`UsedOrigin`), restores world inputs bit-for-bit, and returns a certified `Composite`, `SlopeRegion`, and `CatchLines` without `LocalFrameFallback`.

<!-- snippet: SiteModelShowcaseExample.cs#site_slope_design -->
```csharp
var slopeDesign = new TerrainSlopeDesign {
    Toes = {
        SlopeToe.Constant(toeWorld, closed: true, side: SlopeToe.Sides.Outside,
            slope: SlopeSpec.Ratio(1.5))
    },
    Terrain = utmTerrain,
    Direction = TerrainSlopeDesign.Directions.Auto,
    Tolerance = 0.05 * scale,
    BuildComposite = true,
    LocalFrame = true
};
bool ok = slopeDesign.Compute();
if (!ok || slopeDesign.Status != TerrainSlopeDesign.Statuses.Success)
    throw new InvalidOperationException("TerrainSlopeDesign failed: " + slopeDesign.Status + " - " + slopeDesign.Message);
```
<!-- /snippet -->

> **Coordinate rule:** Keep exact CSG, `MeshMiteredOffset`, `TpmsLattice`, and `float32` I/O inside this shifted local frame ([getting-started.md](../getting-started.md#4-large-coordinates-utm-gauss-krüger)). Writing a binary STL box directly at `(632117.37, 5712043.63, 100.19)` m lost `0.1301` m of vertex accuracy, whereas shifting to the local origin (`-utmSampleOrigin`) cut quantization loss to `0.000E+000` m.

---

## Stage 3: Certified 2.5D vs. Exact 3D Cut/Fill Volumes

Evaluating `designExact`, `existingExact.Difference(designExact)`, and `designExact.Difference(existingExact)` through one shared `ExactMesh` DAG rounds each Boolean output only once cleanly. For 2.5D cross-checks, slope-only `SlopeDiff` (`22.338` m³ cut, `59.962` m³ fill) matches `SlopeDesign` to machine tolerance (`<= 1e-8` rel), whereas the total 2.5D (`SlopeDiff + PadDiff`, adding `83.345` m³ cut and `182.595` m³ fill) vs. 3D `ExactMeshBoolean` cross-check agrees within a separate `< 1e-4` bound (`2.591E-005` cut, `3.991E-005` fill, reflecting the `Tolerance`-bounded snap offset).

<!-- snippet: SiteModelShowcaseExample.cs#site_volume_crosscheck -->
```csharp
ExactMesh existingExact = ExactMesh.FromDMesh(existingSolid);
ExactMesh designExact = existingExact
    .Difference(ExactMesh.FromDMesh(padCutPrism))
    .Difference(ExactMesh.FromDMesh(slopeCutPrism))
    .Union(ExactMesh.FromDMesh(padFillPrism))
    .Union(ExactMesh.FromDMesh(slopeFillPrism))
    .Intersection(ExactMesh.FromDMesh(siteClipBox));

ExactMeshBoolean designBool = designExact.ToBoolean();
ExactMeshBoolean cutBool = existingExact.Difference(designExact).ToBoolean();
ExactMeshBoolean fillBool = designExact.Difference(existingExact).ToBoolean();
if (!designBool.Compute() || !designBool.RoundingClean || designBool.Result == null)
    throw new InvalidOperationException("Design solid boolean failed: " + designBool.Error);
if (!cutBool.Compute() || !fillBool.Compute() || !cutBool.RoundingClean || !fillBool.RoundingClean)
    throw new InvalidOperationException("Exact cut/fill volume cross-check failed: " + cutBool.Error + " / " + fillBool.Error);
DMesh3 designSolid = designBool.Result;

DMesh3 localComposite = TranslateCopy(slopeDesign.Composite, new Vector3d(0.0, 0.0, -origin.z));
DMesh3 localSlopeRegion = TranslateCopy(slopeDesign.SlopeRegion, new Vector3d(0.0, 0.0, -origin.z));

var slopeDiff = new TerrainVolumeDifference(localTerrain, localComposite);
if (!slopeDiff.Compute())
    throw new InvalidOperationException(
        $"Slope TerrainVolumeDifference failed (BeforeOverlaps={slopeDiff.BeforeOverlaps}, AfterOverlaps={slopeDiff.AfterOverlaps}).");

var padDiff = new TerrainVolumeDifference(localTerrain, padTin);
if (!padDiff.Compute())
    throw new InvalidOperationException(
        $"Pad TerrainVolumeDifference failed (BeforeOverlaps={padDiff.BeforeOverlaps}, AfterOverlaps={padDiff.AfterOverlaps}).");

double terrainDiffCut = slopeDiff.CutVolume + padDiff.CutVolume;
double terrainDiffFill = slopeDiff.FillVolume + padDiff.FillVolume;

double exactCutVol = MeshMeasurements.VolumeArea(
    cutBool.Result, cutBool.Result.TriangleIndices(), cutBool.Result.GetVertex).x;
double exactFillVol = MeshMeasurements.VolumeArea(
    fillBool.Result, fillBool.Result.TriangleIndices(), fillBool.Result.GetVertex).x;
```
<!-- /snippet -->

---

## Stage 4: Massing, Hollow Gyroid Plinth & 3MF/GLB Round-Trip

Uniting the extruded buildings with `DesignSolid` produces `SiteWithBuildingsSolid` (`1084` closed manifold triangles); scaling `1:200` brings the tabletop assembly into `[~0.40 x 0.30]` m where `MeshMiteredOffset` (`0.012` m inward) and `TpmsLattice` Gyroid sheet cells build a self-intersection-free watertight solid (`13226` triangles, volume `0.012986`, Gyroid core `12532` triangles / `0.001756`).

Here "watertight" verifies closed, oriented 2-manifold topology only (`NotCleanReason == ""`); no wall-thickness, overhang, or slicer printability check is performed (`0.080` m gyroid cell on a `~0.40` m model). Binary `.3mf` preserves full cleanliness (`NotCleanReason == ""`), whereas `float32` binary `.glb` round-trips closed within `4.174E-006%` volume delta (`NotCleanReason == "self-intersections"` on dense seams).

![Site Model: 1:200 Cellular Plinth and Subsurface TetMesh](assets/site-model-plinth-and-tets.png)

Experimental: `MeshMiteredOffset` needs `#pragma warning disable G3EXP005` (see the README).

<!-- snippet: SiteModelShowcaseExample.cs#site_printable_plinth_io -->
```csharp
// Scale 1:200 to compact architectural model (~0.40 x 0.30 x 0.12) anchored near origin.
double modelScale = 0.005 / scale;
DMesh3 scaledSite = new DMesh3(siteWithBuildings);
MeshTransforms.Scale(scaledSite, modelScale);

AxisAlignedBox3d sb = scaledSite.CachedBounds;
var outerPlinth = new TrivialBox3Generator {
    Box = new Box3d(new AxisAlignedBox3d(
        new Vector3d(sb.Min.x, sb.Min.y, sb.Min.z - 0.055),
        new Vector3d(sb.Max.x, sb.Max.y, sb.Min.z + 0.005)))
}.Generate().MakeDMesh();

// Hollow an inward 12 mm plinth frame using exact MeshMiteredOffset and fill the core with a Gyroid sheet lattice.
#pragma warning disable G3EXP005
var insetCore = new MeshMiteredOffset {
    Mesh = outerPlinth,
    Mode = MeshMiteredOffset.OffsetModes.Inward,
    Distance = 0.012,
    MiterLimit = 4.0
};
if (!insetCore.Compute() || !insetCore.RoundingClean || insetCore.Result == null)
    throw new InvalidOperationException("Plinth mitered inset failed: " + insetCore.Error);
#pragma warning restore G3EXP005

DMesh3 hollowFrame = ExactMesh.FromDMesh(outerPlinth)
    .Difference(ExactMesh.FromDMesh(insetCore.Result))
    .Round();

AxisAlignedBox3d coreBox = insetCore.Result.CachedBounds;
coreBox.Expand(0.002);

var tpms = new TpmsLattice {
    Type = TpmsType.Gyroid,
    Style = TpmsStyle.Sheet,
    CellSize = 0.080,
    Divisions = 8,
    VolumeFraction = 0.42,
    Box = coreBox,
    VerifySelfIntersections = true
};
tpms.Compute();
if (tpms.Status != TpmsStatus.Ok)
    throw new InvalidOperationException("TPMS plinth core failed: " + tpms.Status + " - " + tpms.Message);

DMesh3 watertightModel = ExactMesh.FromDMesh(scaledSite)
    .Union(ExactMesh.FromDMesh(hollowFrame))
    .Union(ExactMesh.FromDMesh(tpms.Mesh))
    .Round();

WriteOptions writeOpts = WriteOptions.Defaults;
writeOpts.bWriteBinary = true;
writeOpts.bPerVertexNormals = true;

string path3mf = Path.Combine(tempDirectory, "site-model.3mf");
string pathGlb = Path.Combine(tempDirectory, "site-model.glb");
IOWriteResult wr3mf = StandardMeshWriter.WriteMesh(path3mf, watertightModel, writeOpts);
IOWriteResult wrGlb = StandardMeshWriter.WriteMesh(pathGlb, watertightModel, writeOpts);
if (wr3mf.code != IOCode.Ok || wrGlb.code != IOCode.Ok)
    throw new IOException("Mesh export failed: " + wr3mf.message + " / " + wrGlb.message);

var reader3mf = new DMesh3Builder();
var readerGlb = new DMesh3Builder();
IOReadResult rd3mf = StandardMeshReader.ReadFile(path3mf, ReadOptions.Defaults, reader3mf);
IOReadResult rdGlb = StandardMeshReader.ReadFile(pathGlb, ReadOptions.Defaults, readerGlb);
if (rd3mf.code != IOCode.Ok || rdGlb.code != IOCode.Ok)
    throw new IOException("Mesh readback failed.");
```
<!-- /snippet -->

---

## Stage 5: Subsurface Tetrahedral Mesh (`Msh41`)

`MeshTetrahedralization` uses creased alpha-wrap meshing (`RelativeAlpha = 20`, `RelativeOffset = 300`, not an input-exact CDT) to discretize the closed `DesignSolid` earthworks block (`3840` vertices, `13405` tetrahedra, `0` inverted tets, minimum dihedral `10.02` deg), attaches surface boundary group markers via `TetMeshMarkers`, and formats ASCII Gmsh 4.1 text with `TetMeshWriter`.

<!-- snippet: SiteModelShowcaseExample.cs#site_tet_subsurface -->
```csharp
var tetGen = new MeshTetrahedralization(designSolid) {
    RelativeAlpha = 20,
    RelativeOffset = 300
};
bool tetOk = tetGen.Compute();
if (!tetOk || tetGen.Status != MeshTetrahedralization.TetStatus.Success || tetGen.Result == null)
    throw new InvalidOperationException("Subsurface tetrahedralization failed: " + tetGen.Status + " - " + tetGen.Error);

TetMeshMarkers markers = TetMeshMarkers.Compute(tetGen.Result, designSolid);
string mshText;
using (var sw = new StringWriter()) {
    TetMeshWriter.Write(sw, tetGen.Result, markers, TetMeshWriter.Format.Msh41);
    mshText = sw.ToString();
}
```
<!-- /snippet -->

---

## Measured Pipeline Numbers

All values below come verbatim from `SiteModelShowcaseTests.SiteModel_AllStagesProduceCleanSolidsAndExactVolumeAgreement`:

| Stage / Metric | Measured Result | Verification / Tolerance |
|---|---|---|
| Terrain CDT & breaklines | `224` tris, `3` segments | `AllFinite == true`, `TerrainDiffBeforeOverlaps == 0` |
| Slope-only cut / fill (`SlopeDesign`) | `22.338` / `59.962` m³ | Matches `SlopeDiff` `22.338` / `59.962` (`<= 1e-8` rel, slope TIN only) |
| Interior pad 2.5D cut / fill (`PadDiff`) | `83.345` / `182.595` m³ | `PadDiffAfterOverlaps == 0` |
| Total 2.5D cut / fill (`SlopeDiff + PadDiff`) | `105.684` / `242.557` m³ | `AfterOverlaps == 0` on composite & pad TINs |
| Shared `ExactMesh` cut / fill vs. 2.5D (`ExactBool`) | `105.681` / `242.547` m³ | `< 1e-4` rel (`2.591E-005` cut, `3.991E-005` fill; snap offset) |
| Site + building union solid | `1084` tris | Closed manifold (`NotCleanReason == ""`) |
| `1:200` watertight shell + Gyroid assembly | `13226` tris (`12532` Gyroid), `0.012986` vol | Closed manifold (`NotCleanReason == ""`; no slicer/wall check) |
| Binary 3MF / GLB round-trip fidelity | `13226` / `13226` tris | `0.000E+000%` (`""` clean) / `4.174E-006%` (`float32` seams) |
| Binary STL UTM vs. local quantization error | `0.1301` m vs. `0.000E+000` m | UTM direct write fails precision; local shift exact |
| Alpha-wrap `MeshTetrahedralization` | `3840` verts, `13405` tets, `10.02` deg min dihedral | `InvertedTets == 0`, valid `Msh41` text (alpha `20`, offset `300`) |

- **2D invariance (`Similarity.All2D()`):** Passes across `identity` plus all `7` non-identity plane frames (`rotated z`, `utm`, `scale 2^-10`, `scale 2^10`, `scale 1e-3`, `scale 1e3`, `rotated z, scale 1e-3, utm`).
- **3D invariance & determinism:** Extrusion, building union, mitered plinth, Gyroid lattice, and `MeshTetrahedralization` pass across `Similarity.All()`, `Pow2` bit-identity, random vertex/triangle permutations, and repeated runs.
