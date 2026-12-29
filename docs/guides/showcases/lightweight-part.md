# Showcase B: Lightweight Bracket with Gyroid Infill & Certified LOD

This showcase combines parametric exact CSG, feature-preserving mitered offsetting, Gyroid cellular infill, volumetric alpha-wrap tetrahedralization, crease-preserving quad-dominant remeshing, and certified LOD simplification in one procedural workflow.

- **Audience:** Mechanical, additive-manufacturing, and simulation engineers building automated design-to-analysis and multi-LOD pipelines without manual mesh cleanup.
- **Design note:** [SHOWCASE_LIGHTWEIGHT_PART.md](../../internal/design/SHOWCASE_LIGHTWEIGHT_PART.md)
- **Compiled source:** [LightweightPartShowcaseExample.cs](../../examples/LightweightPartShowcaseExample.cs)
- **Invariant & doc checks:** [LightweightPartShowcaseTests.cs](../../../tests/geometry3Sharp.Tests/LightweightPartShowcaseTests.cs)

---

## Stage 1: Parametric L-Bracket & Bores (`ExactMesh` DAG)

The `[0, 60] x [0, 40] x [0, 50]` mm bracket unions a base flange, a vertical wall, and an extruded triangular gusset (`ConstrainedDelaunayMesh2` + `MeshExtrudeMesh`), then subtracts two mounting bores and a wall relief bore inside one symbolic `ExactMesh` expression before rounding once.

The unbored intermediate solid stays available on the same symbolic DAG without redundant intersections, and the rounded `SolidBracket` reaches `340` closed manifold triangles (`45434.78` mm³ volume, `MeshRobustRepair.NotCleanReason == ""`).

<!-- snippet: LightweightPartShowcaseExample.cs#lightweight_part_parametric_csg -->
```csharp
DMesh3 baseFlange = new TrivialBox3Generator {
    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(60, 40, 12)))
}.Generate().MakeDMesh();
DMesh3 vertWall = new TrivialBox3Generator {
    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(12, 40, 50)))
}.Generate().MakeDMesh();
DMesh3 gusset = BuildGussetPrism(10.0, 34.0, 16.0, 24.0);

DMesh3 bore1 = MakeCylinder(5.0, 16.0, 24, Vector3d.AxisZ, new Vector3d(46, 10, -2));
DMesh3 bore2 = MakeCylinder(5.0, 16.0, 24, Vector3d.AxisZ, new Vector3d(46, 30, -2));
DMesh3 reliefBore = MakeCylinder(6.0, 16.0, 24, Vector3d.AxisX, new Vector3d(-2, 20, 38));

ApplySimilarity(baseFlange, scale, rot, shift);
ApplySimilarity(vertWall, scale, rot, shift);
ApplySimilarity(gusset, scale, rot, shift);
ApplySimilarity(bore1, scale, rot, shift);
ApplySimilarity(bore2, scale, rot, shift);
ApplySimilarity(reliefBore, scale, rot, shift);

ExactMesh unboredExpr = ExactMesh.FromDMesh(baseFlange)
    .Union(ExactMesh.FromDMesh(vertWall))
    .Union(ExactMesh.FromDMesh(gusset));
DMesh3 solidBracket = unboredExpr
    .Difference(ExactMesh.FromDMesh(bore1))
    .Difference(ExactMesh.FromDMesh(bore2))
    .Difference(ExactMesh.FromDMesh(reliefBore))
    .Round();
```
<!-- /snippet -->

![Showcase B Part 1: Parametric L-Bracket and Cutaway Gyroid Infill](assets/lightweight-part-bracket-and-lattice.png)

---

## Stage 2: Inward Mitered Skin & Gyroid Lattice Core

`MeshMiteredOffset` offsets `SolidBracket` inward by `3.25` mm (`MiterLimit = 4.0`, `RoundingClean == true`) to form a watertight `InsetCore` that keeps solid collars around every bore, while `TpmsLattice` generates a Gyroid skeletal network (`TpmsStyle.SkeletalLow`, `CellSize = 26.0` mm, `Divisions = 4`, `VolumeFraction = 0.36`, `VerifySelfIntersections = true`).

Subtracting `(InsetCore \ GyroidNetwork)` from `SolidBracket` in a single `ExactMesh` DAG avoids coplanar shell-to-core overlaps and cuts solid volume by `24.01%` (mass reduction assuming uniform density; `34523.71` mm³, `1278` triangles, `NotCleanReason == ""`).

Experimental: `MeshMiteredOffset` needs `#pragma warning disable G3EXP005` (see the README).

<!-- snippet: LightweightPartShowcaseExample.cs#lightweight_part_gyroid_infill -->
```csharp
#pragma warning disable G3EXP005
var inset = new MeshMiteredOffset {
    Mesh = solidBracket,
    Mode = MeshMiteredOffset.OffsetModes.Inward,
    Distance = 3.25 * scale,
    MiterLimit = 4.0
};
if (!inset.Compute() || !inset.RoundingClean || inset.Result == null)
    throw new InvalidOperationException("Inward mitered shell failed: " + inset.Error);
#pragma warning restore G3EXP005

AxisAlignedBox3d coreLocalBox = new AxisAlignedBox3d(
    new Vector3d(2.5, 2.5, 2.5) * scale,
    new Vector3d(57.5, 37.5, 47.5) * scale);
var tpms = new TpmsLattice {
    Type = TpmsType.Gyroid,
    Style = TpmsStyle.SkeletalLow,
    CellSize = 26.0 * scale,
    Divisions = 4,
    VolumeFraction = 0.36,
    Origin = shift,
    Rotation = rot.ToRotationMatrix(),
    Box = coreLocalBox,
    VerifySelfIntersections = true
};
tpms.Compute();
if (tpms.Status != TpmsStatus.Ok)
    throw new InvalidOperationException("Gyroid infill generation failed: " + tpms.Status + " - " + tpms.Message);

// Subtract internal void pockets (insetCore \ GyroidNetwork) from the solid bracket in one symbolic DAG.
ExactMesh voidPockets = ExactMesh.FromDMesh(inset.Result).Difference(ExactMesh.FromDMesh(tpms.Mesh));
DMesh3 lightweightBracket = ExactMesh.FromDMesh(solidBracket)
    .Difference(voidPockets)
    .Round();
```
<!-- /snippet -->

---

## Stage 3: Volumetric Alpha-Wrap Tetrahedralization & `Msh41` Export

`MeshTetrahedralization` (`RelativeAlpha = 40`, `RelativeOffset = 600`, `CreaseAngleDegrees = 30`) meshes the crease-recovered alpha wrap of `SolidBracket` (not an input-exact CDT) into `2866` vertices and `10054` positively oriented tetrahedra (`0` inverted elements, minimum dihedral `10.04` deg), keeping all bores open and writing `TetMeshMarkers` to ASCII Gmsh 4.1.

<!-- snippet: LightweightPartShowcaseExample.cs#lightweight_part_tet_mesh -->
```csharp
var tetGen = new MeshTetrahedralization(solidBracket) {
    RelativeAlpha = 40,
    RelativeOffset = 600,
    CreaseAngleDegrees = 30
};
if (!tetGen.Compute() || tetGen.Status != MeshTetrahedralization.TetStatus.Success || tetGen.Result == null)
    throw new InvalidOperationException("Bracket tetrahedralization failed: " + tetGen.Status + " - " + tetGen.Error);

TetMeshMarkers markers = TetMeshMarkers.Compute(tetGen.Result, solidBracket);
string msh41Text;
using (var sw = new StringWriter(CultureInfo.InvariantCulture)) {
    TetMeshWriter.Write(sw, tetGen.Result, markers, TetMeshWriter.Format.Msh41);
    msh41Text = sw.ToString();
}
```
<!-- /snippet -->

![Showcase B Part 2: TetMesh Cutaway, QuadRemesher Surface, and Certified LOD](assets/lightweight-part-tet-and-quads.png)

---

## Stage 4: Crease-Preserving `QuadRemesher` & `PolyMeshIO` Interchange

A split/flip-only `Remesher` preconditioning pass (`MaxEdgeLength = 6.0 * scale`, `PreserveBoundaryAndFeatures(..., 10.0)`) subdivides long flat CSG triangles without displacing vertices off planes or creases, then `QuadRemesher` (`TargetEdgeLength = 4.0` mm, `AlignCreases = true`, `PreserveCreases = true`, `CreaseAngleDegrees = 35`, `RetryFinerScales = true`) converts the mesh into `780` polygon faces (`660` quads, `84.6%` quad share, `MeshHausdorffDistance` upper bound `1.051` mm).

Both ASCII OBJ and double-precision binary PLY round-trips through `PolyMeshIO` preserve exact topology (`751` vertices, `780` faces, identical per-face vertex indices) and `0.00` maximum vertex drift (`IOCode.Ok`).

Experimental: `QuadRemesher` needs `#pragma warning disable G3EXP004` (see the README).

<!-- snippet: LightweightPartShowcaseExample.cs#lightweight_part_quad_remesh -->
```csharp
// Split long flat CSG spans without moving vertices off exact planes or creases (10 deg locks 15 deg bore facets too).
DMesh3 quadInput = new DMesh3(solidBracket);
var preSplit = new Remesher(quadInput) {
    SeparateSweeps = false,     // splits and flips in one walk, as the quad mesher's own preparation
    EnableSplits = true,
    EnableFlips = true,
    EnableCollapses = false,
    EnableSmoothing = false,
    PreventNormalFlips = true,
    MinTriangleQuality = 0.0,
    MaxEdgeLength = 6.0 * scale
};
MeshConstraintUtil.PreserveBoundaryAndFeatures(preSplit, 10.0);
for (int pass = 0; pass < 4; ++pass)
    preSplit.BasicRemeshPass();

var quadRemesh = new QuadRemesher(quadInput) {
    TargetEdgeLength = 4.0 * scale,
    AlignCreases = true,
    PreserveCreases = true,
    CreaseAngleDegrees = 35.0,
    RetryFinerScales = true
};
if (quadRemesh.Compute() != QuadRemeshStatus.Success || quadRemesh.Result == null)
    throw new InvalidOperationException("Quad remeshing failed: " + quadRemesh.Status);
DPolyMesh quadMesh = quadRemesh.Result;

DPolyMesh objBack, plyBack;
using (var sw = new StringWriter(CultureInfo.InvariantCulture)) {
    IOWriteResult wrObj = PolyMeshIO.WriteOBJ(sw, quadMesh);
    if (wrObj.code != IOCode.Ok)
        throw new IOException("PolyMesh OBJ write failed: " + wrObj.message);
    using (var sr = new StringReader(sw.ToString())) {
        IOReadResult rdObj = PolyMeshIO.ReadOBJ(sr, ReadOptions.Defaults, out objBack);
        if (rdObj.code != IOCode.Ok)
            throw new IOException("PolyMesh OBJ read failed: " + rdObj.message);
    }
}
using (var ms = new MemoryStream()) {
    using (var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true)) {
        IOWriteResult wrPly = PolyMeshIO.WritePLY(bw, quadMesh, doublePrecision: true);
        if (wrPly.code != IOCode.Ok)
            throw new IOException("PolyMesh PLY write failed: " + wrPly.message);
    }
    ms.Position = 0;
    using (var br = new BinaryReader(ms)) {
        IOReadResult rdPly = PolyMeshIO.ReadPLY(br, ReadOptions.Defaults, out plyBack);
        if (rdPly.code != IOCode.Ok)
            throw new IOException("PolyMesh PLY read failed: " + rdPly.message);
    }
}
```
<!-- /snippet -->

---

## Stage 5: Certified LOD (`Reducer`, `MeshHausdorffDistance`, `MeshEnvelope`)

`Reducer` decimates `LightweightBracket` with `MaxDeviation = 0.18` mm, `MaxDeviationTwoSided = true`, and `PreventSelfIntersections = true`, cutting `1278` triangles to `774` (`39.4%` reduction) while keeping `NotCleanReason == ""`.

Symmetric `MeshHausdorffDistance` (default mode, converged at `Tolerance = 0.01` mm) reports `UpperBound = 0.1872 <= 0.20` mm, and `MeshEnvelope(lightweightBracket, 0.45)` confirms `EnvelopeStatus.Ready` with `0` triangles outside the prism envelope (`0.554 * 0.45 = 0.249 > 0.20` mm lateral clearance). This certifies surface Hausdorff deviation and prism containment at this single tolerance only; it is not structural, thermal, or manufacturing certification of the part.

<!-- snippet: LightweightPartShowcaseExample.cs#lightweight_part_certified_lod -->
```csharp
double maxDevBound = 0.20 * scale;
double reducerMaxDev = 0.18 * scale;
double envelopeEps = 0.45 * scale;
var lodMesh = new DMesh3(lightweightBracket);
int targetTris = Math.Max(400, lodMesh.TriangleCount / 3);
var reducer = new Reducer(lodMesh) {
    MaxDeviation = reducerMaxDev,
    MaxDeviationTwoSided = true,
    PreserveBoundaryShape = true,
    PreventSelfIntersections = true
};
reducer.ReduceToTriangleCount(targetTris);

var hausdorff = new MeshHausdorffDistance(lightweightBracket, lodMesh) {
    Symmetric = true,
    Tolerance = 0.01 * scale
};
if (!hausdorff.Compute() || !hausdorff.Converged)
    throw new InvalidOperationException("Hausdorff verification failed to converge.");

// MeshEnvelope constructs 0.8*eps normal and 0.554*eps lateral clearance prisms; eps = 2.25*maxDevBound certifies 0.20*scale.
var envelope = new MeshEnvelope(lightweightBracket, envelopeEps);
if (envelope.Status != EnvelopeStatus.Ready)
    throw new InvalidOperationException("MeshEnvelope setup failed: " + envelope.Status);

int outsideEnvelopeTris = 0;
foreach (int tid in lodMesh.TriangleIndices()) {
    Index3i t = lodMesh.GetTriangle(tid);
    if (!envelope.ContainsTriangle(lodMesh.GetVertex(t.a), lodMesh.GetVertex(t.b), lodMesh.GetVertex(t.c)))
        outsideEnvelopeTris++;
}
```
<!-- /snippet -->

---

## Measured Pipeline Numbers

All values below come verbatim from `LightweightPartShowcaseTests.LightweightPart_AllStagesProduceCleanMeshesAndCertifiedBounds`:

| Stage / Metric | Measured Result | Verification / Tolerance |
|---|---|---|
| Parametric `SolidBracket` (`ExactMesh`) | `340` tris, `45434.78` mm³ | Closed manifold (`NotCleanReason == ""`) |
| `InsetCore` & Gyroid `TpmsNetwork` | Clean inset & Gyroid network | Both `NotCleanReason == ""` |
| `LightweightBracket` (`3.25` mm skin + infill) | `1278` tris, `34523.71` mm³ (`24.01%` vol drop) | Closed manifold (`NotCleanReason == ""`; mass drop assuming uniform density) |
| Volumetric `MeshTetrahedralization` | `2866` verts, `10054` tets, `10.04` deg min dihedral | `InvertedTets == 0`, valid `Msh41` text |
| `QuadRemesher` (`PreserveCreases`) | `780` faces, `660` quads (`84.6%`), `1.051` mm Hausdorff | Exact `751`-vert / `780`-face OBJ & PLY (`0.00` drift) |
| Certified LOD (`Reducer`) | `774` tris (`-39.4%`) | `NotCleanReason == ""`, `Hausdorff <= 0.1872 <= 0.20` mm (geometric proximity at this tolerance only) |
| Exact containment (`MeshEnvelope`) | `EnvelopeStatus.Ready`, `0` outside tris | `100%` LOD triangles inside `0.45` mm envelope (geometric check only) |

Note: the Certified LOD `MeshHausdorffDistance` and `MeshEnvelope` checks verify geometric proximity at this single tolerance only, not structural or manufacturing certification of the part.

- **3D invariance & determinism:** All `8` frames of `Similarity.All()` are tested across `ExactMesh` CSG, `MeshExtrudeMesh`, `MeshMiteredOffset`, `TpmsLattice`, `FullInfillBoolean`, `MeshTetrahedralization`, `QuadRemesher`, and `Reducer`/`MeshEnvelope` LOD; exact `Pow2` geometric/bit checks run on CSG, `MeshExtrudeMesh`, `InsetCore`, `TpmsNetwork`, `FullInfillBoolean`, `TetMesh` vertices, `QuadRemesher`, and `TpmsSmallRef` LOD, alongside `Invariance.Permuted` and repeated runs.
