# Showcase B: Lightweight Bracket Design Note

## Goal
Build an end-to-end procedural mechanical design pipeline demonstrating exact parametric CSG (`ExactMesh`), feature-preserving shell generation (`MeshMiteredOffset`), cellular Gyroid infill (`TpmsLattice`), volume meshing (`MeshTetrahedralization`, `TetMeshMarkers`, `TetMeshWriter`), crease-preserving quad-dominant remeshing (`QuadRemesher`, `DPolyMesh`, `PolyMeshIO`), and deviation-certified LOD decimation (`Reducer` verified with `MeshHausdorffDistance` and `MeshEnvelope`).

## Pipeline Architecture

```
Parametric L-Bracket + Gusset + Bores ──► Shared ExactMesh DAG ──► SolidBracket (NotCleanReason == "")
                                                                            │
    ┌──────────────────────────────┬────────────────────────────────────────┴──────────────────────────┐
    ▼                              ▼                                                                   ▼
MeshMiteredOffset (3.25 mm) MeshTetrahedralization                                             QuadRemesher (PreserveCreases)
    + TpmsLattice (Gyroid)   (RelAlpha=40, RelOffset=600, Crease=30) + Msh41                            + PolyMeshIO OBJ / PLY
    │
    ▼
ExactMesh Shell + Infill ──► LightweightBracket ──► Reducer (MaxDeviation = 0.18, TwoSided) ──► Certified LOD (Hausdorff <= 0.20 + MeshEnvelope(0.45))
```

## Coordinate Frame & Engineering Choices
- **Units & Bounds:** Millimetre mechanical coordinates anchored near `(0, 0, 0)` spanning `[0, 60] x [0, 40] x [0, 50]` mm with `12` mm flanges, triangular stiffening gusset, and cylindrical mounting/relief bores built from `Math.Sqrt`-only `24`-gon prisms directly in exact axis frames (avoiding `libm` trig drift across platforms).
- **Cellular Void Subtraction:** Subtracting `(InsetCore \ TpmsNetwork)` from `SolidBracket` inside a single symbolic `ExactMesh` DAG carves internal Gyroid pockets (`TpmsStyle.SkeletalLow`) inside the `3.25` mm mitered outer skin while avoiding coplanar shell-to-core overlaps and keeping a solid collar around every bore.
- **Volumetric Alpha-Wrap TetMesh:** `MeshTetrahedralization` with `RelativeAlpha = 40`, `RelativeOffset = 600`, and `CreaseAngleDegrees = 30` meshes the crease-recovered alpha wrap (not an input-exact CDT), preserving sharp edges and leaving all mounting and relief bores cleanly open with `MinDihedral >= 10` deg and `0` inverted elements.
- **Quad-Dominant Remeshing Pre-Split:** Before running `QuadRemesher` (`TargetEdgeLength = 4.0 * scale`, `PreserveCreases`), a split/flip-only `Remesher` pass (`EnableSplits = true`, `EnableFlips = true`, `EnableCollapses = false`, `EnableSmoothing = false`, `MaxEdgeLength = 6.0 * scale`, `PreserveBoundaryAndFeatures(..., 10.0)`) subdivides long flat CSG triangles without moving vertices off exact planes or creases.
- **Envelope & Hausdorff Verification:** `MeshEnvelope` constructs triangular prisms with `0.8 * eps` normal and `0.554 * eps` lateral edge clearance (`ENVELOPE.md`), so setting `envelopeEps = 0.45 * scale >= 2.25 * maxDevBound` covers a `0.20 * scale` deviation bound; note `MeshEnvelope.MaxExactPieces` (`100000`) is conservative on extreme complexity (`0` outside triangles is a sound containment certificate). `MeshHausdorffDistance` runs with default `CertifiedUpper = false` converged to `Tolerance = 0.01 * scale` alongside the exact-predicate `MeshEnvelope` check.

## Acceptance Checks & Invariance
1. **Clean surfaces & volume meshes:** `SolidBracket`, `InsetCore`, `TpmsNetwork`, `LightweightBracket`, and reduced `LodMesh` all pass `IsClosed() == true` and `MeshRobustRepair.NotCleanReason(mesh) == ""`; `MeshTetrahedralization` achieves `TetStatus.Success`, `0` inverted tets, and `MinDihedral >= 10` deg.
2. **Quad & interchange fidelity:** `QuadRemesher` reports `QuadRemeshStatus.Success`, preserves sharp features with high quad share, and round-trips through `PolyMeshIO` ASCII OBJ and double-precision binary PLY with exact topology (`VertexCount`, `FaceCount`, and all per-face vertex indices) and zero vertex drift (`0.0`).
3. **Certified simplification:** Reduced LOD achieves `>= 30%` triangle reduction with `MeshHausdorffDistance <= 0.20` and `0` triangles outside `MeshEnvelope(LightweightBracket, 0.45)` (checks geometric deviation and containment at this single tolerance only, not structural or manufacturing certification of the part).
4. **Invariance & Determinism:** All `8` frames of `Similarity.All()` are tested across CSG, `MeshExtrudeMesh`, `MeshMiteredOffset`, `TpmsLattice`, `ExactMesh` infill boolean, `MeshTetrahedralization`, `QuadRemesher`, and `Reducer`/`MeshEnvelope` LOD; exact `Pow2` geometric/bit identity is checked on CSG, `MeshExtrudeMesh`, `InsetCore`, `TpmsNetwork`, `FullInfillBoolean`, `TetMesh` vertices, `QuadRemesher` (`Translation == 0`), and `TpmsSmallRef` LOD, alongside `Invariance.Permuted` and repeated-run determinism.
