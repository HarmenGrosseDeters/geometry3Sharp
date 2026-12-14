# Showcase B: Lightweight Bracket Design Note

## Goal
Build an end-to-end procedural mechanical design pipeline demonstrating exact parametric CSG (`ExactMesh`), feature-preserving shell generation (`MeshMiteredOffset`), cellular Gyroid infill (`TpmsLattice`), volume meshing (`MeshTetrahedralization`, `TetMeshMarkers`, `TetMeshWriter`), crease-preserving quad-dominant remeshing (`QuadRemesher`, `DPolyMesh`, `PolyMeshIO`), and deviation-certified LOD decimation (`Reducer` verified with `MeshHausdorffDistance` and `MeshEnvelope`).

## Pipeline Architecture

```
Parametric L-Bracket + Gusset + Bores ──► Shared ExactMesh DAG ──► SolidBracket (NotCleanReason == "")
                                                                            │
    ┌──────────────────────────────┬────────────────────────────────────────┴──────────────────────────┐
    ▼                              ▼                                                                   ▼
MeshMiteredOffset (3 mm)    MeshTetrahedralization                                             QuadRemesher (PreserveCreases)
    + TpmsLattice (Gyroid)         + TetMeshMarkers + Msh41                                            + PolyMeshIO OBJ / PLY
    │
    ▼
ExactMesh Shell + Infill ──► LightweightBracket ──► Reducer (MaxDeviation = 0.20, TwoSided) ──► Certified LOD (Hausdorff + MeshEnvelope)
```

## Coordinate Frame & Engineering Choices
- **Units & Bounds:** Millimetre mechanical coordinates anchored near `(0, 0, 0)` spanning `[0, 60] x [0, 40] x [0, 50]` mm with `12` mm flanges, triangular stiffening gusset, and cylindrical mounting/relief bores (`CappedCylinderGenerator` rotated cleanly onto Z and X axes).
- **Cellular Void Subtraction:** Subtracting `(InsetCore \ TpmsNetwork)` from `SolidBracket` inside a single symbolic `ExactMesh` DAG carves internal Gyroid pockets (`TpmsStyle.SkeletalLow`) inside the `3` mm mitered outer skin while avoiding coplanar shell-to-core overlaps.
- **Envelope Verification (`MeshEnvelope`):** `MeshEnvelope` constructs triangular prisms with `0.8 * eps` normal clearance and `0.554 * eps` lateral edge clearance (`ENVELOPE.md`), so setting `envelopeEps >= 2.2 * MaxDeviation` guarantees `100%` `ContainsTriangle(a, b, c)` containment for a `MaxDeviationTwoSided` `Reducer` pass whose `MeshHausdorffDistance.UpperBound <= MaxDeviation`.

## Acceptance Checks & Invariance
1. **Clean surfaces & volume meshes:** `SolidBracket`, `InsetCore`, `TpmsNetwork`, `LightweightBracket`, and reduced `LodBracket` all pass `IsClosed() == true` and `MeshRobustRepair.NotCleanReason(mesh) == ""`; `MeshTetrahedralization` achieves `TetStatus.Success`, `0` inverted tets, and positive `MinDihedral >= 10` deg.
2. **Quad & interchange fidelity:** `QuadRemesher` reports `QuadRemeshStatus.Success`, preserves sharp features with high quad share, and round-trips losslessly through `PolyMeshIO` ASCII OBJ and binary PLY.
3. **Certified simplification:** Reduced LOD achieves positive triangle reduction with `MeshHausdorffDistance <= 0.20` and `100%` triangle containment inside `MeshEnvelope(LightweightBracket, 0.45)`.
4. **Invariance & Determinism:** Full pipeline invariance verified over `Similarity.All()`, `Pow2Small` / `Pow2Large` bit/geometric identity, random permutation (`Invariance.Permuted`), and repeated-call determinism.
