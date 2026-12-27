# geometry3Sharp.CadIO

Clean-room ASCII DXF 2D/3D reader/writer and IFC4 polygonal subset reader for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp). Zero third-party runtime dependencies beyond `geometry3Sharp.Robust`, and `IsAotCompatible` on `net10.0+`.

All public types live in namespace `g3` with `Dxf*` and `Ifc*` prefixes so they compose cleanly with `DMesh3`, `PolyLine2d`, `PolyLine3d`, and `GeneralPolygon2d`.

## Features

### ASCII DXF (`DxfDocument`, `DxfReader`, `DxfWriter`, `DxfGeometryConverter`)

- **Entities:** `LINE`, `LWPOLYLINE` (with bulge arcs, widths, elevation, closed flag), `POLYLINE` (2D/3D with `VERTEX` / `SEQEND`), `ARC`, `CIRCLE`, `ELLIPSE`, rational `SPLINE` (Cox–de Boor evaluation), `3DFACE`, `SOLID`, and `INSERT` / `BLOCK` (with scale, rotation, base point, array rows/columns, arbitrary extrusion via the DXF Arbitrary Axis Algorithm).
- **Safety & limits:** `DxfReadOptions` enforces `MaxEntities` (default 1,000,000), `MaxFileBytes` (default 256 MiB), `MaxVerticesPerEntity`, `MaxBlocks`, `MaxLayers`, and `RejectNonFinite` (default `true`); `MaxBlockNestingDepth` (default 32) is stored as a hint and enforced during `DxfGeometryConverter.Convert` via `DxfConvertOptions.MaxBlockNestingDepth`. Supports `CancellationToken` and leave-open `Stream` overloads. Binary DXF headers return `DxfStatus.BinaryDxfUnsupported`.
- **Writer:** deterministic invariant-culture ASCII DXF (`HEADER`, `TABLES`/`LAYER`, `BLOCKS`, `ENTITIES`, `EOF`) with `\n` line endings, plus convenience exporters `WritePolygons`, `WritePolyLines`, and `WriteMesh` (`3DFACE`s with optional `originOffset`).
- **Conversion:** expands `INSERT`/`BLOCK` hierarchies (detecting cyclic references and exponential DAG blow-up), tessellates bulge arcs / `ARC` / `CIRCLE` / `ELLIPSE` / rational `SPLINE`, converts closed 2D loops to `List<GeneralPolygon2d>` using exact `Orient2d` winding nesting, and welds `3DFACE`/`SOLID` triangles into `DMesh3` with optional `OriginOffset` / `AutoOriginOffset` for UTM-scale coordinates.

### IFC4 Polygonal Subset (`IfcPolygonalReader`, `IfcModel`, `IfcMapConversion`)

- **STEP-SPF (ISO 10303-21) streaming parser:** handles multi-line `/* ... */` comments, escaped `''` strings, nested tuples, `#id` references, `$` null, `*` derived, and typed measures (e.g. `IFCLENGTHMEASURE(1.5)`), with `MaxFileBytes`, `MaxEntities`, `MaxNestingDepth`, `MaxVerticesPerMesh`, `MaxIndicesPerFaceSet`, `RejectNonFinite`, `CancellationToken`, and leave-open `Stream` overloads.
- **Supported geometry:** `IFCCARTESIANPOINTLIST3D`, `IFCCARTESIANPOINT`, `IFCDIRECTION`, `IFCAXIS2PLACEMENT3D`, chained `IFCLOCALPLACEMENT` (with cycle and depth guards), `IFCTRIANGULATEDFACESET` (1-based `CoordIndex` with optional `PnIndex`), `IFCPOLYGONALFACESET` / `IFCINDEXEDPOLYGONALFACE` / `IFCINDEXEDPOLYGONALFACEWITHVOIDS`, `IFCFACETEDBREP` / `IFCCLOSEDSHELL` / `IFCFACE` / `IFCFACEOUTERBOUND` / `IFCFACEBOUND` / `IFCPOLYLOOP` (with `Orientation` flag), and `IFCMAPCONVERSION` (double-precision UTM transform + `OriginOffset`).
- **Planar face triangulation:** faces with more than 3 vertices or inner voids are projected into an orthonormal Newell frame and triangulated with core `ConstrainedDelaunayMesh2` (exact predicates). Malformed or non-triangulable individual faces are skipped without leaving orphan vertices and recorded in `IfcReadResult.Warnings`, while `Status` stays `IfcStatus.Ok`.

## Quick Example

```csharp
using g3;

DxfReadResult dxf = DxfReader.ReadFile("site.dxf");
if (dxf.Ok && dxf.Document != null) {
    DxfConvertResult converted = DxfGeometryConverter.Convert(
        dxf.Document,
        new DxfConvertOptions { AutoOriginOffset = true, ChordTolerance = 0.05 });
    // converted.Polygons, converted.PolyLines2d, converted.PolyLines3d, converted.Mesh
}

IfcReadResult ifc = IfcPolygonalReader.ReadFile("building.ifc");
if (ifc.Ok && ifc.Model != null) {
    foreach (IfcMeshElement elem in ifc.Model.Elements) {
        // elem.EntityId, elem.IfcType, elem.Name, elem.Mesh
    }
    IfcMapConversion? map = ifc.Model.MapConversion;
}
```

## Non-Goals & Scope

- Binary DXF (`AutoCAD Binary DXF`), `HATCH`, `DIMENSION`, `ACIS` (`3DSOLID`), and parametric/swept IFC geometry (`IfcExtrudedAreaSolid`, `IfcBooleanClippingResult`, NURBS surfaces) are out of scope.
- Implemented strictly clean-room from published Autodesk DXF ASCII group-code documentation and ISO 10303-21 / buildingSMART IFC4 schema specifications. No GPL or LGPL code was consulted or used.

## License

Boost Software License 1.0 (see `LICENSE`).
