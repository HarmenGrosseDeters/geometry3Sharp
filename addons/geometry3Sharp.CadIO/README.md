# geometry3Sharp.CadIO

Clean-room ASCII/Binary DXF 2D/3D reader, AutoCAD R12 (`AC1009`) DXF writer, and IFC2x3/IFC4 polygonal and surface-model reader for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp). Zero third-party runtime dependencies beyond `geometry3Sharp.Robust`, and `IsAotCompatible` on `net10.0+`.

All public types live in namespace `g3` with `Dxf*` and `Ifc*` prefixes so they compose cleanly with `DMesh3`, `PolyLine2d`, `PolyLine3d`, and `GeneralPolygon2d`.

## Features

### DXF (`DxfDocument`, `DxfReader`, `DxfWriter`, `DxfGeometryConverter`)

- **Formats:** ASCII DXF (all group-code versions) and Binary DXF (`AutoCAD Binary DXF\r\n\x1a\0`, pre-R13 1-byte group codes with `0xFF` escape and R13–R2000 2-byte little-endian group codes) via `Read(Stream)` / `ReadFile`. `ReadString` accepts ASCII DXF only and returns `DxfStatus.BinaryDxfUnsupported` for binary headers; binary DXF files declaring `$ACADVER >= AC1021` (R2007+) also return `DxfStatus.BinaryDxfUnsupported`.
- **Entities:** `LINE`, `LWPOLYLINE` (with bulge arcs, widths, elevation, closed flag), `POLYLINE` (2D/3D with `VERTEX` / `SEQEND`; polyface and polygon mesh polylines are skipped with explicit warnings), `ARC`, `CIRCLE`, `ELLIPSE`, rational `SPLINE` (Cox–de Boor evaluation; scheduled to unify onto core `NURBSCurve3` once #4271 merges), `3DFACE`, `SOLID`, and `INSERT` / `BLOCK` (with scale, rotation, base point, array rows/columns, arbitrary extrusion via the DXF Arbitrary Axis Algorithm).
- **Safety & limits:** `DxfReadOptions` enforces `MaxEntities` (default 1,000,000), `MaxFileBytes` (default 256 MiB), `MaxVerticesPerEntity`, `MaxBlocks`, `MaxLayers`, `MaxWarnings`, and `RejectNonFinite` (default `true`, checking both ASCII tokens and binary IEEE-754 doubles); individual binary DXF strings are capped at 1 MiB and `MaxBlockNestingDepth` (default 32) is enforced during `DxfGeometryConverter.Convert`. Supports `CancellationToken` and leave-open `Stream` overloads. Every skipped entity type is counted and named in `DxfReadResult.Warnings` (capped at 256 distinct keys, rolling overflow into `<other>`).
- **R12 writer:** deterministic invariant-culture ASCII AutoCAD R12 (`AC1009`) DXF (`HEADER`, `TABLES` with `LTYPE`/`LAYER`/`STYLE`, `BLOCKS`, `ENTITIES`, `EOF`) with `\n` line endings, omitting handles (`5`) and post-R12 `$INSUNITS` (with a warning if non-zero). `LWPOLYLINE` lowers losslessly to R12 `POLYLINE`/`VERTEX`/`SEQEND` (preserving elevation, widths, bulges, and closed flag). Referenced entity and block layers/linetypes are auto-declared in `TABLES`. Post-R12 `ELLIPSE` and `SPLINE` entities convert to 3D `POLYLINE` curves, and `WriteMesh` converts `DMesh3` triangles to `3DFACE`s; each conversion records a warning in `DxfWriteResult.Warnings` naming the entity type.
- **Conversion:** expands `INSERT`/`BLOCK` hierarchies (detecting cyclic references and exponential DAG blow-up), tessellates bulge arcs / `ARC` / `CIRCLE` / `ELLIPSE` / rational `SPLINE`, converts closed 2D loops to `List<GeneralPolygon2d>` using exact `Orient2d` winding nesting, and welds `3DFACE`/`SOLID` triangles into `DMesh3` with optional `OriginOffset` / `AutoOriginOffset` for UTM-scale coordinates.

### IFC2x3 / IFC4 Polygonal & Surface-Model Subset (`IfcPolygonalReader`, `IfcModel`, `IfcMapConversion`)

- **STEP-SPF (ISO 10303-21) streaming parser:** handles multi-line `/* ... */` comments, escaped `''` strings, nested tuples, `#id` references, `$` null, `*` derived, and typed measures (e.g. `IFCLENGTHMEASURE(1.5)`), with `MaxFileBytes`, `MaxEntities`, `MaxNestingDepth`, `MaxVerticesPerMesh`, `MaxIndicesPerFaceSet`, `MaxWarnings`, `RejectNonFinite`, `CancellationToken`, and leave-open `Stream` overloads.
- **Supported geometry:** `IFCCARTESIANPOINTLIST3D`, `IFCCARTESIANPOINT`, `IFCDIRECTION`, `IFCAXIS2PLACEMENT3D`/`2D`, chained `IFCLOCALPLACEMENT` (cycle/depth guards), `IFCTRIANGULATEDFACESET` (optional `Normals`/`PnIndex`), `IFCPOLYGONALFACESET`, `IFCINDEXEDPOLYGONALFACE` / `WITHVOIDS`, and `IFCFACETEDBREP` (`IFCCLOSEDSHELL`).
- **Surface models, instancing & georeferencing:** `IFCSHELLBASEDSURFACEMODEL` (`IFCOPENSHELL` / `IFCCLOSEDSHELL`), `IFCFACEBASEDSURFACEMODEL` (`IFCOPENSHELL` / `IFCCLOSEDSHELL` / `IFCCONNECTEDFACESET`), `IFCMAPPEDITEM` / `IFCREPRESENTATIONMAP` (`IFCCARTESIANTRANSFORMATIONOPERATOR3D` / `3DNONUNIFORM`, cycle/depth guards, mirror winding flip), and `IFCMAPCONVERSION` (double-precision UTM transform + `OriginOffset`).
- **Explicit skipped-shape reporting:** every unsupported item referenced in an `IfcShapeRepresentation` (plus standalone unsupported geometric entities such as `IFCEXTRUDEDAREASOLID`, `IFCBOOLEANCLIPPINGRESULT`, `IFCREVOLVEDAREASOLID`, `IFCSWEPTDISKSOLID`, etc.) is counted and named in `IfcReadResult.Warnings` (capped at 256 distinct keys, rolling overflow into `<other>`), never silently dropped.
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

- Binary DXF R2007+ (`280`–`289` 8-bit change), `POLYLINE` polyface/polygon meshes, `HATCH`, `DIMENSION`, `ACIS` (`3DSOLID`), and parametric/swept IFC geometry (`IfcExtrudedAreaSolid`, `IfcBooleanClippingResult`, `IfcRevolvedAreaSolid`, NURBS surfaces) are out of scope and reported via warnings.
- Implemented strictly clean-room from published Autodesk DXF Reference documentation (ASCII and Binary) and ISO 10303-21 / buildingSMART IFC2x3 & IFC4 schema specifications. No GPL or LGPL code (including IfcOpenShell) was consulted or used.

## License

Boost Software License 1.0 (see `LICENSE`).
