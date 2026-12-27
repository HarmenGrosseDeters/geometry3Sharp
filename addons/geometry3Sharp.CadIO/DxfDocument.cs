// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Subset of DXF HEADER section variables read and written by <see cref="DxfReader"/> and <see cref="DxfWriter"/>.
    /// </summary>
    public sealed class DxfHeader
    {
        /// <summary>AutoCAD DXF version string (<c>$ACADVER</c>), e.g. <c>AC1009</c> (R12, emitted by <see cref="DxfWriter"/>).</summary>
        public string AcadVersion { get; set; } = "AC1009";

        /// <summary>Default drawing units (<c>$INSUNITS</c>); 0 = unitless, 4 = mm, 6 = m.</summary>
        public int InsUnits { get; set; }

        /// <summary>Optional drawing minimum extents (<c>$EXTMIN</c>).</summary>
        public Vector3d? ExtMin { get; set; }

        /// <summary>Optional drawing maximum extents (<c>$EXTMAX</c>).</summary>
        public Vector3d? ExtMax { get; set; }
    }

    /// <summary>
    /// DXF layer table entry (<c>TABLES / LAYER</c>).
    /// </summary>
    public sealed class DxfLayer
    {
        /// <summary>Layer name (case-insensitive in DXF).</summary>
        public string Name { get; set; }

        /// <summary>AutoCAD Color Index (ACI). Default is 7 (white/black).</summary>
        public int ColorIndex { get; set; } = 7;

        /// <summary>Layer linetype name. Default is <c>CONTINUOUS</c>.</summary>
        public string LineType { get; set; } = "CONTINUOUS";

        /// <summary>True when the layer is turned off (encoded as negative color index in DXF).</summary>
        public bool IsOff { get; set; }

        /// <summary>True when bit 0 (1) of layer flag group code 70 is set.</summary>
        public bool IsFrozen { get; set; }

        /// <summary>True when bit 2 (4) of layer flag group code 70 is set.</summary>
        public bool IsLocked { get; set; }

        /// <summary>Creates a layer with the given name.</summary>
        public DxfLayer(string name)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
        }
    }

    /// <summary>
    /// DXF block definition (<c>BLOCKS / BLOCK ... ENDBLK</c>).
    /// </summary>
    public sealed class DxfBlock
    {
        /// <summary>Block name.</summary>
        public string Name { get; set; }

        /// <summary>Block base point in block coordinates (group codes 10/20/30).</summary>
        public Vector3d BasePoint { get; set; } = Vector3d.Zero;

        /// <summary>Entities contained in the block definition.</summary>
        public List<DxfEntity> Entities { get; } = new List<DxfEntity>();

        /// <summary>Creates a block definition with the given name.</summary>
        public DxfBlock(string name)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
        }
    }

    /// <summary>
    /// In-memory DXF document model containing header variables, layers, blocks, and model-space entities.
    /// </summary>
    public sealed class DxfDocument
    {
        /// <summary>HEADER section variables.</summary>
        public DxfHeader Header { get; } = new DxfHeader();

        /// <summary>Layer definitions from <c>TABLES / LAYER</c>.</summary>
        public List<DxfLayer> Layers { get; } = new List<DxfLayer>();

        /// <summary>Block definitions keyed case-insensitively by block name.</summary>
        public Dictionary<string, DxfBlock> Blocks { get; } = new Dictionary<string, DxfBlock>(StringComparer.OrdinalIgnoreCase);

        /// <summary>Entities from the <c>ENTITIES</c> section.</summary>
        public List<DxfEntity> Entities { get; } = new List<DxfEntity>();
    }

    /// <summary>
    /// Base class for supported DXF entities.
    /// </summary>
    public abstract class DxfEntity
    {
        /// <summary>Layer name (group code 8). Default is <c>0</c>.</summary>
        public string Layer { get; set; } = "0";

        /// <summary>Optional ACI color index (group code 62); null indicates ByLayer.</summary>
        public int? ColorIndex { get; set; }

        /// <summary>Optional linetype name (group code 6).</summary>
        public string? LineType { get; set; }

        /// <summary>Optional entity handle string (group code 5).</summary>
        public string? Handle { get; set; }

        /// <summary>Extrusion direction vector (group codes 210/220/230). Default is (0, 0, 1).</summary>
        public Vector3d Extrusion { get; set; } = Vector3d.AxisZ;

        /// <summary>DXF entity type name (e.g. <c>LINE</c>, <c>LWPOLYLINE</c>).</summary>
        public abstract string EntityType { get; }
    }

    /// <summary>DXF <c>LINE</c> entity (group codes 10/20/30 and 11/21/31, in WCS).</summary>
    public sealed class DxfLine : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "LINE";

        /// <summary>Start point in WCS.</summary>
        public Vector3d Start { get; set; }

        /// <summary>End point in WCS.</summary>
        public Vector3d End { get; set; }

        /// <summary>Creates an empty line entity.</summary>
        public DxfLine() { }

        /// <summary>Creates a line entity from <paramref name="start"/> to <paramref name="end"/>.</summary>
        public DxfLine(Vector3d start, Vector3d end, string layer = "0")
        {
            Start = start;
            End = end;
            Layer = layer;
        }
    }

    /// <summary>Vertex entry in a <see cref="DxfLwPolyline"/> (2D OCS coordinates plus optional bulge and widths).</summary>
    public struct DxfLwPolylineVertex
    {
        /// <summary>Vertex position in OCS XY (group codes 10/20).</summary>
        public Vector2d Position;

        /// <summary>Bulge = tan(includedAngle / 4) for the segment starting at this vertex (group code 42). 0 = straight.</summary>
        public double Bulge;

        /// <summary>Optional starting width (group code 40).</summary>
        public double StartWidth;

        /// <summary>Optional ending width (group code 41).</summary>
        public double EndWidth;

        /// <summary>Creates a lightweight polyline vertex.</summary>
        public DxfLwPolylineVertex(Vector2d position, double bulge = 0.0, double startWidth = 0.0, double endWidth = 0.0)
        {
            Position = position;
            Bulge = bulge;
            StartWidth = startWidth;
            EndWidth = endWidth;
        }
    }

    /// <summary>DXF <c>LWPOLYLINE</c> entity (2D polyline in OCS with optional bulge arcs and closed flag).</summary>
    public sealed class DxfLwPolyline : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "LWPOLYLINE";

        /// <summary>Ordered polyline vertices.</summary>
        public List<DxfLwPolylineVertex> Vertices { get; } = new List<DxfLwPolylineVertex>();

        /// <summary>True when bit 0 (1) of polyline flag group code 70 is set.</summary>
        public bool IsClosed { get; set; }

        /// <summary>Constant OCS Z elevation (group code 38).</summary>
        public double Elevation { get; set; }
    }

    /// <summary>DXF <c>POLYLINE</c> entity (2D OCS or 3D WCS sequence terminated by <c>SEQEND</c>).</summary>
    public sealed class DxfPolyline : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "POLYLINE";

        /// <summary>Ordered vertices (OCS XY with Elevation for 2D polylines; WCS XYZ for 3D polylines).</summary>
        public List<Vector3d> Vertices { get; } = new List<Vector3d>();

        /// <summary>Per-vertex bulge values (parallel to <see cref="Vertices"/> when populated).</summary>
        public List<double> Bulges { get; } = new List<double>();

        /// <summary>True when bit 0 (1) of group code 70 is set.</summary>
        public bool IsClosed { get; set; }

        /// <summary>True when bit 3 (8) of group code 70 is set (3D polyline in WCS).</summary>
        public bool Is3D { get; set; }

        /// <summary>Polyline elevation (OCS Z for 2D polylines).</summary>
        public double Elevation { get; set; }

        /// <summary>Raw group code 70 flags.</summary>
        public int Flags { get; set; }
    }

    /// <summary>DXF <c>ARC</c> entity (counterclockwise circular arc in OCS).</summary>
    public sealed class DxfArc : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "ARC";

        /// <summary>Arc center in OCS (group codes 10/20/30).</summary>
        public Vector3d Center { get; set; }

        /// <summary>Arc radius (group code 40).</summary>
        public double Radius { get; set; }

        /// <summary>Start angle in degrees (group code 50).</summary>
        public double StartAngleDeg { get; set; }

        /// <summary>End angle in degrees (group code 51).</summary>
        public double EndAngleDeg { get; set; }
    }

    /// <summary>DXF <c>CIRCLE</c> entity (full circle in OCS).</summary>
    public sealed class DxfCircle : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "CIRCLE";

        /// <summary>Circle center in OCS (group codes 10/20/30).</summary>
        public Vector3d Center { get; set; }

        /// <summary>Circle radius (group code 40).</summary>
        public double Radius { get; set; }
    }

    /// <summary>DXF <c>ELLIPSE</c> entity (in WCS with extrusion normal defining the plane).</summary>
    public sealed class DxfEllipse : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "ELLIPSE";

        /// <summary>Ellipse center in WCS (group codes 10/20/30).</summary>
        public Vector3d Center { get; set; }

        /// <summary>Endpoint of the major axis relative to <see cref="Center"/> in WCS (group codes 11/21/31).</summary>
        public Vector3d MajorAxisEndpoint { get; set; } = Vector3d.AxisX;

        /// <summary>Ratio of minor axis length to major axis length (group code 40).</summary>
        public double MinorToMajorRatio { get; set; } = 1.0;

        /// <summary>Start parameter in radians (group code 41). Default is 0.</summary>
        public double StartParameter { get; set; }

        /// <summary>End parameter in radians (group code 42). Default is 2π.</summary>
        public double EndParameter { get; set; } = MathUtil.TwoPI;
    }

    /// <summary>DXF <c>SPLINE</c> entity (B-spline / rational NURBS curve in WCS).</summary>
    public sealed class DxfSpline : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "SPLINE";

        /// <summary>Spline polynomial degree (group code 71).</summary>
        public int Degree { get; set; } = 3;

        /// <summary>Spline flags (group code 70): bit 0 closed, bit 1 periodic, bit 2 rational.</summary>
        public int Flags { get; set; }

        /// <summary>Knot vector values (group code 40).</summary>
        public List<double> Knots { get; } = new List<double>();

        /// <summary>Control points in WCS (group codes 10/20/30).</summary>
        public List<Vector3d> ControlPoints { get; } = new List<Vector3d>();

        /// <summary>Optional rational weights (group code 41), parallel to <see cref="ControlPoints"/>.</summary>
        public List<double> Weights { get; } = new List<double>();

        /// <summary>Optional fit points in WCS (group codes 11/21/31).</summary>
        public List<Vector3d> FitPoints { get; } = new List<Vector3d>();

        /// <summary>Knot tolerance (group code 42).</summary>
        public double KnotTolerance { get; set; } = 1e-7;

        /// <summary>Control-point tolerance (group code 43).</summary>
        public double ControlPointTolerance { get; set; } = 1e-7;

        /// <summary>Fit-point tolerance (group code 44).</summary>
        public double FitTolerance { get; set; } = 1e-10;

        /// <summary>True when bit 0 (1) of <see cref="Flags"/> is set.</summary>
        public bool IsClosed => (Flags & 1) != 0;

        /// <summary>True when bit 2 (4) of <see cref="Flags"/> is set.</summary>
        public bool IsRational => (Flags & 4) != 0;
    }

    /// <summary>DXF <c>3DFACE</c> entity (WCS triangle or quad; triangles repeat V3 = V2).</summary>
    public sealed class Dxf3DFace : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "3DFACE";

        /// <summary>First corner in WCS (group codes 10/20/30).</summary>
        public Vector3d V0 { get; set; }

        /// <summary>Second corner in WCS (group codes 11/21/31).</summary>
        public Vector3d V1 { get; set; }

        /// <summary>Third corner in WCS (group codes 12/22/32).</summary>
        public Vector3d V2 { get; set; }

        /// <summary>Fourth corner in WCS (group codes 13/23/33); equals <see cref="V2"/> for triangles.</summary>
        public Vector3d V3 { get; set; }

        /// <summary>True when <see cref="V3"/> differs from <see cref="V2"/> (quad face).</summary>
        public bool IsQuad { get; set; }

        /// <summary>Invisible edge bitmask (group code 70).</summary>
        public int InvisibleEdgeFlags { get; set; }
    }

    /// <summary>
    /// DXF <c>SOLID</c> entity (2D filled triangle or quad in OCS).
    /// Note DXF Z-order: corners 10, 11, 12, 13 form a quad in cyclic order (V0, V1, V3, V2).
    /// </summary>
    public sealed class DxfSolid : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "SOLID";

        /// <summary>First corner in OCS (group codes 10/20/30).</summary>
        public Vector3d V0 { get; set; }

        /// <summary>Second corner in OCS (group codes 11/21/31).</summary>
        public Vector3d V1 { get; set; }

        /// <summary>Third corner in OCS (group codes 12/22/32).</summary>
        public Vector3d V2 { get; set; }

        /// <summary>Fourth corner in OCS (group codes 13/23/33); equals <see cref="V2"/> for triangles.</summary>
        public Vector3d V3 { get; set; }

        /// <summary>True when <see cref="V3"/> differs from <see cref="V2"/> (quad solid).</summary>
        public bool IsQuad { get; set; }
    }

    /// <summary>DXF <c>INSERT</c> entity referencing a named <see cref="DxfBlock"/> with transform and optional array layout.</summary>
    public sealed class DxfInsert : DxfEntity
    {
        /// <inheritdoc/>
        public override string EntityType => "INSERT";

        /// <summary>Referenced block name (group code 2).</summary>
        public string BlockName { get; set; } = string.Empty;

        /// <summary>Insertion point in OCS (group codes 10/20/30).</summary>
        public Vector3d Position { get; set; }

        /// <summary>Scale factors (group codes 41/42/43). Default is (1, 1, 1).</summary>
        public Vector3d Scale { get; set; } = Vector3d.One;

        /// <summary>Rotation angle around OCS Z in degrees (group code 50).</summary>
        public double RotationDeg { get; set; }

        /// <summary>Array column count (group code 70). Default is 1.</summary>
        public int ColumnCount { get; set; } = 1;

        /// <summary>Array row count (group code 71). Default is 1.</summary>
        public int RowCount { get; set; } = 1;

        /// <summary>Array column spacing (group code 44).</summary>
        public double ColumnSpacing { get; set; }

        /// <summary>Array row spacing (group code 45).</summary>
        public double RowSpacing { get; set; }
    }
}
