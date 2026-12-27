// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>Outcome status of reading an ISO 10303-21 / IFC4 polygonal subset file.</summary>
    public enum IfcStatus
    {
        /// <summary>The IFC file was parsed and converted without error.</summary>
        Ok = 0,
        /// <summary>The file or stream could not be opened or read.</summary>
        IoError,
        /// <summary>The input is not valid ISO 10303-21 STEP-SPF syntax.</summary>
        InvalidFormat,
        /// <summary>A coordinate or numeric field was non-finite (<c>NaN</c>, <c>Infinity</c>, or overflow).</summary>
        NonFiniteValue,
        /// <summary>A 1-based face or <c>PnIndex</c> reference was outside the valid range.</summary>
        InvalidIndex,
        /// <summary>An <c>IfcLocalPlacement</c> chain referenced an ancestor cyclically.</summary>
        CyclicPlacement,
        /// <summary>A STEP tuple or <c>IfcLocalPlacement</c> chain exceeded <see cref="IfcReadOptions.MaxNestingDepth"/>.</summary>
        NestingDepthExceeded,
        /// <summary>A configured resource cap (<see cref="IfcReadOptions"/>) was exceeded.</summary>
        LimitExceeded,
        /// <summary>The operation was cancelled.</summary>
        Cancelled
    }

    /// <summary>Resource limits and transform options for <see cref="IfcPolygonalReader"/>.</summary>
    public sealed class IfcReadOptions
    {
        /// <summary>Maximum total STEP entity instances parsed. Default is 2,000,000.</summary>
        public int MaxEntities { get; set; } = 2_000_000;

        /// <summary>Maximum input size in bytes. Default is 256 MiB.</summary>
        public long MaxFileBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary>Maximum nesting depth for STEP tuples and <c>IfcLocalPlacement</c> chains. Default is 64.</summary>
        public int MaxNestingDepth { get; set; } = 64;

        /// <summary>Maximum vertices allowed per mesh/point list. Default is 2,000,000.</summary>
        public int MaxVerticesPerMesh { get; set; } = 2_000_000;

        /// <summary>Maximum face indices allowed per face set. Default is 10,000,000.</summary>
        public int MaxIndicesPerFaceSet { get; set; } = 10_000_000;

        /// <summary>Maximum warnings retained in <see cref="IfcReadResult.Warnings"/>. Default is 1,000.</summary>
        public int MaxWarnings { get; set; } = 1_000;

        /// <summary>When true (default), reject <c>NaN</c>, <c>Infinity</c>, and overflowing numeric values.</summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary>
        /// When true and an <see cref="IfcMapConversion"/> is present, transforms element meshes into map coordinates
        /// minus <see cref="OriginOffset"/> in double precision. Default is false (keeps engineering/local coordinates
        /// while exposing <see cref="IfcModel.MapConversion"/>).
        /// </summary>
        public bool ApplyMapConversion { get; set; }

        /// <summary>World offset subtracted in double precision from output mesh vertices (<c>local = pos - OriginOffset</c>).</summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;
    }

    /// <summary>
    /// Parsed IFC4 <c>IfcMapConversion</c> defining the double-precision Helmert/similarity transform
    /// between the local engineering coordinate system and the target projected CRS (e.g. UTM).
    /// </summary>
    public sealed class IfcMapConversion
    {
        /// <summary>Target projected CRS name when linked to <c>IfcProjectedCRS</c> (e.g. <c>EPSG:25832</c>).</summary>
        public string? TargetCrsName { get; }

        /// <summary>Map easting origin offset (<c>Eastings</c>).</summary>
        public double Eastings { get; }

        /// <summary>Map northing origin offset (<c>Northings</c>).</summary>
        public double Northings { get; }

        /// <summary>Orthogonal height offset (<c>OrthogonalHeight</c>).</summary>
        public double OrthogonalHeight { get; }

        /// <summary>Raw abscissa of the local X axis direction in the map plane (normalized internally).</summary>
        public double XAxisAbscissa { get; }

        /// <summary>Raw ordinate of the local X axis direction in the map plane (normalized internally).</summary>
        public double XAxisOrdinate { get; }

        /// <summary>Uniform scale factor between local engineering units and map units (default 1.0).</summary>
        public double Scale { get; }

        /// <summary>Map origin vector <c>(Eastings, Northings, OrthogonalHeight)</c>.</summary>
        public Vector3d OriginOffset => new Vector3d(Eastings, Northings, OrthogonalHeight);

        private readonly double cosTheta;
        private readonly double sinTheta;

        /// <summary>Creates an <see cref="IfcMapConversion"/> record.</summary>
        public IfcMapConversion(
            string? targetCrsName,
            double eastings,
            double northings,
            double orthogonalHeight,
            double xAxisAbscissa,
            double xAxisOrdinate,
            double scale)
        {
            if (!(scale > 0.0) || !CadInternalMath.IsFinite(scale))
                throw new ArgumentOutOfRangeException(nameof(scale), "Scale must be finite and greater than zero.");

            TargetCrsName = targetCrsName;
            Eastings = eastings;
            Northings = northings;
            OrthogonalHeight = orthogonalHeight;
            XAxisAbscissa = xAxisAbscissa;
            XAxisOrdinate = xAxisOrdinate;
            Scale = scale;

            Vector3d unit = CadInternalMath.ScaleAndNormalize(new Vector3d(xAxisAbscissa, xAxisOrdinate, 0.0));
            if (unit.x == 0.0 && unit.y == 0.0) {
                cosTheta = 1.0;
                sinTheta = 0.0;
            } else {
                cosTheta = unit.x;
                sinTheta = unit.y;
            }
        }

        /// <summary>Transforms a point from local engineering coordinates into target map coordinates.</summary>
        public Vector3d ToMap(Vector3d localPoint)
        {
            double e = Eastings + Scale * (cosTheta * localPoint.x - sinTheta * localPoint.y);
            double n = Northings + Scale * (sinTheta * localPoint.x + cosTheta * localPoint.y);
            double h = OrthogonalHeight + Scale * localPoint.z;
            return new Vector3d(e, n, h);
        }

        /// <summary>Transforms a point from local engineering coordinates into map coordinates shifted by <paramref name="originOffset"/>.</summary>
        public Vector3d ToMapRelative(Vector3d localPoint, Vector3d originOffset)
        {
            double e = (Eastings - originOffset.x) + Scale * (cosTheta * localPoint.x - sinTheta * localPoint.y);
            double n = (Northings - originOffset.y) + Scale * (sinTheta * localPoint.x + cosTheta * localPoint.y);
            double h = (OrthogonalHeight - originOffset.z) + Scale * localPoint.z;
            return new Vector3d(e, n, h);
        }

        /// <summary>Transforms a point from target map coordinates back into local engineering coordinates.</summary>
        public Vector3d ToLocal(Vector3d mapPoint)
        {
            double ex = (mapPoint.x - Eastings) / Scale;
            double ey = (mapPoint.y - Northings) / Scale;
            double ez = (mapPoint.z - OrthogonalHeight) / Scale;
            double x = cosTheta * ex + sinTheta * ey;
            double y = -sinTheta * ex + cosTheta * ey;
            return new Vector3d(x, y, ez);
        }
    }

    /// <summary>Single mesh element extracted from an IFC4 polygonal representation item.</summary>
    public sealed class IfcMeshElement
    {
        /// <summary>STEP entity ID of the owning <c>IfcProduct</c> (or the representation item itself when standalone).</summary>
        public int EntityId { get; }

        /// <summary>STEP entity ID of the geometry representation item.</summary>
        public int GeometryEntityId { get; }

        /// <summary>IFC entity type name of the owning element (e.g. <c>IFCWALL</c> or <c>IFCTRIANGULATEDFACESET</c>).</summary>
        public string IfcType { get; }

        /// <summary>Element name when provided on the owning <c>IfcProduct</c>; otherwise empty string.</summary>
        public string Name { get; }

        /// <summary>Extracted double-precision triangle mesh with bit-exact shared-vertex welding.</summary>
        public DMesh3 Mesh { get; }

        /// <summary>Creates a new <see cref="IfcMeshElement"/>.</summary>
        public IfcMeshElement(int entityId, int geometryEntityId, string ifcType, string name, DMesh3 mesh)
        {
            EntityId = entityId;
            GeometryEntityId = geometryEntityId;
            IfcType = ifcType ?? string.Empty;
            Name = name ?? string.Empty;
            Mesh = mesh ?? throw new ArgumentNullException(nameof(mesh));
        }
    }

    /// <summary>Parsed IFC4 polygonal model returned by <see cref="IfcPolygonalReader"/>.</summary>
    public sealed class IfcModel
    {
        /// <summary>Schema names declared in <c>HEADER / FILE_SCHEMA</c> (e.g. <c>IFC4</c>).</summary>
        public IReadOnlyList<string> Schemas { get; }

        /// <summary>Extracted mesh elements.</summary>
        public IReadOnlyList<IfcMeshElement> Elements { get; }

        /// <summary>Optional <c>IfcMapConversion</c> georeferencing transform, if present in the file.</summary>
        public IfcMapConversion? MapConversion { get; }

        /// <summary>Creates a new <see cref="IfcModel"/>.</summary>
        public IfcModel(List<string> schemas, List<IfcMeshElement> elements, IfcMapConversion? mapConversion)
        {
            Schemas = schemas;
            Elements = elements;
            MapConversion = mapConversion;
        }
    }

    /// <summary>Structured result returned by <see cref="IfcPolygonalReader"/>.</summary>
    public sealed class IfcReadResult
    {
        /// <summary>Outcome status code.</summary>
        public IfcStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="IfcStatus.Ok"/>.</summary>
        public bool Ok => Status == IfcStatus.Ok;

        /// <summary>Parsed model when <see cref="Ok"/> is true; otherwise null.</summary>
        public IfcModel? Model { get; }

        /// <summary>Non-fatal diagnostic warnings collected during reading.</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>Error description when <see cref="Ok"/> is false; otherwise null.</summary>
        public string? Error { get; }

        internal IfcReadResult(IfcStatus status, IfcModel? model, List<string> warnings, string? error)
        {
            Status = status;
            Model = model;
            Warnings = warnings;
            Error = error;
        }

        internal static IfcReadResult Fail(IfcStatus status, string error, List<string>? warnings = null)
        {
            return new IfcReadResult(status, null, warnings ?? new List<string>(), error);
        }
    }
}
