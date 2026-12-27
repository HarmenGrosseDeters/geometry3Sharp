// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    /// <summary>Structured result returned by <see cref="DxfWriter"/>.</summary>
    public sealed class DxfWriteResult
    {
        /// <summary>Result status code.</summary>
        public DxfStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="DxfStatus.Ok"/>.</summary>
        public bool Ok => Status == DxfStatus.Ok;

        /// <summary>Non-fatal diagnostic warnings (for example, entities converted for R12 compatibility).</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>Error description when <see cref="Ok"/> is false; otherwise null.</summary>
        public string? Error { get; }

        internal DxfWriteResult(DxfStatus status, List<string>? warnings = null, string? error = null)
        {
            Status = status;
            Warnings = warnings ?? new List<string>();
            Error = error;
        }

        internal static DxfWriteResult Success(List<string>? warnings = null) => new DxfWriteResult(DxfStatus.Ok, warnings);
        internal static DxfWriteResult Fail(DxfStatus status, string error, List<string>? warnings = null) => new DxfWriteResult(status, warnings, error);
    }

    /// <summary>
    /// Deterministic, invariant-culture ASCII AutoCAD R12 (<c>AC1009</c>) DXF writer (<c>\n</c> line endings).
    /// Writes complete <c>HEADER</c>, <c>TABLES</c> (<c>LTYPE</c>, <c>LAYER</c>, <c>STYLE</c>), <c>BLOCKS</c>,
    /// <c>ENTITIES</c>, and <c>EOF</c> sections. Losslessly lowers <c>LWPOLYLINE</c> to R12
    /// <c>POLYLINE</c>/<c>VERTEX</c>/<c>SEQEND</c> (preserving elevation, widths, bulges, and closed flag),
    /// and converts post-R12 <c>ELLIPSE</c>/<c>SPLINE</c> entities to 3D <c>POLYLINE</c> curves with warnings.
    /// </summary>
    public static class DxfWriter
    {
        private const string R12Version = "AC1009";
        private static readonly UTF8Encoding Utf8NoBom = new UTF8Encoding(false);

        /// <summary>Writes <paramref name="document"/> to <paramref name="path"/>.</summary>
        public static DxfWriteResult WriteFile(string path, DxfDocument document, CancellationToken cancellationToken = default)
        {
            if (path == null)
                return DxfWriteResult.Fail(DxfStatus.IoError, "Path is null.");
            if (document == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Document is null.");
            try {
                using (var fs = File.Create(path))
                    return Write(fs, document, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return DxfWriteResult.Fail(DxfStatus.IoError, e.Message);
            }
        }

        /// <summary>Writes <paramref name="document"/> to <paramref name="stream"/> without closing or disposing it.</summary>
        public static DxfWriteResult Write(Stream stream, DxfDocument document, CancellationToken cancellationToken = default)
        {
            if (stream == null)
                return DxfWriteResult.Fail(DxfStatus.IoError, "Stream is null.");
            if (!stream.CanWrite)
                return DxfWriteResult.Fail(DxfStatus.IoError, "Stream is not writable.");
            if (document == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Document is null.");

            try {
                var writer = new StreamWriter(stream, Utf8NoBom, 4096, leaveOpen: true) { NewLine = "\n" };
                DxfWriteResult res = Write(writer, document, cancellationToken);
                if (res.Ok) {
                    writer.Flush();
                    writer.Dispose();
                }
                return res;
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            } catch (IOException ex) {
                return DxfWriteResult.Fail(DxfStatus.IoError, ex.Message);
            }
        }

        /// <summary>Writes <paramref name="document"/> to <paramref name="writer"/> using <c>\n</c> line endings.</summary>
        public static DxfWriteResult Write(TextWriter writer, DxfDocument document, CancellationToken cancellationToken = default)
        {
            if (writer == null)
                return DxfWriteResult.Fail(DxfStatus.IoError, "TextWriter is null.");
            if (document == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Document is null.");

            var warnings = new List<string>();
            try {
                var w = new Writer(writer, warnings, cancellationToken);
                w.WriteDocument(document);
                return DxfWriteResult.Success(warnings);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.", warnings);
            } catch (WriteAbortException ex) {
                return DxfWriteResult.Fail(ex.Status, ex.Message, warnings);
            } catch (IOException ex) {
                return DxfWriteResult.Fail(DxfStatus.IoError, ex.Message, warnings);
            }
        }

        /// <summary>Serializes <paramref name="document"/> to an ASCII R12 DXF string; throws on invalid, non-finite, or cancelled content.</summary>
        public static string WriteToString(DxfDocument document, CancellationToken cancellationToken = default)
        {
            if (document == null)
                throw new ArgumentNullException(nameof(document));
            var sb = new StringBuilder();
            using (var sw = new StringWriter(sb) { NewLine = "\n" }) {
                DxfWriteResult res = Write(sw, document, cancellationToken);
                if (res.Status == DxfStatus.Cancelled)
                    throw new OperationCanceledException(res.Error ?? "DXF writing was cancelled.", cancellationToken);
                if (!res.Ok)
                    throw new InvalidOperationException(res.Error ?? ("DXF write failed: " + res.Status));
            }
            return sb.ToString();
        }

        /// <summary>Exports 2D polygons (outer rings and holes) as closed R12 <c>POLYLINE</c> entities to <paramref name="path"/>.</summary>
        public static DxfWriteResult WritePolygons(string path, IEnumerable<GeneralPolygon2d> polygons, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolygonsDocument(polygons, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return WriteFile(path, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports 2D polygons (outer rings and holes) as closed R12 <c>POLYLINE</c> entities to a leave-open stream.</summary>
        public static DxfWriteResult WritePolygons(Stream stream, IEnumerable<GeneralPolygon2d> polygons, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolygonsDocument(polygons, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return Write(stream, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports 2D polylines as R12 <c>POLYLINE</c> entities to <paramref name="path"/>.</summary>
        public static DxfWriteResult WritePolyLines(string path, IEnumerable<PolyLine2d> polylines, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolyLines2dDocument(polylines, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return WriteFile(path, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports 2D polylines as R12 <c>POLYLINE</c> entities to a leave-open stream.</summary>
        public static DxfWriteResult WritePolyLines(Stream stream, IEnumerable<PolyLine2d> polylines, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolyLines2dDocument(polylines, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return Write(stream, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports 3D polylines as 3D R12 <c>POLYLINE</c> entities to <paramref name="path"/>.</summary>
        public static DxfWriteResult WritePolyLines(string path, IEnumerable<PolyLine3d> polylines, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolyLines3dDocument(polylines, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return WriteFile(path, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports 3D polylines as 3D R12 <c>POLYLINE</c> entities to a leave-open stream.</summary>
        public static DxfWriteResult WritePolyLines(Stream stream, IEnumerable<PolyLine3d> polylines, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildPolyLines3dDocument(polylines, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return Write(stream, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports a triangle mesh as R12 <c>3DFACE</c> entities with optional double-precision <paramref name="originOffset"/>.</summary>
        public static DxfWriteResult WriteMesh(string path, DMesh3 mesh, Vector3d originOffset = default, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildMeshDocument(mesh, originOffset, layer, out DxfDocument? doc, out int triCount, cancellationToken);
                if (!build.Ok || doc == null) return build;
                DxfWriteResult res = WriteFile(path, doc, cancellationToken);
                if (res.Ok)
                    return AppendMeshWarning(res, triCount);
                return res;
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports a triangle mesh as R12 <c>3DFACE</c> entities to a leave-open stream.</summary>
        public static DxfWriteResult WriteMesh(Stream stream, DMesh3 mesh, Vector3d originOffset = default, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildMeshDocument(mesh, originOffset, layer, out DxfDocument? doc, out int triCount, cancellationToken);
                if (!build.Ok || doc == null) return build;
                DxfWriteResult res = Write(stream, doc, cancellationToken);
                if (res.Ok)
                    return AppendMeshWarning(res, triCount);
                return res;
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        private static DxfWriteResult AppendMeshWarning(DxfWriteResult res, int triCount)
        {
            var list = new List<string>(res.Warnings.Count + 1);
            for (int i = 0; i < res.Warnings.Count; ++i)
                list.Add(res.Warnings[i]);
            list.Add("Converted MESH (" + CadInternalMath.FormatInt(triCount) + " triangle(s)) to R12 3DFACE entities.");
            return DxfWriteResult.Success(list);
        }

        private static DxfWriteResult BuildPolygonsDocument(IEnumerable<GeneralPolygon2d> polygons, string layer, out DxfDocument? doc, CancellationToken cancellationToken)
        {
            doc = null;
            if (polygons == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Polygons collection is null.");
            var d = new DxfDocument();
            EnsureLayer(d, layer);
            foreach (GeneralPolygon2d poly in polygons) {
                cancellationToken.ThrowIfCancellationRequested();
                if (poly == null || poly.Outer == null) continue;
                DxfWriteResult rOuter = AppendRing(d, poly.Outer, expectClockwise: false, layer);
                if (!rOuter.Ok) return rOuter;
                foreach (Polygon2d hole in poly.Holes) {
                    if (hole == null) continue;
                    DxfWriteResult rHole = AppendRing(d, hole, expectClockwise: true, layer);
                    if (!rHole.Ok) return rHole;
                }
            }
            doc = d;
            return DxfWriteResult.Success();
        }

        private static DxfWriteResult AppendRing(DxfDocument doc, Polygon2d ring, bool expectClockwise, string layer)
        {
            int n = ring.VertexCount;
            if (n < 3) return DxfWriteResult.Success();
            bool reverse = expectClockwise ? !ring.IsClockwise : ring.IsClockwise;
            var lw = new DxfLwPolyline { Layer = layer, IsClosed = true };
            for (int i = 0; i < n; ++i) {
                Vector2d p = ring[reverse ? (n - 1 - i) : i];
                if (!CadInternalMath.IsFinite(p))
                    return DxfWriteResult.Fail(DxfStatus.NonFiniteValue, "Polygon contains a non-finite vertex.");
                lw.Vertices.Add(new DxfLwPolylineVertex(p));
            }
            doc.Entities.Add(lw);
            return DxfWriteResult.Success();
        }

        private static DxfWriteResult BuildPolyLines2dDocument(IEnumerable<PolyLine2d> polylines, string layer, out DxfDocument? doc, CancellationToken cancellationToken)
        {
            doc = null;
            if (polylines == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Polylines collection is null.");
            var d = new DxfDocument();
            EnsureLayer(d, layer);
            foreach (PolyLine2d pl in polylines) {
                cancellationToken.ThrowIfCancellationRequested();
                if (pl == null || pl.VertexCount == 0) continue;
                var lw = new DxfLwPolyline { Layer = layer, IsClosed = false };
                for (int i = 0; i < pl.VertexCount; ++i) {
                    Vector2d p = pl[i];
                    if (!CadInternalMath.IsFinite(p))
                        return DxfWriteResult.Fail(DxfStatus.NonFiniteValue, "PolyLine2d contains a non-finite vertex.");
                    lw.Vertices.Add(new DxfLwPolylineVertex(p));
                }
                d.Entities.Add(lw);
            }
            doc = d;
            return DxfWriteResult.Success();
        }

        private static DxfWriteResult BuildPolyLines3dDocument(IEnumerable<PolyLine3d> polylines, string layer, out DxfDocument? doc, CancellationToken cancellationToken)
        {
            doc = null;
            if (polylines == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Polylines collection is null.");
            var d = new DxfDocument();
            EnsureLayer(d, layer);
            foreach (PolyLine3d pl in polylines) {
                cancellationToken.ThrowIfCancellationRequested();
                if (pl == null || pl.VertexCount == 0) continue;
                var dp = new DxfPolyline { Layer = layer, IsClosed = false, Is3D = true, Flags = 8 };
                for (int i = 0; i < pl.VertexCount; ++i) {
                    Vector3d p = pl[i];
                    if (!CadInternalMath.IsFinite(p))
                        return DxfWriteResult.Fail(DxfStatus.NonFiniteValue, "PolyLine3d contains a non-finite vertex.");
                    dp.Vertices.Add(p);
                    dp.Bulges.Add(0.0);
                }
                d.Entities.Add(dp);
            }
            doc = d;
            return DxfWriteResult.Success();
        }

        private static DxfWriteResult BuildMeshDocument(DMesh3 mesh, Vector3d originOffset, string layer, out DxfDocument? doc, out int triCount, CancellationToken cancellationToken)
        {
            doc = null;
            triCount = 0;
            if (mesh == null)
                return DxfWriteResult.Fail(DxfStatus.InvalidFormat, "Mesh is null.");
            if (!CadInternalMath.IsFinite(originOffset))
                return DxfWriteResult.Fail(DxfStatus.NonFiniteValue, "OriginOffset contains a non-finite component.");

            var d = new DxfDocument();
            EnsureLayer(d, layer);
            foreach (int tid in mesh.TriangleIndices()) {
                cancellationToken.ThrowIfCancellationRequested();
                Index3i t = mesh.GetTriangle(tid);
                Vector3d v0 = mesh.GetVertex(t.a) + originOffset;
                Vector3d v1 = mesh.GetVertex(t.b) + originOffset;
                Vector3d v2 = mesh.GetVertex(t.c) + originOffset;
                if (!CadInternalMath.IsFinite(v0) || !CadInternalMath.IsFinite(v1) || !CadInternalMath.IsFinite(v2))
                    return DxfWriteResult.Fail(DxfStatus.NonFiniteValue, "Mesh contains a non-finite vertex coordinate.");
                d.Entities.Add(new Dxf3DFace {
                    Layer = layer,
                    V0 = v0,
                    V1 = v1,
                    V2 = v2,
                    V3 = v2,
                    IsQuad = false
                });
                ++triCount;
            }
            doc = d;
            return DxfWriteResult.Success();
        }

        private static void EnsureLayer(DxfDocument doc, string layer)
        {
            if (string.IsNullOrEmpty(layer) || string.Equals(layer, "0", StringComparison.OrdinalIgnoreCase))
                return;
            doc.Layers.Add(new DxfLayer(layer));
        }

        private sealed class WriteAbortException : Exception
        {
            public readonly DxfStatus Status;
            public WriteAbortException(DxfStatus status, string message) : base(message)
            {
                Status = status;
            }
        }

        private sealed class Writer
        {
            private const double DefaultMaxAngleStepRad = 15.0 * MathUtil.Deg2Rad;
            private const int DefaultMaxCurveSegments = 4096;
            private const int DefaultSplineSamplesPerSpan = 16;

            private readonly TextWriter tw;
            private readonly List<string> warnings;
            private readonly CancellationToken cancellationToken;
            private int convertedEllipses;
            private int convertedSplines;
            private int fitOnlySplines;

            public Writer(TextWriter tw, List<string> warnings, CancellationToken cancellationToken)
            {
                this.tw = tw;
                this.warnings = warnings;
                this.cancellationToken = cancellationToken;
            }

            public void WriteDocument(DxfDocument doc)
            {
                WriteHeader(doc.Header);
                WriteTables(doc);
                WriteBlocks(doc.Blocks);
                WriteEntities(doc.Entities);
                Pair(0, "EOF");

                if (convertedEllipses > 0)
                    warnings.Add("Converted " + CadInternalMath.FormatInt(convertedEllipses) + " ELLIPSE entity/entities to R12 3D POLYLINE (sampled curve).");
                if (convertedSplines > 0)
                    warnings.Add("Converted " + CadInternalMath.FormatInt(convertedSplines) + " SPLINE entity/entities to R12 3D POLYLINE (sampled curve).");
                if (fitOnlySplines > 0)
                    warnings.Add(CadInternalMath.FormatInt(fitOnlySplines) + " converted SPLINE entity/entities had fit points only (no control points/knots).");
            }

            private void WriteHeader(DxfHeader header)
            {
                if (!string.IsNullOrEmpty(header.AcadVersion) &&
                    !string.Equals(header.AcadVersion, R12Version, StringComparison.OrdinalIgnoreCase)) {
                    warnings.Add("Header AcadVersion '" + header.AcadVersion + "' written as R12 ('" + R12Version + "').");
                }

                Pair(0, "SECTION");
                Pair(2, "HEADER");
                Pair(9, "$ACADVER");
                Pair(1, R12Version);
                Pair(9, "$INSBASE");
                Point3(10, Vector3d.Zero);
                if (header.InsUnits != 0) {
                    warnings.Add("Omitted post-R12 header variable $INSUNITS (" + CadInternalMath.FormatInt(header.InsUnits) + ") for R12 (" + R12Version + ") output.");
                }
                if (header.ExtMin.HasValue) {
                    Pair(9, "$EXTMIN");
                    Point3(10, header.ExtMin.Value);
                }
                if (header.ExtMax.HasValue) {
                    Pair(9, "$EXTMAX");
                    Point3(10, header.ExtMax.Value);
                }
                Pair(0, "ENDSEC");
            }

            private void CollectEntityRefs(List<DxfEntity> entities, HashSet<string> seenLayers, List<DxfLayer> orderedLayers, HashSet<string> seenLineTypes, List<string> orderedLineTypes)
            {
                for (int i = 0; i < entities.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    DxfEntity e = entities[i];
                    if (e == null) continue;
                    string layerName = string.IsNullOrEmpty(e.Layer) ? "0" : e.Layer;
                    if (seenLayers.Add(layerName))
                        orderedLayers.Add(new DxfLayer(layerName));
                    if (!string.IsNullOrEmpty(e.LineType) && seenLineTypes.Add(e.LineType!))
                        orderedLineTypes.Add(e.LineType!);
                }
            }

            private static int CompareNamesFirst(string a, string b, string pinnedFirst)
            {
                bool aFirst = string.Equals(a, pinnedFirst, StringComparison.OrdinalIgnoreCase);
                bool bFirst = string.Equals(b, pinnedFirst, StringComparison.OrdinalIgnoreCase);
                if (aFirst != bFirst) return aFirst ? -1 : 1;
                int cmp = StringComparer.OrdinalIgnoreCase.Compare(a, b);
                return cmp != 0 ? cmp : StringComparer.Ordinal.Compare(a, b);
            }

            private void WriteTables(DxfDocument doc)
            {
                var orderedLayers = new List<DxfLayer>(doc.Layers.Count + 1);
                var seenLayers = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                var orderedLineTypes = new List<string>(4);
                var seenLineTypes = new HashSet<string>(StringComparer.OrdinalIgnoreCase);

                if (seenLineTypes.Add("CONTINUOUS"))
                    orderedLineTypes.Add("CONTINUOUS");

                bool hasZero = false;
                for (int i = 0; i < doc.Layers.Count; ++i) {
                    DxfLayer l = doc.Layers[i];
                    if (l == null || string.IsNullOrEmpty(l.Name)) continue;
                    if (!seenLayers.Add(l.Name)) continue;
                    if (string.Equals(l.Name, "0", StringComparison.OrdinalIgnoreCase))
                        hasZero = true;
                    orderedLayers.Add(l);
                    string lt = string.IsNullOrEmpty(l.LineType) ? "CONTINUOUS" : l.LineType;
                    if (seenLineTypes.Add(lt))
                        orderedLineTypes.Add(lt);
                }
                if (!hasZero) {
                    seenLayers.Add("0");
                    orderedLayers.Add(new DxfLayer("0"));
                }

                // Auto-declare layers and linetypes referenced by entities so ezdxf audit reports 0 errors and 0 fixes.
                CollectEntityRefs(doc.Entities, seenLayers, orderedLayers, seenLineTypes, orderedLineTypes);
                foreach (KeyValuePair<string, DxfBlock> kv in doc.Blocks) {
                    if (kv.Value != null)
                        CollectEntityRefs(kv.Value.Entities, seenLayers, orderedLayers, seenLineTypes, orderedLineTypes);
                }

                orderedLayers.Sort((a, b) => CompareNamesFirst(a.Name, b.Name, "0"));
                orderedLineTypes.Sort((a, b) => CompareNamesFirst(a, b, "CONTINUOUS"));

                Pair(0, "SECTION");
                Pair(2, "TABLES");

                // LTYPE table (CONTINUOUS always present + any referenced linetypes).
                Pair(0, "TABLE");
                Pair(2, "LTYPE");
                Pair(70, orderedLineTypes.Count);
                for (int i = 0; i < orderedLineTypes.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    string lt = orderedLineTypes[i];
                    bool isCont = string.Equals(lt, "CONTINUOUS", StringComparison.OrdinalIgnoreCase);
                    Pair(0, "LTYPE");
                    Pair(2, lt);
                    Pair(70, 0);
                    Pair(3, isCont ? "Solid line" : string.Empty);
                    Pair(72, 65);
                    Pair(73, 0);
                    Pair(40, 0);
                }
                Pair(0, "ENDTAB");

                // LAYER table (layer 0 always present first).
                Pair(0, "TABLE");
                Pair(2, "LAYER");
                Pair(70, orderedLayers.Count);
                for (int i = 0; i < orderedLayers.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    DxfLayer l = orderedLayers[i];
                    int flags = (l.IsFrozen ? 1 : 0) | (l.IsLocked ? 4 : 0);
                    if (l.ColorIndex == int.MinValue)
                        throw new WriteAbortException(DxfStatus.InvalidFormat, "Layer '" + l.Name + "' has invalid ColorIndex (int.MinValue).");
                    int aci = Math.Abs(l.ColorIndex);
                    if (aci == 0) aci = 7;
                    if (l.IsOff) aci = -aci;
                    Pair(0, "LAYER");
                    Pair(2, l.Name);
                    Pair(70, flags);
                    Pair(62, aci);
                    Pair(6, string.IsNullOrEmpty(l.LineType) ? "CONTINUOUS" : l.LineType);
                }
                Pair(0, "ENDTAB");

                // STYLE table (STANDARD always present for R12 compliance).
                Pair(0, "TABLE");
                Pair(2, "STYLE");
                Pair(70, 1);
                Pair(0, "STYLE");
                Pair(2, "STANDARD");
                Pair(70, 0);
                Pair(40, 0);
                Pair(41, 1);
                Pair(50, 0);
                Pair(71, 0);
                Double(42, 0.2);
                Pair(3, "txt");
                Pair(4, string.Empty);
                Pair(0, "ENDTAB");

                Pair(0, "ENDSEC");
            }

            private void WriteBlocks(Dictionary<string, DxfBlock> blocks)
            {
                Pair(0, "SECTION");
                Pair(2, "BLOCKS");
                if (blocks.Count > 0) {
                    var names = new List<string>(blocks.Keys);
                    names.Sort((a, b) => {
                        int cmp = StringComparer.OrdinalIgnoreCase.Compare(a, b);
                        return cmp != 0 ? cmp : StringComparer.Ordinal.Compare(a, b);
                    });
                    for (int i = 0; i < names.Count; ++i) {
                        cancellationToken.ThrowIfCancellationRequested();
                        DxfBlock block = blocks[names[i]];
                        if (block == null) continue;
                        if (string.IsNullOrEmpty(block.Name))
                            throw new WriteAbortException(DxfStatus.InvalidFormat, "BLOCK name is empty.");
                        Pair(0, "BLOCK");
                        Pair(8, "0");
                        Pair(2, block.Name);
                        Pair(70, 0);
                        Point3(10, block.BasePoint);
                        for (int e = 0; e < block.Entities.Count; ++e) {
                            cancellationToken.ThrowIfCancellationRequested();
                            WriteEntity(block.Entities[e]);
                        }
                        Pair(0, "ENDBLK");
                        Pair(8, "0");
                    }
                }
                Pair(0, "ENDSEC");
            }

            private void WriteEntities(List<DxfEntity> entities)
            {
                Pair(0, "SECTION");
                Pair(2, "ENTITIES");
                for (int i = 0; i < entities.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    WriteEntity(entities[i]);
                }
                Pair(0, "ENDSEC");
            }

            private void WriteCommon(DxfEntity e)
            {
                // Omit group code 5 (handles) in R12 where $HANDLING is disabled to avoid duplicate/invalid handle errors.
                Pair(8, string.IsNullOrEmpty(e.Layer) ? "0" : e.Layer);
                if (!string.IsNullOrEmpty(e.LineType))
                    Pair(6, e.LineType!);
                if (e.ColorIndex.HasValue) {
                    if (e.ColorIndex.Value == int.MinValue)
                        throw new WriteAbortException(DxfStatus.InvalidFormat, "Entity has invalid ColorIndex (int.MinValue).");
                    Pair(62, e.ColorIndex.Value);
                }
            }

            private void WriteExtrusion(Vector3d extrusion)
            {
                if (!CadInternalMath.IsFinite(extrusion))
                    throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");
                if (extrusion.x != 0.0 || extrusion.y != 0.0 || extrusion.z != 1.0)
                    Point3(210, extrusion);
            }

            private void Write3dPolylinePoints(DxfEntity source, IReadOnlyList<Vector3d> pts, bool isClosed)
            {
                string layer = string.IsNullOrEmpty(source.Layer) ? "0" : source.Layer;
                Pair(0, "POLYLINE");
                WriteCommon(source);
                Pair(66, 1);
                Point3(10, Vector3d.Zero);
                Pair(70, isClosed ? 9 : 8);
                for (int i = 0; i < pts.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    Pair(0, "VERTEX");
                    Pair(8, layer);
                    Point3(10, pts[i]);
                    Pair(70, 32);
                }
                Pair(0, "SEQEND");
                Pair(8, layer);
            }

            private static void RequireFinite(double value, int code)
            {
                if (!CadInternalMath.IsFinite(value))
                    throw new WriteAbortException(DxfStatus.NonFiniteValue, "Non-finite value for DXF group code " + code + ".");
            }

            private static void RequireFinite(Vector3d v, int baseCode)
            {
                RequireFinite(v.x, baseCode);
                RequireFinite(v.y, baseCode + 10);
                RequireFinite(v.z, baseCode + 20);
            }

            private void WriteEntity(DxfEntity entity)
            {
                if (entity == null)
                    return;

                switch (entity) {
                    case DxfLine line:
                        Pair(0, "LINE");
                        WriteCommon(line);
                        Point3(10, line.Start);
                        Point3(11, line.End);
                        WriteExtrusion(line.Extrusion);
                        break;

                    case DxfLwPolyline lw: {
                        // Validate finiteness before emitting (even if empty).
                        RequireFinite(lw.Elevation, 38);
                        if (!CadInternalMath.IsFinite(lw.Extrusion))
                            throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");
                        if (lw.Vertices.Count == 0) {
                            warnings.Add("Skipped empty LWPOLYLINE with zero vertices.");
                            break;
                        }
                        string layer = string.IsNullOrEmpty(lw.Layer) ? "0" : lw.Layer;
                        Pair(0, "POLYLINE");
                        WriteCommon(lw);
                        Pair(66, 1);
                        Point3(10, new Vector3d(0.0, 0.0, lw.Elevation));
                        Pair(70, lw.IsClosed ? 1 : 0);
                        WriteExtrusion(lw.Extrusion);
                        for (int i = 0; i < lw.Vertices.Count; ++i) {
                            cancellationToken.ThrowIfCancellationRequested();
                            DxfLwPolylineVertex v = lw.Vertices[i];
                            Pair(0, "VERTEX");
                            Pair(8, layer);
                            Double(10, v.Position.x);
                            Double(20, v.Position.y);
                            Double(30, lw.Elevation);
                            if (v.StartWidth != 0.0) Double(40, v.StartWidth);
                            else RequireFinite(v.StartWidth, 40);
                            if (v.EndWidth != 0.0) Double(41, v.EndWidth);
                            else RequireFinite(v.EndWidth, 41);
                            if (v.Bulge != 0.0) Double(42, v.Bulge);
                            else RequireFinite(v.Bulge, 42);
                            Pair(70, 0);
                        }
                        Pair(0, "SEQEND");
                        Pair(8, layer);
                        break;
                    }

                    case DxfPolyline pl: {
                        RequireFinite(pl.Elevation, 30);
                        if (!CadInternalMath.IsFinite(pl.Extrusion))
                            throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");
                        if (pl.Vertices.Count == 0) {
                            warnings.Add("Skipped empty POLYLINE with zero vertices.");
                            break;
                        }
                        if ((pl.Flags & (16 | 64)) != 0)
                            warnings.Add("Stripped polyface/polygon mesh flag bits (16|64) from POLYLINE for R12 curve output.");
                        int flags = pl.Flags & ~(16 | 64);
                        if (pl.IsClosed) flags |= 1; else flags &= ~1;
                        if (pl.Is3D) flags |= 8; else flags &= ~8;
                        string layer = string.IsNullOrEmpty(pl.Layer) ? "0" : pl.Layer;
                        Pair(0, "POLYLINE");
                        WriteCommon(pl);
                        Pair(66, 1);
                        Point3(10, new Vector3d(0.0, 0.0, pl.Is3D ? 0.0 : pl.Elevation));
                        Pair(70, flags);
                        WriteExtrusion(pl.Extrusion);
                        for (int i = 0; i < pl.Vertices.Count; ++i) {
                            cancellationToken.ThrowIfCancellationRequested();
                            Vector3d v = pl.Vertices[i];
                            if (!pl.Is3D)
                                RequireFinite(v.z, 30);
                            Pair(0, "VERTEX");
                            Pair(8, layer);
                            Point3(10, pl.Is3D ? v : new Vector3d(v.x, v.y, pl.Elevation));
                            if (!pl.Is3D && i < pl.Bulges.Count && pl.Bulges[i] != 0.0)
                                Double(42, pl.Bulges[i]);
                            else if (i < pl.Bulges.Count)
                                RequireFinite(pl.Bulges[i], 42);
                            Pair(70, pl.Is3D ? 32 : 0);
                        }
                        Pair(0, "SEQEND");
                        Pair(8, layer);
                        break;
                    }

                    case DxfArc arc:
                        Pair(0, "ARC");
                        WriteCommon(arc);
                        Point3(10, arc.Center);
                        Double(40, arc.Radius);
                        Double(50, arc.StartAngleDeg);
                        Double(51, arc.EndAngleDeg);
                        WriteExtrusion(arc.Extrusion);
                        break;

                    case DxfCircle circle:
                        Pair(0, "CIRCLE");
                        WriteCommon(circle);
                        Point3(10, circle.Center);
                        Double(40, circle.Radius);
                        WriteExtrusion(circle.Extrusion);
                        break;

                    case DxfEllipse ellipse: {
                        RequireFinite(ellipse.Center, 10);
                        RequireFinite(ellipse.MajorAxisEndpoint, 11);
                        RequireFinite(ellipse.MinorToMajorRatio, 40);
                        RequireFinite(ellipse.StartParameter, 41);
                        RequireFinite(ellipse.EndParameter, 42);
                        if (!CadInternalMath.IsFinite(ellipse.Extrusion))
                            throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");

                        Vector3d[]? pts = DxfGeometryConverter.SampleEllipse(
                            ellipse,
                            DefaultMaxAngleStepRad,
                            DefaultMaxCurveSegments,
                            0.0,
                            out bool isClosed,
                            out string? skipReason);
                        if (pts == null || pts.Length < 2) {
                            warnings.Add("Skipped " + (skipReason ?? "ELLIPSE") + " while writing R12 DXF.");
                            break;
                        }
                        Write3dPolylinePoints(ellipse, pts, isClosed);
                        ++convertedEllipses;
                        break;
                    }

                    case DxfSpline spline: {
                        RequireFinite(spline.KnotTolerance, 42);
                        RequireFinite(spline.ControlPointTolerance, 43);
                        RequireFinite(spline.FitTolerance, 44);
                        if (!CadInternalMath.IsFinite(spline.Extrusion))
                            throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");
                        for (int i = 0; i < spline.Knots.Count; ++i)
                            RequireFinite(spline.Knots[i], 40);
                        for (int i = 0; i < spline.Weights.Count; ++i)
                            RequireFinite(spline.Weights[i], 41);
                        for (int i = 0; i < spline.ControlPoints.Count; ++i)
                            RequireFinite(spline.ControlPoints[i], 10);
                        for (int i = 0; i < spline.FitPoints.Count; ++i)
                            RequireFinite(spline.FitPoints[i], 11);

                        List<Vector3d>? pts = DxfGeometryConverter.SampleSpline(
                            spline,
                            DefaultSplineSamplesPerSpan,
                            out bool usedFitPointsOnly,
                            out string? skipReason);
                        if (pts == null || pts.Count < 2) {
                            warnings.Add("Skipped SPLINE" + (skipReason != null ? " (" + skipReason + ")" : string.Empty) + " while writing R12 DXF.");
                            break;
                        }
                        bool isClosed = spline.IsClosed && pts.Count >= 3;
                        if (isClosed) {
                            Vector3d first = pts[0];
                            Vector3d last = pts[pts.Count - 1];
                            if (first.x == last.x && first.y == last.y && first.z == last.z)
                                pts.RemoveAt(pts.Count - 1);
                        }
                        Write3dPolylinePoints(spline, pts, isClosed);
                        ++convertedSplines;
                        if (usedFitPointsOnly)
                            ++fitOnlySplines;
                        break;
                    }

                    case Dxf3DFace face:
                        Pair(0, "3DFACE");
                        WriteCommon(face);
                        Point3(10, face.V0);
                        Point3(11, face.V1);
                        Point3(12, face.V2);
                        Point3(13, face.IsQuad ? face.V3 : face.V2);
                        if (face.InvisibleEdgeFlags != 0)
                            Pair(70, face.InvisibleEdgeFlags);
                        break;

                    case DxfSolid solid:
                        Pair(0, "SOLID");
                        WriteCommon(solid);
                        Point3(10, solid.V0);
                        Point3(11, solid.V1);
                        Point3(12, solid.V2);
                        Point3(13, solid.IsQuad ? solid.V3 : solid.V2);
                        WriteExtrusion(solid.Extrusion);
                        break;

                    case DxfInsert ins:
                        if (string.IsNullOrEmpty(ins.BlockName))
                            throw new WriteAbortException(DxfStatus.InvalidFormat, "INSERT block name is empty.");
                        Pair(0, "INSERT");
                        WriteCommon(ins);
                        Pair(2, ins.BlockName);
                        Point3(10, ins.Position);
                        if (ins.Scale.x != 1.0) Double(41, ins.Scale.x);
                        else RequireFinite(ins.Scale.x, 41);
                        if (ins.Scale.y != 1.0) Double(42, ins.Scale.y);
                        else RequireFinite(ins.Scale.y, 42);
                        if (ins.Scale.z != 1.0) Double(43, ins.Scale.z);
                        else RequireFinite(ins.Scale.z, 43);
                        if (ins.RotationDeg != 0.0) Double(50, ins.RotationDeg);
                        else RequireFinite(ins.RotationDeg, 50);
                        if (ins.ColumnCount > 1) Pair(70, ins.ColumnCount);
                        if (ins.RowCount > 1) Pair(71, ins.RowCount);
                        if (ins.ColumnSpacing != 0.0) Double(44, ins.ColumnSpacing);
                        else RequireFinite(ins.ColumnSpacing, 44);
                        if (ins.RowSpacing != 0.0) Double(45, ins.RowSpacing);
                        else RequireFinite(ins.RowSpacing, 45);
                        WriteExtrusion(ins.Extrusion);
                        break;

                    default:
                        throw new WriteAbortException(DxfStatus.InvalidFormat, "Unsupported DXF entity type: " + entity.GetType().Name);
                }
            }

            private void Point3(int baseCode, Vector3d p)
            {
                Double(baseCode, p.x);
                Double(baseCode + 10, p.y);
                Double(baseCode + 20, p.z);
            }

            private void Double(int code, double value)
            {
                RequireFinite(value, code);
                Pair(code, CadInternalMath.FormatDouble(value));
            }

            private void Pair(int code, int value) => Pair(code, CadInternalMath.FormatInt(value));

            private void Pair(int code, string value)
            {
                if (value == null)
                    throw new WriteAbortException(DxfStatus.InvalidFormat, "Null value for DXF group code " + code + ".");
                for (int i = 0; i < value.Length; ++i) {
                    char c = value[i];
                    if (c == '\r' || c == '\n' || c == '\0')
                        throw new WriteAbortException(DxfStatus.InvalidFormat, "Control character (CR/LF/NUL) is not allowed in DXF group code " + code + ".");
                }
                tw.Write(CadInternalMath.FormatInt(code));
                tw.Write('\n');
                tw.Write(value);
                tw.Write('\n');
            }
        }
    }
}
