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

        /// <summary>Error description when <see cref="Ok"/> is false; otherwise null.</summary>
        public string? Error { get; }

        internal DxfWriteResult(DxfStatus status, string? error = null)
        {
            Status = status;
            Error = error;
        }

        internal static DxfWriteResult Success() => new DxfWriteResult(DxfStatus.Ok);
        internal static DxfWriteResult Fail(DxfStatus status, string error) => new DxfWriteResult(status, error);
    }

    /// <summary>
    /// Deterministic, invariant-culture ASCII DXF writer (<c>\n</c> line endings) supporting all entity types
    /// in <see cref="DxfDocument"/> plus direct exporters for polygons, polylines, and <see cref="DMesh3"/>.
    /// </summary>
    public static class DxfWriter
    {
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
                using (var writer = new StreamWriter(stream, Utf8NoBom, 4096, leaveOpen: true) { NewLine = "\n" }) {
                    DxfWriteResult res = Write(writer, document, cancellationToken);
                    writer.Flush();
                    return res;
                }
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

            try {
                var w = new Writer(writer, cancellationToken);
                w.WriteDocument(document);
                return DxfWriteResult.Success();
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            } catch (WriteAbortException ex) {
                return DxfWriteResult.Fail(ex.Status, ex.Message);
            } catch (IOException ex) {
                return DxfWriteResult.Fail(DxfStatus.IoError, ex.Message);
            }
        }

        /// <summary>Serializes <paramref name="document"/> to an ASCII DXF string; throws on invalid or non-finite content.</summary>
        public static string WriteToString(DxfDocument document, CancellationToken cancellationToken = default)
        {
            if (document == null)
                throw new ArgumentNullException(nameof(document));
            var sb = new StringBuilder();
            using (var sw = new StringWriter(sb) { NewLine = "\n" }) {
                DxfWriteResult res = Write(sw, document, cancellationToken);
                if (!res.Ok)
                    throw new InvalidOperationException(res.Error ?? ("DXF write failed: " + res.Status));
            }
            return sb.ToString();
        }

        /// <summary>Exports 2D polygons (outer rings and holes) as closed <c>LWPOLYLINE</c> entities to <paramref name="path"/>.</summary>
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

        /// <summary>Exports 2D polygons (outer rings and holes) as closed <c>LWPOLYLINE</c> entities to a leave-open stream.</summary>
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

        /// <summary>Exports 2D polylines as <c>LWPOLYLINE</c> entities to <paramref name="path"/>.</summary>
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

        /// <summary>Exports 2D polylines as <c>LWPOLYLINE</c> entities to a leave-open stream.</summary>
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

        /// <summary>Exports 3D polylines as 3D <c>POLYLINE</c> entities to <paramref name="path"/>.</summary>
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

        /// <summary>Exports 3D polylines as 3D <c>POLYLINE</c> entities to a leave-open stream.</summary>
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

        /// <summary>Exports a triangle mesh as <c>3DFACE</c> entities with optional double-precision <paramref name="originOffset"/>.</summary>
        public static DxfWriteResult WriteMesh(string path, DMesh3 mesh, Vector3d originOffset = default, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildMeshDocument(mesh, originOffset, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return WriteFile(path, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
        }

        /// <summary>Exports a triangle mesh as <c>3DFACE</c> entities to a leave-open stream.</summary>
        public static DxfWriteResult WriteMesh(Stream stream, DMesh3 mesh, Vector3d originOffset = default, string layer = "0", CancellationToken cancellationToken = default)
        {
            try {
                DxfWriteResult build = BuildMeshDocument(mesh, originOffset, layer, out DxfDocument? doc, cancellationToken);
                if (!build.Ok || doc == null) return build;
                return Write(stream, doc, cancellationToken);
            } catch (OperationCanceledException) {
                return DxfWriteResult.Fail(DxfStatus.Cancelled, "DXF writing was cancelled.");
            }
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

        private static DxfWriteResult BuildMeshDocument(DMesh3 mesh, Vector3d originOffset, string layer, out DxfDocument? doc, CancellationToken cancellationToken)
        {
            doc = null;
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
            private readonly TextWriter tw;
            private readonly CancellationToken cancellationToken;

            public Writer(TextWriter tw, CancellationToken cancellationToken)
            {
                this.tw = tw;
                this.cancellationToken = cancellationToken;
            }

            public void WriteDocument(DxfDocument doc)
            {
                WriteHeader(doc.Header);
                WriteTables(doc.Layers);
                WriteBlocks(doc.Blocks);
                WriteEntities(doc.Entities);
                Pair(0, "EOF");
            }

            private void WriteHeader(DxfHeader header)
            {
                Pair(0, "SECTION");
                Pair(2, "HEADER");
                Pair(9, "$ACADVER");
                Pair(1, string.IsNullOrEmpty(header.AcadVersion) ? "AC1015" : header.AcadVersion);
                Pair(9, "$INSUNITS");
                Pair(70, header.InsUnits);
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

            private void WriteTables(List<DxfLayer> layers)
            {
                var ordered = new List<DxfLayer>(layers.Count + 1);
                var seen = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                bool hasZero = false;
                for (int i = 0; i < layers.Count; ++i) {
                    DxfLayer l = layers[i];
                    if (l == null || string.IsNullOrEmpty(l.Name)) continue;
                    if (!seen.Add(l.Name)) continue;
                    if (string.Equals(l.Name, "0", StringComparison.OrdinalIgnoreCase))
                        hasZero = true;
                    ordered.Add(l);
                }
                if (!hasZero)
                    ordered.Add(new DxfLayer("0"));

                ordered.Sort((a, b) => {
                    bool a0 = string.Equals(a.Name, "0", StringComparison.OrdinalIgnoreCase);
                    bool b0 = string.Equals(b.Name, "0", StringComparison.OrdinalIgnoreCase);
                    if (a0 != b0) return a0 ? -1 : 1;
                    int cmp = StringComparer.OrdinalIgnoreCase.Compare(a.Name, b.Name);
                    return cmp != 0 ? cmp : StringComparer.Ordinal.Compare(a.Name, b.Name);
                });

                Pair(0, "SECTION");
                Pair(2, "TABLES");
                Pair(0, "TABLE");
                Pair(2, "LAYER");
                Pair(70, ordered.Count);
                for (int i = 0; i < ordered.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    DxfLayer l = ordered[i];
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
                if (!string.IsNullOrEmpty(e.Handle))
                    Pair(5, e.Handle!);
                Pair(8, string.IsNullOrEmpty(e.Layer) ? "0" : e.Layer);
                if (!string.IsNullOrEmpty(e.LineType))
                    Pair(6, e.LineType!);
                if (e.ColorIndex.HasValue)
                    Pair(62, e.ColorIndex.Value);
            }

            private void WriteExtrusion(Vector3d extrusion)
            {
                if (!CadInternalMath.IsFinite(extrusion))
                    throw new WriteAbortException(DxfStatus.NonFiniteValue, "Entity extrusion contains a non-finite value.");
                if (extrusion.x != 0.0 || extrusion.y != 0.0 || extrusion.z != 1.0)
                    Point3(210, extrusion);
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

                    case DxfLwPolyline lw:
                        Pair(0, "LWPOLYLINE");
                        WriteCommon(lw);
                        Pair(90, lw.Vertices.Count);
                        Pair(70, lw.IsClosed ? 1 : 0);
                        if (lw.Elevation != 0.0)
                            Double(38, lw.Elevation);
                        for (int i = 0; i < lw.Vertices.Count; ++i) {
                            DxfLwPolylineVertex v = lw.Vertices[i];
                            Double(10, v.Position.x);
                            Double(20, v.Position.y);
                            if (v.StartWidth != 0.0) Double(40, v.StartWidth);
                            if (v.EndWidth != 0.0) Double(41, v.EndWidth);
                            if (v.Bulge != 0.0) Double(42, v.Bulge);
                        }
                        WriteExtrusion(lw.Extrusion);
                        break;

                    case DxfPolyline pl: {
                        int flags = pl.Flags;
                        if (pl.IsClosed) flags |= 1; else flags &= ~1;
                        if (pl.Is3D) flags |= 8; else flags &= ~8;
                        Pair(0, "POLYLINE");
                        WriteCommon(pl);
                        Pair(66, 1);
                        Point3(10, new Vector3d(0.0, 0.0, pl.Elevation));
                        Pair(70, flags);
                        WriteExtrusion(pl.Extrusion);
                        for (int i = 0; i < pl.Vertices.Count; ++i) {
                            Vector3d v = pl.Vertices[i];
                            Pair(0, "VERTEX");
                            Pair(8, string.IsNullOrEmpty(pl.Layer) ? "0" : pl.Layer);
                            Point3(10, pl.Is3D ? v : new Vector3d(v.x, v.y, pl.Elevation));
                            if (i < pl.Bulges.Count && pl.Bulges[i] != 0.0)
                                Double(42, pl.Bulges[i]);
                            Pair(70, pl.Is3D ? 32 : 0);
                        }
                        Pair(0, "SEQEND");
                        Pair(8, string.IsNullOrEmpty(pl.Layer) ? "0" : pl.Layer);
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

                    case DxfEllipse ellipse:
                        Pair(0, "ELLIPSE");
                        WriteCommon(ellipse);
                        Point3(10, ellipse.Center);
                        Point3(11, ellipse.MajorAxisEndpoint);
                        WriteExtrusion(ellipse.Extrusion);
                        Double(40, ellipse.MinorToMajorRatio);
                        Double(41, ellipse.StartParameter);
                        Double(42, ellipse.EndParameter);
                        break;

                    case DxfSpline spline: {
                        bool writeWeights = spline.Weights.Count == spline.ControlPoints.Count && spline.Weights.Count > 0;
                        int flags = spline.Flags;
                        if (writeWeights) flags |= 4;
                        Pair(0, "SPLINE");
                        WriteCommon(spline);
                        WriteExtrusion(spline.Extrusion);
                        Pair(70, flags);
                        Pair(71, spline.Degree);
                        Pair(72, spline.Knots.Count);
                        Pair(73, spline.ControlPoints.Count);
                        Pair(74, spline.FitPoints.Count);
                        Double(42, spline.KnotTolerance);
                        Double(43, spline.ControlPointTolerance);
                        Double(44, spline.FitTolerance);
                        for (int i = 0; i < spline.Knots.Count; ++i)
                            Double(40, spline.Knots[i]);
                        if (writeWeights) {
                            for (int i = 0; i < spline.Weights.Count; ++i)
                                Double(41, spline.Weights[i]);
                        }
                        for (int i = 0; i < spline.ControlPoints.Count; ++i)
                            Point3(10, spline.ControlPoints[i]);
                        for (int i = 0; i < spline.FitPoints.Count; ++i)
                            Point3(11, spline.FitPoints[i]);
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
                        Pair(0, "INSERT");
                        WriteCommon(ins);
                        Pair(2, ins.BlockName);
                        Point3(10, ins.Position);
                        if (ins.Scale.x != 1.0) Double(41, ins.Scale.x);
                        if (ins.Scale.y != 1.0) Double(42, ins.Scale.y);
                        if (ins.Scale.z != 1.0) Double(43, ins.Scale.z);
                        if (ins.RotationDeg != 0.0) Double(50, ins.RotationDeg);
                        if (ins.ColumnCount > 1) Pair(70, ins.ColumnCount);
                        if (ins.RowCount > 1) Pair(71, ins.RowCount);
                        if (ins.ColumnSpacing != 0.0) Double(44, ins.ColumnSpacing);
                        if (ins.RowSpacing != 0.0) Double(45, ins.RowSpacing);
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
                if (!CadInternalMath.IsFinite(value))
                    throw new WriteAbortException(DxfStatus.NonFiniteValue, "Non-finite value for DXF group code " + code + ".");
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
