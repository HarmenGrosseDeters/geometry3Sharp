// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using g3;

namespace gs
{
    /// <summary>Outcome of reading a tetrahedral mesh (<see cref="TetMeshReader"/>).</summary>
    public enum TetMeshReadStatus
    {
        Ok = 0,
        /// <summary>The file or stream could not be opened or read.</summary>
        IoError,
        /// <summary>The input contains no vertices or mesh content.</summary>
        EmptyInput,
        /// <summary>Missing, malformed, or out-of-order header/section directive.</summary>
        BadHeader,
        /// <summary>A coordinate, count, or index token could not be parsed (or contains a non-finite coordinate).</summary>
        BadValue,
        /// <summary>Unexpected end of file before the declared element count was reached.</summary>
        Truncated,
        /// <summary>Binary variant, unsupported version, wrong dimension, or unsupported dataset/element layout.</summary>
        UnsupportedFormat,
        /// <summary>Declared vertex, element, or line size exceeds <see cref="TetMeshReadOptions"/> limits.</summary>
        TooLarge,
        /// <summary>An element references an out-of-range vertex index or contains duplicate vertices.</summary>
        InvalidTopology
    }

    /// <summary>Safety limits and parsing options for <see cref="TetMeshReader"/>.</summary>
    public class TetMeshReadOptions
    {
        /// <summary>Maximum number of vertices allocated (guards untrusted headers).</summary>
        public int MaxVertices = 1 << 24;
        /// <summary>Maximum number of tetrahedra allocated.</summary>
        public int MaxTets = 1 << 25;
        /// <summary>Maximum number of boundary triangles allocated.</summary>
        public int MaxBoundaryTriangles = 1 << 25;
        /// <summary>Maximum characters accepted per line.</summary>
        public int MaxLineLength = 4096;
        /// <summary>When false (default), NaN and infinite vertex coordinates fail with <see cref="TetMeshReadStatus.BadValue"/>.</summary>
        public bool AllowNonFiniteCoordinates = false;
    }

    /// <summary>Structured result returned by <see cref="TetMeshReader"/> without throwing on malformed input.</summary>
    public struct TetMeshReadResult
    {
        public TetMeshReadStatus Status;
        /// <summary>Diagnostic message on failure (empty string on <see cref="TetMeshReadStatus.Ok"/>).</summary>
        public string Message;
        /// <summary>Parsed mesh on success; null on failure.</summary>
        public TetMesh3 Mesh;
        /// <summary>Per-tetrahedron reference/region tag (0 when unmarked), aligned with <c>Mesh.Tets</c>.</summary>
        public int[] TetRefs;
        /// <summary>Per-boundary-triangle reference/marker tag (0 when unmarked), aligned with <c>Mesh.BoundaryTriangles</c>.</summary>
        public int[] BoundaryRefs;
        /// <summary>Format used to parse the input.</summary>
        public TetMeshWriter.Format Format;
        public bool Ok { get { return Status == TetMeshReadStatus.Ok; } }

        public static TetMeshReadResult Fail(TetMeshReadStatus status, string message, TetMeshWriter.Format format = TetMeshWriter.Format.Medit)
        {
            return new TetMeshReadResult { Status = status, Message = message ?? "", Format = format };
        }
    }

    /// <summary>
    /// Clean-room ASCII readers for the four tetrahedral mesh formats written by <see cref="TetMeshWriter"/>:
    /// Medit / libMeshb <c>.mesh</c> (v2, Dimension 3), Gmsh <c>.msh</c> 2.2 and 4.1 (ASCII), and VTK legacy
    /// <c>.vtk</c> (ASCII <c>UNSTRUCTURED_GRID</c>, including VTK 5.1 <c>OFFSETS</c>/<c>CONNECTIVITY</c> and
    /// <c>SCALARS</c> / <c>FIELD</c> cell refs named <c>ref</c>, <c>CellEntityIds</c>, or <c>gmsh:physical</c>).
    /// Returns structured <see cref="TetMeshReadResult"/> without throwing.
    /// Does not invoke exact orientation predicates; callers needing orientation certification should use <c>TetMeshQuality</c>.
    /// </summary>
    public static class TetMeshReader
    {
        static readonly char[] WS = { ' ', '\t', '\r' };

        /// <summary>Reads a tetrahedral mesh file; auto-detects Gmsh 2.2 vs 4.1 for <c>.msh</c>.</summary>
        public static TetMeshReadResult Read(string path, TetMeshReadOptions options = null, TetMeshWriter.Format? format = null)
        {
            if (string.IsNullOrEmpty(path))
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, "path is null or empty");
            if (options == null) options = new TetMeshReadOptions();

            TetMeshWriter.Format? fmt = format ?? TetMeshWriter.FormatOfExtension(path);
            if (!fmt.HasValue)
                return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "unknown tet mesh file extension (.mesh, .msh, .vtk): " + path);

            try {
                byte[] bytes = File.ReadAllBytes(path);
                if (!format.HasValue && fmt.Value == TetMeshWriter.Format.Msh41) {
                    using (var probe = new StreamReader(new MemoryStream(bytes), Encoding.UTF8, true)) {
                        TetMeshWriter.Format? detected = AutoDetectMshVersion(probe, options.MaxLineLength);
                        if (detected.HasValue) fmt = detected.Value;
                    }
                }
                return Read(bytes, fmt.Value, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, e.Message, fmt.Value);
            }
        }

        /// <summary>Reads a tetrahedral mesh from an in-memory UTF-8/ASCII byte array.</summary>
        public static TetMeshReadResult Read(byte[] bytes, TetMeshWriter.Format format, TetMeshReadOptions options = null)
        {
            if (bytes == null)
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, "bytes is null", format);
            if (options == null) options = new TetMeshReadOptions();
            try {
                using (var ms = new MemoryStream(bytes, false))
                using (var sr = new StreamReader(ms, Encoding.UTF8, true))
                    return Read(sr, format, options);
            } catch (Exception e) when (e is IOException || e is DecoderFallbackException || e is ArgumentException) {
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, e.Message, format);
            }
        }

        /// <summary>Reads a tetrahedral mesh from a <see cref="TextReader"/> in the specified <paramref name="format"/>.</summary>
        public static TetMeshReadResult Read(TextReader reader, TetMeshWriter.Format format, TetMeshReadOptions options = null)
        {
            if (reader == null)
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, "reader is null", format);
            if (options == null) options = new TetMeshReadOptions();
            if (options.MaxVertices < 0 || options.MaxTets < 0 || options.MaxBoundaryTriangles < 0 || options.MaxLineLength < 16)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid TetMeshReadOptions limits", format);

            try {
                switch (format) {
                    case TetMeshWriter.Format.Medit: return ReadMedit(reader, options);
                    case TetMeshWriter.Format.Msh22: return ReadMsh22(reader, options);
                    case TetMeshWriter.Format.Msh41: return ReadMsh41(reader, options);
                    case TetMeshWriter.Format.Vtk: return ReadVtk(reader, options);
                    default: return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "unsupported format: " + format, format);
                }
            } catch (Exception e) when (e is IOException || e is OutOfMemoryException) {
                return TetMeshReadResult.Fail(TetMeshReadStatus.IoError, e.Message, format);
            }
        }

        static TetMeshWriter.Format? AutoDetectMshVersion(TextReader reader, int maxLineLength)
        {
            for (int i = 0; i < 64; ++i) {
                if (!TryReadLine(reader, maxLineLength, out string line, out bool eof, out _)) return null;
                if (eof) return null;
                string s = line.Trim();
                if (s == "$MeshFormat") {
                    if (!TryReadLine(reader, maxLineLength, out string verLine, out bool eof2, out _)) return null;
                    if (eof2) return null;
                    string[] tok = SplitTokens(verLine);
                    if (tok.Length > 0 && tok[0].StartsWith("2.", StringComparison.Ordinal)) return TetMeshWriter.Format.Msh22;
                    if (tok.Length > 0 && tok[0].StartsWith("4.", StringComparison.Ordinal)) return TetMeshWriter.Format.Msh41;
                    return null;
                }
            }
            return null;
        }

        // ---------------------------------------------------------------- Medit (.mesh v2 ASCII)

        static TetMeshReadResult ReadMedit(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Medit;
            bool sawVersion = false, sawDim = false, sawVertices = false;
            var mesh = new TetMesh3();
            var tetRefs = new List<int>();
            var triRefs = new List<int>();

            while (true) {
                if (!TryNextContentLine(r, opt.MaxLineLength, true, out string line, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) break;

                string[] tok = SplitTokens(line);
                if (tok.Length == 0) continue;
                string kw = tok[0];

                if (kw == "MeshVersionFormatted") {
                    string verStr = tok.Length >= 2 ? tok[1] : NextTokenLine(r, opt.MaxLineLength, true, out err);
                    if (err != null) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (!TryParseInt(verStr, out int ver))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid MeshVersionFormatted value", fmt);
                    if (ver != 1 && ver != 2)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "unsupported Medit MeshVersionFormatted " + ver, fmt);
                    sawVersion = true;
                } else if (kw == "Dimension") {
                    string dimStr = tok.Length >= 2 ? tok[1] : NextTokenLine(r, opt.MaxLineLength, true, out err);
                    if (err != null) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (!TryParseInt(dimStr, out int dim))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid Dimension value", fmt);
                    if (dim != 3)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "only Dimension 3 Medit meshes are supported (got " + dim + ")", fmt);
                    sawDim = true;
                } else if (kw == "Vertices") {
                    if (!sawDim) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "Vertices section before Dimension", fmt);
                    if (!TryReadCount(r, opt.MaxLineLength, true, opt.MaxVertices, "Vertices", out int nv, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (sawVertices) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "duplicate Vertices section", fmt);
                    sawVertices = true;
                    mesh.Vertices = new List<Vector3d>(Math.Min(nv, 4096));
                    for (int i = 0; i < nv; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string vl, out bool veof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (veof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Vertices section", fmt);
                        string[] vt = SplitTokens(vl);
                        if (vt.Length < 3 || !TryParseCoord(vt[0], opt, out double x) || !TryParseCoord(vt[1], opt, out double y) || !TryParseCoord(vt[2], opt, out double z))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid vertex line " + i, fmt);
                        if (vt.Length >= 4 && !TryParseInt(vt[3], out _))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid vertex ref on line " + i, fmt);
                        mesh.Vertices.Add(new Vector3d(x, y, z));
                    }
                } else if (kw == "Triangles") {
                    if (!sawVertices) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "Triangles section before Vertices", fmt);
                    if (!TryReadCount(r, opt.MaxLineLength, true, opt.MaxBoundaryTriangles, "Triangles", out int nb, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    int nv = mesh.Vertices.Count;
                    for (int i = 0; i < nb; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string fl, out bool feof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (feof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Triangles section", fmt);
                        string[] ft = SplitTokens(fl);
                        if (ft.Length < 3 || !TryParseInt(ft[0], out int a) || !TryParseInt(ft[1], out int b) || !TryParseInt(ft[2], out int c))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid triangle line " + i, fmt);
                        int refId = 0;
                        if (ft.Length >= 4 && !TryParseInt(ft[3], out refId))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid triangle ref on line " + i, fmt);
                        a--; b--; c--;
                        if (!ValidTri(a, b, c, nv))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid triangle vertex index on triangle " + i, fmt);
                        mesh.BoundaryTriangles.Add(new Index3i(a, b, c));
                        triRefs.Add(refId);
                    }
                } else if (kw == "Tetrahedra") {
                    if (!sawVertices) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "Tetrahedra section before Vertices", fmt);
                    if (!TryReadCount(r, opt.MaxLineLength, true, opt.MaxTets, "Tetrahedra", out int nt, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    int nv = mesh.Vertices.Count;
                    for (int i = 0; i < nt; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string ql, out bool qeof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (qeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Tetrahedra section", fmt);
                        string[] qt = SplitTokens(ql);
                        if (qt.Length < 4 || !TryParseInt(qt[0], out int a) || !TryParseInt(qt[1], out int b) || !TryParseInt(qt[2], out int c) || !TryParseInt(qt[3], out int d))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid tetrahedron line " + i, fmt);
                        int refId = 0;
                        if (qt.Length >= 5 && !TryParseInt(qt[4], out refId))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid tetrahedron ref on line " + i, fmt);
                        a--; b--; c--; d--;
                        if (!ValidTet(a, b, c, d, nv))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid tetrahedron vertex index on tet " + i, fmt);
                        mesh.Tets.Add(new Index4i(a, b, c, d));
                        tetRefs.Add(refId);
                    }
                } else if (kw == "Edges" || kw == "Corners" || kw == "Ridges" || kw == "Normals" || kw == "Tangents" || kw == "RequiredVertices" || kw == "RequiredEdges" || kw == "RequiredTriangles") {
                    if (!TryReadCount(r, opt.MaxLineLength, true, Math.Max(opt.MaxVertices, opt.MaxTets), kw, out int skip, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    for (int i = 0; i < skip; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out _, out bool seof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (seof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated " + kw + " section", fmt);
                    }
                } else if (kw == "Hexahedra") {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "Medit hexahedron elements are not supported", fmt);
                } else if (kw == "End") {
                    break;
                } else {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "unknown Medit keyword: " + kw, fmt);
                }
            }

            if (!sawVersion || !sawDim || !sawVertices)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "missing required Medit header or Vertices section", fmt);
            if (mesh.Vertices.Count == 0 && mesh.Tets.Count == 0)
                return TetMeshReadResult.Fail(TetMeshReadStatus.EmptyInput, "Medit mesh has no vertices or tetrahedra", fmt);

            return new TetMeshReadResult {
                Status = TetMeshReadStatus.Ok,
                Message = "",
                Mesh = mesh,
                TetRefs = tetRefs.ToArray(),
                BoundaryRefs = triRefs.ToArray(),
                Format = fmt
            };
        }

        // ---------------------------------------------------------------- Gmsh 2.2 (ASCII)

        static TetMeshReadResult ReadMsh22(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Msh22;
            bool sawFormat = false, sawNodes = false, sawElements = false;
            var mesh = new TetMesh3();
            var nodeMap = new Dictionary<long, int>(PairKeys.Comparer);
            var tetRefs = new List<int>();
            var triRefs = new List<int>();

            while (true) {
                if (!TryNextContentLine(r, opt.MaxLineLength, false, out string line, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) break;

                string sec = line.Trim();
                if (sec == "$MeshFormat") {
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string fl, out bool feof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (feof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $MeshFormat", fmt);
                    string[] ft = SplitTokens(fl);
                    if (ft.Length < 3 || !ft[0].StartsWith("2.", StringComparison.Ordinal))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "expected Gmsh 2.2 format header", fmt);
                    if (!TryParseInt(ft[1], out int fileType) || fileType != 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "binary Gmsh .msh files are not supported", fmt);
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndMeshFormat", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawFormat = true;
                } else if (sec == "$Nodes") {
                    if (!sawFormat) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Nodes before $MeshFormat", fmt);
                    if (!TryReadCount(r, opt.MaxLineLength, false, opt.MaxVertices, "$Nodes", out int nv, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    for (int i = 0; i < nv; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out string nl, out bool neof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (neof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes", fmt);
                        string[] nt = SplitTokens(nl);
                        if (nt.Length < 4 || !TryParseLong(nt[0], out long tag) || !TryParseCoord(nt[1], opt, out double x) || !TryParseCoord(nt[2], opt, out double y) || !TryParseCoord(nt[3], opt, out double z))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid $Nodes line " + i, fmt);
                        if (nodeMap.ContainsKey(tag))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "duplicate node tag " + tag, fmt);
                        nodeMap[tag] = mesh.Vertices.Count;
                        mesh.Vertices.Add(new Vector3d(x, y, z));
                    }
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndNodes", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawNodes = true;
                } else if (sec == "$Elements") {
                    if (!sawNodes) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Elements before $Nodes", fmt);
                    long maxElems = (long)opt.MaxTets + opt.MaxBoundaryTriangles;
                    if (!TryReadCount(r, opt.MaxLineLength, false, (int)Math.Min(maxElems, int.MaxValue), "$Elements", out int ne, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    for (int i = 0; i < ne; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out string el, out bool eeof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Elements", fmt);
                        string[] et = SplitTokens(el);
                        if (et.Length < 3 || !TryParseInt(et[1], out int elemType) || !TryParseInt(et[2], out int numTags) || numTags < 0 || et.Length < 3 + numTags)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid $Elements line " + i, fmt);
                        int physTag = 0;
                        if (numTags >= 1 && !TryParseInt(et[3], out physTag))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid physical tag on element " + i, fmt);
                        int nodeStart = 3 + numTags;
                        if (elemType == 4) { // 4-node tetrahedron
                            if (mesh.Tets.Count >= opt.MaxTets)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "tetrahedron count exceeds MaxTets", fmt);
                            if (et.Length < nodeStart + 4)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "truncated tetrahedron element " + i, fmt);
                            if (!TryMapNode(et[nodeStart], nodeMap, out int a) || !TryMapNode(et[nodeStart + 1], nodeMap, out int b) ||
                                !TryMapNode(et[nodeStart + 2], nodeMap, out int c) || !TryMapNode(et[nodeStart + 3], nodeMap, out int d))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "unknown node tag in tetrahedron " + i, fmt);
                            if (!ValidTet(a, b, c, d, mesh.Vertices.Count))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "degenerate vertex indices in tetrahedron " + i, fmt);
                            mesh.Tets.Add(new Index4i(a, b, c, d));
                            tetRefs.Add(physTag);
                        } else if (elemType == 2) { // 3-node triangle
                            if (mesh.BoundaryTriangles.Count >= opt.MaxBoundaryTriangles)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "triangle count exceeds MaxBoundaryTriangles", fmt);
                            if (et.Length < nodeStart + 3)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "truncated triangle element " + i, fmt);
                            if (!TryMapNode(et[nodeStart], nodeMap, out int a) || !TryMapNode(et[nodeStart + 1], nodeMap, out int b) ||
                                !TryMapNode(et[nodeStart + 2], nodeMap, out int c))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "unknown node tag in triangle " + i, fmt);
                            if (!ValidTri(a, b, c, mesh.Vertices.Count))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "degenerate vertex indices in triangle " + i, fmt);
                            mesh.BoundaryTriangles.Add(new Index3i(a, b, c));
                            triRefs.Add(physTag);
                        } else if (elemType == 5 || elemType == 12 || elemType == 17) { // hexahedra (8/27/20-node)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "Gmsh hexahedron elements (type " + elemType + ") are not supported", fmt);
                        }
                    }
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndElements", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawElements = true;
                } else if (sec.StartsWith("$", StringComparison.Ordinal) && !sec.StartsWith("$End", StringComparison.Ordinal)) {
                    string endTag = "$End" + sec.Substring(1);
                    if (!SkipUntil(r, opt.MaxLineLength, endTag, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "unexpected Gmsh 2.2 token: " + sec, fmt);
                }
            }

            if (!sawFormat || !sawNodes || !sawElements)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "missing required Gmsh 2.2 section", fmt);
            if (mesh.Vertices.Count == 0 && mesh.Tets.Count == 0)
                return TetMeshReadResult.Fail(TetMeshReadStatus.EmptyInput, "Gmsh 2.2 mesh has no vertices or tetrahedra", fmt);

            return new TetMeshReadResult {
                Status = TetMeshReadStatus.Ok,
                Message = "",
                Mesh = mesh,
                TetRefs = tetRefs.ToArray(),
                BoundaryRefs = triRefs.ToArray(),
                Format = fmt
            };
        }

        // ---------------------------------------------------------------- Gmsh 4.1 (ASCII)

        static TetMeshReadResult ReadMsh41(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Msh41;
            bool sawFormat = false, sawNodes = false, sawElements = false;
            var mesh = new TetMesh3();
            var nodeMap = new Dictionary<long, int>(PairKeys.Comparer);
            var surfEntityToPhys = new Dictionary<int, int>();
            var volEntityToPhys = new Dictionary<int, int>();
            var tetRefs = new List<int>();
            var triRefs = new List<int>();

            while (true) {
                if (!TryNextContentLine(r, opt.MaxLineLength, false, out string line, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) break;

                string sec = line.Trim();
                if (sec == "$MeshFormat") {
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string fl, out bool feof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (feof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $MeshFormat", fmt);
                    string[] ft = SplitTokens(fl);
                    if (ft.Length < 3 || !ft[0].StartsWith("4.", StringComparison.Ordinal))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "expected Gmsh 4.1 format header", fmt);
                    if (!TryParseInt(ft[1], out int fileType) || fileType != 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "binary Gmsh .msh files are not supported", fmt);
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndMeshFormat", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawFormat = true;
                } else if (sec == "$Entities") {
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string hl, out bool heof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (heof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Entities header", fmt);
                    string[] ht = SplitTokens(hl);
                    if (ht.Length < 4 || !TryParseInt(ht[0], out int nP) || !TryParseInt(ht[1], out int nC) || !TryParseInt(ht[2], out int nS) || !TryParseInt(ht[3], out int nV) ||
                        nP < 0 || nC < 0 || nS < 0 || nV < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Entities counts", fmt);
                    long maxEnt = (long)opt.MaxVertices + opt.MaxTets;
                    if ((long)nP + nC + nS + nV > maxEnt)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Entities count exceeds limits", fmt);

                    for (int i = 0; i < nP + nC; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out _, out bool eeof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Entities", fmt);
                    }
                    for (int i = 0; i < nS; ++i) {
                        if (!TryParseEntityLine(r, opt.MaxLineLength, out int tag, out int phys, out TetMeshReadStatus st, out err))
                            return TetMeshReadResult.Fail(st, err, fmt);
                        surfEntityToPhys[tag] = phys;
                    }
                    for (int i = 0; i < nV; ++i) {
                        if (!TryParseEntityLine(r, opt.MaxLineLength, out int tag, out int phys, out TetMeshReadStatus st, out err))
                            return TetMeshReadResult.Fail(st, err, fmt);
                        volEntityToPhys[tag] = phys;
                    }
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndEntities", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else if (sec == "$Nodes") {
                    if (!sawFormat) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Nodes before $MeshFormat", fmt);
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string hl, out bool heof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (heof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes header", fmt);
                    string[] ht = SplitTokens(hl);
                    if (ht.Length < 4 || !TryParseInt(ht[0], out int numBlocks) || !TryParseInt(ht[1], out int numNodes) || numBlocks < 0 || numNodes < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Nodes header", fmt);
                    if (numNodes > opt.MaxVertices)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Nodes count exceeds MaxVertices", fmt);
                    int nodesRead = 0;
                    for (int bi = 0; bi < numBlocks; ++bi) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out string bl, out bool beof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (beof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes block header", fmt);
                        string[] bt = SplitTokens(bl);
                        if (bt.Length < 4 || !TryParseInt(bt[2], out int parametric) || !TryParseInt(bt[3], out int countInBlock) || countInBlock < 0)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Nodes block header", fmt);
                        if (parametric != 0)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "parametric Gmsh 4.1 nodes are not supported", fmt);
                        if (nodesRead + (long)countInBlock > numNodes || nodesRead + (long)countInBlock > opt.MaxVertices)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Nodes block exceeds declared node count", fmt);

                        var tags = new long[countInBlock];
                        for (int i = 0; i < countInBlock; ++i) {
                            if (!TryNextContentLine(r, opt.MaxLineLength, false, out string tl, out bool teof, out err))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (teof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes tag list", fmt);
                            if (!TryParseLong(tl.Trim(), out tags[i]))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid node tag in $Nodes block", fmt);
                        }
                        for (int i = 0; i < countInBlock; ++i) {
                            if (!TryNextContentLine(r, opt.MaxLineLength, false, out string cl, out bool ceof, out err))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (ceof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes coordinate list", fmt);
                            string[] ct = SplitTokens(cl);
                            if (ct.Length < 3 || !TryParseCoord(ct[0], opt, out double x) || !TryParseCoord(ct[1], opt, out double y) || !TryParseCoord(ct[2], opt, out double z))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid node coordinate in $Nodes block", fmt);
                            if (nodeMap.ContainsKey(tags[i]))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "duplicate node tag " + tags[i], fmt);
                            nodeMap[tags[i]] = mesh.Vertices.Count;
                            mesh.Vertices.Add(new Vector3d(x, y, z));
                        }
                        nodesRead += countInBlock;
                    }
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndNodes", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawNodes = true;
                } else if (sec == "$Elements") {
                    if (!sawNodes) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Elements before $Nodes", fmt);
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string hl, out bool heof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (heof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Elements header", fmt);
                    string[] ht = SplitTokens(hl);
                    if (ht.Length < 4 || !TryParseInt(ht[0], out int numBlocks) || !TryParseInt(ht[1], out int numElems) || numBlocks < 0 || numElems < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Elements header", fmt);
                    long maxElems = (long)opt.MaxTets + opt.MaxBoundaryTriangles;
                    if (numElems > maxElems)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Elements count exceeds limits", fmt);

                    for (int bi = 0; bi < numBlocks; ++bi) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out string bl, out bool beof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (beof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Elements block header", fmt);
                        string[] bt = SplitTokens(bl);
                        if (bt.Length < 4 || !TryParseInt(bt[0], out int entDim) || !TryParseInt(bt[1], out int entTag) ||
                            !TryParseInt(bt[2], out int elemType) || !TryParseInt(bt[3], out int countInBlock) || countInBlock < 0)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Elements block header", fmt);

                        if (elemType == 4 && entDim == 3) {
                            if (mesh.Tets.Count + (long)countInBlock > opt.MaxTets)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "tetrahedron count exceeds MaxTets", fmt);
                            int refId = volEntityToPhys.TryGetValue(entTag, out int p) ? p : 0;
                            for (int i = 0; i < countInBlock; ++i) {
                                if (!TryNextContentLine(r, opt.MaxLineLength, false, out string el, out bool eeof, out err))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated tetrahedron block", fmt);
                                string[] et = SplitTokens(el);
                                if (et.Length < 5 || !TryMapNode(et[1], nodeMap, out int a) || !TryMapNode(et[2], nodeMap, out int b) ||
                                    !TryMapNode(et[3], nodeMap, out int c) || !TryMapNode(et[4], nodeMap, out int d))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid tetrahedron element in block " + bi, fmt);
                                if (!ValidTet(a, b, c, d, mesh.Vertices.Count))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "degenerate vertex indices in tetrahedron", fmt);
                                mesh.Tets.Add(new Index4i(a, b, c, d));
                                tetRefs.Add(refId);
                            }
                        } else if (elemType == 2 && entDim == 2) {
                            if (mesh.BoundaryTriangles.Count + (long)countInBlock > opt.MaxBoundaryTriangles)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "triangle count exceeds MaxBoundaryTriangles", fmt);
                            int refId = surfEntityToPhys.TryGetValue(entTag, out int p) ? p : 0;
                            for (int i = 0; i < countInBlock; ++i) {
                                if (!TryNextContentLine(r, opt.MaxLineLength, false, out string el, out bool eeof, out err))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated triangle block", fmt);
                                string[] et = SplitTokens(el);
                                if (et.Length < 4 || !TryMapNode(et[1], nodeMap, out int a) || !TryMapNode(et[2], nodeMap, out int b) ||
                                    !TryMapNode(et[3], nodeMap, out int c))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid triangle element in block " + bi, fmt);
                                if (!ValidTri(a, b, c, mesh.Vertices.Count))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "degenerate vertex indices in triangle", fmt);
                                mesh.BoundaryTriangles.Add(new Index3i(a, b, c));
                                triRefs.Add(refId);
                            }
                        } else if ((elemType == 5 || elemType == 12 || elemType == 17) && countInBlock > 0) { // hexahedra (8/27/20-node)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "Gmsh 4.1 hexahedron elements (type " + elemType + ") are not supported", fmt);
                        } else {
                            for (int i = 0; i < countInBlock; ++i) {
                                if (!TryNextContentLine(r, opt.MaxLineLength, false, out _, out bool eeof, out err))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated element block", fmt);
                            }
                        }
                    }
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndElements", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawElements = true;
                } else if (sec.StartsWith("$", StringComparison.Ordinal) && !sec.StartsWith("$End", StringComparison.Ordinal)) {
                    string endTag = "$End" + sec.Substring(1);
                    if (!SkipUntil(r, opt.MaxLineLength, endTag, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "unexpected Gmsh 4.1 token: " + sec, fmt);
                }
            }

            if (!sawFormat || !sawNodes || !sawElements)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "missing required Gmsh 4.1 section", fmt);
            if (mesh.Vertices.Count == 0 && mesh.Tets.Count == 0)
                return TetMeshReadResult.Fail(TetMeshReadStatus.EmptyInput, "Gmsh 4.1 mesh has no vertices or tetrahedra", fmt);

            return new TetMeshReadResult {
                Status = TetMeshReadStatus.Ok,
                Message = "",
                Mesh = mesh,
                TetRefs = tetRefs.ToArray(),
                BoundaryRefs = triRefs.ToArray(),
                Format = fmt
            };
        }

        static bool TryParseEntityLine(TextReader r, int maxLen, out int entTag, out int physTag, out TetMeshReadStatus st, out string err)
        {
            entTag = 0; physTag = 0; st = TetMeshReadStatus.BadValue;
            if (!TryNextContentLine(r, maxLen, false, out string line, out bool eof, out err)) {
                st = TetMeshReadStatus.TooLarge;
                return false;
            }
            if (eof) { st = TetMeshReadStatus.Truncated; err = "truncated $Entities entry"; return false; }
            string[] tok = SplitTokens(line);
            // tag minX minY minZ maxX maxY maxZ numPhysicalTags [physicalTag ...] numBoundingEntities ...
            if (tok.Length < 8 || !TryParseInt(tok[0], out entTag) || !TryParseInt(tok[7], out int numPhys) || numPhys < 0 || tok.Length < 8 + numPhys) {
                err = "invalid $Entities line";
                return false;
            }
            if (numPhys >= 1 && !TryParseInt(tok[8], out physTag)) {
                err = "invalid physical tag in $Entities";
                return false;
            }
            return true;
        }

        // ---------------------------------------------------------------- VTK legacy ASCII UNSTRUCTURED_GRID

        static TetMeshReadResult ReadVtk(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Vtk;
            if (!TryReadLine(r, opt.MaxLineLength, out string magic, out bool eof, out string err))
                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
            if (eof || !magic.TrimStart().StartsWith("# vtk DataFile", StringComparison.Ordinal))
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "missing VTK DataFile header", fmt);

            // Title line
            if (!TryReadLine(r, opt.MaxLineLength, out _, out eof, out err))
                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "missing VTK title line", fmt);

            // Encoding line
            if (!TryNextContentLine(r, opt.MaxLineLength, false, out string encLine, out eof, out err))
                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "missing VTK encoding line", fmt);
            string enc = encLine.Trim().ToUpperInvariant();
            if (enc != "ASCII")
                return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "only ASCII VTK files are supported (got " + enc + ")", fmt);

            // DATASET line
            if (!TryNextContentLine(r, opt.MaxLineLength, false, out string dsLine, out eof, out err))
                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "missing VTK DATASET line", fmt);
            string[] dsTok = SplitTokens(dsLine);
            if (dsTok.Length < 2 || !string.Equals(dsTok[0], "DATASET", StringComparison.OrdinalIgnoreCase))
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "expected VTK DATASET line", fmt);
            if (!string.Equals(dsTok[1], "UNSTRUCTURED_GRID", StringComparison.OrdinalIgnoreCase))
                return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "only VTK UNSTRUCTURED_GRID is supported", fmt);

            // VTK legacy ASCII data sections are free-form whitespace-separated token streams
            // (meshio writes all POINTS on one line and one integer per line in CELLS; ParaView wraps 9 floats/line).
            var tr = new VtkTokenReader(r, Math.Min(opt.MaxLineLength, 1024));
            var mesh = new TetMesh3();
            var rawCells = new List<int[]>();
            int[] cellTypes = null;
            int[] cellRefs = null;
            bool sawPoints = false, sawCells = false, sawTypes = false;

            while (true) {
                if (!tr.TryRead(out string kwTok, out eof, out err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) break;

                string kw = kwTok.ToUpperInvariant();

                if (kw == "POINTS") {
                    if (!tr.TryRead(out string nvTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK POINTS header", fmt);
                    if (!tr.TryRead(out _, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // dataType
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK POINTS dataType", fmt);
                    if (!TryParseInt(nvTok, out int nv) || nv < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK POINTS header", fmt);
                    if (nv > opt.MaxVertices)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "VTK POINTS exceeds MaxVertices", fmt);
                    mesh.Vertices = new List<Vector3d>(Math.Min(nv, 4096));
                    for (int i = 0; i < nv; ++i) {
                        if (!tr.TryRead(out string xt, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK POINTS", fmt);
                        if (!tr.TryRead(out string yt, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK POINTS", fmt);
                        if (!tr.TryRead(out string zt, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK POINTS", fmt);
                        if (!TryParseCoord(xt, opt, out double x) || !TryParseCoord(yt, opt, out double y) || !TryParseCoord(zt, opt, out double z))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK point " + i, fmt);
                        mesh.Vertices.Add(new Vector3d(x, y, z));
                    }
                    sawPoints = true;
                } else if (kw == "CELLS") {
                    if (!sawPoints) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELLS before POINTS", fmt);
                    long maxCells = (long)opt.MaxTets + opt.MaxBoundaryTriangles;
                    if (!tr.TryRead(out string n1Tok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELLS header", fmt);
                    if (!tr.TryRead(out string n2Tok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELLS header", fmt);
                    if (!TryParseInt(n1Tok, out int n1) || !TryParseInt(n2Tok, out int n2) || n1 < 0 || n2 < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK CELLS header", fmt);

                    if (!tr.TryRead(out string nextTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (!eof && string.Equals(nextTok, "OFFSETS", StringComparison.OrdinalIgnoreCase)) {
                        // VTK 5.1 layout: CELLS (numCells+1) numConnectivity, OFFSETS <type>, ..., CONNECTIVITY <type>, ...
                        if (n1 < 1) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK 5.1 OFFSETS count", fmt);
                        int nc51 = n1 - 1;
                        if (nc51 > maxCells)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "VTK CELLS exceeds limits", fmt);
                        long maxConn = Math.Min(int.MaxValue / 4L, Math.Max(1024L, maxCells * 32L));
                        if (n2 > maxConn)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "VTK CONNECTIVITY size exceeds limits", fmt);

                        if (!tr.TryRead(out _, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // offset type
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK OFFSETS type", fmt);
                        var offsets = new List<int>(Math.Min(n1, 4096));
                        for (int i = 0; i < n1; ++i) {
                            if (!tr.TryRead(out string ot, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK OFFSETS", fmt);
                            if (!TryParseInt(ot, out int off) || off < 0 || off > n2)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK offset at " + i, fmt);
                            if (i > 0 && off < offsets[i - 1])
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "non-monotonic VTK offsets at " + i, fmt);
                            offsets.Add(off);
                        }
                        if (offsets[0] != 0 || offsets[n1 - 1] != n2)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "VTK OFFSETS do not span CONNECTIVITY", fmt);

                        if (!tr.TryRead(out string connKw, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof || !string.Equals(connKw, "CONNECTIVITY", StringComparison.OrdinalIgnoreCase))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "expected VTK CONNECTIVITY after OFFSETS", fmt);
                        if (!tr.TryRead(out _, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // connectivity type
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CONNECTIVITY type", fmt);

                        var conn = new List<int>(Math.Min(n2, 4096));
                        for (int i = 0; i < n2; ++i) {
                            if (!tr.TryRead(out string ct, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CONNECTIVITY", fmt);
                            if (!TryParseInt(ct, out int cid))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK connectivity index at " + i, fmt);
                            conn.Add(cid);
                        }

                        rawCells = new List<int[]>(Math.Min(nc51, 4096));
                        for (int i = 0; i < nc51; ++i) {
                            int start = offsets[i];
                            int len = offsets[i + 1] - start;
                            var ids = new int[len];
                            for (int j = 0; j < len; ++j) ids[j] = conn[start + j];
                            rawCells.Add(ids);
                        }
                    } else {
                        // VTK 1.0 - 4.2 layout: CELLS numCells totalIntCount, repeated <k> <i0> ... <i_{k-1}>
                        if (!eof) tr.Unread(nextTok);
                        int nc = n1;
                        if (nc > maxCells)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "VTK CELLS exceeds limits", fmt);
                        rawCells = new List<int[]>(Math.Min(nc, 4096));
                        long used = 0;
                        for (int i = 0; i < nc; ++i) {
                            if (!tr.TryRead(out string kt, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELLS", fmt);
                            if (!TryParseInt(kt, out int k) || k < 0)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK cell count on cell " + i, fmt);
                            if (k > 65536 || used + 1 + k > n2)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "VTK cell size exceeds CELLS header count on cell " + i, fmt);
                            var idsList = new List<int>(Math.Min(k, 64));
                            for (int j = 0; j < k; ++j) {
                                if (!tr.TryRead(out string it, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELLS", fmt);
                                if (!TryParseInt(it, out int id))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK cell index on cell " + i, fmt);
                                idsList.Add(id);
                            }
                            used += 1 + k;
                            rawCells.Add(idsList.ToArray());
                        }
                    }
                    sawCells = true;
                } else if (kw == "CELL_TYPES") {
                    if (!sawCells) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELL_TYPES before CELLS", fmt);
                    if (!tr.TryRead(out string ncTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELL_TYPES header", fmt);
                    if (!TryParseInt(ncTok, out int nc) || nc != rawCells.Count)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELL_TYPES count does not match CELLS", fmt);
                    cellTypes = new int[nc];
                    for (int i = 0; i < nc; ++i) {
                        if (!tr.TryRead(out string tt, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELL_TYPES", fmt);
                        if (!TryParseInt(tt, out cellTypes[i]))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK cell type " + i, fmt);
                    }
                    sawTypes = true;
                } else if (kw == "CELL_DATA") {
                    if (!sawTypes) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELL_DATA before CELL_TYPES", fmt);
                    if (!tr.TryRead(out string ncTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELL_DATA header", fmt);
                    if (!TryParseInt(ncTok, out int nc) || nc != rawCells.Count)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELL_DATA count does not match CELLS", fmt);

                    TetMeshReadResult? cdFail = ReadVtkCellData(tr, nc, ref cellRefs, fmt);
                    if (cdFail.HasValue) return cdFail.Value;
                } else if (kw == "POINT_DATA") {
                    break;
                }
            }

            if (!sawPoints || !sawCells || !sawTypes)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "missing required VTK POINTS, CELLS, or CELL_TYPES section", fmt);
            if (mesh.Vertices.Count == 0 && rawCells.Count == 0)
                return TetMeshReadResult.Fail(TetMeshReadStatus.EmptyInput, "VTK mesh has no points or cells", fmt);

            int nvCount = mesh.Vertices.Count;
            var tetRefs = new List<int>();
            var triRefs = new List<int>();
            for (int i = 0; i < rawCells.Count; ++i) {
                int[] ids = rawCells[i];
                int refId = cellRefs != null ? cellRefs[i] : 0;
                if (cellTypes[i] == 10) { // VTK_TETRA
                    if (ids.Length != 4 || !ValidTet(ids[0], ids[1], ids[2], ids[3], nvCount))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid VTK_TETRA cell " + i, fmt);
                    if (mesh.Tets.Count >= opt.MaxTets)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "tetrahedron count exceeds MaxTets", fmt);
                    mesh.Tets.Add(new Index4i(ids[0], ids[1], ids[2], ids[3]));
                    tetRefs.Add(refId);
                } else if (cellTypes[i] == 5) { // VTK_TRIANGLE
                    if (ids.Length != 3 || !ValidTri(ids[0], ids[1], ids[2], nvCount))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.InvalidTopology, "invalid VTK_TRIANGLE cell " + i, fmt);
                    if (mesh.BoundaryTriangles.Count >= opt.MaxBoundaryTriangles)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "triangle count exceeds MaxBoundaryTriangles", fmt);
                    mesh.BoundaryTriangles.Add(new Index3i(ids[0], ids[1], ids[2]));
                    triRefs.Add(refId);
                } else if (cellTypes[i] == 11 || cellTypes[i] == 12 || cellTypes[i] == 25 || cellTypes[i] == 29) { // VTK_VOXEL / HEXAHEDRON / QUADRATIC / TRIQUADRATIC
                    return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "VTK hexahedron cells (type " + cellTypes[i] + ") are not supported", fmt);
                }
            }

            return new TetMeshReadResult {
                Status = TetMeshReadStatus.Ok,
                Message = "",
                Mesh = mesh,
                TetRefs = tetRefs.ToArray(),
                BoundaryRefs = triRefs.ToArray(),
                Format = fmt
            };
        }

        static TetMeshReadResult? ReadVtkCellData(VtkTokenReader tr, int nc, ref int[] cellRefs, TetMeshWriter.Format fmt)
        {
            while (true) {
                if (!tr.TryRead(out string kwTok, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return null;
                string kw = kwTok.ToUpperInvariant();

                if (kw == "POINT_DATA") {
                    tr.Unread(kwTok);
                    return null;
                } else if (kw == "SCALARS") {
                    if (!tr.TryRead(out string name, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK SCALARS header", fmt);
                    if (!tr.TryRead(out string dataType, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK SCALARS type", fmt);

                    int numComp = 1;
                    if (!tr.TryRead(out string maybeComp, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK SCALARS definition", fmt);
                    string ltKw = maybeComp;
                    if (!string.Equals(maybeComp, "LOOKUP_TABLE", StringComparison.OrdinalIgnoreCase)) {
                        if (!TryParseInt(maybeComp, out numComp) || numComp < 1 || numComp > 64)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK SCALARS numComp", fmt);
                        if (!tr.TryRead(out ltKw, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "missing VTK LOOKUP_TABLE", fmt);
                    }
                    if (!string.Equals(ltKw, "LOOKUP_TABLE", StringComparison.OrdinalIgnoreCase))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "expected VTK LOOKUP_TABLE", fmt);
                    if (!tr.TryRead(out _, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // tableName
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "missing VTK LOOKUP_TABLE name", fmt);

                    if (cellRefs == null && numComp == 1 && IsVtkCellRefName(name) && IsVtkIntType(dataType)) {
                        cellRefs = new int[nc];
                        for (int i = 0; i < nc; ++i) {
                            if (!tr.TryRead(out string rv, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK CELL_DATA refs", fmt);
                            if (!TryParseInt(rv, out cellRefs[i]))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK ref value " + i, fmt);
                        }
                    } else {
                        long skip = (long)nc * numComp;
                        TetMeshReadResult? skipFail = SkipVtkTokens(tr, skip, fmt, "VTK SCALARS");
                        if (skipFail.HasValue) return skipFail;
                    }
                } else if (kw == "FIELD") {
                    if (!tr.TryRead(out _, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // fieldName
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD header", fmt);
                    if (!tr.TryRead(out string numArrTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD count", fmt);
                    if (!TryParseInt(numArrTok, out int numArr) || numArr < 0 || numArr > 1024)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK FIELD array count", fmt);

                    long maxSkip = Math.Max((long)nc * 16L, 4096L);
                    for (int ai = 0; ai < numArr; ++ai) {
                        if (!tr.TryRead(out string arrName, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                        if (!tr.TryRead(out string compTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                        if (!tr.TryRead(out string tupTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                        if (!tr.TryRead(out string arrType, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);

                        if (!TryParseInt(compTok, out int numComp) || !TryParseInt(tupTok, out int numTuples) || numComp < 0 || numTuples < 0)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK FIELD array dimensions", fmt);
                        long count = (long)numComp * numTuples;
                        if (count > maxSkip)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "VTK FIELD array exceeds skip limit", fmt);

                        if (cellRefs == null && numComp == 1 && numTuples == nc && IsVtkCellRefName(arrName) && IsVtkIntType(arrType)) {
                            cellRefs = new int[nc];
                            for (int i = 0; i < nc; ++i) {
                                if (!tr.TryRead(out string rv, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD refs", fmt);
                                if (!TryParseInt(rv, out cellRefs[i]))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK ref value " + i, fmt);
                            }
                        } else {
                            TetMeshReadResult? skipFail = SkipVtkTokens(tr, count, fmt, "VTK FIELD");
                            if (skipFail.HasValue) return skipFail;
                        }
                    }
                } else if (kw == "VECTORS" || kw == "NORMALS") {
                    if (!tr.TryRead(out _, out eof, out err) || eof) return eof ? TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK " + kw, fmt) : TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (!tr.TryRead(out _, out eof, out err) || eof) return eof ? TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK " + kw, fmt) : TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    TetMeshReadResult? skipFail = SkipVtkTokens(tr, (long)nc * 3, fmt, "VTK " + kw);
                    if (skipFail.HasValue) return skipFail;
                } else if (kw == "TENSORS") {
                    if (!tr.TryRead(out _, out eof, out err) || eof) return eof ? TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK TENSORS", fmt) : TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (!tr.TryRead(out _, out eof, out err) || eof) return eof ? TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK TENSORS", fmt) : TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    TetMeshReadResult? skipFail = SkipVtkTokens(tr, (long)nc * 9, fmt, "VTK TENSORS");
                    if (skipFail.HasValue) return skipFail;
                } else {
                    return null;
                }
            }
        }

        static TetMeshReadResult? SkipVtkTokens(VtkTokenReader tr, long count, TetMeshWriter.Format fmt, string label)
        {
            for (long i = 0; i < count; ++i) {
                if (!tr.TryRead(out _, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof)
                    return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated " + label, fmt);
            }
            return null;
        }

        static bool IsVtkCellRefName(string name)
        {
            return string.Equals(name, "ref", StringComparison.OrdinalIgnoreCase)
                || string.Equals(name, "CellEntityIds", StringComparison.OrdinalIgnoreCase)
                || string.Equals(name, "gmsh:physical", StringComparison.OrdinalIgnoreCase);
        }

        static bool IsVtkIntType(string typeName)
        {
            switch (typeName.ToLowerInvariant()) {
                case "int":
                case "long":
                case "short":
                case "char":
                case "unsigned_int":
                case "unsigned_long":
                case "unsigned_short":
                case "unsigned_char":
                case "vtktypeint8":
                case "vtktypeint16":
                case "vtktypeint32":
                case "vtktypeint64":
                case "vtktypeuint8":
                case "vtktypeuint16":
                case "vtktypeuint32":
                case "vtktypeuint64":
                    return true;
                default:
                    return false;
            }
        }

        sealed class VtkTokenReader
        {
            readonly TextReader r;
            readonly int maxTokenLen;
            readonly StringBuilder sb = new StringBuilder(64);
            string pushback;

            public VtkTokenReader(TextReader reader, int maxTokenLength)
            {
                r = reader;
                maxTokenLen = Math.Max(16, maxTokenLength);
            }

            public void Unread(string token) => pushback = token;

            public bool TryRead(out string token, out bool eof, out string err)
            {
                if (pushback != null) {
                    token = pushback;
                    pushback = null;
                    eof = false;
                    err = null;
                    return true;
                }
                sb.Clear();
                eof = false;
                err = null;
                int ch;
                while ((ch = r.Read()) != -1) {
                    if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
                        if (sb.Length > 0) {
                            token = sb.ToString();
                            return true;
                        }
                        continue;
                    }
                    if (sb.Length >= maxTokenLen) {
                        token = null;
                        err = "VTK token exceeds maximum length (" + maxTokenLen + ")";
                        return false;
                    }
                    sb.Append((char)ch);
                }
                if (sb.Length == 0) {
                    token = null;
                    eof = true;
                    return true;
                }
                token = sb.ToString();
                return true;
            }
        }

        // ---------------------------------------------------------------- Helpers

        static bool ValidTri(int a, int b, int c, int nv)
        {
            return a >= 0 && b >= 0 && c >= 0 && a < nv && b < nv && c < nv && a != b && b != c && a != c;
        }

        static bool ValidTet(int a, int b, int c, int d, int nv)
        {
            return a >= 0 && b >= 0 && c >= 0 && d >= 0 && a < nv && b < nv && c < nv && d < nv &&
                a != b && a != c && a != d && b != c && b != d && c != d;
        }

        static bool TryMapNode(string token, Dictionary<long, int> map, out int idx)
        {
            idx = -1;
            return TryParseLong(token, out long tag) && map.TryGetValue(tag, out idx);
        }

        static bool TryParseInt(string s, out int value) =>
            int.TryParse(s, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);

        static bool TryParseLong(string s, out long value) =>
            long.TryParse(s, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);

        static bool TryParseCoord(string s, TetMeshReadOptions opt, out double value)
        {
            if (!MeshIOUtil.TryParseDouble(s, out value)) return false;
            if (!opt.AllowNonFiniteCoordinates && (double.IsNaN(value) || double.IsInfinity(value))) return false;
            return true;
        }

        static string[] SplitTokens(string line) =>
            line.Split(WS, StringSplitOptions.RemoveEmptyEntries);

        static bool TryReadLine(TextReader r, int maxLen, out string line, out bool eof, out string err)
        {
            var sb = new StringBuilder();
            eof = false;
            err = null;
            int ch;
            while ((ch = r.Read()) != -1) {
                if (ch == '\n') {
                    if (sb.Length > 0 && sb[sb.Length - 1] == '\r') sb.Length--;
                    line = sb.ToString();
                    return true;
                }
                if (sb.Length >= maxLen) {
                    line = null;
                    err = "line exceeds MaxLineLength (" + maxLen + ")";
                    return false;
                }
                sb.Append((char)ch);
            }
            if (sb.Length == 0) {
                line = null;
                eof = true;
                return true;
            }
            if (sb[sb.Length - 1] == '\r') sb.Length--;
            line = sb.ToString();
            return true;
        }

        static bool TryNextContentLine(TextReader r, int maxLen, bool hashComments, out string line, out bool eof, out string err)
        {
            while (true) {
                if (!TryReadLine(r, maxLen, out line, out eof, out err)) return false;
                if (eof) return true;
                string trimmed = line.Trim();
                if (trimmed.Length == 0) continue;
                if (hashComments && trimmed[0] == '#') continue;
                line = trimmed;
                return true;
            }
        }

        static string NextTokenLine(TextReader r, int maxLen, bool hashComments, out string err)
        {
            if (!TryNextContentLine(r, maxLen, hashComments, out string line, out bool eof, out err)) return null;
            return eof ? "" : line;
        }

        static bool TryReadCount(TextReader r, int maxLen, bool hashComments, int limit, string label, out int count, out TetMeshReadStatus st, out string err)
        {
            count = 0;
            if (!TryNextContentLine(r, maxLen, hashComments, out string line, out bool eof, out err)) {
                st = TetMeshReadStatus.TooLarge;
                return false;
            }
            if (eof) { st = TetMeshReadStatus.Truncated; err = "missing count for " + label; return false; }
            if (!TryParseInt(line, out count) || count < 0) { st = TetMeshReadStatus.BadValue; err = "invalid count for " + label; return false; }
            if (count > limit) { st = TetMeshReadStatus.TooLarge; err = label + " count " + count + " exceeds limit " + limit; return false; }
            st = TetMeshReadStatus.Ok;
            err = null;
            return true;
        }

        static bool ExpectSectionEnd(TextReader r, int maxLen, string expected, out string err)
        {
            if (!TryNextContentLine(r, maxLen, false, out string line, out bool eof, out err)) return false;
            if (eof || line != expected) {
                err = "expected " + expected;
                return false;
            }
            err = null;
            return true;
        }

        static bool SkipUntil(TextReader r, int maxLen, string endTag, out string err)
        {
            while (true) {
                if (!TryNextContentLine(r, maxLen, false, out string line, out bool eof, out err)) return false;
                if (eof) { err = "missing " + endTag; return false; }
                if (line == endTag) { err = null; return true; }
            }
        }
    }
}
