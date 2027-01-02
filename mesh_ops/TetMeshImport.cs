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
        /// <summary>Maximum characters accepted per line. Gmsh 4 writes all surfaces around a volume on one line: some 600 of them need more than the default.</summary>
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
    /// Medit / libMeshb <c>.mesh</c> (v2, Dimension 3), Gmsh <c>.msh</c> 2.2, 4.1 and 4.2 (ASCII), and VTK legacy
    /// <c>.vtk</c> (ASCII <c>UNSTRUCTURED_GRID</c>, including VTK 5.1 <c>OFFSETS</c>/<c>CONNECTIVITY</c> and
    /// <c>SCALARS</c> / <c>FIELD</c> cell refs named <c>ref</c>, <c>CellEntityIds</c>, <c>gmsh:physical</c> or <c>medit:ref</c>, of an integer type).
    /// Returns structured <see cref="TetMeshReadResult"/> without throwing.
    /// Only 4-node tetrahedra and 3-node triangles are read; points and lines are left out. A file with any other surface or volume
    /// element (quadrilateral, prism, pyramid, hexahedron, second-order element) fails with <see cref="TetMeshReadStatus.UnsupportedFormat"/>:
    /// the mesh without them would have holes. An element in several Gmsh physical groups gets the first of their tags. A Medit file that
    /// ends between two sections without its <c>End</c> is read as far as it goes.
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
            while (true) { // $Comments of any length may come first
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
        }

        // ---------------------------------------------------------------- Medit (.mesh v2 ASCII)

        static TetMeshReadResult ReadMedit(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Medit;
            bool sawVersion = false, sawDim = false, sawVertices = false;
            var mesh = new TetMesh3();
            var tetRefs = new List<int>();
            var triRefs = new List<int>();
            var skippedCounts = new Dictionary<string, long>(StringComparer.Ordinal);

            string pending = null; // the line behind a skipped section
            while (true) {
                string line = pending, err = null;
                bool eof = false;
                pending = null;
                if (line == null && !TryNextContentLine(r, opt.MaxLineLength, true, out line, out eof, out err))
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
                    if (!TryReadMeditCount(r, opt.MaxLineLength, tok, opt.MaxVertices, "Vertices", out int nv, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (sawVertices) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "duplicate Vertices section", fmt);
                    sawVertices = true;
                    mesh.Vertices = new List<Vector3d>(Math.Min(nv, 4096));
                    for (int i = 0; i < nv; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string vl, out bool veof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (veof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Vertices section", fmt);
                        string[] vt = SplitTokens(vl);
                        if (vt.Length < 3 || vt.Length > 4 || !TryParseCoord(vt[0], opt, out double x) || !TryParseCoord(vt[1], opt, out double y) || !TryParseCoord(vt[2], opt, out double z))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid vertex line " + i, fmt);
                        if (vt.Length >= 4 && !TryParseInt(vt[3], out _))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid vertex ref on line " + i, fmt);
                        mesh.Vertices.Add(new Vector3d(x, y, z));
                    }
                } else if (kw == "Triangles") {
                    if (!sawVertices) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "Triangles section before Vertices", fmt);
                    if (!TryReadMeditCount(r, opt.MaxLineLength, tok, mesh.BoundaryTriangles.Count, opt.MaxBoundaryTriangles, "Triangles", out int nb, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    int nv = mesh.Vertices.Count;
                    for (int i = 0; i < nb; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string fl, out bool feof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (feof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Triangles section", fmt);
                        string[] ft = SplitTokens(fl);
                        if (ft.Length < 3 || ft.Length > 4 || !TryParseInt(ft[0], out int a) || !TryParseInt(ft[1], out int b) || !TryParseInt(ft[2], out int c))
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
                    if (!TryReadMeditCount(r, opt.MaxLineLength, tok, mesh.Tets.Count, opt.MaxTets, "Tetrahedra", out int nt, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    int nv = mesh.Vertices.Count;
                    for (int i = 0; i < nt; ++i) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string ql, out bool qeof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (qeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated Tetrahedra section", fmt);
                        string[] qt = SplitTokens(ql);
                        if (qt.Length < 4 || qt.Length > 5 || !TryParseInt(qt[0], out int a) || !TryParseInt(qt[1], out int b) || !TryParseInt(qt[2], out int c) || !TryParseInt(qt[3], out int d))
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
                } else if (IsSkippedMeditSection(kw, out int minValues, out int maxValues)) {
                    skippedCounts.TryGetValue(kw, out long seenSkip);
                    if (!TryReadMeditCount(r, opt.MaxLineLength, tok, seenSkip, Math.Max(opt.MaxVertices, opt.MaxTets), kw, out int skip, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    skippedCounts[kw] = seenSkip + skip;
                    // the entries may share lines, so the section goes on to the next keyword
                    long values = 0;
                    while (true) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, true, out string sl, out bool seof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (seof) break;
                        string[] items = SplitTokens(sl);
                        if (!MeshIOUtil.TryParseDouble(items[0], out _)) { pending = sl; break; }
                        foreach (string item in items)
                            if (!MeshIOUtil.TryParseDouble(item, out _))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid number in the " + kw + " section: " + item, fmt);
                        values += items.Length;
                    }
                    if (values < (long)skip * minValues)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated " + kw + " section", fmt);
                    if (values > (long)skip * maxValues)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "the " + kw + " section holds more than its count of " + skip, fmt);
                } else if (IsUnsupportedMeditElement(kw)) {
                    if (!TryReadMeditCount(r, opt.MaxLineLength, tok, int.MaxValue, kw, out int ne, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (ne > 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "Medit elements " + kw + " are not supported", fmt);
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

        /// <summary>Sections without surface or volume elements, which are not read, and the least and largest number of values of an entry.</summary>
        static bool IsSkippedMeditSection(string kw, out int minValues, out int maxValues)
        {
            switch (kw) {
                case "Corners":
                case "Ridges":
                case "RequiredVertices":
                case "RequiredEdges":
                case "RequiredTriangles":
                case "RequiredQuadrilaterals":
                case "RequiredTetrahedra":
                    minValues = maxValues = 1;
                    return true;
                case "NormalAtVertices":
                case "TangentAtVertices":
                    minValues = maxValues = 2;
                    return true;
                case "Normals":
                case "Tangents":
                case "NormalAtTriangleVertices":
                case "NormalAtQuadrilateralVertices":
                case "TangentAtEdges":
                    minValues = maxValues = 3;
                    return true;
                default:
                    bool edges = MeditBaseKeyword(kw) == "Edges";
                    minValues = !edges ? 0 : kw == "Edges" ? 2 : kw[kw.Length - 1] - '0' + 1; // an edge of order n has n + 1 vertices
                    maxValues = minValues + 1; // the reference may be missing, as in the other sections
                    return edges;
            }
        }

        static bool IsUnsupportedMeditElement(string kw)
        {
            string name = MeditBaseKeyword(kw);
            switch (name) {
                case "Quadrilaterals":
                case "Prisms":
                case "Pyramids":
                case "Hexahedra":
                case "Hexaedra": // the spelling of the Medit report
                    return true;
                case "Triangles":
                case "Tetrahedra":
                    return name != kw;
                default:
                    return false;
            }
        }

        /// <summary>The keyword without the order of the elements: Triangles for TrianglesP2, Hexahedra for HexahedraQ2.</summary>
        static string MeditBaseKeyword(string kw)
        {
            int n = kw.Length;
            return n > 2 && kw[n - 1] >= '0' && kw[n - 1] <= '9' && (kw[n - 2] == 'P' || kw[n - 2] == 'Q') ? kw.Substring(0, n - 2) : kw;
        }

        /// <summary>The count of a section: on the line of the keyword (<paramref name="tok"/>) or on the next one.</summary>
        static bool TryReadMeditCount(TextReader r, int maxLen, string[] tok, int limit, string label, out int count, out TetMeshReadStatus st, out string err)
        {
            return TryReadMeditCount(r, maxLen, tok, 0, limit, label, out count, out st, out err);
        }

        static bool TryReadMeditCount(TextReader r, int maxLen, string[] tok, long existing, long limit, string label, out int count, out TetMeshReadStatus st, out string err)
        {
            if (tok.Length == 1)
                return TryReadCount(r, maxLen, true, existing, limit, label, out count, out st, out err);
            if (tok.Length > 2) {
                count = 0; st = TetMeshReadStatus.BadValue; err = "more than a count on the line of " + label;
                return false;
            }
            return TryParseCount(tok[1], existing, limit, label, out count, out st, out err);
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
            long totalElems = 0;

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
                    if (!TryReadCount(r, opt.MaxLineLength, false, mesh.Vertices.Count, opt.MaxVertices, "$Nodes", out int nv, out TetMeshReadStatus st, out err))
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
                    if (!TryReadCount(r, opt.MaxLineLength, false, totalElems, maxElems, "$Elements", out int ne, out TetMeshReadStatus st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    totalElems += ne;
                    string[] kept = null; // the last element read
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
                        if (IsMsh22CopyForAnotherGroup(kept, et, numTags)) continue;
                        kept = et;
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
                        } else if (!IsGmshPointOrLine(elemType)) {
                            return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, UnsupportedGmshElement(elemType), fmt);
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

        /// <summary>
        /// Gmsh writes an element of an entity in several physical groups once per group, one after the other: the same line but for the
        /// number (0) and the physical tag (3), and with the nodes in another order if only one of the tags is negative. The first one is read, as from a
        /// 4.1 file.
        /// </summary>
        static bool IsMsh22CopyForAnotherGroup(string[] first, string[] et, int numTags)
        {
            if (first == null || et.Length != first.Length || numTags < 2 || et[3] == first[3])
                return false;
            for (int k = 1; k < 3 + numTags; ++k)
                if (k != 3 && et[k] != first[k]) return false;
            bool otherOrder = (et[3][0] == '-') != (first[3][0] == '-');
            for (int k = 3 + numTags; k < et.Length; ++k)
                if (otherOrder ? Array.IndexOf(et, first[k], 3 + numTags) < 0 : et[k] != first[k]) return false;
            return true;
        }

        /// <summary>Element types of dimension 0 and 1: the point and the lines of order 1 to 10.</summary>
        static bool IsGmshPointOrLine(int elemType)
        {
            switch (elemType) {
                case 15:
                case 1:
                case 8:
                case 26:
                case 27:
                case 28:
                case 62:
                case 63:
                case 64:
                case 65:
                case 66:
                    return true;
                default:
                    return false;
            }
        }

        static string UnsupportedGmshElement(int elemType)
        {
            return "Gmsh elements of type " + elemType + " are not supported, only 4-node tetrahedra (4) and 3-node triangles (2)";
        }

        // ---------------------------------------------------------------- Gmsh 4.1 and 4.2 (ASCII)

        static TetMeshReadResult ReadMsh41(TextReader r, TetMeshReadOptions opt)
        {
            const TetMeshWriter.Format fmt = TetMeshWriter.Format.Msh41;
            bool sawFormat = false, sawNodes = false, sawElements = false;
            var mesh = new TetMesh3();
            var nodeMap = new Dictionary<long, int>(PairKeys.Comparer);
            bool sawEntities = false, sawPartitioned = false;
            var surfEntityToPhys = new Dictionary<long, int>(PairKeys.Comparer);
            var volEntityToPhys = new Dictionary<long, int>(PairKeys.Comparer);
            var tetRefs = new List<int>();
            var triRefs = new List<int>();
            long totalElems = 0;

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
                    // 4.0 has another layout of the blocks; 4.2 (Gmsh 5) adds mesh edges, mesh faces and embedded entities to 4.1
                    if (ft.Length < 3 || (ft[0] != "4.1" && ft[0] != "4.2"))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "expected Gmsh 4.1 or 4.2 format header", fmt);
                    if (!TryParseInt(ft[1], out int fileType) || fileType != 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, "binary Gmsh .msh files are not supported", fmt);
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndMeshFormat", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    sawFormat = true;
                } else if ((sec == "$Entities" && (sawEntities || sawPartitioned || sawElements)) || (sec == "$PartitionedEntities" && (sawPartitioned || sawElements))) {
                    // the elements take their physical tags from these sections
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, sec + " twice or behind the section that needs it", fmt);
                } else if (sec == "$Entities") {
                    sawEntities = true;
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

                    if (!TrySkipLines(r, opt.MaxLineLength, nP + nC, "$Entities", out TetMeshReadStatus st, out err) ||
                        !TryReadEntityTags(r, opt.MaxLineLength, null, 2, nS, surfEntityToPhys, out st, out err) ||
                        !TryReadEntityTags(r, opt.MaxLineLength, null, 3, nV, volEntityToPhys, out st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndEntities", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else if (sec == "$PartitionedEntities") {
                    sawPartitioned = true;
                    // the element blocks of a partitioned mesh name these entities instead of those of $Entities
                    var surfParents = new Dictionary<long, int>(surfEntityToPhys, PairKeys.Comparer);
                    var volParents = new Dictionary<long, int>(volEntityToPhys, PairKeys.Comparer);
                    int maxEnt = (int)Math.Min((long)opt.MaxVertices + opt.MaxTets, int.MaxValue);
                    if (!TryReadCount(r, opt.MaxLineLength, false, int.MaxValue, "partitions", out _, out TetMeshReadStatus st, out err) ||
                        !TryReadCount(r, opt.MaxLineLength, false, maxEnt, "ghost entities", out int nGhost, out st, out err) ||
                        !TrySkipLines(r, opt.MaxLineLength, nGhost, "$PartitionedEntities", out st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string hl, out bool heof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (heof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $PartitionedEntities header", fmt);
                    string[] ht = SplitTokens(hl);
                    if (ht.Length < 4 || !TryParseInt(ht[0], out int nP) || !TryParseInt(ht[1], out int nC) || !TryParseInt(ht[2], out int nS) || !TryParseInt(ht[3], out int nV) ||
                        nP < 0 || nC < 0 || nS < 0 || nV < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $PartitionedEntities counts", fmt);
                    if ((long)nP + nC + nS + nV > maxEnt)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$PartitionedEntities count exceeds limits", fmt);
                    if (!TrySkipLines(r, opt.MaxLineLength, nP + nC, "$PartitionedEntities", out st, out err) ||
                        !TryReadEntityTags(r, opt.MaxLineLength, surfParents, 2, nS, surfEntityToPhys, out st, out err) ||
                        !TryReadEntityTags(r, opt.MaxLineLength, volParents, 3, nV, volEntityToPhys, out st, out err))
                        return TetMeshReadResult.Fail(st, err, fmt);
                    if (!ExpectSectionEnd(r, opt.MaxLineLength, "$EndPartitionedEntities", out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else if (sec == "$Nodes") {
                    if (!sawFormat) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Nodes before $MeshFormat", fmt);
                    if (!TryNextContentLine(r, opt.MaxLineLength, false, out string hl, out bool heof, out err))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (heof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes header", fmt);
                    string[] ht = SplitTokens(hl);
                    if (ht.Length < 4 || !TryParseInt(ht[0], out int numBlocks) || !TryParseInt(ht[1], out int numNodes) || numBlocks < 0 || numNodes < 0)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Nodes header", fmt);
                    if ((long)mesh.Vertices.Count + numNodes > opt.MaxVertices)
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
                        if (nodesRead + (long)countInBlock > numNodes || (long)mesh.Vertices.Count + countInBlock > opt.MaxVertices)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Nodes block exceeds declared node count", fmt);

                        var tags = new List<long>(Math.Min(countInBlock, 4096));
                        for (int i = 0; i < countInBlock; ++i) {
                            if (!TryNextContentLine(r, opt.MaxLineLength, false, out string tl, out bool teof, out err))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                            if (teof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Nodes tag list", fmt);
                            if (!TryParseLong(tl.Trim(), out long tag))
                                return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid node tag in $Nodes block", fmt);
                            tags.Add(tag);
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
                    if (nodesRead != numNodes)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Nodes declares " + numNodes + " nodes, its blocks hold " + nodesRead, fmt);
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
                    if (totalElems + numElems > maxElems)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Elements count exceeds limits", fmt);
                    long elemsRead = 0;

                    for (int bi = 0; bi < numBlocks; ++bi) {
                        if (!TryNextContentLine(r, opt.MaxLineLength, false, out string bl, out bool beof, out err))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (beof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated $Elements block header", fmt);
                        string[] bt = SplitTokens(bl);
                        if (bt.Length < 4 || !TryParseInt(bt[0], out int entDim) || !TryParseInt(bt[1], out int entTag) ||
                            !TryParseInt(bt[2], out int elemType) || !TryParseInt(bt[3], out int countInBlock) || countInBlock < 0)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid $Elements block header", fmt);

                        elemsRead += countInBlock;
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
                        } else if (!IsGmshPointOrLine(elemType) && countInBlock > 0) {
                            return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat, UnsupportedGmshElement(elemType) + " (block of dimension " + entDim + ")", fmt);
                        } else {
                            if (totalElems + elemsRead > maxElems)
                                return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, "$Elements count exceeds limits", fmt);
                            for (int i = 0; i < countInBlock; ++i) {
                                if (!TryNextContentLine(r, opt.MaxLineLength, false, out _, out bool eeof, out err))
                                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                                if (eeof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated element block", fmt);
                            }
                        }
                    }
                    if (elemsRead != numElems)
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "$Elements declares " + numElems + " elements, its blocks hold " + elemsRead, fmt);
                    totalElems += elemsRead;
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

        /// <summary>
        /// Reads the lines of <paramref name="n"/> surfaces (dim 2) or volumes (dim 3) and stores the first physical tag of each, 0 for none:
        /// tag [parentDim parentTag numPartitions partition ...] minX minY minZ maxX maxY maxZ numPhysicalTags [physicalTag ...] numBoundingEntities ...
        /// (the part in the first brackets for partitioned entities only). A partitioned entity without a physical tag takes that of its parent
        /// in <paramref name="parents"/> (null for $Entities).
        /// </summary>
        static bool TryReadEntityTags(TextReader r, int maxLen, Dictionary<long, int> parents, int dim, int n, Dictionary<long, int> tagToPhys, out TetMeshReadStatus st, out string err)
        {
            bool partitioned = parents != null;
            string section = partitioned ? "$PartitionedEntities" : "$Entities";
            err = null;
            for (int i = 0; i < n; ++i) {
                if (!TryNextContentLine(r, maxLen, false, out string line, out bool eof, out err)) {
                    st = TetMeshReadStatus.TooLarge;
                    return false;
                }
                if (eof) { st = TetMeshReadStatus.Truncated; err = "truncated " + section; return false; }
                st = TetMeshReadStatus.BadValue;
                err = "invalid " + section + " line";
                string[] tok = SplitTokens(line);
                int parentDim = -1, parentTag = 0, at = 1;
                if (!TryParseInt(tok[0], out int tag)) return false;
                if (partitioned) {
                    if (tok.Length < 4 || !TryParseInt(tok[1], out parentDim) || !TryParseInt(tok[2], out parentTag)) return false;
                    at = 3;
                    if (!TrySkipList(tok, ref at, out _)) return false;
                }
                at += 6;
                int firstPhys = at + 1;
                if (!TrySkipList(tok, ref at, out int numPhys)) return false;
                int phys = 0;
                if (numPhys >= 1 && !TryParseInt(tok[firstPhys], out phys)) return false;
                // the list of the bounding entities is not used, but it shows that the line has the layout above
                if (at < tok.Length && !TrySkipList(tok, ref at, out _)) return false;
                if (numPhys == 0 && parentDim == dim && parents.TryGetValue(parentTag, out int parentPhys))
                    phys = parentPhys;
                tagToPhys[tag] = phys;
            }
            st = TetMeshReadStatus.Ok;
            err = null;
            return true;
        }

        /// <summary>Moves <paramref name="at"/> from a count behind the values that it counts.</summary>
        static bool TrySkipList(string[] tok, ref int at, out int count)
        {
            count = 0;
            if (at >= tok.Length || !TryParseInt(tok[at], out count) || count < 0 || count > tok.Length - at - 1) return false;
            at += 1 + count;
            return true;
        }

        static bool TrySkipLines(TextReader r, int maxLen, int n, string section, out TetMeshReadStatus st, out string err)
        {
            err = null;
            for (int i = 0; i < n; ++i) {
                if (!TryNextContentLine(r, maxLen, false, out _, out bool eof, out err)) { st = TetMeshReadStatus.TooLarge; return false; }
                if (eof) { st = TetMeshReadStatus.Truncated; err = "truncated " + section; return false; }
            }
            st = TetMeshReadStatus.Ok;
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
            int components = 0; // of the last array, for the names in its METADATA
            bool sawPoints = false, sawCells = false, sawTypes = false;

            while (true) {
                if (!tr.TryRead(out string kwTok, out eof, out err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) break;

                string kw = kwTok.ToUpperInvariant();

                if ((kw == "POINTS" && sawPoints) || (kw == "CELLS" && sawCells) || (kw == "CELL_TYPES" && sawTypes))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "duplicate VTK " + kw + " section", fmt);

                if (kw == "POINTS") {
                    components = 3;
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
                        if (used != n2)
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK CELLS declares " + n2 + " values, its cells hold " + used, fmt);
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
                } else if (kw == "CELL_DATA" || kw == "POINT_DATA") { // in any order
                    bool ofCells = kw == "CELL_DATA";
                    if (ofCells ? !sawTypes : !sawPoints) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK " + kw + " before " + (ofCells ? "CELL_TYPES" : "POINTS"), fmt);
                    if (!tr.TryRead(out string nTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                    if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK " + kw + " header", fmt);
                    if (!TryParseInt(nTok, out int nd) || nd != (ofCells ? rawCells.Count : mesh.Vertices.Count))
                        return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "VTK " + kw + " count does not match " + (ofCells ? "CELLS" : "POINTS"), fmt);

                    TetMeshReadResult? dataFail = ReadVtkData(tr, nd, ofCells, ref cellRefs, fmt);
                    if (dataFail.HasValue) return dataFail.Value;
                } else if (kw == "METADATA") { // of the points or of the last array of a FIELD
                    if (!tr.TrySkipMetadata(components, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else if (kw == "FIELD") { // data of the whole mesh, eg the time
                    TetMeshReadResult? fieldFail = ReadVtkField(tr, 0, false, ref cellRefs, out components, fmt);
                    if (fieldFail.HasValue) return fieldFail.Value;
                } else {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "unexpected VTK keyword: " + kwTok, fmt);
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
                } else if (!IsVtkPointOrLine(cellTypes[i])) {
                    return TetMeshReadResult.Fail(TetMeshReadStatus.UnsupportedFormat,
                        "VTK cells of type " + cellTypes[i] + " are not supported, only tetrahedra (10) and triangles (5)", fmt);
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

        /// <summary>
        /// Reads the attributes behind CELL_DATA or POINT_DATA up to the next section. The first one with the name and type of cell refs goes to
        /// <paramref name="cellRefs"/> (of cells only), the others are skipped.
        /// </summary>
        static TetMeshReadResult? ReadVtkData(VtkTokenReader tr, int nc, bool ofCells, ref int[] cellRefs, TetMeshWriter.Format fmt)
        {
            int components = 1; // of the last array, for the names in its METADATA
            while (true) {
                if (!tr.TryRead(out string kwTok, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return null;
                string kw = kwTok.ToUpperInvariant();

                if (kw == "POINT_DATA" || kw == "CELL_DATA") {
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

                    components = numComp;
                    if (ofCells && cellRefs == null && numComp == 1 && IsVtkCellRefName(name) && IsVtkIntType(dataType)) {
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
                    TetMeshReadResult? fieldFail = ReadVtkField(tr, nc, ofCells, ref cellRefs, out components, fmt);
                    if (fieldFail.HasValue) return fieldFail;
                } else if (kw == "METADATA") {
                    if (!tr.TrySkipMetadata(components, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                } else {
                    TetMeshReadResult? skipFail = SkipVtkAttribute(tr, kw, nc, out components, fmt);
                    if (skipFail.HasValue) return skipFail;
                }
            }
        }

        /// <summary>Skips an attribute of <paramref name="n"/> points or cells that never holds the refs.</summary>
        static TetMeshReadResult? SkipVtkAttribute(VtkTokenReader tr, string kw, int n, out int components, TetMeshWriter.Format fmt)
        {
            int headerTokens;
            components = 0;
            switch (kw) {
                case "VECTORS": case "NORMALS": headerTokens = 2; components = 3; break;          // name type
                case "TENSORS": headerTokens = 2; components = 9; break;
                case "TENSORS6": headerTokens = 2; components = 6; break;
                case "GLOBAL_IDS": case "PEDIGREE_IDS": case "EDGE_FLAGS": headerTokens = 2; components = 1; break;
                case "COLOR_SCALARS": case "LOOKUP_TABLE": headerTokens = 2; break;               // name components; name rows
                case "TEXTURE_COORDINATES": headerTokens = 3; break;                              // name components type
                default: return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "unknown VTK attribute: " + kw, fmt);
            }
            var header = new string[headerTokens];
            for (int i = 0; i < headerTokens; ++i) {
                if (!tr.TryRead(out header[i], out bool eof, out string err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK " + kw, fmt);
            }
            long rows = n;
            if (components == 0) {
                if (!TryParseInt(header[1], out int size) || size < 0)
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK " + kw + " size", fmt);
                components = size;
                if (kw == "LOOKUP_TABLE") { rows = size; components = 4; } // red, green, blue, alpha
            }
            return SkipVtkValues(tr, rows * components, header[headerTokens - 1], fmt, "VTK " + kw);
        }

        /// <summary>Skips the values of an array: numbers, or for the types string, utf8_string and variant one line each, which may be empty.</summary>
        static TetMeshReadResult? SkipVtkValues(VtkTokenReader tr, long count, string type, TetMeshWriter.Format fmt, string label)
        {
            if (string.Equals(type, "string", StringComparison.OrdinalIgnoreCase) || string.Equals(type, "utf8_string", StringComparison.OrdinalIgnoreCase) || string.Equals(type, "variant", StringComparison.OrdinalIgnoreCase))
                return tr.TrySkipLines(count) ? (TetMeshReadResult?)null : TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated " + label, fmt);
            return SkipVtkTokens(tr, count, fmt, label);
        }

        /// <summary>Reads a FIELD behind its keyword; only one <paramref name="ofCells"/> (<paramref name="nc"/> of them) can hold the refs.</summary>
        static TetMeshReadResult? ReadVtkField(VtkTokenReader tr, int nc, bool ofCells, ref int[] cellRefs, out int components, TetMeshWriter.Format fmt)
        {
            components = 1; // of the last array, for the names in its METADATA
            if (!tr.TryRead(out _, out bool eof, out string err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt); // fieldName
            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD header", fmt);
            if (!tr.TryRead(out string numArrTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
            if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD count", fmt);
            if (!TryParseInt(numArrTok, out int numArr) || numArr < 0 || numArr > 1024)
                return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK FIELD array count", fmt);

            for (int ai = 0; ai < numArr; ++ai) {
                if (!tr.TryRead(out string arrName, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                if (arrName == "METADATA") { // of the array before
                    if (!tr.TrySkipMetadata(components, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, err, fmt);
                    --ai;
                    continue;
                }
                if (arrName == "NULL_ARRAY") continue; // stands for an array without data
                if (!tr.TryRead(out string compTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                if (!tr.TryRead(out string tupTok, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);
                if (!tr.TryRead(out string arrType, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD array header", fmt);

                if (!TryParseInt(compTok, out int numComp) || !TryParseInt(tupTok, out int numTuples) || numComp < 0 || numTuples < 0)
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadHeader, "invalid VTK FIELD array dimensions", fmt);
                long count = (long)numComp * numTuples;

                components = numComp;
                if (ofCells && cellRefs == null && numComp == 1 && numTuples == nc && IsVtkCellRefName(arrName) && IsVtkIntType(arrType)) {
                    cellRefs = new int[nc];
                    for (int i = 0; i < nc; ++i) {
                        if (!tr.TryRead(out string rv, out eof, out err)) return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                        if (eof) return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated VTK FIELD refs", fmt);
                        if (!TryParseInt(rv, out cellRefs[i]))
                            return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid VTK ref value " + i, fmt);
                    }
                } else {
                    TetMeshReadResult? skipFail = SkipVtkValues(tr, count, arrType, fmt, "VTK FIELD");
                    if (skipFail.HasValue) return skipFail;
                }
            }
            return null;
        }

        static TetMeshReadResult? SkipVtkTokens(VtkTokenReader tr, long count, TetMeshWriter.Format fmt, string label)
        {
            for (long i = 0; i < count; ++i) {
                if (!tr.TryRead(out string value, out bool eof, out string err))
                    return TetMeshReadResult.Fail(TetMeshReadStatus.TooLarge, err, fmt);
                if (eof)
                    return TetMeshReadResult.Fail(TetMeshReadStatus.Truncated, "truncated " + label, fmt);
                if (!LooksLikeNumber(value)) // the array is shorter than its header says, and this is the section behind it
                    return TetMeshReadResult.Fail(TetMeshReadStatus.BadValue, "invalid value in " + label + ": " + value, fmt);
            }
            return null;
        }

        /// <summary>True for numbers, also nan and inf in the spellings of the C libraries ("-nan(ind)", "1.#INF"); false for a keyword.</summary>
        static bool LooksLikeNumber(string token)
        {
            char c = token[0];
            return (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' ||
                token.StartsWith("nan", StringComparison.OrdinalIgnoreCase) || token.StartsWith("inf", StringComparison.OrdinalIgnoreCase);
        }

        /// <summary>Cells of dimension 0 and 1: empty, vertex, poly vertex, line, poly line, quadratic edge, cubic line, Lagrange and Bezier curve.</summary>
        static bool IsVtkPointOrLine(int cellType)
        {
            switch (cellType) {
                case 0:
                case 1:
                case 2:
                case 3:
                case 4:
                case 21:
                case 35:
                case 68:
                case 75:
                    return true;
                default:
                    return false;
            }
        }

        static bool IsVtkCellRefName(string name)
        {
            return string.Equals(name, "ref", StringComparison.OrdinalIgnoreCase)
                || string.Equals(name, "CellEntityIds", StringComparison.OrdinalIgnoreCase)
                || string.Equals(name, "gmsh:physical", StringComparison.OrdinalIgnoreCase)
                || string.Equals(name, "medit:ref", StringComparison.OrdinalIgnoreCase); // meshio
        }

        static bool IsVtkIntType(string typeName)
        {
            switch (typeName.ToLowerInvariant()) {
                case "int":
                case "long":
                case "short":
                case "char":
                case "signed_char":
                case "unsigned_int":
                case "unsigned_long":
                case "unsigned_short":
                case "unsigned_char":
                case "vtkidtype":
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
            bool atLineStart = true; // the last character read was a line end

            public VtkTokenReader(TextReader reader, int maxTokenLength)
            {
                r = reader;
                maxTokenLen = Math.Max(16, maxTokenLength);
            }

            public void Unread(string token) => pushback = token;

            /// <summary>
            /// Skips the METADATA block of an array behind its keyword: COMPONENT_NAMES with one line per component (empty for one without a name),
            /// INFORMATION, and an empty line at the end. False if a section starts before the empty line, or the names are cut off.
            /// </summary>
            public bool TrySkipMetadata(int components, out string err)
            {
                err = null;
                if (!atLineStart) SkipLine(out _);
                while (SkipLine(out string first) && first.Length > 0) {
                    if (first == "COMPONENT_NAMES") {
                        for (int i = 0; i < components; ++i)
                            if (!SkipLine(out _)) { err = "truncated VTK METADATA"; return false; }
                    } else if (IsSection(first)) {
                        err = "VTK METADATA without an empty line before " + first;
                        return false;
                    }
                }
                return true;
            }

            static bool IsSection(string word)
            {
                switch (word) {
                    case "POINTS": case "CELLS": case "CELL_TYPES": case "CELL_DATA": case "POINT_DATA": case "METADATA":
                    case "SCALARS": case "COLOR_SCALARS": case "LOOKUP_TABLE": case "VECTORS": case "NORMALS": case "TEXTURE_COORDINATES":
                    case "TENSORS": case "TENSORS6": case "GLOBAL_IDS": case "PEDIGREE_IDS": case "EDGE_FLAGS": case "FIELD":
                        return true;
                    default:
                        return false;
                }
            }

            /// <summary>Skips the rest of the line of the last token, then <paramref name="count"/> lines; false if the file has fewer.</summary>
            public bool TrySkipLines(long count)
            {
                if (!atLineStart) SkipLine(out _);
                for (long i = 0; i < count; ++i)
                    if (!SkipLine(out _)) return false;
                return true;
            }

            /// <summary>Reads to the end of the line; false if no character is left. The first word is cut at 32 characters, and empty for a blank line.</summary>
            bool SkipLine(out string first)
            {
                sb.Clear();
                bool inFirst = true;
                int ch, n = 0;
                while ((ch = r.Read()) != -1) {
                    n = 1;
                    atLineStart = ch == '\n';
                    if (atLineStart) break;
                    if (ch == ' ' || ch == '\t' || ch == '\r') {
                        if (sb.Length > 0) inFirst = false;
                    } else if (inFirst && sb.Length < 32) {
                        sb.Append((char)ch);
                    }
                }
                first = sb.ToString();
                return n > 0;
            }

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
                    atLineStart = ch == '\n';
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
                int hash = hashComments ? line.IndexOf('#') : -1; // a comment ends at the end of the line
                string trimmed = (hash >= 0 ? line.Substring(0, hash) : line).Trim();
                if (trimmed.Length == 0) continue;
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
            return TryReadCount(r, maxLen, hashComments, 0, limit, label, out count, out st, out err);
        }

        static bool TryReadCount(TextReader r, int maxLen, bool hashComments, long existing, long limit, string label, out int count, out TetMeshReadStatus st, out string err)
        {
            count = 0;
            if (!TryNextContentLine(r, maxLen, hashComments, out string line, out bool eof, out err)) {
                st = TetMeshReadStatus.TooLarge;
                return false;
            }
            if (eof) { st = TetMeshReadStatus.Truncated; err = "missing count for " + label; return false; }
            return TryParseCount(line, existing, limit, label, out count, out st, out err);
        }

        static bool TryParseCount(string token, long existing, long limit, string label, out int count, out TetMeshReadStatus st, out string err)
        {
            if (!TryParseInt(token, out count) || count < 0) { st = TetMeshReadStatus.BadValue; err = "invalid count for " + label; return false; }
            long total = existing + count;
            if (total > limit) { st = TetMeshReadStatus.TooLarge; err = label + " count " + total + " exceeds limit " + limit; return false; }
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
