using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T9
{
    /// <summary>
    /// Completely independent minimal parsers for OBJ, PLY, STL, OFF, 3MF, and glTF 2.0 / GLB.
    /// Shares ZERO code with geometry3Sharp's io/ classes (no OBJReader, PLYReader, STLReader,
    /// OFFReader, ThreeMFReader, GLTFReader, MiniJson, MeshIOUtil, or PolygonTriangles).
    /// </summary>
    public static class T9IndependentParsers
    {
        public sealed class ParsedTri
        {
            public Vector3d Pa, Pb, Pc;
            public bool HasNormals;
            public Vector3f Na, Nb, Nc;
            public bool HasColors;
            public Vector3f Ca, Cb, Cc;
            public bool HasUVs;
            public Vector2f UVa, UVb, UVc;
            public string GroupName = "";
            public int GroupId = -1;
            public string MaterialName = "";
            public short StlAttrib;
            public int PolygonId = -1;
        }

        public sealed class ParsedMaterial
        {
            public string Name = "";
            public bool HasKd;
            public Vector3f Kd;
            public bool HasAlpha;
            public float Alpha = 1f;
            public string MapKd = "";
        }

        public sealed class ParsedMesh
        {
            public string Name = "";
            public List<Vector3d> Positions = new List<Vector3d>();
            public List<ParsedTri> Triangles = new List<ParsedTri>();
            public bool HasNormals;
            public bool HasColors;
            public bool HasUVs;
            public bool HasGroups;
            public string MaterialName = "";
        }

        public sealed class ParsedScene
        {
            public string Format = "";
            public string Unit = "";
            public List<ParsedMesh> Meshes = new List<ParsedMesh>();
            public Dictionary<string, ParsedMaterial> Materials = new Dictionary<string, ParsedMaterial>();
            public List<string> Errors = new List<string>();
            public bool Ok => Errors.Count == 0;
        }

        static double ParseD(string s) => double.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);
        static float ParseF(string s) => float.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);

        static string[] SplitWS(string s) => s.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);

        static IEnumerable<string> ReadLogicalLines(string text, bool joinBackslash)
        {
            // Handle \r\n, \r, and \n uniformly
            var rawLines = new List<string>();
            int i = 0, n = text.Length;
            while (i < n) {
                int start = i;
                while (i < n && text[i] != '\n' && text[i] != '\r') i++;
                rawLines.Add(text.Substring(start, i - start));
                if (i < n && text[i] == '\r') { i++; if (i < n && text[i] == '\n') i++; }
                else if (i < n && text[i] == '\n') i++;
            }

            if (!joinBackslash) {
                foreach (var l in rawLines) yield return l;
                yield break;
            }

            var sb = new StringBuilder();
            foreach (var l in rawLines) {
                string trimmedEnd = l.TrimEnd(' ', '\t');
                if (trimmedEnd.EndsWith("\\")) {
                    sb.Append(trimmedEnd, 0, trimmedEnd.Length - 1);
                    sb.Append(' ');
                } else {
                    if (sb.Length > 0) {
                        sb.Append(l);
                        yield return sb.ToString();
                        sb.Clear();
                    } else {
                        yield return l;
                    }
                }
            }
            if (sb.Length > 0) yield return sb.ToString();
        }

        /// <summary>
        /// Simple ear-clipping triangulator for planar 3D polygons (independent of library PolygonTriangles).
        /// Returns triangle index triples into [0..pts.Count-1].
        /// </summary>
        public static List<(int a, int b, int c)> TriangulatePolygon(IReadOnlyList<Vector3d> pts)
        {
            var tris = new List<(int, int, int)>();
            int n = pts.Count;
            if (n < 3) return tris;
            if (n == 3) { tris.Add((0, 1, 2)); return tris; }

            // Newell normal
            Vector3d norm = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                Vector3d p = pts[i], q = pts[(i + 1) % n];
                norm.x += (p.y - q.y) * (p.z + q.z);
                norm.y += (p.z - q.z) * (p.x + q.x);
                norm.z += (p.x - q.x) * (p.y + q.y);
            }
            if (norm.LengthSquared == 0) {
                for (int i = 1; i + 1 < n; ++i) tris.Add((0, i, i + 1));
                return tris;
            }
            norm.Normalize();

            // Project onto 2D orthonormal frame of polygon plane
            Vector3d u = Math.Abs(norm.x) < 0.9 ? norm.Cross(Vector3d.AxisX).Normalized : norm.Cross(Vector3d.AxisY).Normalized;
            Vector3d v = norm.Cross(u);
            var p2 = new Vector2d[n];
            for (int i = 0; i < n; ++i) p2[i] = new Vector2d(pts[i].Dot(u), pts[i].Dot(v));

            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            bool PtInTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
            {
                double c1 = Cross2(a, b, p), c2 = Cross2(b, c, p), c3 = Cross2(c, a, p);
                return c1 >= -1e-12 && c2 >= -1e-12 && c3 >= -1e-12;
            }

            var idx = new List<int>(n);
            for (int i = 0; i < n; ++i) idx.Add(i);

            int guard = n * n + 10;
            while (idx.Count > 3 && guard-- > 0) {
                bool clipped = false;
                int m = idx.Count;
                for (int step = 1; step <= m; ++step) {
                    int i = step % m;
                    int ia = idx[(i + m - 1) % m], ib = idx[i], ic = idx[(i + 1) % m];
                    if (Cross2(p2[ia], p2[ib], p2[ic]) <= 1e-12) continue;
                    bool anyInside = false;
                    for (int j = 0; j < m; ++j) {
                        int k = idx[j];
                        if (k == ia || k == ib || k == ic) continue;
                        if (PtInTri(p2[k], p2[ia], p2[ib], p2[ic])) { anyInside = true; break; }
                    }
                    if (!anyInside) {
                        tris.Add((ia, ib, ic));
                        idx.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) break;
            }
            if (idx.Count == 3) tris.Add((idx[0], idx[1], idx[2]));
            else if (idx.Count > 3) {
                for (int i = 1; i + 1 < idx.Count; ++i) tris.Add((idx[0], idx[i], idx[i + 1]));
            }
            return tris;
        }

        // =========================================================================
        // 1. Independent OBJ + MTL Parser
        // =========================================================================
        public static ParsedScene ParseOBJ(string objText, string mtlText = null)
        {
            var scene = new ParsedScene { Format = "obj" };
            if (mtlText != null) ParseMTLInto(mtlText, scene.Materials, scene.Errors);

            var verts = new List<Vector3d>();
            var vcols = new List<Vector3f?>();
            var norms = new List<Vector3f>();
            var uvs = new List<Vector2f>();
            var mesh = new ParsedMesh();
            string curGroup = "";
            string curMat = "";
            int curGroupId = -1;
            var groupIds = new Dictionary<string, int>();

            int lineNo = 0;
            foreach (string rawLine in ReadLogicalLines(objText, true)) {
                lineNo++;
                int hash = rawLine.IndexOf('#');
                string line = (hash >= 0 ? rawLine.Substring(0, hash) : rawLine).Trim();
                if (line.Length == 0) continue;
                string[] tok = SplitWS(line);
                if (tok.Length == 0) continue;
                string kw = tok[0];

                if (kw == "v") {
                    if (tok.Length < 4) { scene.Errors.Add($"OBJ line {lineNo}: short v"); continue; }
                    verts.Add(new Vector3d(ParseD(tok[1]), ParseD(tok[2]), ParseD(tok[3])));
                    if (tok.Length >= 7) {
                        vcols.Add(new Vector3f(ParseF(tok[4]), ParseF(tok[5]), ParseF(tok[6])));
                        mesh.HasColors = true;
                    } else {
                        vcols.Add(null);
                    }
                } else if (kw == "vn") {
                    if (tok.Length < 4) { scene.Errors.Add($"OBJ line {lineNo}: short vn"); continue; }
                    norms.Add(new Vector3f(ParseF(tok[1]), ParseF(tok[2]), ParseF(tok[3])));
                } else if (kw == "vt") {
                    if (tok.Length < 2) { scene.Errors.Add($"OBJ line {lineNo}: short vt"); continue; }
                    float u = ParseF(tok[1]);
                    float v = tok.Length >= 3 ? ParseF(tok[2]) : 0f;
                    uvs.Add(new Vector2f(u, v));
                } else if (kw == "g") {
                    curGroup = line.Length > 1 ? line.Substring(1).Trim() : "";
                    if (!groupIds.TryGetValue(curGroup, out curGroupId))
                        groupIds[curGroup] = curGroupId = groupIds.Count;
                    mesh.HasGroups = true;
                } else if (kw == "o") {
                    if (string.IsNullOrEmpty(mesh.Name) && line.Length > 1)
                        mesh.Name = line.Substring(1).Trim();
                } else if (kw == "usemtl") {
                    curMat = line.Length > 6 ? line.Substring(6).Trim() : "";
                } else if (kw == "f") {
                    if (tok.Length < 4) { scene.Errors.Add($"OBJ line {lineNo}: short f"); continue; }
                    int m = tok.Length - 1;
                    var fPts = new Vector3d[m];
                    var fVi = new int[m];
                    var fTi = new int[m];
                    var fNi = new int[m];
                    bool bad = false;
                    for (int k = 0; k < m; ++k) {
                        string[] parts = tok[k + 1].Split('/');
                        int vi = ResolveObjIndex(int.Parse(parts[0], CultureInfo.InvariantCulture), verts.Count);
                        int ti = (parts.Length >= 2 && parts[1].Length > 0) ? ResolveObjIndex(int.Parse(parts[1], CultureInfo.InvariantCulture), uvs.Count) : -1;
                        int ni = (parts.Length >= 3 && parts[2].Length > 0) ? ResolveObjIndex(int.Parse(parts[2], CultureInfo.InvariantCulture), norms.Count) : -1;
                        if (vi < 0 || vi >= verts.Count) { scene.Errors.Add($"OBJ line {lineNo}: bad v index"); bad = true; break; }
                        fVi[k] = vi; fTi[k] = ti; fNi[k] = ni;
                        fPts[k] = verts[vi];
                    }
                    if (bad) continue;
                    var tris = TriangulatePolygon(fPts);
                    int polyId = fPts.Length >= 4 ? lineNo : -1;
                    foreach (var (a, b, c) in tris) {
                        var pt = new ParsedTri {
                            Pa = fPts[a], Pb = fPts[b], Pc = fPts[c],
                            GroupName = curGroup, GroupId = curGroupId, MaterialName = curMat,
                            PolygonId = polyId
                        };
                        if (fNi[a] >= 0 && fNi[b] >= 0 && fNi[c] >= 0 && fNi[a] < norms.Count && fNi[b] < norms.Count && fNi[c] < norms.Count) {
                            pt.HasNormals = true;
                            pt.Na = norms[fNi[a]]; pt.Nb = norms[fNi[b]]; pt.Nc = norms[fNi[c]];
                            mesh.HasNormals = true;
                        }
                        if (fTi[a] >= 0 && fTi[b] >= 0 && fTi[c] >= 0 && fTi[a] < uvs.Count && fTi[b] < uvs.Count && fTi[c] < uvs.Count) {
                            pt.HasUVs = true;
                            pt.UVa = uvs[fTi[a]]; pt.UVb = uvs[fTi[b]]; pt.UVc = uvs[fTi[c]];
                            mesh.HasUVs = true;
                        }
                        if (vcols[fVi[a]].HasValue && vcols[fVi[b]].HasValue && vcols[fVi[c]].HasValue) {
                            pt.HasColors = true;
                            pt.Ca = vcols[fVi[a]].Value; pt.Cb = vcols[fVi[b]].Value; pt.Cc = vcols[fVi[c]].Value;
                        }
                        mesh.Triangles.Add(pt);
                    }
                }
            }
            mesh.Positions.AddRange(verts);
            scene.Meshes.Add(mesh);
            return scene;
        }

        static int ResolveObjIndex(int raw, int count) => raw > 0 ? raw - 1 : (raw < 0 ? count + raw : -1);

        static void ParseMTLInto(string mtlText, Dictionary<string, ParsedMaterial> map, List<string> errors)
        {
            ParsedMaterial cur = null;
            foreach (string rawLine in ReadLogicalLines(mtlText, false)) {
                int hash = rawLine.IndexOf('#');
                string line = (hash >= 0 ? rawLine.Substring(0, hash) : rawLine).Trim();
                if (line.Length == 0) continue;
                string[] tok = SplitWS(line);
                if (tok.Length == 0) continue;
                if (tok[0] == "newmtl") {
                    string name = line.Length > 6 ? line.Substring(6).Trim() : "";
                    cur = new ParsedMaterial { Name = name };
                    map[name] = cur;
                } else if (cur != null && tok[0] == "Kd" && tok.Length >= 2) {
                    float r = ParseF(tok[1]);
                    float g = tok.Length >= 3 ? ParseF(tok[2]) : r;
                    float b = tok.Length >= 4 ? ParseF(tok[3]) : r;
                    cur.Kd = new Vector3f(r, g, b);
                    cur.HasKd = true;
                } else if (cur != null && tok[0] == "d" && tok.Length >= 2) {
                    cur.Alpha = ParseF(tok[tok.Length - 1]);
                    cur.HasAlpha = true;
                } else if (cur != null && tok[0] == "map_Kd" && line.Length > 6) {
                    cur.MapKd = line.Substring(6).Trim();
                }
            }
        }

        // =========================================================================
        // 2. Independent PLY Parser (ASCII, binary_little_endian, binary_big_endian)
        // =========================================================================
        sealed class PlyProp
        {
            public string Name;
            public bool IsList;
            public string CountType;
            public string ValueType;
        }
        sealed class PlyElem
        {
            public string Name;
            public int Count;
            public List<PlyProp> Props = new List<PlyProp>();
        }

        public static ParsedScene ParsePLY(byte[] bytes)
        {
            var scene = new ParsedScene { Format = "ply" };
            int pos = 0;
            string ReadHeaderLine()
            {
                if (pos >= bytes.Length) return null;
                int start = pos;
                while (pos < bytes.Length && bytes[pos] != (byte)'\n' && bytes[pos] != (byte)'\r') pos++;
                string s = Encoding.UTF8.GetString(bytes, start, pos - start);
                if (pos < bytes.Length && bytes[pos] == (byte)'\r') { pos++; if (pos < bytes.Length && bytes[pos] == (byte)'\n') pos++; }
                else if (pos < bytes.Length && bytes[pos] == (byte)'\n') pos++;
                return s;
            }

            // Strip UTF-8 BOM if present
            if (bytes.Length >= 3 && bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF) pos = 3;

            string first = ReadHeaderLine();
            if (first == null || first.Trim() != "ply") {
                scene.Errors.Add("PLY missing 'ply' magic");
                return scene;
            }

            string format = null;
            var elems = new List<PlyElem>();
            PlyElem curElem = null;
            bool ended = false;
            while (true) {
                string line = ReadHeaderLine();
                if (line == null) break;
                string t = line.Trim();
                if (t == "end_header") { ended = true; break; }
                if (t.Length == 0 || t.StartsWith("comment") || t.StartsWith("obj_info")) continue;
                string[] tok = SplitWS(t);
                if (tok[0] == "format" && tok.Length >= 2) {
                    format = tok[1];
                } else if (tok[0] == "element" && tok.Length >= 3) {
                    curElem = new PlyElem { Name = tok[1], Count = int.Parse(tok[2], CultureInfo.InvariantCulture) };
                    elems.Add(curElem);
                } else if (tok[0] == "property" && curElem != null) {
                    if (tok.Length >= 5 && tok[1] == "list")
                        curElem.Props.Add(new PlyProp { IsList = true, CountType = tok[2], ValueType = tok[3], Name = tok[4] });
                    else if (tok.Length >= 3)
                        curElem.Props.Add(new PlyProp { IsList = false, ValueType = tok[1], Name = tok[2] });
                }
            }
            if (!ended || format == null) {
                scene.Errors.Add("PLY missing end_header or format");
                return scene;
            }

            bool isAscii = format == "ascii";
            bool isBig = format == "binary_big_endian";
            if (!isAscii && !isBig && format != "binary_little_endian") {
                scene.Errors.Add($"PLY unknown format '{format}'");
                return scene;
            }

            var mesh = new ParsedMesh();
            var verts = new List<Vector3d>();
            var norms = new List<Vector3f>();
            var cols = new List<Vector3f>();
            var uvs = new List<Vector2f>();
            bool hasN = false, hasC = false, hasUV = false;

            string[] asciiTokens = null;
            int asciiIdx = 0;
            if (isAscii) {
                string body = Encoding.UTF8.GetString(bytes, pos, bytes.Length - pos);
                asciiTokens = SplitWS(body);
            }

            double ReadVal(string type)
            {
                if (isAscii) {
                    if (asciiIdx >= asciiTokens.Length) throw new EndOfStreamException("PLY ASCII truncated");
                    return ParseD(asciiTokens[asciiIdx++]);
                }
                return ReadPlyBinaryVal(bytes, ref pos, type, isBig);
            }

            try {
                foreach (var el in elems) {
                    if (el.Name == "vertex") {
                        int ix = -1, iy = -1, iz = -1, inx = -1, iny = -1, inz = -1, ir = -1, ig = -1, ib = -1, iu = -1, iv = -1;
                        string rType = null, gType = null, bType = null;
                        for (int pi = 0; pi < el.Props.Count; ++pi) {
                            string pn = el.Props[pi].Name;
                            if (pn == "x") ix = pi; else if (pn == "y") iy = pi; else if (pn == "z") iz = pi;
                            else if (pn == "nx") inx = pi; else if (pn == "ny") iny = pi; else if (pn == "nz") inz = pi;
                            else if (pn == "red" || pn == "diffuse_red" || pn == "r") { ir = pi; rType = el.Props[pi].ValueType; }
                            else if (pn == "green" || pn == "diffuse_green" || pn == "g") { ig = pi; gType = el.Props[pi].ValueType; }
                            else if (pn == "blue" || pn == "diffuse_blue" || pn == "b") { ib = pi; bType = el.Props[pi].ValueType; }
                            else if (pn == "s" || pn == "u" || pn == "texture_u" || pn == "texture_s") iu = pi;
                            else if (pn == "t" || pn == "v" || pn == "texture_v" || pn == "texture_t") iv = pi;
                        }
                        hasN = inx >= 0 && iny >= 0 && inz >= 0;
                        hasC = ir >= 0 && ig >= 0 && ib >= 0;
                        hasUV = iu >= 0 && iv >= 0;
                        var vals = new double[el.Props.Count];
                        for (int i = 0; i < el.Count; ++i) {
                            for (int pi = 0; pi < el.Props.Count; ++pi) {
                                var pr = el.Props[pi];
                                if (pr.IsList) {
                                    int cnt = (int)ReadVal(pr.CountType);
                                    for (int k = 0; k < cnt; ++k) ReadVal(pr.ValueType);
                                } else {
                                    vals[pi] = ReadVal(pr.ValueType);
                                }
                            }
                            verts.Add(new Vector3d(ix >= 0 ? vals[ix] : 0, iy >= 0 ? vals[iy] : 0, iz >= 0 ? vals[iz] : 0));
                            if (hasN) norms.Add(new Vector3f((float)vals[inx], (float)vals[iny], (float)vals[inz]));
                            if (hasC) cols.Add(new Vector3f(ScalePlyColor(vals[ir], rType), ScalePlyColor(vals[ig], gType), ScalePlyColor(vals[ib], bType)));
                            if (hasUV) uvs.Add(new Vector2f((float)vals[iu], (float)vals[iv]));
                        }
                    } else if (el.Name == "face") {
                        for (int i = 0; i < el.Count; ++i) {
                            int[] fIdx = null;
                            int fGroup = -1;
                            for (int pi = 0; pi < el.Props.Count; ++pi) {
                                var pr = el.Props[pi];
                                if (pr.IsList) {
                                    int cnt = (int)ReadVal(pr.CountType);
                                    if (cnt < 0) throw new InvalidDataException("negative list count");
                                    var arr = new int[cnt];
                                    for (int k = 0; k < cnt; ++k) arr[k] = (int)ReadVal(pr.ValueType);
                                    if (pr.Name == "vertex_indices" || pr.Name == "vertex_index") fIdx = arr;
                                } else {
                                    double v = ReadVal(pr.ValueType);
                                    if (pr.Name == "face_group") { fGroup = (int)v; mesh.HasGroups = true; }
                                }
                            }
                            if (fIdx == null || fIdx.Length < 3) { scene.Errors.Add($"PLY face {i}: < 3 indices"); continue; }
                            var fPts = new Vector3d[fIdx.Length];
                            bool bad = false;
                            for (int k = 0; k < fIdx.Length; ++k) {
                                if (fIdx[k] < 0 || fIdx[k] >= verts.Count) { scene.Errors.Add($"PLY face {i}: out-of-range idx {fIdx[k]}"); bad = true; break; }
                                fPts[k] = verts[fIdx[k]];
                            }
                            if (bad) continue;
                            int polyId = fIdx.Length >= 4 ? (i + 1) : -1;
                            foreach (var (a, b, c) in TriangulatePolygon(fPts)) {
                                int ia = fIdx[a], ib = fIdx[b], ic = fIdx[c];
                                var pt = new ParsedTri { Pa = verts[ia], Pb = verts[ib], Pc = verts[ic], GroupId = fGroup, PolygonId = polyId };
                                if (hasN) { pt.HasNormals = true; pt.Na = norms[ia]; pt.Nb = norms[ib]; pt.Nc = norms[ic]; }
                                if (hasC) { pt.HasColors = true; pt.Ca = cols[ia]; pt.Cb = cols[ib]; pt.Cc = cols[ic]; }
                                if (hasUV) { pt.HasUVs = true; pt.UVa = uvs[ia]; pt.UVb = uvs[ib]; pt.UVc = uvs[ic]; }
                                mesh.Triangles.Add(pt);
                            }
                        }
                    } else {
                        // Skip other elements
                        for (int i = 0; i < el.Count; ++i) {
                            foreach (var pr in el.Props) {
                                if (pr.IsList) {
                                    int cnt = (int)ReadVal(pr.CountType);
                                    for (int k = 0; k < cnt; ++k) ReadVal(pr.ValueType);
                                } else {
                                    ReadVal(pr.ValueType);
                                }
                            }
                        }
                    }
                }
            } catch (Exception ex) {
                scene.Errors.Add($"PLY read error: {ex.Message}");
            }

            mesh.Positions.AddRange(verts);
            mesh.HasNormals = hasN;
            mesh.HasColors = hasC;
            mesh.HasUVs = hasUV;
            scene.Meshes.Add(mesh);
            return scene;
        }

        static float ScalePlyColor(double val, string type)
        {
            if (type == "uchar" || type == "uint8") return (float)(val / 255.0);
            if (type == "ushort" || type == "uint16") return (float)(val / 65535.0);
            return (float)val;
        }

        static double ReadPlyBinaryVal(byte[] b, ref int pos, string type, bool bigEndian)
        {
            int sz;
            switch (type) {
                case "char": case "int8": case "uchar": case "uint8": sz = 1; break;
                case "short": case "int16": case "ushort": case "uint16": sz = 2; break;
                case "int": case "int32": case "uint": case "uint32": case "float": case "float32": sz = 4; break;
                case "double": case "float64": sz = 8; break;
                default: throw new InvalidDataException($"Unknown PLY type {type}");
            }
            if (pos + sz > b.Length) throw new EndOfStreamException("PLY binary truncated");
            byte[] buf = new byte[sz];
            Array.Copy(b, pos, buf, 0, sz);
            pos += sz;
            if (bigEndian && sz > 1) Array.Reverse(buf);
            switch (type) {
                case "char": case "int8": return (sbyte)buf[0];
                case "uchar": case "uint8": return buf[0];
                case "short": case "int16": return BitConverter.ToInt16(buf, 0);
                case "ushort": case "uint16": return BitConverter.ToUInt16(buf, 0);
                case "int": case "int32": return BitConverter.ToInt32(buf, 0);
                case "uint": case "uint32": return BitConverter.ToUInt32(buf, 0);
                case "float": case "float32": return BitConverter.ToSingle(buf, 0);
                case "double": case "float64": return BitConverter.ToDouble(buf, 0);
                default: throw new InvalidDataException(type);
            }
        }

        // =========================================================================
        // 3. Independent STL Parser (Binary and ASCII)
        // =========================================================================
        public static ParsedScene ParseSTL(byte[] bytes, bool forceBinary = false, bool forceAscii = false)
        {
            var scene = new ParsedScene { Format = "stl" };
            bool isBin = forceBinary;
            if (!forceBinary && !forceAscii) {
                if (bytes.Length >= 84) {
                    uint cnt = BitConverter.ToUInt32(bytes, 80);
                    if (84L + 50L * cnt == bytes.Length) isBin = true;
                }
                if (!isBin) {
                    string head = Encoding.ASCII.GetString(bytes, 0, Math.Min(bytes.Length, 256)).TrimStart();
                    if (!head.StartsWith("solid", StringComparison.Ordinal)) isBin = true;
                }
            }

            if (isBin) {
                if (bytes.Length < 84) { scene.Errors.Add("Binary STL < 84 bytes"); return scene; }
                uint count = BitConverter.ToUInt32(bytes, 80);
                if (84L + 50L * count > bytes.Length) { scene.Errors.Add($"Binary STL truncated: need {84L + 50L * count}, got {bytes.Length}"); return scene; }
                var mesh = new ParsedMesh();
                int pos = 84;
                for (uint i = 0; i < count; ++i) {
                    pos += 12; // skip facet normal
                    var pa = new Vector3d(BitConverter.ToSingle(bytes, pos), BitConverter.ToSingle(bytes, pos + 4), BitConverter.ToSingle(bytes, pos + 8)); pos += 12;
                    var pb = new Vector3d(BitConverter.ToSingle(bytes, pos), BitConverter.ToSingle(bytes, pos + 4), BitConverter.ToSingle(bytes, pos + 8)); pos += 12;
                    var pc = new Vector3d(BitConverter.ToSingle(bytes, pos), BitConverter.ToSingle(bytes, pos + 4), BitConverter.ToSingle(bytes, pos + 8)); pos += 12;
                    short attrib = BitConverter.ToInt16(bytes, pos); pos += 2;
                    mesh.Triangles.Add(new ParsedTri { Pa = pa, Pb = pb, Pc = pc, StlAttrib = attrib });
                }
                scene.Meshes.Add(mesh);
                return scene;
            }

            // ASCII STL
            string text = Encoding.UTF8.GetString(bytes);
            ParsedMesh cur = null;
            var facetVerts = new List<Vector3d>(3);
            bool inFacet = false;
            bool closedSolid = false;
            foreach (string rawLine in ReadLogicalLines(text, false)) {
                string line = rawLine.Trim();
                if (line.Length == 0) continue;
                if (line.StartsWith("solid", StringComparison.Ordinal) && !line.StartsWith("solid_", StringComparison.Ordinal) && (line.Length == 5 || char.IsWhiteSpace(line[5]))) {
                    cur = new ParsedMesh { Name = line.Length > 5 ? line.Substring(5).Trim() : "" };
                    scene.Meshes.Add(cur);
                    closedSolid = false;
                } else if (line.StartsWith("endsolid", StringComparison.Ordinal)) {
                    closedSolid = true;
                    cur = null;
                } else if (line.StartsWith("facet", StringComparison.Ordinal)) {
                    inFacet = true;
                    facetVerts.Clear();
                } else if (line.StartsWith("vertex", StringComparison.Ordinal)) {
                    string[] tok = SplitWS(line);
                    if (tok.Length < 4) { scene.Errors.Add("ASCII STL short vertex"); return scene; }
                    facetVerts.Add(new Vector3d(ParseD(tok[1]), ParseD(tok[2]), ParseD(tok[3])));
                } else if (line.StartsWith("endfacet", StringComparison.Ordinal)) {
                    if (!inFacet || facetVerts.Count != 3 || cur == null) { scene.Errors.Add("ASCII STL malformed facet"); return scene; }
                    cur.Triangles.Add(new ParsedTri { Pa = facetVerts[0], Pb = facetVerts[1], Pc = facetVerts[2] });
                    inFacet = false;
                }
            }
            if (inFacet || !closedSolid) scene.Errors.Add("ASCII STL truncated (missing endfacet/endsolid)");
            return scene;
        }

        // =========================================================================
        // 4. Independent OFF Parser
        // =========================================================================
        public static ParsedScene ParseOFF(string text)
        {
            var scene = new ParsedScene { Format = "off" };
            var lines = new List<string>();
            foreach (string raw in ReadLogicalLines(text, false)) {
                int h = raw.IndexOf('#');
                string s = (h >= 0 ? raw.Substring(0, h) : raw).Trim();
                if (s.Length > 0) lines.Add(s);
            }
            if (lines.Count == 0) { scene.Errors.Add("Empty OFF"); return scene; }

            int li = 0;
            string[] firstTok = SplitWS(lines[li++]);
            string header = firstTok[0];
            if (!header.EndsWith("OFF", StringComparison.Ordinal)) { scene.Errors.Add($"Bad OFF header '{header}'"); return scene; }
            string[] countTok = firstTok.Length >= 4 ? firstTok.Skip(1).ToArray() : (li < lines.Count ? SplitWS(lines[li++]) : null);
            if (countTok == null || countTok.Length < 2) { scene.Errors.Add("OFF missing counts"); return scene; }
            int nV = int.Parse(countTok[0], CultureInfo.InvariantCulture);
            int nF = int.Parse(countTok[1], CultureInfo.InvariantCulture);

            var mesh = new ParsedMesh();
            for (int i = 0; i < nV; ++i) {
                if (li >= lines.Count) { scene.Errors.Add($"OFF truncated at vertex {i}/{nV}"); return scene; }
                string[] tok = SplitWS(lines[li++]);
                if (tok.Length < 3) { scene.Errors.Add($"OFF short vertex {i}"); return scene; }
                mesh.Positions.Add(new Vector3d(ParseD(tok[0]), ParseD(tok[1]), ParseD(tok[2])));
            }
            for (int i = 0; i < nF; ++i) {
                if (li >= lines.Count) { scene.Errors.Add($"OFF truncated at face {i}/{nF}"); return scene; }
                string[] tok = SplitWS(lines[li++]);
                int k = int.Parse(tok[0], CultureInfo.InvariantCulture);
                if (k < 3 || tok.Length < 1 + k) { scene.Errors.Add($"OFF bad face {i}"); return scene; }
                var pts = new Vector3d[k];
                for (int j = 0; j < k; ++j) {
                    int vi = int.Parse(tok[1 + j], CultureInfo.InvariantCulture);
                    if (vi < 0 || vi >= nV) { scene.Errors.Add($"OFF face {i} bad idx {vi}"); return scene; }
                    pts[j] = mesh.Positions[vi];
                }
                int polyId = k >= 4 ? (i + 1) : -1;
                foreach (var (a, b, c) in TriangulatePolygon(pts))
                    mesh.Triangles.Add(new ParsedTri { Pa = pts[a], Pb = pts[b], Pc = pts[c], PolygonId = polyId });
            }
            scene.Meshes.Add(mesh);
            return scene;
        }

        // =========================================================================
        // 5. Independent 3MF Parser (ZIP + XDocument, units, transforms, components, mirroring)
        // =========================================================================
        struct Mat4x3
        {
            public double m00, m01, m02, m10, m11, m12, m20, m21, m22, tx, ty, tz;
            public static Mat4x3 Identity => new Mat4x3 { m00 = 1, m11 = 1, m22 = 1 };
            public Vector3d Apply(Vector3d p) => new Vector3d(
                p.x * m00 + p.y * m10 + p.z * m20 + tx,
                p.x * m01 + p.y * m11 + p.z * m21 + ty,
                p.x * m02 + p.y * m12 + p.z * m22 + tz);
            public Mat4x3 Then(Mat4x3 b) => new Mat4x3 {
                m00 = m00 * b.m00 + m01 * b.m10 + m02 * b.m20,
                m01 = m00 * b.m01 + m01 * b.m11 + m02 * b.m21,
                m02 = m00 * b.m02 + m01 * b.m12 + m02 * b.m22,
                m10 = m10 * b.m00 + m11 * b.m10 + m12 * b.m20,
                m11 = m10 * b.m01 + m11 * b.m11 + m12 * b.m21,
                m12 = m10 * b.m02 + m11 * b.m12 + m12 * b.m22,
                m20 = m20 * b.m00 + m21 * b.m10 + m22 * b.m20,
                m21 = m20 * b.m01 + m21 * b.m11 + m22 * b.m21,
                m22 = m20 * b.m02 + m21 * b.m12 + m22 * b.m22,
                tx = tx * b.m00 + ty * b.m10 + tz * b.m20 + b.tx,
                ty = tx * b.m01 + ty * b.m11 + tz * b.m21 + b.ty,
                tz = tx * b.m02 + ty * b.m12 + tz * b.m22 + b.tz
            };
            public double Det() =>
                m00 * (m11 * m22 - m12 * m21) -
                m01 * (m10 * m22 - m12 * m20) +
                m02 * (m10 * m21 - m11 * m20);
            public static Mat4x3 Parse(string s)
            {
                if (string.IsNullOrWhiteSpace(s)) return Identity;
                var t = SplitWS(s);
                return new Mat4x3 {
                    m00 = ParseD(t[0]), m01 = ParseD(t[1]), m02 = ParseD(t[2]),
                    m10 = ParseD(t[3]), m11 = ParseD(t[4]), m12 = ParseD(t[5]),
                    m20 = ParseD(t[6]), m21 = ParseD(t[7]), m22 = ParseD(t[8]),
                    tx = ParseD(t[9]), ty = ParseD(t[10]), tz = ParseD(t[11])
                };
            }
        }

        static double ThreeMFUnitScaleToMm(string unit)
        {
            switch ((unit ?? "millimeter").ToLowerInvariant()) {
                case "micron": return 0.001;
                case "millimeter": return 1.0;
                case "centimeter": return 10.0;
                case "inch": return 25.4;
                case "foot": return 304.8;
                case "meter": return 1000.0;
                default: return 1.0;
            }
        }

        sealed class ThreeMFObj
        {
            public string Name = "";
            public List<Vector3d> Verts;
            public List<(int a, int b, int c)> Tris;
            public List<(string path, string objId, Mat4x3 xf)> Components = new List<(string, string, Mat4x3)>();
        }

        public static ParsedScene Parse3MF(byte[] zipBytes, bool convertToMm = true)
        {
            var scene = new ParsedScene { Format = "3mf" };
            try {
                using (var ms = new MemoryStream(zipBytes, false))
                using (var zip = new ZipArchive(ms, ZipArchiveMode.Read)) {
                    ZipArchiveEntry FindEntry(string path)
                    {
                        string norm = Uri.UnescapeDataString(path.TrimStart('/'));
                        return zip.Entries.FirstOrDefault(e => string.Equals(e.FullName.TrimStart('/'), norm, StringComparison.OrdinalIgnoreCase));
                    }

                    string startPath = "3D/3dmodel.model";
                    var relsEntry = FindEntry("_rels/.rels");
                    if (relsEntry != null) {
                        using (var rs = relsEntry.Open()) {
                            var rdoc = XDocument.Load(rs);
                            foreach (var rel in rdoc.Descendants().Where(x => x.Name.LocalName == "Relationship")) {
                                var typeAttr = (string)rel.Attribute("Type") ?? "";
                                if (typeAttr.EndsWith("/3dmodel", StringComparison.OrdinalIgnoreCase)) {
                                    startPath = ((string)rel.Attribute("Target") ?? startPath).TrimStart('/');
                                    break;
                                }
                            }
                        }
                    }

                    var parts = new Dictionary<string, (string unit, Dictionary<string, ThreeMFObj> objs, List<(string objId, Mat4x3 xf)> items)>(StringComparer.OrdinalIgnoreCase);

                    (string unit, Dictionary<string, ThreeMFObj> objs, List<(string objId, Mat4x3 xf)> items) LoadPart(string p)
                    {
                        string key = Uri.UnescapeDataString(p.TrimStart('/'));
                        if (parts.TryGetValue(key, out var cached)) return cached;
                        var entry = FindEntry(key);
                        if (entry == null) throw new FileNotFoundException($"3MF part not found: {key}");
                        XDocument doc;
                        using (var es = entry.Open()) doc = XDocument.Load(es);
                        var root = doc.Root;
                        string unit = (string)root.Attribute("unit") ?? "millimeter";
                        var objs = new Dictionary<string, ThreeMFObj>();
                        var items = new List<(string, Mat4x3)>();

                        foreach (var oEl in root.Descendants().Where(x => x.Name.LocalName == "object")) {
                            string id = (string)oEl.Attribute("id");
                            var obj = new ThreeMFObj { Name = (string)oEl.Attribute("name") ?? "" };
                            var meshEl = oEl.Elements().FirstOrDefault(x => x.Name.LocalName == "mesh");
                            if (meshEl != null) {
                                obj.Verts = new List<Vector3d>();
                                obj.Tris = new List<(int, int, int)>();
                                foreach (var vEl in meshEl.Descendants().Where(x => x.Name.LocalName == "vertex"))
                                    obj.Verts.Add(new Vector3d(ParseD((string)vEl.Attribute("x")), ParseD((string)vEl.Attribute("y")), ParseD((string)vEl.Attribute("z"))));
                                foreach (var tEl in meshEl.Descendants().Where(x => x.Name.LocalName == "triangle"))
                                    obj.Tris.Add((int.Parse((string)tEl.Attribute("v1"), CultureInfo.InvariantCulture),
                                                  int.Parse((string)tEl.Attribute("v2"), CultureInfo.InvariantCulture),
                                                  int.Parse((string)tEl.Attribute("v3"), CultureInfo.InvariantCulture)));
                            }
                            foreach (var cEl in oEl.Descendants().Where(x => x.Name.LocalName == "component")) {
                                string cid = (string)cEl.Attribute("objectid");
                                string cpath = cEl.Attributes().FirstOrDefault(a => a.Name.LocalName == "path")?.Value;
                                Mat4x3 cxf = Mat4x3.Parse((string)cEl.Attribute("transform"));
                                obj.Components.Add((cpath, cid, cxf));
                            }
                            objs[id] = obj;
                        }
                        foreach (var iEl in root.Descendants().Where(x => x.Name.LocalName == "item")) {
                            items.Add(((string)iEl.Attribute("objectid"), Mat4x3.Parse((string)iEl.Attribute("transform"))));
                        }
                        var tuple = (unit, objs, items);
                        parts[key] = tuple;
                        return tuple;
                    }

                    var main = LoadPart(startPath);
                    scene.Unit = main.unit;

                    void EmitObject(string partPath, string objId, Mat4x3 worldXf, ParsedMesh dst, int depth)
                    {
                        if (depth > 64) throw new InvalidDataException("3MF component depth > 64");
                        var part = LoadPart(partPath);
                        if (!part.objs.TryGetValue(objId, out var obj)) throw new InvalidDataException($"Missing 3MF object {objId}");
                        double scale = convertToMm ? ThreeMFUnitScaleToMm(part.unit) : 1.0;
                        if (obj.Verts != null && obj.Tris != null) {
                            bool mirror = worldXf.Det() < 0;
                            foreach (var (a, b, c) in obj.Tris) {
                                Vector3d pa = worldXf.Apply(obj.Verts[a]) * scale;
                                Vector3d pb = worldXf.Apply(obj.Verts[b]) * scale;
                                Vector3d pc = worldXf.Apply(obj.Verts[c]) * scale;
                                if (mirror) dst.Triangles.Add(new ParsedTri { Pa = pa, Pb = pc, Pc = pb });
                                else dst.Triangles.Add(new ParsedTri { Pa = pa, Pb = pb, Pc = pc });
                            }
                        }
                        foreach (var comp in obj.Components) {
                            string nextPart = string.IsNullOrEmpty(comp.path) ? partPath : comp.path;
                            EmitObject(nextPart, comp.objId, comp.xf.Then(worldXf), dst, depth + 1);
                        }
                    }

                    foreach (var item in main.items) {
                        var pm = new ParsedMesh { Name = main.objs.TryGetValue(item.objId, out var o) ? o.Name : "" };
                        EmitObject(startPath, item.objId, item.xf, pm, 0);
                        scene.Meshes.Add(pm);
                    }
                }
            } catch (Exception ex) {
                scene.Errors.Add($"3MF parse error: {ex.Message}");
            }
            return scene;
        }

        // =========================================================================
        // 6. Independent glTF 2.0 / GLB Parser (System.Text.Json)
        // =========================================================================
        struct Mat4d
        {
            // Column-major 4x4: M[col*4 + row]
            public double[] M;
            public static Mat4d Identity => new Mat4d { M = new double[] { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 } };

            public static Mat4d Mul(Mat4d a, Mat4d b)
            {
                var r = new double[16];
                for (int col = 0; col < 4; ++col)
                    for (int row = 0; row < 4; ++row) {
                        double s = 0;
                        for (int k = 0; k < 4; ++k) s += a.M[k * 4 + row] * b.M[col * 4 + k];
                        r[col * 4 + row] = s;
                    }
                return new Mat4d { M = r };
            }

            public Vector3d TransformPoint(Vector3d p) => new Vector3d(
                M[0] * p.x + M[4] * p.y + M[8] * p.z + M[12],
                M[1] * p.x + M[5] * p.y + M[9] * p.z + M[13],
                M[2] * p.x + M[6] * p.y + M[10] * p.z + M[14]);

            public double LinearDet() =>
                M[0] * (M[5] * M[10] - M[9] * M[6]) -
                M[4] * (M[1] * M[10] - M[9] * M[2]) +
                M[8] * (M[1] * M[6] - M[5] * M[2]);

            public Vector3f TransformNormal(Vector3f n)
            {
                // Exact cofactor matrix (proportional to inverse transpose), scaled by sign(det) so outward matches flipped winding
                double a00 = M[0], a01 = M[4], a02 = M[8];
                double a10 = M[1], a11 = M[5], a12 = M[9];
                double a20 = M[2], a21 = M[6], a22 = M[10];
                double c00 = a11 * a22 - a12 * a21;
                double c01 = -(a10 * a22 - a12 * a20);
                double c02 = a10 * a21 - a11 * a20;
                double c10 = -(a01 * a22 - a02 * a21);
                double c11 = a00 * a22 - a02 * a20;
                double c12 = -(a00 * a21 - a01 * a20);
                double c20 = a01 * a12 - a02 * a11;
                double c21 = -(a00 * a12 - a02 * a10);
                double c22 = a00 * a11 - a01 * a10;
                // Wait: for M with det < 0, triangle winding is flipped (det reverses orientation),
                // and cofactor(M) = det(M) * M^{-T} ALREADY has det(M) factor which flips normal?
                // Let's verify on M = diag(-1, 1, 1) (mirror across X):
                // Triangle in YZ plane has outward normal (+1,0,0). After mirroring X -> -X, vertex order is flipped so
                // new outward normal is (-1,0,0). M^{-T} * (+1,0,0) = (-1,0,0)!
                // cofactor(M) = det(M) * M^{-T} = (-1) * (-1,0,0) = (+1,0,0) -- WRONG SIGN!
                // Therefore we MUST multiply cofactor by sign(det) to get |det| * M^{-T} = positive multiple of M^{-T}!
                double det = a00 * c00 + a01 * c01 + a02 * c02;
                double sgn = det < 0 ? -1.0 : 1.0;
                Vector3d r = new Vector3d(
                    sgn * (c00 * n.x + c01 * n.y + c02 * n.z),
                    sgn * (c10 * n.x + c11 * n.y + c12 * n.z),
                    sgn * (c20 * n.x + c21 * n.y + c22 * n.z));
                double len = r.Length;
                if (len > 0) r /= len;
                return new Vector3f((float)r.x, (float)r.y, (float)r.z);
            }

            public static Mat4d FromTRS(Vector3d t, double qx, double qy, double qz, double qw, Vector3d s)
            {
                double xx = qx * qx, yy = qy * qy, zz = qz * qz;
                double xy = qx * qy, xz = qx * qz, yz = qy * qz;
                double wx = qw * qx, wy = qw * qy, wz = qw * qz;
                return new Mat4d {
                    M = new double[] {
                        (1 - 2 * (yy + zz)) * s.x, (2 * (xy + wz)) * s.x,     (2 * (xz - wy)) * s.x,     0,
                        (2 * (xy - wz)) * s.y,     (1 - 2 * (xx + zz)) * s.y, (2 * (yz + wx)) * s.y,     0,
                        (2 * (xz + wy)) * s.z,     (2 * (yz - wx)) * s.z,     (1 - 2 * (xx + yy)) * s.z, 0,
                        t.x,                        t.y,                       t.z,                       1
                    }
                };
            }
        }

        public static ParsedScene ParseGLTF(byte[] bytes)
        {
            var scene = new ParsedScene { Format = "gltf" };
            try {
                string jsonText;
                byte[] binChunk = null;
                if (bytes.Length >= 4 && bytes[0] == (byte)'g' && bytes[1] == (byte)'l' && bytes[2] == (byte)'T' && bytes[3] == (byte)'F') {
                    if (bytes.Length < 12) { scene.Errors.Add("GLB truncated header"); return scene; }
                    uint version = BitConverter.ToUInt32(bytes, 4);
                    uint declaredLen = BitConverter.ToUInt32(bytes, 8);
                    if (version != 2) { scene.Errors.Add($"GLB version {version}"); return scene; }
                    if (declaredLen != bytes.Length) { scene.Errors.Add($"GLB length mismatch: header={declaredLen}, actual={bytes.Length}"); return scene; }
                    int pos = 12;
                    byte[] jsonBytes = null;
                    while (pos < bytes.Length) {
                        if (pos + 8 > bytes.Length) { scene.Errors.Add("GLB truncated chunk header"); return scene; }
                        uint cLen = BitConverter.ToUInt32(bytes, pos);
                        uint cType = BitConverter.ToUInt32(bytes, pos + 4);
                        pos += 8;
                        if (pos + cLen > bytes.Length) { scene.Errors.Add("GLB truncated chunk body"); return scene; }
                        if (cType == 0x4E4F534Au && jsonBytes == null) { jsonBytes = new byte[cLen]; Array.Copy(bytes, pos, jsonBytes, 0, (int)cLen); }
                        else if (cType == 0x004E4942u && binChunk == null) { binChunk = new byte[cLen]; Array.Copy(bytes, pos, binChunk, 0, (int)cLen); }
                        pos += (int)cLen;
                    }
                    if (jsonBytes == null) { scene.Errors.Add("GLB missing JSON chunk"); return scene; }
                    jsonText = Encoding.UTF8.GetString(jsonBytes);
                } else {
                    int off = (bytes.Length >= 3 && bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF) ? 3 : 0;
                    jsonText = Encoding.UTF8.GetString(bytes, off, bytes.Length - off);
                }

                using (var doc = JsonDocument.Parse(jsonText)) {
                    var root = doc.RootElement;
                    var buffers = new List<byte[]>();
                    if (root.TryGetProperty("buffers", out var jBufs)) {
                        int bi = 0;
                        foreach (var jb in jBufs.EnumerateArray()) {
                            if (jb.TryGetProperty("uri", out var jUri)) {
                                string uri = jUri.GetString();
                                int comma = uri.IndexOf(',');
                                if (uri.StartsWith("data:", StringComparison.OrdinalIgnoreCase) && comma >= 0)
                                    buffers.Add(Convert.FromBase64String(uri.Substring(comma + 1)));
                                else
                                    throw new InvalidDataException($"External glTF URI '{uri}' unsupported in standalone byte check");
                            } else if (bi == 0 && binChunk != null) {
                                buffers.Add(binChunk);
                            } else {
                                throw new InvalidDataException("glTF buffer missing URI and BIN chunk");
                            }
                            bi++;
                        }
                    }

                    var views = root.TryGetProperty("bufferViews", out var jViews) ? jViews.EnumerateArray().ToArray() : new JsonElement[0];
                    var accessors = root.TryGetProperty("accessors", out var jAccs) ? jAccs.EnumerateArray().ToArray() : new JsonElement[0];
                    var meshesJson = root.TryGetProperty("meshes", out var jMeshes) ? jMeshes.EnumerateArray().ToArray() : new JsonElement[0];
                    var nodesJson = root.TryGetProperty("nodes", out var jNodes) ? jNodes.EnumerateArray().ToArray() : new JsonElement[0];

                    double[] ReadAccessor(int accIdx, out int numComps, out int count)
                    {
                        var acc = accessors[accIdx];
                        int compType = acc.GetProperty("componentType").GetInt32();
                        count = acc.GetProperty("count").GetInt32();
                        string typeStr = acc.GetProperty("type").GetString();
                        numComps = typeStr == "SCALAR" ? 1 : (typeStr == "VEC2" ? 2 : (typeStr == "VEC3" ? 3 : (typeStr == "VEC4" ? 4 : 16)));
                        bool normalized = acc.TryGetProperty("normalized", out var jn) && jn.GetBoolean();
                        var data = new double[count * numComps];
                        if (acc.TryGetProperty("bufferView", out var jbv)) {
                            var bv = views[jbv.GetInt32()];
                            byte[] buf = buffers[bv.GetProperty("buffer").GetInt32()];
                            int bvOff = bv.TryGetProperty("byteOffset", out var jbo) ? jbo.GetInt32() : 0;
                            int accOff = acc.TryGetProperty("byteOffset", out var jao) ? jao.GetInt32() : 0;
                            int cSize = (compType == 5120 || compType == 5121) ? 1 : ((compType == 5122 || compType == 5123) ? 2 : 4);
                            int stride = bv.TryGetProperty("byteStride", out var jst) ? jst.GetInt32() : numComps * cSize;
                            for (int i = 0; i < count; ++i) {
                                int baseOff = bvOff + accOff + i * stride;
                                for (int c = 0; c < numComps; ++c)
                                    data[i * numComps + c] = ReadGltfComponent(buf, baseOff + c * cSize, compType, normalized);
                            }
                        }
                        if (acc.TryGetProperty("sparse", out var jsp)) {
                            int spCount = jsp.GetProperty("count").GetInt32();
                            var spIdx = jsp.GetProperty("indices");
                            var spIdxBv = views[spIdx.GetProperty("bufferView").GetInt32()];
                            byte[] spIdxBuf = buffers[spIdxBv.GetProperty("buffer").GetInt32()];
                            int spIdxOff = (spIdxBv.TryGetProperty("byteOffset", out var sbo) ? sbo.GetInt32() : 0) + (spIdx.TryGetProperty("byteOffset", out var sao) ? sao.GetInt32() : 0);
                            int spIdxType = spIdx.GetProperty("componentType").GetInt32();
                            int spIdxSz = spIdxType == 5121 ? 1 : (spIdxType == 5123 ? 2 : 4);

                            var spVal = jsp.GetProperty("values");
                            var spValBv = views[spVal.GetProperty("bufferView").GetInt32()];
                            byte[] spValBuf = buffers[spValBv.GetProperty("buffer").GetInt32()];
                            int spValOff = (spValBv.TryGetProperty("byteOffset", out var vbo) ? vbo.GetInt32() : 0) + (spVal.TryGetProperty("byteOffset", out var vao) ? vao.GetInt32() : 0);
                            int cSize = (compType == 5120 || compType == 5121) ? 1 : ((compType == 5122 || compType == 5123) ? 2 : 4);
                            for (int i = 0; i < spCount; ++i) {
                                int dstI = (int)ReadGltfComponent(spIdxBuf, spIdxOff + i * spIdxSz, spIdxType, false);
                                for (int c = 0; c < numComps; ++c)
                                    data[dstI * numComps + c] = ReadGltfComponent(spValBuf, spValOff + (i * numComps + c) * cSize, compType, normalized);
                            }
                        }
                        return data;
                    }

                    Mat4d LocalMatrix(JsonElement node)
                    {
                        if (node.TryGetProperty("matrix", out var jm) && jm.GetArrayLength() == 16) {
                            var m = new double[16];
                            int k = 0;
                            foreach (var e in jm.EnumerateArray()) m[k++] = e.GetDouble();
                            return new Mat4d { M = m };
                        }
                        Vector3d t = Vector3d.Zero, s = Vector3d.One;
                        double qx = 0, qy = 0, qz = 0, qw = 1;
                        if (node.TryGetProperty("translation", out var jt) && jt.GetArrayLength() == 3)
                            t = new Vector3d(jt[0].GetDouble(), jt[1].GetDouble(), jt[2].GetDouble());
                        if (node.TryGetProperty("rotation", out var jr) && jr.GetArrayLength() == 4) {
                            qx = jr[0].GetDouble(); qy = jr[1].GetDouble(); qz = jr[2].GetDouble(); qw = jr[3].GetDouble();
                        }
                        if (node.TryGetProperty("scale", out var js) && js.GetArrayLength() == 3)
                            s = new Vector3d(js[0].GetDouble(), js[1].GetDouble(), js[2].GetDouble());
                        return Mat4d.FromTRS(t, qx, qy, qz, qw, s);
                    }

                    void EmitMesh(int meshIdx, Mat4d world)
                    {
                        var jm = meshesJson[meshIdx];
                        var pm = new ParsedMesh { Name = jm.TryGetProperty("name", out var jmn) ? jmn.GetString() : "" };
                        bool flip = world.LinearDet() < 0;
                        int primIdx = 0;
                        var prims = jm.GetProperty("primitives").EnumerateArray().ToArray();
                        pm.HasGroups = prims.Length > 1;
                        foreach (var pr in prims) {
                            int mode = pr.TryGetProperty("mode", out var jmode) ? jmode.GetInt32() : 4;
                            if (mode < 4 || mode > 6) { primIdx++; continue; }
                            var attrs = pr.GetProperty("attributes");
                            var posData = ReadAccessor(attrs.GetProperty("POSITION").GetInt32(), out _, out int vCount);
                            double[] normData = attrs.TryGetProperty("NORMAL", out var jn) ? ReadAccessor(jn.GetInt32(), out _, out _) : null;
                            int colComps = 0;
                            double[] colData = attrs.TryGetProperty("COLOR_0", out var jc) ? ReadAccessor(jc.GetInt32(), out colComps, out _) : null;
                            double[] uvData = attrs.TryGetProperty("TEXCOORD_0", out var jt) ? ReadAccessor(jt.GetInt32(), out _, out _) : null;

                            var posW = new Vector3d[vCount];
                            var normW = normData != null ? new Vector3f[vCount] : null;
                            var colW = colData != null ? new Vector3f[vCount] : null;
                            var uvW = uvData != null ? new Vector2f[vCount] : null;
                            for (int i = 0; i < vCount; ++i) {
                                posW[i] = world.TransformPoint(new Vector3d(posData[3 * i], posData[3 * i + 1], posData[3 * i + 2]));
                                pm.Positions.Add(posW[i]);
                                if (normW != null) normW[i] = world.TransformNormal(new Vector3f((float)normData[3 * i], (float)normData[3 * i + 1], (float)normData[3 * i + 2]));
                                if (colW != null) colW[i] = new Vector3f((float)colData[colComps * i], (float)colData[colComps * i + 1], (float)colData[colComps * i + 2]);
                                if (uvW != null) uvW[i] = new Vector2f((float)uvData[2 * i], (float)uvData[2 * i + 1]);
                            }
                            if (normW != null) pm.HasNormals = true;
                            if (colW != null) pm.HasColors = true;
                            if (uvW != null) pm.HasUVs = true;

                            int[] indices;
                            if (pr.TryGetProperty("indices", out var ji)) {
                                var idata = ReadAccessor(ji.GetInt32(), out _, out int ic);
                                indices = new int[ic];
                                for (int k = 0; k < ic; ++k) indices[k] = (int)idata[k];
                            } else {
                                indices = new int[vCount];
                                for (int k = 0; k < vCount; ++k) indices[k] = k;
                            }

                            var triIndices = new List<(int a, int b, int c)>();
                            if (mode == 4) {
                                for (int k = 0; k + 2 < indices.Length; k += 3) triIndices.Add((indices[k], indices[k + 1], indices[k + 2]));
                            } else if (mode == 5) {
                                for (int k = 0; k + 2 < indices.Length; ++k)
                                    triIndices.Add((k % 2 == 0) ? (indices[k], indices[k + 1], indices[k + 2]) : (indices[k], indices[k + 2], indices[k + 1]));
                            } else if (mode == 6) {
                                for (int k = 1; k + 1 < indices.Length; ++k) triIndices.Add((indices[0], indices[k], indices[k + 1]));
                            }

                            foreach (var (ia, ib0, ic0) in triIndices) {
                                int ib = flip ? ic0 : ib0;
                                int ic = flip ? ib0 : ic0;
                                var pt = new ParsedTri { Pa = posW[ia], Pb = posW[ib], Pc = posW[ic], GroupId = pm.HasGroups ? primIdx : -1 };
                                if (normW != null) { pt.HasNormals = true; pt.Na = normW[ia]; pt.Nb = normW[ib]; pt.Nc = normW[ic]; }
                                if (colW != null) { pt.HasColors = true; pt.Ca = colW[ia]; pt.Cb = colW[ib]; pt.Cc = colW[ic]; }
                                if (uvW != null) { pt.HasUVs = true; pt.UVa = uvW[ia]; pt.UVb = uvW[ib]; pt.UVc = uvW[ic]; }
                                pm.Triangles.Add(pt);
                            }
                            primIdx++;
                        }
                        scene.Meshes.Add(pm);
                    }

                    void VisitNode(int nodeIdx, Mat4d parent)
                    {
                        var node = nodesJson[nodeIdx];
                        Mat4d world = Mat4d.Mul(parent, LocalMatrix(node));
                        if (node.TryGetProperty("mesh", out var jMeshIdx))
                            EmitMesh(jMeshIdx.GetInt32(), world);
                        if (node.TryGetProperty("children", out var jChildren))
                            foreach (var jc in jChildren.EnumerateArray())
                                VisitNode(jc.GetInt32(), world);
                    }

                    if (root.TryGetProperty("scenes", out var jScenes) && jScenes.GetArrayLength() > 0) {
                        int defScene = root.TryGetProperty("scene", out var jds) ? jds.GetInt32() : 0;
                        var sc = jScenes[defScene];
                        if (sc.TryGetProperty("nodes", out var jRootNodes))
                            foreach (var rn in jRootNodes.EnumerateArray())
                                VisitNode(rn.GetInt32(), Mat4d.Identity);
                    } else if (nodesJson.Length > 0) {
                        var isChild = new bool[nodesJson.Length];
                        foreach (var n in nodesJson)
                            if (n.TryGetProperty("children", out var jc))
                                foreach (var c in jc.EnumerateArray()) isChild[c.GetInt32()] = true;
                        for (int i = 0; i < nodesJson.Length; ++i)
                            if (!isChild[i]) VisitNode(i, Mat4d.Identity);
                    } else {
                        for (int i = 0; i < meshesJson.Length; ++i) EmitMesh(i, Mat4d.Identity);
                    }
                }
            } catch (Exception ex) {
                scene.Errors.Add($"glTF parse error: {ex.Message}");
            }
            return scene;
        }

        static double ReadGltfComponent(byte[] buf, int off, int compType, bool normalized)
        {
            switch (compType) {
                case 5120: { sbyte v = (sbyte)buf[off]; return normalized ? Math.Max(v / 127.0, -1.0) : v; }
                case 5121: { byte v = buf[off]; return normalized ? v / 255.0 : v; }
                case 5122: { short v = BitConverter.ToInt16(buf, off); return normalized ? Math.Max(v / 32767.0, -1.0) : v; }
                case 5123: { ushort v = BitConverter.ToUInt16(buf, off); return normalized ? v / 65535.0 : v; }
                case 5125: return BitConverter.ToUInt32(buf, off);
                case 5126: return BitConverter.ToSingle(buf, off);
                default: throw new InvalidDataException($"Unknown glTF componentType {compType}");
            }
        }
    }
}
