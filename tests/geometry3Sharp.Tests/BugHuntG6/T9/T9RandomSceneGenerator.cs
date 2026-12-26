using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T9
{
    /// <summary>
    /// Deterministic seeded scene & external-program file generator for Wave T9.
    /// Generates everyday meshes with vertex colors, UVs with seams (both per-vertex and DenseUVMesh),
    /// vertex & split crease normals, materials, triangle groups, object names, units, transforms
    /// (including anisotropic and mirrored), multiple objects, instances, x = 500000 shifts,
    /// external-program quirks (negative OBJ indices, polygons, mixed line endings, big-endian PLY,
    /// extra properties), and truncated/cut-off files across all 6 formats.
    /// </summary>
    public static class T9RandomSceneGenerator
    {
        public sealed class RichScene
        {
            public int Seed;
            public string Summary;
            public List<WriteMesh> WriteMeshes = new List<WriteMesh>();
            public List<ThreeMFTransform> ThreeMFTransforms = new List<ThreeMFTransform>();
            public bool HasColors;
            public bool HasNormals;
            public bool HasPerVertexUVs;
            public bool HasSeamUVLayer;
            public bool HasGroups;
            public bool HasMaterials;
            public bool IsShifted500k;
            public string ThreeMFUnit = "millimeter";
        }

        static double RandRange(Random rng, double lo, double hi) => lo + rng.NextDouble() * (hi - lo);

        /// <summary>
        /// Builds a clean box or prism or sphere with rich attributes (normals, colors, UVs with seams, groups).
        /// </summary>
        public static DMesh3 MakeRichMesh(Random rng, int shapeKind, Vector3d offset, double size,
            bool wantNormals, bool wantColors, bool wantUVs, bool wantGroups, out DenseUVMesh seamUVLayer)
        {
            DMesh3 src;
            if (shapeKind == 0)
                src = new GridBox3Generator() { Box = new Box3d(offset, new Vector3d(size, size * 0.8, size * 1.1)), EdgeVertices = 3 }.Generate().MakeDMesh();
            else if (shapeKind == 1)
                src = new Sphere3Generator_NormalizedCube() { Radius = size, EdgeVertices = 4 }.Generate().MakeDMesh();
            else
                src = new TrivialBox3Generator() { Box = new Box3d(offset, new Vector3d(size * 0.9, size, size * 0.7)) }.Generate().MakeDMesh();
            if (shapeKind == 1) MeshTransforms.Translate(src, offset);

            var m = new DMesh3(wantNormals, wantColors, wantUVs, wantGroups);
            var vmap = new int[src.MaxVertexID];
            var box = src.GetBounds();
            double invDiag = 1.0 / Math.Max(box.DiagonalLength, 1e-6);

            foreach (int v in src.VertexIndices()) {
                Vector3d p = src.GetVertex(v);
                Vector3d rel = (p - box.Min) * invDiag;
                var info = new NewVertexInfo(p);
                if (wantNormals) {
                    Vector3d n = (p - box.Center);
                    if (n.LengthSquared < 1e-12) n = Vector3d.AxisZ;
                    n.Normalize();
                    info.bHaveN = true;
                    info.n = new Vector3f((float)n.x, (float)n.y, (float)n.z);
                }
                if (wantColors) {
                    // Use exact /255-aligned values so uchar PLY round-trips cleanly while still testing full channel fidelity
                    float r = rng.Next(0, 256) / 255.0f;
                    float g = rng.Next(0, 256) / 255.0f;
                    float b = rng.Next(0, 256) / 255.0f;
                    info.bHaveC = true;
                    info.c = new Vector3f(r, g, b);
                }
                if (wantUVs) {
                    info.bHaveUV = true;
                    info.uv = new Vector2f((float)rel.x, (float)rel.y);
                }
                vmap[v] = m.AppendVertex(info);
            }

            int numGroups = wantGroups ? rng.Next(2, 5) : 1;
            int tIdx = 0;
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                int gid = wantGroups ? (tIdx % numGroups) + 1 : 0;
                m.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c], gid);
                tIdx++;
            }

            // Build a genuine UV layer with seams (distinct UV charts per face normal direction, so seam vertices get multiple distinct UVs!)
            seamUVLayer = new DenseUVMesh();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d pa = m.GetVertex(tv.a), pb = m.GetVertex(tv.b), pc = m.GetVertex(tv.c);
                Vector3d fn = (pb - pa).Cross(pc - pa);
                int chart = (Math.Abs(fn.x) >= Math.Abs(fn.y) && Math.Abs(fn.x) >= Math.Abs(fn.z)) ? 0
                          : (Math.Abs(fn.y) >= Math.Abs(fn.z) ? 1 : 2);
                Vector2f ChartUV(Vector3d p) {
                    Vector3d r = (p - box.Min) * invDiag;
                    if (chart == 0) return new Vector2f((float)r.y + 0.1f, (float)r.z + 0.2f);
                    if (chart == 1) return new Vector2f((float)r.x + 0.4f, (float)r.z + 0.5f);
                    return new Vector2f((float)r.x + 0.7f, (float)r.y + 0.8f);
                }
                int ua = seamUVLayer.AppendUV(ChartUV(pa));
                int ub = seamUVLayer.AppendUV(ChartUV(pb));
                int uc = seamUVLayer.AppendUV(ChartUV(pc));
                seamUVLayer.TriangleUVs.Add(new Index3i(ua, ub, uc));
            }
            return m;
        }

        public static RichScene GenerateRichScene(int seed)
        {
            var rng = new Random(seed);
            var rs = new RichScene { Seed = seed };
            int meshCount = rng.Next(1, 4);
            rs.HasNormals = rng.NextDouble() < 0.85;
            rs.HasColors = rng.NextDouble() < 0.85;
            rs.HasPerVertexUVs = rng.NextDouble() < 0.85;
            rs.HasSeamUVLayer = rng.NextDouble() < 0.50;
            rs.HasGroups = rng.NextDouble() < 0.75;
            rs.HasMaterials = rng.NextDouble() < 0.65;
            rs.IsShifted500k = rng.NextDouble() < 0.30;

            string[] units = { "millimeter", "centimeter", "meter", "inch", "foot", "micron" };
            rs.ThreeMFUnit = units[rng.Next(units.Length)];

            Vector3d globalShift = rs.IsShifted500k
                ? new Vector3d(500000.0, RandRange(rng, -50000, 50000), RandRange(rng, -50000, 50000))
                : Vector3d.Zero;

            double cursorX = 0;
            var tags = new List<string>();
            for (int mi = 0; mi < meshCount; ++mi) {
                double size = RandRange(rng, 0.8, 3.0);
                int shapeKind = rng.Next(3);
                Vector3d center = globalShift + new Vector3d(cursorX + size, RandRange(rng, -1, 1), RandRange(rng, -1, 1));
                cursorX += 2.5 * size + 0.5;

                DMesh3 m = MakeRichMesh(rng, shapeKind, center, size, rs.HasNormals, rs.HasColors, rs.HasPerVertexUVs, rs.HasGroups, out DenseUVMesh seamUV);
                var wm = new WriteMesh(m, $"Part_{seed}_{mi}");
                if (rs.HasSeamUVLayer) wm.UVs = seamUV;

                if (rs.HasMaterials) {
                    int nMat = rng.Next(1, 4);
                    wm.Materials = new List<GenericMaterial>();
                    for (int k = 0; k < nMat; ++k) {
                        wm.Materials.Add(new OBJMaterial {
                            name = $"Mat_{seed}_{mi}_{k}",
                            id = k,
                            Kd = new Vector3f((float)Math.Round(rng.NextDouble(), 3), (float)Math.Round(rng.NextDouble(), 3), (float)Math.Round(rng.NextDouble(), 3)),
                            d = (float)Math.Round(0.4 + 0.6 * rng.NextDouble(), 3)
                        });
                    }
                    var tmap = new IndexMap(false, m.MaxTriangleID);
                    int ti = 0;
                    foreach (int t in m.TriangleIndices()) {
                        tmap[t] = (ti % (nMat + (mi == 0 ? 0 : 1))) < nMat ? (ti % nMat) : -1;
                        ti++;
                    }
                    wm.TriToMaterialMap = tmap;
                }
                rs.WriteMeshes.Add(wm);

                // Build a random 3MF transform (identity, translation, rotation+translation, or mirrored!)
                int xfKind = rng.Next(4);
                if (xfKind == 0) rs.ThreeMFTransforms.Add(ThreeMFTransform.Identity);
                else if (xfKind == 1) rs.ThreeMFTransforms.Add(ThreeMFTransform.FromTranslation(new Vector3d(RandRange(rng, -5, 5), RandRange(rng, -5, 5), RandRange(rng, -5, 5))));
                else if (xfKind == 2) {
                    Vector3d ax = new Vector3d(RandRange(rng, -1, 1), RandRange(rng, -1, 1), RandRange(rng, -1, 1));
                    if (ax.LengthSquared < 1e-6) ax = Vector3d.AxisZ;
                    rs.ThreeMFTransforms.Add(ThreeMFTransform.FromRotationTranslation(Quaterniond.AxisAngleD(ax.Normalized, RandRange(rng, 10, 170)), new Vector3d(RandRange(rng, -2, 2), RandRange(rng, -2, 2), RandRange(rng, -2, 2))));
                } else {
                    // Mirrored + anisotropic scaling (det < 0!)
                    Matrix3d lin = new Matrix3d(-RandRange(rng, 0.5, 2.0), 0, 0, 0, RandRange(rng, 0.5, 2.0), 0, 0, 0, RandRange(rng, 0.5, 2.0));
                    rs.ThreeMFTransforms.Add(new ThreeMFTransform(lin, new Vector3d(RandRange(rng, -3, 3), RandRange(rng, -3, 3), RandRange(rng, -3, 3))));
                }
            }

            if (rs.HasNormals) tags.Add("N");
            if (rs.HasColors) tags.Add("C");
            if (rs.HasPerVertexUVs) tags.Add("UV");
            if (rs.HasSeamUVLayer) tags.Add("SeamUV");
            if (rs.HasGroups) tags.Add("G");
            if (rs.HasMaterials) tags.Add("Mat");
            if (rs.IsShifted500k) tags.Add("500k");
            rs.Summary = $"seed={seed} meshes={meshCount} [{string.Join(",", tags)}] unit={rs.ThreeMFUnit}";
            return rs;
        }

        // ============ External-program quirky file generators (written independently of library io/) ============

        /// <summary>
        /// Writes a valid external-program OBJ file with chosen quirks: negative indices, polygons (quads/L-polys),
        /// UV seams, crease normals, mixed line endings (\r\n, \r, \n), vertex colors, multiple materials, object/group names.
        /// </summary>
        public static (string objText, string mtlText, string desc) GenerateExternalOBJ(int seed)
        {
            var rng = new Random(seed);
            bool negIdx = rng.NextDouble() < 0.5;
            bool useQuads = rng.NextDouble() < 0.6;
            bool mixedEol = rng.NextDouble() < 0.5;
            bool hasColors = rng.NextDouble() < 0.5;
            bool hasSeamUVs = rng.NextDouble() < 0.7;
            bool hasCreaseNormals = rng.NextDouble() < 0.7;
            bool hasMtl = rng.NextDouble() < 0.6;
            bool shift500k = rng.NextDouble() < 0.3;

            string[] eols = mixedEol ? new[] { "\r\n", "\n", "\r" } : new[] { "\n" };
            string Eol(int i) => eols[i % eols.Length];

            Vector3d sh = shift500k ? new Vector3d(500000, -12000, 34000) : Vector3d.Zero;
            double sx = RandRange(rng, 1.0, 4.0), sy = RandRange(rng, 1.0, 4.0), sz = RandRange(rng, 1.0, 4.0);
            Vector3d[] v = {
                sh + new Vector3d(0, 0, 0), sh + new Vector3d(sx, 0, 0), sh + new Vector3d(sx, sy, 0), sh + new Vector3d(0, sy, 0),
                sh + new Vector3d(0, 0, sz), sh + new Vector3d(sx, 0, sz), sh + new Vector3d(sx, sy, sz), sh + new Vector3d(0, sy, sz)
            };
            int[][] quads = {
                new[] { 0, 3, 2, 1 }, // -Z
                new[] { 4, 5, 6, 7 }, // +Z
                new[] { 0, 1, 5, 4 }, // -Y
                new[] { 2, 3, 7, 6 }, // +Y
                new[] { 0, 4, 7, 3 }, // -X
                new[] { 1, 2, 6, 5 }  // +X
            };
            Vector3f[] fNorms = {
                new Vector3f(0, 0, -1), new Vector3f(0, 0, 1),
                new Vector3f(0, -1, 0), new Vector3f(0, 1, 0),
                new Vector3f(-1, 0, 0), new Vector3f(1, 0, 0)
            };

            var sb = new StringBuilder();
            var mtl = hasMtl ? new StringBuilder() : null;
            int lc = 0;
            sb.Append($"# external OBJ seed={seed}").Append(Eol(lc++));
            if (hasMtl) {
                sb.Append($"mtllib ext_{seed}.mtl").Append(Eol(lc++));
                mtl.Append($"newmtl RedMat").Append(Eol(0));
                mtl.Append($"Kd 0.8 0.2 0.1").Append(Eol(1));
                mtl.Append($"d 1.0").Append(Eol(2));
                mtl.Append($"newmtl Blue Mat").Append(Eol(0)); // space in material name!
                mtl.Append($"Kd 0.1 0.3 0.9").Append(Eol(1));
                mtl.Append($"d 0.75").Append(Eol(2));
            }
            sb.Append($"o ExtBox_{seed}").Append(Eol(lc++));

            for (int i = 0; i < 8; ++i) {
                if (hasColors) {
                    float r = rng.Next(0, 256) / 255f, g = rng.Next(0, 256) / 255f, b = rng.Next(0, 256) / 255f;
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R} {3:F6} {4:F6} {5:F6}", v[i].x, v[i].y, v[i].z, r, g, b)).Append(Eol(lc++));
                } else {
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R}", v[i].x, v[i].y, v[i].z)).Append(Eol(lc++));
                }
            }

            if (hasCreaseNormals) {
                for (int fi = 0; fi < 6; ++fi)
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "vn {0:F6} {1:F6} {2:F6}", fNorms[fi].x, fNorms[fi].y, fNorms[fi].z)).Append(Eol(lc++));
            }
            if (hasSeamUVs) {
                // 6 distinct face UV charts -> 24 vt entries, genuine seams at every box edge!
                for (int fi = 0; fi < 6; ++fi) {
                    float u0 = fi * 0.15f, v0 = (fi % 2) * 0.4f;
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "vt {0:F6} {1:F6}", u0, v0)).Append(Eol(lc++));
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "vt {0:F6} {1:F6}", u0 + 0.12f, v0)).Append(Eol(lc++));
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "vt {0:F6} {1:F6}", u0 + 0.12f, v0 + 0.35f)).Append(Eol(lc++));
                    sb.Append(string.Format(CultureInfo.InvariantCulture, "vt {0:F6} {1:F6}", u0, v0 + 0.35f)).Append(Eol(lc++));
                }
            }

            string FmtCorner(int vi0, int ti0, int ni0)
            {
                int vi = negIdx ? (vi0 - 8) : (vi0 + 1);
                int ti = hasSeamUVs ? (negIdx ? (ti0 - 24) : (ti0 + 1)) : 0;
                int ni = hasCreaseNormals ? (negIdx ? (ni0 - 6) : (ni0 + 1)) : 0;
                if (hasSeamUVs && hasCreaseNormals) return $"{vi}/{ti}/{ni}";
                if (hasSeamUVs) return $"{vi}/{ti}";
                if (hasCreaseNormals) return $"{vi}//{ni}";
                return $"{vi}";
            }

            for (int fi = 0; fi < 6; ++fi) {
                sb.Append($"g FaceGroup_{fi / 2}").Append(Eol(lc++));
                if (hasMtl) sb.Append(fi < 3 ? "usemtl RedMat" : "usemtl Blue Mat").Append(Eol(lc++));
                int[] q = quads[fi];
                if (useQuads) {
                    sb.Append($"f {FmtCorner(q[0], fi * 4 + 0, fi)} {FmtCorner(q[1], fi * 4 + 1, fi)} {FmtCorner(q[2], fi * 4 + 2, fi)} {FmtCorner(q[3], fi * 4 + 3, fi)}").Append(Eol(lc++));
                } else {
                    sb.Append($"f {FmtCorner(q[0], fi * 4 + 0, fi)} {FmtCorner(q[1], fi * 4 + 1, fi)} {FmtCorner(q[2], fi * 4 + 2, fi)}").Append(Eol(lc++));
                    sb.Append($"f {FmtCorner(q[0], fi * 4 + 0, fi)} {FmtCorner(q[2], fi * 4 + 2, fi)} {FmtCorner(q[3], fi * 4 + 3, fi)}").Append(Eol(lc++));
                }
            }

            string desc = $"extOBJ seed={seed} neg={negIdx} quad={useQuads} eol={mixedEol} C={hasColors} UV={hasSeamUVs} N={hasCreaseNormals} Mtl={hasMtl} 500k={shift500k}";
            return (sb.ToString(), mtl?.ToString(), desc);
        }

        /// <summary>
        /// Writes a valid external-program PLY (ASCII, binary_little_endian, or binary_big_endian) with extra scalar/list
        /// properties, double/float positions, ushort/uchar colors, UVs, normals, and quad/tri faces.
        /// </summary>
        public static (byte[] plyBytes, string desc) GenerateExternalPLY(int seed)
        {
            var rng = new Random(seed);
            int fmtRoll = rng.Next(3); // 0=ascii, 1=binLE, 2=binBE
            bool isAscii = fmtRoll == 0, isBig = fmtRoll == 2;
            bool useDouble = rng.NextDouble() < 0.7;
            bool useUshortColor = rng.NextDouble() < 0.5;
            bool extraProps = rng.NextDouble() < 0.7;
            bool useQuads = rng.NextDouble() < 0.5;
            bool shift500k = useDouble && rng.NextDouble() < 0.4;

            Vector3d sh = shift500k ? new Vector3d(500000, 12345, -6789) : Vector3d.Zero;
            double sx = RandRange(rng, 1.0, 3.0), sy = RandRange(rng, 1.0, 3.0), sz = RandRange(rng, 1.0, 3.0);
            Vector3d[] v = {
                sh + new Vector3d(0, 0, 0), sh + new Vector3d(sx, 0, 0), sh + new Vector3d(sx, sy, 0), sh + new Vector3d(0, sy, 0),
                sh + new Vector3d(0, 0, sz), sh + new Vector3d(sx, 0, sz), sh + new Vector3d(sx, sy, sz), sh + new Vector3d(0, sy, sz)
            };
            Vector3f[] n = new Vector3f[8];
            int[] cr = new int[8], cg = new int[8], cb = new int[8];
            float[] su = new float[8], tv = new float[8];
            int cMax = useUshortColor ? 65535 : 255;
            Vector3d ctr = sh + new Vector3d(0.5 * sx, 0.5 * sy, 0.5 * sz);
            for (int i = 0; i < 8; ++i) {
                Vector3d dn = (v[i] - ctr).Normalized;
                n[i] = new Vector3f((float)dn.x, (float)dn.y, (float)dn.z);
                cr[i] = rng.Next(0, cMax + 1); cg[i] = rng.Next(0, cMax + 1); cb[i] = rng.Next(0, cMax + 1);
                su[i] = (float)Math.Round(rng.NextDouble(), 4); tv[i] = (float)Math.Round(rng.NextDouble(), 4);
            }
            int[][] quads = {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 },
                new[] { 2, 3, 7, 6 }, new[] { 0, 4, 7, 3 }, new[] { 1, 2, 6, 5 }
            };
            int nFaces = useQuads ? 6 : 12;

            var hdr = new StringBuilder();
            hdr.Append("ply\n");
            hdr.Append($"format {(isAscii ? "ascii" : (isBig ? "binary_big_endian" : "binary_little_endian"))} 1.0\n");
            hdr.Append($"comment external PLY seed={seed}\n");
            hdr.Append($"element vertex 8\n");
            string pType = useDouble ? "double" : "float";
            hdr.Append($"property {pType} x\nproperty {pType} y\nproperty {pType} z\n");
            if (extraProps) hdr.Append("property float confidence\n");
            hdr.Append("property float nx\nproperty float ny\nproperty float nz\n");
            string cType = useUshortColor ? "ushort" : "uchar";
            hdr.Append($"property {cType} red\nproperty {cType} green\nproperty {cType} blue\n");
            if (extraProps) hdr.Append("property uchar alpha\n");
            hdr.Append("property float texture_u\nproperty float texture_v\n");
            hdr.Append($"element face {nFaces}\n");
            hdr.Append("property list uchar int vertex_indices\n");
            if (extraProps) hdr.Append("property float face_quality\n");
            hdr.Append("end_header\n");

            using (var ms = new MemoryStream()) {
                byte[] hb = Encoding.ASCII.GetBytes(hdr.ToString());
                ms.Write(hb, 0, hb.Length);

                void WriteBin(byte[] raw) { if (isBig && raw.Length > 1) Array.Reverse(raw); ms.Write(raw, 0, raw.Length); }

                if (isAscii) {
                    var body = new StringBuilder();
                    for (int i = 0; i < 8; ++i) {
                        if (useDouble) body.AppendFormat(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", v[i].x, v[i].y, v[i].z);
                        else body.AppendFormat(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", (float)v[i].x, (float)v[i].y, (float)v[i].z);
                        if (extraProps) body.Append(" 0.95");
                        body.AppendFormat(CultureInfo.InvariantCulture, " {0:R} {1:R} {2:R} {3} {4} {5}", n[i].x, n[i].y, n[i].z, cr[i], cg[i], cb[i]);
                        if (extraProps) body.Append(" 255");
                        body.AppendFormat(CultureInfo.InvariantCulture, " {0:R} {1:R}\n", su[i], tv[i]);
                    }
                    foreach (var q in quads) {
                        if (useQuads) {
                            body.Append($"4 {q[0]} {q[1]} {q[2]} {q[3]}");
                            if (extraProps) body.Append(" 1.0");
                            body.Append('\n');
                        } else {
                            body.Append($"3 {q[0]} {q[1]} {q[2]}{(extraProps ? " 1.0" : "")}\n");
                            body.Append($"3 {q[0]} {q[2]} {q[3]}{(extraProps ? " 1.0" : "")}\n");
                        }
                    }
                    byte[] bb = Encoding.ASCII.GetBytes(body.ToString());
                    ms.Write(bb, 0, bb.Length);
                } else {
                    for (int i = 0; i < 8; ++i) {
                        if (useDouble) { WriteBin(BitConverter.GetBytes(v[i].x)); WriteBin(BitConverter.GetBytes(v[i].y)); WriteBin(BitConverter.GetBytes(v[i].z)); }
                        else { WriteBin(BitConverter.GetBytes((float)v[i].x)); WriteBin(BitConverter.GetBytes((float)v[i].y)); WriteBin(BitConverter.GetBytes((float)v[i].z)); }
                        if (extraProps) WriteBin(BitConverter.GetBytes(0.95f));
                        WriteBin(BitConverter.GetBytes(n[i].x)); WriteBin(BitConverter.GetBytes(n[i].y)); WriteBin(BitConverter.GetBytes(n[i].z));
                        if (useUshortColor) { WriteBin(BitConverter.GetBytes((ushort)cr[i])); WriteBin(BitConverter.GetBytes((ushort)cg[i])); WriteBin(BitConverter.GetBytes((ushort)cb[i])); }
                        else { ms.WriteByte((byte)cr[i]); ms.WriteByte((byte)cg[i]); ms.WriteByte((byte)cb[i]); }
                        if (extraProps) ms.WriteByte(255);
                        WriteBin(BitConverter.GetBytes(su[i])); WriteBin(BitConverter.GetBytes(tv[i]));
                    }
                    foreach (var q in quads) {
                        if (useQuads) {
                            ms.WriteByte(4);
                            foreach (int idx in q) WriteBin(BitConverter.GetBytes(idx));
                            if (extraProps) WriteBin(BitConverter.GetBytes(1.0f));
                        } else {
                            ms.WriteByte(3); WriteBin(BitConverter.GetBytes(q[0])); WriteBin(BitConverter.GetBytes(q[1])); WriteBin(BitConverter.GetBytes(q[2]));
                            if (extraProps) WriteBin(BitConverter.GetBytes(1.0f));
                            ms.WriteByte(3); WriteBin(BitConverter.GetBytes(q[0])); WriteBin(BitConverter.GetBytes(q[2])); WriteBin(BitConverter.GetBytes(q[3]));
                            if (extraProps) WriteBin(BitConverter.GetBytes(1.0f));
                        }
                    }
                }
                string fmtName = isAscii ? "ascii" : (isBig ? "binBE" : "binLE");
                string desc = $"extPLY seed={seed} fmt={fmtName} dbl={useDouble} u16col={useUshortColor} extra={extraProps} quad={useQuads} 500k={shift500k}";
                return (ms.ToArray(), desc);
            }
        }

        /// <summary>
        /// Writes a valid external-program 3MF archive with shared component instances, nested transforms,
        /// mirroring, custom unit, and optional secondary production-extension model part with its own unit!
        /// </summary>
        public static (byte[] zipBytes, string desc) GenerateExternal3MF(int seed, bool forceSecondaryDiffUnit = false)
        {
            var rng = new Random(seed);
            string[] units = { "millimeter", "centimeter", "meter", "inch" };
            string mainUnit = units[rng.Next(units.Length)];
            bool useSecondary = forceSecondaryDiffUnit || rng.NextDouble() < 0.35;
            string secUnit = forceSecondaryDiffUnit ? (mainUnit == "meter" ? "millimeter" : "meter") : units[rng.Next(units.Length)];
            bool mirror = rng.NextDouble() < 0.5;
            double tx1 = Math.Round(RandRange(rng, 2, 8), 3), ty1 = Math.Round(RandRange(rng, -3, 3), 3), tz1 = Math.Round(RandRange(rng, -3, 3), 3);
            double sx = mirror ? -1.5 : 1.5;

            string mainModelXml;
            string secModelXml = null;
            if (!useSecondary) {
                mainModelXml =
$@"<?xml version=""1.0"" encoding=""UTF-8""?>
<model unit=""{mainUnit}"" xmlns=""http://schemas.microsoft.com/3dmanufacturing/core/2015/02"">
  <resources>
    <object id=""1"" name=""UnitCube"" type=""model"">
      <mesh>
        <vertices>
          <vertex x=""0"" y=""0"" z=""0""/><vertex x=""1"" y=""0"" z=""0""/><vertex x=""1"" y=""1"" z=""0""/><vertex x=""0"" y=""1"" z=""0""/>
          <vertex x=""0"" y=""0"" z=""1""/><vertex x=""1"" y=""0"" z=""1""/><vertex x=""1"" y=""1"" z=""1""/><vertex x=""0"" y=""1"" z=""1""/>
        </vertices>
        <triangles>
          <triangle v1=""0"" v2=""2"" v3=""1""/><triangle v1=""0"" v2=""3"" v3=""2""/>
          <triangle v1=""4"" v2=""5"" v3=""6""/><triangle v1=""4"" v2=""6"" v3=""7""/>
          <triangle v1=""0"" v2=""1"" v3=""5""/><triangle v1=""0"" v2=""5"" v3=""4""/>
          <triangle v1=""2"" v2=""3"" v3=""7""/><triangle v1=""2"" v2=""7"" v3=""6""/>
          <triangle v1=""0"" v2=""4"" v3=""7""/><triangle v1=""0"" v2=""7"" v3=""3""/>
          <triangle v1=""1"" v2=""2"" v3=""6""/><triangle v1=""1"" v2=""6"" v3=""5""/>
        </triangles>
      </mesh>
    </object>
    <object id=""2"" name=""Assembly"" type=""model"">
      <components>
        <component objectid=""1"" transform=""1 0 0 0 1 0 0 0 1 0 0 0""/>
        <component objectid=""1"" transform=""{sx.ToString(CultureInfo.InvariantCulture)} 0 0 0 1 0 0 0 1 {tx1.ToString(CultureInfo.InvariantCulture)} {ty1.ToString(CultureInfo.InvariantCulture)} {tz1.ToString(CultureInfo.InvariantCulture)}""/>
      </components>
    </object>
  </resources>
  <build>
    <item objectid=""2"" transform=""1 0 0 0 1 0 0 0 1 0 0 0""/>
    <item objectid=""1"" transform=""1 0 0 0 1 0 0 0 1 0 5 0""/>
  </build>
</model>";
            } else {
                secModelXml =
$@"<?xml version=""1.0"" encoding=""UTF-8""?>
<model unit=""{secUnit}"" xmlns=""http://schemas.microsoft.com/3dmanufacturing/core/2015/02"">
  <resources>
    <object id=""10"" name=""ExtPart"" type=""model"">
      <mesh>
        <vertices>
          <vertex x=""0"" y=""0"" z=""0""/><vertex x=""1"" y=""0"" z=""0""/><vertex x=""1"" y=""1"" z=""0""/><vertex x=""0"" y=""1"" z=""0""/>
          <vertex x=""0"" y=""0"" z=""1""/><vertex x=""1"" y=""0"" z=""1""/><vertex x=""1"" y=""1"" z=""1""/><vertex x=""0"" y=""1"" z=""1""/>
        </vertices>
        <triangles>
          <triangle v1=""0"" v2=""2"" v3=""1""/><triangle v1=""0"" v2=""3"" v3=""2""/>
          <triangle v1=""4"" v2=""5"" v3=""6""/><triangle v1=""4"" v2=""6"" v3=""7""/>
          <triangle v1=""0"" v2=""1"" v3=""5""/><triangle v1=""0"" v2=""5"" v3=""4""/>
          <triangle v1=""2"" v2=""3"" v3=""7""/><triangle v1=""2"" v2=""7"" v3=""6""/>
          <triangle v1=""0"" v2=""4"" v3=""7""/><triangle v1=""0"" v2=""7"" v3=""3""/>
          <triangle v1=""1"" v2=""2"" v3=""6""/><triangle v1=""1"" v2=""6"" v3=""5""/>
        </triangles>
      </mesh>
    </object>
  </resources>
  <build/>
</model>";
                mainModelXml =
$@"<?xml version=""1.0"" encoding=""UTF-8""?>
<model unit=""{mainUnit}"" xmlns=""http://schemas.microsoft.com/3dmanufacturing/core/2015/02"" xmlns:p=""http://schemas.microsoft.com/3dmanufacturing/production/2015/06"">
  <resources>
    <object id=""2"" name=""ProdAssembly"" type=""model"">
      <components>
        <component p:path=""/3D/Objects/part1.model"" objectid=""10"" transform=""1 0 0 0 1 0 0 0 1 0 0 0""/>
      </components>
    </object>
  </resources>
  <build>
    <item objectid=""2""/>
  </build>
</model>";
            }

            string relsXml = @"<?xml version=""1.0"" encoding=""UTF-8""?>
<Relationships xmlns=""http://schemas.openxmlformats.org/package/2006/relationships"">
  <Relationship Target=""/3D/3dmodel.model"" Id=""rel0"" Type=""http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel""/>
</Relationships>";
            string ctXml = @"<?xml version=""1.0"" encoding=""UTF-8""?>
<Types xmlns=""http://schemas.openxmlformats.org/package/2006/content-types"">
  <Default Extension=""rels"" ContentType=""application/vnd.openxmlformats-package.relationships+xml""/>
  <Default Extension=""model"" ContentType=""application/vnd.ms-package.3dmanufacturing-3dmodel+xml""/>
</Types>";

            using (var ms = new MemoryStream()) {
                using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                    void AddText(string name, string content) {
                        var e = zip.CreateEntry(name);
                        using (var w = new StreamWriter(e.Open(), new UTF8Encoding(false))) w.Write(content);
                    }
                    AddText("[Content_Types].xml", ctXml);
                    AddText("_rels/.rels", relsXml);
                    AddText("3D/3dmodel.model", mainModelXml);
                    if (secModelXml != null) AddText("3D/Objects/part1.model", secModelXml);
                }
                string desc = $"ext3MF seed={seed} mainUnit={mainUnit} sec={useSecondary}({secUnit}) mirror={mirror}";
                return (ms.ToArray(), desc);
            }
        }

        /// <summary>
        /// Writes a valid external-program GLB with instanced mesh across 2 nodes, nested parent-child TRS/matrix,
        /// normalized UBYTE COLOR_0 (VEC4) and USHORT TEXCOORD_0, USHORT indices, interleaved byteStride,
        /// and optional anisotropic/mirrored scaling!
        /// </summary>
        public static (byte[] glbBytes, string desc) GenerateExternalGLB(int seed, bool forceAnisoMirror = false)
        {
            var rng = new Random(seed);
            bool interleaved = rng.NextDouble() < 0.5;
            bool anisoScale = forceAnisoMirror || rng.NextDouble() < 0.35;
            bool mirror = forceAnisoMirror || rng.NextDouble() < 0.5;
            bool useVec4Color = rng.NextDouble() < 0.6;
            bool useMatrix = rng.NextDouble() < 0.5;

            // Build a 24-vertex box (split normals & UV seams per face!)
            var pos = new List<Vector3f>();
            var norm = new List<Vector3f>();
            var col = new List<byte[]>();
            var uv = new List<ushort[]>();
            var idx = new List<ushort>();

            Vector3f[] fv = {
                new Vector3f(0,0,0), new Vector3f(1,0,0), new Vector3f(1,1,0), new Vector3f(0,1,0),
                new Vector3f(0,0,1), new Vector3f(1,0,1), new Vector3f(1,1,1), new Vector3f(0,1,1)
            };
            int[][] quads = {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 },
                new[] { 2, 3, 7, 6 }, new[] { 0, 4, 7, 3 }, new[] { 1, 2, 6, 5 }
            };
            Vector3f[] fn = {
                new Vector3f(0,0,-1), new Vector3f(0,0,1), new Vector3f(0,-1,0),
                new Vector3f(0,1,0), new Vector3f(-1,0,0), new Vector3f(1,0,0)
            };
            for (int f = 0; f < 6; ++f) {
                int baseV = pos.Count;
                byte r = (byte)rng.Next(0, 256), g = (byte)rng.Next(0, 256), b = (byte)rng.Next(0, 256);
                for (int k = 0; k < 4; ++k) {
                    pos.Add(fv[quads[f][k]]);
                    norm.Add(fn[f]);
                    col.Add(useVec4Color ? new byte[] { r, g, b, 200 } : new byte[] { r, g, b, 255 });
                    uv.Add(new ushort[] { (ushort)((k == 1 || k == 2) ? 65535 : 0), (ushort)((k >= 2) ? 65535 : 0) });
                }
                idx.Add((ushort)(baseV + 0)); idx.Add((ushort)(baseV + 1)); idx.Add((ushort)(baseV + 2));
                idx.Add((ushort)(baseV + 0)); idx.Add((ushort)(baseV + 2)); idx.Add((ushort)(baseV + 3));
            }

            using (var bin = new MemoryStream()) {
                int posOff, normOff, colOff, uvOff, idxOff;
                int vStride = 0;
                int vCount = pos.Count;
                if (interleaved) {
                    // 12(pos) + 12(norm) + 4(col) + 4(uv) = 32 bytes per vertex
                    vStride = 32;
                    posOff = 0; normOff = 12; colOff = 24; uvOff = 28;
                    for (int i = 0; i < vCount; ++i) {
                        bin.Write(BitConverter.GetBytes(pos[i].x), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].y), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].z), 0, 4);
                        bin.Write(BitConverter.GetBytes(norm[i].x), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].y), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].z), 0, 4);
                        bin.Write(col[i], 0, 4);
                        bin.Write(BitConverter.GetBytes(uv[i][0]), 0, 2); bin.Write(BitConverter.GetBytes(uv[i][1]), 0, 2);
                    }
                    idxOff = (int)bin.Length;
                    foreach (ushort ii in idx) bin.Write(BitConverter.GetBytes(ii), 0, 2);
                } else {
                    posOff = 0;
                    for (int i = 0; i < vCount; ++i) { bin.Write(BitConverter.GetBytes(pos[i].x), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].y), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].z), 0, 4); }
                    normOff = (int)bin.Length;
                    for (int i = 0; i < vCount; ++i) { bin.Write(BitConverter.GetBytes(norm[i].x), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].y), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].z), 0, 4); }
                    colOff = (int)bin.Length;
                    int colElemBytes = useVec4Color ? 4 : 3;
                    for (int i = 0; i < vCount; ++i) bin.Write(col[i], 0, colElemBytes);
                    int colByteLen = vCount * colElemBytes;
                    while (bin.Length % 4 != 0) bin.WriteByte(0);
                    uvOff = (int)bin.Length;
                    for (int i = 0; i < vCount; ++i) { bin.Write(BitConverter.GetBytes(uv[i][0]), 0, 2); bin.Write(BitConverter.GetBytes(uv[i][1]), 0, 2); }
                    while (bin.Length % 4 != 0) bin.WriteByte(0);
                    idxOff = (int)bin.Length;
                    foreach (ushort ii in idx) bin.Write(BitConverter.GetBytes(ii), 0, 2);
                }
                while (bin.Length % 4 != 0) bin.WriteByte(0);
                byte[] binBytes = bin.ToArray();

                double sx = anisoScale ? (mirror ? -1000.0 : 1000.0) : (mirror ? -1.5 : 1.5);
                double sy = 1.0;
                double sz = anisoScale ? 0.001 : 2.0;

                string node1Xf = useMatrix
                    ? $"\"matrix\":[{sx.ToString(CultureInfo.InvariantCulture)},0,0,0, 0,{sy.ToString(CultureInfo.InvariantCulture)},0,0, 0,0,{sz.ToString(CultureInfo.InvariantCulture)},0, 5,0,0,1]"
                    : $"\"translation\":[5,0,0],\"scale\":[{sx.ToString(CultureInfo.InvariantCulture)},{sy.ToString(CultureInfo.InvariantCulture)},{sz.ToString(CultureInfo.InvariantCulture)}]";

                int nonInterColLen = vCount * (useVec4Color ? 4 : 3);
                string bvJson = interleaved
                    ? $"[{{\"buffer\":0,\"byteOffset\":0,\"byteLength\":{vCount * 32},\"byteStride\":32}},{{\"buffer\":0,\"byteOffset\":{idxOff},\"byteLength\":{idx.Count * 2}}}]"
                    : $"[{{\"buffer\":0,\"byteOffset\":{posOff},\"byteLength\":{vCount * 12}}},{{\"buffer\":0,\"byteOffset\":{normOff},\"byteLength\":{vCount * 12}}},{{\"buffer\":0,\"byteOffset\":{colOff},\"byteLength\":{nonInterColLen}}},{{\"buffer\":0,\"byteOffset\":{uvOff},\"byteLength\":{vCount * 4}}},{{\"buffer\":0,\"byteOffset\":{idxOff},\"byteLength\":{idx.Count * 2}}}]";

                string accJson = interleaved
                    ? $"[{{\"bufferView\":0,\"byteOffset\":0,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,1]}}," +
                      $"{{\"bufferView\":0,\"byteOffset\":12,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\"}}," +
                      $"{{\"bufferView\":0,\"byteOffset\":24,\"componentType\":5121,\"normalized\":true,\"count\":{vCount},\"type\":\"{(useVec4Color ? "VEC4" : "VEC3")}\"}}," +
                      $"{{\"bufferView\":0,\"byteOffset\":28,\"componentType\":5123,\"normalized\":true,\"count\":{vCount},\"type\":\"VEC2\"}}," +
                      $"{{\"bufferView\":1,\"byteOffset\":0,\"componentType\":5123,\"count\":{idx.Count},\"type\":\"SCALAR\"}}]"
                    : $"[{{\"bufferView\":0,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,1]}}," +
                      $"{{\"bufferView\":1,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\"}}," +
                      $"{{\"bufferView\":2,\"componentType\":5121,\"normalized\":true,\"count\":{vCount},\"type\":\"{(useVec4Color ? "VEC4" : "VEC3")}\"}}," +
                      $"{{\"bufferView\":3,\"componentType\":5123,\"normalized\":true,\"count\":{vCount},\"type\":\"VEC2\"}}," +
                      $"{{\"bufferView\":4,\"componentType\":5123,\"count\":{idx.Count},\"type\":\"SCALAR\"}}]";

                string json =
                    $"{{\"asset\":{{\"version\":\"2.0\"}},\"scene\":0,\"scenes\":[{{\"nodes\":[0]}}]," +
                    $"\"nodes\":[{{\"translation\":[1,2,3],\"children\":[1,2]}},{{\"mesh\":0,\"translation\":[0,0,0]}},{{\"mesh\":0,{node1Xf}}}]," +
                    $"\"meshes\":[{{\"name\":\"SharedBox_{seed}\",\"primitives\":[{{\"attributes\":{{\"POSITION\":0,\"NORMAL\":1,\"COLOR_0\":2,\"TEXCOORD_0\":3}},\"indices\":4,\"mode\":4}}]}}]," +
                    $"\"buffers\":[{{\"byteLength\":{binBytes.Length}}}],\"bufferViews\":{bvJson},\"accessors\":{accJson}}}";

                byte[] jb = Encoding.UTF8.GetBytes(json);
                int jPad = (4 - (jb.Length % 4)) % 4;
                int jLen = jb.Length + jPad;
                uint totalLen = (uint)(12 + 8 + jLen + 8 + binBytes.Length);

                using (var outMs = new MemoryStream()) {
                    outMs.Write(Encoding.ASCII.GetBytes("glTF"), 0, 4);
                    outMs.Write(BitConverter.GetBytes((uint)2), 0, 4);
                    outMs.Write(BitConverter.GetBytes(totalLen), 0, 4);
                    outMs.Write(BitConverter.GetBytes((uint)jLen), 0, 4);
                    outMs.Write(BitConverter.GetBytes((uint)0x4E4F534Au), 0, 4);
                    outMs.Write(jb, 0, jb.Length);
                    for (int p = 0; p < jPad; ++p) outMs.WriteByte(0x20);
                    outMs.Write(BitConverter.GetBytes((uint)binBytes.Length), 0, 4);
                    outMs.Write(BitConverter.GetBytes((uint)0x004E4942u), 0, 4);
                    outMs.Write(binBytes, 0, binBytes.Length);
                    string desc = $"extGLB seed={seed} inter={interleaved} aniso={anisoScale} mirror={mirror} vec4c={useVec4Color} mat={useMatrix}";
                    return (outMs.ToArray(), desc);
                }
            }
        }
    }
}
