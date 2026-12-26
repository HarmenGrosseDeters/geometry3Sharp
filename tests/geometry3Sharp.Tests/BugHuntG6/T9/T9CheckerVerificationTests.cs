using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T9
{
    /// <summary>
    /// Step 2 verification for Wave T9 independent checker:
    ///  - 20 known-answer cases across OBJ, PLY, STL, OFF, 3MF, glTF/GLB -> must yield 0/20 false alarms.
    ///  - 5 planted-fault probes targeting 5 distinct library files (OBJWriter, PLYReader, STLWriter,
    ///    ThreeMFReader, GLTFReader) with SHA-256 output digests to verify each planted fault changes
    ///    library output AND is caught by the independent checker.
    /// </summary>
    [Trait("Category", "BugHuntG6_T9")]
    public class T9CheckerVerificationTests
    {
        readonly ITestOutputHelper _out;
        public T9CheckerVerificationTests(ITestOutputHelper output) { _out = output; }
        static DMesh3 MakeUnitBox(Vector3d offset, bool n = false, bool c = false, bool uv = false, bool g = false)
        {
            var rng = new Random(101);
            return T9RandomSceneGenerator.MakeRichMesh(rng, 2, offset, 1.0, n, c, uv, g, out _);
        }

        static DMesh3 MakeRichBox(Vector3d offset, out DenseUVMesh seamUV)
        {
            var rng = new Random(202);
            return T9RandomSceneGenerator.MakeRichMesh(rng, 0, offset, 1.5, true, true, true, true, out seamUV);
        }

        static string HashBytes(byte[] data)
        {
            using (var sha = SHA256.Create()) {
                byte[] h = sha.ComputeHash(data);
                return BitConverter.ToString(h).Replace("-", "").Substring(0, 16);
            }
        }

        static string HashScene(T9IndependentParsers.ParsedScene s)
        {
            var sb = new StringBuilder();
            sb.Append(s.Meshes.Count).Append('|');
            foreach (var m in s.Meshes) {
                sb.Append(m.Name).Append(':').Append(m.Triangles.Count).Append(';');
                foreach (var t in m.Triangles) {
                    sb.AppendFormat(CultureInfo.InvariantCulture,
                        "{0:G9},{1:G9},{2:G9}|{3:G9},{4:G9},{5:G9}|{6:G9},{7:G9},{8:G9}|{9:G6},{10:G6},{11:G6}|{12:G6},{13:G6},{14:G6}|{15:G6},{16:G6}|g{17};",
                        t.Pa.x, t.Pa.y, t.Pa.z, t.Pb.x, t.Pb.y, t.Pb.z, t.Pc.x, t.Pc.y, t.Pc.z,
                        t.Na.x, t.Na.y, t.Na.z, t.Ca.x, t.Ca.y, t.Ca.z, t.UVa.x, t.UVa.y, t.GroupId);
                }
            }
            return HashBytes(Encoding.UTF8.GetBytes(sb.ToString()));
        }

        static (string err, string hash) CheckOBJWriteAndRead(
            List<WriteMesh> meshes, WriteOptions wopt, ReadOptions ropt, T9ContentOracle.CompareOptions cmp, bool withTempMtl = false)
        {
            string tmpDir = null;
            try {
                string objText;
                string mtlText = null;
                if (withTempMtl) {
                    tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_chk_" + Guid.NewGuid().ToString("N"));
                    Directory.CreateDirectory(tmpDir);
                    string mtlPath = Path.Combine(tmpDir, "test.mtl");
                    wopt.bWriteMaterials = true;
                    wopt.MaterialFilePath = mtlPath;
                    var sw = new StringWriter(CultureInfo.InvariantCulture);
                    var wr = new OBJWriter().Write(sw, meshes, wopt);
                    if (wr.code != IOCode.Ok) return ($"OBJWriter failed: {wr.code} {wr.message}", "ERR");
                    objText = sw.ToString();
                    if (File.Exists(mtlPath)) mtlText = File.ReadAllText(mtlPath);
                } else {
                    var sw = new StringWriter(CultureInfo.InvariantCulture);
                    var wr = new OBJWriter().Write(sw, meshes, wopt);
                    if (wr.code != IOCode.Ok) return ($"OBJWriter failed: {wr.code} {wr.message}", "ERR");
                    objText = sw.ToString();
                }

                // 1. Parse written OBJ with independent parser & compare against input WriteMeshes
                var parsedWritten = T9IndependentParsers.ParseOBJ(objText, mtlText);
                var expected = new T9IndependentParsers.ParsedScene { Format = "Input" };
                foreach (var wm in meshes) {
                    var dm = (DMesh3)wm.Mesh;
                    var pm = T9ContentOracle.FromDMesh3(dm, wm.Name, "", wm.UVs as DenseUVMesh);
                    if (wm.Materials != null && wm.TriToMaterialMap != null) {
                        int ti = 0;
                        foreach (int t in dm.TriangleIndices()) {
                            int mid = wm.TriToMaterialMap[t];
                            if (mid >= 0 && mid < wm.Materials.Count) pm.Triangles[ti].MaterialName = wm.Materials[mid].name;
                            ti++;
                        }
                    }
                    expected.Meshes.Add(pm);
                }
                string errW = T9ContentOracle.CompareScenes(expected, parsedWritten, cmp);
                if (errW != "") return ($"OBJ write mismatch: {errW}", HashBytes(Encoding.UTF8.GetBytes(objText)));

                // 2. Read back with library OBJReader
                var reader = new OBJReader();
                if (tmpDir != null) reader.MTLFileSearchPaths = new List<string> { tmpDir };
                var builder = new DMesh3Builder();
                var rr = reader.Read(new StringReader(objText), ropt, builder);
                if (rr.code != IOCode.Ok) return ($"OBJReader failed: {rr.code} {rr.message}", HashBytes(Encoding.UTF8.GetBytes(objText)));
                var readScene = T9ContentOracle.FromBuilder(builder);
                // When checking UV seams, DMesh3Builder only stores 1 UV per vertex (splits complex vertices when OBJReader uses Complex path),
                // so per-triangle corner UVs on readScene MUST still match expected!
                string errR = T9ContentOracle.CompareScenes(expected, readScene, cmp);
                if (errR != "") return ($"OBJ readback mismatch: {errR}", HashScene(readScene));
                return ("", HashBytes(Encoding.UTF8.GetBytes(objText)) + "/" + HashScene(readScene));
            } finally {
                if (tmpDir != null && Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true);
            }
        }

        [Fact]
        public void T9_KnownAnswer20_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            int passed = 0;

            void RunCase(int id, string name, Func<string> fn)
            {
                string err = fn();
                if (string.IsNullOrEmpty(err)) {
                    passed++;
                    _out.WriteLine($"[Known {id:D2}/20] PASS: {name}");
                } else {
                    failures.Add($"Known {id:D2} ({name}): {err}");
                    _out.WriteLine($"[Known {id:D2}/20] FAIL: {name} -> {err}");
                }
            }

            // 01. OBJ write+read: normals + colors + per-vertex UVs + groups
            RunCase(1, "OBJ N+C+UV+G round-trip", () => {
                var m = MakeRichBox(Vector3d.Zero, out _);
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true; wopt.bWriteGroups = true;
                var ropt = ReadOptions.Defaults; ropt.ReadMaterials = false;
                var cmp = new T9ContentOracle.CompareOptions {
                    PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckGroupPartition = true, MergeMeshesBeforeCompare = true
                };
                return CheckOBJWriteAndRead(new List<WriteMesh> { new WriteMesh(m) }, wopt, ropt, cmp).err;
            });

            // 02. OBJ write+read: DenseUVMesh UV seam layer + normals
            RunCase(2, "OBJ DenseUVMesh UV seams round-trip", () => {
                var m = MakeRichBox(new Vector3d(2, -1, 0.5), out DenseUVMesh seamUV);
                var wm = new WriteMesh(m) { UVs = seamUV };
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexUVs = true;
                var cmp = new T9ContentOracle.CompareOptions {
                    PosTol = 1e-5, CheckNormals = true, CheckUVs = true, MergeMeshesBeforeCompare = true
                };
                return CheckOBJWriteAndRead(new List<WriteMesh> { wm }, wopt, ReadOptions.Defaults, cmp).err;
            });

            // 03. OBJ write+read: multi-material with .mtl file
            RunCase(3, "OBJ multi-material .mtl round-trip", () => {
                var m = MakeUnitBox(Vector3d.Zero, n: true, uv: true);
                var wm = new WriteMesh(m);
                wm.Materials = new List<GenericMaterial> {
                    new OBJMaterial { name = "MatA", id = 0, Kd = new Vector3f(0.8f, 0.1f, 0.1f), d = 1.0f },
                    new OBJMaterial { name = "MatB", id = 1, Kd = new Vector3f(0.1f, 0.2f, 0.9f), d = 0.6f }
                };
                var tmap = new IndexMap(false, m.MaxTriangleID);
                int ti = 0;
                foreach (int t in m.TriangleIndices()) { tmap[t] = (ti++ % 2); }
                wm.TriToMaterialMap = tmap;
                var wopt = WriteOptions.Defaults; wopt.bPerVertexNormals = true; wopt.bPerVertexUVs = true;
                var ropt = ReadOptions.Defaults; ropt.ReadMaterials = true;
                var cmp = new T9ContentOracle.CompareOptions {
                    PosTol = 1e-5, CheckNormals = true, CheckUVs = true, CheckMaterials = true, MergeMeshesBeforeCompare = true
                };
                return CheckOBJWriteAndRead(new List<WriteMesh> { wm }, wopt, ropt, cmp, withTempMtl: true).err;
            });

            // 04. OBJ external: negative indices + quads + x=500000 + UV seams + crease normals
            RunCase(4, "OBJ external neg-idx + quads + 500k + seams", () => {
                var sb = new StringBuilder();
                sb.AppendLine("o BigBox");
                double ox = 500000.0;
                sb.AppendLine($"v {ox} 0 0\nv {ox + 2} 0 0\nv {ox + 2} 3 0\nv {ox} 3 0");
                sb.AppendLine($"v {ox} 0 4\nv {ox + 2} 0 4\nv {ox + 2} 3 4\nv {ox} 3 4");
                sb.AppendLine("vn 0 0 -1\nvn 0 0 1\nvn 0 -1 0\nvn 0 1 0\nvn -1 0 0\nvn 1 0 0");
                sb.AppendLine("vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvt 0.5 0.5\nvt 0.8 0.5\nvt 0.8 0.8\nvt 0.5 0.8");
                sb.AppendLine("g grpA");
                sb.AppendLine("f -8/-8/-6 -5/-7/-6 -6/-6/-6 -7/-5/-6");
                sb.AppendLine("f -4/-4/-5 -3/-3/-5 -2/-2/-5 -1/-1/-5");
                sb.AppendLine("g grpB");
                sb.AppendLine("f -8/-8/-4 -7/-7/-4 -3/-6/-4 -4/-5/-4");
                sb.AppendLine("f -6/-4/-3 -5/-3/-3 -1/-2/-3 -2/-1/-3");
                sb.AppendLine("f -8/-8/-2 -4/-7/-2 -1/-6/-2 -5/-5/-2");
                sb.AppendLine("f -7/-4/-1 -6/-3/-1 -2/-2/-1 -3/-1/-1");
                string txt = sb.ToString();
                var exp = T9IndependentParsers.ParseOBJ(txt);
                var b = new DMesh3Builder();
                var rr = new OBJReader().Read(new StringReader(txt), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"OBJReader failed: {rr.code}";
                var act = T9ContentOracle.FromBuilder(b);
                return T9ContentOracle.CompareScenes(exp, act, new T9ContentOracle.CompareOptions {
                    PosTol = 1e-6, CheckNormals = true, CheckUVs = true, CheckGroupPartition = true, MergeMeshesBeforeCompare = true
                });
            });

            // 05. PLY ASCII double precision at x=500000 with N+C+UV
            RunCase(5, "PLY ASCII double 500k N+C+UV round-trip", () => {
                var m = MakeRichBox(new Vector3d(500000, -12345, 6789), out _);
                var wopt = WriteOptions.Defaults;
                wopt.bWriteBinary = false; wopt.RealPrecisionDigits = 15;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new PLYWriter().Write(sw, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                if (wr.code != IOCode.Ok) return $"PLYWriter failed: {wr.code}";
                byte[] bytes = Encoding.ASCII.GetBytes(sw.ToString());
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var parsed = T9IndependentParsers.ParsePLY(bytes);
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6, CheckNormals = true, CheckColors = true, CheckUVs = true, ColorTol = 1.0 / 254.0, MergeMeshesBeforeCompare = true };
                string e1 = T9ContentOracle.CompareScenes(exp, parsed, cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"PLYReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 06. PLY binary LE double precision at x=500000 with N+C+UV
            RunCase(6, "PLY binary LE double 500k N+C+UV round-trip", () => {
                var m = MakeRichBox(new Vector3d(500000, 4200, -900), out _);
                var wopt = WriteOptions.Defaults;
                wopt.bWriteBinary = true; wopt.RealPrecisionDigits = 15;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                var ms = new MemoryStream();
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                    var wr = new PLYWriter().Write(bw, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                    if (wr.code != IOCode.Ok) return $"PLYWriter failed: {wr.code}";
                }
                byte[] bytes = ms.ToArray();
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-9, CheckNormals = true, CheckColors = true, CheckUVs = true, ColorTol = 1.0 / 254.0, MergeMeshesBeforeCompare = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParsePLY(bytes), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"PLYReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 07. PLY external binary_big_endian with extra properties + ushort colors + quads
            RunCase(7, "PLY external binary_big_endian + extra props + quads", () => {
                // Seed specifically chosen or deterministic direct binary BE PLY with quads & extra properties
                byte[] bytes = BuildDirectBigEndianPLY();
                var exp = T9IndependentParsers.ParsePLY(bytes);
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"PLYReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                    PosTol = 1e-6, CheckNormals = true, CheckColors = true, CheckUVs = true, ColorTol = 1e-3, MergeMeshesBeforeCompare = true
                });
            });

            // 08. PLY ASCII quads external
            RunCase(8, "PLY external ASCII quads + extra props", () => {
                string txt =
                    "ply\nformat ascii 1.0\ncomment quad box\nelement vertex 8\n" +
                    "property double x\nproperty double y\nproperty double z\nproperty float intensity\n" +
                    "property uchar red\nproperty uchar green\nproperty uchar blue\n" +
                    "element face 6\nproperty list uchar int vertex_indices\nproperty int quality\nend_header\n" +
                    "0 0 0 1.0 255 0 0\n2 0 0 1.0 0 255 0\n2 2 0 1.0 0 0 255\n0 2 0 1.0 255 255 0\n" +
                    "0 0 2 1.0 255 0 255\n2 0 2 1.0 0 255 255\n2 2 2 1.0 128 128 128\n0 2 2 1.0 64 192 32\n" +
                    "4 0 3 2 1 1\n4 4 5 6 7 2\n4 0 1 5 4 3\n4 2 3 7 6 4\n4 0 4 7 3 5\n4 1 2 6 5 6\n";
                byte[] bytes = Encoding.ASCII.GetBytes(txt);
                var exp = T9IndependentParsers.ParsePLY(bytes);
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"PLYReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                    PosTol = 1e-9, CheckColors = true, ColorTol = 1.0 / 254.0, MergeMeshesBeforeCompare = true
                });
            });

            // 09. STL ASCII at x=500000
            RunCase(9, "STL ASCII double precision at x=500000", () => {
                var m = MakeUnitBox(new Vector3d(500000, -5000, 1200));
                var wopt = WriteOptions.Defaults; wopt.bWriteBinary = false; wopt.RealPrecisionDigits = 15;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new STLWriter().Write(sw, new List<WriteMesh> { new WriteMesh(m, "BigSolid") }, wopt);
                if (wr.code != IOCode.Ok) return $"STLWriter failed: {wr.code}";
                byte[] bytes = Encoding.ASCII.GetBytes(sw.ToString());
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6, MergeMeshesBeforeCompare = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseSTL(bytes, forceAscii: true), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new STLReader().Read(new StringReader(sw.ToString()), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"STLReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 10. STL binary everyday coordinates
            RunCase(10, "STL binary round-trip", () => {
                var m = MakeUnitBox(new Vector3d(1.5, -2.5, 3.0));
                var wopt = WriteOptions.Defaults; wopt.bWriteBinary = true;
                var ms = new MemoryStream();
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                    var wr = new STLWriter().Write(bw, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                    if (wr.code != IOCode.Ok) return $"STLWriter failed: {wr.code}";
                }
                byte[] bytes = ms.ToArray();
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-5, MergeMeshesBeforeCompare = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseSTL(bytes, forceBinary: true), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new STLReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"STLReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 11. STL ASCII multi-solid
            RunCase(11, "STL ASCII multi-solid round-trip", () => {
                var m1 = MakeUnitBox(new Vector3d(0, 0, 0));
                var m2 = MakeUnitBox(new Vector3d(5, 0, 0));
                var wopt = WriteOptions.Defaults; wopt.bWriteBinary = false; wopt.RealPrecisionDigits = 12;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new STLWriter().Write(sw, new List<WriteMesh> { new WriteMesh(m1, "SolidA"), new WriteMesh(m2, "SolidB") }, wopt);
                if (wr.code != IOCode.Ok) return $"STLWriter failed: {wr.code}";
                byte[] bytes = Encoding.ASCII.GetBytes(sw.ToString());
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m1, "SolidA"), T9ContentOracle.FromDMesh3(m2, "SolidB") } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6 };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseSTL(bytes, forceAscii: true), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new STLReader().Read(new StringReader(sw.ToString()), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"STLReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 12. OFF round-trip at x=500000
            RunCase(12, "OFF round-trip at x=500000", () => {
                var m = MakeUnitBox(new Vector3d(500000, 1000, -2000));
                var wopt = WriteOptions.Defaults; wopt.RealPrecisionDigits = 15;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new OFFWriter().Write(sw, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                if (wr.code != IOCode.Ok) return $"OFFWriter failed: {wr.code}";
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6, MergeMeshesBeforeCompare = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseOFF(sw.ToString()), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new OFFReader().Read(new StringReader(sw.ToString()), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"OFFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 13. OFF external quads
            RunCase(13, "OFF external quads", () => {
                string txt =
                    "OFF\n# unit cube quads\n8 6 0\n" +
                    "0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n1 0 1\n1 1 1\n0 1 1\n" +
                    "4 0 3 2 1\n4 4 5 6 7\n4 0 1 5 4\n4 2 3 7 6\n4 0 4 7 3\n4 1 2 6 5\n";
                var exp = T9IndependentParsers.ParseOFF(txt);
                var b = new DMesh3Builder();
                var rr = new OFFReader().Read(new StringReader(txt), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"OFFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions { PosTol = 1e-9, MergeMeshesBeforeCompare = true });
            });

            // 14. 3MF round-trip at x=500000
            RunCase(14, "3MF round-trip at x=500000", () => {
                var m = MakeUnitBox(new Vector3d(500000, -10000, 20000));
                var ms = new MemoryStream();
                var w = new ThreeMFWriter { Unit = "millimeter" };
                var wr = w.Write(ms, new List<WriteMesh> { new WriteMesh(m, "ShiftedPart") }, WriteOptions.Defaults);
                if (wr.code != IOCode.Ok) return $"ThreeMFWriter failed: {wr.code}";
                byte[] bytes = ms.ToArray();
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m, "ShiftedPart") } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6, CheckNames = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.Parse3MF(bytes, true), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new ThreeMFReader().Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"ThreeMFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 15. 3MF multi-object with names & transforms (rotation + mirroring!)
            RunCase(15, "3MF multi-object names + mirrored transform", () => {
                var m1 = MakeUnitBox(new Vector3d(0, 0, 0));
                var m2 = MakeUnitBox(new Vector3d(0, 0, 0));
                var xf1 = ThreeMFTransform.FromRotationTranslation(Quaterniond.AxisAngleD(Vector3d.AxisZ, 45.0), new Vector3d(2, 3, 4));
                var xf2 = new ThreeMFTransform(new Matrix3d(-1.5, 0, 0, 0, 2.0, 0, 0, 0, 1.0), new Vector3d(10, 0, 0));
                var ms = new MemoryStream();
                var wr = new ThreeMFWriter { Unit = "millimeter" }.Write(
                    ms,
                    new List<WriteMesh> { new WriteMesh(m1, "Rotated"), new WriteMesh(m2, "Mirrored") },
                    new List<ThreeMFTransform> { xf1, xf2 },
                    WriteOptions.Defaults);
                if (wr.code != IOCode.Ok) return $"ThreeMFWriter failed: {wr.code}";
                byte[] bytes = ms.ToArray();
                var exp = T9IndependentParsers.Parse3MF(bytes, true);
                if (!exp.Ok) return $"Parse3MF error: {string.Join("; ", exp.Errors)}";
                var b = new DMesh3Builder();
                var rr = new ThreeMFReader { ConvertToMillimeters = true }.Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"ThreeMFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions { PosTol = 1e-6, CheckNames = true });
            });

            // 16. 3MF external: inch->mm + shared component instance + mirroring
            RunCase(16, "3MF external inch->mm + shared component instance", () => {
                var (zipBytes, _) = T9RandomSceneGenerator.GenerateExternal3MF(16, forceSecondaryDiffUnit: false);
                var exp = T9IndependentParsers.Parse3MF(zipBytes, convertToMm: true);
                if (!exp.Ok) return $"Parse3MF error: {string.Join("; ", exp.Errors)}";
                var b = new DMesh3Builder();
                var rr = new ThreeMFReader { ConvertToMillimeters = true }.Read(new MemoryStream(zipBytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"ThreeMFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions { PosTol = 1e-5, CheckNames = true });
            });

            // 17. GLB write+read with N+C+UV
            RunCase(17, "GLB N+C+UV round-trip", () => {
                var m = MakeRichBox(new Vector3d(1, -2, 3), out _);
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                var ms = new MemoryStream();
                var wr = new GLTFWriter { CenterNodes = true }.WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m, "RichGlb") }, wopt);
                if (wr.code != IOCode.Ok) return $"GLTFWriter failed: {wr.code}";
                byte[] bytes = ms.ToArray();
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m, "RichGlb") } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseGLTF(bytes), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"GLTFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 18. glTF ASCII at x=500000 with CenterNodes=true
            RunCase(18, "glTF ASCII at x=500000 with CenterNodes=true", () => {
                var m = MakeRichBox(new Vector3d(500000, -25000, 12345.678), out _);
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new GLTFWriter { CenterNodes = true }.WriteGLTF(sw, new List<WriteMesh> { new WriteMesh(m, "ShiftedGltf") }, wopt);
                if (wr.code != IOCode.Ok) return $"GLTFWriter failed: {wr.code}";
                byte[] bytes = Encoding.UTF8.GetBytes(sw.ToString());
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m, "ShiftedGltf") } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseGLTF(bytes), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"GLTFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 19. glTF multi-object named meshes round-trip
            RunCase(19, "GLB multi-object named meshes round-trip", () => {
                var m1 = MakeUnitBox(new Vector3d(0, 0, 0), n: true, c: true, uv: true);
                var m2 = MakeUnitBox(new Vector3d(6, 1, -2), n: true, c: true, uv: true);
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                var ms = new MemoryStream();
                var wr = new GLTFWriter { CenterNodes = true }.WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m1, "Alpha"), new WriteMesh(m2, "Beta") }, wopt);
                if (wr.code != IOCode.Ok) return $"GLTFWriter failed: {wr.code}";
                byte[] bytes = ms.ToArray();
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m1, "Alpha"), T9ContentOracle.FromDMesh3(m2, "Beta") } };
                var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true };
                string e1 = T9ContentOracle.CompareScenes(exp, T9IndependentParsers.ParseGLTF(bytes), cmp);
                if (e1 != "") return "write: " + e1;
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"GLTFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), cmp);
            });

            // 20. glTF external: shared mesh instanced across 2 nodes with non-degenerate mirrored scale + interleaved bufferView
            RunCase(20, "GLB external instanced + mirrored + interleaved", () => {
                // Non-anisotropic seed so normal_matrix stays clean in known-answer verification
                byte[] glb = BuildDirectExternalGLB(aniso: false, mirror: true, interleaved: true);
                var exp = T9IndependentParsers.ParseGLTF(glb);
                if (!exp.Ok) return $"ParseGLTF error: {string.Join("; ", exp.Errors)}";
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(glb), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return $"GLTFReader failed: {rr.code}";
                return T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                    PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true, ColorTol = 1.0 / 254.0, UVTol = 1e-4
                });
            });

            _out.WriteLine($"T9 Known-Answer Summary: {passed}/20 passed, {failures.Count} false alarms.");
            Assert.True(failures.Count == 0, "Known-answer false alarms:\n" + string.Join("\n", failures));
        }

        /// <summary>
        /// Probe test for Step 2 planted-fault verification: exercises 5 independent checker checks targeting
        /// 5 separate library files (OBJWriter, PLYReader, STLWriter, ThreeMFReader, GLTFReader), printing
        /// output hashes (to confirm each fault actually changes library output) and checker verdicts.
        /// Clean library: all 5 PASS. With fault i planted: probe i MUST report CAUGHT with changed hash!
        /// </summary>
        [Fact]
        public void T9_PlantedFaultsProbe()
        {
            var results = new List<string>();

            // Probe 1 (target: io/OBJWriter.cs - UV / normal / vertex writing)
            {
                var m = MakeRichBox(Vector3d.Zero, out DenseUVMesh seamUV);
                var wm = new WriteMesh(m, "ProbeOBJ") { UVs = seamUV };
                var wopt = WriteOptions.Defaults;
                wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true; wopt.bWriteGroups = true;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new OBJWriter().Write(sw, new List<WriteMesh> { wm }, wopt);
                string txt = sw.ToString();
                string h = HashBytes(Encoding.UTF8.GetBytes(txt));
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m, "ProbeOBJ", "", seamUV) } };
                var parsed = T9IndependentParsers.ParseOBJ(txt);
                string err = wr.code != IOCode.Ok
                    ? $"writeErr:{wr.code}"
                    : T9ContentOracle.CompareScenes(exp, parsed, new T9ContentOracle.CompareOptions {
                        PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckGroupPartition = true, MergeMeshesBeforeCompare = true
                    });
                results.Add($"P1_OBJWriter   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // Probe 2 (target: io/PLYReader.cs - binary BE / colors / normals / UVs reading)
            {
                byte[] bytes = BuildDirectBigEndianPLY();
                var exp = T9IndependentParsers.ParsePLY(bytes);
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b);
                var act = T9ContentOracle.FromBuilder(b);
                string h = HashScene(act);
                string err = rr.code != IOCode.Ok
                    ? $"readErr:{rr.code}"
                    : T9ContentOracle.CompareScenes(exp, act, new T9ContentOracle.CompareOptions {
                        PosTol = 1e-6, CheckNormals = true, CheckColors = true, CheckUVs = true, ColorTol = 1e-3, MergeMeshesBeforeCompare = true
                    });
                results.Add($"P2_PLYReader   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // Probe 3 (target: io/STLWriter.cs - binary STL writing)
            {
                var m = MakeUnitBox(new Vector3d(1.25, -2.5, 3.75));
                var wopt = WriteOptions.Defaults; wopt.bWriteBinary = true;
                var ms = new MemoryStream();
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                    var wr = new STLWriter().Write(bw, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                    if (wr.code != IOCode.Ok) results.Add($"P3_STLWriter   | hash=ERR | CAUGHT: writeErr:{wr.code}");
                }
                byte[] bytes = ms.ToArray();
                string h = HashBytes(bytes);
                var exp = new T9IndependentParsers.ParsedScene { Meshes = { T9ContentOracle.FromDMesh3(m) } };
                var parsed = T9IndependentParsers.ParseSTL(bytes, forceBinary: true);
                string err = T9ContentOracle.CompareScenes(exp, parsed, new T9ContentOracle.CompareOptions { PosTol = 1e-5, MergeMeshesBeforeCompare = true });
                results.Add($"P3_STLWriter   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // Probe 4 (target: io/ThreeMFReader.cs - unit scale & mirrored component transform)
            {
                var (zipBytes, _) = T9RandomSceneGenerator.GenerateExternal3MF(16, forceSecondaryDiffUnit: false);
                var exp = T9IndependentParsers.Parse3MF(zipBytes, convertToMm: true);
                var b = new DMesh3Builder();
                var rr = new ThreeMFReader { ConvertToMillimeters = true }.Read(new MemoryStream(zipBytes), ReadOptions.Defaults, b);
                var act = T9ContentOracle.FromBuilder(b);
                string h = HashScene(act);
                string err = rr.code != IOCode.Ok
                    ? $"readErr:{rr.code}"
                    : T9ContentOracle.CompareScenes(exp, act, new T9ContentOracle.CompareOptions { PosTol = 1e-5, CheckNames = true });
                results.Add($"P4_ThreeMFRead | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // Probe 5 (target: io/GLTFReader.cs - mirrored node transform + winding + normals + colors + UVs)
            {
                byte[] glb = BuildDirectExternalGLB(aniso: false, mirror: true, interleaved: true);
                var exp = T9IndependentParsers.ParseGLTF(glb);
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(glb), ReadOptions.Defaults, b);
                var act = T9ContentOracle.FromBuilder(b);
                string h = HashScene(act);
                string err = rr.code != IOCode.Ok
                    ? $"readErr:{rr.code}"
                    : T9ContentOracle.CompareScenes(exp, act, new T9ContentOracle.CompareOptions {
                        PosTol = 1e-5, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true, ColorTol = 1.0 / 254.0, UVTol = 1e-4
                    });
                results.Add($"P5_GLTFReader  | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            foreach (var r in results) _out.WriteLine(r);
        }

        static byte[] BuildDirectBigEndianPLY()
        {
            double[,] v = {
                { 0, 0, 0 }, { 2, 0, 0 }, { 2, 3, 0 }, { 0, 3, 0 },
                { 0, 0, 4 }, { 2, 0, 4 }, { 2, 3, 4 }, { 0, 3, 4 }
            };
            int[][] quads = {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 },
                new[] { 2, 3, 7, 6 }, new[] { 0, 4, 7, 3 }, new[] { 1, 2, 6, 5 }
            };
            string hdr =
                "ply\nformat binary_big_endian 1.0\nelement vertex 8\n" +
                "property double x\nproperty double y\nproperty double z\nproperty float conf\n" +
                "property float nx\nproperty float ny\nproperty float nz\n" +
                "property ushort red\nproperty ushort green\nproperty ushort blue\n" +
                "property float s\nproperty float t\n" +
                "element face 6\nproperty list uchar int vertex_indices\nproperty float q\nend_header\n";
            using (var ms = new MemoryStream()) {
                byte[] hb = Encoding.ASCII.GetBytes(hdr);
                ms.Write(hb, 0, hb.Length);
                void WBE(byte[] b) { Array.Reverse(b); ms.Write(b, 0, b.Length); }
                for (int i = 0; i < 8; ++i) {
                    Vector3d p = new Vector3d(v[i, 0], v[i, 1], v[i, 2]);
                    Vector3d n = (p - new Vector3d(1, 1.5, 2)).Normalized;
                    WBE(BitConverter.GetBytes(p.x)); WBE(BitConverter.GetBytes(p.y)); WBE(BitConverter.GetBytes(p.z));
                    WBE(BitConverter.GetBytes(0.75f));
                    WBE(BitConverter.GetBytes((float)n.x)); WBE(BitConverter.GetBytes((float)n.y)); WBE(BitConverter.GetBytes((float)n.z));
                    WBE(BitConverter.GetBytes((ushort)(i * 8000 + 1000)));
                    WBE(BitConverter.GetBytes((ushort)(65000 - i * 7000)));
                    WBE(BitConverter.GetBytes((ushort)(10000 + i * 5000)));
                    WBE(BitConverter.GetBytes(i / 7.0f)); WBE(BitConverter.GetBytes(1.0f - i / 7.0f));
                }
                foreach (var q in quads) {
                    ms.WriteByte(4);
                    foreach (int idx in q) WBE(BitConverter.GetBytes(idx));
                    WBE(BitConverter.GetBytes(1.0f));
                }
                return ms.ToArray();
            }
        }

        static byte[] BuildDirectExternalGLB(bool aniso, bool mirror, bool interleaved)
        {
            // Uses fixed parameters independent of RNG rolls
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
                int bv = pos.Count;
                byte r = (byte)(40 * f + 15), g = (byte)(255 - 35 * f), b = (byte)(50 + 30 * f);
                for (int k = 0; k < 4; ++k) {
                    pos.Add(fv[quads[f][k]]);
                    norm.Add(fn[f]);
                    col.Add(new byte[] { r, g, b, 255 });
                    uv.Add(new ushort[] { (ushort)((k == 1 || k == 2) ? 65535 : 0), (ushort)((k >= 2) ? 65535 : 0) });
                }
                idx.Add((ushort)(bv + 0)); idx.Add((ushort)(bv + 1)); idx.Add((ushort)(bv + 2));
                idx.Add((ushort)(bv + 0)); idx.Add((ushort)(bv + 2)); idx.Add((ushort)(bv + 3));
            }
            using (var bin = new MemoryStream()) {
                int vCount = pos.Count;
                for (int i = 0; i < vCount; ++i) {
                    bin.Write(BitConverter.GetBytes(pos[i].x), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].y), 0, 4); bin.Write(BitConverter.GetBytes(pos[i].z), 0, 4);
                    bin.Write(BitConverter.GetBytes(norm[i].x), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].y), 0, 4); bin.Write(BitConverter.GetBytes(norm[i].z), 0, 4);
                    bin.Write(col[i], 0, 4);
                    bin.Write(BitConverter.GetBytes(uv[i][0]), 0, 2); bin.Write(BitConverter.GetBytes(uv[i][1]), 0, 2);
                }
                int idxOff = (int)bin.Length;
                foreach (ushort ii in idx) bin.Write(BitConverter.GetBytes(ii), 0, 2);
                while (bin.Length % 4 != 0) bin.WriteByte(0);
                byte[] binBytes = bin.ToArray();

                double sx = aniso ? (mirror ? -1000.0 : 1000.0) : (mirror ? -1.5 : 1.5);
                double sy = 1.0, sz = aniso ? 0.001 : 2.0;
                string json =
                    $"{{\"asset\":{{\"version\":\"2.0\"}},\"scene\":0,\"scenes\":[{{\"nodes\":[0]}}]," +
                    $"\"nodes\":[{{\"translation\":[1,2,3],\"children\":[1,2]}},{{\"mesh\":0}},{{\"mesh\":0,\"translation\":[5,0,0],\"scale\":[{sx.ToString(CultureInfo.InvariantCulture)},{sy.ToString(CultureInfo.InvariantCulture)},{sz.ToString(CultureInfo.InvariantCulture)}]}}]," +
                    $"\"meshes\":[{{\"name\":\"InstancedBox\",\"primitives\":[{{\"attributes\":{{\"POSITION\":0,\"NORMAL\":1,\"COLOR_0\":2,\"TEXCOORD_0\":3}},\"indices\":4,\"mode\":4}}]}}]," +
                    $"\"buffers\":[{{\"byteLength\":{binBytes.Length}}}]," +
                    $"\"bufferViews\":[{{\"buffer\":0,\"byteOffset\":0,\"byteLength\":{vCount * 32},\"byteStride\":32}},{{\"buffer\":0,\"byteOffset\":{idxOff},\"byteLength\":{idx.Count * 2}}}]," +
                    $"\"accessors\":[" +
                    $"{{\"bufferView\":0,\"byteOffset\":0,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,1]}}," +
                    $"{{\"bufferView\":0,\"byteOffset\":12,\"componentType\":5126,\"count\":{vCount},\"type\":\"VEC3\"}}," +
                    $"{{\"bufferView\":0,\"byteOffset\":24,\"componentType\":5121,\"normalized\":true,\"count\":{vCount},\"type\":\"VEC4\"}}," +
                    $"{{\"bufferView\":0,\"byteOffset\":28,\"componentType\":5123,\"normalized\":true,\"count\":{vCount},\"type\":\"VEC2\"}}," +
                    $"{{\"bufferView\":1,\"byteOffset\":0,\"componentType\":5123,\"count\":{idx.Count},\"type\":\"SCALAR\"}}]}}";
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
                    return outMs.ToArray();
                }
            }
        }
    }
}
