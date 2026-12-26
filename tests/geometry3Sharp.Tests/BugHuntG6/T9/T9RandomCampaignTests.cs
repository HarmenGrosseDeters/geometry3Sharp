using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T9
{
    /// <summary>
    /// Step 3 random everyday campaign for Wave T9 (OBJ, PLY, STL, OFF, 3MF, glTF/GLB):
    ///   - Fixed seeds, per-case time limit (5s), compares full triangle/attribute content via independent parsers.
    ///   - Tests write+readback, read+write-again, cross-format conversion, external-program quirky files,
    ///     cut-off/truncated files, and a separate NaN/extreme-number line.
    ///   - Prints exact totals: cases run, right, refused by reason, timed out, silently wrong.
    /// </summary>
    [Trait("Category", "BugHuntG6_T9_Campaign")]
    public class T9RandomCampaignTests
    {
        const int PerCaseTimeoutMs = 5000;
        readonly ITestOutputHelper _out;
        public T9RandomCampaignTests(ITestOutputHelper output) { _out = output; }

        sealed class SimpleGenericMaterial : GenericMaterial
        {
            public override Vector3f DiffuseColor { get; set; }
            public override float Alpha { get; set; }
        }

        sealed class CampaignStats
        {
            public int Run;
            public int Right;
            public int TimedOut;
            public int SilentlyWrong;
            public Dictionary<string, int> RefusedByReason = new Dictionary<string, int>();
            public List<string> SilentSamples = new List<string>();
            public Dictionary<string, int> SilentByCategory = new Dictionary<string, int>();

            public void RecordRight() { Run++; Right++; }
            public void RecordTimeout(ITestOutputHelper o, string label) { Run++; TimedOut++; o.WriteLine($"[TIMEOUT] {label}"); }
            public void RecordRefusal(string reason)
            {
                Run++;
                if (!RefusedByReason.ContainsKey(reason)) RefusedByReason[reason] = 0;
                RefusedByReason[reason]++;
            }
            public void RecordSilent(string category, string detail)
            {
                Run++;
                SilentlyWrong++;
                if (!SilentByCategory.ContainsKey(category)) SilentByCategory[category] = 0;
                SilentByCategory[category]++;
                if (SilentByCategory[category] <= 3)
                    SilentSamples.Add($"[{category}] {detail}");
            }

            public void Print(ITestOutputHelper o, string title)
            {
                o.WriteLine($"=== {title} ===");
                o.WriteLine($"run={Run} right={Right} refused={RefusedByReason.Values.Sum()} timedOut={TimedOut} silentlyWrong={SilentlyWrong}");
                if (RefusedByReason.Count > 0) {
                    o.WriteLine("Refused by reason:");
                    foreach (var kv in RefusedByReason.OrderByDescending(x => x.Value))
                        o.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                }
                if (SilentByCategory.Count > 0) {
                    o.WriteLine("Silently wrong by category:");
                    foreach (var kv in SilentByCategory.OrderByDescending(x => x.Value))
                        o.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                    o.WriteLine("Samples:");
                    foreach (var s in SilentSamples) o.WriteLine("  " + s);
                }
            }
        }

        enum OutcomeKind { Right, Refused, SilentWrong }
        struct CaseOutcome
        {
            public OutcomeKind Kind;
            public string Category;
            public string Detail;
            public static CaseOutcome Ok() => new CaseOutcome { Kind = OutcomeKind.Right };
            public static CaseOutcome Refused(string reason) => new CaseOutcome { Kind = OutcomeKind.Refused, Category = reason };
            public static CaseOutcome Silent(string cat, string detail) => new CaseOutcome { Kind = OutcomeKind.SilentWrong, Category = cat, Detail = detail };
        }

        void ExecWithTimeout(CampaignStats stats, string label, Func<CaseOutcome> work)
        {
            try {
                var task = Task.Run(work);
                if (!task.Wait(PerCaseTimeoutMs)) {
                    stats.RecordTimeout(_out, label);
                    return;
                }
                var res = task.Result;
                if (res.Kind == OutcomeKind.Right) stats.RecordRight();
                else if (res.Kind == OutcomeKind.Refused) stats.RecordRefusal(res.Category);
                else stats.RecordSilent(res.Category, $"{label}: {res.Detail}");
            } catch (AggregateException ae) {
                var ex = ae.InnerException ?? ae;
                stats.RecordRefusal($"UncaughtException:{ex.GetType().Name}:{ShortMsg(ex.Message)}");
            } catch (Exception ex) {
                stats.RecordRefusal($"UncaughtException:{ex.GetType().Name}:{ShortMsg(ex.Message)}");
            }
        }

        static string ShortMsg(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            s = s.Replace('\r', ' ').Replace('\n', ' ').Trim();
            return s.Length > 72 ? s.Substring(0, 72) : s;
        }

        static T9IndependentParsers.ParsedScene SceneFromRich(T9RandomSceneGenerator.RichScene rs, bool includeMaterials = false, bool useSeamUV = false)
        {
            var s = new T9IndependentParsers.ParsedScene { Format = "RichScene" };
            bool sawMaterial = false;
            foreach (var wm in rs.WriteMeshes) {
                var dm = (DMesh3)wm.Mesh;
                var pm = T9ContentOracle.FromDMesh3(dm, wm.Name, "", useSeamUV ? wm.UVs as DenseUVMesh : null);
                if (includeMaterials && wm.Materials != null && wm.TriToMaterialMap != null) {
                    int ti = 0;
                    foreach (int t in dm.TriangleIndices()) {
                        int mid = wm.TriToMaterialMap[t];
                        if (mid >= 0 && mid < wm.Materials.Count) {
                            pm.Triangles[ti].MaterialName = wm.Materials[mid].name;
                            sawMaterial = true;
                        } else if (sawMaterial) {
                            pm.Triangles[ti].MaterialName = "default";
                        }
                        ti++;
                    }
                }
                s.Meshes.Add(pm);
            }
            return s;
        }

        [Fact]
        public void T9_RunFullRandomCampaign()
        {
            var stats = new CampaignStats();
            const int BaseSeed = 20261226;

            // ---------------- A. Random RichScene round-trips & read-write-read across all 6 formats ----------------
            for (int i = 0; i < 30; ++i) {
                int seed = BaseSeed + i;
                var rs = T9RandomSceneGenerator.GenerateRichScene(seed);

                // A1. OBJ (with .mtl, UV seams, colors, normals, groups, 500k)
                ExecWithTimeout(stats, $"OBJ_RT[{rs.Summary}]", () => RunOBJRoundTrip(rs));

                // A2. PLY (alternating ASCII / binary LE, double when 500k)
                bool plyBin = (i % 2) == 1;
                ExecWithTimeout(stats, $"PLY_{(plyBin ? "Bin" : "Asc")}_RT[{rs.Summary}]", () => RunPLYRoundTrip(rs, plyBin));

                // A3. STL (ASCII when 500k, alternating ASCII/binary otherwise)
                bool stlBin = !rs.IsShifted500k && ((i % 2) == 1);
                ExecWithTimeout(stats, $"STL_{(stlBin ? "Bin" : "Asc")}_RT[{rs.Summary}]", () => RunSTLRoundTrip(rs, stlBin));

                // A4. OFF (double precision including 500k)
                ExecWithTimeout(stats, $"OFF_RT[{rs.Summary}]", () => RunOFFRoundTrip(rs));

                // A5. 3MF (units, transforms incl. mirroring, multi-object, names, 500k)
                ExecWithTimeout(stats, $"3MF_RT[{rs.Summary}]", () => Run3MFRoundTrip(rs));

                // A6. glTF / GLB (alternating GLB / ASCII glTF, CenterNodes=true, N+C+UV, multi-object, names, 500k)
                bool glb = (i % 2) == 0;
                ExecWithTimeout(stats, $"{(glb ? "GLB" : "GLTF")}_RT[{rs.Summary}]", () => RunGLTFRoundTrip(rs, glb));
            }

            // ---------------- B. Cross-format conversions (OBJ <-> PLY <-> glTF <-> 3MF <-> OFF <-> STL) ----------------
            for (int i = 0; i < 20; ++i) {
                int seed = BaseSeed + 1000 + i;
                var rs = T9RandomSceneGenerator.GenerateRichScene(seed);
                ExecWithTimeout(stats, $"XConv_OBJ_PLY_GLB[{rs.Summary}]", () => RunCrossConvertRich(rs));
                ExecWithTimeout(stats, $"XConv_GLTF_3MF_OFF_STL[{rs.Summary}]", () => RunCrossConvertGeom(rs));
            }

            // ---------------- C. External-program quirky files (seeded random + targeted format quirks) ----------------
            for (int i = 0; i < 25; ++i) {
                int seed = BaseSeed + 2000 + i;
                var (objTxt, mtlTxt, objDesc) = T9RandomSceneGenerator.GenerateExternalOBJ(seed);
                ExecWithTimeout(stats, objDesc, () => RunExternalOBJ(objTxt, mtlTxt));

                var (plyBytes, plyDesc) = T9RandomSceneGenerator.GenerateExternalPLY(seed);
                ExecWithTimeout(stats, plyDesc, () => RunExternalPLY(plyBytes));

                var (tmfBytes, tmfDesc) = T9RandomSceneGenerator.GenerateExternal3MF(seed);
                ExecWithTimeout(stats, tmfDesc, () => RunExternal3MF(tmfBytes));

                var (glbBytes, glbDesc) = T9RandomSceneGenerator.GenerateExternalGLB(seed);
                ExecWithTimeout(stats, glbDesc, () => RunExternalGLB(glbBytes));
            }

            // Targeted external-program quirks & format-spec edge cases
            RunTargetedQuirks(stats);

            // ---------------- D. Cut-off / truncated files across all 6 formats ----------------
            RunTruncationCampaign(stats, BaseSeed + 5000);

            stats.Print(_out, "Wave T9 Full Random Campaign (seed=20261226)");

            // ---------------- E. Separate NaN / extreme-number probe (one summary line, not findings) ----------------
            RunNanExtremeProbe();
        }

        // =================== Format Round-Trip & Read-Write-Read Helpers ===================

        static CaseOutcome RunOBJRoundTrip(T9RandomSceneGenerator.RichScene rs)
        {
            string tmpDir = null;
            try {
                var wopt = WriteOptions.Defaults;
                wopt.RealPrecisionDigits = 15;
                wopt.bPerVertexNormals = rs.HasNormals;
                wopt.bPerVertexColors = rs.HasColors;
                wopt.bPerVertexUVs = rs.HasPerVertexUVs || rs.HasSeamUVLayer;
                wopt.bWriteGroups = rs.HasGroups;
                wopt.bWriteMaterials = rs.HasMaterials;
                if (rs.HasMaterials) {
                    tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_obj_" + Guid.NewGuid().ToString("N"));
                    Directory.CreateDirectory(tmpDir);
                    wopt.MaterialFilePath = Path.Combine(tmpDir, "mats.mtl");
                }

                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new OBJWriter().Write(sw, rs.WriteMeshes, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"OBJWriter:{wr.code}:{ShortMsg(wr.message)}");
                string obj1 = sw.ToString();
                string mtl1 = (tmpDir != null && File.Exists(wopt.MaterialFilePath)) ? File.ReadAllText(wopt.MaterialFilePath) : null;

                var expected = SceneFromRich(rs, includeMaterials: rs.HasMaterials, useSeamUV: rs.HasSeamUVLayer);
                var cmp = new T9ContentOracle.CompareOptions {
                    PosTol = rs.IsShifted500k ? 1e-4 : 1e-5,
                    CheckNormals = rs.HasNormals,
                    CheckColors = rs.HasColors,
                    CheckUVs = rs.HasPerVertexUVs || rs.HasSeamUVLayer,
                    CheckGroupPartition = rs.HasGroups && rs.WriteMeshes.Count == 1 && !rs.HasMaterials,
                    CheckMaterials = rs.HasMaterials,
                    MergeMeshesBeforeCompare = true
                };

                var parsed1 = T9IndependentParsers.ParseOBJ(obj1, mtl1);
                string ew = T9ContentOracle.CompareScenes(expected, parsed1, cmp);
                if (ew != "") return CaseOutcome.Silent("OBJ_Write_Mismatch", ew);

                var reader = new OBJReader();
                if (tmpDir != null) reader.MTLFileSearchPaths = new List<string> { tmpDir };
                var ropt = ReadOptions.Defaults; ropt.ReadMaterials = rs.HasMaterials;
                var b1 = new DMesh3Builder();
                var rr1 = reader.Read(new StringReader(obj1), ropt, b1);
                if (rr1.code != IOCode.Ok) return CaseOutcome.Refused($"OBJReader:{rr1.code}:{ShortMsg(rr1.message)}");

                var read1 = T9ContentOracle.FromBuilder(b1);
                string er = T9ContentOracle.CompareScenes(expected, read1, cmp);
                if (er != "") return CaseOutcome.Silent("OBJ_Readback_Mismatch", er);

                // Read -> Write again -> Parse independently
                var sw2 = new StringWriter(CultureInfo.InvariantCulture);
                var wm2 = b1.Meshes.Select(m => new WriteMesh(m)).ToList();
                var wopt2 = wopt; wopt2.bWriteMaterials = false; wopt2.MaterialFilePath = null;
                var wr2 = new OBJWriter().Write(sw2, wm2, wopt2);
                if (wr2.code != IOCode.Ok) return CaseOutcome.Refused($"OBJWriter2:{wr2.code}");
                var parsed2 = T9IndependentParsers.ParseOBJ(sw2.ToString());
                var cmp2 = new T9ContentOracle.CompareOptions {
                    PosTol = cmp.PosTol, CheckNormals = cmp.CheckNormals, CheckColors = cmp.CheckColors,
                    CheckUVs = cmp.CheckUVs, MergeMeshesBeforeCompare = true
                };
                string er2 = T9ContentOracle.CompareScenes(expected, parsed2, cmp2);
                if (er2 != "") return CaseOutcome.Silent("OBJ_ReadWriteRead_Mismatch", er2);

                return CaseOutcome.Ok();
            } finally {
                if (tmpDir != null && Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true);
            }
        }

        static CaseOutcome RunPLYRoundTrip(T9RandomSceneGenerator.RichScene rs, bool binary)
        {
            var wopt = WriteOptions.Defaults;
            wopt.bWriteBinary = binary;
            wopt.RealPrecisionDigits = 15;
            wopt.bPerVertexNormals = rs.HasNormals;
            wopt.bPerVertexColors = rs.HasColors;
            wopt.bPerVertexUVs = rs.HasPerVertexUVs;

            byte[] bytes1;
            if (binary) {
                var ms = new MemoryStream();
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                    var wr = new PLYWriter().Write(bw, rs.WriteMeshes, wopt);
                    if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"PLYWriterBin:{wr.code}:{ShortMsg(wr.message)}");
                }
                bytes1 = ms.ToArray();
            } else {
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new PLYWriter().Write(sw, rs.WriteMeshes, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"PLYWriterAsc:{wr.code}:{ShortMsg(wr.message)}");
                bytes1 = Encoding.ASCII.GetBytes(sw.ToString());
            }

            var expected = SceneFromRich(rs, includeMaterials: false, useSeamUV: false);
            var cmp = new T9ContentOracle.CompareOptions {
                PosTol = 1e-6,
                CheckNormals = rs.HasNormals,
                CheckColors = rs.HasColors,
                ColorTol = 1.0 / 254.0,
                CheckUVs = rs.HasPerVertexUVs,
                MergeMeshesBeforeCompare = true
            };

            var parsed1 = T9IndependentParsers.ParsePLY(bytes1);
            string ew = T9ContentOracle.CompareScenes(expected, parsed1, cmp);
            if (ew != "") return CaseOutcome.Silent($"PLY_{(binary ? "Bin" : "Asc")}_Write_Mismatch", ew);

            var b1 = new DMesh3Builder();
            var rr1 = new PLYReader().Read(new BinaryReader(new MemoryStream(bytes1)), ReadOptions.Defaults, b1);
            if (rr1.code != IOCode.Ok) return CaseOutcome.Refused($"PLYReader:{rr1.code}:{ShortMsg(rr1.message)}");
            string er = T9ContentOracle.CompareScenes(expected, T9ContentOracle.FromBuilder(b1), cmp);
            if (er != "") return CaseOutcome.Silent($"PLY_{(binary ? "Bin" : "Asc")}_Readback_Mismatch", er);

            // Read -> Write again (flip binary<->ASCII)
            byte[] bytes2;
            var wopt2 = wopt; wopt2.bWriteBinary = !binary;
            var wm2 = b1.Meshes.Select(m => new WriteMesh(m)).ToList();
            if (!binary) {
                var ms2 = new MemoryStream();
                using (var bw2 = new BinaryWriter(ms2, Encoding.ASCII, true)) {
                    var wr2 = new PLYWriter().Write(bw2, wm2, wopt2);
                    if (wr2.code != IOCode.Ok) return CaseOutcome.Refused($"PLYWriter2:{wr2.code}");
                }
                bytes2 = ms2.ToArray();
            } else {
                var sw2 = new StringWriter(CultureInfo.InvariantCulture);
                var wr2 = new PLYWriter().Write(sw2, wm2, wopt2);
                if (wr2.code != IOCode.Ok) return CaseOutcome.Refused($"PLYWriter2:{wr2.code}");
                bytes2 = Encoding.ASCII.GetBytes(sw2.ToString());
            }
            string er2 = T9ContentOracle.CompareScenes(expected, T9IndependentParsers.ParsePLY(bytes2), cmp);
            if (er2 != "") return CaseOutcome.Silent("PLY_ReadWriteRead_Mismatch", er2);

            return CaseOutcome.Ok();
        }

        static CaseOutcome RunSTLRoundTrip(T9RandomSceneGenerator.RichScene rs, bool binary)
        {
            var wopt = WriteOptions.Defaults;
            wopt.bWriteBinary = binary;
            wopt.RealPrecisionDigits = 15;
            byte[] bytes;
            if (binary) {
                var ms = new MemoryStream();
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                    var wr = new STLWriter().Write(bw, rs.WriteMeshes, wopt);
                    if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"STLWriterBin:{wr.code}:{ShortMsg(wr.message)}");
                }
                bytes = ms.ToArray();
            } else {
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new STLWriter().Write(sw, rs.WriteMeshes, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"STLWriterAsc:{wr.code}:{ShortMsg(wr.message)}");
                bytes = Encoding.ASCII.GetBytes(sw.ToString());
            }

            var expected = SceneFromRich(rs);
            var cmp = new T9ContentOracle.CompareOptions {
                PosTol = binary ? 1e-4 : 1e-6,
                MergeMeshesBeforeCompare = binary // binary STL merges solids; ASCII keeps separate solids
            };
            var parsed = T9IndependentParsers.ParseSTL(bytes, forceBinary: binary, forceAscii: !binary);
            string ew = T9ContentOracle.CompareScenes(expected, parsed, cmp);
            if (ew != "") return CaseOutcome.Silent($"STL_{(binary ? "Bin" : "Asc")}_Write_Mismatch", ew);

            var b = new DMesh3Builder();
            var rr = binary
                ? new STLReader().Read(new BinaryReader(new MemoryStream(bytes)), ReadOptions.Defaults, b)
                : new STLReader().Read(new StringReader(Encoding.ASCII.GetString(bytes)), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"STLReader:{rr.code}:{ShortMsg(rr.message)}");
            string er = T9ContentOracle.CompareScenes(expected, T9ContentOracle.FromBuilder(b), cmp);
            if (er != "") return CaseOutcome.Silent($"STL_{(binary ? "Bin" : "Asc")}_Readback_Mismatch", er);
            return CaseOutcome.Ok();
        }

        static CaseOutcome RunOFFRoundTrip(T9RandomSceneGenerator.RichScene rs)
        {
            var wopt = WriteOptions.Defaults; wopt.RealPrecisionDigits = 15;
            var sw = new StringWriter(CultureInfo.InvariantCulture);
            var wr = new OFFWriter().Write(sw, rs.WriteMeshes, wopt);
            if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"OFFWriter:{wr.code}:{ShortMsg(wr.message)}");
            string txt = sw.ToString();

            var expected = SceneFromRich(rs);
            var cmp = new T9ContentOracle.CompareOptions { PosTol = 1e-6, MergeMeshesBeforeCompare = true };
            string ew = T9ContentOracle.CompareScenes(expected, T9IndependentParsers.ParseOFF(txt), cmp);
            if (ew != "") return CaseOutcome.Silent("OFF_Write_Mismatch", ew);

            var b = new DMesh3Builder();
            var rr = new OFFReader().Read(new StringReader(txt), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"OFFReader:{rr.code}:{ShortMsg(rr.message)}");
            string er = T9ContentOracle.CompareScenes(expected, T9ContentOracle.FromBuilder(b), cmp);
            if (er != "") return CaseOutcome.Silent("OFF_Readback_Mismatch", er);
            return CaseOutcome.Ok();
        }

        static CaseOutcome Run3MFRoundTrip(T9RandomSceneGenerator.RichScene rs)
        {
            var ms = new MemoryStream();
            var w = new ThreeMFWriter { Unit = rs.ThreeMFUnit };
            var wr = w.Write(ms, rs.WriteMeshes, rs.ThreeMFTransforms, WriteOptions.Defaults);
            if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"ThreeMFWriter:{wr.code}:{ShortMsg(wr.message)}");
            byte[] bytes = ms.ToArray();

            var parsedInd = T9IndependentParsers.Parse3MF(bytes, convertToMm: true);
            if (!parsedInd.Ok) return CaseOutcome.Silent("3MF_Write_InvalidArchive", string.Join("; ", parsedInd.Errors));

            // Independently apply item transforms + unit scale to RichScene to verify ThreeMFWriter output itself!
            double unitScale = UnitScaleToMm(rs.ThreeMFUnit);
            var expectedFromInput = new T9IndependentParsers.ParsedScene { Format = "Expected3MF" };
            for (int i = 0; i < rs.WriteMeshes.Count; ++i) {
                var dm = (DMesh3)rs.WriteMeshes[i].Mesh;
                var xf = rs.ThreeMFTransforms[i];
                bool flip = xf.Linear.Determinant < 0;
                var pm = new T9IndependentParsers.ParsedMesh { Name = rs.WriteMeshes[i].Name ?? "" };
                foreach (int t in dm.TriangleIndices()) {
                    Index3i tv = dm.GetTriangle(t);
                    Vector3d a = (xf.Linear * dm.GetVertex(tv.a) + xf.Translation) * unitScale;
                    Vector3d b = (xf.Linear * dm.GetVertex(tv.b) + xf.Translation) * unitScale;
                    Vector3d c = (xf.Linear * dm.GetVertex(tv.c) + xf.Translation) * unitScale;
                    if (flip) { var tmp = b; b = c; c = tmp; }
                    pm.Triangles.Add(new T9IndependentParsers.ParsedTri { Pa = a, Pb = b, Pc = c });
                }
                expectedFromInput.Meshes.Add(pm);
            }

            double tol = Math.Max(1e-4, 1e-9 * Math.Max(1.0, unitScale) * (rs.IsShifted500k ? 5e5 : 10.0));
            var cmp = new T9ContentOracle.CompareOptions { PosTol = tol, CheckNames = true };
            string ew = T9ContentOracle.CompareScenes(expectedFromInput, parsedInd, cmp);
            if (ew != "") return CaseOutcome.Silent("3MF_Write_Mismatch", ew);

            var builder = new DMesh3Builder();
            var r = new ThreeMFReader { ConvertToMillimeters = true };
            var rr = r.Read(new MemoryStream(bytes), ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"ThreeMFReader:{rr.code}:{ShortMsg(rr.message)}");
            string er = T9ContentOracle.CompareScenes(parsedInd, T9ContentOracle.FromBuilder(builder), cmp);
            if (er != "") return CaseOutcome.Silent("3MF_Readback_Mismatch", er);
            return CaseOutcome.Ok();
        }

        static double UnitScaleToMm(string u)
        {
            switch (u) {
                case "micron": return 0.001;
                case "millimeter": return 1.0;
                case "centimeter": return 10.0;
                case "inch": return 25.4;
                case "foot": return 304.8;
                case "meter": return 1000.0;
                default: return 1.0;
            }
        }

        static CaseOutcome RunGLTFRoundTrip(T9RandomSceneGenerator.RichScene rs, bool glb)
        {
            var wopt = WriteOptions.Defaults;
            wopt.bPerVertexNormals = rs.HasNormals;
            wopt.bPerVertexColors = rs.HasColors;
            wopt.bPerVertexUVs = rs.HasPerVertexUVs;
            byte[] bytes;
            var writer = new GLTFWriter { CenterNodes = true };
            if (glb) {
                var ms = new MemoryStream();
                var wr = writer.WriteGLB(ms, rs.WriteMeshes, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"GLTFWriterGLB:{wr.code}:{ShortMsg(wr.message)}");
                bytes = ms.ToArray();
            } else {
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = writer.WriteGLTF(sw, rs.WriteMeshes, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"GLTFWriterAsc:{wr.code}:{ShortMsg(wr.message)}");
                bytes = Encoding.UTF8.GetBytes(sw.ToString());
            }

            var expected = SceneFromRich(rs);
            var cmp = new T9ContentOracle.CompareOptions {
                PosTol = 1e-4,
                CheckNormals = rs.HasNormals,
                CheckColors = rs.HasColors,
                CheckUVs = rs.HasPerVertexUVs,
                CheckNames = true
            };

            var parsed = T9IndependentParsers.ParseGLTF(bytes);
            string ew = T9ContentOracle.CompareScenes(expected, parsed, cmp);
            if (ew != "") return CaseOutcome.Silent($"{(glb ? "GLB" : "GLTF")}_Write_Mismatch", ew);

            var b = new DMesh3Builder();
            var rr = new GLTFReader().Read(new MemoryStream(bytes), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"GLTFReader:{rr.code}:{ShortMsg(rr.message)}");
            string er = T9ContentOracle.CompareScenes(expected, T9ContentOracle.FromBuilder(b), cmp);
            if (er != "") return CaseOutcome.Silent($"{(glb ? "GLB" : "GLTF")}_Readback_Mismatch", er);
            return CaseOutcome.Ok();
        }

        // =================== Cross-Format Conversions ===================

        static CaseOutcome RunCrossConvertRich(T9RandomSceneGenerator.RichScene rs)
        {
            // RichScene -> OBJ -> DMesh3 -> PLY (bin LE double) -> DMesh3 -> GLB -> DMesh3 -> check N+C+UV+Pos
            var wopt = WriteOptions.Defaults;
            wopt.RealPrecisionDigits = 15;
            wopt.bPerVertexNormals = rs.HasNormals;
            wopt.bPerVertexColors = rs.HasColors;
            wopt.bPerVertexUVs = rs.HasPerVertexUVs || rs.HasSeamUVLayer;

            var sw = new StringWriter(CultureInfo.InvariantCulture);
            var w1 = new OBJWriter().Write(sw, rs.WriteMeshes, wopt);
            if (w1.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_OBJW:{w1.code}");
            var b1 = new DMesh3Builder();
            var r1 = new OBJReader().Read(new StringReader(sw.ToString()), ReadOptions.Defaults, b1);
            if (r1.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_OBJR:{r1.code}");

            var msPly = new MemoryStream();
            var woptPly = wopt; woptPly.bWriteBinary = true;
            using (var bw = new BinaryWriter(msPly, Encoding.ASCII, true)) {
                var w2 = new PLYWriter().Write(bw, b1.Meshes.Select(m => new WriteMesh(m)).ToList(), woptPly);
                if (w2.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_PLYW:{w2.code}");
            }
            var b2 = new DMesh3Builder();
            var r2 = new PLYReader().Read(new BinaryReader(new MemoryStream(msPly.ToArray())), ReadOptions.Defaults, b2);
            if (r2.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_PLYR:{r2.code}");

            var msGlb = new MemoryStream();
            var w3 = new GLTFWriter { CenterNodes = true }.WriteGLB(msGlb, b2.Meshes.Select(m => new WriteMesh(m)).ToList(), wopt);
            if (w3.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_GLBW:{w3.code}");
            var b3 = new DMesh3Builder();
            var r3 = new GLTFReader().Read(new MemoryStream(msGlb.ToArray()), ReadOptions.Defaults, b3);
            if (r3.code != IOCode.Ok) return CaseOutcome.Refused($"XConv_GLBR:{r3.code}");

            var exp = SceneFromRich(rs, includeMaterials: false, useSeamUV: rs.HasSeamUVLayer);
            var cmp = new T9ContentOracle.CompareOptions {
                PosTol = 1e-4, CheckNormals = rs.HasNormals, CheckColors = rs.HasColors, ColorTol = 1.0 / 254.0,
                CheckUVs = rs.HasPerVertexUVs || rs.HasSeamUVLayer, MergeMeshesBeforeCompare = true
            };
            string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b3), cmp);
            return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("XConv_OBJ_PLY_GLB_Mismatch", err);
        }

        static CaseOutcome RunCrossConvertGeom(T9RandomSceneGenerator.RichScene rs)
        {
            // RichScene -> GLB -> 3MF -> OFF -> ASCII STL -> check geometry & winding (including x=500000!)
            var msGlb = new MemoryStream();
            var w1 = new GLTFWriter { CenterNodes = true }.WriteGLB(msGlb, rs.WriteMeshes, WriteOptions.Defaults);
            if (w1.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_GLBW:{w1.code}");
            var b1 = new DMesh3Builder();
            var r1 = new GLTFReader().Read(new MemoryStream(msGlb.ToArray()), ReadOptions.Defaults, b1);
            if (r1.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_GLBR:{r1.code}");

            var ms3mf = new MemoryStream();
            var w2 = new ThreeMFWriter { Unit = "millimeter" }.Write(ms3mf, b1.Meshes.Select(m => new WriteMesh(m)).ToList(), WriteOptions.Defaults);
            if (w2.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_3MFW:{w2.code}");
            var b2 = new DMesh3Builder();
            var r2 = new ThreeMFReader().Read(new MemoryStream(ms3mf.ToArray()), ReadOptions.Defaults, b2);
            if (r2.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_3MFR:{r2.code}");

            var swOff = new StringWriter(CultureInfo.InvariantCulture);
            var wopt = WriteOptions.Defaults; wopt.RealPrecisionDigits = 15;
            var w3 = new OFFWriter().Write(swOff, b2.Meshes.Select(m => new WriteMesh(m)).ToList(), wopt);
            if (w3.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_OFFW:{w3.code}");
            var b3 = new DMesh3Builder();
            var r3 = new OFFReader().Read(new StringReader(swOff.ToString()), ReadOptions.Defaults, b3);
            if (r3.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_OFFR:{r3.code}");

            var swStl = new StringWriter(CultureInfo.InvariantCulture);
            wopt.bWriteBinary = false;
            var w4 = new STLWriter().Write(swStl, b3.Meshes.Select(m => new WriteMesh(m)).ToList(), wopt);
            if (w4.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_STLW:{w4.code}");
            var b4 = new DMesh3Builder();
            var r4 = new STLReader().Read(new StringReader(swStl.ToString()), ReadOptions.Defaults, b4);
            if (r4.code != IOCode.Ok) return CaseOutcome.Refused($"XGeom_STLR:{r4.code}");

            var exp = SceneFromRich(rs);
            string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b4), new T9ContentOracle.CompareOptions {
                PosTol = 1e-4, MergeMeshesBeforeCompare = true
            });
            return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("XConv_GLTF_3MF_OFF_STL_Mismatch", err);
        }

        // =================== External-Program Quirky Files ===================

        static CaseOutcome RunExternalOBJ(string objTxt, string mtlTxt)
        {
            string tmpDir = null;
            try {
                if (mtlTxt != null) {
                    tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_extobj_" + Guid.NewGuid().ToString("N"));
                    Directory.CreateDirectory(tmpDir);
                    // Extract mtllib filename from objTxt
                    string mtlName = "ext.mtl";
                    foreach (var line in objTxt.Split(new[] { "\r\n", "\n", "\r" }, StringSplitOptions.None)) {
                        if (line.StartsWith("mtllib ")) { mtlName = line.Substring(7).Trim(); break; }
                    }
                    File.WriteAllText(Path.Combine(tmpDir, mtlName), mtlTxt);
                }
                var exp = T9IndependentParsers.ParseOBJ(objTxt, mtlTxt);
                var reader = new OBJReader();
                if (tmpDir != null) reader.MTLFileSearchPaths = new List<string> { tmpDir };
                var ropt = ReadOptions.Defaults; ropt.ReadMaterials = mtlTxt != null;
                var b = new DMesh3Builder();
                var rr = reader.Read(new StringReader(objTxt), ropt, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"ExtOBJReader:{rr.code}:{ShortMsg(rr.message)}");

                var act = T9ContentOracle.FromBuilder(b);
                bool hasN = exp.Meshes.Any(m => m.HasNormals);
                bool hasC = exp.Meshes.Any(m => m.HasColors);
                bool hasUV = exp.Meshes.Any(m => m.HasUVs);
                string err = T9ContentOracle.CompareScenes(exp, act, new T9ContentOracle.CompareOptions {
                    PosTol = 1e-5, CheckNormals = hasN, CheckColors = hasC, CheckUVs = hasUV,
                    CheckMaterials = mtlTxt != null, MergeMeshesBeforeCompare = true
                });
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("ExtOBJ_Read_Mismatch", err);
            } finally {
                if (tmpDir != null && Directory.Exists(tmpDir)) Directory.Delete(tmpDir, true);
            }
        }

        static CaseOutcome RunExternalPLY(byte[] plyBytes)
        {
            var exp = T9IndependentParsers.ParsePLY(plyBytes);
            var b = new DMesh3Builder();
            var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(plyBytes)), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"ExtPLYReader:{rr.code}:{ShortMsg(rr.message)}");
            string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                PosTol = 1e-4, CheckNormals = true, CheckColors = true, CheckUVs = true, ColorTol = 1.0 / 254.0, MergeMeshesBeforeCompare = true
            });
            return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("ExtPLY_Read_Mismatch", err);
        }

        static CaseOutcome RunExternal3MF(byte[] tmfBytes)
        {
            var exp = T9IndependentParsers.Parse3MF(tmfBytes, convertToMm: true);
            var b = new DMesh3Builder();
            var rr = new ThreeMFReader { ConvertToMillimeters = true }.Read(new MemoryStream(tmfBytes), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Ext3MFReader:{rr.code}:{ShortMsg(rr.message)}");
            string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                PosTol = 1e-4, CheckNames = true
            });
            return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("Ext3MF_Read_Mismatch", err);
        }

        static CaseOutcome RunExternalGLB(byte[] glbBytes)
        {
            var exp = T9IndependentParsers.ParseGLTF(glbBytes);
            var b = new DMesh3Builder();
            var rr = new GLTFReader().Read(new MemoryStream(glbBytes), ReadOptions.Defaults, b);
            if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"ExtGLBReader:{rr.code}:{ShortMsg(rr.message)}");
            string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                PosTol = 1e-4, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true, ColorTol = 1.0 / 254.0
            });
            return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("ExtGLB_Read_Mismatch", err);
        }

        // =================== Targeted Everyday External-Program Quirks ===================

        void RunTargetedQuirks(CampaignStats stats)
        {
            // Q1. OBJ 1D vt u shifts all subsequent UV indices silently (only warning, IOCode.Ok)
            ExecWithTimeout(stats, "Quirk_OBJ_1D_vt_shifts_indices", () => {
                string obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.5\nvt 0.1 0.2\nvt 0.3 0.4\nvt 0.5 0.6\nf 1/2 2/3 3/4\n";
                var warnings = new List<string>();
                var r = new OBJReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new StringReader(obj), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q1:{rr.code}");
                var m = b.Meshes[0];
                if (!m.HasVertexUVs) return CaseOutcome.Silent("OBJ_1D_vt_drops_or_shifts_UV", $"UVs lost (warnings={warnings.Count})");
                Vector2f uv0 = m.GetVertexUV(0), uv1 = m.GetVertexUV(1), uv2 = m.GetVertexUV(2);
                if ((uv0 - new Vector2f(0.1f, 0.2f)).Length > 1e-4 || (uv1 - new Vector2f(0.3f, 0.4f)).Length > 1e-4 || (uv2 - new Vector2f(0.5f, 0.6f)).Length > 1e-4)
                    return CaseOutcome.Silent("OBJ_1D_vt_shifts_UV_indices", $"UVs shifted! got ({uv0}),({uv1}),({uv2}) expected (0.1,0.2),(0.3,0.4),(0.5,0.6), warnings={warnings.Count}");
                return CaseOutcome.Ok();
            });

            // Q2. OBJ mixed colored/uncolored v or RGBA v silently drops ALL colors with NO warning
            ExecWithTimeout(stats, "Quirk_OBJ_RGBA_vertex_colors", () => {
                string obj = "v 0 0 0 1 0 0 1\nv 1 0 0 0 1 0 1\nv 0 1 0 0 0 1 1\nf 1 2 3\n";
                var warnings = new List<string>();
                var r = new OBJReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new StringReader(obj), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q2a:{rr.code}");
                if (!b.Meshes[0].HasVertexColors && warnings.Count == 0)
                    return CaseOutcome.Silent("OBJ_RGBA_Colors_SilentDrop", $"All vertex colors silently dropped (HasVertexColors=false, reader.HasPerVertexColors={r.HasPerVertexColors}, warnings=0)");
                return CaseOutcome.Ok();
            });

            ExecWithTimeout(stats, "Quirk_OBJ_Mixed_Colored_Uncolored_v", () => {
                string obj = "v 0 0 0 1 0 0\nv 1 0 0 0 1 0\nv 0 1 0\nf 1 2 3\n";
                var warnings = new List<string>();
                var r = new OBJReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new StringReader(obj), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q2b:{rr.code}");
                if (!b.Meshes[0].HasVertexColors && warnings.Count == 0)
                    return CaseOutcome.Silent("OBJ_Mixed_Colors_SilentDrop", $"All vertex colors silently dropped (HasVertexColors=false, reader.HasPerVertexColors={r.HasPerVertexColors}, warnings=0)");
                return CaseOutcome.Ok();
            });

            // Q3. OBJ unreferenced vn/vt silently assigned to vertices when count == vCount
            ExecWithTimeout(stats, "Quirk_OBJ_Unreferenced_vn_vt_Assigned", () => {
                string obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 -1\nvn 0 0 -1\nvn 0 0 -1\nvt 0.9 0.9\nvt 0.9 0.9\nvt 0.9 0.9\nf 1 2 3\n";
                var b = new DMesh3Builder();
                var rr = new OBJReader().Read(new StringReader(obj), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q3:{rr.code}");
                var m = b.Meshes[0];
                if (m.HasVertexNormals || m.HasVertexUVs)
                    return CaseOutcome.Silent("OBJ_Unreferenced_vn_vt_Assigned", $"Face had 'f 1 2 3' (no vn/vt refs), yet mesh got HasNormals={m.HasVertexNormals}, HasUVs={m.HasVertexUVs}!");
                return CaseOutcome.Ok();
            });

            // Q4. OBJ inline # comments on g / mtllib / usemtl
            ExecWithTimeout(stats, "Quirk_OBJ_Inline_Hash_Comment", () => {
                string obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\ng Top # first group\nf 1 2 3\ng Top # same group different comment\nf 2 4 3\n";
                var b = new DMesh3Builder();
                var rr = new OBJReader().Read(new StringReader(obj), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q4:{rr.code}");
                var m = b.Meshes[0];
                if (m.HasTriangleGroups && m.GetTriangleGroup(0) != m.GetTriangleGroup(1))
                    return CaseOutcome.Silent("OBJ_Inline_Comment_Corrupts_Group", $"Same group 'Top' split into groups {m.GetTriangleGroup(0)} and {m.GetTriangleGroup(1)} because inline # comment wasn't stripped!");
                return CaseOutcome.Ok();
            });

            // Q5. OBJWriter with custom GenericMaterial subclass (not OBJMaterial) emits usemtl without newmtl in .mtl
            ExecWithTimeout(stats, "Quirk_OBJWriter_GenericMaterial_MissingNewmtl", () => {
                string tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_gm_" + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(tmpDir);
                try {
                    var m = T9RandomSceneGenerator.MakeRichMesh(new Random(5), 2, Vector3d.Zero, 1.0, false, false, false, false, out _);
                    var wm = new WriteMesh(m) {
                        Materials = new List<GenericMaterial> { new SimpleGenericMaterial { name = "PlainMat", id = 0, DiffuseColor = new Vector3f(0.5f, 0.5f, 0.5f), Alpha = 1f } }
                    };
                    var tmap = new IndexMap(false, m.MaxTriangleID);
                    foreach (int t in m.TriangleIndices()) tmap[t] = 0;
                    wm.TriToMaterialMap = tmap;
                    string mtlPath = Path.Combine(tmpDir, "plain.mtl");
                    var wopt = WriteOptions.Defaults; wopt.bWriteMaterials = true; wopt.MaterialFilePath = mtlPath;
                    var sw = new StringWriter(CultureInfo.InvariantCulture);
                    var wr = new OBJWriter().Write(sw, new List<WriteMesh> { wm }, wopt);
                    if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"Q5:{wr.code}");
                    string objTxt = sw.ToString();
                    string mtlTxt = File.Exists(mtlPath) ? File.ReadAllText(mtlPath) : "";
                    if (objTxt.Contains("usemtl PlainMat") && !mtlTxt.Contains("newmtl PlainMat"))
                        return CaseOutcome.Silent("OBJWriter_GenericMaterial_OrphanUsemtl", $"OBJ emits 'usemtl PlainMat' but .mtl is missing 'newmtl PlainMat' (mtl len={mtlTxt.Length})!");
                    return CaseOutcome.Ok();
                } finally { Directory.Delete(tmpDir, true); }
            });

            // Q6. PLY CR-only line endings & UTF-8 BOM via BinaryReader (StandardMeshReader default)
            ExecWithTimeout(stats, "Quirk_PLY_CR_Only_LineEndings", () => {
                string ply = "ply\rformat ascii 1.0\relement vertex 3\rproperty float x\rproperty float y\rproperty float z\relement face 1\rproperty list uchar int vertex_indices\rend_header\r0 0 0\r1 0 0\r0 1 0\r3 0 1 2\r";
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(Encoding.ASCII.GetBytes(ply))), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"PLY_CR_Only:{rr.code}:{ShortMsg(rr.message)}");
                return b.Meshes.Count == 1 && b.Meshes[0].TriangleCount == 1 ? CaseOutcome.Ok() : CaseOutcome.Silent("PLY_CR_Only_Corrupt", "wrong count");
            });

            ExecWithTimeout(stats, "Quirk_PLY_UTF8_BOM", () => {
                string ply = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";
                byte[] bom = new byte[] { 0xEF, 0xBB, 0xBF };
                byte[] body = Encoding.UTF8.GetBytes(ply);
                byte[] all = bom.Concat(body).ToArray();
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(all)), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"PLY_UTF8_BOM:{rr.code}:{ShortMsg(rr.message)}");
                return CaseOutcome.Ok();
            });

            // Q7. PLY face_group silently dropped when reading into DMesh3Builder
            ExecWithTimeout(stats, "Quirk_PLY_face_group_SilentDrop", () => {
                string ply =
                    "ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\n" +
                    "element face 2\nproperty list uchar int vertex_indices\nproperty int face_group\nend_header\n" +
                    "0 0 0\n1 0 0\n1 1 0\n0 1 0\n3 0 1 2 7\n3 0 2 3 9\n";
                var warnings = new List<string>();
                var r = new PLYReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new BinaryReader(new MemoryStream(Encoding.ASCII.GetBytes(ply))), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q7:{rr.code}");
                var m = b.Meshes[0];
                if (!m.HasTriangleGroups)
                    return CaseOutcome.Silent("PLY_face_group_SilentDrop", $"PLY has face_group (7, 9) and PLYReader reads it, yet DMesh3.HasTriangleGroups=false (warnings={warnings.Count})!");
                return CaseOutcome.Ok();
            });

            // Q8. PLY ASCII missing coordinate on line 1 silently scrambles subsequent vertices across line boundary!
            ExecWithTimeout(stats, "Quirk_PLY_ASCII_ShortRow_ScramblesNextVertex", () => {
                string ply =
                    "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n" +
                    "element face 1\nproperty list uchar int vertex_indices\nend_header\n" +
                    "0 0\n1 0 0\n0 1 0\n3 0 1 2\n99\n"; // row 0 missing z, extra trailing token
                var warnings = new List<string>();
                var r = new PLYReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new BinaryReader(new MemoryStream(Encoding.ASCII.GetBytes(ply))), ReadOptions.Defaults, b);
                if (rr.code == IOCode.Ok)
                    return CaseOutcome.Silent("PLY_ASCII_ShortRow_ScrambledOk", $"Malformed ASCII PLY (row 0 has 2 coords) returned IOCode.Ok with scrambled v0={b.Meshes[0].GetVertex(0)}, v1={b.Meshes[0].GetVertex(1)} (warnings={warnings.Count})!");
                return CaseOutcome.Refused($"Q8:{rr.code}");
            });

            // Q9. PLY float/int/uint color scaling (e.g. int or uint32 color property)
            ExecWithTimeout(stats, "Quirk_PLY_Uint32_Color_Unscaled", () => {
                string ply =
                    "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n" +
                    "property int red\nproperty int green\nproperty int blue\n" +
                    "element face 1\nproperty list uchar int vertex_indices\nend_header\n" +
                    "0 0 0 128 64 255\n1 0 0 255 0 0\n0 1 0 0 255 0\n3 0 1 2\n";
                var b = new DMesh3Builder();
                var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(Encoding.ASCII.GetBytes(ply))), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q9:{rr.code}");
                var c0 = b.Meshes[0].GetVertexColor(0);
                if (c0.x > 1.5f || c0.y > 1.5f || c0.z > 1.5f)
                    return CaseOutcome.Silent("PLY_IntColor_Unscaled", $"PLY 'property int red/green/blue' returned unnormalized color ({c0.x},{c0.y},{c0.z}) instead of [0,1]!");
                return CaseOutcome.Ok();
            });

            // Q10. STL binary WantPerTriAttribs misaligned when a degenerate triangle is dropped!
            ExecWithTimeout(stats, "Quirk_STL_Binary_TriAttribs_MisalignedOnDegenerate", () => {
                using (var ms = new MemoryStream())
                using (var bw = new BinaryWriter(ms)) {
                    bw.Write(new byte[80]);
                    bw.Write((uint)2); // 2 triangles: tri 0 degenerate (attrib=111), tri 1 valid (attrib=222)
                    // Tri 0: degenerate (same vertex repeated)
                    bw.Write(0f); bw.Write(0f); bw.Write(1f);
                    bw.Write(0f); bw.Write(0f); bw.Write(0f);
                    bw.Write(0f); bw.Write(0f); bw.Write(0f);
                    bw.Write(1f); bw.Write(0f); bw.Write(0f);
                    bw.Write((ushort)111);
                    // Tri 1: valid triangle
                    bw.Write(0f); bw.Write(0f); bw.Write(1f);
                    bw.Write(0f); bw.Write(0f); bw.Write(0f);
                    bw.Write(2f); bw.Write(0f); bw.Write(0f);
                    bw.Write(0f); bw.Write(2f); bw.Write(0f);
                    bw.Write((ushort)222);
                    bw.Flush();

                    var r = new STLReader { WantPerTriAttribs = true };
                    var b = new DMesh3Builder();
                    var rr = r.Read(new BinaryReader(new MemoryStream(ms.ToArray())), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q10:{rr.code}");
                    var m = b.Meshes[0];
                    var attribs = (DVector<short>)b.Metadata[0][STLReader.PerTriAttribMetadataName];
                    if (attribs.Length != m.TriangleCount || (m.TriangleCount == 1 && attribs[0] != 222))
                        return CaseOutcome.Silent("STL_TriAttribs_Misaligned", $"Mesh has {m.TriangleCount} tri, but tri_attrib has {attribs.Length} entries with attribs[0]={attribs[0]} (expected 1 entry == 222)!");
                    return CaseOutcome.Ok();
                }
            });

            // Q10b. OBJ inline # comment on usemtl silently drops material assignment with IOCode.Ok & 0 warnings
            ExecWithTimeout(stats, "Quirk_OBJ_Inline_Comment_Drops_Material", () => {
                string tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_usemtl_" + Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(tmpDir);
                try {
                    File.WriteAllText(Path.Combine(tmpDir, "c.mtl"), "newmtl Red\nKd 1 0 0\n");
                    string obj = "mtllib c.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl Red # primary wall\nf 1 2 3\n";
                    var warnings = new List<string>();
                    var r = new OBJReader { MTLFileSearchPaths = new List<string> { tmpDir } };
                    r.warningEvent += (s, _) => warnings.Add(s);
                    var ropt = ReadOptions.Defaults; ropt.ReadMaterials = true;
                    var b = new DMesh3Builder();
                    var rr = r.Read(new StringReader(obj), ropt, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q10b:{rr.code}");
                    int matId = b.MaterialAssignment != null && b.MaterialAssignment.Count > 0 ? b.MaterialAssignment[0] : -1;
                    if (matId < 0)
                        return CaseOutcome.Silent("OBJ_Inline_Comment_Drops_Material", $"Material 'Red' silently dropped (matId={matId}, warnings={warnings.Count}) due to inline '# primary wall'!");
                    return CaseOutcome.Ok();
                } finally { Directory.Delete(tmpDir, true); }
            });

            // Q10c. OBJWriter bWriteMaterials=true with MaterialFilePath=null throws NullReferenceException
            ExecWithTimeout(stats, "Quirk_OBJWriter_NullMaterialFilePath", () => {
                var m = T9RandomSceneGenerator.MakeRichMesh(new Random(6), 2, Vector3d.Zero, 1.0, false, false, false, false, out _);
                var wopt = WriteOptions.Defaults; wopt.bWriteMaterials = true; wopt.MaterialFilePath = null;
                var wr = new OBJWriter().Write(new StringWriter(), new List<WriteMesh> { new WriteMesh(m) }, wopt);
                return wr.code == IOCode.Ok ? CaseOutcome.Ok() : CaseOutcome.Refused($"Q10c:{wr.code}");
            });

            // Q11. OFF inline # comment on header or counts line
            ExecWithTimeout(stats, "Quirk_OFF_Inline_Hash_Comment", () => {
                string off = "OFF # cube\n4 2 0 # 4 verts 2 tris\n0 0 0 # v0\n1 0 0\n1 1 0\n0 1 0\n3 0 1 2 # f0\n3 0 2 3\n";
                var b = new DMesh3Builder();
                var rr = new OFFReader().Read(new StringReader(off), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"OFF_InlineComment:{rr.code}:{ShortMsg(rr.message)}");
                return b.Meshes[0].TriangleCount == 2 ? CaseOutcome.Ok() : CaseOutcome.Silent("OFF_InlineComment_WrongCount", $"tris={b.Meshes[0].TriangleCount}");
            });

            // Q12. 3MF secondary production-extension part with different unit (mm main, meter secondary!)
            ExecWithTimeout(stats, "Quirk_3MF_SecondaryPart_DifferentUnit", () => {
                var (zipBytes, desc) = T9RandomSceneGenerator.GenerateExternal3MF(999, forceSecondaryDiffUnit: true);
                var exp = T9IndependentParsers.Parse3MF(zipBytes, convertToMm: true);
                var warnings = new List<string>();
                var r = new ThreeMFReader { ConvertToMillimeters = true };
                r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new MemoryStream(zipBytes), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q12:{rr.code}");
                string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions { PosTol = 1e-4, CheckNames = true });
                if (err != "") return CaseOutcome.Silent("3MF_SecondaryPart_WrongUnit", $"{desc} (warnings={warnings.Count}): {err}");
                return CaseOutcome.Ok();
            });

            // Q13. 3MF OPC entry with different case / URI-encoded %20 / ./ prefix
            ExecWithTimeout(stats, "Quirk_3MF_OPC_URI_Encoded_Path", () => {
                string model =
                    "<?xml version=\"1.0\" encoding=\"UTF-8\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                    "<resources><object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>" +
                    "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources><build><item objectid=\"1\"/></build></model>";
                string rels =
                    "<?xml version=\"1.0\" encoding=\"UTF-8\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                    "<Relationship Target=\"/3D/My%20Model.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>";
                using (var ms = new MemoryStream()) {
                    using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                        void Add(string p, string c) { using (var w = new StreamWriter(zip.CreateEntry(p).Open(), new UTF8Encoding(false))) w.Write(c); }
                        Add("_rels/.rels", rels);
                        Add("3D/My Model.model", model);
                    }
                    var b = new DMesh3Builder();
                    var rr = new ThreeMFReader().Read(new MemoryStream(ms.ToArray()), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"3MF_OPC_Percent20:{rr.code}:{ShortMsg(rr.message)}");
                    return CaseOutcome.Ok();
                }
            });

            // Q14. glTF anisotropic & mirrored scale [-1000, 1, 0.001] breaks normal_matrix -> normals unflipped / wrong!
            ExecWithTimeout(stats, "Quirk_GLTF_AnisoMirror_NormalMatrix", () => {
                var (glb, desc) = T9RandomSceneGenerator.GenerateExternalGLB(777, forceAnisoMirror: true);
                var exp = T9IndependentParsers.ParseGLTF(glb);
                var b = new DMesh3Builder();
                var rr = new GLTFReader().Read(new MemoryStream(glb), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q14:{rr.code}");
                string err = T9ContentOracle.CompareScenes(exp, T9ContentOracle.FromBuilder(b), new T9ContentOracle.CompareOptions {
                    PosTol = 1e-4, CheckNormals = true, CheckColors = true, CheckUVs = true, CheckNames = true, ColorTol = 1.0 / 254.0
                });
                if (err != "") return CaseOutcome.Silent("GLTF_AnisoScale_NormalMatrix_Fallback", $"{desc}: {err}");
                return CaseOutcome.Ok();
            });

            // Q15. GLTFWriter writes point-cloud mesh (0 tris) as mode:0 -> GLTFReader drops vertices silently!
            ExecWithTimeout(stats, "Quirk_GLTF_PointCloud_SilentDrop", () => {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
                var ms = new MemoryStream();
                var wr = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m, "Cloud") }, WriteOptions.Defaults);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"Q15W:{wr.code}");
                var warnings = new List<string>();
                var r = new GLTFReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new MemoryStream(ms.ToArray()), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Q15R:{rr.code}");
                if (b.Meshes.Count == 1 && b.Meshes[0].VertexCount == 0 && warnings.Count == 0)
                    return CaseOutcome.Silent("GLTF_PointCloud_SilentDrop", "GLTFWriter wrote 3 vertices as mode:0 POINTS, GLTFReader returned Ok with 0 vertices and 0 warnings!");
                return CaseOutcome.Ok();
            });

            // Q16. GLTFWriter tiny non-zero normal (length 5e-8f) zeroed by Normalize()
            ExecWithTimeout(stats, "Quirk_GLTFWriter_TinyNormal_Zeroed", () => {
                var m = new DMesh3(true, false, false, false);
                var ni = new NewVertexInfo(new Vector3d(0, 0, 0), new Vector3f(0, 0, 5e-8f));
                m.AppendVertex(ni);
                ni.v = new Vector3d(1, 0, 0); m.AppendVertex(ni);
                ni.v = new Vector3d(0, 1, 0); m.AppendVertex(ni);
                m.AppendTriangle(0, 1, 2);
                var wopt = WriteOptions.Defaults; wopt.bPerVertexNormals = true;
                var ms = new MemoryStream();
                var wr = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m) }, wopt);
                if (wr.code != IOCode.Ok) return CaseOutcome.Refused($"Q16:{wr.code}");
                var parsed = T9IndependentParsers.ParseGLTF(ms.ToArray());
                if (parsed.Meshes.Count == 1 && parsed.Meshes[0].Triangles.Count == 1 && parsed.Meshes[0].Triangles[0].Na.Length < 0.5f)
                    return CaseOutcome.Silent("GLTFWriter_TinyNormal_Zeroed", $"Valid non-zero normal (0,0,5e-8) written as zero vector {parsed.Meshes[0].Triangles[0].Na}!");
                return CaseOutcome.Ok();
            });
        }

        // =================== Cut-off / Truncated Files Campaign ===================

        void RunTruncationCampaign(CampaignStats stats, int seed)
        {
            var rng = new Random(seed);
            var box = T9RandomSceneGenerator.MakeRichMesh(rng, 2, Vector3d.Zero, 1.0, true, true, true, true, out _);

            // Prepare 1 valid file per format
            // 1. OBJ
            string validObj;
            {
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wopt = WriteOptions.Defaults; wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true; wopt.bPerVertexUVs = true;
                new OBJWriter().Write(sw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validObj = sw.ToString();
            }
            // 2. PLY ASCII & Binary
            byte[] validPlyAsc, validPlyBin;
            {
                var wopt = WriteOptions.Defaults; wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                wopt.bWriteBinary = false; new PLYWriter().Write(sw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validPlyAsc = Encoding.ASCII.GetBytes(sw.ToString());
                var ms = new MemoryStream();
                wopt.bWriteBinary = true;
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) new PLYWriter().Write(bw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validPlyBin = ms.ToArray();
            }
            // 3. STL ASCII & Binary
            byte[] validStlAsc, validStlBin;
            {
                var wopt = WriteOptions.Defaults;
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                wopt.bWriteBinary = false; new STLWriter().Write(sw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validStlAsc = Encoding.ASCII.GetBytes(sw.ToString());
                var ms = new MemoryStream();
                wopt.bWriteBinary = true;
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) new STLWriter().Write(bw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validStlBin = ms.ToArray();
            }
            // 4. OFF
            string validOff;
            {
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                new OFFWriter().Write(sw, new List<WriteMesh> { new WriteMesh(box) }, WriteOptions.Defaults);
                validOff = sw.ToString();
            }
            // 5. 3MF
            byte[] valid3mf;
            {
                var ms = new MemoryStream();
                new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box) }, WriteOptions.Defaults);
                valid3mf = ms.ToArray();
            }
            // 6. GLB & ASCII glTF
            byte[] validGlb, validGltf;
            {
                var wopt = WriteOptions.Defaults; wopt.bPerVertexNormals = true; wopt.bPerVertexColors = true;
                var ms = new MemoryStream();
                new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validGlb = ms.ToArray();
                var sw = new StringWriter(CultureInfo.InvariantCulture);
                new GLTFWriter().WriteGLTF(sw, new List<WriteMesh> { new WriteMesh(box) }, wopt);
                validGltf = Encoding.UTF8.GetBytes(sw.ToString());
            }

            // Cut fractions: header cut, 25%, 50%, 75%, near-end (minus few bytes)
            double[] fracs = { 0.05, 0.25, 0.50, 0.75, 0.95 };

            foreach (double frac in fracs) {
                // OBJ truncated mid-file / mid-line
                int objCut = Math.Max(1, (int)(validObj.Length * frac));
                ExecWithTimeout(stats, $"Trunc_OBJ_{frac:F2}", () => {
                    string cut = validObj.Substring(0, objCut);
                    var warnings = new List<string>();
                    var r = new OBJReader(); r.warningEvent += (s, _) => warnings.Add(s);
                    var b = new DMesh3Builder();
                    var rr = r.Read(new StringReader(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncOBJ:{rr.code}");
                    int tris = b.Meshes.Sum(m => m.TriangleCount);
                    if (tris < box.TriangleCount)
                        return CaseOutcome.Silent("Trunc_OBJ_AcceptedOk", $"Cut at {objCut}/{validObj.Length}: returned IOCode.Ok with {tris}/{box.TriangleCount} tris (warnings={warnings.Count})");
                    return CaseOutcome.Ok();
                });

                // PLY ASCII truncated
                int plyAscCut = Math.Max(1, (int)(validPlyAsc.Length * frac));
                ExecWithTimeout(stats, $"Trunc_PLY_Asc_{frac:F2}", () => {
                    byte[] cut = validPlyAsc.Take(plyAscCut).ToArray();
                    var b = new DMesh3Builder();
                    var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(cut)), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncPLYAsc:{rr.code}");
                    return CaseOutcome.Silent("Trunc_PLYAsc_AcceptedOk", $"Cut at {plyAscCut}/{validPlyAsc.Length}: returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris!");
                });

                // PLY Binary truncated
                int plyBinCut = Math.Max(1, (int)(validPlyBin.Length * frac));
                ExecWithTimeout(stats, $"Trunc_PLY_Bin_{frac:F2}", () => {
                    byte[] cut = validPlyBin.Take(plyBinCut).ToArray();
                    var b = new DMesh3Builder();
                    var rr = new PLYReader().Read(new BinaryReader(new MemoryStream(cut)), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncPLYBin:{rr.code}");
                    return CaseOutcome.Silent("Trunc_PLYBin_AcceptedOk", $"Cut at {plyBinCut}/{validPlyBin.Length}: returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris!");
                });

                // STL ASCII truncated (including right before endsolid!)
                int stlAscCut = Math.Max(1, (int)(validStlAsc.Length * frac));
                ExecWithTimeout(stats, $"Trunc_STL_Asc_{frac:F2}", () => {
                    string cut = Encoding.ASCII.GetString(validStlAsc, 0, stlAscCut);
                    var warnings = new List<string>();
                    var r = new STLReader(); r.warningEvent += (s, _) => warnings.Add(s);
                    var b = new DMesh3Builder();
                    var rr = r.Read(new StringReader(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncSTLAsc:{rr.code}");
                    int tris = b.Meshes.Sum(m => m.TriangleCount);
                    return CaseOutcome.Silent("Trunc_STLAsc_AcceptedOk", $"Cut at {stlAscCut}/{validStlAsc.Length}: returned IOCode.Ok with {tris}/{box.TriangleCount} tris (warnings={warnings.Count})!");
                });

                // STL Binary truncated (note frac=0.05 is < 84 bytes!)
                int stlBinCut = Math.Max(1, (int)(validStlBin.Length * frac));
                ExecWithTimeout(stats, $"Trunc_STL_Bin_{frac:F2}", () => {
                    byte[] cut = validStlBin.Take(stlBinCut).ToArray();
                    var b = new DMesh3Builder();
                    var rr = new STLReader().Read(new BinaryReader(new MemoryStream(cut)), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncSTLBin:{rr.code}");
                    return CaseOutcome.Silent("Trunc_STLBin_AcceptedOk", $"Cut at {stlBinCut}/{validStlBin.Length}: returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris!");
                });

                // OFF truncated
                int offCut = Math.Max(1, (int)(validOff.Length * frac));
                ExecWithTimeout(stats, $"Trunc_OFF_{frac:F2}", () => {
                    string cut = validOff.Substring(0, offCut);
                    var b = new DMesh3Builder();
                    var rr = new OFFReader().Read(new StringReader(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncOFF:{rr.code}");
                    return CaseOutcome.Silent("Trunc_OFF_AcceptedOk", $"Cut at {offCut}/{validOff.Length}: returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris!");
                });

                // 3MF truncated
                int tmfCut = Math.Max(1, (int)(valid3mf.Length * frac));
                ExecWithTimeout(stats, $"Trunc_3MF_{frac:F2}", () => {
                    byte[] cut = valid3mf.Take(tmfCut).ToArray();
                    var b = new DMesh3Builder();
                    var rr = new ThreeMFReader().Read(new MemoryStream(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"Trunc3MF:{rr.code}");
                    return CaseOutcome.Silent("Trunc_3MF_AcceptedOk", $"Cut at {tmfCut}/{valid3mf.Length}: returned IOCode.Ok!");
                });

                // GLB truncated (check also truncation right after JSON chunk!)
                int glbCut = Math.Max(1, (int)(validGlb.Length * frac));
                ExecWithTimeout(stats, $"Trunc_GLB_{frac:F2}", () => {
                    byte[] cut = validGlb.Take(glbCut).ToArray();
                    var warnings = new List<string>();
                    var r = new GLTFReader(); r.warningEvent += (s, _) => warnings.Add(s);
                    var b = new DMesh3Builder();
                    var rr = r.Read(new MemoryStream(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncGLB:{rr.code}");
                    return CaseOutcome.Silent("Trunc_GLB_AcceptedOk", $"Cut at {glbCut}/{validGlb.Length}: returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris (warnings={warnings.Count})!");
                });

                // glTF ASCII truncated
                int gltfCut = Math.Max(1, (int)(validGltf.Length * frac));
                ExecWithTimeout(stats, $"Trunc_GLTF_{frac:F2}", () => {
                    byte[] cut = validGltf.Take(gltfCut).ToArray();
                    var b = new DMesh3Builder();
                    var rr = new GLTFReader().Read(new MemoryStream(cut), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncGLTF:{rr.code}");
                    return CaseOutcome.Silent("Trunc_GLTF_AcceptedOk", $"Cut at {gltfCut}/{validGltf.Length}: returned IOCode.Ok!");
                });
            }

            // Extra structural cut: GLB truncated right after JSON chunk (0 BIN bytes or truncated trailing chunk header)
            ExecWithTimeout(stats, "Trunc_GLB_ExactAfterJsonChunk", () => {
                uint jsonLen = BitConverter.ToUInt32(validGlb, 12);
                int cutLen = 12 + 8 + (int)jsonLen; // header + JSON chunk only, entire BIN chunk missing!
                byte[] cut = validGlb.Take(cutLen).ToArray();
                var warnings = new List<string>();
                var r = new GLTFReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new MemoryStream(cut), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncGLB_AfterJson:{rr.code}");
                return CaseOutcome.Silent("Trunc_GLB_AfterJson_AcceptedOk", $"Cut right after JSON ({cutLen}/{validGlb.Length}): returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris (warnings={warnings.Count})!");
            });

            // Extra structural cut: GLB with embedded data-URI buffer inside JSON, truncated mid-trailing-chunk header
            ExecWithTimeout(stats, "Trunc_GLB_DeclaredLenExceedsFile_WithEmbeddedURI", () => {
                byte[] triBytes = new byte[36];
                Buffer.BlockCopy(BitConverter.GetBytes(1.0f), 0, triBytes, 12, 4); // v1 = (1,0,0)
                Buffer.BlockCopy(BitConverter.GetBytes(1.0f), 0, triBytes, 28, 4); // v2 = (0,1,0)
                string b64 = Convert.ToBase64String(triBytes);
                string json =
                    "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}]," +
                    "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]," +
                    $"\"buffers\":[{{\"uri\":\"data:application/octet-stream;base64,{b64}\",\"byteLength\":36}}]," +
                    "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}]," +
                    "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]}";
                byte[] jb = Encoding.UTF8.GetBytes(json);
                int jPad = (4 - (jb.Length % 4)) % 4;
                int jLen = jb.Length + jPad;
                using (var ms = new MemoryStream()) {
                    ms.Write(Encoding.ASCII.GetBytes("glTF"), 0, 4);
                    ms.Write(BitConverter.GetBytes((uint)2), 0, 4);
                    ms.Write(BitConverter.GetBytes((uint)(12 + 8 + jLen + 64)), 0, 4); // claims 64 more bytes that were truncated!
                    ms.Write(BitConverter.GetBytes((uint)jLen), 0, 4);
                    ms.Write(BitConverter.GetBytes((uint)0x4E4F534Au), 0, 4);
                    ms.Write(jb, 0, jb.Length);
                    for (int p = 0; p < jPad; ++p) ms.WriteByte(0x20);
                    ms.Write(new byte[] { 0x10, 0x00, 0x00, 0x00 }, 0, 4); // truncated 2nd chunk header (4 of 8 bytes)
                    var warnings = new List<string>();
                    var r = new GLTFReader(); r.warningEvent += (s, _) => warnings.Add(s);
                    var b = new DMesh3Builder();
                    var rr = r.Read(new MemoryStream(ms.ToArray()), ReadOptions.Defaults, b);
                    if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncGLB_DeclLen:{rr.code}");
                    return CaseOutcome.Silent("Trunc_GLB_DeclaredLen_SilentOk", $"Truncated GLB (header claims +64B, trailing chunk cut mid-header) returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris and {warnings.Count} warnings!");
                }
            });

            // Extra structural cut: STL ASCII cut right after complete facet, missing endsolid
            ExecWithTimeout(stats, "Trunc_STL_Asc_MissingEndsolid", () => {
                string full = Encoding.ASCII.GetString(validStlAsc);
                int idx = full.LastIndexOf("endsolid", StringComparison.Ordinal);
                string cut = full.Substring(0, idx);
                var warnings = new List<string>();
                var r = new STLReader(); r.warningEvent += (s, _) => warnings.Add(s);
                var b = new DMesh3Builder();
                var rr = r.Read(new StringReader(cut), ReadOptions.Defaults, b);
                if (rr.code != IOCode.Ok) return CaseOutcome.Refused($"TruncSTLAsc_NoEnd:{rr.code}");
                return CaseOutcome.Silent("Trunc_STLAsc_NoEndsolid_AcceptedOk", $"ASCII STL missing 'endsolid' returned IOCode.Ok with {b.Meshes.Sum(m => m.TriangleCount)} tris (warnings={warnings.Count})!");
            });
        }

        void RunNanExtremeProbe()
        {
            var mNan = new DMesh3();
            mNan.AppendVertex(new Vector3d(double.NaN, 0, 0));
            mNan.AppendVertex(new Vector3d(1e300, 0, 0));
            mNan.AppendVertex(new Vector3d(0, 1, double.PositiveInfinity));
            mNan.AppendTriangle(0, 1, 2);
            var list = new List<WriteMesh> { new WriteMesh(mNan) };
            var notes = new List<string>();

            void TryFmt(string name, Func<IOCode> f)
            {
                try { notes.Add($"{name}={f()}"); }
                catch (Exception ex) { notes.Add($"{name}=THREW:{ex.GetType().Name}"); }
            }
            TryFmt("OBJ", () => new OBJWriter().Write(new StringWriter(), list, WriteOptions.Defaults).code);
            TryFmt("PLY", () => new PLYWriter().Write(new StringWriter(), list, WriteOptions.Defaults).code);
            TryFmt("STL", () => new STLWriter().Write(new StringWriter(), list, WriteOptions.Defaults).code);
            TryFmt("OFF", () => new OFFWriter().Write(new StringWriter(), list, WriteOptions.Defaults).code);
            TryFmt("3MF", () => new ThreeMFWriter().Write(new MemoryStream(), list, WriteOptions.Defaults).code);
            TryFmt("GLB", () => new GLTFWriter().WriteGLB(new MemoryStream(), list, WriteOptions.Defaults).code);

            _out.WriteLine("NaN/Extreme probe (not findings): " + string.Join(", ", notes));
        }
    }
}
