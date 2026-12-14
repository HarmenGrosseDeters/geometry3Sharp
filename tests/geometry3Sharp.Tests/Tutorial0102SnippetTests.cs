// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using g3;
using g3.Examples;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class Tutorial0102SnippetTests
    {
        static string FindRepoRoot()
        {
            for (DirectoryInfo dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj")))
                    return dir.FullName;
            }
            throw new DirectoryNotFoundException("Repository root not found above " + AppContext.BaseDirectory);
        }

        [Fact]
        public void Tutorials01And02_SnippetsMatchCompiledExamplesAndAssetsExist()
        {
            string root = FindRepoRoot();
            string examplesDir = Path.Combine(root, "docs", "examples");
            Dictionary<string, string> snippets = LoadSnippetsStrict(examplesDir);

            string[] tutorialPages = {
                Path.Combine(root, "docs", "guides", "tutorials", "01-mesh-creation-and-queries.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "02-mesh-simplification.md"),
            };
            string readmePath = Path.Combine(root, "docs", "guides", "tutorials", "README.md");

            var mdSnippetRx = new Regex(
                @"<!--\s*snippet:\s*([A-Za-z0-9_./-]+\.cs)#([A-Za-z0-9_.-]+)\s*-->\r?\n```csharp\r?\n([\s\S]*?)```\r?\n<!--\s*/snippet\s*-->",
                RegexOptions.Compiled);
            // Catch every C# code fence form (csharp, cs, c#, 3+ backtick or tilde) so hand-written code cannot bypass sync.
            var anyCSharpFenceRx = new Regex(
                @"^\s*(?:`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)",
                RegexOptions.Compiled | RegexOptions.IgnoreCase | RegexOptions.Multiline);
            var imgRx = new Regex(@"!\[[^\]]*\]\((assets/[^)]+\.png)\)", RegexOptions.Compiled);

            int totalSnippets = 0, totalImages = 0;
            foreach (string mdPath in tutorialPages.Concat(new[] { readmePath })) {
                string text = File.ReadAllText(mdPath);
                int fences = anyCSharpFenceRx.Matches(text).Count;
                MatchCollection matches = mdSnippetRx.Matches(text);
                if (mdPath != readmePath)
                    Assert.True(fences > 0, mdPath + " must contain pulled csharp snippets");
                Assert.Equal(fences, matches.Count);

                foreach (Match m in matches) {
                    string key = m.Groups[1].Value + "#" + m.Groups[2].Value;
                    Assert.True(snippets.TryGetValue(key, out string expected), $"Missing snippet '{key}' for {mdPath}");
                    string actual = m.Groups[3].Value.Replace("\r\n", "\n");
                    Assert.Equal(expected, actual);
                    totalSnippets++;
                }

                if (mdPath == readmePath)
                    continue;

                string mdDir = Path.GetDirectoryName(mdPath);
                MatchCollection imgs = imgRx.Matches(text);
                Assert.True(imgs.Count > 0, mdPath + " must link at least one rendered PNG asset");
                foreach (Match im in imgs) {
                    string assetPath = Path.Combine(mdDir, im.Groups[1].Value.Replace('/', Path.DirectorySeparatorChar));
                    Assert.True(File.Exists(assetPath), "Missing PNG asset: " + assetPath);
                    byte[] bytes = File.ReadAllBytes(assetPath);
                    Assert.True(bytes.Length > 1024, "PNG asset unexpectedly small: " + assetPath);
                    byte[] pngSig = { 137, 80, 78, 71, 13, 10, 26, 10 };
                    for (int k = 0; k < pngSig.Length; ++k)
                        Assert.Equal(pngSig[k], bytes[k]);
                    // IHDR chunk length/type and nonzero image dimensions
                    Assert.Equal((byte)'I', bytes[12]);
                    Assert.Equal((byte)'H', bytes[13]);
                    Assert.Equal((byte)'D', bytes[14]);
                    Assert.Equal((byte)'R', bytes[15]);
                    int w = (bytes[16] << 24) | (bytes[17] << 16) | (bytes[18] << 8) | bytes[19];
                    int h = (bytes[20] << 24) | (bytes[21] << 16) | (bytes[22] << 8) | bytes[23];
                    Assert.True(w >= 200 && h >= 200, $"Unexpected PNG dimensions {w}x{h}");
                    totalImages++;
                }
            }

            Assert.True(totalSnippets >= 8);
            Assert.True(totalImages >= 2);
        }

        [Fact]
        public void Tutorials_ContainNoExternalCompanySoftwareNames()
        {
            string root = FindRepoRoot();
            var checkFiles = new List<string> {
                Path.Combine(root, "docs", "guides", "tutorials", "README.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "01-mesh-creation-and-queries.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "02-mesh-simplification.md"),
                Path.Combine(root, "docs", "examples", "Tutorial01MeshCreationAndQueriesExample.cs"),
                Path.Combine(root, "docs", "examples", "Tutorial02MeshSimplificationExample.cs"),
                Path.Combine(root, "tools", "DocRender", "README.md"),
            };
            string docRenderDir = Path.Combine(root, "tools", "DocRender");
            foreach (string cs in Directory.GetFiles(docRenderDir, "*.cs", SearchOption.AllDirectories)) {
                string norm = cs.Replace('\\', '/');
                if (!norm.Contains("/bin/") && !norm.Contains("/obj/"))
                    checkFiles.Add(cs);
            }

            string[] forbidden = {
                "Unity", "Rhino", "Grasshopper", "Revit", "AutoCAD", "SolidWorks",
                "Blender", "Maya", "Houdini", "ZBrush", "MeshLab", "3ds Max",
                "Unreal", "Fusion 360", "CATIA", "Creo", "ParaView", "Ansys", "Abaqus"
            };
            var rx = new Regex(@"\b(" + string.Join("|", forbidden.Select(Regex.Escape)) + @")\b", RegexOptions.IgnoreCase);
            foreach (string path in checkFiles) {
                string text = File.ReadAllText(path);
                Match m = rx.Match(text);
                Assert.False(m.Success, $"{Path.GetFileName(path)} mentions forbidden software name '{m.Value}'");
            }
        }

        [Fact]
        public void Tutorials01And02_Pow2ScalingIsBitIdentical()
        {
            Similarity[] pow2 = { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large };

            // Tutorial 1: exact winding number, non-vacuous ray hit ID, and reduced mesh structure/bits under 2^k scaling.
            DMesh3 baseSphere = Tutorial01MeshCreationAndQueriesExample.CreateUtmSphere(12);
            MeshTransforms.Translate(baseSphere, -Tutorial01MeshCreationAndQueriesExample.UtmOffset);

            int refHitTri = DMesh3.InvalidID;
            double refWinding = double.NaN;
            DMesh3 refReduced = null;

            foreach (Similarity sim in pow2) {
                DMesh3 scaled = new DMesh3(baseSphere);
                MeshTransforms.Scale(scaled, sim.Scale);

                var tree = new DMeshAABBTree3(scaled, autoBuild: true);
                Vector3d rayOrigin = sim.Scale * new Vector3d(3.0, 0.25, 0.5);
                Vector3d rayDir = new Vector3d(-1.0, 0.0, 0.0);
                int hitTri = tree.FindNearestHitTriangle(new Ray3d(rayOrigin, rayDir));
                Assert.NotEqual(DMesh3.InvalidID, hitTri);

                double w = tree.WindingNumber(sim.Scale * new Vector3d(0.25, 0.125, -0.25));
                Assert.Equal(1.0, w, 12);

                new Reducer(scaled).ReduceToTriangleCount(300);
                Assert.True(scaled.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(scaled, checkSelfIntersections: true));

                if (sim == Similarity.Identity) {
                    refHitTri = hitTri;
                    refWinding = w;
                    refReduced = scaled;
                } else {
                    Assert.Equal(refHitTri, hitTri);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refWinding), BitConverter.DoubleToInt64Bits(w));
                    AssertBitIdenticalScaledMesh(refReduced, scaled, sim.Scale);
                }
            }

            // Tutorial 2a: run Reducer with two-sided MaxDeviation at each 2^k scale + check MeshEnvelope inclusion & exclusion.
            DMesh3 spike = Tutorial02MeshSimplificationExample.CreateSpikedBox();
            double dev = 0.05;
            DMesh3 refSpikeReduced = null;
            foreach (Similarity sim in pow2) {
                DMesh3 sSpike = new DMesh3(spike);
                MeshTransforms.Scale(sSpike, sim.Scale);
                DMesh3 reduced = new DMesh3(sSpike);
                new Reducer(reduced) {
                    MaxDeviation = dev * sim.Scale,
                    MaxDeviationTwoSided = true
                }.ReduceToTriangleCount(12);
                Assert.True(reduced.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(reduced, checkSelfIntersections: true));

                if (sim == Similarity.Identity) {
                    refSpikeReduced = reduced;
                } else {
                    AssertBitIdenticalScaledMesh(refSpikeReduced, reduced, sim.Scale);
                }

                var env = new MeshEnvelope(sSpike, dev * sim.Scale);
                Assert.Equal(EnvelopeStatus.Ready, env.Status);
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                foreach (int tid in reduced.TriangleIndices()) {
                    reduced.GetTriVertices(tid, ref a, ref b, ref c);
                    Assert.True(env.ContainsTriangle(a, b, c));
                }
                // Known outside triangle far above the spike tip must be rejected at every 2^k scale.
                Assert.False(env.ContainsTriangle(
                    sim.Scale * new Vector3d(0.9, 0.9, 2.0),
                    sim.Scale * new Vector3d(1.1, 0.9, 2.0),
                    sim.Scale * new Vector3d(1.0, 1.1, 2.0)));
            }

            // Tutorial 2b: run Reducer with PreventSelfIntersections at each 2^k scale on CreateThinGapUChannel.
            DMesh3 uChannel = Tutorial02MeshSimplificationExample.CreateThinGapUChannel();
            DMesh3 refSafeU = null;
            foreach (Similarity sim in pow2) {
                DMesh3 sU = new DMesh3(uChannel);
                MeshTransforms.Scale(sU, sim.Scale);
                new Reducer(sU) { PreventSelfIntersections = true }.ReduceToTriangleCount(36);
                Assert.True(sU.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(sU, checkSelfIntersections: true));
                if (sim == Similarity.Identity)
                    refSafeU = sU;
                else
                    AssertBitIdenticalScaledMesh(refSafeU, sU, sim.Scale);
            }
        }

        static void AssertBitIdenticalScaledMesh(DMesh3 reference, DMesh3 scaled, double scale)
        {
            Assert.Equal(reference.MaxVertexID, scaled.MaxVertexID);
            Assert.Equal(reference.MaxTriangleID, scaled.MaxTriangleID);
            Assert.Equal(reference.VertexCount, scaled.VertexCount);
            Assert.Equal(reference.TriangleCount, scaled.TriangleCount);
            foreach (int vid in reference.VertexIndices()) {
                Assert.True(scaled.IsVertex(vid));
                Vector3d expected = reference.GetVertex(vid) * scale;
                Vector3d got = scaled.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(got.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(got.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(got.z));
            }
            foreach (int tid in reference.TriangleIndices()) {
                Assert.True(scaled.IsTriangle(tid));
                Assert.Equal(reference.GetTriangle(tid), scaled.GetTriangle(tid));
            }
        }

        static Dictionary<string, string> LoadSnippetsStrict(string examplesDir)
        {
            var startTag = new Regex(@"^\s*//\s*<snippet:([A-Za-z0-9_.-]+)>\s*$");
            var endTag = new Regex(@"^\s*//\s*</snippet:([A-Za-z0-9_.-]+)>\s*$");
            var snippets = new Dictionary<string, string>(StringComparer.Ordinal);
            foreach (string file in Directory.GetFiles(examplesDir, "*.cs")) {
                string fileName = Path.GetFileName(file);
                string[] lines = File.ReadAllLines(file);
                string openId = null;
                var body = new List<string>();
                foreach (string line in lines) {
                    Match sm = startTag.Match(line);
                    if (sm.Success) {
                        Assert.Null(openId);
                        openId = sm.Groups[1].Value;
                        body.Clear();
                        continue;
                    }
                    Match em = endTag.Match(line);
                    if (em.Success) {
                        Assert.Equal(openId, em.Groups[1].Value);
                        string key = fileName + "#" + openId;
                        Assert.False(snippets.ContainsKey(key), $"Duplicate snippet key '{key}'");
                        snippets[key] = Dedent(body);
                        openId = null;
                        body.Clear();
                        continue;
                    }
                    if (openId != null)
                        body.Add(line);
                }
                Assert.Null(openId);
            }
            return snippets;
        }

        static string Dedent(List<string> lines)
        {
            int start = 0;
            while (start < lines.Count && string.IsNullOrWhiteSpace(lines[start])) ++start;
            int end = lines.Count - 1;
            while (end >= start && string.IsNullOrWhiteSpace(lines[end])) --end;
            if (start > end) return "";
            int minIndent = int.MaxValue;
            for (int i = start; i <= end; ++i) {
                if (string.IsNullOrWhiteSpace(lines[i])) continue;
                int indent = 0;
                while (indent < lines[i].Length && lines[i][indent] == ' ') ++indent;
                if (indent < minIndent) minIndent = indent;
            }
            if (minIndent == int.MaxValue) minIndent = 0;
            var sw = new StringWriter();
            sw.NewLine = "\n";
            for (int i = start; i <= end; ++i) {
                if (string.IsNullOrWhiteSpace(lines[i]))
                    sw.WriteLine();
                else
                    sw.WriteLine(lines[i].Substring(minIndent).TrimEnd());
            }
            return sw.ToString();
        }
    }
}
