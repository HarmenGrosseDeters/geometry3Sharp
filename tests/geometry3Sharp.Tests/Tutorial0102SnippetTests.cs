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
            Dictionary<string, string> snippets = LoadSnippets(examplesDir);

            string[] mdFiles = {
                Path.Combine(root, "docs", "guides", "tutorials", "01-mesh-creation-and-queries.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "02-mesh-simplification.md"),
            };

            var mdSnippetRx = new Regex(
                @"<!--\s*snippet:\s*([A-Za-z0-9_./-]+\.cs)#([A-Za-z0-9_.-]+)\s*-->\r?\n```csharp\r?\n([\s\S]*?)```\r?\n<!--\s*/snippet\s*-->",
                RegexOptions.Compiled);
            var mdFenceRx = new Regex(@"```csharp\b", RegexOptions.Compiled);
            var imgRx = new Regex(@"!\[[^\]]*\]\((assets/[^)]+\.png)\)", RegexOptions.Compiled);

            int totalSnippets = 0, totalImages = 0;
            foreach (string mdPath in mdFiles) {
                string text = File.ReadAllText(mdPath);
                int fences = mdFenceRx.Matches(text).Count;
                MatchCollection matches = mdSnippetRx.Matches(text);
                Assert.True(fences > 0, mdPath + " must contain pulled csharp snippets");
                Assert.Equal(fences, matches.Count);

                foreach (Match m in matches) {
                    string key = m.Groups[1].Value + "#" + m.Groups[2].Value;
                    Assert.True(snippets.TryGetValue(key, out string expected), $"Missing snippet '{key}' for {mdPath}");
                    string actual = m.Groups[3].Value.Replace("\r\n", "\n");
                    Assert.Equal(expected, actual);
                    totalSnippets++;
                }

                string mdDir = Path.GetDirectoryName(mdPath);
                MatchCollection imgs = imgRx.Matches(text);
                Assert.True(imgs.Count > 0, mdPath + " must link at least one rendered PNG asset");
                foreach (Match im in imgs) {
                    string assetPath = Path.Combine(mdDir, im.Groups[1].Value.Replace('/', Path.DirectorySeparatorChar));
                    Assert.True(File.Exists(assetPath), "Missing PNG asset: " + assetPath);
                    byte[] bytes = File.ReadAllBytes(assetPath);
                    Assert.True(bytes.Length > 1024, "PNG asset unexpectedly small: " + assetPath);
                    Assert.Equal((byte)137, bytes[0]);
                    Assert.Equal((byte)80, bytes[1]);
                    Assert.Equal((byte)78, bytes[2]);
                    Assert.Equal((byte)71, bytes[3]);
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
            string[] checkFiles = {
                Path.Combine(root, "docs", "guides", "tutorials", "README.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "01-mesh-creation-and-queries.md"),
                Path.Combine(root, "docs", "guides", "tutorials", "02-mesh-simplification.md"),
                Path.Combine(root, "docs", "examples", "Tutorial01MeshCreationAndQueriesExample.cs"),
                Path.Combine(root, "docs", "examples", "Tutorial02MeshSimplificationExample.cs"),
            };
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

            // Tutorial 1: exact winding number, ray hit triangle ID, and reduction counts under 2^k scaling.
            DMesh3 baseSphere = Tutorial01MeshCreationAndQueriesExample.CreateUtmSphere(12);
            MeshTransforms.Translate(baseSphere, -Tutorial01MeshCreationAndQueriesExample.UtmOffset);

            int refHitTri = -1;
            double refWinding = double.NaN;
            DMesh3 refReduced = null;

            foreach (Similarity sim in pow2) {
                DMesh3 scaled = new DMesh3(baseSphere);
                MeshTransforms.Scale(scaled, sim.Scale);

                var tree = new DMeshAABBTree3(scaled, autoBuild: true);
                Vector3d rayOrigin = sim.Scale * new Vector3d(3.0, 0.25, 0.5);
                Vector3d rayDir = new Vector3d(-1.0, 0.0, 0.0);
                int hitTri = tree.FindNearestHitTriangle(new Ray3d(rayOrigin, rayDir));
                double w = tree.WindingNumber(sim.Scale * new Vector3d(0.25, 0.125, -0.25));

                var r = new Reducer(scaled);
                r.ReduceToTriangleCount(300);

                if (sim == Similarity.Identity) {
                    refHitTri = hitTri;
                    refWinding = w;
                    refReduced = scaled;
                } else {
                    Assert.Equal(refHitTri, hitTri);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refWinding), BitConverter.DoubleToInt64Bits(w));
                    Assert.Equal(refReduced.TriangleCount, scaled.TriangleCount);
                    Assert.Equal(refReduced.VertexCount, scaled.VertexCount);
                    foreach (int vid in refReduced.VertexIndices()) {
                        Vector3d expected = refReduced.GetVertex(vid) * sim.Scale;
                        Vector3d got = scaled.GetVertex(vid);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(got.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(got.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(got.z));
                    }
                }
            }

            // Tutorial 2: MeshEnvelope containment invariant under 2^k scaling.
            DMesh3 spike = Tutorial02MeshSimplificationExample.CreateSpikedBox();
            double dev = 0.05;
            DMesh3 refTwoSided = new DMesh3(spike);
            new Reducer(refTwoSided) { MaxDeviation = dev, MaxDeviationTwoSided = true }.ReduceToTriangleCount(12);

            foreach (Similarity sim in pow2) {
                DMesh3 sSpike = new DMesh3(spike);
                MeshTransforms.Scale(sSpike, sim.Scale);
                DMesh3 sReduced = new DMesh3(refTwoSided);
                MeshTransforms.Scale(sReduced, sim.Scale);
                var env = new MeshEnvelope(sSpike, dev * sim.Scale);
                Assert.Equal(EnvelopeStatus.Ready, env.Status);
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                foreach (int tid in sReduced.TriangleIndices()) {
                    sReduced.GetTriVertices(tid, ref a, ref b, ref c);
                    Assert.True(env.ContainsTriangle(a, b, c));
                }
            }
        }

        static Dictionary<string, string> LoadSnippets(string examplesDir)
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
                        openId = sm.Groups[1].Value;
                        body.Clear();
                        continue;
                    }
                    Match em = endTag.Match(line);
                    if (em.Success) {
                        Assert.Equal(openId, em.Groups[1].Value);
                        snippets[fileName + "#" + openId] = Dedent(body);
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
