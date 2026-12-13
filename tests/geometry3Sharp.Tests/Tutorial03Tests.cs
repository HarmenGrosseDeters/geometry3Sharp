// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using g3;
using g3.Examples;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class Tutorial03Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial03Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        [Fact]
        public void Tutorial03_CreasedRemeshAndQualityPass_VerifiesMetricsAndDeterminism()
        {
            var r0 = Tutorial03RemeshingAndRepairExample.CompareClassicVsSafeRemesh(1.0);
            var r1 = Tutorial03RemeshingAndRepairExample.CompareClassicVsSafeRemesh(1.0);

            output.WriteLine(string.Format(
                "CreasedRemesh: in={0} classic={1} (minAng={2:F2}, worst1={3:F2}, degen={4}, SI={5}, H={6:F4}) " +
                "safe={7} (minAng={8:F2}, worst1={9:F2}, SI={10}) quality={11} (minAng={12:F2}, worst1={13:F2}, ops={14}, SI={15}, H_fwd={16:E2}, H_bwd={17:E2}, pass={18}, band={19}, ms={20:F1})",
                r0.InputTriangles, r0.ClassicTriangles, r0.ClassicMinAngleDeg, r0.ClassicWorst1PctDeg, r0.ClassicDegenerate,
                r0.ClassicSelfIntersections, r0.ClassicMaxHausdorff,
                r0.SafeTriangles, r0.SafeMinAngleDeg, r0.SafeWorst1PctDeg, r0.SafeSelfIntersections,
                r0.QualityTriangles, r0.QualityMinAngleDeg, r0.QualityWorst1PctDeg, r0.QualityOpsApplied,
                r0.QualitySelfIntersections, r0.QualityHausdorffForward, r0.QualityHausdorffBackward,
                r0.CertificatePassed, r0.CertificateWithinBand, r0.SafeAndQualityMs));

            Assert.True(r0.CertificatePassed);
            Assert.True(r0.CertificateWithinBand);
            Assert.Equal("", Invariance.Difference(r0.QualityMesh, r1.QualityMesh));
            Assert.Equal(r0.QualityMinAngleDeg, r1.QualityMinAngleDeg);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Tutorial03_QualityPassAndCertificate_Pow2ScalesBitIdentical(bool useLargeScale)
        {
            double baseBand = 0.20;
            DMesh3 baseIn = Tutorial03RemeshingAndRepairExample.CreateCreasedSteppedPlate(1.0);
            DMesh3 baseSafe = new DMesh3(baseIn);
            var sr = new Remesher(baseSafe);
            sr.SetProjectionTarget(MeshProjectionTarget.Auto(baseIn));
            sr.SetTargetEdgeLength(1.20);
            sr.ApplySafePreset();
            sr.MaxDeviation = baseBand;
            MeshConstraintUtil.PreserveBoundaryAndFeatures(sr, 30.0);
            for (int k = 0; k < 3; ++k) sr.BasicRemeshPass();

            DMesh3 qBase = new DMesh3(baseSafe);
            RemeshQualityResult resBase = new RemeshQualityPass(qBase, baseIn) {
                MaxDeviation = baseBand,
                TwoSided = false,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0,
                MaxPasses = 4
            }.Compute();
            RemeshCertificate certBase = RemeshCertificate.Compute(baseIn, qBase, baseBand);

            Similarity s = useLargeScale ? Similarity.Pow2Large : Similarity.Pow2Small;
            DMesh3 inS = Invariance.Transformed(baseIn, s);
            DMesh3 safeS = Invariance.Transformed(baseSafe, s);
            double bandS = baseBand * s.Scale;
            RemeshQualityResult resS = new RemeshQualityPass(safeS, inS) {
                MaxDeviation = bandS,
                TwoSided = false,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0,
                MaxPasses = 4
            }.Compute();
            RemeshCertificate certS = RemeshCertificate.Compute(inS, safeS, bandS);

            Assert.Equal(resBase.Status, resS.Status);
            Assert.Equal(resBase.Flips, resS.Flips);
            Assert.Equal(resBase.Splits, resS.Splits);
            Assert.Equal(resBase.Collapses, resS.Collapses);
            Assert.Equal(resBase.Relocations, resS.Relocations);
            Assert.Equal(certBase.Passed, certS.Passed);
            Assert.Equal(certBase.WithinBand, certS.WithinBand);
            Assert.Equal("", Invariance.Difference(qBase, Invariance.MappedBack(safeS, s)));
        }

        [Fact]
        public void Tutorial03_AdaptiveSizing_RefinesDomeAndThinFinWithinDeviation()
        {
            var s0 = Tutorial03RemeshingAndRepairExample.CompareUniformVsAdaptiveSizing(1.0);

            output.WriteLine(string.Format(
                "AdaptiveSizing: in={0} uniform={1} (minAng={2:F2}, H={3:F4}, SI={4}) " +
                "adaptive={5} (minAng={6:F2}, H={7:F4}, SI={8}, fin={9:F3}, dome={10:F3}, flat={11:F3}, pass={12}, ms={13:F1})",
                s0.InputTriangles, s0.UniformTriangles, s0.UniformMinAngleDeg, s0.UniformMaxHausdorff, s0.UniformSelfIntersections,
                s0.AdaptiveTriangles, s0.AdaptiveMinAngleDeg, s0.AdaptiveMaxHausdorff, s0.AdaptiveSelfIntersections,
                s0.AdaptiveMeanFinEdge, s0.AdaptiveMeanDomeEdge, s0.AdaptiveMeanFlatEdge, s0.AdaptivePassed, s0.AdaptiveMs));

            Assert.True(s0.AdaptivePassed);
            Assert.Equal(0, s0.AdaptiveSelfIntersections);
            Assert.True(s0.AdaptiveMeanFinEdge < s0.AdaptiveMeanFlatEdge);
            Assert.True(s0.AdaptiveMeanDomeEdge < s0.AdaptiveMeanFlatEdge);
            Assert.True(s0.AdaptiveMaxHausdorff <= s0.UniformMaxHausdorff + 1e-6);
        }

        [Fact]
        public void Tutorial03_AdaptiveSizing_IsDeterministic()
        {
            DMesh3 input = Tutorial03RemeshingAndRepairExample.CreatePlateWithFinAndBoss(1.0);
            DMesh3 a = Tutorial03RemeshingAndRepairExample.RunAdaptiveRemesh(input, 2.10, 0.09, 0.48);
            DMesh3 b = Tutorial03RemeshingAndRepairExample.RunAdaptiveRemesh(input, 2.10, 0.09, 0.48);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Fact]
        public void Tutorial03_RepairEscalation_DeterminismAndPow2ScalesBitIdentical()
        {
            var r0 = Tutorial03RemeshingAndRepairExample.CompareRepairEscalation(1.0);

            output.WriteLine(string.Format(
                "RepairEscalation: crackedIn={0} autoClosed={1} robustPath={2}; " +
                "asmAutoSI={3} asmAutoReason='{4}' asmRobustPath={5} exact={6} robustSI={7} iou={8:F4} lostOut={9:F4}; " +
                "soupAutoClosed={10} soupAutoSI={11} soupAutoReason='{12}' solidifyPath={13} solidifyTris={14} solidifyLostOut={15:F4}; " +
                "wrapRawTris={16} alpha={17:F4} offset={18:F4} snapTris={19} snapMoved={20:F4} snapH={21:F4} snapMinAng={22:F2}",
                r0.CrackedTriangles, r0.CrackedAutoClosed, r0.CrackedRobustPath,
                r0.AssemblyAutoSelfIntersections, r0.AssemblyAutoNotClean, r0.AssemblyRobustPath,
                r0.AssemblyRobustUsedExactResolve, r0.AssemblyRobustSelfIntersections,
                r0.AssemblyRobustVolumeIoU, r0.AssemblyRobustLostOutsideShare,
                r0.SoupAutoClosed, r0.SoupAutoSelfIntersections, r0.SoupAutoNotClean,
                r0.SoupSolidifyPath, r0.SoupSolidifyTriangles, r0.SoupSolidifyLostOutsideShare,
                r0.SoupWrapRawTriangles, r0.SoupWrapUsedAlpha, r0.SoupWrapUsedOffset,
                r0.SoupWrapSnappedTriangles, r0.SoupWrapSnappedMovedShare,
                r0.SoupWrapSnappedHausdorffUpper, r0.SoupWrapSnappedMinAngleDeg));

            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r0.AssemblyRobustPath);
            Assert.Equal("", r0.AssemblyRobustNotClean);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r0.SoupSolidifyPath);
            Assert.Equal("", r0.SoupSolidifyNotClean);
            Assert.Equal("", r0.SoupWrapSnappedNotClean);

            // 2^k scaling bit-identity on MeshRobustRepair (ExactResolve and Solidify)
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var rScaledAsm = new MeshRobustRepair(Invariance.Transformed(r0.AssemblyInput, s));
                Assert.True(rScaledAsm.Apply(), rScaledAsm.ResultReason);
                Assert.Equal(r0.AssemblyRobustPath, rScaledAsm.ResultPath);
                Assert.Equal("", Invariance.Difference(r0.AssemblyRobustRepair, Invariance.MappedBack(rScaledAsm.Mesh, s)));

                var rScaledSoup = new MeshRobustRepair(Invariance.Transformed(r0.SoupInput, s)) {
                    SolidifyResolution = 32
                };
                Assert.True(rScaledSoup.Apply(), rScaledSoup.ResultReason);
                Assert.Equal(r0.SoupSolidifyPath, rScaledSoup.ResultPath);
                Assert.Equal("", Invariance.Difference(r0.SoupRobustSolidify, Invariance.MappedBack(rScaledSoup.Mesh, s)));
            }
        }

        [Fact]
        public void Tutorial03_MarkdownSnippetsAndRenders_AreInSyncAndVendorClean()
        {
            string repoRoot = FindRepoRoot();
            string docPath = Path.Combine(repoRoot, "docs", "guides", "tutorials", "03-remeshing-and-repair.md");
            string examplePath = Path.Combine(repoRoot, "docs", "examples", "Tutorial03RemeshingAndRepairExample.cs");
            Assert.True(File.Exists(docPath), "Missing markdown: " + docPath);
            Assert.True(File.Exists(examplePath), "Missing example: " + examplePath);

            Dictionary<string, string> snippets = ExtractSnippets(File.ReadAllText(examplePath));
            Assert.True(snippets.ContainsKey("t03-classic-remesh"));
            Assert.True(snippets.ContainsKey("t03-safe-remesh-quality"));
            Assert.True(snippets.ContainsKey("t03-adaptive-sizing"));
            Assert.True(snippets.ContainsKey("t03-repair-then-and-now"));
            Assert.True(snippets.ContainsKey("t03-alpha-wrap-snap"));

            VerifyMarkdownSnippets(docPath, "Tutorial03RemeshingAndRepairExample.cs", snippets);

            string[] assets = {
                Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets", "t03-remesh-safe-and-quality.png"),
                Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets", "t03-repair-escalation.png")
            };
            byte[] pngSig = { 137, 80, 78, 71, 13, 10, 26, 10 };
            foreach (string asset in assets) {
                Assert.True(File.Exists(asset), "Missing render asset: " + asset);
                byte[] bytes = File.ReadAllBytes(asset);
                Assert.True(bytes.Length > 8000, "Asset unexpectedly small: " + asset);
                for (int i = 0; i < pngSig.Length; ++i)
                    Assert.Equal(pngSig[i], bytes[i]);
            }

            // Ensure no external company software names appear in Tutorial 3 files or DocRender tool sources
            string[] forbidden = {
                "Unity", "Rhino", "Grasshopper", "Revit", "AutoCAD", "SolidWorks", "Blender",
                "Maya", "Houdini", "ZBrush", "MeshLab", "3ds Max", "Unreal", "Fusion 360",
                "CATIA", "Creo", "ParaView", "Ansys", "Abaqus"
            };
            var filesToCheck = new List<string> { docPath, examplePath };
            string docRenderDir = Path.Combine(repoRoot, "tools", "DocRender");
            foreach (string cs in Directory.GetFiles(docRenderDir, "*.cs", SearchOption.AllDirectories)) {
                string norm = cs.Replace('\\', '/');
                if (norm.IndexOf("/bin/", StringComparison.OrdinalIgnoreCase) >= 0 ||
                    norm.IndexOf("/obj/", StringComparison.OrdinalIgnoreCase) >= 0)
                    continue;
                filesToCheck.Add(cs);
            }
            foreach (string file in filesToCheck) {
                string text = File.ReadAllText(file);
                foreach (string word in forbidden) {
                    Assert.False(
                        Regex.IsMatch(text, @"\b" + Regex.Escape(word) + @"\b", RegexOptions.IgnoreCase),
                        string.Format("Forbidden external software name '{0}' found in {1}", word, file));
                }
            }
        }

        static Dictionary<string, string> ExtractSnippets(string sourceText)
        {
            var result = new Dictionary<string, string>(StringComparer.Ordinal);
            string[] lines = sourceText.Replace("\r\n", "\n").Split('\n');
            string activeId = null;
            var body = new List<string>();
            for (int i = 0; i < lines.Length; ++i) {
                string trimmed = lines[i].Trim();
                Match start = Regex.Match(trimmed, @"^//\s*<snippet:([A-Za-z0-9_.\-]+)>\s*$");
                if (start.Success) {
                    Assert.Null(activeId);
                    activeId = start.Groups[1].Value;
                    body.Clear();
                    continue;
                }
                Match end = Regex.Match(trimmed, @"^//\s*</snippet:([A-Za-z0-9_.\-]+)>\s*$");
                if (end.Success) {
                    Assert.Equal(activeId, end.Groups[1].Value);
                    Assert.False(result.ContainsKey(activeId), "Duplicate snippet ID: " + activeId);
                    result[activeId] = Dedent(body);
                    activeId = null;
                    continue;
                }
                if (activeId != null)
                    body.Add(lines[i]);
            }
            Assert.Null(activeId);
            return result;
        }

        static string Dedent(List<string> rawLines)
        {
            int first = 0;
            int last = rawLines.Count - 1;
            while (first <= last && string.IsNullOrWhiteSpace(rawLines[first])) first++;
            while (last >= first && string.IsNullOrWhiteSpace(rawLines[last])) last--;
            int indent = int.MaxValue;
            for (int i = first; i <= last; ++i) {
                if (string.IsNullOrWhiteSpace(rawLines[i])) continue;
                int spaces = 0;
                while (spaces < rawLines[i].Length && rawLines[i][spaces] == ' ') spaces++;
                indent = Math.Min(indent, spaces);
            }
            if (indent == int.MaxValue) indent = 0;
            var sb = new StringBuilder();
            for (int i = first; i <= last; ++i) {
                if (i > first) sb.Append('\n');
                if (!string.IsNullOrWhiteSpace(rawLines[i]) && rawLines[i].Length >= indent)
                    sb.Append(rawLines[i].Substring(indent));
            }
            return sb.ToString();
        }

        static void VerifyMarkdownSnippets(string mdPath, string expectedFile, Dictionary<string, string> snippets)
        {
            string[] lines = File.ReadAllText(mdPath).Replace("\r\n", "\n").Split('\n');
            int snippetMarkers = 0;
            for (int i = 0; i < lines.Length; ++i) {
                string t = lines[i].Trim();
                Match mOpen = Regex.Match(t, @"^<!--\s*snippet:\s*([^#\s]+)#([^\s]+)\s*-->$");
                if (mOpen.Success) {
                    snippetMarkers++;
                    Assert.Equal(expectedFile, mOpen.Groups[1].Value);
                    string id = mOpen.Groups[2].Value;
                    Assert.True(snippets.TryGetValue(id, out string expectedBody), "Unknown snippet: " + id);

                    i++;
                    Assert.True(i < lines.Length && Regex.IsMatch(lines[i].Trim(), @"^(?:`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)", RegexOptions.IgnoreCase));
                    i++;
                    var block = new List<string>();
                    while (i < lines.Length && !lines[i].Trim().StartsWith("```", StringComparison.Ordinal)) {
                        block.Add(lines[i]);
                        i++;
                    }
                    Assert.Equal(expectedBody, string.Join("\n", block));
                    continue;
                }
                Assert.False(Regex.IsMatch(t, @"^(?:`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)", RegexOptions.IgnoreCase),
                    "Bare C# code fence without <!-- snippet: ... --> in " + mdPath);
            }
            Assert.True(snippetMarkers >= 5);
        }

        static string FindRepoRoot()
        {
            string dir = AppContext.BaseDirectory;
            while (!string.IsNullOrEmpty(dir)) {
                if (File.Exists(Path.Combine(dir, "geometry3Sharp_netstandard.csproj")))
                    return dir;
                dir = Directory.GetParent(dir) != null ? Directory.GetParent(dir).FullName : null;
            }
            throw new DirectoryNotFoundException("Could not find repository root.");
        }
    }
}
