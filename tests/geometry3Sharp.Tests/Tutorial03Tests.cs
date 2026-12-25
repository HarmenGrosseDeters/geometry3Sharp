// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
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

        struct Pow2QualityFixture
        {
            public double BaseBand;
            public DMesh3 Input;
            public DMesh3 Safe;
            public DMesh3 Quality;
            public RemeshQualityResult Result;
            public RemeshCertificate Cert;
        }

        static readonly Lazy<Pow2QualityFixture> QualityFixture = new Lazy<Pow2QualityFixture>(() => {
            double baseBand = 0.20;
            DMesh3 baseIn = Tutorial03RemeshingAndRepairExample.CreateCreasedSteppedPlate(1.0);
            DMesh3 baseSafe = new DMesh3(baseIn);
            var sr = new Remesher(baseSafe);
            sr.SetProjectionTarget(MeshProjectionTarget.Auto(baseIn));
            sr.SetTargetEdgeLength(1.20);
            sr.ApplySafePreset();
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
            return new Pow2QualityFixture {
                BaseBand = baseBand,
                Input = baseIn,
                Safe = baseSafe,
                Quality = qBase,
                Result = resBase,
                Cert = certBase
            };
        });

        static readonly Lazy<Tutorial03RemeshingAndRepairExample.RepairEscalationComparison> RepairFixture =
            new Lazy<Tutorial03RemeshingAndRepairExample.RepairEscalationComparison>(() =>
                Tutorial03RemeshingAndRepairExample.CompareRepairEscalation(1.0));

        [Fact]
        [Trait("Category", "Slow")] // Runs full Classic vs Safe remesh + TwoSided RemeshQualityPass + two determinism QualityPass checks (~4-6 s isolated)
        public void Tutorial03_CreasedRemeshAndQualityPass_VerifiesMetricsAndDeterminism()
        {
            var r0 = Tutorial03RemeshingAndRepairExample.CompareClassicVsSafeRemesh(1.0);

            output.WriteLine(string.Format(
                "CreasedRemesh: in={0} classic={1} (minAng={2:F2}, worst1={3:F2}, degen={4}, SI={5}, H={6:F4}) " +
                "safe={7} (minAng={8:F2}, worst1={9:F2}, SI={10}) quality={11} (status={12}, minAng={13:F2}, worst1={14:F2}, ops={15}, SI={16}, H_fwd={17:E2}, H_bwd={18:E2}, pass={19}, band={20})",
                r0.InputTriangles, r0.ClassicTriangles, r0.ClassicMinAngleDeg, r0.ClassicWorst1PctDeg, r0.ClassicDegenerate,
                r0.ClassicSelfIntersections, r0.ClassicMaxHausdorff,
                r0.SafeTriangles, r0.SafeMinAngleDeg, r0.SafeWorst1PctDeg, r0.SafeSelfIntersections,
                r0.QualityTriangles, r0.QualityStatus, r0.QualityMinAngleDeg, r0.QualityWorst1PctDeg, r0.QualityOpsApplied,
                r0.QualitySelfIntersections, r0.QualityHausdorffForward, r0.QualityHausdorffBackward,
                r0.CertificatePassed, r0.CertificateWithinBand));

            Assert.Equal(340, r0.InputTriangles);
            Assert.Equal(134, r0.ClassicTriangles);
            Assert.InRange(r0.ClassicMinAngleDeg, 0.975, 0.985);
            Assert.InRange(r0.ClassicWorst1PctDeg, 13.515, 13.525);
            Assert.Equal(4, r0.ClassicSelfIntersections);
            Assert.InRange(r0.ClassicMaxHausdorff, 3.2235, 3.2245);
            Assert.Equal(778, r0.SafeTriangles);
            Assert.InRange(r0.SafeMinAngleDeg, 8.385, 8.395);
            Assert.InRange(r0.SafeWorst1PctDeg, 15.475, 15.485);
            Assert.Equal(0, r0.SafeSelfIntersections);
            Assert.Equal(714, r0.QualityTriangles);
            Assert.Equal(RemeshQualityStatus.Improved, r0.QualityStatus);
            Assert.Equal(72, r0.QualityOpsApplied);
            Assert.Equal(0, r0.QualitySelfIntersections);
            Assert.InRange(r0.QualityMinAngleDeg, 29.975, 29.985);
            Assert.InRange(r0.QualityWorst1PctDeg, 30.835, 30.845);
            Assert.True(r0.QualityMinAngleDeg > r0.SafeMinAngleDeg);
            Assert.True(r0.QualityWorst1PctDeg > r0.SafeWorst1PctDeg);
            Assert.True(r0.QualityHausdorffForward <= 1.60e-5 && r0.QualityHausdorffBackward <= 1.60e-5);
            Assert.True(r0.CertificatePassed);
            Assert.True(r0.CertificateWithinBand);

            // Determinism of RemeshQualityPass on identical safe remesh input
            DMesh3 qA = new DMesh3(r0.SafeMesh);
            DMesh3 qB = new DMesh3(r0.SafeMesh);
            var passA = new RemeshQualityPass(qA, r0.InputMesh) {
                MaxDeviation = 0.16,
                TwoSided = true,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0
            }.Compute();
            var passB = new RemeshQualityPass(qB, r0.InputMesh) {
                MaxDeviation = 0.16,
                TwoSided = true,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0
            }.Compute();
            Assert.Equal(passA.Status, passB.Status);
            Assert.Equal("", Invariance.Difference(qA, qB));
        }

        [Theory]
        [Trait("Category", "Slow")] // First Theory row initializes shared Remesher(ApplySafePreset) + RemeshQualityPass + Hausdorff fixture (~1-7 s under parallel cold JIT)
        [InlineData(true)]
        [InlineData(false)]
        public void Tutorial03_QualityPassAndCertificate_Pow2ScalesBitIdentical(bool useLargeScale)
        {
            Pow2QualityFixture fix = QualityFixture.Value;
            Assert.Equal(RemeshQualityStatus.Improved, fix.Result.Status);
            Assert.True(fix.Cert.Passed);

            Similarity s = useLargeScale ? Similarity.Pow2Large : Similarity.Pow2Small;
            DMesh3 inS = Invariance.Transformed(fix.Input, s);
            DMesh3 safeS = Invariance.Transformed(fix.Safe, s);
            double bandS = fix.BaseBand * s.Scale;
            RemeshQualityResult resS = new RemeshQualityPass(safeS, inS) {
                MaxDeviation = bandS,
                TwoSided = false,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0,
                MaxPasses = 4
            }.Compute();
            RemeshCertificate certS = RemeshCertificate.Compute(inS, safeS, bandS);

            Assert.Equal(fix.Result.Status, resS.Status);
            Assert.Equal(fix.Result.Flips, resS.Flips);
            Assert.Equal(fix.Result.Splits, resS.Splits);
            Assert.Equal(fix.Result.Collapses, resS.Collapses);
            Assert.Equal(fix.Result.Relocations, resS.Relocations);
            Assert.Equal(fix.Cert.Passed, certS.Passed);
            Assert.Equal(fix.Cert.WithinBand, certS.WithinBand);
            Assert.Equal("", Invariance.Difference(fix.Quality, Invariance.MappedBack(safeS, s)));
        }

        [Fact]
        public void Tutorial03_AdaptiveSizing_RefinesDomeAndThinFinWithinDeviation()
        {
            var s0 = Tutorial03RemeshingAndRepairExample.CompareUniformVsAdaptiveSizing(1.0);

            output.WriteLine(string.Format(
                "AdaptiveSizing: in={0} uniform={1} (minAng={2:F2}, H={3:F4}, SI={4}) " +
                "adaptive={5} (minAng={6:F2}, H={7:F4}, SI={8}, fin={9:F3}, dome={10:F3}, flat={11:F3}, pass={12})",
                s0.InputTriangles, s0.UniformTriangles, s0.UniformMinAngleDeg, s0.UniformMaxHausdorff, s0.UniformSelfIntersections,
                s0.AdaptiveTriangles, s0.AdaptiveMinAngleDeg, s0.AdaptiveMaxHausdorff, s0.AdaptiveSelfIntersections,
                s0.AdaptiveMeanFinEdge, s0.AdaptiveMeanDomeEdge, s0.AdaptiveMeanFlatEdge, s0.AdaptivePassed));

            Assert.Equal(174, s0.InputTriangles);
            Assert.Equal(242, s0.UniformTriangles);
            Assert.InRange(s0.UniformMaxHausdorff, 0.78245, 0.78255);
            Assert.Equal(1000, s0.AdaptiveTriangles);
            Assert.True(s0.AdaptivePassed);
            Assert.Equal(0, s0.AdaptiveSelfIntersections);
            Assert.InRange(s0.AdaptiveMeanFinEdge, 0.4495, 0.4505);
            Assert.InRange(s0.AdaptiveMeanDomeEdge, 0.8535, 0.8545);
            Assert.InRange(s0.AdaptiveMeanFlatEdge, 1.6765, 1.6775);
            Assert.InRange(s0.AdaptiveMaxHausdorff, 0.18845, 0.18855);
            Assert.InRange(s0.UniformMaxHausdorff / s0.AdaptiveMaxHausdorff, 4.145, 4.155);
            Assert.True(s0.AdaptiveMeanFinEdge < s0.AdaptiveMeanFlatEdge);
            Assert.True(s0.AdaptiveMeanDomeEdge < s0.AdaptiveMeanFlatEdge);
            Assert.True(s0.AdaptiveMaxHausdorff <= s0.UniformMaxHausdorff + 1e-6);
        }

        [Fact]
        public void Tutorial03_AdaptiveSizing_IsDeterministicAndHandlesEmptyInput()
        {
            DMesh3 empty = Tutorial03RemeshingAndRepairExample.RunAdaptiveRemesh(new DMesh3(), 1.0, 0.1, 0.2);
            Assert.Equal(0, empty.TriangleCount);

            DMesh3 input = Tutorial03RemeshingAndRepairExample.CreatePlateWithFinAndBoss(1.0);
            DMesh3 a = Tutorial03RemeshingAndRepairExample.RunAdaptiveRemesh(input, 2.10, 0.09, 0.48);
            DMesh3 b = Tutorial03RemeshingAndRepairExample.RunAdaptiveRemesh(input, 2.10, 0.09, 0.48);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Fact]
        [Trait("Category", "Slow")] // Runs full RepairEscalation comparison (~3-6 s when cold/comparing two full runs)
        public void Tutorial03_RepairEscalation_IsDeterministic()
        {
            var r0 = RepairFixture.Value;
            var r1 = Tutorial03RemeshingAndRepairExample.CompareRepairEscalation(1.0);

            output.WriteLine(string.Format(
                "RepairEscalation: crackedIn={0} autoClosed={1} robustPath={2}; " +
                "asmAutoSI={3} asmAutoReason='{4}' asmRobustPath={5} exact={6} robustSI={7} iou={8:F4} lostOut={9:F4}; " +
                "soupAutoClosed={10} soupAutoSI={11} soupAutoReason='{12}' solidifyPath={13} solidifyTris={14} solidifyLostOut={15:F4}; " +
                "wrapRawTris={16} alpha={17:F4} offset={18:F4} snapTris={19} snapMoved={20:F4} snapH={21:F4} conv={22} snapMinAng={23:F2}",
                r0.CrackedTriangles, r0.CrackedAutoClosed, r0.CrackedRobustPath,
                r0.AssemblyAutoSelfIntersections, r0.AssemblyAutoNotClean, r0.AssemblyRobustPath,
                r0.AssemblyRobustUsedExactResolve, r0.AssemblyRobustSelfIntersections,
                r0.AssemblyRobustVolumeIoU, r0.AssemblyRobustLostOutsideShare,
                r0.SoupAutoClosed, r0.SoupAutoSelfIntersections, r0.SoupAutoNotClean,
                r0.SoupSolidifyPath, r0.SoupSolidifyTriangles, r0.SoupSolidifyLostOutsideShare,
                r0.SoupWrapRawTriangles, r0.SoupWrapUsedAlpha, r0.SoupWrapUsedOffset,
                r0.SoupWrapSnappedTriangles, r0.SoupWrapSnappedMovedShare,
                r0.SoupWrapSnappedHausdorffUpper, r0.SoupWrapSnappedHausdorffConverged, r0.SoupWrapSnappedMinAngleDeg));

            Assert.Equal(106, r0.CrackedTriangles);
            Assert.True(r0.CrackedAutoClosed);
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r0.CrackedRobustPath);
            Assert.Equal("", r0.CrackedRobustNotClean);
            Assert.Equal(128, r0.AssemblyAutoSelfIntersections);
            Assert.Equal("self-intersections", r0.AssemblyAutoNotClean);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r0.AssemblyRobustPath);
            Assert.True(r0.AssemblyRobustUsedExactResolve);
            Assert.Equal(0, r0.AssemblyRobustSelfIntersections);
            Assert.Equal("", r0.AssemblyRobustNotClean);
            Assert.InRange(r0.AssemblyRobustVolumeIoU, 0.99995, 1.00005);
            Assert.InRange(r0.AssemblyRobustLostOutsideShare, 0.0, 0.00005);
            Assert.Equal(151, r0.SoupAutoSelfIntersections);
            Assert.Equal("self-intersections", r0.SoupAutoNotClean);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r0.SoupSolidifyPath);
            Assert.Equal(714, r0.SoupSolidifyTriangles);
            Assert.InRange(r0.SoupSolidifyLostOutsideShare, 0.0, 0.00005);
            Assert.Equal("", r0.SoupSolidifyNotClean);
            Assert.Equal(1088, r0.SoupWrapRawTriangles);
            Assert.InRange(r0.SoupWrapUsedAlpha, 0.65785, 0.65795);
            Assert.InRange(r0.SoupWrapUsedOffset, 0.06575, 0.06585);
            Assert.Equal("", r0.SoupWrapRawNotClean);
            Assert.Equal(1088, r0.SoupWrapSnappedTriangles);
            Assert.InRange(100.0 * r0.SoupWrapSnappedMovedShare, 79.485, 79.495);
            Assert.InRange(r0.SoupWrapSnappedHausdorffUpper, 1.35585, 1.35595);
            Assert.True(r0.SoupWrapSnappedHausdorffConverged);
            Assert.InRange(r0.SoupWrapSnappedMinAngleDeg, 0.115, 0.125);
            Assert.Equal("", r0.SoupWrapSnappedNotClean);

            Assert.Equal("", Invariance.Difference(r0.CrackedRobustMesh, r1.CrackedRobustMesh));
            Assert.Equal("", Invariance.Difference(r0.AssemblyRobustRepair, r1.AssemblyRobustRepair));
            Assert.Equal("", Invariance.Difference(r0.SoupRobustSolidify, r1.SoupRobustSolidify));
            Assert.Equal("", Invariance.Difference(r0.SoupWrapSnapped, r1.SoupWrapSnapped));
        }

        [Theory]
        [Trait("Category", "Slow")] // Tests ExactResolve, Solidify, and snapped MeshAlphaWrap at 2^k scales sharing RepairFixture (~2-5 s on cold row)
        [InlineData(true)]
        [InlineData(false)]
        public void Tutorial03_RepairEscalationAndSnappedWrap_Pow2ScalesBitIdentical(bool useLargeScale)
        {
            var r0 = RepairFixture.Value;
            Similarity s = useLargeScale ? Similarity.Pow2Large : Similarity.Pow2Small;

            var robustAsmS = new MeshRobustRepair(Invariance.Transformed(r0.AssemblyInput, s));
            Assert.True(robustAsmS.Apply(), robustAsmS.ResultReason);
            Assert.Equal(r0.AssemblyRobustPath, robustAsmS.ResultPath);
            Assert.Equal("", Invariance.Difference(r0.AssemblyRobustRepair, Invariance.MappedBack(robustAsmS.Mesh, s)));

            var robustSoupS = new MeshRobustRepair(Invariance.Transformed(r0.SoupInput, s)) { SolidifyResolution = 32, WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.True(robustSoupS.Apply(), robustSoupS.ResultReason);
            Assert.Equal(r0.SoupSolidifyPath, robustSoupS.ResultPath);
            Assert.Equal("", Invariance.Difference(r0.SoupRobustSolidify, Invariance.MappedBack(robustSoupS.Mesh, s)));

            DMesh3 soupS = Invariance.Transformed(r0.SoupInput, s);
            double diagS = soupS.CachedBounds.DiagonalLength;
            var wrapS = new MeshAlphaWrap(soupS) {
                Alpha = diagS / 18.0,
                Offset = diagS / 180.0,
                SnapToInput = true
            };
            Assert.True(wrapS.Compute() && wrapS.Result != null, wrapS.Status + " " + wrapS.Error);
            Assert.Equal("", Invariance.Difference(r0.SoupWrapSnapped, Invariance.MappedBack(wrapS.Result, s)));
        }

        [Fact]
        public void Tutorial03_MarkdownSnippetsRendersAndDocLimits_AreValidAndVendorClean()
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

            VerifyMarkdownSnippetsAndLengths(docPath, "Tutorial03RemeshingAndRepairExample.cs", snippets);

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
                    sb.Append(rawLines[i].Substring(indent).TrimEnd());
            }
            return sb.ToString();
        }

        static void VerifyMarkdownSnippetsAndLengths(string mdPath, string expectedFile, Dictionary<string, string> snippets)
        {
            string[] lines = File.ReadAllText(mdPath).Replace("\r\n", "\n").Split('\n');
            int snippetMarkers = 0;
            var para = new List<string>();
            Action flushPara = () => {
                if (para.Count == 0) return;
                string joined = string.Join(" ", para);
                Assert.True(joined.Length <= 700, string.Format("Paragraph exceeds 700 chars ({0}): {1}", joined.Length, joined));
                para.Clear();
            };

            bool inCodeFence = false;
            char fenceChar = '\0';
            int fenceLen = 0;

            for (int i = 0; i < lines.Length; ++i) {
                string t = lines[i].Trim();
                if (!inCodeFence) {
                    Match mOpen = Regex.Match(t, @"^<!--\s*snippet:\s*([^#\s]+)#([^\s]+)\s*-->$");
                    if (mOpen.Success) {
                        flushPara();
                        snippetMarkers++;
                        Assert.Equal(expectedFile, mOpen.Groups[1].Value);
                        string id = mOpen.Groups[2].Value;
                        Assert.True(snippets.TryGetValue(id, out string expectedBody), "Unknown snippet: " + id);

                        i++;
                        Assert.True(i < lines.Length);
                        Match fOpen = Regex.Match(lines[i].Trim(), @"^(`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)", RegexOptions.IgnoreCase);
                        Assert.True(fOpen.Success, "Expected C# code fence after snippet opener in " + mdPath);
                        char fCh = fOpen.Groups[1].Value[0];
                        int fLn = fOpen.Groups[1].Value.Length;

                        i++;
                        var block = new List<string>();
                        bool closed = false;
                        while (i < lines.Length) {
                            string ft = lines[i].Trim();
                            if (ft.Length >= fLn && AllSameChar(ft, fCh)) {
                                closed = true;
                                break;
                            }
                            block.Add(lines[i].TrimEnd());
                            i++;
                        }
                        Assert.True(closed, "Unclosed C# fence in snippet " + id);
                        Assert.Equal(expectedBody, string.Join("\n", block));

                        i++;
                        Assert.True(i < lines.Length && Regex.IsMatch(lines[i].Trim(), @"^<!--\s*/snippet\s*-->$"),
                            "Missing <!-- /snippet --> closing tag after fence in snippet " + id);
                        continue;
                    }

                    Match bareCsharp = Regex.Match(t, @"^(`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)", RegexOptions.IgnoreCase);
                    Assert.False(bareCsharp.Success, "Bare C# code fence without <!-- snippet: ... --> in " + mdPath);

                    Match otherFence = Regex.Match(t, @"^(`{3,}|~{3,})(?:\S.*)?$");
                    if (otherFence.Success) {
                        flushPara();
                        inCodeFence = true;
                        fenceChar = otherFence.Groups[1].Value[0];
                        fenceLen = otherFence.Groups[1].Value.Length;
                        continue;
                    }

                    if (t.StartsWith("|", StringComparison.Ordinal)) {
                        flushPara();
                        Assert.True(lines[i].Length <= 500, string.Format("Table row exceeds 500 chars ({0}): {1}", lines[i].Length, lines[i]));
                        continue;
                    }
                    if (string.IsNullOrEmpty(t) || t.StartsWith("#", StringComparison.Ordinal) || t == "---"
                        || t.StartsWith("![", StringComparison.Ordinal)) {
                        flushPara();
                        continue;
                    }
                    if (t.StartsWith(">", StringComparison.Ordinal) || t.StartsWith("- ", StringComparison.Ordinal)) {
                        flushPara();
                        para.Add(t);
                        continue;
                    }
                    para.Add(t);
                } else {
                    if (t.Length >= fenceLen && AllSameChar(t, fenceChar))
                        inCodeFence = false;
                }
            }
            flushPara();
            Assert.True(snippetMarkers >= 5);
        }

        static bool AllSameChar(string s, char ch)
        {
            for (int k = 0; k < s.Length; ++k)
                if (s[k] != ch) return false;
            return s.Length > 0;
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
