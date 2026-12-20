// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using Xunit;
using Xunit.Abstractions;
using g3;
using gs;
using g3.Examples;

namespace geometry3Sharp.Tests
{
    public sealed class Tutorial05Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial05Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        static readonly Lazy<Tutorial05VoxelsWindingAndSolidifyExample.VoxelVsSolidifyResult> VoxelRun =
            new Lazy<Tutorial05VoxelsWindingAndSolidifyExample.VoxelVsSolidifyResult>(
                () => Tutorial05VoxelsWindingAndSolidifyExample.CompareVoxelizationVsSolidify(0.1));

        static readonly Lazy<Tutorial05VoxelsWindingAndSolidifyExample.NestedShellResult> NestedRun =
            new Lazy<Tutorial05VoxelsWindingAndSolidifyExample.NestedShellResult>(
                () => Tutorial05VoxelsWindingAndSolidifyExample.CompareNestedShellRules(0.0625));

        static readonly Lazy<Tutorial05VoxelsWindingAndSolidifyExample.RefusalAndInsideOutResult> RefusalRun =
            new Lazy<Tutorial05VoxelsWindingAndSolidifyExample.RefusalAndInsideOutResult>(
                () => Tutorial05VoxelsWindingAndSolidifyExample.VerifyRefusalsAndInsideOut());

        static void AssertCleanClosedSolid(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4);
            Assert.True(Invariance.AllFinite(mesh), "Non-finite vertices detected");
            Assert.True(mesh.IsClosed(), "Expected closed mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void Tutorial05_Section1_SolidifyRecoversCleanExactUnionFromCrackedSoup()
        {
            var r = VoxelRun.Value;
            output.WriteLine(
                $"Section1: InputTris={r.InputTriangles}; InputBndEdges={r.InputBoundaryEdges}; ExpectedVol={r.ExpectedVolume:F4}; " +
                $"VoxelTris={r.VoxelTriangles}; VoxelVol={r.VoxelVolume:F4}; VoxelErrPct={r.VoxelVolumeErrorPct:F2}; " +
                $"VoxelHausdorff={r.VoxelHausdorffToExact:F6}; VoxelClosed={r.VoxelClosed}; VoxelClean='{r.VoxelCleanReason}'; " +
                $"SolidifyTris={r.SolidifyTriangles}; SolidifyVol={r.SolidifyVolume:F6}; SolidifyErrPct={r.SolidifyVolumeErrorPct:E3}; " +
                $"SolidifyHausdorff={r.SolidifyHausdorffToExact:E3}; CertStatus={r.SolidifyCertificateStatus}; SolidifyWindingEvals={r.SolidifyWindingEvaluations}");

            Assert.False(r.BrokenInput.IsClosed());
            Assert.True(r.InputBoundaryEdges > 0);

            Assert.False(r.VoxelClosed);
            Assert.NotEqual("", r.VoxelCleanReason);
            Assert.True(r.VoxelHausdorffToExact > r.SolidifyHausdorffToExact,
                $"Expected voxel Hausdorff ({r.VoxelHausdorffToExact}) > solidify Hausdorff ({r.SolidifyHausdorffToExact})");

            AssertCleanClosedSolid(r.SolidifyMesh);
            Assert.False(r.SolidifyTopologyCertified);
            Assert.Equal(ContouringCertificateStatus.InputNotClean, r.SolidifyCertificateStatus);
            Assert.Equal(0, r.SolidifySelfIntersections);
            Assert.True(r.SolidifyVolumeErrorPct < 0.05, $"SolidifyVolumeErrorPct={r.SolidifyVolumeErrorPct}");
            Assert.True(r.SolidifyHausdorffToExact < 0.03, $"SolidifyHausdorff={r.SolidifyHausdorffToExact}");
        }

        [Fact]
        public void Tutorial05_Section2_NestedShellsDistinguishCavityFromAmbiguousUnion()
        {
            var r = NestedRun.Value;
            Assert.True(r.InnerSharePct > 50.0);
            Assert.True(r.ProperSucceeded);
            Assert.Equal(0, r.ProperFlippedByNesting);
            AssertCleanClosedSolid(r.ProperOutput);
            Assert.Equal("", r.ProperCleanReason);
            Assert.Equal(r.ExpectedHollowVolume, r.ProperVolume, 2);

            Assert.False(r.AmbiguousSucceeded);
            Assert.Equal(MeshWindingNumberSolidify.NestingAmbiguous, r.AmbiguousReason);
            Assert.Equal(1, r.AmbiguousFlippedByNesting);

            output.WriteLine(
                $"Section2: OuterVol={r.OuterVolume:F4}; InnerVol={r.InnerVolume:F6}; SharePct={r.InnerSharePct:F2}; " +
                $"ExpectedHollow={r.ExpectedHollowVolume:F6}; ProperVol={r.ProperVolume:F6}; ProperErrPct={r.ProperVolumeErrorPct:E3}; " +
                $"ProperFlipped={r.ProperFlippedByNesting}; AmbiguousReason='{r.AmbiguousReason}'; AmbiguousFlipped={r.AmbiguousFlippedByNesting}");
        }

        [Fact]
        public void Tutorial05_Section3_ThinPlateRefusesAndCheckInsideOutRecoversMirror()
        {
            var r = RefusalRun.Value;
            Assert.False(r.FoilSucceeded);
            Assert.Equal(MeshWindingNumberSolidify.EmptyResult, r.FoilReason);

            Assert.True(r.DefaultOk);
            Assert.False(r.DefaultReversedAsWhole);
            Assert.Equal(r.DefaultSolidVolume, r.DefaultRepairedVolume, 4);

            Assert.True(r.CheckedOk);
            Assert.True(r.CheckedReversedAsWhole);
            AssertCleanClosedSolid(r.RepairedCheckedMesh);
            Assert.Equal("", r.CheckedCleanReason);
            Assert.Equal(r.ExpectedMirrorHollowVolume, r.CheckedRepairedVolume, 4);

            output.WriteLine(
                $"Section3: FoilReason='{r.FoilReason}'; DefaultVol={r.DefaultRepairedVolume:F4}; " +
                $"CheckedReversed={r.CheckedReversedAsWhole}; CheckedVol={r.CheckedRepairedVolume:F4}; " +
                $"ExpectedHollow={r.ExpectedMirrorHollowVolume:F4}");
        }

        [Fact]
        public void Tutorial05_Solidify_IsDeterministicReusableAndPermutationInvariant()
        {
            var first = VoxelRun.Value.SolidifyMesh;
            var second = Tutorial05VoxelsWindingAndSolidifyExample.CompareVoxelizationVsSolidify(0.1).SolidifyMesh;
            Assert.Equal("", Invariance.Difference(first, second));

            DMesh3 bA, bB;
            DMesh3 broken = Tutorial05VoxelsWindingAndSolidifyExample.CreateCrackedOverlappingBlocks(out bA, out bB);
            DMesh3 nested = Tutorial05VoxelsWindingAndSolidifyExample.CreateNestedBoxes(innerInward: true);

            // Reuse one solidify instance across two distinct meshes
            var reused = new MeshWindingNumberSolidify(nested) {
                CellSize = 0.1,
                Adaptive = true,
                UseExactWinding = true,
                CleanupResult = true
            };
            Assert.True(reused.Compute());
            reused.Mesh = broken;
            Assert.True(reused.Compute());
            Assert.Equal("", Invariance.Difference(first, reused.Result));

            // Permutation invariance
            DMesh3 permuted = Invariance.Permuted(broken, 43);
            var permSolid = new MeshWindingNumberSolidify(permuted) {
                CellSize = 0.1,
                Adaptive = true,
                UseExactWinding = true,
                CleanupResult = true
            };
            Assert.True(permSolid.Compute());
            AssertCleanClosedSolid(permSolid.Result);
            Assert.Equal(Invariance.Volume(first), Invariance.Volume(permSolid.Result), 6);
            Assert.True(Invariance.VertexDistance(first, permSolid.Result) <= 1e-10);
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Tutorial05_Solidify_IsInvariantOverAllSimilarities(string similarityName)
        {
            Similarity s = Similarity.ByName(similarityName);
            DMesh3 refMesh = VoxelRun.Value.SolidifyMesh;
            DMesh3 bA, bB;
            DMesh3 broken = Invariance.Transformed(
                Tutorial05VoxelsWindingAndSolidifyExample.CreateCrackedOverlappingBlocks(out bA, out bB), s);

            var op = new MeshWindingNumberSolidify(broken) {
                CellSize = s.ApplyLength(0.1),
                Adaptive = true,
                UseExactWinding = true,
                CleanupResult = true
            };
            Assert.True(op.Compute(), op.ResultReason);
            AssertCleanClosedSolid(op.Result);
            DMesh3 back = Invariance.MappedBack(op.Result, s);

            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(refMesh, back));
            } else {
                double dist = Invariance.VertexDistance(refMesh, back);
                double tol = Math.Max(1.5 * 0.1, s.DistanceResolution(3.0) + 0.02);
                output.WriteLine($"{similarityName}: dist={dist:E4}, tol={tol:E4}, tris={op.Result.TriangleCount}");
                Assert.Equal(Invariance.Volume(refMesh), Invariance.Volume(back), 2);
                Assert.True(dist <= tol, $"{similarityName}: dist={dist} > tol={tol}");
            }
        }

        [Fact]
        public void Tutorial05_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = FindRepoRoot();
            string mdPath = Path.Combine(root, "docs", "guides", "tutorials", "05-voxels-winding-and-solidify.md");
            string csPath = Path.Combine(root, "docs", "examples", "Tutorial05VoxelsWindingAndSolidifyExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "Tutorial05Scene.cs");

            Assert.True(File.Exists(mdPath), "Missing tutorial markdown: " + mdPath);
            VerifyMarkdownSnippetsAndLengths(root, mdPath, expectedMinimumSnippets: 4);

            string png = Path.Combine(root, "docs", "guides", "tutorials", "assets", "t05-voxels-vs-solidify.png");
            AssertValidPngAndNoVendors(png, new[] { mdPath, csPath, scenePath });
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.NamesExceptExtremeFrame();

        internal static void AssertValidPngAndNoVendors(string pngPath, string[] sourceFiles)
        {
            Assert.True(File.Exists(pngPath), "Missing rendered PNG asset: " + pngPath);
            byte[] bytes = File.ReadAllBytes(pngPath);
            Assert.True(bytes.Length > 4096, "PNG suspiciously small: " + pngPath);
            byte[] pngMagic = { 137, 80, 78, 71, 13, 10, 26, 10 };
            for (int i = 0; i < pngMagic.Length; ++i)
                Assert.Equal(pngMagic[i], bytes[i]);

            string[] vendorNames = {
                "Unity", "Rhino", "Grasshopper", "Revit", "AutoCAD", "SolidWorks", "Blender",
                "Maya", "Houdini", "ZBrush", "MeshLab", "3ds Max", "Unreal", "Fusion 360",
                "CATIA", "Creo", "ParaView", "Ansys", "Abaqus", "Minecraft"
            };
            foreach (string file in sourceFiles) {
                string text = Regex.Replace(
                    File.ReadAllText(file),
                    @"http://www\.gradientspace\.com/tutorials/[^\s\)\]>""']+",
                    "",
                    RegexOptions.IgnoreCase);
                foreach (string vendor in vendorNames) {
                    Assert.DoesNotMatch(
                        new Regex(@"\b" + Regex.Escape(vendor) + @"\b", RegexOptions.IgnoreCase),
                        text);
                }
            }
        }

        internal static void VerifyMarkdownSnippetsAndLengths(string root, string mdPath, int expectedMinimumSnippets)
        {
            string[] lines = File.ReadAllLines(mdPath);
            int snippetCount = 0;
            bool inFence = false;
            string fenceChar = null;
            int fenceLen = 0;
            bool inParagraph = false;
            int paraLen = 0;

            for (int i = 0; i < lines.Length; ++i) {
                string raw = lines[i];
                string trimmed = raw.Trim();

                if (!inFence && (trimmed.StartsWith("```") || trimmed.StartsWith("~~~"))) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"Paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    inFence = true;
                    fenceChar = trimmed.StartsWith("`") ? "`" : "~";
                    fenceLen = 0;
                    while (fenceLen < trimmed.Length && trimmed[fenceLen] == fenceChar[0]) fenceLen++;
                    string lang = trimmed.Substring(fenceLen).Trim().ToLowerInvariant();
                    Assert.False(lang == "csharp" || lang == "cs" || lang == "c#",
                        $"Uncaptured C# fence outside <!-- snippet: ... --> block at line {i + 1}");
                    continue;
                }
                if (inFence) {
                    int closing = 0;
                    while (closing < trimmed.Length && trimmed[closing] == fenceChar[0]) closing++;
                    if (closing >= fenceLen && trimmed.Length == closing)
                        inFence = false;
                    continue;
                }

                Match marker = Regex.Match(trimmed, @"^<!--\s*snippet:\s*([^#\s]+)#([^\s]+)\s*-->$");
                if (marker.Success) {
                    string exampleFile = Path.Combine(root, "docs", "examples", marker.Groups[1].Value);
                    string snippetId = marker.Groups[2].Value;
                    string expected = ExtractSnippet(exampleFile, snippetId);

                    int j = i + 1;
                    while (j < lines.Length && string.IsNullOrWhiteSpace(lines[j])) j++;
                    Assert.True(j < lines.Length && lines[j].TrimStart().StartsWith("```csharp"),
                        $"Expected csharp fence after snippet {snippetId}");

                    var actualSb = new StringBuilder();
                    j++;
                    while (j < lines.Length && lines[j].Trim() != "```") {
                        actualSb.AppendLine(lines[j]);
                        j++;
                    }
                    Assert.True(j < lines.Length, $"Unclosed csharp fence for snippet {snippetId}");
                    int afterFence = j + 1;
                    while (afterFence < lines.Length && string.IsNullOrWhiteSpace(lines[afterFence])) afterFence++;
                    Assert.True(afterFence < lines.Length && Regex.IsMatch(lines[afterFence].Trim(), @"^<!--\s*/snippet\s*-->$"),
                        $"Missing <!-- /snippet --> after snippet {snippetId}");

                    string actual = actualSb.ToString().Replace("\r\n", "\n").TrimEnd();
                    Assert.Equal(expected, actual);
                    snippetCount++;
                    i = afterFence;
                    continue;
                }

                if (trimmed.StartsWith("|") && trimmed.Contains("|")) {
                    Assert.True(raw.Length <= 500, $"Table row > 500 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                if (string.IsNullOrWhiteSpace(trimmed) || trimmed.StartsWith("#") || trimmed == "---"
                    || trimmed.StartsWith("<!--") || trimmed.StartsWith("![")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"Paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    continue;
                }

                if (trimmed.StartsWith(">") || trimmed.StartsWith("- ") || trimmed.StartsWith("* ")
                    || Regex.IsMatch(trimmed, @"^\d+\.\s")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"Paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    Assert.True(raw.Length <= 700, $"List/blockquote item > 700 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                paraLen = inParagraph ? paraLen + 1 + trimmed.Length : trimmed.Length;
                inParagraph = true;
            }
            if (inParagraph)
                Assert.True(paraLen <= 700, $"Trailing paragraph > 700 chars: len={paraLen}");

            Assert.True(snippetCount >= expectedMinimumSnippets,
                $"Expected at least {expectedMinimumSnippets} synced snippets, found {snippetCount}");
        }

        static string ExtractSnippet(string csPath, string id)
        {
            string[] lines = File.ReadAllLines(csPath);
            string startTag = "// <snippet:" + id + ">";
            string endTag = "// </snippet:" + id + ">";
            int start = -1, end = -1;
            for (int i = 0; i < lines.Length; ++i) {
                string t = lines[i].Trim();
                if (t == startTag) start = i + 1;
                else if (start >= 0 && t == endTag) { end = i; break; }
            }
            Assert.True(start >= 0 && end > start, $"Snippet '{id}' not found in {csPath}");

            int minIndent = int.MaxValue;
            for (int i = start; i < end; ++i) {
                if (string.IsNullOrWhiteSpace(lines[i])) continue;
                int indent = 0;
                while (indent < lines[i].Length && lines[i][indent] == ' ') indent++;
                if (indent < minIndent) minIndent = indent;
            }
            if (minIndent == int.MaxValue) minIndent = 0;

            var sb = new StringBuilder();
            for (int i = start; i < end; ++i) {
                if (string.IsNullOrWhiteSpace(lines[i])) sb.AppendLine();
                else sb.AppendLine(lines[i].Substring(Math.Min(minIndent, lines[i].Length)));
            }
            return sb.ToString().Replace("\r\n", "\n").TrimEnd();
        }

        internal static string FindRepoRoot()
        {
            string dir = AppContext.BaseDirectory;
            while (dir != null) {
                if (File.Exists(Path.Combine(dir, "geometry3Sharp_netstandard.csproj")))
                    return dir;
                dir = Directory.GetParent(dir)?.FullName;
            }
            throw new DirectoryNotFoundException("Repository root not found.");
        }
    }
}
