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
    public sealed class Tutorial04Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial04Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        static readonly Lazy<Tutorial04BooleansAndOffsetsExample.BooleanComparisonResult> BoolRun =
            new Lazy<Tutorial04BooleansAndOffsetsExample.BooleanComparisonResult>(
                () => Tutorial04BooleansAndOffsetsExample.CompareVoxelVsExactBoolean(0.08));

        static readonly Lazy<Tutorial04BooleansAndOffsetsExample.PipelineDiagnosticResult> DiagRun =
            new Lazy<Tutorial04BooleansAndOffsetsExample.PipelineDiagnosticResult>(
                () => Tutorial04BooleansAndOffsetsExample.RunPipelineDiagnoseAndRepair());

        static readonly Lazy<Tutorial04BooleansAndOffsetsExample.ContouringAndOffsetResult> ContourRun =
            new Lazy<Tutorial04BooleansAndOffsetsExample.ContouringAndOffsetResult>(
                () => Tutorial04BooleansAndOffsetsExample.CompareContouringAndOffsets(0.12, 0.14, 0.08));

        static void AssertCleanClosedSolid(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4);
            Assert.True(Invariance.AllFinite(mesh), "Non-finite vertices detected");
            Assert.True(mesh.IsClosed(), "Expected closed mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
        }

        [Fact]
        public void Tutorial04_Section1_ExactChainBeatsVoxelBooleanOnFidelityAndCost()
        {
            var r = BoolRun.Value;
            AssertCleanClosedSolid(r.ExactBooleanMesh);
            Assert.True(r.ExactRoundingClean);
            Assert.Equal("", r.ExactCleanReason);
            Assert.Equal(120, r.ExactTriangles);
            Assert.InRange(r.ExactExpectedVolume, 1.505766, 1.505768);
            Assert.InRange(r.ExactVolume, 1.505766, 1.505768);
            Assert.InRange(r.ExactVolumeErrorPct, 0.0, 2e-14);
            Assert.True(r.VoxelBooleanMesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.VoxelBooleanMesh));
            Assert.Equal(3292, r.VoxelTriangles);
            Assert.InRange(r.VoxelVolume, 1.477732, 1.477734);
            Assert.InRange(r.VoxelVolumeErrorPct, 1.8615, 1.8625);
            Assert.Equal("degenerate triangles", r.VoxelCleanReason);
            Assert.InRange(r.VoxelHausdorffToExact, 0.092580, 0.092582);
            Assert.InRange((double)r.VoxelTriangles / r.ExactTriangles, 27.35, 27.45);

            output.WriteLine(
                $"Section1: ExpectedVol={r.ExactExpectedVolume:F6}; VoxelTris={r.VoxelTriangles}; " +
                $"VoxelVol={r.VoxelVolume:F6}; VoxelVolErrPct={r.VoxelVolumeErrorPct:F3}; " +
                $"VoxelHausdorff={r.VoxelHausdorffToExact:F6}; VoxelClean='{r.VoxelCleanReason}'; " +
                $"ExactTris={r.ExactTriangles}; ExactVol={r.ExactVolume:F6}; " +
                $"ExactVolErrPct={r.ExactVolumeErrorPct:E3}; ExactClean='{r.ExactCleanReason}'");
        }

        [Fact]
        public void Tutorial04_Section2_PipelineDiagnoseAndRepairConvertsBrokenSoups()
        {
            var r = DiagRun.Value;
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, r.RefuseStatus);
            Assert.False(r.DiagnosedInput0Closed);
            Assert.Equal(3, r.DiagnosedInput0BoundaryEdges);
            Assert.True(r.DiagnosedInput1InsideOut);
            Assert.Equal(3, r.RemediationCount);
            Assert.Equal("set_input_repair_auto", r.FirstRemediationAction);

            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.RepairedStatus);
            Assert.Equal(SolidBooleanResultKind.Solid, r.RepairedKind);
            Assert.True(r.RepairedClean);
            Assert.Equal("", r.RepairedNotCleanReason);
            Assert.Equal(1, r.RepairedCount);
            AssertCleanClosedSolid(r.RepairedMesh);
            Assert.Equal(60, r.RepairedTriangles);
            Assert.Equal(1.72, r.RepairedVolume, 6);

            output.WriteLine(
                $"Section2: RefuseStatus={r.RefuseStatus}; Input0BoundaryEdges={r.DiagnosedInput0BoundaryEdges}; " +
                $"Input1InsideOut={r.DiagnosedInput1InsideOut}; Remediations={r.RemediationCount}; " +
                $"FirstAction={r.FirstRemediationAction}; RepairedStatus={r.RepairedStatus}; " +
                $"RepairedKind={r.RepairedKind}; RepairedCount={r.RepairedCount}; " +
                $"RepairedTris={r.RepairedTriangles}; RepairedVol={r.RepairedVolume:F6}");
        }

        [Fact]
        public void Tutorial04_Section3_DualContouringMeshOffsetAndMiteredContract()
        {
            var r = ContourRun.Value;

            AssertCleanClosedSolid(r.DualContourExactMesh);
            Assert.True(r.DualContourExactSelfIntFree);
            Assert.Equal(32, r.DualContourExactTriangles);
            Assert.Equal(732, r.DualContourFastTriangles);
            Assert.InRange((double)r.DualContourFastTriangles / r.DualContourExactTriangles, 22.85, 22.95);
            Assert.True(r.AnalyticCornerErrorExact <= 2e-16, $"ExactCornerErr={r.AnalyticCornerErrorExact}");
            Assert.InRange(r.AnalyticCornerErrorFast, 0.018866, 0.018868);
            Assert.InRange(r.DualContourExactHausdorff, 0.002149, 0.002151);
            Assert.InRange(r.DualContourFastHausdorff, 0.046733, 0.046735);
            Assert.InRange(r.DualContourFastHausdorff / r.DualContourExactHausdorff, 21.7, 21.8);

            Assert.Equal(2.88, r.InputVolume, 6);
            Assert.Equal(5884, r.ClassicOffsetTriangles);
            Assert.InRange(r.ClassicOffsetVolume, 4.817164, 4.817166);
            Assert.Equal("degenerate triangles", r.ClassicOffsetCleanReason);

            Assert.Equal(gs.MeshOffset.Status.Success, r.CertifiedStatus);
            Assert.True(r.CertifiedBandValid);
            Assert.True(r.CertifiedSelfIntFree);
            Assert.Equal(22184, r.CertifiedOffsetTriangles);
            Assert.InRange(r.CertifiedOffsetVolume, 4.877975, 4.877977);
            Assert.InRange(r.CertifiedUsedCellSize, 0.04195, 0.04205);
            Assert.InRange(r.CertifiedBandDeviation, 0.020941, 0.020943);
            Assert.True(r.CertifiedBandDeviation <= 0.5 * r.CertifiedUsedCellSize + 1e-9);
            AssertCleanClosedSolid(r.CertifiedOffsetMesh);

            Assert.Equal(gs.MeshMiteredOffset.OffsetStatus.Success, r.MiteredOutwardStatus);
            Assert.True(r.MiteredOutwardRoundingClean);
            AssertCleanClosedSolid(r.MiteredOutwardMesh);
            Assert.Equal(20, r.MiteredOutwardTriangles);
            Assert.InRange(r.MiteredOutwardVolume, 4.952063, 4.952065);
            Assert.InRange((double)r.ClassicOffsetTriangles / r.MiteredOutwardTriangles, 294.1, 294.3);

            Assert.Equal(gs.MeshMiteredOffset.OffsetStatus.Success, r.MiteredInwardStatus);
            Assert.True(r.MiteredInwardRoundingClean);
            AssertCleanClosedSolid(r.MiteredInwardMesh);
            Assert.Equal(20, r.MiteredInwardTriangles);
            Assert.InRange(r.MiteredInwardVolume, 1.430015, 1.430017);
            Assert.True(r.MiteredInwardVolume < r.InputVolume && r.InputVolume < r.CertifiedOffsetVolume
                && r.CertifiedOffsetVolume < r.MiteredOutwardVolume);

            output.WriteLine(
                $"Section3: InputVol={r.InputVolume:F6}; DCExactTris={r.DualContourExactTriangles}; DCFastTris={r.DualContourFastTriangles}; " +
                $"DCExactCornerErr={r.AnalyticCornerErrorExact:E3}; DCFastCornerErr={r.AnalyticCornerErrorFast:F6}; " +
                $"DCExactH={r.DualContourExactHausdorff:F6}; DCFastH={r.DualContourFastHausdorff:F6}; " +
                $"ClassicTris={r.ClassicOffsetTriangles}; ClassicVol={r.ClassicOffsetVolume:F6}; ClassicClean='{r.ClassicOffsetCleanReason}'; " +
                $"CertTris={r.CertifiedOffsetTriangles}; CertVol={r.CertifiedOffsetVolume:F6}; CertBandDev={r.CertifiedBandDeviation:F6}; CertCell={r.CertifiedUsedCellSize:F4}; " +
                $"MiterOutTris={r.MiteredOutwardTriangles}; MiterOutVol={r.MiteredOutwardVolume:F6}; " +
                $"MiterInTris={r.MiteredInwardTriangles}; MiterInVol={r.MiteredInwardVolume:F6}");
        }

        [Fact]
        public void Tutorial04_IsDeterministicAcrossRepeatedRuns()
        {
            var b1 = BoolRun.Value;
            var b2 = Tutorial04BooleansAndOffsetsExample.CompareVoxelVsExactBoolean(0.08);
            Assert.Equal("", Invariance.Difference(b1.VoxelBooleanMesh, b2.VoxelBooleanMesh));
            Assert.Equal("", Invariance.Difference(b1.ExactBooleanMesh, b2.ExactBooleanMesh));

            var d1 = DiagRun.Value;
            var d2 = Tutorial04BooleansAndOffsetsExample.RunPipelineDiagnoseAndRepair();
            Assert.Equal("", Invariance.Difference(d1.RepairedMesh, d2.RepairedMesh));

            var c1 = ContourRun.Value;
            var c2 = Tutorial04BooleansAndOffsetsExample.CompareContouringAndOffsets(0.12, 0.14, 0.08);
            Assert.Equal("", Invariance.Difference(c1.DualContourExactMesh, c2.DualContourExactMesh));
            Assert.Equal("", Invariance.Difference(c1.ClassicSdfOffsetMesh, c2.ClassicSdfOffsetMesh));
            Assert.Equal("", Invariance.Difference(c1.CertifiedOffsetMesh, c2.CertifiedOffsetMesh));
            Assert.Equal("", Invariance.Difference(c1.MiteredOutwardMesh, c2.MiteredOutwardMesh));
            Assert.Equal("", Invariance.Difference(c1.MiteredInwardMesh, c2.MiteredInwardMesh));
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Tutorial04_ExactChainAndMiteredOffset_AreInvariantOverAllSimilarities(string similarityName)
        {
            VerifyExactChainAndMiteredInvariance(Similarity.ByName(similarityName));
        }

        // RotatedUtmMillimetre combines extreme scale (1e-3), general rotation, and UTM coordinates (~5 s).
        [Fact]
        [Trait("Category", "Slow")]
        public void Tutorial04_ExactChainAndMiteredOffset_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyExactChainAndMiteredInvariance(Similarity.RotatedUtmMillimetre);
        }

        static readonly Lazy<DMesh3> RefExactRun = new Lazy<DMesh3>(() => {
            DMesh3 step;
            DMesh3 bore;
            DMesh3 block = Tutorial04BooleansAndOffsetsExample.BuildSlottedBlock(out step, out bore);
            var op = ExactMesh.FromDMesh(block)
                .Difference(ExactMesh.FromDMesh(step))
                .Difference(ExactMesh.FromDMesh(bore))
                .ToBoolean();
            Assert.True(op.Compute() && op.RoundingClean && op.Result != null);
            return op.Result;
        });

        static readonly Lazy<DMesh3> RefMiterRun = new Lazy<DMesh3>(() => {
            DMesh3 lBlock = Tutorial04BooleansAndOffsetsExample.BuildCreasedLBlock();
            var miter = new MeshMiteredOffset {
                Mesh = lBlock,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            Assert.True(miter.Compute() && miter.RoundingClean && miter.Result != null);
            return miter.Result;
        });

        static void VerifyExactChainAndMiteredInvariance(Similarity s)
        {
            DMesh3 step;
            DMesh3 bore;
            DMesh3 block = Tutorial04BooleansAndOffsetsExample.BuildSlottedBlock(out step, out bore);
            DMesh3 tBlock = Invariance.Transformed(block, s);
            DMesh3 tStep = Invariance.Transformed(step, s);
            DMesh3 tBore = Invariance.Transformed(bore, s);

            var exactOp = ExactMesh.FromDMesh(tBlock)
                .Difference(ExactMesh.FromDMesh(tStep))
                .Difference(ExactMesh.FromDMesh(tBore))
                .ToBoolean();
            Assert.True(exactOp.Compute() && exactOp.RoundingClean && exactOp.Result != null);
            DMesh3 mappedExact = Invariance.MappedBack(exactOp.Result, s);

            DMesh3 lBlock = Invariance.Transformed(Tutorial04BooleansAndOffsetsExample.BuildCreasedLBlock(), s);
            var miter = new MeshMiteredOffset {
                Mesh = lBlock,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = s.ApplyLength(0.12),
                MiterLimit = 4.0
            };
            Assert.True(miter.Compute() && miter.RoundingClean && miter.Result != null);
            DMesh3 mappedMiter = Invariance.MappedBack(miter.Result, s);

            DMesh3 refExact = RefExactRun.Value;
            DMesh3 refMiter = RefMiterRun.Value;

            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(refExact, mappedExact));
                Assert.Equal("", Invariance.GeometricDifference(refMiter, mappedMiter));
            } else {
                double exactTol = s.DistanceResolution(2.5) + 1e-6;
                Assert.True(Invariance.VertexDistance(refExact, mappedExact) <= exactTol);
                Assert.Equal(Invariance.Volume(refExact), Invariance.Volume(mappedExact), 5);

                double miterTol = s.DistanceResolution(3.0) + 1e-6;
                Assert.True(Invariance.VertexDistance(refMiter, mappedMiter) <= miterTol);
                Assert.Equal(Invariance.Volume(refMiter), Invariance.Volume(mappedMiter), 4);
            }
        }

        static readonly Lazy<DMesh3> RefMeshOffsetRun = new Lazy<DMesh3>(() => {
            DMesh3 lBlock = Tutorial04BooleansAndOffsetsExample.BuildCreasedLBlock();
            var off = new gs.MeshOffset(lBlock, 0.12) { RelativeCellSize = 0.4 };
            Assert.True(off.Compute() && off.BandCertified && off.SelfIntersectionFree);
            return off.Result;
        });

        [Theory]
        [InlineData("scale 2^-10")]
        [InlineData("scale 2^10")]
        public void Tutorial04_MeshOffset_IsBitIdenticalUnderPow2Scaling(string similarityName)
        {
            Similarity s = Similarity.ByName(similarityName);
            DMesh3 lBlock = Tutorial04BooleansAndOffsetsExample.BuildCreasedLBlock();
            DMesh3 refOff = RefMeshOffsetRun.Value;

            var off = new gs.MeshOffset(Invariance.Transformed(lBlock, s), s.ApplyLength(0.12)) {
                RelativeCellSize = 0.4
            };
            Assert.True(off.Compute() && off.BandCertified && off.SelfIntersectionFree);
            DMesh3 back = Invariance.MappedBack(off.Result, s);
            Assert.Equal("", Invariance.GeometricDifference(refOff, back));
        }

        [Fact]
        public void Tutorial04_ExactChainAndMiteredOffset_AreInvariantUnderInputPermutation()
        {
            DMesh3 step;
            DMesh3 bore;
            DMesh3 block = Tutorial04BooleansAndOffsetsExample.BuildSlottedBlock(out step, out bore);
            DMesh3 pBlock = Invariance.Permuted(block, 17);
            DMesh3 pStep = Invariance.Permuted(step, 31);
            DMesh3 pBore = Invariance.Permuted(bore, 47);

            var exactOp = ExactMesh.FromDMesh(pBlock)
                .Difference(ExactMesh.FromDMesh(pStep))
                .Difference(ExactMesh.FromDMesh(pBore))
                .ToBoolean();
            Assert.True(exactOp.Compute() && exactOp.RoundingClean && exactOp.Result != null);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(exactOp.Result));
            DMesh3 refExact = RefExactRun.Value;
            Assert.Equal(Invariance.Volume(refExact), Invariance.Volume(exactOp.Result), 10);
            Assert.True(Invariance.VertexDistance(refExact, exactOp.Result) <= 1e-10);

            DMesh3 pLBlock = Invariance.Permuted(Tutorial04BooleansAndOffsetsExample.BuildCreasedLBlock(), 61);
            var miter = new MeshMiteredOffset {
                Mesh = pLBlock,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            Assert.True(miter.Compute() && miter.RoundingClean && miter.Result != null);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(miter.Result));
            DMesh3 refMiter = RefMiterRun.Value;
            Assert.Equal(Invariance.Volume(refMiter), Invariance.Volume(miter.Result), 10);
            Assert.True(Invariance.VertexDistance(refMiter, miter.Result) <= 1e-10);
        }

        [Fact]
        public void Tutorial04_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = FindRepoRoot();
            string mdPath = Path.Combine(root, "docs", "guides", "tutorials", "04-booleans-and-offsets.md");
            string csPath = Path.Combine(root, "docs", "examples", "Tutorial04BooleansAndOffsetsExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "Tutorial04Scene.cs");

            Assert.True(File.Exists(mdPath), "Missing tutorial markdown: " + mdPath);
            Assert.True(File.Exists(csPath));
            Assert.True(File.Exists(scenePath));

            VerifyMarkdownSnippetsAndLengths(root, mdPath, expectedMinimumSnippets: 5);

            string[] assets = {
                Path.Combine(root, "docs", "guides", "tutorials", "assets", "t04-boolean-sdf-vs-exact.png"),
                Path.Combine(root, "docs", "guides", "tutorials", "assets", "t04-offset-mc-vs-mitered.png")
            };
            byte[] pngMagic = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };
            foreach (string png in assets) {
                Assert.True(File.Exists(png), "Missing rendered PNG asset: " + png);
                byte[] bytes = File.ReadAllBytes(png);
                Assert.True(bytes.Length > 4096, "PNG suspiciously small: " + png);
                for (int i = 0; i < pngMagic.Length; ++i)
                    Assert.Equal(pngMagic[i], bytes[i]);
            }

            string[] vendorNames = {
                "Unity", "Rhino", "Grasshopper", "Revit", "AutoCAD", "SolidWorks", "Blender",
                "Maya", "Houdini", "ZBrush", "MeshLab", "3ds Max", "Unreal", "Fusion 360",
                "CATIA", "Creo", "ParaView", "Ansys", "Abaqus"
            };
            foreach (string file in new[] { mdPath, csPath, scenePath }) {
                string text = File.ReadAllText(file);
                foreach (string vendor in vendorNames) {
                    Assert.DoesNotMatch(
                        new Regex(@"\b" + Regex.Escape(vendor) + @"\b", RegexOptions.IgnoreCase),
                        text);
                }
            }
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.NamesExceptExtremeFrame();

        static void VerifyMarkdownSnippetsAndLengths(string root, string mdPath, int expectedMinimumSnippets)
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

        static string FindRepoRoot()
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
