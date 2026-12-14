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
    public sealed class SiteModelShowcaseTests
    {
        readonly ITestOutputHelper output;

        public SiteModelShowcaseTests(ITestOutputHelper output)
        {
            this.output = output;
        }

        sealed class FullSiteRun
        {
            public SiteModelShowcaseExample.TerrainAndGradingResult Grading;
            public SiteModelShowcaseExample.BuildingsAndPrintModelResult Massing;
            public SiteModelShowcaseExample.SubsurfaceTetResult Tets;
        }

        static readonly Lazy<SiteModelShowcaseExample.TerrainAndGradingResult> GradingOnly =
            new Lazy<SiteModelShowcaseExample.TerrainAndGradingResult>(
                () => SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck());

        static readonly Lazy<FullSiteRun> DefaultRun = new Lazy<FullSiteRun>(() => {
            var grading = GradingOnly.Value;
            string dir = Path.Combine(Path.GetTempPath(), "g3-sitemodel-shared-" + Guid.NewGuid().ToString("N"));
            try {
                var massing = SiteModelShowcaseExample.BuildSiteMassingAndPrintablePlinth(grading, dir);
                var tets = SiteModelShowcaseExample.TetrahedralizeSubsurfaceGround(grading.DesignSolid);
                return new FullSiteRun { Grading = grading, Massing = massing, Tets = tets };
            } finally {
                if (Directory.Exists(dir)) {
                    try { Directory.Delete(dir, true); } catch { }
                }
            }
        });

        static void AssertCleanClosedSolid(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4);
            Assert.True(Invariance.AllFinite(mesh), "Non-finite vertex detected");
            Assert.True(mesh.IsClosed(), "Expected closed mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
        }

        [Fact]
        public void SiteModel_AllStagesProduceCleanSolidsAndExactVolumeAgreement()
        {
            FullSiteRun run = DefaultRun.Value;
            var g = run.Grading;
            var m = run.Massing;
            var t = run.Tets;

            Assert.False(g.LocalFrameFallback);
            Assert.True(g.UsedLocalOrigin != Vector2d.Zero);
            Assert.True(Invariance.AllFinite(g.UtmTerrainTin));
            Assert.True(Invariance.AllFinite(g.GradedDesignComposite));
            Assert.True(Invariance.AllFinite(g.PadTin));
            Assert.Equal(3, g.BreaklineSegments);
            AssertCleanClosedSolid(g.ExistingSolid);
            AssertCleanClosedSolid(g.DesignSolid);
            Assert.Equal(0, g.TerrainDiffBeforeOverlaps);
            Assert.Equal(0, g.TerrainDiffAfterOverlaps);
            Assert.Equal(0, g.PadDiffAfterOverlaps);
            Assert.True(g.SlopeDesignCutVolume > 10.0);
            Assert.True(g.SlopeDesignFillVolume > 10.0);
            Assert.True(Math.Abs(g.SlopeDiffCutVolume - g.SlopeDesignCutVolume) <= 1e-8 * g.SlopeDesignCutVolume,
                $"SlopeDiffCut={g.SlopeDiffCutVolume} vs SlopeDesignCut={g.SlopeDesignCutVolume}");
            Assert.True(Math.Abs(g.SlopeDiffFillVolume - g.SlopeDesignFillVolume) <= 1e-8 * g.SlopeDesignFillVolume,
                $"SlopeDiffFill={g.SlopeDiffFillVolume} vs SlopeDesignFill={g.SlopeDesignFillVolume}");
            Assert.True(g.CutVolumeRelativeDiff < 1e-4, $"CutRelDiff={g.CutVolumeRelativeDiff}");
            Assert.True(g.FillVolumeRelativeDiff < 1e-4, $"FillRelDiff={g.FillVolumeRelativeDiff}");

            AssertCleanClosedSolid(m.SiteWithBuildingsSolid);
            AssertCleanClosedSolid(m.PrintablePlinthFrame);
            AssertCleanClosedSolid(m.PrintableGyroidCore);
            AssertCleanClosedSolid(m.PrintableAssemblySolid);

            double gyroidVol = Invariance.Volume(m.PrintableGyroidCore);
            double siteScaledVol = Invariance.Volume(m.SiteWithBuildingsSolid) * Math.Pow(0.005, 3);
            double frameVol = Invariance.Volume(m.PrintablePlinthFrame);
            Assert.True(gyroidVol > 0.0, "Gyroid lattice volume must be positive");
            Assert.True(m.PrintableVolume > siteScaledVol + frameVol + 0.25 * gyroidVol - 1e-4,
                $"PrintableVolume={m.PrintableVolume} did not include Gyroid lattice contribution (gyroidVol={gyroidVol})");
            Assert.True(m.PrintableTriangles > m.PrintableGyroidCore.TriangleCount,
                $"PrintableTriangles={m.PrintableTriangles} should exceed Gyroid core alone ({m.PrintableGyroidCore.TriangleCount})");

            Assert.Equal(m.PrintableTriangles, m.Reloaded3mfTriangles);
            Assert.Equal(m.PrintableTriangles, m.ReloadedGlbTriangles);
            AssertCleanClosedSolid(m.Reloaded3mfMesh);
            Assert.True(Invariance.AllFinite(m.ReloadedGlbMesh));
            Assert.True(m.ReloadedGlbMesh.IsClosed());
            Assert.True(m.Reloaded3mfVolDiffPct < 1e-4, $"3mfVolDiff={m.Reloaded3mfVolDiffPct}");
            Assert.True(m.ReloadedGlbVolDiffPct < 1e-3, $"GlbVolDiff={m.ReloadedGlbVolDiffPct}");
            Assert.True(m.DirectUtmFloat32LossMeters > 0.1, $"UtmLoss={m.DirectUtmFloat32LossMeters}");
            Assert.True(m.LocalFrameFloat32LossMeters < 1e-5, $"LocalLoss={m.LocalFrameFloat32LossMeters}");

            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            Assert.True(t.TetCount > 100);
            Assert.Equal(0, t.InvertedTetCount);
            Assert.True(t.MinDihedralDeg > 5.0);
            Assert.Contains("$MeshFormat", t.Msh41Text);
            Assert.Contains("$Nodes", t.Msh41Text);
            Assert.Contains("$Elements", t.Msh41Text);

            output.WriteLine(
                $"SiteMetrics: TerrainTris={g.TerrainTriangles}; Breaklines={g.BreaklineSegments}; " +
                $"SlopeDesignCut={g.SlopeDesignCutVolume:F3}; SlopeDesignFill={g.SlopeDesignFillVolume:F3}; " +
                $"SlopeDiffCut={g.SlopeDiffCutVolume:F3}; SlopeDiffFill={g.SlopeDiffFillVolume:F3}; " +
                $"PadDiffCut={g.PadDiffCutVolume:F3}; PadDiffFill={g.PadDiffFillVolume:F3}; " +
                $"TerrainDiffCut={g.TerrainDiffCutVolume:F3}; ExactBoolCut={g.ExactBooleanCutVolume:F3}; CutRelDiff={g.CutVolumeRelativeDiff:E3}; " +
                $"TerrainDiffFill={g.TerrainDiffFillVolume:F3}; ExactBoolFill={g.ExactBooleanFillVolume:F3}; FillRelDiff={g.FillVolumeRelativeDiff:E3}; " +
                $"SiteBuildingsTris={m.SiteWithBuildingsSolid.TriangleCount}; PrintableTris={m.PrintableTriangles}; " +
                $"PrintableVol={m.PrintableVolume:F6}; GyroidTris={m.PrintableGyroidCore.TriangleCount}; GyroidVol={gyroidVol:F6}; " +
                $"3mfVolDiffPct={m.Reloaded3mfVolDiffPct:E3}; GlbVolDiffPct={m.ReloadedGlbVolDiffPct:E3}; " +
                $"UtmFloat32Loss={m.DirectUtmFloat32LossMeters:F4}; LocalFloat32Loss={m.LocalFrameFloat32LossMeters:E3}; " +
                $"TetVertices={t.VertexCount}; Tets={t.TetCount}; InvertedTets={t.InvertedTetCount}; MinDihDeg={t.MinDihedralDeg:F2}");
        }

        [Fact]
        public void SiteModel_GradingAndBuildings_AreDeterministicAcrossRepeatedRuns()
        {
            var g1 = GradingOnly.Value;
            var g2 = SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck();
            Assert.Equal("", Invariance.Difference(g1.ExistingSolid, g2.ExistingSolid));
            Assert.Equal("", Invariance.Difference(g1.DesignSolid, g2.DesignSolid));

            var b1 = BuildingCompoundRef.Value;
            var b2 = SiteModelShowcaseExample.BuildExtrudedBuildingsCompound();
            Assert.Equal("", Invariance.Difference(b1, b2));
        }

        // Repeats full TpmsLattice + 3MF/GLB round-trip assembly for bit-identity.
        [Fact]
        [Trait("Category", "Slow")]
        public void SiteModel_PrintableAssembly_IsDeterministicAcrossRepeatedRuns()
        {
            var d1 = DefaultRun.Value;
            string dir = Path.Combine(Path.GetTempPath(), "g3-sitemodel-det-" + Guid.NewGuid().ToString("N"));
            try {
                var m2 = SiteModelShowcaseExample.BuildSiteMassingAndPrintablePlinth(d1.Grading, dir);
                Assert.Equal("", Invariance.Difference(d1.Massing.SiteWithBuildingsSolid, m2.SiteWithBuildingsSolid));
                Assert.Equal("", Invariance.Difference(d1.Massing.PrintableAssemblySolid, m2.PrintableAssemblySolid));
            } finally {
                if (Directory.Exists(dir))
                    Directory.Delete(dir, true);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity2DNamesNonIdentity))]
        public void SiteModel_TerrainGradingAndVolumeCrossCheck_AreInvariantOverAll2D(string similarityName)
        {
            Similarity s = Similarity.ByName(similarityName);
            double angleRad = s.Angle2d;
            Vector3d origin = s.Apply(SiteModelShowcaseExample.DefaultUtmOrigin);

            var refRun = GradingOnly.Value;
            var testRun = SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck(origin, s.Scale, angleRad);

            AssertCleanClosedSolid(testRun.ExistingSolid);
            AssertCleanClosedSolid(testRun.DesignSolid);
            Assert.Equal(0, testRun.TerrainDiffBeforeOverlaps);
            Assert.Equal(0, testRun.TerrainDiffAfterOverlaps);
            Assert.Equal(0, testRun.PadDiffAfterOverlaps);
            Assert.True(Math.Abs(testRun.SlopeDiffCutVolume - testRun.SlopeDesignCutVolume) <= 1e-7 * testRun.SlopeDesignCutVolume);
            Assert.True(Math.Abs(testRun.SlopeDiffFillVolume - testRun.SlopeDesignFillVolume) <= 1e-7 * testRun.SlopeDesignFillVolume);
            Assert.True(testRun.CutVolumeRelativeDiff < 1e-4, $"{similarityName}: CutRelDiff={testRun.CutVolumeRelativeDiff}");
            Assert.True(testRun.FillVolumeRelativeDiff < 1e-4, $"{similarityName}: FillRelDiff={testRun.FillVolumeRelativeDiff}");

            double volScale = s.Scale * s.Scale * s.Scale;
            if (s.IsExact) {
                Assert.Equal(refRun.ExactBooleanCutVolume * volScale, testRun.ExactBooleanCutVolume, 9);
                Assert.Equal(refRun.ExactBooleanFillVolume * volScale, testRun.ExactBooleanFillVolume, 9);
                Assert.Equal(refRun.TerrainDiffCutVolume * volScale, testRun.TerrainDiffCutVolume, 9);
                Assert.Equal(refRun.TerrainDiffFillVolume * volScale, testRun.TerrainDiffFillVolume, 9);
            } else {
                double cutScaled = testRun.ExactBooleanCutVolume / volScale;
                double fillScaled = testRun.ExactBooleanFillVolume / volScale;
                Assert.True(Math.Abs(cutScaled - refRun.ExactBooleanCutVolume) <= 0.05 * refRun.ExactBooleanCutVolume);
                Assert.True(Math.Abs(fillScaled - refRun.ExactBooleanFillVolume) <= 0.05 * refRun.ExactBooleanFillVolume);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void SiteModel_BuildingMassingAndMiteredPlinth_AreInvariantOver3DSimilarities(string similarityName)
        {
            VerifyBuildingsAndPlinthInvariance(Similarity.ByName(similarityName));
        }

        // RotatedUtmMillimetre combines extreme scale (1e-3), 3D rotation, and UTM coordinates (~3-5 s).
        [Fact]
        [Trait("Category", "Slow")]
        public void SiteModel_BuildingMassingAndMiteredPlinth_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyBuildingsAndPlinthInvariance(Similarity.RotatedUtmMillimetre);
        }

        static void VerifyBuildingsAndPlinthInvariance(Similarity s)
        {
            DMesh3 refBuildings = BuildingCompoundRef.Value;
            DMesh3 refPlinth = PlinthShellRef.Value;

            DMesh3 tBuildings = Invariance.Transformed(refBuildings, s);
            DMesh3 tSiteBox = Invariance.Transformed(
                new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4)) }.Generate().MakeDMesh(), s);
            var unionOp = new ExactMeshBoolean(tSiteBox, tBuildings, ExactMeshBoolean.Operations.Union);
            Assert.True(unionOp.Compute() && unionOp.RoundingClean && unionOp.Result != null);
            DMesh3 refUnion = BuildingOnBoxRef.Value;
            DMesh3 backUnion = Invariance.MappedBack(unionOp.Result, s);

            var inset = new MeshMiteredOffset {
                Mesh = Invariance.Transformed(PlinthOuterRef.Value, s),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = s.ApplyLength(0.012),
                MiterLimit = 4.0
            };
            Assert.True(inset.Compute() && inset.RoundingClean && inset.Result != null);
            DMesh3 backInset = Invariance.MappedBack(inset.Result, s);

            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(refUnion, backUnion));
                Assert.Equal("", Invariance.GeometricDifference(refPlinth, backInset));
            } else {
                double tolUnion = s.DistanceResolution(24.0) + 1e-6;
                Assert.True(Invariance.VertexDistance(refUnion, backUnion) <= tolUnion);
                double refUnionVol = Invariance.Volume(refUnion);
                double unionVolErr = Math.Abs(Invariance.Volume(backUnion) - refUnionVol);
                Assert.True(unionVolErr <= 1e-5 * refUnionVol, $"UnionVolErr={unionVolErr}");

                double tolPlinth = s.DistanceResolution(0.4) + 1e-6;
                Assert.True(Invariance.VertexDistance(refPlinth, backInset) <= tolPlinth);
                double refPlinthVol = Invariance.Volume(refPlinth);
                double plinthVolErr = Math.Abs(Invariance.Volume(backInset) - refPlinthVol);
                Assert.True(plinthVolErr <= 1e-5 * refPlinthVol, $"PlinthVolErr={plinthVolErr}");
            }
        }

        static readonly Lazy<DMesh3> BuildingCompoundRef =
            new Lazy<DMesh3>(() => SiteModelShowcaseExample.BuildExtrudedBuildingsCompound());

        static readonly Lazy<DMesh3> BuildingOnBoxRef = new Lazy<DMesh3>(() => {
            var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4)) }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(box, BuildingCompoundRef.Value, ExactMeshBoolean.Operations.Union);
            Assert.True(op.Compute() && op.RoundingClean && op.Result != null);
            return op.Result;
        });

        static readonly Lazy<DMesh3> PlinthOuterRef = new Lazy<DMesh3>(() =>
            new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-0.2, -0.15, -0.05), new Vector3d(0.2, 0.15, 0.0)))
            }.Generate().MakeDMesh());

        static readonly Lazy<DMesh3> PlinthShellRef = new Lazy<DMesh3>(() => {
            var inset = new MeshMiteredOffset {
                Mesh = PlinthOuterRef.Value,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.012,
                MiterLimit = 4.0
            };
            Assert.True(inset.Compute() && inset.RoundingClean && inset.Result != null);
            return inset.Result;
        });

        [Fact]
        public void SiteModel_3DStages_AreInvariantUnderInputPermutation()
        {
            DMesh3 buildings = BuildingCompoundRef.Value;
            DMesh3 siteBox = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4)) }.Generate().MakeDMesh();
            var permOp = new ExactMeshBoolean(
                Invariance.Permuted(siteBox, 13),
                Invariance.Permuted(buildings, 29),
                ExactMeshBoolean.Operations.Union);
            Assert.True(permOp.Compute() && permOp.RoundingClean && permOp.Result != null);
            AssertCleanClosedSolid(permOp.Result);
            Assert.Equal(Invariance.Volume(BuildingOnBoxRef.Value), Invariance.Volume(permOp.Result), 10);
            Assert.True(Invariance.VertexDistance(BuildingOnBoxRef.Value, permOp.Result) <= 1e-10);

            var permPlinth = new MeshMiteredOffset {
                Mesh = Invariance.Permuted(PlinthOuterRef.Value, 53),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.012,
                MiterLimit = 4.0
            };
            Assert.True(permPlinth.Compute() && permPlinth.RoundingClean && permPlinth.Result != null);
            AssertCleanClosedSolid(permPlinth.Result);
            Assert.Equal(Invariance.Volume(PlinthShellRef.Value), Invariance.Volume(permPlinth.Result), 10);
            Assert.True(Invariance.VertexDistance(PlinthShellRef.Value, permPlinth.Result) <= 1e-10);
        }

        [Fact]
        public void SiteModel_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = FindRepoRoot();
            string guidePath = Path.Combine(root, "docs", "guides", "showcases", "site-model.md");
            string indexPath = Path.Combine(root, "docs", "guides", "showcases", "README.md");
            string designPath = Path.Combine(root, "docs", "design", "SHOWCASE_SITE_MODEL.md");
            string csPath = Path.Combine(root, "docs", "examples", "SiteModelShowcaseExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "SiteModelScene.cs");

            Assert.True(File.Exists(guidePath), "Missing showcase guide: " + guidePath);
            Assert.True(File.Exists(indexPath), "Missing showcases index: " + indexPath);
            Assert.True(File.Exists(designPath), "Missing showcase design note: " + designPath);
            Assert.True(File.Exists(csPath));
            Assert.True(File.Exists(scenePath));

            VerifyMarkdownSnippetsAndLengths(root, guidePath, expectedMinimumSnippets: 4);
            VerifyMarkdownSnippetsAndLengths(root, indexPath, expectedMinimumSnippets: 0);
            VerifyMarkdownSnippetsAndLengths(root, designPath, expectedMinimumSnippets: 0);

            string[] assets = {
                Path.Combine(root, "docs", "guides", "showcases", "assets", "site-model-grading-and-buildings.png"),
                Path.Combine(root, "docs", "guides", "showcases", "assets", "site-model-plinth-and-tets.png")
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
            foreach (string file in new[] { guidePath, indexPath, designPath, csPath, scenePath }) {
                string text = File.ReadAllText(file);
                foreach (string vendor in vendorNames) {
                    Assert.DoesNotMatch(
                        new Regex(@"\b" + Regex.Escape(vendor) + @"\b", RegexOptions.IgnoreCase),
                        text);
                }
            }
        }

        public static IEnumerable<object[]> Similarity2DNamesNonIdentity()
        {
            foreach (Similarity s in Similarity.All2D())
                if (s != Similarity.Identity)
                    yield return new object[] { s.Name };
        }
        public static IEnumerable<object[]> Similarity3DNamesExceptExtreme() => Similarity.NamesExceptExtremeFrame();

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
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    inFence = true;
                    fenceChar = trimmed.StartsWith("`") ? "`" : "~";
                    fenceLen = 0;
                    while (fenceLen < trimmed.Length && trimmed[fenceLen] == fenceChar[0]) fenceLen++;
                    string lang = trimmed.Substring(fenceLen).Trim().ToLowerInvariant();
                    Assert.False(lang == "csharp" || lang == "cs" || lang == "c#",
                        $"Uncaptured C# fence outside <!-- snippet: ... --> block in {Path.GetFileName(mdPath)} line {i + 1}");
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
                    Assert.True(raw.Length <= 500, $"{Path.GetFileName(mdPath)} table row > 500 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                if (string.IsNullOrWhiteSpace(trimmed) || trimmed.StartsWith("#") || trimmed == "---"
                    || trimmed.StartsWith("<!--") || trimmed.StartsWith("![")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    continue;
                }

                if (trimmed.StartsWith(">") || trimmed.StartsWith("- ") || trimmed.StartsWith("* ")
                    || Regex.IsMatch(trimmed, @"^\d+\.\s")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    Assert.True(raw.Length <= 700, $"{Path.GetFileName(mdPath)} list/blockquote > 700 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                paraLen = inParagraph ? paraLen + 1 + trimmed.Length : trimmed.Length;
                inParagraph = true;
            }
            if (inParagraph)
                Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} trailing paragraph > 700 chars: len={paraLen}");

            Assert.True(snippetCount >= expectedMinimumSnippets,
                $"Expected at least {expectedMinimumSnippets} synced snippets in {Path.GetFileName(mdPath)}, found {snippetCount}");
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
