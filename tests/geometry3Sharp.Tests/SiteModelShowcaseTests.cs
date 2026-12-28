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
    public sealed class SiteModelFixture
    {
        public SiteModelShowcaseExample.TerrainAndGradingResult Grading { get; }
        public SiteModelShowcaseExample.BuildingsAndPrintModelResult Massing { get; }
        public SiteModelShowcaseExample.SubsurfaceTetResult Tets { get; }
        public DMesh3 BuildingCompound { get; }
        public DMesh3 BuildingOnBox { get; }
        public DMesh3 PlinthOuter { get; }
        public DMesh3 PlinthShell { get; }
        public DMesh3 PlinthFrame { get; }
        public DMesh3 WingFlat { get; }
        public DMesh3 WingExtruded { get; }
        public DMesh3 TpmsSmallRef { get; }
        public double TpmsSmallVolume { get; }
        public DMesh3 ClippedExistingRef { get; }
        public double TetTotalVolume { get; }

        public SiteModelFixture()
        {
            Grading = SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck();
            string dir = Path.Combine(Path.GetTempPath(), "g3-sitemodel-shared-" + Guid.NewGuid().ToString("N"));
            try {
                Massing = SiteModelShowcaseExample.BuildSiteMassingAndPrintablePlinth(Grading, dir);
                Tets = SiteModelShowcaseExample.TetrahedralizeSubsurfaceGround(Grading.DesignSolid);
                TetTotalVolume = ComputeTetMeshVolume(Tets.TetMesh);

                BuildingCompound = SiteModelShowcaseExample.BuildExtrudedBuildingsCompound();
                var siteBox = new TrivialBox3Generator {
                    Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4))
                }.Generate().MakeDMesh();
                var unionOp = new ExactMeshBoolean(siteBox, BuildingCompound, ExactMeshBoolean.Operations.Union);
                if (!unionOp.Compute() || !unionOp.RoundingClean || unionOp.Result == null)
                    throw new InvalidOperationException("Fixture building union failed.");
                BuildingOnBox = unionOp.Result;

                PlinthOuter = new TrivialBox3Generator {
                    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-0.2, -0.15, -0.05), new Vector3d(0.2, 0.15, 0.0)))
                }.Generate().MakeDMesh();
                var inset = new MeshMiteredOffset {
                    Mesh = PlinthOuter,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.012,
                    MiterLimit = 4.0
                };
                if (!inset.Compute() || !inset.RoundingClean || inset.Result == null)
                    throw new InvalidOperationException("Fixture plinth inset failed.");
                PlinthShell = inset.Result;
                PlinthFrame = ExactMesh.FromDMesh(PlinthOuter).Difference(ExactMesh.FromDMesh(PlinthShell)).Round();

                var wingInput = new ConstrainedMesh2Input {
                    Points = {
                        new Vector2d(-6.5, -4.5), new Vector2d(5.5, -4.5), new Vector2d(5.5, 0.0),
                        new Vector2d(-0.5, 0.0),  new Vector2d(-0.5, 5.0), new Vector2d(-6.5, 5.0)
                    }
                };
                wingInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }));
                var wing2 = new ConstrainedDelaunayMesh2().Compute(wingInput);
                WingFlat = wing2.Mesh.ToDMesh3(labelsAsGroups: false);
                MeshEditor.RemoveUnusedVertices(WingFlat);
                WingExtruded = new DMesh3(WingFlat);
                var ext = new MeshExtrudeMesh(WingExtruded) {
                    ExtrudedPositionF = (p, normal, id) => p + new Vector3d(0.0, 0.0, 7.75)
                };
                if (!ext.Extrude())
                    throw new InvalidOperationException("Fixture wing extrude failed.");

                var tpms = new TpmsLattice {
                    Type = TpmsType.Gyroid,
                    Style = TpmsStyle.Sheet,
                    CellSize = 0.080,
                    Divisions = 8,
                    VolumeFraction = 0.42,
                    Box = new AxisAlignedBox3d(new Vector3d(-0.1, -0.08, -0.025), new Vector3d(0.1, 0.08, 0.025)),
                    VerifySelfIntersections = true
                };
                tpms.Compute();
                if (tpms.Status != TpmsStatus.Ok)
                    throw new InvalidOperationException("Fixture TPMS failed.");
                TpmsSmallRef = tpms.Mesh;
                TpmsSmallVolume = Invariance.Volume(TpmsSmallRef);

                var clipBox = new TrivialBox3Generator {
                    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-12, -10, -20), new Vector3d(12, 10, 20)))
                }.Generate().MakeDMesh();
                ClippedExistingRef = ExactMesh.FromDMesh(Grading.ExistingSolid)
                    .Intersection(ExactMesh.FromDMesh(clipBox))
                    .Round();
            } finally {
                if (Directory.Exists(dir)) {
                    try { Directory.Delete(dir, true); } catch { }
                }
            }
        }

        public static double ComputeTetMeshVolume(TetMesh3 tm)
        {
            double vol = 0.0;
            foreach (Index4i tv in tm.Tets) {
                Vector3d a = tm.Vertices[tv.a], b = tm.Vertices[tv.b];
                Vector3d c = tm.Vertices[tv.c], d = tm.Vertices[tv.d];
                vol += Math.Abs((b - a).Dot((c - a).Cross(d - a))) / 6.0;
            }
            return vol;
        }
    }

    public sealed class SiteModelShowcaseTests : IClassFixture<SiteModelFixture>
    {
        readonly ITestOutputHelper output;
        readonly SiteModelFixture fixture;

        public SiteModelShowcaseTests(SiteModelFixture fixture, ITestOutputHelper output)
        {
            this.fixture = fixture;
            this.output = output;
        }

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
            var g = fixture.Grading;
            var m = fixture.Massing;
            var t = fixture.Tets;

            Assert.False(g.LocalFrameFallback);
            Assert.True(g.UsedLocalOrigin != Vector2d.Zero);
            Assert.True(Invariance.AllFinite(g.UtmTerrainTin));
            Assert.True(Invariance.AllFinite(g.GradedDesignComposite));
            Assert.True(Invariance.AllFinite(g.PadTin));
            Assert.Equal(224, g.TerrainTriangles);
            Assert.Equal(3, g.BreaklineSegments);
            AssertCleanClosedSolid(g.ExistingSolid);
            AssertCleanClosedSolid(g.DesignSolid);
            Assert.Equal(0, g.TerrainDiffBeforeOverlaps);
            Assert.Equal(0, g.TerrainDiffAfterOverlaps);
            Assert.Equal(0, g.PadDiffAfterOverlaps);
            Assert.InRange(g.SlopeDesignCutVolume, 22.3375, 22.3385);
            Assert.InRange(g.SlopeDesignFillVolume, 59.9615, 59.9625);
            Assert.InRange(g.SlopeDiffCutVolume, 22.3375, 22.3385);
            Assert.InRange(g.SlopeDiffFillVolume, 59.9615, 59.9625);
            Assert.InRange(g.PadDiffCutVolume, 83.3445, 83.3455);
            Assert.InRange(g.PadDiffFillVolume, 182.5945, 182.5955);
            Assert.InRange(g.TerrainDiffCutVolume, 105.6835, 105.6845);
            Assert.InRange(g.TerrainDiffFillVolume, 242.5565, 242.5575);
            Assert.InRange(g.ExactBooleanCutVolume, 105.6805, 105.6815);
            Assert.InRange(g.ExactBooleanFillVolume, 242.5465, 242.5475);
            Assert.True(Math.Abs(g.SlopeDiffCutVolume - g.SlopeDesignCutVolume) <= 1e-8 * g.SlopeDesignCutVolume,
                $"SlopeDiffCut={g.SlopeDiffCutVolume} vs SlopeDesignCut={g.SlopeDesignCutVolume}");
            Assert.True(Math.Abs(g.SlopeDiffFillVolume - g.SlopeDesignFillVolume) <= 1e-8 * g.SlopeDesignFillVolume,
                $"SlopeDiffFill={g.SlopeDiffFillVolume} vs SlopeDesignFill={g.SlopeDesignFillVolume}");
            Assert.True(g.CutVolumeRelativeDiff < 1e-4, $"CutRelDiff={g.CutVolumeRelativeDiff}");
            Assert.True(g.FillVolumeRelativeDiff < 1e-4, $"FillRelDiff={g.FillVolumeRelativeDiff}");
            Assert.InRange(g.CutVolumeRelativeDiff, 2.55e-5, 2.63e-5);
            Assert.InRange(g.FillVolumeRelativeDiff, 3.95e-5, 4.03e-5);

            Assert.Equal("", m.SiteCleanReason);
            Assert.Equal("", m.PrintableAssemblyCleanReason);
            AssertCleanClosedSolid(m.SiteWithBuildingsSolid);
            AssertCleanClosedSolid(m.PrintablePlinthFrame);
            AssertCleanClosedSolid(m.PrintableGyroidCore);
            AssertCleanClosedSolid(m.PrintableAssemblySolid);
            Assert.Equal(1084, m.SiteWithBuildingsSolid.TriangleCount);
            // Updated for #4513: Divisions = 8, VF = 0.42 (wall ~1.09 cubes) now auto-routes to TwoLevelMarchingTetrahedra.
            Assert.Equal(29536, m.PrintableTriangles);
            Assert.Equal(38940, m.PrintableGyroidCore.TriangleCount);

            double gyroidVol = Invariance.Volume(m.PrintableGyroidCore);
            double siteScaledVol = Invariance.Volume(m.SiteWithBuildingsSolid) * Math.Pow(0.005, 3);
            double frameVol = Invariance.Volume(m.PrintablePlinthFrame);
            Assert.InRange(gyroidVol, 0.0019715, 0.0019725);
            Assert.InRange(m.PrintableVolume, 0.0131135, 0.0131150);
            Assert.True(m.PrintableVolume > siteScaledVol + frameVol + 0.25 * gyroidVol - 1e-4,
                $"PrintableVolume={m.PrintableVolume} did not include Gyroid lattice contribution (gyroidVol={gyroidVol})");
            Assert.True(m.PrintableTriangles > m.SiteWithBuildingsSolid.TriangleCount,
                $"PrintableTriangles={m.PrintableTriangles} should exceed site + buildings alone ({m.SiteWithBuildingsSolid.TriangleCount})");

            Assert.Equal(29536, m.Reloaded3mfTriangles);
            Assert.Equal(29536, m.ReloadedGlbTriangles);
            AssertCleanClosedSolid(m.Reloaded3mfMesh);
            Assert.True(Invariance.AllFinite(m.ReloadedGlbMesh));
            Assert.True(m.ReloadedGlbMesh.IsClosed());
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(m.ReloadedGlbMesh));
            Assert.True(m.Reloaded3mfVolDiffPct <= 1e-9, $"3mfVolDiff={m.Reloaded3mfVolDiffPct}");
            Assert.InRange(m.ReloadedGlbVolDiffPct, 3.50e-6, 3.55e-6);
            Assert.InRange(m.DirectUtmFloat32LossMeters, 0.13005, 0.13015);
            Assert.True(m.LocalFrameFloat32LossMeters <= 1e-9, $"LocalLoss={m.LocalFrameFloat32LossMeters}");

            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            Assert.Equal(3840, t.VertexCount);
            Assert.Equal(13405, t.TetCount);
            Assert.Equal(0, t.InvertedTetCount);
            Assert.InRange(t.MinDihedralDeg, 10.01, 10.02);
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
        public void SiteModel_GradingBuildingsAndTets_AreDeterministicAcrossRepeatedRuns()
        {
            var g1 = fixture.Grading;
            var g2 = SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck();
            Assert.Equal("", Invariance.Difference(g1.ExistingSolid, g2.ExistingSolid));
            Assert.Equal("", Invariance.Difference(g1.DesignSolid, g2.DesignSolid));

            var b1 = fixture.BuildingCompound;
            var b2 = SiteModelShowcaseExample.BuildExtrudedBuildingsCompound();
            Assert.Equal("", Invariance.Difference(b1, b2));

            var t1 = fixture.Tets;
            var t2 = SiteModelShowcaseExample.TetrahedralizeSubsurfaceGround(g1.DesignSolid);
            Assert.Equal(t1.VertexCount, t2.VertexCount);
            Assert.Equal(t1.TetCount, t2.TetCount);
            for (int i = 0; i < t1.VertexCount; ++i)
                Assert.Equal(t1.TetMesh.Vertices[i], t2.TetMesh.Vertices[i]);
            for (int i = 0; i < t1.TetCount; ++i)
                Assert.Equal(t1.TetMesh.Tets[i], t2.TetMesh.Tets[i]);
            Assert.Equal(t1.Msh41Text, t2.Msh41Text);
        }

        [Fact]
        public void SiteModel_PrintableAssembly_IsDeterministicAcrossRepeatedRuns()
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3-sitemodel-det-" + Guid.NewGuid().ToString("N"));
            try {
                var m2 = SiteModelShowcaseExample.BuildSiteMassingAndPrintablePlinth(fixture.Grading, dir);
                Assert.Equal("", Invariance.Difference(fixture.Massing.SiteWithBuildingsSolid, m2.SiteWithBuildingsSolid));
                Assert.Equal("", Invariance.Difference(fixture.Massing.PrintablePlinthFrame, m2.PrintablePlinthFrame));
                Assert.Equal("", Invariance.Difference(fixture.Massing.PrintableGyroidCore, m2.PrintableGyroidCore));
                Assert.Equal("", Invariance.Difference(fixture.Massing.PrintableAssemblySolid, m2.PrintableAssemblySolid));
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

            var refRun = fixture.Grading;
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
                double relTol = s.Translation == Vector3d.Zero ? 1e-12 : 1e-8;
                Assert.True(Math.Abs(testRun.SlopeDesignCutVolume / volScale - refRun.SlopeDesignCutVolume) <= relTol * refRun.SlopeDesignCutVolume);
                Assert.True(Math.Abs(testRun.SlopeDesignFillVolume / volScale - refRun.SlopeDesignFillVolume) <= relTol * refRun.SlopeDesignFillVolume);
                Assert.True(Math.Abs(testRun.ExactBooleanCutVolume / volScale - refRun.ExactBooleanCutVolume) <= relTol * refRun.ExactBooleanCutVolume);
                Assert.True(Math.Abs(testRun.ExactBooleanFillVolume / volScale - refRun.ExactBooleanFillVolume) <= relTol * refRun.ExactBooleanFillVolume);
                Assert.True(Math.Abs(testRun.TerrainDiffCutVolume / volScale - refRun.TerrainDiffCutVolume) <= relTol * refRun.TerrainDiffCutVolume);
                Assert.True(Math.Abs(testRun.TerrainDiffFillVolume / volScale - refRun.TerrainDiffFillVolume) <= relTol * refRun.TerrainDiffFillVolume);
                Assert.Equal("", Invariance.GeometricDifference(refRun.ExistingSolid, Invariance.MappedBack(testRun.ExistingSolid, s)));
                Assert.Equal("", Invariance.GeometricDifference(refRun.DesignSolid, Invariance.MappedBack(testRun.DesignSolid, s)));
                Assert.Equal("", Invariance.GeometricDifference(refRun.GradedDesignComposite, Invariance.MappedBack(testRun.GradedDesignComposite, s)));
            } else {
                double relTol2d = s.Rotation.EpsilonEqual(Matrix3d.Identity, 0) && s.Scale == 1.0 ? 1e-8 : 0.01;
                double cutScaled = testRun.SlopeDesignCutVolume / volScale;
                double fillScaled = testRun.SlopeDesignFillVolume / volScale;
                double boolCutScaled = testRun.ExactBooleanCutVolume / volScale;
                double boolFillScaled = testRun.ExactBooleanFillVolume / volScale;
                Assert.True(Math.Abs(cutScaled - refRun.SlopeDesignCutVolume) <= relTol2d * refRun.SlopeDesignCutVolume,
                    $"{similarityName}: SlopeCut={cutScaled} vs {refRun.SlopeDesignCutVolume}");
                Assert.True(Math.Abs(fillScaled - refRun.SlopeDesignFillVolume) <= relTol2d * refRun.SlopeDesignFillVolume,
                    $"{similarityName}: SlopeFill={fillScaled} vs {refRun.SlopeDesignFillVolume}");
                Assert.True(Math.Abs(boolCutScaled - refRun.ExactBooleanCutVolume) <= relTol2d * refRun.ExactBooleanCutVolume,
                    $"{similarityName}: BoolCut={boolCutScaled} vs {refRun.ExactBooleanCutVolume}");
                Assert.True(Math.Abs(boolFillScaled - refRun.ExactBooleanFillVolume) <= relTol2d * refRun.ExactBooleanFillVolume,
                    $"{similarityName}: BoolFill={boolFillScaled} vs {refRun.ExactBooleanFillVolume}");
            }
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void SiteModel_Pure3DStages_AreInvariantOver3DSimilarities(string similarityName)
        {
            VerifyPure3DInvariance(Similarity.ByName(similarityName));
        }

        // RotatedUtmMillimetre combines extreme scale (1e-3), 3D rotation, and UTM coordinates across all 3D stages.
        [Fact]
        public void SiteModel_Pure3DStages_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyPure3DInvariance(Similarity.RotatedUtmMillimetre);
        }

        void VerifyPure3DInvariance(Similarity s)
        {
            double volScale = s.Scale * s.Scale * s.Scale;

            // 1. Dynamic MeshExtrudeMesh along transformed axis
            DMesh3 extruded = Invariance.Transformed(fixture.WingFlat, s);
            Vector3d extrudeVec = s.ApplyDirection(Vector3d.AxisZ) * s.ApplyLength(7.75);
            var ext = new MeshExtrudeMesh(extruded) {
                ExtrudedPositionF = (p, normal, id) => p + extrudeVec
            };
            Assert.True(ext.Extrude());
            AssertCleanClosedSolid(extruded);
            DMesh3 backExtruded = Invariance.MappedBack(extruded, s);

            // 2. ExactMeshBoolean site box U buildings
            DMesh3 tBuildings = Invariance.Transformed(fixture.BuildingCompound, s);
            DMesh3 tSiteBox = Invariance.Transformed(
                new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4)) }.Generate().MakeDMesh(), s);
            var unionOp = new ExactMeshBoolean(tSiteBox, tBuildings, ExactMeshBoolean.Operations.Union);
            Assert.True(unionOp.Compute() && unionOp.RoundingClean && unionOp.Result != null);
            AssertCleanClosedSolid(unionOp.Result);
            DMesh3 backUnion = Invariance.MappedBack(unionOp.Result, s);

            // 3. MeshMiteredOffset + hollowFrame CSG difference
            DMesh3 tPlinthOuter = Invariance.Transformed(fixture.PlinthOuter, s);
            var inset = new MeshMiteredOffset {
                Mesh = tPlinthOuter,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = s.ApplyLength(0.012),
                MiterLimit = 4.0
            };
            Assert.True(inset.Compute() && inset.RoundingClean && inset.Result != null);
            AssertCleanClosedSolid(inset.Result);
            DMesh3 hollowFrame = ExactMesh.FromDMesh(tPlinthOuter).Difference(ExactMesh.FromDMesh(inset.Result)).Round();
            AssertCleanClosedSolid(hollowFrame);
            DMesh3 backInset = Invariance.MappedBack(inset.Result, s);
            DMesh3 backFrame = Invariance.MappedBack(hollowFrame, s);

            // 4. TpmsLattice in transformed lattice frame (Origin, Rotation, CellSize, Box)
            var tpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.Sheet,
                CellSize = 0.080 * s.Scale,
                Divisions = 8,
                VolumeFraction = 0.42,
                Origin = s.Apply(Vector3d.Zero),
                Rotation = s.Rotation,
                Box = new AxisAlignedBox3d(
                    new Vector3d(-0.1, -0.08, -0.025) * s.Scale,
                    new Vector3d(0.1, 0.08, 0.025) * s.Scale),
                VerifySelfIntersections = true
            };
            tpms.Compute();
            Assert.Equal(TpmsStatus.Ok, tpms.Status);
            AssertCleanClosedSolid(tpms.Mesh);
            DMesh3 backTpms = Invariance.MappedBack(tpms.Mesh, s);

            // 5. MeshTetrahedralization of transformed DesignSolid
            DMesh3 tDesignSolid = Invariance.Transformed(fixture.Grading.DesignSolid, s);
            var tetGen = new MeshTetrahedralization(tDesignSolid) { RelativeAlpha = 20, RelativeOffset = 300 };
            Assert.True(tetGen.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tetGen.Status);
            TetMesh3 tm = tetGen.Result;
            Assert.NotNull(tm);
            Assert.True(tm.Tets.Count > 100);
            foreach (Index4i tv in tm.Tets)
                Assert.True(ExactPredicates.Orient3d(tm.Vertices[tv.a], tm.Vertices[tv.b], tm.Vertices[tv.c], tm.Vertices[tv.d]) > 0);
            double tetVol = SiteModelFixture.ComputeTetMeshVolume(tm);
            double tetTol = s.IsExact ? (s.Translation == Vector3d.Zero ? 1e-12 : 1e-6) : 0.03;
            Assert.True(Math.Abs(tetVol / volScale - fixture.TetTotalVolume) <= tetTol * fixture.TetTotalVolume,
                $"{s.Name}: tetVolScaled={tetVol / volScale} vs ref={fixture.TetTotalVolume} (rel={Math.Abs(tetVol / volScale - fixture.TetTotalVolume) / fixture.TetTotalVolume:E3})");
            double minDih = TetMeshQuality.Measure(tm).MinDihedral.Worst;
            Assert.True(minDih >= 5.0, $"{s.Name}: MinDihedral={minDih}");

            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(fixture.WingExtruded, backExtruded));
                Assert.Equal("", Invariance.GeometricDifference(fixture.BuildingOnBox, backUnion));
                Assert.Equal("", Invariance.GeometricDifference(fixture.PlinthShell, backInset));
                Assert.Equal("", Invariance.GeometricDifference(fixture.PlinthFrame, backFrame));
                Assert.Equal("", Invariance.Difference(fixture.TpmsSmallRef, backTpms));
                Assert.Equal(fixture.Tets.TetCount, tm.Tets.Count);
                Assert.Equal(fixture.Tets.VertexCount, tm.Vertices.Count);
                if (s.Translation == Vector3d.Zero) {
                    for (int i = 0; i < tm.Vertices.Count; ++i)
                        Assert.Equal(fixture.Tets.TetMesh.Vertices[i], s.Inverse(tm.Vertices[i]));
                }
            } else {
                double refExtVol = Invariance.Volume(fixture.WingExtruded);
                Assert.True(Invariance.VertexDistance(fixture.WingExtruded, backExtruded) <= s.DistanceResolution(16.0));
                Assert.True(Math.Abs(Invariance.Volume(backExtruded) - refExtVol) <= 1e-5 * refExtVol);

                double refUnionVol = Invariance.Volume(fixture.BuildingOnBox);
                Assert.True(Invariance.VertexDistance(fixture.BuildingOnBox, backUnion) <= s.DistanceResolution(24.0));
                Assert.True(Math.Abs(Invariance.Volume(backUnion) - refUnionVol) <= 1e-5 * refUnionVol);

                double refPlinthVol = Invariance.Volume(fixture.PlinthShell);
                Assert.True(Invariance.VertexDistance(fixture.PlinthShell, backInset) <= s.DistanceResolution(0.4));
                Assert.True(Math.Abs(Invariance.Volume(backInset) - refPlinthVol) <= 1e-5 * refPlinthVol);

                double refFrameVol = Invariance.Volume(fixture.PlinthFrame);
                Assert.True(Invariance.VertexDistance(fixture.PlinthFrame, backFrame) <= s.DistanceResolution(0.4));
                Assert.True(Math.Abs(Invariance.Volume(backFrame) - refFrameVol) <= 1e-5 * refFrameVol);

                // With auto TwoLevelSheet (Divisions = 8, VF = 0.42), Box z = +-0.025 sits at +-2.5 h on the 0.5 h-shifted grid plane:
                // scale 1 rounds z = 0.025 to -6.94e-18 inside (72 more sign-changing edges in Guard(f[2]) than exact z = 25 at scale 1e3),
                // shifting snap/h by 1.28e-5 and z-face vertices by up to 1.12e-4 h (tris/verts identical).
                Assert.True(Invariance.VertexDistance(fixture.TpmsSmallRef, backTpms) <= s.DistanceResolution(0.25) + 2e-4 * (0.080 / 8));
                Assert.True(Math.Abs(Invariance.Volume(backTpms) - fixture.TpmsSmallVolume) <= 1e-5 * fixture.TpmsSmallVolume);
            }
        }

        [Fact]
        public void SiteModel_3DStages_AreInvariantUnderInputPermutation()
        {
            DMesh3 siteBox = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 10, 4)) }.Generate().MakeDMesh();
            var permOp = new ExactMeshBoolean(
                Invariance.Permuted(siteBox, 13),
                Invariance.Permuted(fixture.BuildingCompound, 29),
                ExactMeshBoolean.Operations.Union);
            Assert.True(permOp.Compute() && permOp.RoundingClean && permOp.Result != null);
            AssertCleanClosedSolid(permOp.Result);
            Assert.Equal(Invariance.Volume(fixture.BuildingOnBox), Invariance.Volume(permOp.Result), 10);
            Assert.True(Invariance.VertexDistance(fixture.BuildingOnBox, permOp.Result) <= 1e-10);

            DMesh3 permOuter = Invariance.Permuted(fixture.PlinthOuter, 53);
            var permPlinth = new MeshMiteredOffset {
                Mesh = permOuter,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.012,
                MiterLimit = 4.0
            };
            Assert.True(permPlinth.Compute() && permPlinth.RoundingClean && permPlinth.Result != null);
            AssertCleanClosedSolid(permPlinth.Result);
            Assert.Equal(Invariance.Volume(fixture.PlinthShell), Invariance.Volume(permPlinth.Result), 10);
            Assert.True(Invariance.VertexDistance(fixture.PlinthShell, permPlinth.Result) <= 1e-10);

            DMesh3 permFrame = ExactMesh.FromDMesh(permOuter).Difference(ExactMesh.FromDMesh(permPlinth.Result)).Round();
            AssertCleanClosedSolid(permFrame);
            Assert.Equal(Invariance.Volume(fixture.PlinthFrame), Invariance.Volume(permFrame), 10);
            Assert.True(Invariance.VertexDistance(fixture.PlinthFrame, permFrame) <= 1e-10);

            var clipBox = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-12, -10, -20), new Vector3d(12, 10, 20)))
            }.Generate().MakeDMesh();
            DMesh3 permClip = ExactMesh.FromDMesh(Invariance.Permuted(fixture.Grading.ExistingSolid, 37))
                .Intersection(ExactMesh.FromDMesh(Invariance.Permuted(clipBox, 41)))
                .Round();
            AssertCleanClosedSolid(permClip);
            Assert.Equal(Invariance.Volume(fixture.ClippedExistingRef), Invariance.Volume(permClip), 10);
            Assert.True(Invariance.VertexDistance(fixture.ClippedExistingRef, permClip) <= 1e-10);

            var permTetGen = new MeshTetrahedralization(Invariance.Permuted(fixture.Grading.DesignSolid, 61)) {
                RelativeAlpha = 20, RelativeOffset = 300
            };
            Assert.True(permTetGen.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, permTetGen.Status);
            foreach (Index4i tv in permTetGen.Result.Tets)
                Assert.True(ExactPredicates.Orient3d(permTetGen.Result.Vertices[tv.a], permTetGen.Result.Vertices[tv.b], permTetGen.Result.Vertices[tv.c], permTetGen.Result.Vertices[tv.d]) > 0);
            double permTetVol = SiteModelFixture.ComputeTetMeshVolume(permTetGen.Result);
            Assert.True(Math.Abs(permTetVol - fixture.TetTotalVolume) <= 1e-4 * fixture.TetTotalVolume,
                $"Permuted tetVol={permTetVol} vs ref={fixture.TetTotalVolume} (rel={Math.Abs(permTetVol - fixture.TetTotalVolume) / fixture.TetTotalVolume:E3})");
            double permMinDih = TetMeshQuality.Measure(permTetGen.Result).MinDihedral.Worst;
            Assert.True(permMinDih >= 5.0, $"Permuted MinDihedral={permMinDih}");
        }

        [Fact]
        public void SiteModel_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = FindRepoRoot();
            string guidePath = Path.Combine(root, "docs", "guides", "showcases", "site-model.md");
            string indexPath = Path.Combine(root, "docs", "guides", "showcases", "README.md");
            string designPath = Path.Combine(root, "docs", "internal", "design", "SHOWCASE_SITE_MODEL.md");
            string csPath = Path.Combine(root, "docs", "examples", "SiteModelShowcaseExample.cs");
            string docRenderDir = Path.Combine(root, "tools", "DocRender");

            Assert.True(File.Exists(guidePath), "Missing showcase guide: " + guidePath);
            Assert.True(File.Exists(indexPath), "Missing showcases index: " + indexPath);
            Assert.True(File.Exists(designPath), "Missing showcase design note: " + designPath);
            Assert.True(File.Exists(csPath));
            Assert.True(Directory.Exists(docRenderDir));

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
            var filesToCheck = new List<string> { guidePath, indexPath, designPath, csPath };
            filesToCheck.AddRange(Directory.GetFiles(docRenderDir, "*.cs", SearchOption.AllDirectories));
            filesToCheck.AddRange(Directory.GetFiles(docRenderDir, "*.md", SearchOption.AllDirectories));
            foreach (string file in filesToCheck) {
                if (file.Contains(Path.DirectorySeparatorChar + "bin" + Path.DirectorySeparatorChar)
                    || file.Contains(Path.DirectorySeparatorChar + "obj" + Path.DirectorySeparatorChar))
                    continue;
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
