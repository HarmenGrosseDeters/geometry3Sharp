// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using Xunit;
using Xunit.Abstractions;
using g3;
using gs;
using g3.Examples;

namespace geometry3Sharp.Tests
{
    public sealed class Tutorial08Tests
    {
        readonly ITestOutputHelper output;

        public Tutorial08Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        static readonly Lazy<Tutorial08PointCloudsAndReconstructionExample.ReconstructionResult> ReconRun =
            new Lazy<Tutorial08PointCloudsAndReconstructionExample.ReconstructionResult>(
                () => Tutorial08PointCloudsAndReconstructionExample.CompareFastWindingVsPointCloudSurface(400));

        static readonly Lazy<Tutorial08PointCloudsAndReconstructionExample.GroundFilterResult> CsfRun =
            new Lazy<Tutorial08PointCloudsAndReconstructionExample.GroundFilterResult>(
                () => Tutorial08PointCloudsAndReconstructionExample.ClassifyGroundPoints());

        static readonly Lazy<Tutorial08PointCloudsAndReconstructionExample.UtmPointWrapResult> UtmRun =
            new Lazy<Tutorial08PointCloudsAndReconstructionExample.UtmPointWrapResult>(
                () => Tutorial08PointCloudsAndReconstructionExample.WrapPointCloudAtUtm(240));

        static void AssertCleanClosedSolid(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4);
            Assert.True(Invariance.AllFinite(mesh), "Non-finite vertices detected");
            Assert.True(mesh.IsClosed(), "Expected closed mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void Tutorial08_Section1_PointCloudSurfaceRecoversClosedSurfacesWithoutPriorNormals()
        {
            var r = ReconRun.Value;
            Assert.Equal(0, r.ClassicZeroNormalTriangles);
            Assert.True(r.ClassicOrientedTriangles > 100);
            Assert.True(r.ClassicOrientedVolume > 3.0);

            Assert.Equal(PointCloudNormals.NormalsStatus.Success, r.CompleteNormalsStatus);
            Assert.True(r.CompleteConfidentFraction >= 0.9);
            Assert.True(r.CompleteMeanNormalDot > 0.98, $"MeanNormalDot={r.CompleteMeanNormalDot}");

            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, r.CompleteSurfaceStatus);
            AssertCleanClosedSolid(r.ModernCompleteMesh);
            Assert.True(r.CompleteVolumeErrorPct < 10.0, $"VolumeErrPct={r.CompleteVolumeErrorPct}");
            Assert.True(r.CompleteUncoveredFraction <= 0.01);

            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, r.GappedSurfaceStatus);
            Assert.True(r.GappedClosed);
            Assert.Equal("", r.GappedCleanReason);
            Assert.True(r.GappedWrapAreaFraction > 0.02, $"WrapAreaFraction={r.GappedWrapAreaFraction}");

            output.WriteLine(
                $"Section1: ZeroNormalTris={r.ClassicZeroNormalTriangles}; ClassicOrientedTris={r.ClassicOrientedTriangles}; " +
                $"ClassicVol={r.ClassicOrientedVolume:F3}; ClassicClean='{r.ClassicOrientedCleanReason}'; " +
                $"MeanNormalDot={r.CompleteMeanNormalDot:F5}; ConfidentFrac={r.CompleteConfidentFraction:F3}; " +
                $"CompleteTris={r.CompleteTriangles}; CompleteVol={r.CompleteVolume:F4} (expected {r.ExpectedEllipsoidVolume:F4}, " +
                $"err {r.CompleteVolumeErrorPct:F2}%); GappedTris={r.GappedTriangles}; GappedWrapFrac={r.GappedWrapAreaFraction:F3}");
        }

        [Fact]
        public void Tutorial08_Section2_ClothSimulationFilterSeparatesTerrainFromBuildings()
        {
            var r = CsfRun.Value;
            Assert.True(r.AccuracyPct >= 95.0, $"Accuracy={r.AccuracyPct}");
            Assert.True(r.PrecisionPct >= 95.0 && r.RecallPct >= 95.0);
            Assert.Equal(0, r.FalsePositives);
            Assert.True(r.Iterations > 0);

            output.WriteLine(
                $"Section2: Ground={r.TrueGroundPredicted}/{r.GroundCount}; Obstacles={r.ObstacleCount}; " +
                $"FP={r.FalsePositives}; FN={r.FalseNegatives}; Acc={r.AccuracyPct:F2}%; " +
                $"Prec={r.PrecisionPct:F2}%; Rec={r.RecallPct:F2}%; Iters={r.Iterations}");
        }

        [Fact]
        public void Tutorial08_Section3_AlphaWrapCenterInputPreservesPointWrapAtUtm()
        {
            var r = UtmRun.Value;
            output.WriteLine(
                $"Section3: OriginTris={r.OriginTriangles}; OriginVol={r.OriginVolume:F4}; " +
                $"UtmCenterOnTris={r.UtmCenterOnTriangles}; UtmCenterOnVol={r.UtmCenterOnVolume:F4}; " +
                $"UtmCenterOffTris={r.UtmCenterOffTriangles}; MaxDrift={r.MaxUtmVsOriginVertexDrift:E3}; " +
                $"MaxDriftCenterOff={r.MaxUtmCenterOffVsOriginVertexDrift:E3}; OutsideOrigin={r.OriginOutsideCount}; OutsideUtm={r.UtmCenterOnOutsideCount}");

            AssertCleanClosedSolid(r.OriginWrapMesh);
            AssertCleanClosedSolid(r.UtmCenterOnWrapMesh);
            Assert.NotNull(r.UtmCenterOffWrapMesh);
            Assert.True(r.UtmCenterOffTriangles > 0);
            // (without the move to the origin the wrap has no guarantee to agree; on this input it does)
            Assert.InRange(r.MaxUtmCenterOffVsOriginVertexDrift, 0, r.Alpha);
            Assert.Equal(0, r.OriginOutsideCount);
            Assert.Equal(0, r.UtmCenterOnOutsideCount);
            Assert.Equal(r.OriginTriangles, r.UtmCenterOnTriangles);
            Assert.Equal(r.OriginVolume, r.UtmCenterOnVolume, 6);
            Assert.True(r.MaxUtmVsOriginVertexDrift < 1e-9, $"MaxDrift={r.MaxUtmVsOriginVertexDrift}");
        }

        [Fact]
        public void Tutorial08_IsDeterministicReusableAndPermutationInvariant()
        {
            var c1 = CsfRun.Value;
            var c2 = Tutorial08PointCloudsAndReconstructionExample.ClassifyGroundPoints();
            Assert.Equal(c1.PredictedIsGround, c2.PredictedIsGround);

            var r1 = ReconRun.Value;
            var r2 = Tutorial08PointCloudsAndReconstructionExample.CompareFastWindingVsPointCloudSurface(400);
            Assert.Equal("", Invariance.Difference(r1.ModernCompleteMesh, r2.ModernCompleteMesh));
            Assert.Equal("", Invariance.Difference(r1.ModernGappedMesh, r2.ModernGappedMesh));

            var u1 = UtmRun.Value;
            var u2 = Tutorial08PointCloudsAndReconstructionExample.WrapPointCloudAtUtm(240);
            Assert.Equal("", Invariance.Difference(u1.OriginWrapMesh, u2.OriginWrapMesh));
            Assert.Equal("", Invariance.Difference(u1.UtmCenterOnWrapMesh, u2.UtmCenterOnWrapMesh));

            // Reuse ClothSimulationFilter & verify per-point permutation invariance
            var reversedPts = new List<Vector3d>(c1.AllPoints);
            reversedPts.Reverse();
            var csfReused = new ClothSimulationFilter(c1.AllPoints) { ClothResolution = 1.0, ClassThreshold = 0.5, Rigidness = 2 };
            Assert.True(csfReused.Compute());
            csfReused.Points = reversedPts;
            Assert.True(csfReused.Compute());
            int nPts = c1.PredictedIsGround.Length;
            for (int i = 0; i < nPts; ++i)
                Assert.Equal(c1.PredictedIsGround[nPts - 1 - i], csfReused.IsGround[i]);

            // Permutation invariance on PointCloudSurface (volume + surface vertex proximity)
            var permSphere = new List<Vector3d>(r1.CompletePoints);
            permSphere.Reverse();
            var permSurf = new PointCloudSurface(permSphere) { CubeSize = 0.12 };
            Assert.True(permSurf.Compute());
            AssertCleanClosedSolid(permSurf.Result);
            Assert.Equal(Invariance.Volume(r1.ModernCompleteMesh), Invariance.Volume(permSurf.Result), 3);
            double surfDist = Invariance.VertexDistance(r1.ModernCompleteMesh, permSurf.Result);
            Assert.True(surfDist < 0.05, $"Expected permuted PointCloudSurface distance < 0.05, got {surfDist}");
        }

        [Fact]
        public void Tutorial08_Pow2Scaling_ProducesCleanBitIdenticalPointWrap()
        {
            var pts = UtmRun.Value.OriginPoints;
            DMesh3 refWrap = UtmRun.Value.OriginWrapMesh;

            foreach (double scale in new[] { 1.0 / 256.0, 256.0 }) {
                var scaledPts = new List<Vector3d>(pts.Count);
                foreach (Vector3d p in pts)
                    scaledPts.Add(p * scale);
                var wrap = new MeshAlphaWrap(scaledPts) {
                    Alpha = 0.45 * scale,
                    Offset = 0.08 * scale,
                    CenterInput = true
                };
                Assert.True(wrap.Compute(), wrap.Status.ToString());
                AssertCleanClosedSolid(wrap.Result);
                DMesh3 back = new DMesh3(wrap.Result);
                MeshTransforms.Scale(back, 1.0 / scale);
                Assert.Equal("", Invariance.GeometricDifference(refWrap, back));
            }
        }

        [Fact]
        public void Tutorial08_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = Tutorial05Tests.FindRepoRoot();
            string mdPath = Path.Combine(root, "docs", "guides", "tutorials", "08-point-clouds-and-reconstruction.md");
            string csPath = Path.Combine(root, "docs", "examples", "Tutorial08PointCloudsAndReconstructionExample.cs");
            string scenePath = Path.Combine(root, "tools", "DocRender", "Scenes", "Tutorial08Scene.cs");

            Assert.True(File.Exists(mdPath), "Missing tutorial markdown: " + mdPath);
            Tutorial05Tests.VerifyMarkdownSnippetsAndLengths(root, mdPath, expectedMinimumSnippets: 4);

            string png = Path.Combine(root, "docs", "guides", "tutorials", "assets", "t08-point-clouds-and-reconstruction.png");
            Tutorial05Tests.AssertValidPngAndNoVendors(png, new[] { mdPath, csPath, scenePath });
        }
    }
}
