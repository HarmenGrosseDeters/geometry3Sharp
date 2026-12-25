using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G8_R2_ConfirmedTests
    {
        [Fact]
        public void Cone3d_ZeroAxis_SignedDistanceIsNaN()
        {
            Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.Zero, Math.PI / 3.0);
            double d = cone.SignedDistance(new Vector3d(0.0, 0.0, 10.0));
            Assert.True(double.IsNaN(d));
        }

        [Fact]
        public void NormalHistogram_CountFaceNormals_Unweighted_DegenerateTrianglesDoNotOverrideValidNormal()
        {
            DMesh3 mesh = new DMesh3();
            int a0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(a0, a1, a2);

            int b0 = mesh.AppendVertex(new Vector3d(2.0, 0.0, 0.0));
            int b1 = mesh.AppendVertex(new Vector3d(3.0, 0.0, 0.0));
            int b2 = mesh.AppendVertex(new Vector3d(2.0, 1.0, 0.0));
            mesh.AppendTriangle(b0, b1, b2);

            for (int i = 0; i < 3; ++i)
            {
                double y = 5.0 + i;
                int d0 = mesh.AppendVertex(new Vector3d(0.0, y, 0.0));
                int d1 = mesh.AppendVertex(new Vector3d(1.0, y, 0.0));
                int d2 = mesh.AppendVertex(new Vector3d(2.0, y, 0.0));
                mesh.AppendTriangle(d0, d1, d2);
            }

            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.CountFaceNormals(mesh, false);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.Dot(Vector3d.AxisZ) > 0.99);
        }

        [Fact]
        public void NormalHistogram_CountFaceNormals_AreaWeighted_DegenerateTriangleDoesNotPolluteUsedBins()
        {
            DMesh3 mesh = new DMesh3();
            int a0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(a0, a1, a2);

            int d0 = mesh.AppendVertex(new Vector3d(0.0, 5.0, 0.0));
            int d1 = mesh.AppendVertex(new Vector3d(1.0, 5.0, 0.0));
            int d2 = mesh.AppendVertex(new Vector3d(2.0, 5.0, 0.0));
            mesh.AppendTriangle(d0, d1, d2);

            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.CountFaceNormals(mesh, true);
            Assert.Single(hist.UsedBins);
        }

        [Fact]
        public void NormalHistogram_Count_ZeroNormal_DoesNotVoteForArbitraryBin()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.Count(Vector3d.AxisZ, 1.0, false);
            hist.Count(Vector3d.Zero, 10.0, false);
            Assert.True(hist.FindMaxNormal().Dot(Vector3d.AxisZ) > 0.99);
            Assert.Single(hist.UsedBins);
        }

        [Fact]
        public void NormalHistogram_Count_NaNAndInfinityNormals_DoNotVoteForBins()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.Count(-Vector3d.AxisY, 1.0, true);
            hist.Count(new Vector3d(double.NaN, 0.0, 0.0), 10.0, false);
            hist.Count(new Vector3d(double.NaN, 0.0, 0.0), 10.0, true);
            hist.Count(new Vector3d(double.PositiveInfinity, 0.0, 0.0), 10.0, false);
            Assert.True(hist.FindMaxNormal().Dot(-Vector3d.AxisY) > 0.99);
            Assert.Single(hist.UsedBins);
        }

        [Fact]
        public void NormalHistogram_Count_NormalizedSouthPoleWithTinyOvershoot_BinsNearSouthPole()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            Vector3d south = new Vector3d(0.0, 0.0, -1.0 - 1e-9);
            Assert.True(south.IsNormalized);
            hist.Count(south, 1.0, true);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.z < -0.95);
        }

        [Fact]
        public void NormalHistogram_FindMaxNormal_EmptyHistogram_DoesNotReturnArbitraryUnitNormal()
        {
            NormalHistogram emptyHist = new NormalHistogram(1024);
            Assert.Equal(Vector3d.Zero, emptyHist.FindMaxNormal());

            NormalHistogram emptyMeshHist = new NormalHistogram(new DMesh3(), true, 1024);
            Assert.Equal(Vector3d.Zero, emptyMeshHist.FindMaxNormal());
        }

        [Fact]
        public void NormalHistogram_FindMaxNormal_NaNWeightInBin0_DoesNotMaskValidHigherBin()
        {
            NormalHistogram hist = new NormalHistogram(1024);
            hist.Count(Vector3d.AxisZ, double.NaN, true);
            hist.Count(Vector3d.AxisX, 100.0, true);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.Dot(Vector3d.AxisX) > 0.99);
        }

        [Fact]
        public void NormalHistogram_ZeroBins_FindMaxNormalDoesNotReturnNonFiniteVector()
        {
            NormalHistogram hist = new NormalHistogram(0);
            Vector3d n = hist.FindMaxNormal();
            Assert.True(!double.IsNaN(n.x) && !double.IsInfinity(n.x));
            Assert.True(!double.IsNaN(n.y) && !double.IsInfinity(n.y));
            Assert.True(!double.IsNaN(n.z) && !double.IsInfinity(n.z));
        }

        [Fact]
        public void LinearFalloff_ConstantRangeOne_AtTOne_ReturnsFiniteInUnitRange()
        {
            LinearFalloff f = new LinearFalloff();
            f.ConstantRange = 1.0;
            double vAt1 = f.FalloffT(1.0);
            double vAbove1 = f.FalloffT(2.0);
            Assert.True(!double.IsNaN(vAt1) && !double.IsInfinity(vAt1) && vAt1 >= 0.0 && vAt1 <= 1.0);
            Assert.True(!double.IsNaN(vAbove1) && !double.IsInfinity(vAbove1) && vAbove1 >= 0.0 && vAbove1 <= 1.0);
        }

        [Fact]
        public void WyvillFalloff_NaNInput_PropagatesNaN()
        {
            WyvillFalloff f0 = new WyvillFalloff();
            f0.ConstantRange = 0.0;
            WyvillFalloff fHalf = new WyvillFalloff();
            fHalf.ConstantRange = 0.5;
            Assert.True(double.IsNaN(f0.FalloffT(double.NaN)));
            Assert.True(double.IsNaN(fHalf.FalloffT(double.NaN)));
        }

        [Fact]
        public void WyvillFalloff_NaNConstantRange_PropagatesNaN()
        {
            WyvillFalloff f = new WyvillFalloff();
            f.ConstantRange = double.NaN;
            Assert.True(double.IsNaN(f.FalloffT(0.5)));
            Assert.True(double.IsNaN(f.FalloffT(1.0)));
        }
}
}
