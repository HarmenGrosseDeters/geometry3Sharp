using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G8_R1_ConfirmedTests
    {
        [Fact]
        public void LinearFalloff_ConstantRangeOne_AtRightEndpoint_IsInUnitInterval()
        {
            gs.LinearFalloff f = new gs.LinearFalloff { ConstantRange = 1.0 };
            double v1 = f.FalloffT(1.0);
            double v2 = f.FalloffT(2.0);
            Assert.False(double.IsNaN(v1));
            Assert.InRange(v1, 0.0, 1.0);
            Assert.False(double.IsNaN(v2));
            Assert.InRange(v2, 0.0, 1.0);
        }

        [Fact]
        public void WyvillFalloff_NaNInput_ZeroConstantRange_PropagatesNaN()
        {
            gs.WyvillFalloff f = new gs.WyvillFalloff { ConstantRange = 0.0 };
            double v = f.FalloffT(double.NaN);
            Assert.True(double.IsNaN(v));
        }

        [Fact]
        public void WyvillFalloff_NaNInput_PositiveConstantRange_PropagatesNaN()
        {
            gs.WyvillFalloff f = new gs.WyvillFalloff { ConstantRange = 0.5 };
            double v = f.FalloffT(double.NaN);
            Assert.True(double.IsNaN(v));
        }

        [Fact]
        public void WyvillFalloff_NaNConstantRange_PropagatesNaN()
        {
            gs.WyvillFalloff f = new gs.WyvillFalloff { ConstantRange = double.NaN };
            double v = f.FalloffT(0.5);
            Assert.True(double.IsNaN(v));
        }

        [Fact]
        public void Cone3d_ZeroAxis_DoesNotReturnSilentFiniteDistance()
        {
            try {
                Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.Zero, Math.PI / 3.0);
                double d = cone.SignedDistance(new Vector3d(0.0, 0.0, 10.0));
                Assert.True(double.IsNaN(d));
            } catch (ArgumentException) {
            }
        }

        [Fact]
        public void NormalHistogram_Count_ZeroVector_DoesNotPolluteBins()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            try {
                hist.Count(Vector3d.Zero, 1.0, false);
                Assert.Empty(hist.UsedBins);
                double total = 0.0;
                for (int i = 0; i < hist.Bins; ++i)
                    total += hist.Counts[i];
                Assert.Equal(0.0, total);
            } catch (ArgumentException) {
            }
        }

        [Fact]
        public void NormalHistogram_CountFaceNormals_DegenerateTriangles_IgnoredInCountsAndUsedBins()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            for (int k = 0; k < 3; ++k) {
                double y = 2.0 + k;
                int a = mesh.AppendVertex(new Vector3d(0.0, y, 0.0));
                int b = mesh.AppendVertex(new Vector3d(1.0, y, 0.0));
                int c = mesh.AppendVertex(new Vector3d(2.0, y, 0.0));
                mesh.AppendTriangle(a, b, c);
            }

            NormalHistogram unweighted = new NormalHistogram(1024, true);
            unweighted.CountFaceNormals(mesh, false);
            Assert.True(unweighted.FindMaxNormal().Dot(Vector3d.AxisZ) > 0.99);
            Assert.Single(unweighted.UsedBins);

            NormalHistogram weighted = new NormalHistogram(1024, true);
            weighted.CountFaceNormals(mesh, true);
            Assert.True(weighted.FindMaxNormal().Dot(Vector3d.AxisZ) > 0.99);
            Assert.Single(weighted.UsedBins);
        }

        [Fact]
        public void NormalHistogram_CountFaceNormals_SmallValidTriangles_WeightedMatchesNormal()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(0.0, 1e-8, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(1e-8, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.CountFaceNormals(mesh, true);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.Dot(-Vector3d.AxisZ) > 0.99);
        }

        [Fact]
        public void NormalHistogram_Count_NonFiniteNormal_DoesNotPolluteBins()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            try {
                hist.Count(new Vector3d(double.NaN, 0.0, 0.0), 1.0, false);
                hist.Count(new Vector3d(0.0, 0.0, double.NegativeInfinity), 1.0, false);
                Assert.Empty(hist.UsedBins);
                double total = 0.0;
                for (int i = 0; i < hist.Bins; ++i)
                    total += hist.Counts[i];
                Assert.Equal(0.0, total);
            } catch (ArgumentException) {
            }
        }

        [Fact]
        public void NormalHistogram_Count_SlightlyOverUnitSouthPole_BinsNearSouthPole()
        {
            Vector3d southPole = new Vector3d(0.0, 0.0, -1.0 - 1e-12);
            Assert.True(southPole.IsNormalized);
            NormalHistogram hist = new NormalHistogram(1024, true);
            hist.Count(southPole, 1.0, true);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.Dot(-Vector3d.AxisZ) > 0.99);
        }

        [Fact]
        public void NormalHistogram_FindMaxNormal_EmptyHistogram_DoesNotReturnArbitraryUnitNormal()
        {
            NormalHistogram hist = new NormalHistogram(1024);
            try {
                Vector3d maxN = hist.FindMaxNormal();
                Assert.Equal(Vector3d.Zero, maxN);
            } catch (InvalidOperationException) {
            }
        }

        [Fact]
        public void NormalHistogram_FindMaxNormal_NaNWeightInBinZero_DoesNotOverrideValidMaximum()
        {
            NormalHistogram hist = new NormalHistogram(1024, true);
            try {
                hist.Count(Vector3d.AxisZ, double.NaN, true);
            } catch (ArgumentException) {
                return;
            }
            hist.Count(Vector3d.AxisX, 100.0, true);
            Vector3d maxN = hist.FindMaxNormal();
            Assert.True(maxN.Dot(Vector3d.AxisX) > 0.99);
        }

        [Fact]
        public void NormalHistogram_ZeroBins_ThrowsArgumentException()
        {
            Assert.ThrowsAny<ArgumentException>(() => new NormalHistogram(0));
        }
}
}
