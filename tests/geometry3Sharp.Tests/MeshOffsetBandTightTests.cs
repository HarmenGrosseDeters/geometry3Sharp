using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2623: where a triangle's centre alone is beyond the band tolerance, CertifyBand splits it TightenDepth (3) more levels for the number only, so
    /// BandDeviation reports about the largest error and not the error at the centre plus the radius of the triangle it stopped at.
    /// </summary>
    public class MeshOffsetBandTightTests
    {
        static DMesh3 UnitBox() => DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);

        // one triangle in the plane z = 1.2 above the top face of the unit box, inside its footprint: sd = 0.2 on all of it
        static DMesh3 Above(double scale = 1)
        {
            var t = new DMesh3();
            t.AppendTriangle(t.AppendVertex(new Vector3d(0.2, 0.2, 1.2) * scale), t.AppendVertex(new Vector3d(0.8, 0.2, 1.2) * scale), t.AppendVertex(new Vector3d(0.5, 0.8, 1.2) * scale));
            return t;
        }

        [Fact]
        public void Deviation_IsTight_WhereTheCentreIsBeyondTheTolerance()
        {
            // the error is exactly 0.1 everywhere (d = 0.1, sd = 0.2), tolerance 0.05: not certifiable, but the number must say about 0.1
            // (before: the error at the centre plus the radius of the whole triangle, about 0.1 + 0.35)
            Assert.False(MeshOffset.CertifyBand(UnitBox(), Above(), 0.1, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(1, unc);
            Assert.True(dev >= 0.1 - 1e-12, $"a bound below the true error: {dev:R}");
            Assert.True(dev <= 0.1 + 0.06, $"not tight: {dev:R}");
        }

        [Fact]
        public void Tightening_CostsAtMostTheRootPlusThreeLevels_PerFailingTriangle()
        {
            // the centre of the root is beyond the tolerance: 1 evaluation, then 4 + 16 + 64 for the tightening, not the 4^6 levels of a full split
            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.CertifyBand(UnitBox(), Above(), 0.1, 0.05, out _, out _, 6, false);
            Assert.Equal(1 + 4 + 16 + 64, MeshOffset.BandEvaluationsForTests);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Deviation_SeesTheLargestErrorAtAnyCorner_OfASlantedTriangle(int apex)
        {
            // one corner of the triangle is 0.7 higher than the others (sd 0.9 there, 0.2 on the other two); d = 0.2: the error is 0.7 at the apex,
            // wherever the apex is among the corners (each child of the split holds one corner)
            var corners = new[] { new Vector3d(0.2, 0.2, 1.2), new Vector3d(0.8, 0.2, 1.2), new Vector3d(0.5, 0.8, 1.2) };
            corners[apex] += new Vector3d(0, 0, 0.7);
            var t = new DMesh3();
            t.AppendTriangle(t.AppendVertex(corners[0]), t.AppendVertex(corners[1]), t.AppendVertex(corners[2]));
            Assert.False(MeshOffset.CertifyBand(UnitBox(), t, 0.2, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(1, unc);
            Assert.InRange(dev, 0.7 - 1e-12, 0.7 + 0.12);
        }

        [Fact]
        public void Deviation_StaysAProvenBound_OnASurfaceWithVaryingError()
        {
            // the unit sphere against a tiny box at its centre: sd in [0.9826, 1] on the mesh, the error against d = 0.9 up to 0.1 (at most), tolerance 0.04
            DMesh3 input = DegenerateFamilies.Box(new Vector3d(-0.01, -0.01, -0.01), new Vector3d(0.01, 0.01, 0.01));
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            Assert.False(MeshOffset.CertifyBand(input, sphere, 0.9, 0.04, out double dev, out int unc, 6, false));
            Assert.True(unc > 0);
            Assert.InRange(dev, 0.0826 - 1e-12, 0.1 + 0.02);
        }

        [Fact]
        public void Deviation_SerialEqualsParallel_AndPow2ScalesBitIdentical()
        {
            DMesh3 input = UnitBox();
            Assert.False(MeshOffset.CertifyBand(input, Above(), 0.1, 0.05, out double dev, out int unc, 6, false));
            Assert.False(MeshOffset.CertifyBand(input, Above(), 0.1, 0.05, out double devPar, out int uncPar, 6, true));
            Assert.Equal(BitConverter.DoubleToInt64Bits(dev), BitConverter.DoubleToInt64Bits(devPar));
            Assert.Equal(unc, uncPar);
            foreach (double sc in new[] { Math.Pow(2, -10), Math.Pow(2, 10) }) {
                DMesh3 inS = UnitBox();
                MeshTransforms.Scale(inS, sc);
                Assert.False(MeshOffset.CertifyBand(inS, Above(sc), 0.1 * sc, 0.05 * sc, out double devS, out int uncS, 6, false));
                Assert.Equal(BitConverter.DoubleToInt64Bits(dev * sc), BitConverter.DoubleToInt64Bits(devS));
                Assert.Equal(unc, uncS);
            }
        }

        [Fact]
        public void Deviation_Reuse_SameResultOnTheSecondCall()
        {
            DMesh3 input = UnitBox(); DMesh3 s = Above();
            MeshOffset.CertifyBand(input, s, 0.1, 0.05, out double a, out int ua, 6, false);
            MeshOffset.CertifyBand(input, s, 0.1, 0.05, out double b, out int ub, 6, false);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a), BitConverter.DoubleToInt64Bits(b));
            Assert.Equal(ua, ub);
        }

        [Fact]
        public void Certified_StillTrue_AndFalseWhereTheErrorIsBeyondTheTolerance()
        {
            // the pass and the straddling failure of the old behaviour are unchanged
            Assert.True(MeshOffset.CertifyBand(UnitBox(), Above(), 0.2, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(0, unc);
            Assert.True(dev <= 0.05);
            Assert.False(MeshOffset.CertifyBand(UnitBox(), Above(), 0.3, 0.05, out dev, out unc, 6, false));    // error 0.1
        }
    }
}
