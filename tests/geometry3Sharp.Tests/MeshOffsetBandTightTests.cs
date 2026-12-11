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
            // the centre of the root is beyond the tolerance: 1 evaluation in the first pass; the tightening of that triangle: 1 + 4 + 16 + 64, not the
            // 4^6 levels of a full split
            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.CertifyBand(UnitBox(), Above(), 0.1, 0.05, out _, out _, 6, false);
            Assert.Equal(1 + (1 + 4 + 16 + 64), MeshOffset.BandEvaluationsForTests);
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
        public void Deviation_SeesAnInteriorMaximum_OfASlantedTriangle()
        {
            // the input is the unit sphere (a mesh) and the triangle lies in z = 0 with corners at radius 0.6: sd is about -1 at the centre and
            // -0.4 at the corners, so for d = -0.3 the error is largest in the interior of the triangle (about 0.68 at the centroid), not at a corner:
            // the centre child of the split must be part of the maximum
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            var t = new DMesh3();
            int[] v = new int[3];
            for (int i = 0; i < 3; ++i) { double a = i * 2 * Math.PI / 3; v[i] = t.AppendVertex(new Vector3d(0.6 * Math.Cos(a), 0.6 * Math.Sin(a), 0)); }
            t.AppendTriangle(v[0], v[1], v[2]);
            Assert.False(MeshOffset.CertifyBand(sphere, t, -0.3, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(1, unc);
            Assert.InRange(dev, 0.67, 0.82);
        }

        [Fact]
        public void Deviation_OfManyFailingTriangles_IsCappedInCost_AndTheSameSerialAndParallel()
        {
            // every triangle of the unit sphere fails (error against d = 0.9 is up to 0.1, tolerance 0.04): at most 64 + 1/50 of the triangles are tightened,
            // 85 evaluations each, so the work stays within a small multiple of the first pass, and serial and parallel give the same bits
            DMesh3 input = DegenerateFamilies.Box(new Vector3d(-0.01, -0.01, -0.01), new Vector3d(0.01, 0.01, 0.01));
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            int n = sphere.TriangleCount;
            MeshOffset.BandEvaluationsForTests = 0;
            Assert.False(MeshOffset.CertifyBand(input, sphere, 0.9, 0.04, out double dev, out int unc, 6, false));
            long evals = MeshOffset.BandEvaluationsForTests;
            Assert.True(unc > n / 2, $"{unc} of {n}");
            Assert.True(evals <= n + (64 + n / 50) * 85L, $"{evals} evaluations for {n} triangles");
            Assert.False(MeshOffset.CertifyBand(input, sphere, 0.9, 0.04, out double devPar, out int uncPar, 6, true));
            Assert.Equal(BitConverter.DoubleToInt64Bits(dev), BitConverter.DoubleToInt64Bits(devPar));
            Assert.Equal(unc, uncPar);
            Assert.True(dev > 0.04);            // a failing result keeps a deviation above the tolerance
        }

        // a flat triangle of the given half-size at height z over the unit box (sd = z - 1 on it), at grid position i
        static void AddTri(DMesh3 m, double z, double size, int i)
        {
            double x = 0.15 + 0.04 * (i % 15), y = 0.15 + 0.04 * (i / 15 % 15);
            m.AppendTriangle(m.AppendVertex(new Vector3d(x, y, z)), m.AppendVertex(new Vector3d(x + size, y, z)), m.AppendVertex(new Vector3d(x, y + size, z)));
        }

        [Fact]
        public void Tightening_StopsEarly_WhenTheNextBoundIsBelowTheLargestTightenedOne()
        {
            // one triangle with an error of about 0.8 (a corner 0.7 higher), 150 small ones with an error of 0.1 (d = 0.1, tolerance 0.05, all fail): after the first is
            // tightened (about 0.8) none of the others can raise the maximum, so only it is tightened: 150 + 1 evaluations of the first pass for the small ones...
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(new Vector3d(0.2, 0.2, 1.2)), m.AppendVertex(new Vector3d(0.4, 0.2, 1.2)), m.AppendVertex(new Vector3d(0.2, 0.4, 1.9)));
            for (int i = 0; i < 150; ++i) AddTri(m, 1.2, 0.01, i);
            MeshOffset.BandEvaluationsForTests = 0;
            Assert.False(MeshOffset.CertifyBand(UnitBox(), m, 0.1, 0.05, out double dev, out int unc, 6, false));
            long evals = MeshOffset.BandEvaluationsForTests;
            Assert.Equal(151, unc);
            Assert.InRange(dev, 0.8 - 1e-12, 0.8 + 0.12);
            Assert.True(evals <= 151 + 2 * 85L, $"{evals} evaluations");       // (the cap alone would allow 64 + 3 triangles of 85)
        }

        [Fact]
        public void Tightening_KeepsTheBoundOfTheTrianglesBeyondTheCap()
        {
            // 66 large triangles with an error of 0.1 (bound about 0.2 before the tightening, about 0.11 after) and 10 small ones with an error of 0.14
            // (bound 0.14): the cap (64 + 76 / 50 = 65) tightens 65 of the large ones, so the maximum must not drop below the others' true 0.14
            var m = new DMesh3();
            for (int i = 0; i < 66; ++i) AddTri(m, 1.2, 0.3, i);
            for (int i = 0; i < 10; ++i) AddTri(m, 1.24, 0.001, 70 + i);
            Assert.False(MeshOffset.CertifyBand(UnitBox(), m, 0.1, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(76, unc);
            Assert.True(dev >= 0.14 - 1e-12, $"a bound below the true error 0.14: {dev:R}");
        }

        [Fact]
        public void JustAbove_IsAboveForZeroSubnormalNormalAndHugeValues()
        {
            // the guard that keeps BandDeviation above the tolerance whenever a triangle fails (reachable only through rounding, so tested on its own)
            foreach (double tol in new[] { 0.0, double.Epsilon, 1e-320, 2.2250738585072014e-308, 1e-300, 1e-12, 0.05, 1.0, 1e10, 1e300, double.MaxValue / 4 }) {
                double up = MeshOffset.JustAbove(tol);
                Assert.True(up > tol, $"{tol:R}: {up:R}");
                Assert.True(up <= tol * (1 + 1e-14) || tol < 1e-300, $"{tol:R}: {up:R}");
            }
        }

        [Fact]
        public void Tightening_SkipsTheWorkWhereTheCapCannotLowerTheMaximum()
        {
            // 300 identical failing triangles: the bound beyond the cap equals the highest, nothing can lower the maximum: no tightening evaluations
            var m = new DMesh3();
            for (int i = 0; i < 300; ++i) AddTri(m, 1.2, 0.1, 0);
            MeshOffset.BandEvaluationsForTests = 0;
            Assert.False(MeshOffset.CertifyBand(UnitBox(), m, 0.1, 0.05, out double dev, out int unc, 6, false));
            Assert.Equal(300, unc);
            Assert.True(dev > 0.05);
            Assert.Equal(300, MeshOffset.BandEvaluationsForTests);
        }

        [Fact]
        public void Deviation_StaysAProvenBound_OnASurfaceWithVaryingError()
        {
            // the unit sphere against a tiny box at its centre: sd in [0.9826, 1] on the mesh, the error against d = 0.9 up to 0.1 (at most), tolerance 0.04
            DMesh3 input = DegenerateFamilies.Box(new Vector3d(-0.01, -0.01, -0.01), new Vector3d(0.01, 0.01, 0.01));
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            Assert.False(MeshOffset.CertifyBand(input, sphere, 0.9, 0.04, out double dev, out int unc, 6, false));
            Assert.True(unc > 0);
            // (all the triangles fail, only the first 64 + 1/50 of them are tightened: the maximum is proven but not tight here, the radius of a triangle is about 0.05)
            Assert.InRange(dev, 0.0826 - 1e-12, 0.1 + 0.1);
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
