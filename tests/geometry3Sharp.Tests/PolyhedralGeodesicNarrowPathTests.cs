using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> TracePath on grids with a narrow column: the walk missed the source in its rounded unfolding and returned Ok with a path up to 3.2 too long </summary>
    public class PolyhedralGeodesicNarrowPathTests
    {
        // a flat, convex 6 x 6 grid whose second column is gap wide: every path is the straight segment
        static DMesh3 Grid(double gap, bool flip = false)
        {
            double[] xs = { 0, 1, 1 + gap, 2 + gap, 3 + gap, 4 + gap };
            var m = new DMesh3();
            for (int j = 0; j < 6; ++j) for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(xs[i], j, 0));
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i) {
                    int a = j * 6 + i, b = a + 1, c = a + 6, d = a + 7;
                    if (!flip) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            return m;
        }

        // the other diagonals: 25 -> 11 needs the origin tolerance of 1e-7 (1e-8 ends TraceFailed)
        [Fact]
        public void OtherDiagonals_PathEndsAtItsSource()
        {
            DMesh3 m = Grid(1e-7, flip: true);
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 25 }));
            PolyhedralGeodesicPath p = g.TracePath(11);
            Assert.Equal(PolyhedralGeodesicPathStatus.Ok, p.Status);
            Assert.True(System.Math.Abs(p.Length - (m.GetVertex(11) - m.GetVertex(25)).Length) <= 1e-6);
        }

        [Theory]
        [InlineData(1e-6)]
        [InlineData(1e-7)]
        [InlineData(1e-8)]
        public void EveryPair_IsFoundAndHasTheDistancesLength(double gap)
        {
            DMesh3 m = Grid(gap);
            var g = new PolyhedralGeodesicDistance(m);
            foreach (int s in m.VertexIndices()) {
                Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { s }));
                foreach (int t in m.VertexIndices()) {
                    PolyhedralGeodesicPath p = g.TracePath(t);
                    Assert.True(p.Status == PolyhedralGeodesicPathStatus.Ok, $"{s} -> {t}: {p.Status}");
                    double d = (m.GetVertex(t) - m.GetVertex(s)).Length;
                    Assert.True(System.Math.Abs(p.Length - d) <= 1e-6, $"{s} -> {t}: length {p.Length}, straight line {d}");
                }
            }
        }

        // a wavy 4 x 5 grid with two rows 1e-8 apart where the walk still goes a wrong way: it must say so, not return Ok with a longer path
        [Fact]
        public void APathWithTheWrongLength_IsNotReturned()
        {
            double[] xs = { 0, 0.5986898074386129, 1.0536511248227447, 2.3351802186272943 };
            double[] ys = { 0, 0.4898889044252638, 0.4998889044252638, 0.4998889144252638, 0.9731623363299289 };
            double[] z = { 0, 0.27932591109050003, 0.2578499618500589, -0.2997350792341008, 0, 0.15564237030956912, 0.14367581972576995, -0.16701450293240838,
                0, 0.15097265496594503, 0.1393651350545796, -0.16200359115176668, 0, 0.1509726502657228, 0.13936513071573356, -0.162003586108119,
                0, -0.10244671856517693, -0.09457011120295242, 0.10993206891020603 };
            int[] tris = { 0,1,5, 0,5,4, 1,2,5, 2,6,5, 2,3,7, 2,7,6, 4,5,9, 4,9,8, 5,6,9, 6,10,9, 6,7,11, 6,11,10, 8,9,13, 8,13,12, 9,10,14, 9,14,13,
                10,11,15, 10,15,14, 12,13,16, 13,17,16, 13,14,18, 13,18,17, 14,15,18, 15,19,18 };
            var m = new DMesh3();
            for (int j = 0; j < 5; ++j) for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(xs[i], ys[j], z[j * 4 + i]));
            for (int k = 0; k < tris.Length; k += 3) Assert.True(m.AppendTriangle(tris[k], tris[k + 1], tris[k + 2]) >= 0);
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 10 }));
            PolyhedralGeodesicPath p = g.TracePath(9);
            Assert.Equal(PolyhedralGeodesicPathStatus.TraceFailed, p.Status);
            Assert.Equal(0, p.Length);
            Assert.Equal(9, p.Points[0].Vertex);      // (target-to-source order)
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void ReportedPaths_HoldInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(1e-7), mb = Invariance.Transformed(m, s);
            var a = new PolyhedralGeodesicDistance(m);
            var b = new PolyhedralGeodesicDistance(mb);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 15 }));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { 15 }));
            PolyhedralGeodesicPath pa = a.TracePath(32), pb = b.TracePath(32);
            Assert.Equal(PolyhedralGeodesicPathStatus.Ok, pa.Status);
            if (pb.Status == PolyhedralGeodesicPathStatus.Ok) Assert.True(System.Math.Abs(pb.Length - pb.Distance) <= 1e-6 * mb.CachedBounds.MaxDim);
            if (!s.IsExact) return;
            Assert.Equal(pa.Length * s.Scale, pb.Length);
            Assert.Equal(pa.Points.Count, pb.Points.Count);
        }
    }
}
