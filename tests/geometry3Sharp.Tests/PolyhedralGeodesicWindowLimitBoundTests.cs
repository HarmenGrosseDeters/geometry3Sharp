using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a run stopped at WindowLimit keeps no value that is off next to narrow triangles (#3336): the sheets are bent, so the
    /// straight line is shorter than the distance and its floor does not repair a too short value </summary>
    public class PolyhedralGeodesicWindowLimitBoundTests
    {
        // the grid xs x ys, bent along its columns (each column direction 0.4 rad on from the one before): isometric to the flat grid
        static DMesh3 Grid(double[] xs, double[] ys, bool bent)
        {
            var m = new DMesh3();
            foreach (double y in ys) {
                double px = 0, pz = 0, prev = xs[0];
                for (int k = 0; k < xs.Length; ++k) {
                    double th = bent ? 0.4 * k : 0;
                    px += (xs[k] - prev) * Math.Cos(th); pz += (xs[k] - prev) * Math.Sin(th); prev = xs[k];
                    m.AppendVertex(new Vector3d(px, y, pz));
                }
            }
            for (int j = 0; j < ys.Length - 1; ++j)
                for (int i = 0; i < xs.Length - 1; ++i) {
                    int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static readonly double[] Xs = { 0, 0.607271012248132, 1.6192950680010463, 2.502703505476333, 2.502703509476333, 3.5061568648070525 };
        static readonly double[] Ys = { 0, 1.191620849674391, 2.219184928303205, 2.2191852283032047, 2.556081344886299, 3.718339807988812, 4.075037761041956, 4.075037861041956 };

        // vertex 31 was kept as 2.5606 instead of 2.9207
        [Fact]
        public void BentSheet_EveryKeptValueIsRight()
        {
            DMesh3 m = Grid(Xs, Ys, true), flat = Grid(Xs, Ys, false);
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 640 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 47 }));
            int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept;
                double d = (flat.GetVertex(v) - flat.GetVertex(47)).Length;
                Assert.True(Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
            Assert.True(kept >= 10, $"kept {kept}");
        }

        // on a flat thin strip some straight-line values carry a large bound: they are right and stay (the chord rule of A.11)
        [Fact]
        public void ThinStrip_StraightValuesStay()
        {
            var xs = Enumerable.Range(0, 201).Select(i => i / 200.0).ToArray();
            DMesh3 m = Grid(xs, new[] { 0, 1e-9, 2e-9 }, false);
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 4 * m.VertexCount };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept;
                Assert.True(Math.Abs(g.Distance[v] - (m.GetVertex(v) - m.GetVertex(0)).Length) <= 1e-9);
            }
            Assert.True(kept >= 36, $"kept {kept}");
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void BentSheet_IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(Xs, Ys, true);
            var a = new PolyhedralGeodesicDistance(m) { MaxWindows = 640 };
            a.Compute(new[] { 47 });
            double[] first = (double[])a.Distance.Clone();
            a.Compute(new[] { 47 });
            Assert.Equal(first, a.Distance);
            if (!s.IsExact) return;
            var b = new PolyhedralGeodesicDistance(Invariance.Transformed(m, s)) { MaxWindows = 640 };
            b.Compute(new[] { 47 });
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
