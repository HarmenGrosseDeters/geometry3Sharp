using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> triangles thinner than the propagation's arithmetic resolves (#3306): Ok with distances such as 2.41 instead of 1 </summary>
    public class PolyhedralGeodesicThinTriangleTests
    {
        // a flat, convex grid: the distance is the straight line
        static DMesh3 Grid(double[] xs, double[] ys)
        {
            var m = new DMesh3();
            foreach (double y in ys) foreach (double x in xs) m.AppendVertex(new Vector3d(x, y, 0));
            for (int j = 0; j < ys.Length - 1; ++j)
                for (int i = 0; i < xs.Length - 1; ++i) {
                    int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static void AssertStraightLines(DMesh3 m, int source)
        {
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source }));
            foreach (int v in m.VertexIndices()) {
                double d = (m.GetVertex(v) - m.GetVertex(source)).Length;
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-8, $"source {source}, vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        [Theory]
        [InlineData(1e-15)]
        [InlineData(1e-14)]
        public void NarrowColumn_EverySource(double gap)
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + gap }, new[] { 0.0, 1, 2 });
            foreach (int s in m.VertexIndices()) AssertStraightLines(m, s);
        }

        // the mesh of #3306 (before: 8 of 10 Ok sources wrong, 26 sources WindowLimit): every Ok run is right, a source whose bound is too
        // wide is refused (17 of 36 are answered)
        [Fact]
        public void TwoNarrowStrips_EveryAnswerIsRight()
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 2, 3, 3 + 1e-14, 4 }, new[] { 0.0, 1, 1 + 4e-14, 2, 3, 4 });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            int ok = 0;
            foreach (int s in m.VertexIndices()) {
                PolyhedralGeodesicStatus st = g.Compute(new[] { s });
                if (st == PolyhedralGeodesicStatus.Ok) { ++ok; AssertStraightLines(m, s); }
                else Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, st);
            }
            Assert.True(ok >= 15, $"{ok} sources answered");
        }

        static DMesh3 NarrowSheet(System.Random rnd)
        {
            var xs = new double[rnd.Next(4, 7)]; var ys = new double[rnd.Next(3, 6)];
            for (int i = 1; i < xs.Length; ++i) xs[i] = xs[i - 1] + System.Math.Round(0.3 + rnd.NextDouble(), 2);
            for (int i = 1; i < ys.Length; ++i) ys[i] = ys[i - 1] + System.Math.Round(0.3 + rnd.NextDouble(), 2);
            for (int k = rnd.Next(1, 3); k > 0; --k) {
                double gap = new[] { 5e-15, 1e-14, 2e-14, 1e-13 }[rnd.Next(4)];
                double[] a = rnd.Next(2) == 0 ? xs : ys;
                int i = rnd.Next(1, a.Length - 1);
                a[i + 1] = a[i] + gap;
                if (i + 2 < a.Length && a[i + 2] <= a[i + 1]) a[i + 2] = a[i + 1] + 0.5;
            }
            return Grid(xs, ys);
        }

        // random flat sheets with narrow columns and rows (the pattern of the review of #3309): an Ok run has the straight lines, the rest is refused
        [Fact]
        public void RandomNarrowSheets_NeverOkWithAWrongDistance()
        {
            var rnd = new System.Random(11);
            int ok = 0, refused = 0;
            for (int it = 0; it < 150; ++it) {
                DMesh3 m = NarrowSheet(rnd);
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                for (int s = 0; s < m.VertexCount; s += 3) {
                    PolyhedralGeodesicStatus st = g.Compute(new[] { s });
                    if (st != PolyhedralGeodesicStatus.Ok) { ++refused; continue; }
                    ++ok;
                    foreach (int v in m.VertexIndices()) {
                        double d = (m.GetVertex(v) - m.GetVertex(s)).Length;
                        Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"sheet {it}, source {s}, vertex {v}: {g.Distance[v]} instead of {d}");
                        Assert.True(g.Distance[v] - d <= g.MaxErrorBound + 1e-12 && d - g.Distance[v] <= g.MaxErrorBound + 1e-12);
                    }
                }
            }
            Assert.True(ok >= 700 && refused >= 100, $"ok {ok}, refused {refused}");
        }

        // the overshoot bound cov counts in the refusal: the xi of this source's run alone is within the limit
        [Fact]
        public void OvershootBound_Refuses()
        {
            var rnd = new System.Random(11);
            for (int it = 0; it < 9; ++it) NarrowSheet(rnd);
            var g = new PolyhedralGeodesicDistance(NarrowSheet(rnd)) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 0 }));
        }

        // a run stopped by MaxWindows keeps only values it would answer with
        [Fact]
        public void WindowLimit_KeptValuesAreRight()
        {
            var rnd = new System.Random(11);
            int stopped = 0, kept = 0;
            for (int it = 0; it < 150; ++it) {
                DMesh3 m = NarrowSheet(rnd);
                foreach (long budget in new long[] { 10, 20, 40, 80 }) {
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = budget };
                    for (int s = 0; s < m.VertexCount; s += 3) {
                        if (g.Compute(new[] { s }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                        ++stopped;
                        foreach (int v in m.VertexIndices()) {
                            if (double.IsNaN(g.Distance[v])) continue;
                            ++kept;
                            double d = (m.GetVertex(v) - m.GetVertex(s)).Length;
                            Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"sheet {it}, source {s}, budget {budget}, vertex {v}: {g.Distance[v]} instead of {d}");
                        }
                    }
                }
            }
            Assert.True(stopped >= 1000 && kept >= 2000, $"stopped {stopped}, kept {kept}");
        }

        // two sheets of the review that ended Ok too short (by 2.3e-3 and 5.6e-3); master's answers were too long resp. a refusal
        [Theory]
        [InlineData(new[] { 0.0, 0.41, 0.41 + 5e-15, 1.46 }, new[] { 0.0, 0.4, 0.89 }, 0)]
        [InlineData(new[] { 0.0, 0.71, 0.71 + 1e-13, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 2e-14, 1.75, 2.52 }, 0)]
        public void TooShortCases_AreRefused(double[] xs, double[] ys, int source)
        {
            var g = new PolyhedralGeodesicDistance(Grid(xs, ys)) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { source }));
            Assert.True(double.IsNaN(g.MaxErrorBound));
        }

        // one narrow column of f cEps (16 2^-53 x extent): below DropHeight = 1024 its vertices emit and two sources are refused for their bound
        // (about 1e-3 of the extent); above it the mesh is answered (its windows since #3357: there every vertex passed by a collapse emits, 23 and 24 before)
        [Theory]
        [InlineData(700.0, 27, 34, PolyhedralGeodesicStatus.DegenerateTriangles)]
        [InlineData(1500.0, 27, 24, PolyhedralGeodesicStatus.Ok)]
        public void Threshold_IsAt1024CEps(double f, long windows4, long windows8, PolyhedralGeodesicStatus status)
        {
            double gap = f * 16 * System.Math.Pow(2, -53) * 2;
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + gap, 2 }, new[] { 0.0, 1, 2 });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(status, g.Compute(new[] { 4 }));
            Assert.Equal(windows4, g.Windows);
            Assert.Equal(status, g.Compute(new[] { 8 }));
            Assert.Equal(windows8, g.Windows);
        }

        // a narrow column of 0.9 and 1.1 times NarrowHeight (1e-9 of the extent 2): below it every vertex a collapse passes emits (#3357)
        [Theory]
        [InlineData(0.9, 23)]
        [InlineData(1.1, 21)]
        public void NarrowHeight_IsOneBillionthOfTheExtent(double f, long windows)
        {
            var g = new PolyhedralGeodesicDistance(Grid(new[] { 0.0, 1, 1 + f * 2e-9, 2 }, new[] { 0.0, 1, 2 })) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 4 }));
            Assert.Equal(windows, g.Windows);
        }

        // the rule belongs to the run: once the narrow column is moved apart, the same instance gives the windows of a new one
        [Fact]
        public void NarrowMesh_ThenWidened_ReuseEqualsANewInstance()
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + 0.9 * 2e-9, 2 }, new[] { 0.0, 1, 2 }), wide = Grid(new[] { 0.0, 1, 1 + 1.1 * 2e-9, 2 }, new[] { 0.0, 1, 2 });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 4 }));
            Assert.Equal(23, g.Windows);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, wide.GetVertex(v));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 4 }));
            Assert.Equal(21, g.Windows);
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void NarrowColumn_IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + 1e-14 }, new[] { 0.0, 1, 2 });
            var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 5 }));
            double[] first = (double[])a.Distance.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 5 }));
            Assert.Equal(first, a.Distance);
            if (!s.IsExact) return;     // (a translation rounds the two columns together: DegenerateTriangles)
            DMesh3 mb = Invariance.Transformed(m, s);
            var b = new PolyhedralGeodesicDistance(mb) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { 5 }));
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
