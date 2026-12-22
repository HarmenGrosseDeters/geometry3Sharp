using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the opt-in repeat of a refused or stopped run on the mesh with short edges merged (#3376) </summary>
    public class PolyhedralGeodesicRetryTests
    {
        // the grid xs x ys, each wide column 0.4 rad on from the one before when bent: isometric to the flat grid
        static DMesh3 Grid(double[] xs, double[] ys, bool bent)
        {
            var m = new DMesh3();
            foreach (double y in ys) {
                double x = 0, z = 0, angle = 0;
                for (int k = 0; k < xs.Length; ++k) {
                    double step = k == 0 ? 0 : xs[k] - xs[k - 1];
                    if (bent && step > 1e-2) angle += 0.4;
                    x += step * Math.Cos(angle); z += step * Math.Sin(angle);
                    m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int j = 0; j < ys.Length - 1; ++j)
                for (int i = 0; i < xs.Length - 1; ++i) {
                    int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static double Exact(double[] xs, double[] ys, int a, int b)
        {
            double dx = xs[a % xs.Length] - xs[b % xs.Length], dy = ys[a / xs.Length] - ys[b / xs.Length];
            return Math.Sqrt(dx * dx + dy * dy);
        }

        static readonly double[] Xs = { 0, 0.71, 0.71 + 1e-13, 1.02, 1.37 }, Ys = { 0, 1, 1 + 2e-14, 1.75, 2.52 };      // refused from vertex 0 (#3306)

        static PolyhedralGeodesicDistance Retrying(DMesh3 m) => new PolyhedralGeodesicDistance(m) { RetryWithShortEdgesMerged = true };

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RefusedSheets_GetRightAnswers(bool bent)
        {
            int answered = 0, stopped = 0;
            for (int seed = 0; seed < 60; ++seed) {
                var r = new Random(seed);
                double[] Steps(int n) { double w = Math.Pow(10, -6 - 8 * r.NextDouble()); int g1 = r.Next(1, n), g2 = r.Next(1, n); var x = new double[n]; for (int i = 1; i < n; ++i) x[i] = x[i - 1] + (i == g1 || i == g2 ? w * (1 + r.NextDouble()) : 0.3 + r.NextDouble()); return x; }
                double[] xs = Steps(r.Next(4, 8)), ys = Steps(r.Next(4, 8));
                DMesh3 m = Grid(xs, ys, bent);
                int s = r.Next(m.VertexCount);
                var plain = new PolyhedralGeodesicDistance(m); PolyhedralGeodesicStatus st = plain.Compute(new[] { s });
                var g = Retrying(m);
                Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { s }));
                if (st == PolyhedralGeodesicStatus.Ok) { Assert.Equal(plain.Distance, g.Distance); Assert.True(double.IsNaN(g.MergeShift)); Assert.Equal(plain.MaxErrorBound, g.MaxErrorBound); continue; }
                ++answered; if (st == PolyhedralGeodesicStatus.WindowLimit) ++stopped;
                double extent = m.CachedBounds.MaxDim;
                Assert.InRange(g.MergeShift, 0, 2.001e-6 * extent);
                Assert.True(double.IsNaN(g.MaxErrorBound));
                Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(0).Status);
                foreach (int v in m.VertexIndices()) {
                    Assert.Equal(s, g.NearestSource[v]);
                    double d = Exact(xs, ys, v, s);
                    Assert.True(Math.Abs(g.Distance[v] - d) <= 5e-6 * extent, $"seed {seed} vertex {v}: {g.Distance[v]} instead of {d}");
                    Assert.True(g.Distance[v] >= m.GetVertex(v).Distance(m.GetVertex(s)) - 1e-14 * extent);
                }
            }
            Assert.True(answered >= 10 && stopped >= 1, $"answered {answered}, of them stopped {stopped}");
        }

        [Fact]
        public void OffByDefault_AndASwitchBackClearsTheMark()
        {
            var g = new PolyhedralGeodesicDistance(Grid(Xs, Ys, false));
            Assert.False(g.RetryWithShortEdgesMerged);
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 0 }));
            g.RetryWithShortEdgesMerged = true;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.False(double.IsNaN(g.MergeShift));
            g.RetryWithShortEdgesMerged = false;
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 0 }));
            Assert.True(double.IsNaN(g.MergeShift) && g.Distance.All(double.IsNaN));
        }

        // a repeated run whose own bound is above the limit is not returned: the result is the plain one
        [Fact]
        public void RepeatWithALargeBound_GivesThePlainResult()
        {
            var g = Retrying(Grid(Xs, Ys, false));
            Assert.Equal(1e-4, g.RetryBoundLimit);
            g.RetryBoundLimit = 0;
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 0 }));
            Assert.True(double.IsNaN(g.MergeShift) && g.Distance.All(double.IsNaN) && g.NearestSource.All(s => s == -1));
        }

        // a mesh that finishes only after many visits per window is not given up while the work is small
        [Fact]
        public void SmallMeshes_AreNotGivenUpEarly()
        {
            double[] xs = { 0, 1, 1 + 1e-7, 2, 3 }, ys = { 0, 1, 2, 3 };
            DMesh3 m = Grid(xs, ys, true);
            var g = Retrying(m); g.VisitsPerWindowLimit = 0;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.True(double.IsNaN(g.MergeShift));
        }

        // two sources in one cluster and one elsewhere: each keeps 0 and its own id, the others get the lowest source of the cluster
        [Fact]
        public void SourcesOfOneCluster_KeepTheirIds()
        {
            DMesh3 m = Grid(Xs, Ys, false);
            var g = Retrying(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 12, 7, 0 }));
            Assert.False(double.IsNaN(g.MergeShift));
            foreach (int s in new[] { 0, 7, 12 }) { Assert.Equal(0.0, g.Distance[s]); Assert.Equal(s, g.NearestSource[s]); }
            Assert.Equal(7, g.NearestSource[6]);
            Assert.Equal(7, g.NearestSource[24]);
        }

        [Fact]
        public void MaxDistance_IsKept()
        {
            DMesh3 m = Grid(Xs, Ys, false);
            var g = Retrying(m); g.MaxDistance = 1.2;
            g.Compute(new[] { 5 });
            Assert.False(double.IsNaN(g.MergeShift));
            foreach (int v in m.VertexIndices()) {
                double d = Exact(Xs, Ys, v, 5);
                if (d < 1.19) Assert.InRange(g.Distance[v], d - 1e-5, d + 1e-5);
                else if (d > 1.21) Assert.True(double.IsNaN(g.Distance[v]) && g.NearestSource[v] == -1);
            }
        }

        // no edge to merge: the result of a stopped run is the one without the option
        [Fact]
        public void NothingToMerge_GivesThePlainResult()
        {
            DMesh3 m = Grid(Enumerable.Range(0, 12).Select(i => (double)i).ToArray(), Enumerable.Range(0, 12).Select(i => (double)i).ToArray(), true);
            var plain = new PolyhedralGeodesicDistance(m) { MaxWindows = 300 };
            var g = Retrying(m); g.MaxWindows = 300;
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, plain.Compute(new[] { 0 }));
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            Assert.Equal(plain.Distance, g.Distance);
            Assert.True(double.IsNaN(g.MergeShift));
        }

        // given up early (forced by a limit of no visits): the merged mesh answers; with nothing to merge the full run is made after all
        [Theory]
        [InlineData(1.0)]
        [InlineData(1024.0)]
        public void GivenUpEarly_IsRepeated_OrRunToTheEnd(double scale)
        {
            double[] xs = { 0, scale, scale * (1 + 1e-7), 2 * scale, 3 * scale }, ys = { 0, scale, 2 * scale, 3 * scale };
            DMesh3 needles = Grid(xs, ys, true), wide = Grid(ys, ys, true);
            var plain = new PolyhedralGeodesicDistance(needles);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, plain.Compute(new[] { 0 }));
            var g = Retrying(needles); g.VisitsPerWindowLimit = 0; g.MinVisitsToGiveUp = 0;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.InRange(g.MergeShift, 0.99e-7 * scale, 1.01e-7 * scale);
            foreach (int v in needles.VertexIndices()) Assert.InRange(g.Distance[v] - plain.Distance[v], -1e-6 * scale, 1e-6 * scale);

            plain = new PolyhedralGeodesicDistance(wide); plain.Compute(new[] { 0 });
            g = Retrying(wide); g.VisitsPerWindowLimit = 0; g.MinVisitsToGiveUp = 0;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.True(double.IsNaN(g.MergeShift));
            Assert.Equal(plain.Distance, g.Distance); Assert.Equal(plain.Windows, g.Windows); Assert.Equal(plain.MaxErrorBound, g.MaxErrorBound);
        }

        [Fact]
        public void Cancel_DuringTheRepeat_IsCancelled()
        {
            double[] xs = Enumerable.Range(0, 40).Select(i => (double)i).ToArray(), ys = (double[])xs.Clone(); ys[20] = ys[19] + 1e-14; xs[20] = xs[19] + 1e-14;
            DMesh3 m = Grid(xs, ys, false);
            int polls = 0, plainPolls;
            var plain = new PolyhedralGeodesicDistance(m) { CancelRequested = () => { ++polls; return false; } };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, plain.Compute(new[] { 0 }));
            plainPolls = polls; polls = 0;
            var g = Retrying(m); g.CancelRequested = () => ++polls > plainPolls;
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, g.Compute(new[] { 0 }));
            Assert.Equal(plainPolls + 1, polls);
            Assert.True(g.Distance.All(double.IsNaN) && double.IsNaN(g.MergeShift));
        }

        // the repeat has the same budget: where it stops as well, the result is the plain one
        [Fact]
        public void MaxWindows_HoldsForTheRepeat()
        {
            DMesh3 m = Grid(Xs, Ys, false);
            var plain = new PolyhedralGeodesicDistance(m) { MaxWindows = 5 };
            var g = Retrying(m); g.MaxWindows = 5;
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, plain.Compute(new[] { 0 }));
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            Assert.Equal(plain.Distance, g.Distance);
            Assert.True(double.IsNaN(g.MergeShift));
        }

        // a merged vertex whose straight distance is beyond MaxDistance is not reported, though the vertex it was merged into is within
        [Fact]
        public void MaxDistance_HoldsForAMergedVertex()
        {
            double[] xs = { 0, 1, 1 + 1e-7, 2, 3 }, ys = { 0, 1, 2, 3 };
            DMesh3 m = Grid(xs, ys, false);
            var g = Retrying(m); g.VisitsPerWindowLimit = -1; g.MinVisitsToGiveUp = -1; g.MaxDistance = 1 + 5e-8;
            g.Compute(new[] { 0 });
            Assert.False(double.IsNaN(g.MergeShift));
            Assert.InRange(g.Distance[1], 1 - 1e-15, 1 + 2e-7);
            Assert.True(double.IsNaN(g.Distance[2]) && g.NearestSource[2] == -1, $"{g.Distance[2]}");
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(Xs, Ys, true);
            var a = Retrying(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 0 }));
            double[] first = (double[])a.Distance.Clone(); double shift = a.MergeShift;
            a.Compute(new[] { 0 });
            Assert.Equal(first, a.Distance); Assert.Equal(shift, a.MergeShift);
            if (!s.IsExact) return;
            var b = Retrying(Invariance.Transformed(m, s));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { 0 }));
            Assert.Equal(shift * s.Scale, b.MergeShift);
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
