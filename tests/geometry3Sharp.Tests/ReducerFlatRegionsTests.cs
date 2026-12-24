using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The flat regions of the MaxDeviation reference (#3738): a new triangle over a flat face is certified by the border of the face
    /// instead of by all reference triangles below it. A yes must be right, and the reductions stay the same bit for bit.
    /// </summary>
    public class ReducerFlatRegionsTests
    {
        static DMesh3 Box(int cells, bool turned)
        {
            var g = new GridBox3Generator() { EdgeVertices = cells + 1 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            if (turned) MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            return new DMesh3(m, true);
        }

        // n x n unit cells, z by height; the cells of skip are left out
        static DMesh3 Grid(int n, Func<int, int, double> height, Func<int, int, bool> skip)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) m.AppendVertex(new Vector3d(i, j, height(i, j)));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if (skip(i, j)) continue;
                    int a = (n + 1) * j + i, b = a + n + 1;
                    m.AppendTriangle(a, a + 1, b + 1);
                    m.AppendTriangle(a, b + 1, b);
                }
            return new DMesh3(m, true);
        }

        static bool Covered(DMesh3 m, FlatRegions regions, DMeshAABBTree3 tree, Vector3d a, Vector3d b, Vector3d c, double eps)
        {
            return regions.Covers(a, b, c, tree.FindNearestTriangle((a + b + c) / 3), eps);
        }

        static void AssertSame(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.True(a.VertexIndices().SequenceEqual(b.VertexIndices()) && a.TriangleIndices().SequenceEqual(b.TriangleIndices()));
            foreach (int v in a.VertexIndices()) Assert.Equal(scale * a.GetVertex(v), b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        /// <summary> with and without the flat regions the same mesh bit for bit; the new check decides nearly all triangles </summary>
        [Theory]
        [InlineData(10, false, false)]
        [InlineData(10, true, false)]
        [InlineData(11, true, true)]
        [InlineData(13, false, true)]
        public void Reduction_SameWithAndWithout(int cells, bool turned, bool intersections)
        {
            DMesh3 input = Box(cells, turned);
            double eps = 0.001 * input.CachedBounds.DiagonalLength;
            var res = new DMesh3[2];
            for (int k = 0; k < 2; ++k) {
                res[k] = new DMesh3(input);
                var r = new Reducer(res[k]) { MaxDeviation = eps, PreventSelfIntersections = intersections, DeviationFlatRegions = k == 1 };
                r.ReduceToTriangleCount(input.TriangleCount / 10);
                Assert.True(k == 0 ? r.DeviationFlatCertified == 0 : r.DeviationFlatCertified > 1000);
            }
            AssertSame(res[0], res[1]);
        }

        /// <summary>
        /// tolerances and depths at which the subdivision gives up on many triangles that are within the tolerance (the regions alone accept
        /// them, and the result was another mesh): still the same with and without the regions
        /// </summary>
        [Theory]
        [InlineData(12, true, 1.5e-4, 10)]
        [InlineData(12, false, 2e-4, 10)]
        [InlineData(10, true, 0.004, 4)]
        [InlineData(10, false, 0.005, 3)]
        [InlineData(8, true, 0.02, 1)]
        [InlineData(8, true, 0.05, 0)]
        public void Reduction_SameWhereTheSubdivisionGivesUp(int cells, bool turned, double tolerance, int depth)
        {
            DMesh3 input = Box(cells, turned);
            var rnd = new Random(cells + depth);
            foreach (int t in input.TriangleIndices().ToList())
                if (rnd.Next(60) == 0) input.RemoveTriangle(t);
            input = new DMesh3(input, true);
            var res = new DMesh3[2];
            for (int k = 0; k < 2; ++k) {
                res[k] = new DMesh3(input);
                var r = new Reducer(res[k]) { MaxDeviation = tolerance * input.CachedBounds.DiagonalLength, MaxDeviationDepth = depth, DeviationFlatRegions = k == 1 };
                r.ReduceToTriangleCount(4);
                if (k == 1) Assert.True(r.DeviationFlatCertified > 50, $"{r.DeviationFlatCertified}");
            }
            AssertSame(res[0], res[1]);
        }

        /// <summary> a yes of the regions is always a yes of the subdivision with the same depth, for triangles of all sizes and heights </summary>
        [Fact]
        public void Covered_OnlyWhereTheSubdivisionAgrees()
        {
            var rnd = new Random(3754);
            int yes = 0, gaveUp = 0;
            for (int scene = 0; scene < 40; ++scene) {
                int depth = scene % 8;
                double eps = 0.3 * Math.Pow(0.5, scene % 5);
                DMesh3 m = Grid(12, (i, j) => scene % 3 == 0 ? 0 : 0.005 * eps * Math.Sin(i + 2 * j), (i, j) => scene % 4 == 1 && i == 6 && j == 6);
                foreach (int v in m.VertexIndices().ToList()) {
                    Vector3d p = m.GetVertex(v);
                    if (p.x > 0 && p.x < 12 && p.y > 0 && p.y < 12) m.SetVertex(v, p + new Vector3d(0.3 * rnd.NextDouble(), 0.3 * rnd.NextDouble(), 0));
                }
                var tree = new DMeshAABBTree3(m, true);
                var bounds = new TriangleDeviationBounds(m);
                Assert.True(bounds.PrepareFlatRegions(eps));
                for (int q = 0; q < 200; ++q) {
                    double size = 12 * Math.Pow(rnd.NextDouble(), 2), h = 0.8 * eps * rnd.NextDouble();
                    Vector3d o = new Vector3d((12 - size) * rnd.NextDouble(), (12 - size) * rnd.NextDouble(), h);
                    Vector3d point() { return o + new Vector3d(size * rnd.NextDouble(), size * rnd.NextDouble(), 0); }
                    Vector3d a = point(), b = point(), c = q % 5 == 0 ? Vector3d.Lerp(a, b, rnd.NextDouble()) : point();
                    bool within = bounds.IsWithin(tree, a, b, c, eps, depth);
                    if (bounds.CoveredByFlatRegion(tree, a, b, c, eps, depth, null)) {
                        ++yes;
                        Assert.True(within, $"scene {scene}, triangle {q}: accepted, but not by {depth} levels");
                    } else if (!within && bounds.CoveredByFlatRegion(tree, a, b, c, eps, 40, null))
                        ++gaveUp;
                }
            }
            Assert.True(yes > 1000 && gaveUp > 500, $"{yes} {gaveUp}");
        }

        /// <summary> tolerances near the rounding of a measured distance (2^-26 of the size): the regions keep room for it, so a yes is still one of the subdivision </summary>
        [Fact]
        public void Covered_TinyTolerances()
        {
            var rnd = new Random(37540);
            int yes = 0;
            for (int scene = 0; scene < 30; ++scene) {
                DMesh3 m = Grid(10, (i, j) => 0, (i, j) => false);
                Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), 1).Normalized, 360 * rnd.NextDouble());
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, turn * (2 * m.GetVertex(v)));
                double eps = 20 * Math.Pow(2, -26 + 4 * rnd.NextDouble());
                var tree = new DMeshAABBTree3(m, true);
                var bounds = new TriangleDeviationBounds(m);
                if (!bounds.PrepareFlatRegions(eps)) continue;
                for (int q = 0; q < 400; ++q) {
                    double size = eps * Math.Pow(10, 3 * rnd.NextDouble()), h = eps * (q % 2 == 0 ? 0.99 + 0.01 * rnd.NextDouble() : rnd.NextDouble());
                    Vector3d o = new Vector3d(1 + 18 * rnd.NextDouble(), 1 + 18 * rnd.NextDouble(), h);
                    Vector3d point() { return turn * (o + new Vector3d(size * rnd.NextDouble(), size * rnd.NextDouble(), 0)); }
                    Vector3d a = point(), b = point(), c = point();
                    if (!bounds.CoveredByFlatRegion(tree, a, b, c, eps, 22, null)) continue;
                    ++yes;
                    Assert.True(bounds.IsWithin(tree, a, b, c, eps, 22), $"scene {scene}, triangle {q}");
                }
            }
            Assert.True(yes > 200, $"{yes}");
        }

        /// <summary> the similarity images of a box: the scales 2^k give the same mesh bit for bit, all give a closed one of the same size </summary>
        [Fact]
        public void Reduction_Similarities()
        {
            DMesh3 input = Box(12, false), reference = null;
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3(input);
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                var r = new Reducer(m) { MaxDeviation = s.ApplyLength(0.002), PreventSelfIntersections = true };
                r.ReduceToTriangleCount(180);
                Assert.True(r.DeviationFlatCertified > 1000, s.Name);
                Assert.True(m.TriangleCount <= 180 && m.IsClosed(), s.Name);
                if (s.Name == Similarity.Identity.Name) reference = m;
                else if (s.IsExact) AssertSame(reference, m, s.Scale);
            }
        }

        /// <summary> the regions follow a changed MaxDeviation (a second reduction on one instance), and are found once per value </summary>
        [Fact]
        public void Reduction_ReuseWithAnotherTolerance()
        {
            DMesh3 input = Grid(24, (i, j) => i < 12 ? 0 : 0.05 * Math.Sin(0.9 * i) * Math.Cos(0.7 * j), (i, j) => false);
            var res = new DMesh3[2];
            for (int k = 0; k < 2; ++k) {
                res[k] = new DMesh3(input);
                var r = new Reducer(res[k]) { MaxDeviation = 0.3, DeviationFlatRegions = k == 1 };
                r.ReduceToTriangleCount(900);
                long first = r.DeviationFlatCertified;
                r.MaxDeviation = 0.02;
                r.ReduceToTriangleCount(4);
                if (k == 1) Assert.True(first > 100 && r.DeviationFlatCertified > first + 100, $"{first} {r.DeviationFlatCertified}");
            }
            AssertSame(res[0], res[1]);
        }

        /// <summary> the slabs of a PartitionedReduction share the regions: the same as without them, and on a repeat </summary>
        [Fact]
        public void PartitionedReduction_SameWithAndWithout()
        {
            DMesh3 input = Box(18, true);
            double eps = 0.001 * input.CachedBounds.DiagonalLength;
            var res = new List<DMesh3>();
            foreach (bool flat in new[] { true, true, false }) {
                long certified = 0;
                var reducers = new List<Reducer>();
                var p = new PartitionedReduction() { Slabs = 4, Configure = r => {
                    r.MaxDeviation = eps; r.DeviationFlatRegions = flat;
                    lock (reducers) reducers.Add(r);
                } };
                DMesh3 m = p.Reduce(input, 1e-12);
                Assert.True(m.TriangleCount < input.TriangleCount / 10, $"{m.TriangleCount}");
                foreach (Reducer r in reducers) certified += r.DeviationFlatCertified;
                Assert.Equal(flat, certified > 1000);
                res.Add(m);
            }
            AssertSame(res[0], res[1]);
            AssertSame(res[0], res[2]);
        }

        /// <summary> a plate of 12 x 12 cells with a hole of 2 x 2 in the middle (5 to 7) </summary>
        [Fact]
        public void Covers_ByHand()
        {
            DMesh3 m = Grid(12, (i, j) => 0, (i, j) => i >= 5 && i < 7 && j >= 5 && j < 7);
            var tree = new DMeshAABBTree3(m, true);
            const double eps = 0.01;
            FlatRegions regions = FlatRegions.For(m, eps);
            Assert.Equal(1, regions.Count);
            bool covered(double ax, double ay, double bx, double by, double cx, double cy, double z = 0)
            {
                Vector3d a = new Vector3d(ax, ay, z), b = new Vector3d(bx, by, z), c = new Vector3d(cx, cy, z);
                bool yes = Covered(m, regions, tree, a, b, c, eps);
                // (the corners in any order, either way round)
                Assert.Equal(yes, Covered(m, regions, tree, b, c, a, eps));
                Assert.Equal(yes, Covered(m, regions, tree, c, b, a, eps));
                return yes;
            }
            // beside the hole, along the plate's border, along the hole's rim, the rim's corner on a side
            Assert.True(covered(0, 0, 5, 0, 0, 5));
            Assert.True(covered(0, 0, 12, 0, 6, 5));
            Assert.True(covered(5, 0, 5, 12, 0, 6));
            Assert.True(covered(0, 10, 10, 0, 0, 0));
            Assert.True(covered(0, 0, 4, 0.3, 1, 4));
            // over the hole: wholly around it, a corner in it, a side across it, the hole's corner just inside
            Assert.False(covered(0, 0, 12, 0, 6, 12));
            Assert.False(covered(0, 0, 5.5, 5.5, 0, 5));
            Assert.False(covered(3, 6, 9, 6, 6, 0));
            Assert.False(covered(0, 10.1, 10.1, 0, 0, 0));
            // wholly inside of the hole, also nearly a segment
            Assert.False(covered(5.3, 5.3, 6.7, 5.3, 6, 6.7));
            Assert.False(covered(5.3, 6.1, 6.7, 6.1, 6, 6.1));
            // over the plate's border, by little and by much, also with the tip of a very small angle
            Assert.False(covered(-0.02, 1, 10, 1, 10, 1 + 1e-4));
            Assert.False(covered(0, 0, 4, -0.1, 1, 4));
            Assert.False(covered(-3, 1, 3, 1, 0, 4));
            // height: 0.99 and 1.01 of eps
            Assert.True(covered(0, 0, 5, 0, 0, 5, 0.0099));
            Assert.False(covered(0, 0, 5, 0, 0, 5, 0.0101));
            // nearly a segment: inside, along the border, along the rim, corners on one line; across the hole and past the border
            Assert.True(covered(0, 1, 12, 1, 6, 1));
            Assert.True(covered(0, 1, 12, 1, 6, 1 + 1e-9));
            Assert.True(covered(0, 0, 12, 0, 5, 0));
            Assert.True(covered(5, 0, 5, 12, 5, 7));
            Assert.True(covered(0, 0, 3, 4, 1.5, 2));
            Assert.True(covered(0, 0, 12, 1, 6, 0.5));
            Assert.False(covered(0, 6, 12, 6, 2, 6));
            Assert.False(covered(0, 0, 12, 12, 2, 2));
            Assert.False(covered(1, 1, 13, 1, 2, 1));
            Assert.False(covered(0, -0.1, 12, -0.1, 5, -0.1));
            // the region's own height counts: half of it lies 0.24 eps lower, the triangle 0.85 eps above the upper half
            DMesh3 low = Grid(12, (i, j) => i < 5 ? 0 : -0.0024, (i, j) => false);
            FlatRegions lowRegions = FlatRegions.For(low, eps);
            Assert.Equal(1, lowRegions.Count);
            Assert.True(Covered(low, lowRegions, new DMeshAABBTree3(low, true), new Vector3d(6, 1, 0.007), new Vector3d(11, 1, 0.007), new Vector3d(8, 9, 0.007), eps));
            Assert.False(Covered(low, lowRegions, new DMeshAABBTree3(low, true), new Vector3d(6, 1, 0.0085), new Vector3d(11, 1, 0.0085), new Vector3d(8, 9, 0.0085), eps));
            // a very flat corner beyond the border, farther than a small eps
            const double small = 1e-5;
            Assert.False(Covered(m, FlatRegions.For(m, small), tree, new Vector3d(0, 0, 0), new Vector3d(12, 0, 0), new Vector3d(6, -1.5e-4, 0), small));
        }

        /// <summary>
        /// two sheets that share the edge x = 6 and both lie at x below 6, one stored the other way round, so that both face up: the shared
        /// edge is a border although both sides have a triangle of the region, and nothing covers x above 6
        /// </summary>
        [Fact]
        public void Covers_SheetsOnTheSameSideOfAnEdge()
        {
            const double eps = 0.1;
            DMesh3 m = Grid(12, (i, j) => 0, (i, j) => false), folded = new DMesh3();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                folded.AppendVertex(p.x > 6 ? new Vector3d(12 - p.x, p.y, 0.01) : p);
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                folded.AppendTriangle(m.GetTriCentroid(t).x > 6 ? new Index3i(tv.b, tv.a, tv.c) : tv);
            }
            var tree = new DMeshAABBTree3(folded, true);
            FlatRegions regions = FlatRegions.For(folded, eps);
            Assert.Equal(1, regions.Count);
            Vector3d a = new Vector3d(1, 1, 0), b = new Vector3d(1, 9, 0);
            Assert.True(Covered(folded, regions, tree, a, b, new Vector3d(6, 5, 0), eps));
            Assert.False(Covered(folded, regions, tree, a, b, new Vector3d(8, 5, 0), eps));
        }

        /// <summary>
        /// random surfaces (waves, holes, steps, a flap folded back) and random triangles over them, large, thin and along the borders:
        /// wherever a region says yes, no sample of the triangle is farther than eps
        /// </summary>
        [Fact]
        public void Covers_NeverWrong()
        {
            var rnd = new Random(3738);
            int yes = 0, thin = 0, no = 0;
            for (int scene = 0; scene < 60; ++scene) {
                int n = 9;
                double eps = 0.1, wave = scene % 3 == 0 ? 0 : 0.045 * rnd.NextDouble(), step = scene % 4 == 1 ? 0.15 + rnd.NextDouble() : 0;
                int fold = scene % 5 == 2 ? 6 : 99, holes = scene % 7;
                var skip = new HashSet<int>();
                for (int k = 0; k < holes; ++k) skip.Add(rnd.Next(n * n));
                double f = rnd.NextDouble(), g = rnd.NextDouble();
                DMesh3 m = Grid(n, (i, j) => wave * Math.Sin(3 * f * i + j) * Math.Cos(3 * g * j) + (i > 6 ? step : 0), (i, j) => skip.Contains(n * j + i));
                foreach (int v in m.VertexIndices().ToList()) {
                    Vector3d p = m.GetVertex(v);
                    if (p.x > fold) m.SetVertex(v, new Vector3d(2 * fold - p.x, p.y, p.z + 0.02));    // (back over the plate)
                }
                Matrix3d turn = scene % 2 == 0 ? Matrix3d.Identity : Matrix3d.AxisAngleD(new Vector3d(f, g, 1).Normalized, 360 * f);
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, turn * m.GetVertex(v));
                var tree = new DMeshAABBTree3(m, true);
                FlatRegions regions = FlatRegions.For(m, eps);
                var ids = m.VertexIndices().ToList();
                for (int q = 0; q < 150; ++q) {
                    Vector3d point()
                    {
                        Vector3d p = m.GetVertex(ids[rnd.Next(ids.Count)]);
                        if (q % 3 == 0) p += turn * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 0.1 * (rnd.NextDouble() - 0.5));
                        return p;
                    }
                    Vector3d a = point(), b = point(), c = q % 4 == 1 ? Vector3d.Lerp(a, b, rnd.NextDouble()) + 1e-3 * rnd.NextDouble() * (turn * Vector3d.AxisY) : point();
                    if (!Covered(m, regions, tree, a, b, c, eps)) { ++no; continue; }
                    if (q % 4 == 1) ++thin; else ++yes;
                    const int S = 24;
                    for (int i = 0; i <= S; ++i)
                        for (int j = 0; i + j <= S; ++j) {
                            Vector3d x = a + (b - a) * i / S + (c - a) * j / S;
                            double d;
                            tree.FindNearestTriangle(x, out d);
                            Assert.True(Math.Sqrt(d) <= eps * (1 + 1e-9), $"scene {scene}, triangle {q}: {Math.Sqrt(d)}");
                        }
                }
            }
            Assert.True(yes > 500 && thin > 200 && no > 1000, $"{yes} {thin} {no}");
        }
    }
}
