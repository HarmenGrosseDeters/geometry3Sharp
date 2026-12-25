using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3201: the band certificate answers most of its distance queries from lists of the triangles near a block of space (NearbyTriangles in
    /// MeshOffsetNearby.cs) instead of the tree. The numbers must be those of the tree, bit for bit.
    /// </summary>
    [Collection("MeshOffset nearby lists")]     // (the tests set the static NearbyBlockEdges; it changes no result, so other classes may run meanwhile)
    public class MeshOffsetNearbyTests
    {
        static DMesh3 Mesh(MeshGenerator gen) => new DMesh3(gen.Generate().MakeDMesh(), true);

        static DMesh3 Box(Vector3d min, Vector3d max, int n)
        {
            var gen = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), EdgeVertices = n, NoSharedVertices = false };
            return Mesh(gen);
        }

        // two thin plates close to each other, one of 12 long triangles and one finely meshed, and a rough ball: ties at edges and corners, several parts near a point
        static DMesh3 Input()
        {
            DMesh3 m = Box(new Vector3d(-1.5, -1, -0.05), new Vector3d(1.5, 1, 0.05), 2);
            MeshEditor.Append(m, Box(new Vector3d(-1, -1, 0.4), new Vector3d(1, 0.5, 0.5), 9));
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8, NoSharedVertices = false };
            DMesh3 b = Mesh(ball);
            var rand = new Random(3);
            foreach (int v in b.VertexIndices()) b.SetVertex(v, (0.5 + 0.03 * rand.NextDouble()) * b.GetVertex(v) + new Vector3d(0.3, 0.2, 1.3));
            MeshEditor.Append(m, b);
            Assert.True(m.IsClosed());
            return m;
        }

        // the offset by 0.2 (certified nearly everywhere), and the input with its vertices pushed in (off by more than the tolerance in places)
        static readonly Lazy<DMesh3> Outward = new Lazy<DMesh3>(() => {
            var offset = new MeshOffset(Input(), 0.2) { RelativeCellSize = 0.5, RefineMissingSurface = false };
            Assert.True(offset.Compute(), offset.ResultStatus.ToString());
            return offset.Result;
        });
        static DMesh3 Inward(DMesh3 m, double by)
        {
            DMesh3 r = new DMesh3(m);
            var normals = new MeshNormals(m);
            normals.Compute();
            foreach (int v in m.VertexIndices()) r.SetVertex(v, m.GetVertex(v) - by * normals.Normals[v]);
            return r;
        }

        static double[] Certify(DMesh3 input, DMeshAABBTree3 tree, DMesh3 surface, double d, double tol, bool parallel, double block, out double dev, out int unc)
        {
            double before = MeshOffset.NearbyBlockEdges;
            try {
                MeshOffset.NearbyBlockEdges = block;
                double[] per = new double[surface.MaxTriangleID];
                dev = MeshOffset.band_deviation(input, tree, surface, d, tol, 6, parallel, out unc, null, 0, null, per);
                return per;
            } finally { MeshOffset.NearbyBlockEdges = before; }
        }

        static long[] Bits(double[] x) => x.Select(BitConverter.DoubleToInt64Bits).ToArray();

        // triangles over the unit box at z = 1 + 0.1 + an error, tilted a little: large ones with loose bounds, small ones with tight bounds
        static DMesh3 FailingSoup(Random rnd, int large, int small)
        {
            var m = new DMesh3();
            for (int i = 0; i < large + small; ++i) {
                double size = i < large ? 0.1 + 0.25 * rnd.NextDouble() : 0.001 + 0.02 * rnd.NextDouble(), error = i < large ? 0.06 + 0.04 * rnd.NextDouble() : 0.06 + 0.1 * rnd.NextDouble();
                double x = 0.05 + 0.5 * rnd.NextDouble(), y = 0.05 + 0.5 * rnd.NextDouble(), z = 1.1 + error, tilt = 0.1 * size;
                m.AppendTriangle(m.AppendVertex(new Vector3d(x, y, z + tilt * rnd.NextDouble())), m.AppendVertex(new Vector3d(x + size, y, z + tilt * rnd.NextDouble())),
                    m.AppendVertex(new Vector3d(x, y + size, z + tilt * rnd.NextDouble())));
            }
            return m;
        }

        // #3201: the tightening of the deviation leaves out the parts that cannot be the largest: more failing triangles than its limit (64 + 1/50), and fewer
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Tightening_LeavesOutWhatCannotMatter_WithTheSameNumber(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Invariance.Transformed(DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One), s);
            var tree = new DMeshAABBTree3(input, true);
            var rnd = new Random(11);
            long all = 0, less = 0;
            int limited = 0;
            for (int round = 0; round < 24; ++round) {
                DMesh3 surface = Invariance.Transformed(FailingSoup(rnd, 5 + 8 * round, 3 * round), s);
                Func<bool, bool, Tuple<double, int, long>> run = (leaveOut, parallel) => {
                    try {
                        MeshOffset.TightenAll = !leaveOut;
                        MeshOffset.BandEvaluationsForTests = 0;
                        double dev = MeshOffset.band_deviation(input, tree, surface, 0.1 * s.Scale, 0.05 * s.Scale, 5, parallel, out int unc, null, 0, null, null);
                        return Tuple.Create(dev, unc, MeshOffset.BandEvaluationsForTests);
                    } finally { MeshOffset.TightenAll = false; }
                };
                var want = run(false, false);
                Assert.Equal(surface.TriangleCount, want.Item2);
                foreach (bool parallel in new[] { false, true }) {
                    var got = run(true, parallel);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(want.Item1), BitConverter.DoubleToInt64Bits(got.Item1));
                    Assert.Equal(want.Item2, got.Item2);
                    if (parallel || surface.TriangleCount <= 64 + surface.TriangleCount / 50) continue;
                    limited++; all += want.Item3; less += got.Item3;
                }
            }
            Assert.True(limited >= 10, $"{limited} above the limit");
            Assert.True(less < 0.5 * all, $"{less} of {all} evaluations");
        }

        // (#3201, from the review) a long thin plate, whose faces are needles: the computed bound of a part can be far above that of the part it lies in. What is left out must not
        // depend on the triangles tightened before: their number is that of the batch, so of the cores
        [Fact]
        public void Tightening_OverNeedles_SerialEqualsParallel()
        {
            DMesh3 input = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(200, 0.001, 1)), surface = new DMesh3();
            foreach (var v in new[] { new Vector3d(99.035, -0.0069177, 1.0049), new Vector3d(99.033, -0.0046596, 1.0048), new Vector3d(99.061, 0.0066698, 1.0039),
                    new Vector3d(184.81, 0.0020711, 1.0044), new Vector3d(184.81, -0.00055468, 1.0046), new Vector3d(184.81, 0.0024981, 1.0045) })
                surface.AppendVertex(v);
            surface.AppendTriangle(0, 1, 2);
            surface.AppendTriangle(3, 4, 5);
            var tree = new DMeshAABBTree3(input, true);
            double serial = MeshOffset.band_deviation(input, tree, surface, 0.0044673, 5.766E-05, 2, false, out _), parallel = MeshOffset.band_deviation(input, tree, surface, 0.0044673, 5.766E-05, 2, true, out _);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serial), BitConverter.DoubleToInt64Bits(parallel));
        }

        // an open input: the sign can jump inside a part, so its bound says nothing about its own parts, and all of the tightening is done
        [Fact]
        public void Tightening_OfAnOpenInput_LeavesNothingOut()
        {
            var surface = new DMesh3();
            surface.AppendTriangle(surface.AppendVertex(new Vector3d(0.82, 0.15, 0.04)), surface.AppendVertex(new Vector3d(-0.04, 0.25, 0.02)), surface.AppendVertex(new Vector3d(0.61, 0.95, -0.13)));
            for (int i = 0; i < 67; ++i)        // (more failing triangles than the limit)
                surface.AppendTriangle(surface.AppendVertex(new Vector3d(0.57, 0.7, 0.75)), surface.AppendVertex(new Vector3d(1.18, 0.94, 0.94)), surface.AppendVertex(new Vector3d(0.72, 0.22, 0.68)));
            for (int face = 0; face < 12; ++face) {
                DMesh3 input = new TrivialBox3Generator { Box = new Box3d(0.5 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
                input.RemoveTriangle(face);
                var tree = new DMeshAABBTree3(input, true);
                double got = MeshOffset.band_deviation(input, tree, surface, -0.19, 0.22, 2, false, out _), want;
                try {
                    MeshOffset.TightenAll = true;
                    want = MeshOffset.band_deviation(input, tree, surface, -0.19, 0.22, 2, false, out _);
                } finally { MeshOffset.TightenAll = false; }
                Assert.Equal(BitConverter.DoubleToInt64Bits(want), BitConverter.DoubleToInt64Bits(got));
            }
        }

        // #3147: a part of a failing triangle whose bound is not above that of a part that failed already is not split. Every number stays, for less work
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FailingTriangles_StopEarly_WithTheSameNumbers(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 plain = Input(), input = Invariance.Transformed(plain, s), surface = Invariance.Transformed(Inward(plain, 0.03), s);
            var tree = new DMeshAABBTree3(input, true);
            const double tol = 0.01;
            foreach (int extra in new[] { 0, 1 }) {
                Func<bool, bool, Tuple<double, int, List<int>, double[], long>> run = (stop, parallel) => {
                    try {
                        MeshOffset.StopFailed = stop;
                        var bad = new List<int>();
                        var per = new double[surface.MaxTriangleID];
                        MeshOffset.BandEvaluationsForTests = 0;
                        double dev = MeshOffset.band_deviation(input, tree, surface, -0.03 * s.Scale, tol * s.Scale, 4, parallel, out int unc, bad, extra, null, per);
                        return Tuple.Create(dev, unc, bad, per, MeshOffset.BandEvaluationsForTests);
                    } finally { MeshOffset.StopFailed = true; }
                };
                var want = run(false, extra != 0);
                Assert.True(want.Item2 > 20, $"{want.Item2} failing");
                foreach (bool parallel in extra == 0 ? new[] { false, true } : new[] { true }) {
                    var got = run(true, parallel);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(want.Item1), BitConverter.DoubleToInt64Bits(got.Item1));
                    Assert.Equal(want.Item2, got.Item2);
                    Assert.Equal(want.Item3, got.Item3);
                    Assert.Equal(Bits(want.Item4), Bits(got.Item4));
                    if (!parallel && extra == 0) Assert.True(got.Item5 < 0.95 * want.Item5, $"{got.Item5} of {want.Item5} evaluations");
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Certificate_IsThatOfTheTree(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 plain = Input();
            foreach (double d0 in new[] { 0.2, -0.03 }) {
                DMesh3 input = Invariance.Transformed(plain, s), surface = Invariance.Transformed((d0 > 0) ? Outward.Value : Inward(plain, -d0), s);
                double d = d0 * s.Scale, tol = 0.05 * s.Scale;
                var tree = new DMeshAABBTree3(input, true);
                double[] want = Certify(input, tree, surface, d, tol, false, 0, out double wantDev, out int wantUnc);
                foreach (double block in new[] { 4.0, 20 }) {
                    MeshOffset.NearbyAnswersForTests = 0;
                    MeshOffset.BandEvaluationsForTests = 0;
                    double[] got = Certify(input, tree, surface, d, tol, false, block, out double dev, out int unc);
                    if (block == 4 && d0 > 0)     // (the lists are used: most points are answered by them, the rest is near the fine plate, where they would be too long)
                        Assert.True(MeshOffset.NearbyAnswersForTests > 0.5 * MeshOffset.BandEvaluationsForTests, $"{MeshOffset.NearbyAnswersForTests} of {MeshOffset.BandEvaluationsForTests}");
                    Assert.Equal(BitConverter.DoubleToInt64Bits(wantDev), BitConverter.DoubleToInt64Bits(dev));
                    Assert.Equal(wantUnc, unc);
                    Assert.Equal(Bits(want), Bits(got));
                }
                double[] par = Certify(input, tree, surface, d, tol, true, 4, out double parDev, out int parUnc);
                Assert.Equal(BitConverter.DoubleToInt64Bits(wantDev), BitConverter.DoubleToInt64Bits(parDev));
                Assert.Equal(wantUnc, parUnc);
                Assert.Equal(Bits(want), Bits(par));
            }
        }

        /// <summary> a surface far from the input, or of a few triangles much larger than it: lists do not pay or cannot be made, the numbers stay </summary>
        [Fact]
        public void Certificate_IsThatOfTheTree_WhereListsDoNotHelp()
        {
            DMesh3 input = Input();
            var tree = new DMeshAABBTree3(input, true);
            foreach (DMesh3 surface in new[] { Box(new Vector3d(-40, -40, -40), new Vector3d(40, 40, 40), 6), Box(new Vector3d(-3, -3, -3), new Vector3d(3, 3, 3), 2) }) {
                double[] want = Certify(input, tree, surface, 1, 0.2, false, 0, out double wantDev, out int wantUnc);
                double[] got = Certify(input, tree, surface, 1, 0.2, false, 4, out double dev, out int unc);
                Assert.Equal(BitConverter.DoubleToInt64Bits(wantDev), BitConverter.DoubleToInt64Bits(dev));
                Assert.Equal(wantUnc, unc);
                Assert.Equal(Bits(want), Bits(got));
            }
        }

        /// <summary> a distance much larger than the input's triangles: a list would hold more of them (here 400 to 1000) than it pays for (the certificate took up to four times as long as with
        /// the tree alone), so the tree is asked. With small blocks the lists are short again and answer. The numbers stay </summary>
        [Fact]
        public void Certificate_WhereListsAreLong_AsksTheTree()
        {
            DMesh3 input = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 12), surface = Box(new Vector3d(-0.3, -0.3, -0.3), new Vector3d(1.3, 1.3, 1.3), 12);
            var tree = new DMeshAABBTree3(input, true);
            double[] want = Certify(input, tree, surface, 0.3, 0.1, false, 0, out double wantDev, out int wantUnc);
            foreach (double block in new[] { 4, 0.25 }) {
                MeshOffset.NearbyAnswersForTests = 0;
                MeshOffset.BandEvaluationsForTests = 0;
                double[] got;
                double dev;
                int unc;
                try {
                    MeshOffset.TightenAll = true;      // (all of the tightening: many questions per block)
                    got = Certify(input, tree, surface, 0.3, 0.1, false, block, out dev, out unc);
                } finally { MeshOffset.TightenAll = false; }
                double share = MeshOffset.NearbyAnswersForTests / (double)MeshOffset.BandEvaluationsForTests;
                Assert.True(block == 4 ? share < 0.05 : share > 0.2, $"block {block}: {share}");
                Assert.Equal(BitConverter.DoubleToInt64Bits(wantDev), BitConverter.DoubleToInt64Bits(dev));
                Assert.Equal(wantUnc, unc);
                Assert.Equal(Bits(want), Bits(got));
            }
        }

        [Fact]
        public void NearestOrder_NamesTheTriangleTheSearchReturns()
        {
            DMesh3 m = Input();
            var tree = new DMeshAABBTree3(m, true);
            var order = new DMeshAABBTree3.NearestOrder(tree);
            Assert.True(order.Valid);
            var rand = new Random(5);
            int ties = 0;
            // points straight above edges and corners of the plates: several triangles at exactly the same distance
            for (int k = 0; k < 8000; ++k) {
                double x = 0.25 * rand.Next(-7, 8), y = 0.1875 * rand.Next(-6, 6), z = 0.25 * rand.Next(-4, 6);
                if (k % 2 == 0) x += rand.NextDouble();
                var p = new Vector3d(x, y, z);
                int found = tree.FindNearestTriangle(p, out double dsq);
                if (!(dsq > 0)) continue;
                List<int> nearest = m.TriangleIndices().Where(t => MeshQueries.TriDistanceSqr(m, t, p) == dsq).ToList();
                if (nearest.Any(t => !(order.BoxDistanceSqr(t, p) + 1e-11 < dsq))) continue;    // (the search may pass them over)
                int first = nearest[0];
                foreach (int t in nearest) if (order.Before(t, first, p)) first = t;
                Assert.Equal(found, first);
                foreach (int t in nearest) if (t != first) Assert.True(order.Before(first, t, p) && !order.Before(t, first, p));
                if (nearest.Count > 1) ties++;
            }
            Assert.True(ties > 250, $"{ties} ties");
        }
    }
}
